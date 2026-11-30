/** @file drv8701.c @brief DRV8701 motor gate driver lifecycle and control. */

#include "drv8701.h"

#include <stddef.h>

/* =========================================================================
 * Internal constants and state definitions
 * ========================================================================= */

#define DRV8701_KNOWN_CAPS (DRV8701_CAP_FAULT_INPUT | DRV8701_CAP_SNSOUT_INPUT | \
    DRV8701_CAP_CURRENT_SENSE | DRV8701_CAP_VREF_CONTROL | DRV8701_CAP_IDRIVE_CONTROL | \
    DRV8701_CAP_DUAL_PWM | DRV8701_CAP_SYNC_ADC | DRV8701_CAP_PWM_PIN1 | DRV8701_CAP_PWM_PIN2)

#define DRV8701_IDRIVE_MASK UINT32_C(0x1F)

_Static_assert(DRV8701_DUTY_MAX <= UINT16_MAX, "Duty must fit uint16_t");
_Static_assert(DRV8701_EVENT_ERROR < 32, "Notification flags must fit uint32_t");

/* =========================================================================
 * Shared driver lifecycle helpers
 * ========================================================================= */

/* Intersect physical features with build options without modifying the port. */
static uint32_t drv8701_effective_caps(const drv8701_port_t *port)
{
    uint32_t caps = port->capabilities & DRV8701_KNOWN_CAPS;

#if !DRV8701_CFG_ENABLE_CURRENT_SENSE
    caps &= ~(DRV8701_CAP_CURRENT_SENSE | DRV8701_CAP_SYNC_ADC);
#endif
#if !DRV8701_CFG_ENABLE_VREF_CONTROL
    caps &= ~DRV8701_CAP_VREF_CONTROL;
#endif
#if !DRV8701_CFG_ENABLE_IDRIVE_CONTROL
    caps &= ~DRV8701_CAP_IDRIVE_CONTROL;
#endif

    return caps;
}

/* Verify mandatory port callbacks before any hardware side effects. */
static bool drv8701_required_ops_valid(const drv8701_port_ops_t *ops)
{
    return ops->init != NULL && ops->deinit != NULL &&
           ops->set_sleep != NULL && ops->apply_bridge != NULL &&
           ops->force_disable != NULL && ops->get_time_us != NULL &&
           ops->critical_enter != NULL && ops->critical_exit != NULL;
}

/* Check that every advertised effective analog/input capability is realizable. */
static bool drv8701_optional_ops_valid(const drv8701_port_ops_t *ops, uint32_t caps)
{
    if ((caps & DRV8701_CAP_FAULT_INPUT) != 0U && ops->read_fault == NULL) {
        return false;
    }
    if ((caps & DRV8701_CAP_SNSOUT_INPUT) != 0U && ops->read_snsout == NULL) {
        return false;
    }
    if ((caps & DRV8701_CAP_CURRENT_SENSE) != 0U &&
        (ops->start_adc == NULL || ops->cancel_adc == NULL)) {
        return false;
    }
    if ((caps & DRV8701_CAP_VREF_CONTROL) != 0U && ops->write_vref == NULL) {
        return false;
    }
    if ((caps & DRV8701_CAP_IDRIVE_CONTROL) != 0U && ops->write_idrive == NULL) {
        return false;
    }
    return true;
}

/* Require exactly the PWM pins needed for all legal directions in a mode. */
static uint32_t drv8701_required_pwm_caps(const drv8701_config_t *config)
{
    /* TI SLVSCX5B, tables 1-4: E always modulates EN. */
    if (config->model == DRV8701_MODEL_E) {
        return DRV8701_CAP_PWM_PIN2;
    }

    /* In the P half bridge, 01 drives; 00 coasts and 11 brakes. */
    if (config->topology == DRV8701_TOPOLOGY_HALF_BRIDGE) {
        return config->pwm.mode == DRV8701_PWM_DRIVE_BRAKE ?
               DRV8701_CAP_PWM_PIN1 : DRV8701_CAP_PWM_PIN2;
    }

    /* Both directions are required in a full bridge, one PWM pin at a time. */
    return DRV8701_CAP_PWM_PIN1 | DRV8701_CAP_PWM_PIN2;
}

/* Generate an electrically non-driving pin pair while nSLEEP is held low. */
static drv8701_bridge_output_t drv8701_initial_output(const drv8701_config_t *config)
{
    /* E: PH=0, EN=0 (brake); P: IN1=0, IN2=0 (coast). */
    return (drv8701_bridge_output_t) {
        .pin1 = DRV8701_PIN_LOW,
        .pin2 = DRV8701_PIN_LOW,
        .frequency_hz = config->pwm.frequency_hz,
        .duty = 0U
    };
}

/* Preserve the error and inhibit information if a lifecycle operation fails. */
static drv8701_status_t drv8701_lifecycle_error(drv8701_handle_t *handle)
{
    const drv8701_port_t *port = handle->config.port;
    const bool failed = port->ops.force_disable(port->context) != DRV8701_PORT_OK;
    const drv8701_critical_token_t token = port->ops.critical_enter(port->context);

    handle->irq.fault.latched = true;
    handle->irq.fault.disable_failed |= failed;
    handle->runtime.snapshot.fault = handle->irq.fault;
    handle->runtime.snapshot.state = DRV8701_STATE_ERROR;
    handle->runtime.snapshot.bridge = DRV8701_BRIDGE_DISABLED;
    handle->runtime.snapshot.last_error = DRV8701_ERROR_PORT;
    handle->runtime.target_bridge = DRV8701_BRIDGE_DISABLED;
    handle->runtime.target_duty = 0U;
    handle->runtime.snapshot.reversal_pending = false;
    port->ops.critical_exit(port->context, token);

    return DRV8701_ERROR_PORT;
}

/* =========================================================================
 * API 01: drv8701_init
 * =========================================================================
 * TI SLVSCX5B sections 6.5, 7.3.1, 7.3.2, 7.3.3 and 7.3.6.
 */

/* Reject invalid enumeration values before evaluating masks or pin mappings. */
static bool drv8701_enums_valid(const drv8701_config_t *config)
{
    return (config->model == DRV8701_MODEL_E || config->model == DRV8701_MODEL_P) &&
           (config->topology == DRV8701_TOPOLOGY_FULL_BRIDGE ||
            config->topology == DRV8701_TOPOLOGY_HALF_BRIDGE) &&
           (config->pwm.mode == DRV8701_PWM_DRIVE_BRAKE ||
            config->pwm.mode == DRV8701_PWM_DRIVE_COAST) &&
           (unsigned int)config->gate.initial_level <= (unsigned int)DRV8701_IDRIVE_150MA;
}

/* Validate nonzero intervals within the modular clock's unambiguous range. */
static bool drv8701_interval_valid(uint32_t value, uint32_t minimum)
{
    return value >= minimum && value <= DRV8701_INTERVAL_MAX_US;
}

/* Validate timing with ADC timeout required only when acquisition is enabled. */
static bool drv8701_timing_valid(const drv8701_timing_config_t *timing, uint32_t caps)
{
    if (!drv8701_interval_valid(timing->wakeup_us, DRV8701_WAKE_MIN_US) ||
        !drv8701_interval_valid(timing->sleep_us, DRV8701_SLEEP_MIN_US) ||
        !drv8701_interval_valid(timing->reversal_guard_us, 1U) ||
        !drv8701_interval_valid(timing->recovery_timeout_us, 1U)) {
        return false;
    }
    if ((caps & DRV8701_CAP_CURRENT_SENSE) != 0U &&
        !drv8701_interval_valid(timing->adc_timeout_us, 1U)) {
        return false;
    }

    /* Subtraction avoids overflowing the sum of the minimum guards. */
    return timing->recovery_timeout_us >= timing->sleep_us &&
           timing->recovery_timeout_us - timing->sleep_us >= timing->wakeup_us;
}

/* Validate calibration only for features which need it; fixed boards may omit it. */
static bool drv8701_current_valid(const drv8701_current_config_t *current, uint32_t caps)
{
    const uint32_t analog = DRV8701_CAP_CURRENT_SENSE | DRV8701_CAP_VREF_CONTROL;

    if ((caps & analog) != 0U &&
        (current->shunt_uohm == 0U || current->amplifier_gain_milli == 0U)) {
        return false;
    }
    if ((caps & DRV8701_CAP_VREF_CONTROL) != 0U) {
        return current->initial_vref_uv >= DRV8701_VREF_MIN_UV &&
               current->initial_vref_uv <= current->max_vref_uv &&
               current->max_current_ma != 0U;
    }
    return current->max_vref_uv == 0U || current->initial_vref_uv <= current->max_vref_uv;
}

/* Validate the fixed protection strap and optional approved IDRIVE mask. */
static bool drv8701_gate_valid(const drv8701_gate_config_t *gate, uint32_t caps)
{
    if (gate->high_side_ocp_disabled) {
        return gate->initial_level == DRV8701_IDRIVE_25MA &&
               (caps & DRV8701_CAP_IDRIVE_CONTROL) == 0U;
    }
    if ((caps & DRV8701_CAP_IDRIVE_CONTROL) == 0U) {
        return true;
    }

    const uint32_t bit = UINT32_C(1) << (unsigned int)gate->initial_level;
    return (gate->allowed_levels & ~DRV8701_IDRIVE_MASK) == 0U &&
           (gate->allowed_levels & bit) != 0U;
}

/* Validate physical PWM capability and its board-qualified frequency range. */
static drv8701_status_t drv8701_validate_pwm(const drv8701_config_t *config, uint32_t caps)
{
    const drv8701_port_t *port = config->port;
    const uint32_t required = drv8701_required_pwm_caps(config);

    if ((config->model == DRV8701_MODEL_E &&
         config->pwm.mode == DRV8701_PWM_DRIVE_COAST) ||
        (caps & required) != required) {
        return DRV8701_ERROR_UNSUPPORTED;
    }
    if (port->min_pwm_hz == 0U || port->min_pwm_hz > port->max_pwm_hz ||
        port->max_pwm_hz > DRV8701_PWM_MAX_HZ ||
        config->pwm.frequency_hz < port->min_pwm_hz ||
        config->pwm.frequency_hz > port->max_pwm_hz) {
        return DRV8701_ERROR_OUT_OF_RANGE;
    }
    return DRV8701_OK;
}

/* Check the complete configuration without touching hardware or the handle. */
static drv8701_status_t drv8701_validate_config(const drv8701_config_t *config, uint32_t caps)
{
    const drv8701_port_ops_t *ops = &config->port->ops;

    if (!drv8701_enums_valid(config) || !drv8701_required_ops_valid(ops) ||
        !drv8701_optional_ops_valid(ops, caps)) {
        return DRV8701_ERROR_INVALID_ARG;
    }
    if (!config->allow_unmonitored_fault && (caps & DRV8701_CAP_FAULT_INPUT) == 0U) {
        return DRV8701_ERROR_UNSUPPORTED;
    }
    if (((caps & DRV8701_CAP_SYNC_ADC) != 0U && (caps & DRV8701_CAP_CURRENT_SENSE) == 0U) ||
        ((caps & DRV8701_CAP_DUAL_PWM) != 0U &&
         (caps & (DRV8701_CAP_PWM_PIN1 | DRV8701_CAP_PWM_PIN2)) !=
         (DRV8701_CAP_PWM_PIN1 | DRV8701_CAP_PWM_PIN2))) {
        return DRV8701_ERROR_INVALID_ARG;
    }
    if (!drv8701_timing_valid(&config->timing, caps) ||
        !drv8701_current_valid(&config->current, caps) ||
        !drv8701_gate_valid(&config->gate, caps)) {
        return DRV8701_ERROR_OUT_OF_RANGE;
    }
    return drv8701_validate_pwm(config, caps);
}

/* Initialize all scalar and pointer members using C semantic zero initialization. */
static void drv8701_prepare_handle(
    drv8701_handle_t *handle,
    const drv8701_config_t *config,
    uint32_t caps
)
{
    const drv8701_config_t saved = *config;

    *handle = (drv8701_handle_t){0};
    handle->config = saved;
    handle->runtime.capabilities = caps;
    handle->runtime.snapshot.state = DRV8701_STATE_SLEEPING;
    handle->runtime.snapshot.bridge = DRV8701_BRIDGE_DISABLED;
    handle->runtime.snapshot.pwm_mode = saved.pwm.mode;
    handle->runtime.snapshot.pwm_frequency_hz = saved.pwm.frequency_hz;
    handle->runtime.snapshot.vref_uv = saved.current.initial_vref_uv;
    handle->runtime.snapshot.idrive = saved.gate.initial_level;
}

/* Establish the non-driving pin pair and start the sleep guard after the write. */
static drv8701_status_t drv8701_start_initial_sleep(drv8701_handle_t *handle)
{
    const drv8701_port_t *port = handle->config.port;
    const drv8701_bridge_output_t output = drv8701_initial_output(&handle->config);

    if (port->ops.set_sleep(port->context, false) != DRV8701_PORT_OK ||
        port->ops.apply_bridge(port->context, &output) != DRV8701_PORT_OK) {
        return drv8701_lifecycle_error(handle);
    }

    handle->runtime.state_deadline_us = port->ops.get_time_us(port->context) +
                                        handle->config.timing.sleep_us;
    return DRV8701_PENDING;
}

drv8701_status_t drv8701_init(drv8701_handle_t *handle, const drv8701_config_t *config)
{
    if (handle == NULL || config == NULL || config->port == NULL) {
        return DRV8701_ERROR_INVALID_ARG;
    }
    if (handle->runtime.initialized) {
        return DRV8701_ERROR_INVALID_STATE;
    }

    const uint32_t caps = drv8701_effective_caps(config->port);
    const drv8701_status_t status = drv8701_validate_config(config, caps);

    if (status != DRV8701_OK) {
        return status;
    }

    drv8701_prepare_handle(handle, config, caps);
    const drv8701_port_t *port = handle->config.port;

    /* A failed claim must leave resources releasable; preserve ownership for cleanup. */
    handle->runtime.initialized = true;
    if (port->ops.init(port->context) != DRV8701_PORT_OK) {
        return drv8701_lifecycle_error(handle);
    }

    return drv8701_start_initial_sleep(handle);
}

/* =========================================================================
 * API 02: drv8701_deinit
 * ========================================================================= */

/* Disarm the optional conversion source without waiting for completion. */
static bool drv8701_quiesce_adc(drv8701_handle_t *handle)
{
#if DRV8701_CFG_ENABLE_CURRENT_SENSE
    const drv8701_port_t *port = handle->config.port;

    if ((handle->runtime.capabilities & DRV8701_CAP_CURRENT_SENSE) != 0U &&
        port->ops.cancel_adc(port->context) != DRV8701_PORT_OK) {
        return false;
    }
    handle->adc_pending = false;
#else
    (void)handle;
#endif
    return true;
}

drv8701_status_t drv8701_deinit(drv8701_handle_t *handle)
{
    if (handle == NULL) {
        return DRV8701_ERROR_INVALID_ARG;
    }
    if (!handle->runtime.initialized) {
        return DRV8701_ERROR_NOT_INITIALIZED;
    }
    if (handle->runtime.processing) {
        return DRV8701_ERROR_INVALID_STATE;
    }

    const drv8701_port_t *port = handle->config.port;

    if (port->ops.force_disable(port->context) != DRV8701_PORT_OK ||
        !drv8701_quiesce_adc(handle)) {
        return drv8701_lifecycle_error(handle);
    }
    if (port->ops.deinit(port->context) != DRV8701_PORT_OK) {
        return drv8701_lifecycle_error(handle);
    }

    /* Successful port release guarantees that no producer can access this storage. */
    *handle = (drv8701_handle_t){0};
    return DRV8701_OK;
}
