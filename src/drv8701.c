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
#define DRV8701_IRQ_ARMED UINT32_C(1)
#define DRV8701_IRQ_ASSERT UINT32_C(2)
#define DRV8701_IRQ_RELEASE UINT32_C(4)
#define DRV8701_IRQ_SNS UINT32_C(8)
#define DRV8701_IRQ_SNS_ASSERT UINT32_C(16)
#define DRV8701_IRQ_SNS_RELEASE UINT32_C(32)
#define DRV8701_DRIVE_HISTORY UINT32_C(1)
#define DRV8701_IRQ_ADC UINT32_C(64)
#define DRV8701_IRQ_READY_OBSERVE UINT32_C(128)
#define DRV8701_IRQ_RAW_ASSERT UINT32_C(256)
#define DRV8701_IRQ_MONITOR_MASK (DRV8701_IRQ_ARMED | DRV8701_IRQ_READY_OBSERVE)
#define DRV8701_ANALOG_RETRY_US UINT32_C(100)
#define DRV8701_CURRENT_SCALE UINT64_C(1000000)

_Static_assert(DRV8701_DUTY_MAX <= UINT16_MAX, "Duty must fit uint16_t");
_Static_assert(DRV8701_EVENT_ERROR < 32, "Notification flags must fit uint32_t");

/* Requires the port critical section; used by command admission and polling. */
static void drv8701_observe_ready_fault_locked(drv8701_handle_t *handle,
                                               bool active, uint32_t timestamp_us);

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

/* Mark a coalesced notification without allocating a queue. */
static void drv8701_mark(drv8701_handle_t *handle, drv8701_event_type_t event)
{
#if DRV8701_CFG_ENABLE_CALLBACKS
    if (handle->config.callback != NULL) {
        handle->runtime.notification_flags |= UINT32_C(1) << (unsigned int)event;
    }
#else
    (void)handle;
    (void)event;
#endif
}

/* Announce pending work without depending on successful external delivery. */
static void drv8701_notify(const drv8701_handle_t *handle)
{
    const drv8701_port_t *port = handle->config.port;

    if (port->ops.notify_work != NULL) {
        port->ops.notify_work(port->context);
    }
}

/* Compare modulo timestamps within the documented half-range. */
static bool drv8701_due(uint32_t now, uint32_t deadline)
{
    return (uint32_t)(now - deadline) <= DRV8701_INTERVAL_MAX_US;
}

/* Retire ADC ownership before cancellation; late IRQ completions are discarded. */
static bool drv8701_quiesce_adc(drv8701_handle_t *handle)
{
#if DRV8701_CFG_ENABLE_CURRENT_SENSE
    const drv8701_port_t *port = handle->config.port;
    const drv8701_critical_token_t token = port->ops.critical_enter(port->context);
    handle->adc_pending = false;
    handle->irq.flags &= ~DRV8701_IRQ_ADC;
    port->ops.critical_exit(port->context, token);

    if ((handle->runtime.capabilities & DRV8701_CAP_CURRENT_SENSE) != 0U) {
        return port->ops.cancel_adc(port->context) == DRV8701_PORT_OK;
    }
#else
    (void)handle;
#endif
    return true;
}

/* Preserve the error and inhibit information if a lifecycle operation fails. */
static drv8701_status_t drv8701_lifecycle_error(drv8701_handle_t *handle)
{
    const drv8701_port_t *port = handle->config.port;
    const bool failed = port->ops.force_disable(port->context) != DRV8701_PORT_OK;
    const drv8701_critical_token_t token = port->ops.critical_enter(port->context);

    handle->irq.flags &= ~DRV8701_IRQ_MONITOR_MASK;
    handle->irq.fault.input_known = false;
    handle->irq.fault.latched = true;
    handle->irq.fault.disable_failed |= failed;
#if DRV8701_CFG_ENABLE_CURRENT_SENSE
    handle->adc_pending = false;
    handle->irq.flags &= ~DRV8701_IRQ_ADC;
#endif
    handle->runtime.snapshot.fault = handle->irq.fault;
    handle->runtime.snapshot.state = DRV8701_STATE_ERROR;
    handle->runtime.snapshot.bridge = DRV8701_BRIDGE_DISABLED;
    handle->runtime.snapshot.last_error = DRV8701_ERROR_PORT;
    handle->runtime.snapshot.duty = 0U;
    handle->runtime.snapshot.analog_applied = false;
    handle->runtime.snapshot.current_limiting_known = false;
    handle->runtime.target_bridge = DRV8701_BRIDGE_DISABLED;
    handle->runtime.target_duty = 0U;
    handle->runtime.snapshot.reversal_pending = false;
    port->ops.critical_exit(port->context, token);

    drv8701_mark(handle, DRV8701_EVENT_ERROR);
    drv8701_mark(handle, DRV8701_EVENT_STATE_CHANGED);
    drv8701_notify(handle);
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

/* Return the fixed-point product of amplifier gain and shunt resistance. */
static uint64_t drv8701_sense_product(const drv8701_current_config_t *current)
{
    return (uint64_t)current->shunt_uohm * current->amplifier_gain_milli;
}

/* Verify the nominal threshold without overflowing a 64-bit multiplication. */
static bool drv8701_vref_valid(const drv8701_current_config_t *current, uint32_t uv)
{
    const int64_t delta = (int64_t)uv - current->amplifier_offset_uv;
    const uint64_t product = drv8701_sense_product(current);

    if (uv < DRV8701_VREF_MIN_UV || uv > UINT32_C(5200000) ||
        uv > current->max_vref_uv ||
        delta <= 0 || product == 0U || current->max_current_ma == 0U) {
        return false;
    }

    const uint64_t numerator = (uint64_t)delta * DRV8701_CURRENT_SCALE;
    /* numerator fits uint64_t even for the full uint32_t/int32_t input range. */
    const uint64_t quotient = numerator / product;
    return quotient < current->max_current_ma ||
           (quotient == current->max_current_ma && numerator % product == 0U);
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
        return current->max_vref_uv <= UINT32_C(5200000) &&
               drv8701_vref_valid(current, current->initial_vref_uv);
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
    if ((!config->allow_unmonitored_fault || config->external_ready_fault_qualification) &&
        (caps & DRV8701_CAP_FAULT_INPUT) == 0U) {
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
    drv8701_notify(handle);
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

    const drv8701_critical_token_t token = port->ops.critical_enter(port->context);
    handle->irq.flags &= ~DRV8701_IRQ_MONITOR_MASK;
    handle->irq.fault.input_known = false;
    const bool disabled = port->ops.force_disable(port->context) == DRV8701_PORT_OK;
    handle->irq.fault.disable_failed |= !disabled;
    port->ops.critical_exit(port->context, token);

    if (!disabled || !drv8701_quiesce_adc(handle)) {
        return drv8701_lifecycle_error(handle);
    }
    if (port->ops.deinit(port->context) != DRV8701_PORT_OK) {
        return drv8701_lifecycle_error(handle);
    }

    /* Successful port release guarantees that no producer can access this storage. */
    *handle = (drv8701_handle_t){0};
    return DRV8701_OK;
}

/* =========================================================================
 * API 03: drv8701_sleep
 * ========================================================================= */

/* Reject invalid owner calls before accessing the port. */
static drv8701_status_t drv8701_owner(const drv8701_handle_t *handle)
{
    if (handle == NULL) {
        return DRV8701_ERROR_INVALID_ARG;
    }
    if (!handle->runtime.initialized) {
        return DRV8701_ERROR_NOT_INITIALIZED;
    }
    return handle->runtime.processing ? DRV8701_ERROR_INVALID_STATE : DRV8701_OK;
}

/* Clear the drive target and all pending reversal work. */
static void drv8701_cancel_motion(drv8701_handle_t *handle)
{
    handle->runtime.target_bridge = DRV8701_BRIDGE_DISABLED;
    handle->runtime.target_duty = 0U;
    handle->runtime.snapshot.reversal_pending = false;
}

/* Update lifecycle state and report the transition on the next process pass. */
static void drv8701_change_state(drv8701_handle_t *handle, drv8701_state_t state)
{
    if (handle->runtime.snapshot.state != state) {
        handle->runtime.snapshot.state = state;
        drv8701_mark(handle, DRV8701_EVENT_STATE_CHANGED);
    }
}

/* Record a commanded non-driving output after a successful inhibit. */
static void drv8701_disabled(drv8701_handle_t *handle)
{
    drv8701_cancel_motion(handle);
    /* Preserve last energized direction across sleep/recovery: a short sleep
     * does not prove the load is stationary. */
    handle->runtime.snapshot.bridge = DRV8701_BRIDGE_DISABLED;
    handle->runtime.snapshot.duty = 0U;
    handle->runtime.snapshot.analog_applied = false;
    handle->runtime.snapshot.current_limiting_known = false;
    drv8701_mark(handle, DRV8701_EVENT_BRIDGE_CHANGED);
}

/* Disarm fault interpretation during commanded sleep, preserving the latch. */
static drv8701_status_t drv8701_enter_sleep(drv8701_handle_t *handle)
{
    const drv8701_port_t *port = handle->config.port;
    const drv8701_critical_token_t token = port->ops.critical_enter(port->context);

    handle->irq.flags &= ~DRV8701_IRQ_MONITOR_MASK;
    handle->irq.fault.input_known = false;
    const drv8701_port_status_t status = port->ops.set_sleep(port->context, false);
    port->ops.critical_exit(port->context, token);

    if (status != DRV8701_PORT_OK || !drv8701_quiesce_adc(handle)) {
        return drv8701_lifecycle_error(handle);
    }

    drv8701_disabled(handle);
    handle->runtime.state_deadline_us = port->ops.get_time_us(port->context) +
                                        handle->config.timing.sleep_us;
    return DRV8701_PENDING;
}

drv8701_status_t drv8701_sleep(drv8701_handle_t *handle)
{
    const drv8701_status_t status = drv8701_owner(handle);

    if (status != DRV8701_OK) {
        return status;
    }
    switch (handle->runtime.snapshot.state) {
        case DRV8701_STATE_SLEEP: return DRV8701_OK;
        case DRV8701_STATE_SLEEPING: return DRV8701_PENDING;
        case DRV8701_STATE_ERROR:
        case DRV8701_STATE_FAULT:
        case DRV8701_STATE_RECOVERING: return DRV8701_ERROR_INVALID_STATE;
        default: break;
    }
    const drv8701_status_t result = drv8701_enter_sleep(handle);
    if (result == DRV8701_PENDING) {
        drv8701_change_state(handle, DRV8701_STATE_SLEEPING);
        drv8701_notify(handle);
    }
    return result;
}

/* =========================================================================
 * API 04: drv8701_wake_up
 * =========================================================================
 * TI SLVSCX5B section 6.5: wait for tWAKE after raising nSLEEP.
 */

/* Read the independent latch with all ISR writers excluded. */
static drv8701_fault_info_t drv8701_fault_copy(const drv8701_handle_t *handle)
{
    const drv8701_port_t *port = handle->config.port;
    const drv8701_critical_token_t token = port->ops.critical_enter(port->context);
    const drv8701_fault_info_t fault = handle->irq.fault;

    port->ops.critical_exit(port->context, token);
    return fault;
}

/* Set neutral pins before raising nSLEEP; never replay a previous drive. */
static drv8701_status_t drv8701_begin_wake(drv8701_handle_t *handle, bool recovery)
{
    const drv8701_port_t *port = handle->config.port;
    drv8701_bridge_output_t output = drv8701_initial_output(&handle->config);
    output.frequency_hz = handle->runtime.snapshot.pwm_frequency_hz;
    const drv8701_critical_token_t token = port->ops.critical_enter(port->context);

    if ((!recovery && handle->irq.fault.latched) ||
        (handle->irq.flags & DRV8701_IRQ_ASSERT) != 0U) {
        port->ops.critical_exit(port->context, token);
        return DRV8701_ERROR_FAULT_ACTIVE;
    }

    const bool ok = port->ops.apply_bridge(port->context, &output) == DRV8701_PORT_OK &&
                    port->ops.set_sleep(port->context, true) == DRV8701_PORT_OK;
    if (ok) {
        handle->irq.flags |= DRV8701_IRQ_ARMED;
        handle->irq.fault.input_known = false;
    }
    port->ops.critical_exit(port->context, token);

    if (!ok) {
        return drv8701_lifecycle_error(handle);
    }

    handle->runtime.vref_restored = false;
    handle->runtime.idrive_restored = false;
    handle->runtime.state_deadline_us = port->ops.get_time_us(port->context) +
                                        handle->config.timing.wakeup_us;
    return DRV8701_PENDING;
}

drv8701_status_t drv8701_wake_up(drv8701_handle_t *handle)
{
    const drv8701_status_t status = drv8701_owner(handle);
    if (status != DRV8701_OK) {
        return status;
    }
    if (drv8701_fault_copy(handle).latched) {
        return DRV8701_ERROR_FAULT_ACTIVE;
    }
    if (handle->runtime.snapshot.state == DRV8701_STATE_READY) {
        return DRV8701_OK;
    }
    if (handle->runtime.snapshot.state == DRV8701_STATE_WAKING) {
        return DRV8701_ERROR_BUSY;
    }
    if (handle->runtime.snapshot.state != DRV8701_STATE_SLEEP) {
        return DRV8701_ERROR_INVALID_STATE;
    }

    const drv8701_status_t result = drv8701_begin_wake(handle, false);
    if (result == DRV8701_PENDING) {
        const drv8701_port_t *port = handle->config.port;
        handle->runtime.recovery_deadline_us = port->ops.get_time_us(port->context) +
                                              handle->config.timing.recovery_timeout_us;
        handle->runtime.snapshot.analog_applied = false;
        drv8701_change_state(handle, DRV8701_STATE_WAKING);
        drv8701_notify(handle);
    }
    return result;
}

/* =========================================================================
 * API 05: drv8701_drive
 * =========================================================================
 * TI SLVSCX5B tables 1-4. Duty always denotes the drive interval.
 */

/* Require READY and check the ISR latch, not only the owner snapshot. */
static drv8701_status_t drv8701_ready(const drv8701_handle_t *handle)
{
    const drv8701_status_t status = drv8701_owner(handle);
    if (status != DRV8701_OK) {
        return status;
    }
    if (drv8701_fault_copy(handle).latched) {
        return DRV8701_ERROR_FAULT_ACTIVE;
    }
    return handle->runtime.snapshot.state == DRV8701_STATE_READY ?
           DRV8701_OK : DRV8701_ERROR_INVALID_STATE;
}

/* Encode static inactive states; E half-bridge PH must remain low. */
static drv8701_bridge_output_t drv8701_neutral(
    const drv8701_handle_t *handle,
    drv8701_bridge_state_t state
)
{
    drv8701_bridge_output_t out = drv8701_initial_output(&handle->config);
    out.frequency_hz = handle->runtime.snapshot.pwm_frequency_hz;

    if (state == DRV8701_BRIDGE_BRAKE && handle->config.model == DRV8701_MODEL_P) {
        out.pin1 = DRV8701_PIN_HIGH;
        out.pin2 = DRV8701_PIN_HIGH;
    }
    return out;
}

/* Convert duty endpoints into constant logic levels, not timer corner cases. */
static drv8701_pin_mode_t drv8701_pwm_pin(uint16_t duty, bool active_high)
{
    if (duty == 0U) {
        return active_high ? DRV8701_PIN_LOW : DRV8701_PIN_HIGH;
    }
    if (duty == DRV8701_DUTY_MAX) {
        return active_high ? DRV8701_PIN_HIGH : DRV8701_PIN_LOW;
    }
    return active_high ? DRV8701_PIN_PWM_ACTIVE_HIGH : DRV8701_PIN_PWM_ACTIVE_LOW;
}

/* Encode P full/half bridge with exactly one modulated pin. */
static void drv8701_encode_p(
    const drv8701_handle_t *handle,
    drv8701_direction_t direction,
    drv8701_bridge_output_t *out
)
{
    const bool forward = handle->config.topology == DRV8701_TOPOLOGY_FULL_BRIDGE &&
                         direction == DRV8701_DIRECTION_FORWARD;
    const bool brake = handle->runtime.snapshot.pwm_mode == DRV8701_PWM_DRIVE_BRAKE;
    const drv8701_pin_mode_t pwm = drv8701_pwm_pin(out->duty, !brake);

    if (forward) {
        out->pin1 = brake ? DRV8701_PIN_HIGH : pwm;
        out->pin2 = brake ? pwm : DRV8701_PIN_LOW;
    } else {
        out->pin1 = brake ? pwm : DRV8701_PIN_LOW;
        out->pin2 = brake ? DRV8701_PIN_HIGH : pwm;
    }
}

/* Encode drive without allowing an invalid half-bridge pin combination. */
static drv8701_bridge_output_t drv8701_encode_drive(
    const drv8701_handle_t *handle,
    drv8701_direction_t direction,
    uint16_t duty
)
{
    drv8701_bridge_output_t out = drv8701_neutral(handle, DRV8701_BRIDGE_COAST);
    out.duty = duty;

    if (handle->config.model == DRV8701_MODEL_E) {
        out.pin1 = handle->config.topology == DRV8701_TOPOLOGY_FULL_BRIDGE &&
                   direction == DRV8701_DIRECTION_FORWARD ?
                   DRV8701_PIN_HIGH : DRV8701_PIN_LOW;
        out.pin2 = drv8701_pwm_pin(duty, true);
    } else {
        drv8701_encode_p(handle, direction, &out);
    }
    return out;
}

/* Apply a bridge write atomically with the software fault admission check. */
static drv8701_status_t drv8701_apply(
    drv8701_handle_t *handle,
    const drv8701_bridge_output_t *output,
    drv8701_bridge_state_t state
)
{
    const drv8701_port_t *port = handle->config.port;
    const drv8701_critical_token_t token = port->ops.critical_enter(port->context);

    if (handle->irq.fault.latched) {
        port->ops.critical_exit(port->context, token);
        return DRV8701_ERROR_FAULT_ACTIVE;
    }

    if ((handle->runtime.capabilities & DRV8701_CAP_FAULT_INPUT) != 0U) {
        bool active = false;
        if (port->ops.read_fault(port->context, &active) != DRV8701_PORT_OK) {
            port->ops.critical_exit(port->context, token);
            return drv8701_lifecycle_error(handle);
        }
        if ((handle->irq.flags & DRV8701_IRQ_READY_OBSERVE) != 0U) {
            drv8701_observe_ready_fault_locked(handle, active,
                                              port->ops.get_time_us(port->context));
            if (active && output->duty != 0U) {
                port->ops.critical_exit(port->context, token);
                return DRV8701_ERROR_BUSY; /* New drive not accepted. */
            }
        } else if (active) {
            port->ops.critical_exit(port->context, token);
            drv8701_on_fault(handle, true, port->ops.get_time_us(port->context));
            return DRV8701_ERROR_FAULT_ACTIVE;
        }
    }
    const drv8701_port_status_t status = port->ops.apply_bridge(port->context, output);
    const bool externally_qualified =
        (handle->irq.flags & DRV8701_IRQ_READY_OBSERVE) != 0U;
    port->ops.critical_exit(port->context, token);
    if (status == DRV8701_PORT_BUSY && externally_qualified && output->duty != 0U) {
        return DRV8701_ERROR_BUSY; /* Port rejected without any side effect. */
    }
    if (status != DRV8701_PORT_OK) {
        return drv8701_lifecycle_error(handle);
    }

    handle->runtime.snapshot.bridge = state;
    handle->runtime.snapshot.duty = output->duty;
    drv8701_mark(handle, DRV8701_EVENT_BRIDGE_CHANGED);
    return DRV8701_OK;
}

/* Select the inactive interval for a zero-drive or reversal command. */
static drv8701_bridge_state_t drv8701_inactive(const drv8701_handle_t *handle)
{
    return handle->runtime.snapshot.pwm_mode == DRV8701_PWM_DRIVE_BRAKE ?
           DRV8701_BRIDGE_BRAKE : DRV8701_BRIDGE_COAST;
}

/* Apply a target and record the last energized direction only on success. */
static drv8701_status_t drv8701_apply_drive(
    drv8701_handle_t *handle,
    drv8701_direction_t direction,
    uint16_t duty
)
{
    const drv8701_bridge_output_t out = drv8701_encode_drive(handle, direction, duty);
    const drv8701_bridge_state_t drive = direction == DRV8701_DIRECTION_FORWARD ?
        DRV8701_BRIDGE_FORWARD : DRV8701_BRIDGE_REVERSE;
    const drv8701_status_t status = drv8701_apply(handle, &out,
        duty == 0U ? drv8701_inactive(handle) : drive);

    if (status == DRV8701_OK) {
        handle->runtime.target_bridge = drive;
        handle->runtime.target_direction = direction;
        handle->runtime.target_duty = duty;
        if (duty != 0U) {
            handle->runtime.snapshot.direction = direction;
            handle->runtime.pending_flags |= DRV8701_DRIVE_HISTORY;
        }
    }
    return status;
}

/* Start a fresh neutral dwell for every opposite nonzero drive after energizing. */
static drv8701_status_t drv8701_start_reversal(
    drv8701_handle_t *handle,
    drv8701_direction_t direction,
    uint16_t duty
)
{
    const drv8701_bridge_state_t neutral = drv8701_inactive(handle);
    const drv8701_bridge_output_t out = drv8701_neutral(handle, neutral);
    const drv8701_status_t status = drv8701_apply(handle, &out, neutral);
    if (status != DRV8701_OK) {
        return status;
    }

    const drv8701_port_t *port = handle->config.port;
    handle->runtime.target_bridge = direction == DRV8701_DIRECTION_FORWARD ?
        DRV8701_BRIDGE_FORWARD : DRV8701_BRIDGE_REVERSE;
    handle->runtime.target_direction = direction;
    handle->runtime.target_duty = duty;
    handle->runtime.snapshot.reversal_pending = true;
    handle->runtime.reversal_deadline_us = port->ops.get_time_us(port->context) +
                                           handle->config.timing.reversal_guard_us;
    return DRV8701_PENDING;
}

drv8701_status_t drv8701_drive(
    drv8701_handle_t *handle,
    drv8701_direction_t direction,
    uint16_t duty
)
{
    const drv8701_status_t status = drv8701_ready(handle);
    if (status != DRV8701_OK) {
        return status;
    }
    if (direction != DRV8701_DIRECTION_FORWARD && direction != DRV8701_DIRECTION_REVERSE) {
        return DRV8701_ERROR_INVALID_ARG;
    }
    if (duty > DRV8701_DUTY_MAX) {
        return DRV8701_ERROR_OUT_OF_RANGE;
    }
    if (direction == DRV8701_DIRECTION_REVERSE &&
        handle->config.topology == DRV8701_TOPOLOGY_HALF_BRIDGE) {
        return DRV8701_ERROR_UNSUPPORTED;
    }
    if (handle->runtime.snapshot.reversal_pending) {
        return DRV8701_ERROR_BUSY;
    }

    const bool reverse = duty != 0U &&
        (handle->runtime.pending_flags & DRV8701_DRIVE_HISTORY) != 0U &&
        direction != handle->runtime.snapshot.direction;
    const drv8701_status_t result = reverse ?
        drv8701_start_reversal(handle, direction, duty) :
        drv8701_apply_drive(handle, direction, duty);
    drv8701_notify(handle);
    return result;
}

/* =========================================================================
 * API 06: drv8701_brake
 * ========================================================================= */

/* Apply explicit neutral state and cancel any accepted pending drive. */
static drv8701_status_t drv8701_stop_at(
    drv8701_handle_t *handle,
    drv8701_bridge_state_t state
)
{
    const drv8701_bridge_output_t out = drv8701_neutral(handle, state);
    const drv8701_status_t status = drv8701_apply(handle, &out, state);
    if (status == DRV8701_OK) {
        drv8701_cancel_motion(handle);
        drv8701_notify(handle);
    }
    return status;
}

drv8701_status_t drv8701_brake(drv8701_handle_t *handle)
{
    const drv8701_status_t status = drv8701_ready(handle);
    return status == DRV8701_OK ? drv8701_stop_at(handle, DRV8701_BRIDGE_BRAKE) : status;
}

/* =========================================================================
 * API 07: drv8701_coast
 * ========================================================================= */

drv8701_status_t drv8701_coast(drv8701_handle_t *handle)
{
    const drv8701_status_t status = drv8701_ready(handle);
    if (status != DRV8701_OK) {
        return status;
    }
    if (handle->config.model != DRV8701_MODEL_P) {
        return DRV8701_ERROR_UNSUPPORTED;
    }
    return drv8701_stop_at(handle, DRV8701_BRIDGE_COAST);
}

/* =========================================================================
 * API 08: drv8701_set_duty
 * ========================================================================= */

drv8701_status_t drv8701_set_duty(drv8701_handle_t *handle, uint16_t duty)
{
    const drv8701_status_t status = drv8701_ready(handle);
    if (status != DRV8701_OK) {
        return status;
    }
    if (duty > DRV8701_DUTY_MAX) {
        return DRV8701_ERROR_OUT_OF_RANGE;
    }
    if (handle->runtime.target_bridge != DRV8701_BRIDGE_FORWARD &&
        handle->runtime.target_bridge != DRV8701_BRIDGE_REVERSE) {
        return DRV8701_ERROR_INVALID_STATE;
    }
    if (handle->runtime.snapshot.reversal_pending) {
        handle->runtime.target_duty = duty;
        return DRV8701_PENDING;
    }
    return drv8701_drive(handle, handle->runtime.target_direction, duty);
}

/* =========================================================================
 * API 09: drv8701_set_pwm_frequency
 * ========================================================================= */

/* Configuration changes must not silently energize a stored zero-duty target. */
static drv8701_status_t drv8701_configurable(const drv8701_handle_t *handle)
{
    const drv8701_status_t status = drv8701_owner(handle);
    if (status != DRV8701_OK) {
        return status;
    }
    if (drv8701_fault_copy(handle).latched) {
        return DRV8701_ERROR_FAULT_ACTIVE;
    }
    if ((handle->runtime.snapshot.state != DRV8701_STATE_SLEEP &&
         handle->runtime.snapshot.state != DRV8701_STATE_READY) ||
        handle->runtime.target_bridge == DRV8701_BRIDGE_FORWARD ||
        handle->runtime.target_bridge == DRV8701_BRIDGE_REVERSE) {
        return DRV8701_ERROR_INVALID_STATE;
    }
    return DRV8701_OK;
}

drv8701_status_t drv8701_set_pwm_frequency(drv8701_handle_t *handle, uint32_t frequency_hz)
{
    const drv8701_status_t status = drv8701_configurable(handle);
    if (status != DRV8701_OK) {
        return status;
    }
    drv8701_config_t candidate = handle->config;
    candidate.pwm.frequency_hz = frequency_hz;
    candidate.pwm.mode = handle->runtime.snapshot.pwm_mode;
    const drv8701_status_t valid = drv8701_validate_pwm(&candidate, handle->runtime.capabilities);
    if (valid != DRV8701_OK) {
        return valid;
    }
    handle->runtime.snapshot.pwm_frequency_hz = frequency_hz;
    drv8701_mark(handle, DRV8701_EVENT_PWM_CHANGED);
    drv8701_notify(handle);
    return DRV8701_OK;
}

/* =========================================================================
 * API 10: drv8701_set_pwm_mode
 * ========================================================================= */

drv8701_status_t drv8701_set_pwm_mode(drv8701_handle_t *handle, drv8701_pwm_mode_t mode)
{
    const drv8701_status_t status = drv8701_configurable(handle);
    if (status != DRV8701_OK) {
        return status;
    }
    if (mode != DRV8701_PWM_DRIVE_BRAKE && mode != DRV8701_PWM_DRIVE_COAST) {
        return DRV8701_ERROR_INVALID_ARG;
    }
    drv8701_config_t candidate = handle->config;
    candidate.pwm.frequency_hz = handle->runtime.snapshot.pwm_frequency_hz;
    candidate.pwm.mode = mode;
    const drv8701_status_t valid = drv8701_validate_pwm(&candidate, handle->runtime.capabilities);
    if (valid != DRV8701_OK) {
        return valid;
    }
    handle->runtime.snapshot.pwm_mode = mode;
    drv8701_mark(handle, DRV8701_EVENT_PWM_CHANGED);
    drv8701_notify(handle);
    return DRV8701_OK;
}


/* =========================================================================
 * API 11: drv8701_set_current_limit
 * =========================================================================
 * TI SLVSCX5B section 7.3.3, equation 1.
 */

#if DRV8701_CFG_ENABLE_VREF_CONTROL
/* Compute VREF conservatively by rounding the nominal threshold down. */
static bool drv8701_current_to_vref(
    const drv8701_current_config_t *current,
    uint32_t ma,
    uint32_t *uv
)
{
    const uint64_t product = drv8701_sense_product(current);
    if (ma == 0U || ma > current->max_current_ma || product == 0U ||
        product > UINT64_MAX / ma) {
        return false;
    }
    const uint64_t delta = (product * ma) / DRV8701_CURRENT_SCALE;
    if (delta > (uint64_t)INT64_MAX - (uint64_t)INT32_MAX) {
        return false;
    }
    const int64_t target = (int64_t)delta + current->amplifier_offset_uv;
    if (target < 0 || target > (int64_t)UINT32_MAX ||
        !drv8701_vref_valid(current, (uint32_t)target)) {
        return false;
    }
    *uv = (uint32_t)target;
    return true;
}
#endif

drv8701_status_t drv8701_set_current_limit(drv8701_handle_t *handle, uint32_t current_ma)
{
    const drv8701_status_t status = drv8701_owner(handle);
    if (status != DRV8701_OK) {
        return status;
    }
#if DRV8701_CFG_ENABLE_VREF_CONTROL
    if ((handle->runtime.capabilities & DRV8701_CAP_VREF_CONTROL) == 0U) {
        return DRV8701_ERROR_UNSUPPORTED;
    }
    uint32_t uv = 0U;
    if (!drv8701_current_to_vref(&handle->config.current, current_ma, &uv)) {
        return DRV8701_ERROR_OUT_OF_RANGE;
    }
    return drv8701_set_vref(handle, uv);
#else
    (void)current_ma;
    return DRV8701_ERROR_UNSUPPORTED;
#endif
}

/* =========================================================================
 * API 12: drv8701_set_vref
 * ========================================================================= */

#if DRV8701_CFG_ENABLE_VREF_CONTROL || DRV8701_CFG_ENABLE_IDRIVE_CONTROL
/* Require a non-driving READY instance for an analog configuration change. */
static drv8701_status_t drv8701_analog_ready(const drv8701_handle_t *handle)
{
    const drv8701_status_t status = drv8701_ready(handle);
    return status == DRV8701_OK ? drv8701_configurable(handle) : status;
}

/* Translate a port analog result without treating BUSY as an applied change. */
static drv8701_status_t drv8701_analog_result(
    drv8701_handle_t *handle,
    drv8701_port_status_t status
)
{
    if (status != DRV8701_PORT_OK && status != DRV8701_PORT_BUSY) {
        return drv8701_lifecycle_error(handle);
    }
    if (drv8701_fault_copy(handle).latched) {
        return DRV8701_ERROR_FAULT_ACTIVE;
    }
    return status == DRV8701_PORT_BUSY ? DRV8701_ERROR_BUSY : DRV8701_OK;
}
#endif

drv8701_status_t drv8701_set_vref(drv8701_handle_t *handle, uint32_t voltage_uv)
{
    const drv8701_status_t owner = drv8701_owner(handle);
    if (owner != DRV8701_OK) {
        return owner;
    }
#if DRV8701_CFG_ENABLE_VREF_CONTROL
    if ((handle->runtime.capabilities & DRV8701_CAP_VREF_CONTROL) == 0U) {
        return DRV8701_ERROR_UNSUPPORTED;
    }
    const drv8701_status_t admission = drv8701_analog_ready(handle);
    if (admission != DRV8701_OK) {
        return admission;
    }
    if (!drv8701_vref_valid(&handle->config.current, voltage_uv)) {
        return DRV8701_ERROR_OUT_OF_RANGE;
    }

    const drv8701_port_t *port = handle->config.port;
    const drv8701_critical_token_t token = port->ops.critical_enter(port->context);
    const drv8701_port_status_t status = handle->irq.fault.latched ? DRV8701_PORT_BUSY :
        port->ops.write_vref(port->context, voltage_uv);
    port->ops.critical_exit(port->context, token);
    const drv8701_status_t result = drv8701_analog_result(handle, status);
    if (status == DRV8701_PORT_OK) {
        handle->runtime.snapshot.vref_uv = voltage_uv;
        drv8701_mark(handle, DRV8701_EVENT_CURRENT_LIMIT_CHANGED);
        drv8701_notify(handle);
    }
    return result;
#else
    (void)voltage_uv;
    return DRV8701_ERROR_UNSUPPORTED;
#endif
}

/* =========================================================================
 * API 13: drv8701_set_idrive
 * =========================================================================
 * TI SLVSCX5B section 7.3.6, table 5.
 */

drv8701_status_t drv8701_set_idrive(drv8701_handle_t *handle, drv8701_idrive_t idrive)
{
    const drv8701_status_t owner = drv8701_owner(handle);
    if (owner != DRV8701_OK) {
        return owner;
    }
#if DRV8701_CFG_ENABLE_IDRIVE_CONTROL
    if ((handle->runtime.capabilities & DRV8701_CAP_IDRIVE_CONTROL) == 0U) {
        return DRV8701_ERROR_UNSUPPORTED;
    }
    if ((unsigned int)idrive > (unsigned int)DRV8701_IDRIVE_150MA) {
        return DRV8701_ERROR_INVALID_ARG;
    }
    if ((handle->config.gate.allowed_levels &
         (UINT32_C(1) << (unsigned int)idrive)) == 0U) {
        return DRV8701_ERROR_OUT_OF_RANGE;
    }
    const drv8701_status_t admission = drv8701_analog_ready(handle);
    if (admission != DRV8701_OK) {
        return admission;
    }

    const drv8701_port_t *port = handle->config.port;
    const drv8701_critical_token_t token = port->ops.critical_enter(port->context);
    const drv8701_port_status_t status = handle->irq.fault.latched ? DRV8701_PORT_BUSY :
        port->ops.write_idrive(port->context, idrive);
    port->ops.critical_exit(port->context, token);
    const drv8701_status_t result = drv8701_analog_result(handle, status);
    if (status == DRV8701_PORT_OK) {
        handle->runtime.snapshot.idrive = idrive;
        drv8701_mark(handle, DRV8701_EVENT_IDRIVE_CHANGED);
        drv8701_notify(handle);
    }
    return result;
#else
    (void)idrive;
    return DRV8701_ERROR_UNSUPPORTED;
#endif
}

/* =========================================================================
 * API 14: drv8701_request_current
 * ========================================================================= */

#if DRV8701_CFG_ENABLE_CURRENT_SENSE
/* Reserve an acquisition token before arming hardware; exclude completion races. */
static drv8701_port_status_t drv8701_start_sample(drv8701_handle_t *handle)
{
    const drv8701_port_t *port = handle->config.port;
    const drv8701_critical_token_t token = port->ops.critical_enter(port->context);
    if (handle->irq.fault.latched || handle->adc_pending) {
        port->ops.critical_exit(port->context, token);
        return DRV8701_PORT_BUSY;
    }

    handle->adc_request_id++;
    handle->irq.flags &= ~DRV8701_IRQ_ADC;
    handle->adc_pending = true;
    handle->adc_deadline_us = port->ops.get_time_us(port->context) +
                              handle->config.timing.adc_timeout_us;
    const drv8701_port_status_t status =
        port->ops.start_adc(port->context, handle->adc_request_id);
    if (status != DRV8701_PORT_PENDING) {
        handle->adc_pending = false;
    }
    port->ops.critical_exit(port->context, token);
    return status;
}
#endif

drv8701_status_t drv8701_request_current(drv8701_handle_t *handle)
{
    const drv8701_status_t owner = drv8701_owner(handle);
    if (owner != DRV8701_OK) {
        return owner;
    }
#if DRV8701_CFG_ENABLE_CURRENT_SENSE
    if ((handle->runtime.capabilities & DRV8701_CAP_CURRENT_SENSE) == 0U) {
        return DRV8701_ERROR_UNSUPPORTED;
    }
    const drv8701_status_t admission = drv8701_ready(handle);
    if (admission != DRV8701_OK) {
        return admission;
    }
    const drv8701_port_status_t status = drv8701_start_sample(handle);
    if (status == DRV8701_PORT_PENDING) {
        drv8701_notify(handle);
        return DRV8701_PENDING;
    }
    if (drv8701_fault_copy(handle).latched) {
        return DRV8701_ERROR_FAULT_ACTIVE;
    }
    return status == DRV8701_PORT_BUSY ? DRV8701_ERROR_BUSY :
           drv8701_lifecycle_error(handle);
#else
    return DRV8701_ERROR_UNSUPPORTED;
#endif
}

/* =========================================================================
 * API 15: drv8701_get_current
 * ========================================================================= */

drv8701_status_t drv8701_get_current(
    const drv8701_handle_t *handle,
    drv8701_current_sample_t *sample
)
{
    if (handle == NULL || sample == NULL) {
        return DRV8701_ERROR_INVALID_ARG;
    }
    if (!handle->runtime.initialized) {
        return DRV8701_ERROR_NOT_INITIALIZED;
    }
#if DRV8701_CFG_ENABLE_CURRENT_SENSE
    if ((handle->runtime.capabilities & DRV8701_CAP_CURRENT_SENSE) == 0U) {
        return DRV8701_ERROR_UNSUPPORTED;
    }
    if (!handle->current_available) {
        return DRV8701_ERROR_NO_DATA;
    }
    *sample = handle->current;
    return DRV8701_OK;
#else
    return DRV8701_ERROR_UNSUPPORTED;
#endif
}

/* =========================================================================
 * API 16: drv8701_get_fault
 * ========================================================================= */

drv8701_status_t drv8701_get_fault(const drv8701_handle_t *handle, drv8701_fault_info_t *fault)
{
    if (handle == NULL || fault == NULL) {
        return DRV8701_ERROR_INVALID_ARG;
    }
    if (!handle->runtime.initialized) {
        return DRV8701_ERROR_NOT_INITIALIZED;
    }
    *fault = drv8701_fault_copy(handle);
    return DRV8701_OK;
}

/* =========================================================================
 * API 17: drv8701_recover
 * ========================================================================= */

drv8701_status_t drv8701_recover(drv8701_handle_t *handle)
{
    const drv8701_status_t status = drv8701_owner(handle);
    if (status != DRV8701_OK) {
        return status;
    }
    if (handle->runtime.snapshot.state == DRV8701_STATE_RECOVERING) {
        return DRV8701_ERROR_BUSY;
    }
    if (handle->runtime.snapshot.state != DRV8701_STATE_FAULT) {
        return DRV8701_ERROR_INVALID_STATE;
    }

    const drv8701_status_t result = drv8701_enter_sleep(handle);
    if (result == DRV8701_PENDING) {
        const drv8701_port_t *port = handle->config.port;
        handle->runtime.recovery_waking = false;
        handle->runtime.recovery_deadline_us = port->ops.get_time_us(port->context) +
                                              handle->config.timing.recovery_timeout_us;
        drv8701_change_state(handle, DRV8701_STATE_RECOVERING);
        drv8701_notify(handle);
    }
    return result;
}

/* =========================================================================
 * API 18: drv8701_get_snapshot
 * ========================================================================= */

drv8701_status_t drv8701_get_snapshot(
    const drv8701_handle_t *handle,
    drv8701_snapshot_t *snapshot
)
{
    if (handle == NULL || snapshot == NULL) {
        return DRV8701_ERROR_INVALID_ARG;
    }
    if (!handle->runtime.initialized) {
        return DRV8701_ERROR_NOT_INITIALIZED;
    }
    *snapshot = handle->runtime.snapshot;
    snapshot->fault = drv8701_fault_copy(handle);
    /* Lifecycle is the owner state. Overlay a newly asserted safety inhibit. */
    if (snapshot->fault.latched) {
        snapshot->bridge = DRV8701_BRIDGE_DISABLED;
        snapshot->duty = 0U;
        snapshot->analog_applied = false;
        snapshot->current_limiting_known = false;
        snapshot->reversal_pending = false;
    }
    return DRV8701_OK;
}

/* =========================================================================
 * API 19: drv8701_get_capabilities
 * ========================================================================= */

uint32_t drv8701_get_capabilities(const drv8701_handle_t *handle)
{
    return handle != NULL && handle->runtime.initialized ? handle->runtime.capabilities : 0U;
}

/* =========================================================================
 * API 21: drv8701_has_pending
 * ========================================================================= */

bool drv8701_has_pending(const drv8701_handle_t *handle)
{
    if (handle == NULL || !handle->runtime.initialized) {
        return false;
    }
    const drv8701_port_t *port = handle->config.port;
    const drv8701_critical_token_t token = port->ops.critical_enter(port->context);
    const bool irq = (handle->irq.flags & ~DRV8701_IRQ_MONITOR_MASK) != 0U;
    port->ops.critical_exit(port->context, token);

    uint32_t deadline = 0U;
    return irq || handle->runtime.notification_flags != 0U ||
           (drv8701_next_deadline(handle, &deadline) &&
            drv8701_due(port->ops.get_time_us(port->context), deadline));
}

/* =========================================================================
 * API 22: drv8701_next_deadline
 * ========================================================================= */

/* Order overdue and future deadlines relative to the same clock observation. */
static void drv8701_select_deadline(
    uint32_t now,
    uint32_t candidate,
    uint32_t *selected,
    bool *found
)
{
    const bool due = drv8701_due(now, candidate);
    const bool selected_due = drv8701_due(now, *selected);
    if (!*found || (due && !selected_due) ||
        (due && selected_due && (uint32_t)(now - candidate) > (uint32_t)(now - *selected)) ||
        (!due && !selected_due &&
         (uint32_t)(candidate - now) < (uint32_t)(*selected - now))) {
        *selected = candidate;
        *found = true;
    }
}

bool drv8701_next_deadline(const drv8701_handle_t *handle, uint32_t *deadline_us)
{
    if (handle == NULL || deadline_us == NULL || !handle->runtime.initialized) {
        return false;
    }
    const drv8701_runtime_t *rt = &handle->runtime;
    const drv8701_port_t *port = handle->config.port;
    const uint32_t now = port->ops.get_time_us(port->context);
    uint32_t selected = 0U;
    bool found = false;

    if (rt->snapshot.state == DRV8701_STATE_SLEEPING ||
        rt->snapshot.state == DRV8701_STATE_WAKING ||
        rt->snapshot.state == DRV8701_STATE_RECOVERING) {
        drv8701_select_deadline(now, rt->state_deadline_us, &selected, &found);
    }
    if (rt->snapshot.state == DRV8701_STATE_RECOVERING) {
        drv8701_select_deadline(now, rt->recovery_deadline_us, &selected, &found);
    }
    if (rt->snapshot.reversal_pending) {
        drv8701_select_deadline(now, rt->reversal_deadline_us, &selected, &found);
    }
    if (rt->snapshot.state == DRV8701_STATE_WAKING) {
        drv8701_select_deadline(now, rt->recovery_deadline_us, &selected, &found);
    }
#if DRV8701_CFG_ENABLE_CURRENT_SENSE
    if (handle->adc_pending) {
        drv8701_select_deadline(now, handle->adc_deadline_us, &selected, &found);
    }
#endif
    if (found) {
        *deadline_us = selected;
    }
    return found;
}

/* =========================================================================
 * API 23: drv8701_on_fault
 * ========================================================================= */

/* Record the raw level and independent assertion count under IRQ exclusion. */
static bool drv8701_record_assertion(drv8701_fault_info_t *fault, uint32_t timestamp_us)
{
    const bool fresh = !fault->input_known || !fault->active;
    if (fresh) {
        if (fault->count != UINT32_MAX) {
            fault->count++;
        }
        fault->timestamp_us = timestamp_us;
    }
    fault->active = true;
    fault->input_known = true;
    return fresh;
}

/* A qualified trip is independent of the current raw pin level. */
static void drv8701_latch_trip_locked(drv8701_handle_t *handle)
{
    const drv8701_port_t *port = handle->config.port;
    handle->irq.fault.latched = true;
    handle->irq.flags |= DRV8701_IRQ_ASSERT;
    handle->irq.flags &= ~DRV8701_IRQ_MONITOR_MASK;
    handle->irq.fault.disable_failed |= port->ops.force_disable(port->context) != DRV8701_PORT_OK;
}

/* Legacy fail-closed behavior, including the wake verification path. */
static void drv8701_latch_assertion(drv8701_handle_t *handle, uint32_t timestamp_us)
{
    (void)drv8701_record_assertion(&handle->irq.fault, timestamp_us);
    drv8701_latch_trip_locked(handle);
}

/* Opt-in READY observation only. No raw edge grants output or clears a latch. */
static void drv8701_observe_ready_fault_locked(drv8701_handle_t *handle,
                                               bool active, uint32_t timestamp_us)
{
    drv8701_fault_info_t *fault = &handle->irq.fault;
    if (active) {
        if (drv8701_record_assertion(fault, timestamp_us)) {
            handle->irq.flags |= DRV8701_IRQ_RAW_ASSERT;
        }
    } else {
        if (fault->active) {
            handle->irq.flags |= DRV8701_IRQ_RELEASE;
        }
        fault->active = false;
        fault->input_known = true;
    }
}

void drv8701_on_fault(drv8701_handle_t *handle, bool active, uint32_t timestamp_us)
{
    if (handle == NULL || !handle->runtime.initialized ||
        (handle->runtime.capabilities & DRV8701_CAP_FAULT_INPUT) == 0U) {
        return;
    }
    const drv8701_port_t *port = handle->config.port;
    const drv8701_critical_token_t token = port->ops.critical_enter(port->context);

    if ((handle->irq.flags & DRV8701_IRQ_READY_OBSERVE) != 0U) {
        drv8701_observe_ready_fault_locked(handle, active, timestamp_us);
    } else if (active && (handle->irq.flags & DRV8701_IRQ_ARMED) != 0U) {
        drv8701_latch_assertion(handle, timestamp_us);
    } else if (!active && handle->irq.fault.active) {
        handle->irq.fault.active = false;
        handle->irq.fault.input_known = false;
        handle->irq.flags |= DRV8701_IRQ_RELEASE;
    }
    port->ops.critical_exit(port->context, token);
    drv8701_notify(handle);
}

drv8701_status_t drv8701_trip_qualified_fault(drv8701_handle_t *handle)
{
    const drv8701_status_t admission = drv8701_owner(handle);
    if (admission != DRV8701_OK) {
        return admission;
    }
    if (!handle->config.external_ready_fault_qualification) {
        return DRV8701_ERROR_UNSUPPORTED;
    }

    const drv8701_port_t *port = handle->config.port;
    const drv8701_critical_token_t token = port->ops.critical_enter(port->context);
    drv8701_status_t result = DRV8701_ERROR_INVALID_STATE;
    if (handle->irq.fault.latched) {
        result = handle->irq.fault.disable_failed ? DRV8701_ERROR_PORT : DRV8701_OK;
    } else if ((handle->irq.flags & DRV8701_IRQ_READY_OBSERVE) != 0U) {
        drv8701_latch_trip_locked(handle);
        result = handle->irq.fault.disable_failed ? DRV8701_ERROR_PORT : DRV8701_OK;
    }
    port->ops.critical_exit(port->context, token);
    drv8701_notify(handle);
    return result;
}

/* =========================================================================
 * API 24: drv8701_on_snsout
 * ========================================================================= */

void drv8701_on_snsout(drv8701_handle_t *handle, bool active, uint32_t timestamp_us)
{
    if (handle == NULL || !handle->runtime.initialized ||
        (handle->runtime.capabilities & DRV8701_CAP_SNSOUT_INPUT) == 0U) {
        return;
    }
    const drv8701_port_t *port = handle->config.port;
    const drv8701_critical_token_t token = port->ops.critical_enter(port->context);

    if ((handle->irq.flags & DRV8701_IRQ_ARMED) != 0U) {
        handle->irq.snsout_active = active;
        handle->irq.snsout_timestamp_us = timestamp_us;
        handle->irq.flags |= DRV8701_IRQ_SNS |
                            (active ? DRV8701_IRQ_SNS_ASSERT : DRV8701_IRQ_SNS_RELEASE);
    }
    port->ops.critical_exit(port->context, token);
    drv8701_notify(handle);
}

/* =========================================================================
 * API 25: drv8701_on_adc
 * ========================================================================= */

void drv8701_on_adc(drv8701_handle_t *handle, const drv8701_adc_sample_t *sample)
{
#if DRV8701_CFG_ENABLE_CURRENT_SENSE
    if (handle == NULL || sample == NULL || !handle->runtime.initialized ||
        (handle->runtime.capabilities & DRV8701_CAP_CURRENT_SENSE) == 0U) {
        return;
    }
    const drv8701_port_t *port = handle->config.port;
    const drv8701_critical_token_t token = port->ops.critical_enter(port->context);

    if (handle->adc_pending && !handle->irq.fault.latched &&
        sample->request_id == handle->adc_request_id &&
        (handle->irq.flags & DRV8701_IRQ_ADC) == 0U) {
        handle->irq.adc = *sample;
        handle->irq.flags |= DRV8701_IRQ_ADC;
    }
    port->ops.critical_exit(port->context, token);
    drv8701_notify(handle);
#else
    (void)handle;
    (void)sample;
#endif
}

/* =========================================================================
 * API 20: drv8701_process
 * ========================================================================= */

/* Copy and clear only deferred flags; keep the independent latch intact. */
static uint32_t drv8701_consume_irq(drv8701_handle_t *handle)
{
    const drv8701_port_t *port = handle->config.port;
    const drv8701_critical_token_t token = port->ops.critical_enter(port->context);
    const uint32_t flags = handle->irq.flags & ~DRV8701_IRQ_MONITOR_MASK;

    handle->irq.flags &= DRV8701_IRQ_MONITOR_MASK | DRV8701_IRQ_ADC;
    handle->runtime.snapshot.fault = handle->irq.fault;
    if ((flags & DRV8701_IRQ_SNS) != 0U) {
        handle->runtime.snapshot.current_limiting = handle->irq.snsout_active;
        handle->runtime.snapshot.current_limiting_known =
            (handle->irq.flags & DRV8701_IRQ_ARMED) != 0U;
    }
    port->ops.critical_exit(port->context, token);
    return flags;
}

/* Process latched fault before any time-based drive transition. */
static drv8701_status_t drv8701_process_irq(drv8701_handle_t *handle)
{
    const uint32_t flags = drv8701_consume_irq(handle);
    if ((flags & DRV8701_IRQ_RAW_ASSERT) != 0U) {
        drv8701_mark(handle, DRV8701_EVENT_FAULT_ASSERTED);
    }
    if ((flags & DRV8701_IRQ_RELEASE) != 0U) {
        drv8701_mark(handle, DRV8701_EVENT_FAULT_RELEASED);
    }
    if ((flags & DRV8701_IRQ_SNS_ASSERT) != 0U) {
        drv8701_mark(handle, DRV8701_EVENT_CURRENT_LIMIT_ASSERTED);
    }
    if ((flags & DRV8701_IRQ_SNS_RELEASE) != 0U) {
        drv8701_mark(handle, DRV8701_EVENT_CURRENT_LIMIT_RELEASED);
    }
    if ((flags & DRV8701_IRQ_ASSERT) == 0U) {
        return DRV8701_OK;
    }
    handle->runtime.notification_flags &=
        ~((UINT32_C(1) << DRV8701_EVENT_READY) |
          (UINT32_C(1) << DRV8701_EVENT_FAULT_RECOVERED));
    drv8701_mark(handle, DRV8701_EVENT_FAULT_ASSERTED);
    if (handle->runtime.snapshot.state == DRV8701_STATE_ERROR ||
        handle->runtime.snapshot.fault.disable_failed || !drv8701_quiesce_adc(handle)) {
        return drv8701_lifecycle_error(handle);
    }
    drv8701_disabled(handle);
    drv8701_change_state(handle, DRV8701_STATE_FAULT);
    return DRV8701_ERROR_FAULT_ACTIVE;
}

/* Verify the actual fault pin after a wake guard under the same IRQ exclusion. */
static drv8701_status_t drv8701_verify_wake(drv8701_handle_t *handle, bool recovery)
{
    const drv8701_port_t *port = handle->config.port;
    const drv8701_critical_token_t token = port->ops.critical_enter(port->context);
    const bool monitored = (handle->runtime.capabilities & DRV8701_CAP_FAULT_INPUT) != 0U;
    bool active = false;

    if (monitored && port->ops.read_fault(port->context, &active) != DRV8701_PORT_OK) {
        port->ops.critical_exit(port->context, token);
        return drv8701_lifecycle_error(handle);
    }
    if (active && (handle->irq.flags & DRV8701_IRQ_ARMED) != 0U) {
        drv8701_latch_assertion(handle, port->ops.get_time_us(port->context));
    }
    if (handle->irq.fault.disable_failed) {
        port->ops.critical_exit(port->context, token);
        return drv8701_lifecycle_error(handle);
    }
    if (active || (handle->irq.flags & DRV8701_IRQ_ASSERT) != 0U ||
        (handle->irq.flags & DRV8701_IRQ_ARMED) == 0U) {
        port->ops.critical_exit(port->context, token);
        const drv8701_status_t status = drv8701_process_irq(handle);
        return status == DRV8701_OK ? drv8701_lifecycle_error(handle) : status;
    }

    handle->irq.fault.active = false;
    handle->irq.fault.input_known = monitored;
    handle->irq.fault.latched = false;
    if (handle->config.external_ready_fault_qualification) {
        handle->irq.flags |= DRV8701_IRQ_READY_OBSERVE;
    }
    handle->runtime.snapshot.fault = handle->irq.fault;
    handle->runtime.snapshot.bridge = handle->config.model == DRV8701_MODEL_E ?
        DRV8701_BRIDGE_BRAKE : DRV8701_BRIDGE_COAST;
    handle->runtime.snapshot.analog_applied = true;
    drv8701_change_state(handle, DRV8701_STATE_READY);
    drv8701_mark(handle, DRV8701_EVENT_BRIDGE_CHANGED);
    drv8701_mark(handle, recovery ? DRV8701_EVENT_FAULT_RECOVERED : DRV8701_EVENT_READY);
    port->ops.critical_exit(port->context, token);
    return DRV8701_OK;
}

/* Restore adjustable targets; each confirmed write is remembered across retries. */
static drv8701_port_status_t drv8701_restore_analog(drv8701_handle_t *handle)
{
    const drv8701_port_t *port = handle->config.port;
    const uint32_t caps = handle->runtime.capabilities;
    const drv8701_critical_token_t token = port->ops.critical_enter(port->context);
    drv8701_port_status_t status = DRV8701_PORT_OK;

    bool active = false;
    if ((caps & DRV8701_CAP_FAULT_INPUT) != 0U) {
        status = port->ops.read_fault(port->context, &active);
        if (status == DRV8701_PORT_OK && active &&
            (handle->irq.flags & DRV8701_IRQ_ARMED) != 0U) {
            drv8701_latch_assertion(handle, port->ops.get_time_us(port->context));
        }
    }
    if (status == DRV8701_PORT_OK &&
        (active || (handle->irq.flags & DRV8701_IRQ_ASSERT) != 0U)) {
        status = DRV8701_PORT_BUSY;
    }
    if (status == DRV8701_PORT_OK && (caps & DRV8701_CAP_VREF_CONTROL) != 0U &&
        !handle->runtime.vref_restored) {
        status = port->ops.write_vref(port->context, handle->runtime.snapshot.vref_uv);
        handle->runtime.vref_restored = status == DRV8701_PORT_OK;
    }
    if (status == DRV8701_PORT_OK && (caps & DRV8701_CAP_IDRIVE_CONTROL) != 0U &&
        !handle->runtime.idrive_restored) {
        status = port->ops.write_idrive(port->context, handle->runtime.snapshot.idrive);
        handle->runtime.idrive_restored = status == DRV8701_PORT_OK;
    }
    port->ops.critical_exit(port->context, token);
    return status;
}

/* Complete wake only with neutral outputs and a verified fault input. */
static drv8701_status_t drv8701_finish_wake(drv8701_handle_t *handle, bool recovery)
{
    const drv8701_port_status_t analog = drv8701_restore_analog(handle);
    if (analog == DRV8701_PORT_BUSY) {
        const drv8701_status_t fault = drv8701_process_irq(handle);
        if (fault != DRV8701_OK) {
            return fault;
        }
        const drv8701_port_t *port = handle->config.port;
        handle->runtime.state_deadline_us = port->ops.get_time_us(port->context) +
                                            DRV8701_ANALOG_RETRY_US;
        return DRV8701_PENDING;
    }
    if (analog != DRV8701_PORT_OK) {
        return drv8701_lifecycle_error(handle);
    }
    return drv8701_verify_wake(handle, recovery);
}

/* Abort an overdue recovery without clearing its original fault latch. */
static drv8701_status_t drv8701_recovery_timeout(drv8701_handle_t *handle)
{
    const drv8701_port_t *port = handle->config.port;
    const drv8701_critical_token_t token = port->ops.critical_enter(port->context);
    handle->irq.flags &= ~DRV8701_IRQ_MONITOR_MASK;
    handle->irq.fault.input_known = false;
    handle->irq.fault.latched = true;
    handle->runtime.snapshot.fault = handle->irq.fault;
    const bool ok = port->ops.force_disable(port->context) == DRV8701_PORT_OK;
    handle->irq.fault.disable_failed |= !ok;
    port->ops.critical_exit(port->context, token);

    if (!ok) {
        return drv8701_lifecycle_error(handle);
    }
    drv8701_disabled(handle);
    drv8701_change_state(handle, DRV8701_STATE_FAULT);
    handle->runtime.snapshot.last_error = DRV8701_ERROR_TIMEOUT;
    drv8701_mark(handle, DRV8701_EVENT_ERROR);
    return DRV8701_ERROR_TIMEOUT;
}

/* Advance at most one recovery phase per call. */
static drv8701_status_t drv8701_process_recovery(drv8701_handle_t *handle, uint32_t now)
{
    if (drv8701_due(now, handle->runtime.recovery_deadline_us) &&
        !(handle->runtime.recovery_waking && now == handle->runtime.recovery_deadline_us &&
          drv8701_due(now, handle->runtime.state_deadline_us))) {
        return drv8701_recovery_timeout(handle);
    }
    if (!drv8701_due(now, handle->runtime.state_deadline_us)) {
        return DRV8701_PENDING;
    }
    if (handle->runtime.recovery_waking) {
        return drv8701_finish_wake(handle, true);
    }
    const drv8701_status_t status = drv8701_begin_wake(handle, true);
    if (status == DRV8701_PENDING) {
        handle->runtime.recovery_waking = true;
    }
    return status;
}

/* Sample nFAULT in READY as a fallback if an edge notification was lost. */
static drv8701_status_t drv8701_poll_ready_fault(drv8701_handle_t *handle)
{
    if ((handle->runtime.capabilities & DRV8701_CAP_FAULT_INPUT) == 0U) {
        return DRV8701_OK;
    }
    const drv8701_port_t *port = handle->config.port;
    const drv8701_critical_token_t token = port->ops.critical_enter(port->context);
    bool active = false;
    const drv8701_port_status_t status = port->ops.read_fault(port->context, &active);
    if (status == DRV8701_PORT_OK) {
        if ((handle->irq.flags & DRV8701_IRQ_READY_OBSERVE) != 0U) {
            drv8701_observe_ready_fault_locked(handle, active,
                                              port->ops.get_time_us(port->context));
        } else if (active && (handle->irq.flags & DRV8701_IRQ_ARMED) != 0U) {
            drv8701_latch_assertion(handle, port->ops.get_time_us(port->context));
        }
    }
    port->ops.critical_exit(port->context, token);
    if (status != DRV8701_PORT_OK) {
        return drv8701_lifecycle_error(handle);
    }
    const drv8701_status_t result = drv8701_process_irq(handle);
    if (result == DRV8701_OK && handle->config.external_ready_fault_qualification &&
        handle->runtime.snapshot.fault.active) {
        return DRV8701_PENDING; /* Do not advance a deferred nonzero drive. */
    }
    return result;
}

/* Advance lifecycle deadlines without blocking or trusting external timer delivery. */
static drv8701_status_t drv8701_process_state(drv8701_handle_t *handle, uint32_t now)
{
    switch (handle->runtime.snapshot.state) {
        case DRV8701_STATE_SLEEPING:
            if (!drv8701_due(now, handle->runtime.state_deadline_us)) {
                return DRV8701_PENDING;
            }
            drv8701_change_state(handle, DRV8701_STATE_SLEEP);
            drv8701_mark(handle, DRV8701_EVENT_SLEEP_ENTERED);
            return DRV8701_OK;
        case DRV8701_STATE_WAKING:
            if (drv8701_due(now, handle->runtime.recovery_deadline_us)) {
                return drv8701_recovery_timeout(handle);
            }
            return drv8701_due(now, handle->runtime.state_deadline_us) ?
                   drv8701_finish_wake(handle, false) : DRV8701_PENDING;
        case DRV8701_STATE_RECOVERING:
            return drv8701_process_recovery(handle, now);
        case DRV8701_STATE_FAULT:
            return DRV8701_ERROR_FAULT_ACTIVE;
        case DRV8701_STATE_ERROR:
            return DRV8701_ERROR_PORT;
        default:
            return DRV8701_OK;
    }
}

/* Complete an accepted reversal only after its neutral dwell. */
static drv8701_status_t drv8701_process_reversal(drv8701_handle_t *handle, uint32_t now)
{
    if (!handle->runtime.snapshot.reversal_pending) {
        return DRV8701_OK;
    }
    if (!drv8701_due(now, handle->runtime.reversal_deadline_us)) {
        return DRV8701_PENDING;
    }
    const drv8701_status_t status = drv8701_apply_drive(handle,
        handle->runtime.target_direction, handle->runtime.target_duty);
    if (status == DRV8701_ERROR_BUSY && handle->config.external_ready_fault_qualification) {
        return DRV8701_PENDING;
    }
    handle->runtime.snapshot.reversal_pending = false;
    return status;
}

#if DRV8701_CFG_ENABLE_CURRENT_SENSE
/* Decide completion versus timeout atomically; no IRQ can revive a retired token. */
static drv8701_status_t drv8701_take_sample(
    drv8701_handle_t *handle,
    drv8701_adc_sample_t *sample,
    uint32_t now
)
{
    const drv8701_port_t *port = handle->config.port;
    const drv8701_critical_token_t token = port->ops.critical_enter(port->context);
    drv8701_status_t status = DRV8701_ERROR_NO_DATA;

    if (handle->irq.fault.latched) {
        status = DRV8701_ERROR_FAULT_ACTIVE;
    } else if (handle->adc_pending) {
        if ((handle->irq.flags & DRV8701_IRQ_ADC) != 0U) {
            *sample = handle->irq.adc;
            status = DRV8701_OK;
        } else {
            status = drv8701_due(now, handle->adc_deadline_us) ?
                     DRV8701_ERROR_TIMEOUT : DRV8701_PENDING;
        }
        if (status != DRV8701_PENDING) {
            handle->adc_pending = false;
            handle->irq.flags &= ~DRV8701_IRQ_ADC;
        }
    }
    port->ops.critical_exit(port->context, token);
    return status;
}

/* Convert only qualified SO samples; clamp a below-offset estimate to zero. */
static drv8701_current_sample_t drv8701_convert_sample(
    const drv8701_current_config_t *config,
    const drv8701_adc_sample_t *raw
)
{
    drv8701_current_sample_t sample = {
        .timestamp_us = raw->timestamp_us,
        .voltage_uv = raw->voltage_uv,
        .saturated = raw->saturated
    };
    if (!raw->drive_window_valid || raw->saturated) {
        return sample;
    }
    const int64_t delta = (int64_t)raw->voltage_uv - config->amplifier_offset_uv;
    const uint64_t product = drv8701_sense_product(config);
    if (product == 0U) {
        return sample;
    }
    const uint64_t ma = delta > 0 ?
        ((uint64_t)delta * DRV8701_CURRENT_SCALE) / product : 0U;
    if (ma > UINT32_MAX) {
        sample.saturated = true;
        return sample;
    }
    sample.current_ma = (uint32_t)ma;
    sample.valid = true;
    return sample;
}

/* Cancel an expired request; timeout alone does not imply a hardware fault. */
static drv8701_status_t drv8701_adc_timeout(drv8701_handle_t *handle)
{
    if (!drv8701_quiesce_adc(handle)) {
        return drv8701_lifecycle_error(handle);
    }
    handle->runtime.snapshot.last_error = DRV8701_ERROR_TIMEOUT;
    drv8701_mark(handle, DRV8701_EVENT_ERROR);
    return DRV8701_ERROR_TIMEOUT;
}

/* Process a completion before timeout only if acquisition itself met the deadline. */
static drv8701_status_t drv8701_process_adc(drv8701_handle_t *handle, uint32_t now)
{
    drv8701_adc_sample_t raw = {0};
    const drv8701_status_t status = drv8701_take_sample(handle, &raw, now);
    if (status == DRV8701_ERROR_NO_DATA) {
        return DRV8701_OK;
    }
    if (status == DRV8701_ERROR_TIMEOUT) {
        return drv8701_adc_timeout(handle);
    }
    if (status != DRV8701_OK) {
        return status;
    }
    const uint32_t start = handle->adc_deadline_us - handle->config.timing.adc_timeout_us;
    const drv8701_port_t *port = handle->config.port;
    if ((uint32_t)(raw.timestamp_us - start) > handle->config.timing.adc_timeout_us ||
        !drv8701_due(port->ops.get_time_us(port->context), raw.timestamp_us)) {
        return drv8701_adc_timeout(handle);
    }
    handle->current = drv8701_convert_sample(&handle->config.current, &raw);
    handle->current_available = true;
    drv8701_mark(handle, DRV8701_EVENT_CURRENT_SAMPLE);
    return DRV8701_OK;
}
#endif

/* Deliver at most one callback per category; no unbounded queue drain. */
static void drv8701_deliver(drv8701_handle_t *handle, uint32_t now)
{
#if DRV8701_CFG_ENABLE_CALLBACKS
    const uint32_t flags = handle->runtime.notification_flags;
    handle->runtime.notification_flags = 0U;
    if (handle->config.callback == NULL) {
        return;
    }
    for (unsigned int i = 0U; i <= (unsigned int)DRV8701_EVENT_ERROR; ++i) {
        if ((flags & (UINT32_C(1) << i)) != 0U) {
            const drv8701_event_t event = {
                .type = (drv8701_event_type_t)i,
                .timestamp_us = i == (unsigned int)DRV8701_EVENT_FAULT_ASSERTED ?
                    handle->runtime.snapshot.fault.timestamp_us :
#if DRV8701_CFG_ENABLE_CURRENT_SENSE
                    i == (unsigned int)DRV8701_EVENT_CURRENT_SAMPLE ?
                    handle->current.timestamp_us :
#endif
                    now,
                .status = i == (unsigned int)DRV8701_EVENT_ERROR ?
                    handle->runtime.snapshot.last_error : DRV8701_OK
            };
            handle->config.callback(handle, &event, handle->config.user_context);
        }
    }
#else
    (void)handle;
    (void)now;
#endif
}

drv8701_status_t drv8701_process(drv8701_handle_t *handle, uint32_t now_us)
{
    const drv8701_status_t admission = drv8701_owner(handle);
    if (admission != DRV8701_OK) {
        return admission;
    }
    handle->runtime.processing = true;
    drv8701_status_t result = drv8701_process_irq(handle);
    if (result == DRV8701_OK) {
        result = drv8701_process_state(handle, now_us);
    }
    if (result == DRV8701_OK && handle->runtime.snapshot.state == DRV8701_STATE_READY) {
        result = drv8701_poll_ready_fault(handle);
        if (result == DRV8701_OK) {
            result = drv8701_process_reversal(handle, now_us);
#if DRV8701_CFG_ENABLE_CURRENT_SENSE
            if (result == DRV8701_OK || result == DRV8701_PENDING) {
                const drv8701_status_t adc = drv8701_process_adc(handle, now_us);
                if (adc != DRV8701_OK) {
                    result = adc;
                }
            }
#endif
        }
    }
    const drv8701_status_t fault = drv8701_process_irq(handle);
    if (fault != DRV8701_OK) {
        result = fault;
    }
    drv8701_deliver(handle, now_us);
    handle->runtime.processing = false;
    return result;
}
