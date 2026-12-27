/** @file test_lifecycle.c @brief Host tests for the first lifecycle increment. */
#include "drv8701.h"

#include <assert.h>
#include <stddef.h>

typedef struct {
    uint32_t now;
    unsigned int claims;
    unsigned int releases;
    unsigned int inhibits;
    bool awake;
    bool fail_init;
    bool fail_apply;
    bool apply_busy_once;
    bool fault_active;
    unsigned int callbacks;
    drv8701_handle_t *handle;
    uint32_t adc_token;
    uint32_t vref_uv;
    drv8701_idrive_t idrive;
    unsigned int adc_cancel_count;
    bool analog_busy;
    bool fail_disable_once;
    bool fail_cancel;
    drv8701_bridge_output_t output;
} mock_t;

/* Claim the mock with an inactive nSLEEP pin. */
static drv8701_port_status_t mock_init(void *context)
{
    mock_t *mock = context;
    mock->claims++;
    mock->awake = false;
    return mock->fail_init ? DRV8701_PORT_ERROR : DRV8701_PORT_OK;
}

/* Release the mock resources. */
static drv8701_port_status_t mock_deinit(void *context)
{
    mock_t *mock = context;
    mock->releases++;
    assert(!mock->awake);
    return DRV8701_PORT_OK;
}

/* Record physical nSLEEP level. */
static drv8701_port_status_t mock_sleep(void *context, bool awake)
{
    ((mock_t *)context)->awake = awake;
    return DRV8701_PORT_OK;
}

/* Capture the pair applied during initialization. */
static drv8701_port_status_t mock_apply(void *context, const drv8701_bridge_output_t *output)
{
    mock_t *mock = context;
    if (mock->apply_busy_once) {
        mock->apply_busy_once = false;
        return DRV8701_PORT_BUSY;
    }
    mock->output = *output;
    return mock->fail_apply ? DRV8701_PORT_ERROR : DRV8701_PORT_OK;
}

/* Capture the independent motion inhibit. */
static drv8701_port_status_t mock_disable(void *context)
{
    mock_t *mock = context;
    mock->inhibits++;
    mock->awake = false;
    if (mock->fail_disable_once) {
        mock->fail_disable_once = false;
        return DRV8701_PORT_ERROR;
    }
    return DRV8701_PORT_OK;
}

/* Return a healthy mock input. */
static drv8701_port_status_t mock_fault(void *context, bool *active)
{
    *active = ((mock_t *)context)->fault_active;
    return DRV8701_PORT_OK;
}

/* Return a deterministic clock without waiting. */
static uint32_t mock_clock(void *context)
{
    return ((mock_t *)context)->now;
}

/* No interrupts exist in this single-threaded fixture. */
static drv8701_critical_token_t mock_enter(void *context)
{
    (void)context;
    return 0U;
}

/* Verify the fixture's matching token. */
static void mock_exit(void *context, drv8701_critical_token_t token)
{
    (void)context;
    assert(token == 0U);
}

/* Create a minimal board with PWM available on either control pin. */
static drv8701_port_t make_port(mock_t *mock)
{
    return (drv8701_port_t) {
        .context = mock,
        .ops = {
            .init = mock_init, .deinit = mock_deinit, .set_sleep = mock_sleep,
            .apply_bridge = mock_apply, .force_disable = mock_disable,
            .read_fault = mock_fault, .get_time_us = mock_clock,
            .critical_enter = mock_enter, .critical_exit = mock_exit
        },
        .capabilities = DRV8701_CAP_FAULT_INPUT |
                        DRV8701_CAP_PWM_PIN1 | DRV8701_CAP_PWM_PIN2,
        .min_pwm_hz = 100U,
        .max_pwm_hz = 30000U
    };
}

/* Supply valid fixed-reference, fixed-IDRIVE settings. */
static drv8701_config_t make_config(const drv8701_port_t *port)
{
    return (drv8701_config_t) {
        .model = DRV8701_MODEL_E,
        .topology = DRV8701_TOPOLOGY_FULL_BRIDGE,
        .pwm = { .frequency_hz = 20000U, .mode = DRV8701_PWM_DRIVE_BRAKE },
        .timing = {
            .wakeup_us = 1000U, .sleep_us = 100U,
            .reversal_guard_us = 100U, .recovery_timeout_us = 5000U
        },
        .port = port
    };
}

/* Check all four hardware variants, sleep entry and modulo clock wrap. */
static void test_valid_init(void)
{
    mock_t mock = { .now = UINT32_MAX - 49U };
    drv8701_port_t port = make_port(&mock);

    for (unsigned int model = 0U; model < 2U; ++model) {
        for (unsigned int topology = 0U; topology < 2U; ++topology) {
            drv8701_handle_t handle = {0};
            drv8701_config_t config = make_config(&port);
            config.model = (drv8701_model_t)model;
            config.topology = (drv8701_topology_t)topology;

            assert(drv8701_init(&handle, &config) == DRV8701_PENDING);
            assert(handle.runtime.snapshot.state == DRV8701_STATE_SLEEPING);
            assert(handle.runtime.state_deadline_us == 50U);
            assert(!mock.awake && mock.output.pin1 == DRV8701_PIN_LOW &&
                   mock.output.pin2 == DRV8701_PIN_LOW);
            assert(drv8701_init(&handle, &config) == DRV8701_ERROR_INVALID_STATE);
            assert(drv8701_deinit(&handle) == DRV8701_OK);
            assert(!handle.runtime.initialized);
        }
    }
    assert(mock.claims == 4U && mock.releases == 4U);
}

/* Ensure rejected configs do not touch board resources. */
static void test_invalid_config(void)
{
    mock_t mock = {0};
    drv8701_port_t port = make_port(&mock);
    drv8701_config_t config = make_config(&port);
    drv8701_handle_t handle = {0};

    config.pwm.mode = DRV8701_PWM_DRIVE_COAST;
    assert(drv8701_init(&handle, &config) == DRV8701_ERROR_UNSUPPORTED);
    config.pwm.mode = DRV8701_PWM_DRIVE_BRAKE;
    config.pwm.frequency_hz = 30001U;
    assert(drv8701_init(&handle, &config) == DRV8701_ERROR_OUT_OF_RANGE);
    config.pwm.frequency_hz = 20000U;
    port.capabilities &= ~DRV8701_CAP_FAULT_INPUT;
    assert(drv8701_init(&handle, &config) == DRV8701_ERROR_UNSUPPORTED);
    assert(mock.claims == 0U && !handle.runtime.initialized);
}

/* Validate variant-specific PWM pin requirements and no forbidden half-bridge mode. */
static void test_half_bridge_pwm(void)
{
    mock_t mock = {0};
    drv8701_port_t port = make_port(&mock);
    drv8701_config_t config = make_config(&port);
    drv8701_handle_t handle = {0};

    config.model = DRV8701_MODEL_P;
    config.topology = DRV8701_TOPOLOGY_HALF_BRIDGE;
    port.capabilities &= ~DRV8701_CAP_PWM_PIN2;
    assert(drv8701_init(&handle, &config) == DRV8701_PENDING);
    assert(drv8701_deinit(&handle) == DRV8701_OK);
    config.pwm.mode = DRV8701_PWM_DRIVE_COAST;
    assert(drv8701_init(&handle, &config) == DRV8701_ERROR_UNSUPPORTED);
}

/* Verify partial initialization and output failures remain inhibited and releasable. */
static void test_port_error(void)
{
    mock_t mock = { .fail_init = true };
    drv8701_port_t port = make_port(&mock);
    drv8701_config_t config = make_config(&port);
    drv8701_handle_t handle = {0};

    assert(drv8701_init(&handle, &config) == DRV8701_ERROR_PORT);
    assert(handle.runtime.snapshot.state == DRV8701_STATE_ERROR);
    assert(handle.irq.fault.latched && mock.inhibits == 1U);
    assert(drv8701_deinit(&handle) == DRV8701_OK);

    mock.fail_init = false;
    mock.fail_apply = true;
    assert(drv8701_init(&handle, &config) == DRV8701_ERROR_PORT);
    assert(handle.runtime.snapshot.state == DRV8701_STATE_ERROR);
    assert(!mock.awake);
    assert(drv8701_deinit(&handle) == DRV8701_OK);
}

/* Advance the mock clock and run one owner pass. */
static drv8701_status_t step(drv8701_handle_t *handle, mock_t *mock, uint32_t delta)
{
    mock->now += delta;
    return drv8701_process(handle, mock->now);
}

/* Verify sleep/wake boundaries without depending on an external timer event. */
static void ready(drv8701_handle_t *handle, mock_t *mock, const drv8701_config_t *config)
{
    assert(drv8701_init(handle, config) == DRV8701_PENDING);
    assert(step(handle, mock, 99U) == DRV8701_PENDING);
    assert(step(handle, mock, 1U) == DRV8701_OK);
    assert(drv8701_wake_up(handle) == DRV8701_PENDING);
    assert(step(handle, mock, 999U) == DRV8701_PENDING);
    assert(drv8701_drive(handle, DRV8701_DIRECTION_FORWARD, 5000U) ==
           DRV8701_ERROR_INVALID_STATE);
    assert(step(handle, mock, 1U) == DRV8701_OK);
    assert(handle->runtime.snapshot.state == DRV8701_STATE_READY);
}

/* Decode a physical PWM mode at its active or inactive interval. */
static unsigned int level(drv8701_pin_mode_t pin, bool active)
{
    switch (pin) {
        case DRV8701_PIN_LOW: return 0U;
        case DRV8701_PIN_HIGH: return 1U;
        case DRV8701_PIN_PWM_ACTIVE_HIGH: return active ? 1U : 0U;
        case DRV8701_PIN_PWM_ACTIVE_LOW: return active ? 0U : 1U;
        default: assert(false); return 0U;
    }
}

/* Check both PWM intervals and physical duty endpoints. */
static void test_pair(
    drv8701_handle_t *handle,
    mock_t *mock,
    drv8701_direction_t direction,
    unsigned int drive_pair
)
{
    const unsigned int inactive = handle->runtime.snapshot.pwm_mode ==
        DRV8701_PWM_DRIVE_COAST ? 0U :
        (handle->config.model == DRV8701_MODEL_P ? 3U : (drive_pair & 2U));
    assert(drv8701_drive(handle, direction, 5000U) == DRV8701_OK);
    assert(2U * level(mock->output.pin1, true) + level(mock->output.pin2, true) ==
           drive_pair);
    assert(2U * level(mock->output.pin1, false) + level(mock->output.pin2, false) ==
           inactive);
    assert(drv8701_set_duty(handle, 0U) == DRV8701_OK);
    assert(2U * level(mock->output.pin1, true) + level(mock->output.pin2, true) ==
           inactive);
    assert(drv8701_set_duty(handle, 10000U) == DRV8701_OK);
    assert(2U * level(mock->output.pin1, false) + level(mock->output.pin2, false) ==
           drive_pair);
}

/* Cover every valid variant/topology/mode, direction and duty endpoint. */
static void test_bridge(void)
{
    for (unsigned int m = 0U; m < 2U; ++m) {
        for (unsigned int b = 0U; b < 2U; ++b) {
            for (unsigned int mode = 0U; mode <= m; ++mode) {
                mock_t mock = {0};
                drv8701_port_t port = make_port(&mock);
                drv8701_config_t config = make_config(&port);
                drv8701_handle_t handle = {0};
                config.model = (drv8701_model_t)m;
                config.topology = (drv8701_topology_t)b;
                config.pwm.mode = (drv8701_pwm_mode_t)mode;

                ready(&handle, &mock, &config);
                test_pair(&handle, &mock, DRV8701_DIRECTION_FORWARD,
                          b != 0U ? 1U : (m == 0U ? 3U : 2U));
                if (b == 0U) {
                    assert(drv8701_drive(&handle, DRV8701_DIRECTION_REVERSE, 5000U) ==
                           DRV8701_PENDING);
                    assert(step(&handle, &mock, 99U) == DRV8701_PENDING);
                    assert(step(&handle, &mock, 1U) == DRV8701_OK);
                    test_pair(&handle, &mock, DRV8701_DIRECTION_REVERSE, 1U);
                } else {
                    assert(drv8701_drive(&handle, DRV8701_DIRECTION_REVERSE, 5000U) ==
                           DRV8701_ERROR_UNSUPPORTED);
                }
                assert(drv8701_brake(&handle) == DRV8701_OK);
                assert(drv8701_set_duty(&handle, 5000U) == DRV8701_ERROR_INVALID_STATE);
                assert(drv8701_coast(&handle) ==
                       (m == 0U ? DRV8701_ERROR_UNSUPPORTED : DRV8701_OK));
                assert(drv8701_deinit(&handle) == DRV8701_OK);
            }
        }
    }
}

/* Ensure fault IRQ inhibits before process, including during a pending reversal. */
static void test_fault_recovery(void)
{
    mock_t mock = {0};
    drv8701_port_t port = make_port(&mock);
    drv8701_config_t config = make_config(&port);
    drv8701_handle_t handle = {0};
    ready(&handle, &mock, &config);
    assert(drv8701_drive(&handle, DRV8701_DIRECTION_FORWARD, 5000U) == DRV8701_OK);
    assert(drv8701_drive(&handle, DRV8701_DIRECTION_REVERSE, 5000U) == DRV8701_PENDING);
    mock.fault_active = true;
    drv8701_on_fault(&handle, true, mock.now);
    assert(!mock.awake && mock.inhibits == 1U);
    assert(drv8701_drive(&handle, DRV8701_DIRECTION_FORWARD, 5000U) ==
           DRV8701_ERROR_FAULT_ACTIVE);
    assert(drv8701_has_pending(&handle));
    assert(step(&handle, &mock, 100U) == DRV8701_ERROR_FAULT_ACTIVE);
    mock.fault_active = false;
    drv8701_on_fault(&handle, false, mock.now);
    assert(drv8701_recover(&handle) == DRV8701_PENDING);
    assert(step(&handle, &mock, 100U) == DRV8701_PENDING);
    assert(step(&handle, &mock, 1000U) == DRV8701_OK);
    assert(handle.runtime.snapshot.bridge == DRV8701_BRIDGE_BRAKE);
    assert(!handle.runtime.snapshot.reversal_pending);
    assert(!handle.irq.fault.latched);
    assert(drv8701_deinit(&handle) == DRV8701_OK);
}

/* The opt-in changes verified READY only; no automatic trip or replay on raw release. */
static void test_external_ready_fault_qualification(void)
{
    mock_t mock = {0};
    drv8701_port_t port = make_port(&mock);
    drv8701_config_t config = make_config(&port);
    config.external_ready_fault_qualification = true;
    drv8701_handle_t handle = {0};
    drv8701_fault_info_t fault;
    drv8701_snapshot_t snapshot;
    ready(&handle, &mock, &config);
    assert(drv8701_drive(&handle, DRV8701_DIRECTION_FORWARD, 4200U) == DRV8701_OK);

    mock.fault_active = true;
    drv8701_on_fault(&handle, true, mock.now);
    assert(drv8701_get_fault(&handle, &fault) == DRV8701_OK);
    assert(fault.input_known && fault.active && !fault.latched && fault.count == 1U);
    assert(mock.awake && mock.inhibits == 0U);
    assert(step(&handle, &mock, 100U) == DRV8701_PENDING);
    assert(drv8701_set_duty(&handle, 5000U) == DRV8701_ERROR_BUSY);
    assert(mock.output.duty == 4200U);
    assert(drv8701_get_fault(&handle, &fault) == DRV8701_OK && fault.count == 1U);

    mock.fault_active = false;
    drv8701_on_fault(&handle, false, mock.now);
    assert(step(&handle, &mock, 100U) == DRV8701_OK);
    assert(drv8701_get_fault(&handle, &fault) == DRV8701_OK);
    assert(fault.input_known && !fault.active && !fault.latched && fault.count == 1U);
    assert(mock.awake && mock.inhibits == 0U && mock.output.duty == 4200U);
    mock.apply_busy_once = true;
    assert(drv8701_set_duty(&handle, 5000U) == DRV8701_ERROR_BUSY);
    assert(mock.output.duty == 4200U && mock.inhibits == 0U);
    assert(drv8701_set_duty(&handle, 5000U) == DRV8701_OK);

    /* Poll fallback observes a second assertion without any IRQ. */
    mock.fault_active = true;
    assert(step(&handle, &mock, 100U) == DRV8701_PENDING);
    assert(drv8701_get_fault(&handle, &fault) == DRV8701_OK);
    assert(fault.active && !fault.latched && fault.count == 2U);
    assert(drv8701_brake(&handle) == DRV8701_OK && mock.output.duty == 0U);
    mock.fault_active = false;
    assert(step(&handle, &mock, 100U) == DRV8701_OK);
    assert(drv8701_trip_qualified_fault(&handle) == DRV8701_OK);
    assert(!mock.awake && mock.inhibits == 1U);
    assert(drv8701_get_snapshot(&handle, &snapshot) == DRV8701_OK);
    assert(snapshot.fault.latched && !snapshot.fault.active && snapshot.fault.count == 2U);
    assert(snapshot.bridge == DRV8701_BRIDGE_DISABLED && snapshot.duty == 0U);
    assert(drv8701_trip_qualified_fault(&handle) == DRV8701_OK && mock.inhibits == 1U);
    assert(step(&handle, &mock, 100U) == DRV8701_ERROR_FAULT_ACTIVE);
    assert(drv8701_wake_up(&handle) == DRV8701_ERROR_FAULT_ACTIVE);
    assert(drv8701_deinit(&handle) == DRV8701_OK);
}

static void test_external_fault_wake_and_port_error(void)
{
    mock_t mock = {0};
    drv8701_port_t port = make_port(&mock);
    drv8701_config_t config = make_config(&port);
    config.external_ready_fault_qualification = true;
    drv8701_handle_t handle = {0};
    assert(drv8701_init(&handle, &config) == DRV8701_PENDING);
    assert(step(&handle, &mock, 100U) == DRV8701_OK);
    drv8701_on_fault(&handle, true, mock.now); /* Sleep assertion is not meaningful. */
    assert(!handle.irq.fault.latched && handle.irq.fault.count == 0U);
    assert(drv8701_trip_qualified_fault(&handle) == DRV8701_ERROR_INVALID_STATE);
    assert(drv8701_wake_up(&handle) == DRV8701_PENDING);
    mock.fault_active = true;
    assert(step(&handle, &mock, 1000U) == DRV8701_ERROR_FAULT_ACTIVE);
    assert(handle.irq.fault.latched && !mock.awake);
    assert(drv8701_deinit(&handle) == DRV8701_OK);

    mock = (mock_t){0};
    ready(&handle, &mock, &config);
    mock.fail_apply = true;
    assert(drv8701_drive(&handle, DRV8701_DIRECTION_FORWARD, 1000U) == DRV8701_ERROR_PORT);
    assert(handle.irq.fault.latched && !mock.awake);
    assert(drv8701_deinit(&handle) == DRV8701_OK);
}

/* Verify wake rejects a fault even when no GPIO edge reached the owner. */
static void test_wake_fault(void)
{
    mock_t mock = {0};
    drv8701_port_t port = make_port(&mock);
    drv8701_config_t config = make_config(&port);
    drv8701_handle_t handle = {0};
    assert(drv8701_init(&handle, &config) == DRV8701_PENDING);
    assert(step(&handle, &mock, 100U) == DRV8701_OK);
    assert(drv8701_wake_up(&handle) == DRV8701_PENDING);
    mock.fault_active = true;
    assert(step(&handle, &mock, 1000U) == DRV8701_ERROR_FAULT_ACTIVE);
    assert(!mock.awake && handle.irq.fault.latched);
    assert(drv8701_deinit(&handle) == DRV8701_OK);
}

/* Confirm real wake timing and deadlines across uint32_t wraparound. */
static void test_deadline_wrap(void)
{
    mock_t mock = {.now = UINT32_MAX - 49U};
    drv8701_port_t port = make_port(&mock);
    drv8701_config_t config = make_config(&port);
    drv8701_handle_t handle = {0};
    uint32_t deadline = 0U;

    assert(drv8701_init(&handle, &config) == DRV8701_PENDING);
    assert(drv8701_next_deadline(&handle, &deadline) && deadline == 50U);
    assert(step(&handle, &mock, 99U) == DRV8701_PENDING);
    assert(!drv8701_has_pending(&handle));
    assert(step(&handle, &mock, 1U) == DRV8701_OK);
    assert(!drv8701_next_deadline(&handle, &deadline));
    assert(drv8701_deinit(&handle) == DRV8701_OK);
}


#if DRV8701_CFG_ENABLE_VREF_CONTROL
/* Mock a stable DAC output or a side-effect-free BUSY response. */
static drv8701_port_status_t mock_vref(void *context, uint32_t uv)
{
    mock_t *mock = context;
    if (mock->analog_busy) {
        return DRV8701_PORT_BUSY;
    }
    mock->vref_uv = uv;
    return DRV8701_PORT_OK;
}

/* Verify TI example, limits and wake restoration with a delayed DAC. */
static void test_vref(void)
{
    mock_t mock = {0};
    drv8701_port_t port = make_port(&mock);
    port.capabilities |= DRV8701_CAP_VREF_CONTROL;
    port.ops.write_vref = mock_vref;
    drv8701_config_t config = make_config(&port);
    config.current = (drv8701_current_config_t){
        .shunt_uohm = 50000U, .amplifier_gain_milli = 20000U,
        .amplifier_offset_uv = 50000, .initial_vref_uv = 3300000U,
        .max_vref_uv = 4000000U, .max_current_ma = 3500U
    };
    drv8701_handle_t handle = {0};
    assert(drv8701_init(&handle, &config) == DRV8701_PENDING);
    assert(step(&handle, &mock, 100U) == DRV8701_OK);
    assert(drv8701_wake_up(&handle) == DRV8701_PENDING);
    mock.analog_busy = true;
    assert(step(&handle, &mock, 1000U) == DRV8701_PENDING);
    assert(handle.runtime.snapshot.state == DRV8701_STATE_WAKING);
    mock.analog_busy = false;
    assert(step(&handle, &mock, 100U) == DRV8701_OK);
    assert(mock.vref_uv == 3300000U);
    assert(drv8701_set_current_limit(&handle, 3250U) == DRV8701_OK);
    assert(mock.vref_uv == 3300000U);
    assert(drv8701_set_current_limit(&handle, 1000U) == DRV8701_OK);
    assert(mock.vref_uv == 1050000U);
    assert(drv8701_set_current_limit(&handle, 3501U) == DRV8701_ERROR_OUT_OF_RANGE);
    assert(drv8701_set_vref(&handle, 4000000U) == DRV8701_ERROR_OUT_OF_RANGE);
    assert(drv8701_set_vref(&handle, 299999U) == DRV8701_ERROR_OUT_OF_RANGE);
    assert(drv8701_sleep(&handle) == DRV8701_PENDING);
    assert(step(&handle, &mock, 100U) == DRV8701_OK);
    mock.vref_uv = 0U;
    assert(drv8701_wake_up(&handle) == DRV8701_PENDING);
    assert(step(&handle, &mock, 1000U) == DRV8701_OK);
    assert(mock.vref_uv == 1050000U);
    assert(drv8701_deinit(&handle) == DRV8701_OK);
}
#endif

#if DRV8701_CFG_ENABLE_IDRIVE_CONTROL
/* Record a gate strength selected by external hardware. */
static drv8701_port_status_t mock_idrive(void *context, drv8701_idrive_t level_value)
{
    ((mock_t *)context)->idrive = level_value;
    return DRV8701_PORT_OK;
}

/* Verify approved mask, wake setting and rejection during active drive. */
static void test_idrive(void)
{
    mock_t mock = {0};
    drv8701_port_t port = make_port(&mock);
    port.capabilities |= DRV8701_CAP_IDRIVE_CONTROL;
    port.ops.write_idrive = mock_idrive;
    drv8701_config_t config = make_config(&port);
    config.gate.initial_level = DRV8701_IDRIVE_25MA;
    config.gate.allowed_levels = UINT32_C(0x0C);
    drv8701_handle_t handle = {0};
    ready(&handle, &mock, &config);
    assert(mock.idrive == DRV8701_IDRIVE_25MA);
    assert(drv8701_set_idrive(&handle, DRV8701_IDRIVE_100MA) == DRV8701_OK);
    assert(mock.idrive == DRV8701_IDRIVE_100MA);
    assert(drv8701_set_idrive(&handle, DRV8701_IDRIVE_150MA) == DRV8701_ERROR_OUT_OF_RANGE);
    assert(drv8701_drive(&handle, DRV8701_DIRECTION_FORWARD, 5000U) == DRV8701_OK);
    assert(drv8701_set_idrive(&handle, DRV8701_IDRIVE_25MA) == DRV8701_ERROR_INVALID_STATE);
    assert(drv8701_deinit(&handle) == DRV8701_OK);
}
#endif

#if DRV8701_CFG_ENABLE_CURRENT_SENSE
/* Accept a conversion and retain its token for the completion fixture. */
static drv8701_port_status_t mock_adc_start(void *context, uint32_t request_id)
{
    ((mock_t *)context)->adc_token = request_id;
    return DRV8701_PORT_PENDING;
}

/* Quiesce the mock ADC without waiting. */
static drv8701_port_status_t mock_adc_cancel(void *context)
{
    mock_t *mock = context;
    mock->adc_cancel_count++;
    return mock->fail_cancel ? DRV8701_PORT_ERROR : DRV8701_PORT_OK;
}

/* Check sample qualification, stale token rejection, timeout and late owner service. */
static void test_adc(void)
{
    mock_t mock = {0};
    drv8701_port_t port = make_port(&mock);
    port.capabilities |= DRV8701_CAP_CURRENT_SENSE;
    port.ops.start_adc = mock_adc_start;
    port.ops.cancel_adc = mock_adc_cancel;
    drv8701_config_t config = make_config(&port);
    config.current.shunt_uohm = 50000U;
    config.current.amplifier_gain_milli = 20000U;
    config.current.amplifier_offset_uv = 50000;
    config.timing.adc_timeout_us = 200U;
    drv8701_handle_t handle = {0};
    drv8701_current_sample_t sample = {0};
    ready(&handle, &mock, &config);
    assert(drv8701_get_current(&handle, &sample) == DRV8701_ERROR_NO_DATA);
    assert(drv8701_drive(&handle, DRV8701_DIRECTION_FORWARD, 5000U) == DRV8701_OK);
    assert(drv8701_request_current(&handle) == DRV8701_PENDING);
    assert(drv8701_request_current(&handle) == DRV8701_ERROR_BUSY);
    drv8701_adc_sample_t raw = {
        .request_id = mock.adc_token - 1U, .timestamp_us = mock.now + 100U,
        .voltage_uv = 3300000U, .drive_window_valid = true
    };
    drv8701_on_adc(&handle, &raw);
    assert(step(&handle, &mock, 100U) == DRV8701_PENDING);
    raw.request_id = mock.adc_token;
    drv8701_on_adc(&handle, &raw);
    assert(step(&handle, &mock, 200U) == DRV8701_OK);
    assert(drv8701_get_current(&handle, &sample) == DRV8701_OK);
    assert(sample.valid && sample.current_ma == 3250U);
    assert(drv8701_request_current(&handle) == DRV8701_PENDING);
    raw.request_id = mock.adc_token;
    raw.timestamp_us = mock.now;
    raw.drive_window_valid = false;
    drv8701_on_adc(&handle, &raw);
    assert(step(&handle, &mock, 1U) == DRV8701_OK);
    assert(drv8701_get_current(&handle, &sample) == DRV8701_OK && !sample.valid);
    assert(drv8701_request_current(&handle) == DRV8701_PENDING);
    assert(step(&handle, &mock, 200U) == DRV8701_ERROR_TIMEOUT);
    assert(mock.adc_cancel_count == 1U);
    assert(drv8701_deinit(&handle) == DRV8701_OK);
}
#endif


/* The first failed inhibit must remain visible even if a retry succeeds. */
static void test_inhibit_failure(void)
{
    mock_t mock = {0};
    drv8701_port_t port = make_port(&mock);
    drv8701_config_t config = make_config(&port);
    drv8701_handle_t handle = {0};
    drv8701_fault_info_t fault = {0};

    ready(&handle, &mock, &config);
    mock.fail_disable_once = true;
    assert(drv8701_deinit(&handle) == DRV8701_ERROR_PORT);
    assert(drv8701_get_fault(&handle, &fault) == DRV8701_OK);
    assert(fault.latched && fault.disable_failed);
    assert(drv8701_deinit(&handle) == DRV8701_OK);
}

/* Sleep must not erase the electrical reversal guard history. */
static void test_reversal_after_sleep(void)
{
    mock_t mock = {0};
    drv8701_port_t port = make_port(&mock);
    drv8701_config_t config = make_config(&port);
    drv8701_handle_t handle = {0};

    ready(&handle, &mock, &config);
    assert(drv8701_drive(&handle, DRV8701_DIRECTION_FORWARD, 5000U) == DRV8701_OK);
    assert(drv8701_sleep(&handle) == DRV8701_PENDING);
    assert(step(&handle, &mock, 100U) == DRV8701_OK);
    assert(drv8701_wake_up(&handle) == DRV8701_PENDING);
    assert(step(&handle, &mock, 1000U) == DRV8701_OK);
    assert(drv8701_drive(&handle, DRV8701_DIRECTION_REVERSE, 5000U) == DRV8701_PENDING);
    assert(step(&handle, &mock, 100U) == DRV8701_OK);
    assert(drv8701_deinit(&handle) == DRV8701_OK);
}

/* A latched ISR fault must inhibit the visible bridge before owner processing. */
static void test_snapshot_fault(void)
{
    mock_t mock = {0};
    drv8701_port_t port = make_port(&mock);
    drv8701_config_t config = make_config(&port);
    drv8701_handle_t handle = {0};
    drv8701_snapshot_t snapshot = {0};

    ready(&handle, &mock, &config);
    assert(drv8701_drive(&handle, DRV8701_DIRECTION_FORWARD, 5000U) == DRV8701_OK);
    drv8701_on_fault(&handle, true, mock.now);
    assert(drv8701_get_snapshot(&handle, &snapshot) == DRV8701_OK);
    assert(snapshot.fault.latched && snapshot.bridge == DRV8701_BRIDGE_DISABLED);
    assert(snapshot.duty == 0U && !snapshot.analog_applied);
    assert(drv8701_deinit(&handle) == DRV8701_OK);
}

#if DRV8701_CFG_ENABLE_CURRENT_SENSE
/* Reject future acquisition timestamps and retire tokens even if cancel fails. */
static void test_adc_error_paths(void)
{
    mock_t mock = {0};
    drv8701_port_t port = make_port(&mock);
    port.capabilities |= DRV8701_CAP_CURRENT_SENSE;
    port.ops.start_adc = mock_adc_start;
    port.ops.cancel_adc = mock_adc_cancel;
    drv8701_config_t config = make_config(&port);
    config.current.shunt_uohm = 50000U;
    config.current.amplifier_gain_milli = 20000U;
    config.timing.adc_timeout_us = 200U;
    drv8701_handle_t handle = {0};

    ready(&handle, &mock, &config);
    assert(drv8701_request_current(&handle) == DRV8701_PENDING);
    const drv8701_adc_sample_t raw = {
        .request_id = mock.adc_token, .timestamp_us = mock.now + 150U,
        .voltage_uv = 1000000U, .drive_window_valid = true
    };
    drv8701_on_adc(&handle, &raw);
    assert(step(&handle, &mock, 1U) == DRV8701_ERROR_TIMEOUT);
    assert(drv8701_request_current(&handle) == DRV8701_PENDING);
    mock.fail_cancel = true;
    assert(step(&handle, &mock, 200U) == DRV8701_ERROR_PORT);
    assert(!handle.adc_pending && handle.runtime.snapshot.state == DRV8701_STATE_ERROR);
    mock.fail_cancel = false;
    assert(drv8701_deinit(&handle) == DRV8701_OK);
}
#endif

int main(void)
{
    test_valid_init();
    test_invalid_config();
    test_half_bridge_pwm();
    test_port_error();
    test_bridge();
    test_fault_recovery();
    test_external_ready_fault_qualification();
    test_external_fault_wake_and_port_error();
    test_wake_fault();
    test_deadline_wrap();
    test_inhibit_failure();
    test_reversal_after_sleep();
    test_snapshot_fault();
#if DRV8701_CFG_ENABLE_VREF_CONTROL
    test_vref();
#endif
#if DRV8701_CFG_ENABLE_IDRIVE_CONTROL
    test_idrive();
#endif
#if DRV8701_CFG_ENABLE_CURRENT_SENSE
    test_adc();
    test_adc_error_paths();
#endif
    return 0;
}
