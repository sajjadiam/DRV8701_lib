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
    bool fault_active;
    unsigned int callbacks;
    drv8701_handle_t *handle;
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
    mock->output = *output;
    return mock->fail_apply ? DRV8701_PORT_ERROR : DRV8701_PORT_OK;
}

/* Capture the independent motion inhibit. */
static drv8701_port_status_t mock_disable(void *context)
{
    mock_t *mock = context;
    mock->inhibits++;
    mock->awake = false;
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

int main(void)
{
    test_valid_init();
    test_invalid_config();
    test_half_bridge_pwm();
    test_port_error();
    test_bridge();
    test_fault_recovery();
    test_wake_fault();
    test_deadline_wrap();
    return 0;
}
