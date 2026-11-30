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
    assert(!mock->awake);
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
    (void)context;
    *active = false;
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

int main(void)
{
    test_valid_init();
    test_invalid_config();
    test_half_bridge_pwm();
    test_port_error();
    return 0;
}
