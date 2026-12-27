/** @file test_stm32f407_e.c @brief Reference adapter register-model tests. */

#include "drv8701_stm32f407_e.h"
#include "stm32f4xx.h"

#include <assert.h>
#include <stddef.h>

GPIO_TypeDef gpio_a, gpio_b;
TIM_TypeDef tim_2, tim_3;
RCC_TypeDef rcc;
EXTI_TypeDef exti;
SYSCFG_TypeDef syscfg;
uint32_t primask;
uint32_t irq_enabled;

/* Supply a valid fixed-analog configuration for each hardware topology. */
static drv8701_config_t drv8701_test_config(drv8701_topology_t topology)
{
    return (drv8701_config_t){
        .model = DRV8701_MODEL_E, .topology = topology,
        .pwm = {.frequency_hz = 20000U, .mode = DRV8701_PWM_DRIVE_BRAKE},
        .timing = {
            .wakeup_us = 1000U, .sleep_us = 100U,
            .reversal_guard_us = 100U, .recovery_timeout_us = 5000U
        }
    };
}

/* Advance the modeled clock; no register-level timing is emulated. */
static drv8701_status_t drv8701_test_step(drv8701_handle_t *handle, uint32_t delta)
{
    TIM2->CNT += delta;
    return drv8701_process(handle, TIM2->CNT);
}

/* Verify that sleep and wake guards complete with nFAULT high. */
static void drv8701_test_ready(
    drv8701_stm32f407_e_t *board,
    drv8701_handle_t *handle,
    drv8701_topology_t topology
)
{
    const drv8701_stm32f407_e_config_t hw = {.timer_clock_hz = 84000000U};
    const drv8701_config_t cfg = drv8701_test_config(topology);
    GPIOB->IDR = UINT32_C(2);
    GPIOA->IDR = 0U;

    assert(drv8701_stm32f407_e_init(board, handle, &cfg, &hw) == DRV8701_PENDING);
    assert(TIM2->PSC == 83U && TIM2->ARR == UINT32_MAX);
    assert(TIM3->CCMR1 == UINT32_C(0x40));
    assert(drv8701_test_step(handle, 100U) == DRV8701_OK);
    assert(drv8701_wake_up(handle) == DRV8701_PENDING);
    /* The register model has no W1C behavior; explicitly clear simulated EXTI. */
    EXTI->PR = 0U;
    assert(drv8701_test_step(handle, 1000U) == DRV8701_OK);
    assert(irq_enabled == 1U && !board->inhibited);
}

/* Check endpoints, neutral reversal and falling-edge inhibit even after release. */
static void drv8701_test_full_bridge(void)
{
    drv8701_stm32f407_e_t board = {0};
    drv8701_handle_t handle = {0};
    drv8701_test_ready(&board, &handle, DRV8701_TOPOLOGY_FULL_BRIDGE);

    assert(drv8701_drive(&handle, DRV8701_DIRECTION_FORWARD, 5000U) == DRV8701_OK);
    assert(board.phase_high && TIM3->ARR == 4199U && TIM3->CCR1 == 2100U);
    assert(TIM3->CCMR1 == UINT32_C(0x60) && TIM3->CR1 == TIM_CR1_CEN);
    assert(drv8701_set_duty(&handle, 10000U) == DRV8701_OK);
    assert(TIM3->CCMR1 == UINT32_C(0x50));
    assert(drv8701_set_duty(&handle, 0U) == DRV8701_OK);
    assert(TIM3->CCMR1 == UINT32_C(0x40));
    assert(drv8701_drive(&handle, DRV8701_DIRECTION_REVERSE, 5000U) == DRV8701_PENDING);
    assert(drv8701_test_step(&handle, 100U) == DRV8701_OK);
    assert(!board.phase_high && TIM3->CCR1 == 2100U);

    /* A falling edge has occurred, but nFAULT is already back high. */
    EXTI->PR = UINT32_C(2);
    drv8701_stm32f407_e_fault_irq(&board);
    assert(board.inhibited && TIM3->CCMR1 == UINT32_C(0x40));
    assert(GPIOB->BSRR == UINT32_C(0x10000));
    assert(drv8701_drive(&handle, DRV8701_DIRECTION_FORWARD, 5000U) ==
           DRV8701_ERROR_FAULT_ACTIVE);
    assert(drv8701_test_step(&handle, 1U) == DRV8701_ERROR_FAULT_ACTIVE);
    assert(drv8701_deinit(&handle) == DRV8701_OK);
    assert(irq_enabled == 0U && !board.claimed);
}

/* Check half-bridge PH restriction, port dominance and nested PRIMASK. */
static void drv8701_test_half_bridge(void)
{
    drv8701_stm32f407_e_t board = {0};
    drv8701_handle_t handle = {0};
    drv8701_test_ready(&board, &handle, DRV8701_TOPOLOGY_HALF_BRIDGE);

    assert(drv8701_drive(&handle, DRV8701_DIRECTION_FORWARD, 1U) == DRV8701_OK);
    assert(!board.phase_high && TIM3->CCR1 == 1U);
    assert(drv8701_set_duty(&handle, 9999U) == DRV8701_OK);
    assert(TIM3->CCR1 == 4199U);
    assert(drv8701_drive(&handle, DRV8701_DIRECTION_REVERSE, 5000U) ==
           DRV8701_ERROR_UNSUPPORTED);

    primask = 1U;
    assert(board.port.ops.force_disable(board.port.context) == DRV8701_PORT_OK);
    assert(primask == 1U);
    const drv8701_bridge_output_t drive = {
        .pin1 = DRV8701_PIN_LOW, .pin2 = DRV8701_PIN_PWM_ACTIVE_HIGH,
        .frequency_hz = 20000U, .duty = 5000U
    };
    assert(board.port.ops.apply_bridge(board.port.context, &drive) == DRV8701_PORT_ERROR);
    assert(board.inhibited && primask == 1U);
    primask = 0U;
    assert(drv8701_deinit(&handle) == DRV8701_OK);
}

/* Reject P and an invalid clock without claiming hardware. */
static void drv8701_test_rejection(void)
{
    drv8701_stm32f407_e_t board = {0};
    drv8701_handle_t handle = {0};
    drv8701_config_t config = drv8701_test_config(DRV8701_TOPOLOGY_FULL_BRIDGE);
    const drv8701_stm32f407_e_config_t bad = {.timer_clock_hz = 83500000U};
    config.model = DRV8701_MODEL_P;
    assert(drv8701_stm32f407_e_init(&board, &handle, &config, &bad) ==
           DRV8701_ERROR_UNSUPPORTED);
    config.model = DRV8701_MODEL_E;
    assert(drv8701_stm32f407_e_init(&board, &handle, &config, &bad) ==
           DRV8701_ERROR_OUT_OF_RANGE);
    assert(!board.claimed && board.driver == NULL);
}

int main(void)
{
    drv8701_test_rejection();
    drv8701_test_full_bridge();
    drv8701_test_half_bridge();
    return 0;
}
