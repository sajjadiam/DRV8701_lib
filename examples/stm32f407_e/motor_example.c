/** @file motor_example.c @brief Explicit-command STM32F407E application example. */

#include "motor_example.h"
#include "drv8701_stm32f407_e.h"

static drv8701_handle_t motor;
static drv8701_stm32f407_e_t board;

/* =========================================================================
 * Application initialization
 * ========================================================================= */

drv8701_status_t motor_example_init(uint32_t timer_clock_hz, uint32_t fault_priority)
{
    const drv8701_stm32f407_e_config_t hardware = {
        .timer_clock_hz = timer_clock_hz,
        .fault_irq_priority = fault_priority
    };
    const drv8701_config_t config = {
        .model = DRV8701_MODEL_E,
        .topology = DRV8701_TOPOLOGY_FULL_BRIDGE,
        .pwm = {.frequency_hz = 20000U, .mode = DRV8701_PWM_DRIVE_BRAKE},
        .current = {
            .shunt_uohm = 50000U, .amplifier_gain_milli = 20000U,
            .amplifier_offset_uv = 50000, .initial_vref_uv = 1050000U,
            .max_vref_uv = 1050000U, .max_current_ma = 1000U
        },
        .gate = {.initial_level = DRV8701_IDRIVE_25MA},
        .timing = {
            .wakeup_us = 1500U, .sleep_us = 200U,
            .reversal_guard_us = 2000U, .recovery_timeout_us = 10000U
        }
    };
    return drv8701_stm32f407_e_init(&board, &motor, &config, &hardware);
}

/* =========================================================================
 * Application owner service
 * ========================================================================= */

drv8701_status_t motor_example_service(void)
{
    if (drv8701_get_capabilities(&motor) == 0U) {
        return DRV8701_ERROR_NOT_INITIALIZED;
    }
    return drv8701_process(&motor, board.port.ops.get_time_us(board.port.context));
}

drv8701_handle_t *motor_example_handle(void)
{
    return &motor;
}

/* =========================================================================
 * Dedicated interrupt vector
 * ========================================================================= */

void EXTI1_IRQHandler(void)
{
    drv8701_stm32f407_e_fault_irq(&board);
}
