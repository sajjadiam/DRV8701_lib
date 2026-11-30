/**
 * @file drv8701_stm32f407_e.h
 * @brief Fixed-resource CMSIS reference port for DRV8701E.
 *
 * @details PA5: PH, PA6 (AF2/TIM3_CH1): EN, PB0: nSLEEP, PB1: nFAULT/EXTI1.
 * TIM2 is a dedicated 1 MHz timebase. TIM3, TIM2 and EXTI1 are exclusively owned.
 * The reference implementation is not hardware-qualified.
 */
#ifndef DRV8701_STM32F407_E_H
#define DRV8701_STM32F407_E_H

#include "drv8701.h"

/** @brief Reference-port minimum PWM frequency, in hertz. */
#define DRV8701_STM32F407_E_PWM_MIN_HZ UINT32_C(10000)

/** @brief Reference-port maximum PWM frequency, in hertz. */
#define DRV8701_STM32F407_E_PWM_MAX_HZ UINT32_C(30000)

/** @brief Board clock and interrupt settings supplied by the integrator. */
typedef struct {
    uint32_t timer_clock_hz; /**< Actual TIM2/TIM3 input clock, 10–84 MHz, whole MHz. */
    uint32_t fault_irq_priority; /**< CMSIS encoded logical NVIC priority, before shifting. */
} drv8701_stm32f407_e_config_t;

/**
 * @brief Caller-owned reference port storage.
 *
 * @details Zero-initialize before first use. Do not copy or modify fields after
 * initialization. This fixed-resource implementation supports one physical instance.
 */
typedef struct {
    drv8701_port_t port; /**< Core port descriptor, retained by the driver. */
    drv8701_handle_t *driver; /**< Driver receiving the EXTI fault notification. */
    drv8701_stm32f407_e_config_t hardware; /**< Copied clock/priority configuration. */
    drv8701_topology_t topology; /**< E full-bridge or E half-bridge topology. */
    bool claimed; /**< Dedicated peripherals are owned. */
    bool inhibited; /**< Dominant inhibit is active. */
    bool en_low; /**< EN commanded to the forced-inactive state. */
    bool phase_high; /**< Last commanded PH level. */
} drv8701_stm32f407_e_t;

/**
 * @brief Binds and initializes the reference port and portable driver.
 *
 * @details Overrides config->port with the internal descriptor. Accepts only
 * DRV8701E with drive-brake PWM and fixed VREF/IDRIVE. ADC and SNSOUT are not
 * exposed by this port. No motor command or automatic wake is issued.
 *
 * @param[in,out] board Zero-initialized, caller-owned port storage.
 * @param[in,out] handle Zero-initialized or successfully deinitialized driver.
 * @param[in] config Driver settings; copied by drv8701_init().
 * @param[in] hardware Actual timer clock and logical interrupt priority.
 *
 * @retval DRV8701_PENDING Initialization accepted; service the sleep guard.
 * @retval DRV8701_ERROR_INVALID_ARG A required pointer or setting is invalid.
 * @retval DRV8701_ERROR_INVALID_STATE Port or driver already owns resources.
 * @retval DRV8701_ERROR_UNSUPPORTED Model or modulation is not supported.
 * @retval DRV8701_ERROR_OUT_OF_RANGE A clock or driver limit is invalid.
 * @retval DRV8701_ERROR_PORT A port operation failed; deinit is required.
 *
 * @pre The system clock is stable; the named GPIO pins, timers and EXTI line
 *      are unused by other code. External nSLEEP/EN pull-downs and nFAULT
 *      pull-up are installed and verified. Run in the serialized owner context.
 * @warning No clock-tree changes, STOP mode, or conflicting HAL/LL operations
 *          while the port owns the peripherals.
 * @see drv8701_deinit(), drv8701_process(), drv8701_stm32f407_e_fault_irq()
 */
drv8701_status_t drv8701_stm32f407_e_init(
    drv8701_stm32f407_e_t *board,
    drv8701_handle_t *handle,
    const drv8701_config_t *config,
    const drv8701_stm32f407_e_config_t *hardware
);

/**
 * @brief Services the dedicated nFAULT falling-edge EXTI interrupt.
 *
 * @details A pending falling edge is an assertion even if the pin has already
 * returned high. Acknowledge EXTI, then invoke the core's immediate inhibit path.
 * Rising edges are not enabled; pin health is checked by the core on wake.
 *
 * @param[in,out] board Port associated with the active EXTI1 interrupt.
 * @pre Call from EXTI1_IRQHandler while this port owns the line.
 * @note ISR-safe; no application callback or blocking operation is performed.
 * @warning This is not a hardware-independent emergency-stop circuit.
 */
void drv8701_stm32f407_e_fault_irq(drv8701_stm32f407_e_t *board);

#endif
