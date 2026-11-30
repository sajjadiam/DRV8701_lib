/**
 * @file motor_example.h
 * @brief Owner-context integration example; never starts motion automatically.
 */
#ifndef MOTOR_EXAMPLE_H
#define MOTOR_EXAMPLE_H

#include "drv8701.h"

/**
 * @brief Initializes the reference board in the inhibited sleep state.
 * @param[in] timer_clock_hz Actual TIM2/TIM3 input clock in hertz.
 * @param[in] fault_priority Logical NVIC priority chosen by the application.
 * @return Driver initialization status; DRV8701_PENDING means accepted.
 * @note Invoke once after configuring the system clock.
 */
drv8701_status_t motor_example_init(uint32_t timer_clock_hz, uint32_t fault_priority);

/**
 * @brief Services the driver from the application's owner loop.
 * @return Current processing result or DRV8701_ERROR_NOT_INITIALIZED.
 * @note Call regularly, including as a fallback for lost wake-up notifications.
 */
drv8701_status_t motor_example_service(void);

/**
 * @brief Returns the example's caller-owned driver handle.
 * @return Stable instance pointer; use only through the public driver API.
 * @note Mutating APIs remain owner-context only; this does not initialize the handle.
 */
drv8701_handle_t *motor_example_handle(void);

/**
 * @brief Dedicated EXTI1 vector for this standalone example.
 * @note Merge the call into the project's existing vector if one already exists.
 */
void EXTI1_IRQHandler(void);

#endif
