/**
 * @file drv8701_config.h
 * @brief Compile-time feature switches and shared numeric limits.
 *
 * @details Override feature switches consistently in the build configuration before including any
 *     driver header. A value of 1 enables support; 0 disables support. Public operation
 *     declarations remain available.
 *
 * @warning Use identical macro values in all translation units; inconsistent settings can change
 *     the instance layout and break binary compatibility.
 * @see drv8701.h
 */
#ifndef DRV8701_CONFIG_H
#define DRV8701_CONFIG_H

/**
 * @brief Enables asynchronous SO acquisition and current conversion.
 *
 * @details Set to 1 (default) to include ADC mailbox and sample storage; set to 0 to exclude that
 *     storage and disable current-sense operations.
 */
#ifndef DRV8701_CFG_ENABLE_CURRENT_SENSE
#define DRV8701_CFG_ENABLE_CURRENT_SENSE 1
#endif
/**
 * @brief Enables software adjustment of the VREF target.
 *
 * @details Set to 1 (default) to include adjustable-reference support; set to 0 to disable it. A
 *     fixed hardware reference remains valid.
 */
#ifndef DRV8701_CFG_ENABLE_VREF_CONTROL
#define DRV8701_CFG_ENABLE_VREF_CONTROL 1
#endif
/**
 * @brief Enables software adjustment of IDRIVE.
 *
 * @details Set to 1 (default) to support an external gate-strength actuator; set to 0 to disable
 *     adjustable IDRIVE. A fixed hardware setting remains valid.
 */
#ifndef DRV8701_CFG_ENABLE_IDRIVE_CONTROL
#define DRV8701_CFG_ENABLE_IDRIVE_CONTROL 1
#endif
/**
 * @brief Enables optional owner-context event callbacks.
 *
 * @details Set to 1 (default) to permit callbacks from process; set to 0 to disable delivery. Fault
 *     latching and state-machine operation must remain independent of callbacks.
 */
#ifndef DRV8701_CFG_ENABLE_CALLBACKS
#define DRV8701_CFG_ENABLE_CALLBACKS 1
#endif
#if (DRV8701_CFG_ENABLE_CURRENT_SENSE != 0 && DRV8701_CFG_ENABLE_CURRENT_SENSE != 1) || \
    (DRV8701_CFG_ENABLE_VREF_CONTROL != 0 && DRV8701_CFG_ENABLE_VREF_CONTROL != 1) || \
    (DRV8701_CFG_ENABLE_IDRIVE_CONTROL != 0 && DRV8701_CFG_ENABLE_IDRIVE_CONTROL != 1) || \
    (DRV8701_CFG_ENABLE_CALLBACKS != 0 && DRV8701_CFG_ENABLE_CALLBACKS != 1)
#error "DRV8701 feature switches must be 0 or 1"
#endif

/**
 * @brief Maximum normalized drive fraction.
 *
 * @details 10000 represents 100 percent; one unit represents 0.01 percent. Hardware timer
 *     resolution may be lower.
 */
#define DRV8701_DUTY_MAX 10000U
/**
 * @brief Maximum IC input PWM frequency in hertz.
 *
 * @note The board and port may impose a lower operating limit.
 */
#define DRV8701_PWM_MAX_HZ 100000UL
/**
 * @brief Minimum software wake-up guard in microseconds.
 *
 * @details Based on the specified 1 ms maximum hardware wake-up time in TI SLVSCX5B, section 6.5.
 *     Board integration may require additional margin.
 */
#define DRV8701_WAKE_MIN_US 1000UL
/**
 * @brief Minimum software sleep-entry guard in microseconds.
 *
 * @details Based on the specified 100 us maximum hardware sleep-entry time in TI SLVSCX5B, section
 *     6.5.
 */
#define DRV8701_SLEEP_MIN_US 100UL
/**
 * @brief Maximum unambiguous relative interval in microseconds.
 *
 * @details Limits a modulo-2^32 time comparison to less than half the counter range. The service
 *     gap must also satisfy the timebase contract.
 */
#define DRV8701_INTERVAL_MAX_US 0x7FFFFFFFUL
/**
 * @brief Lower recommended VREF bound in microvolts.
 *
 * @note This is the software limit for the specified chopping-accuracy region, not a claim that all
 *     lower voltages are electrically forbidden.
 */
#define DRV8701_VREF_MIN_UV 300000UL
#endif
