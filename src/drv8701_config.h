/** @file drv8701_config.h
 * @brief Build-wide feature switches and timing constants.
 * @warning Use identical settings in every translation unit.
 */
#ifndef DRV8701_CONFIG_H
#define DRV8701_CONFIG_H

/** @brief Compile support for SO acquisition and calibration. */
#ifndef DRV8701_CFG_ENABLE_CURRENT_SENSE
#define DRV8701_CFG_ENABLE_CURRENT_SENSE 1
#endif
/** @brief Compile support for adjustable VREF. */
#ifndef DRV8701_CFG_ENABLE_VREF_CONTROL
#define DRV8701_CFG_ENABLE_VREF_CONTROL 1
#endif
/** @brief Compile support for adjustable IDRIVE. */
#ifndef DRV8701_CFG_ENABLE_IDRIVE_CONTROL
#define DRV8701_CFG_ENABLE_IDRIVE_CONTROL 1
#endif
/** @brief Compile optional event callbacks. */
#ifndef DRV8701_CFG_ENABLE_CALLBACKS
#define DRV8701_CFG_ENABLE_CALLBACKS 1
#endif
#if (DRV8701_CFG_ENABLE_CURRENT_SENSE != 0 && DRV8701_CFG_ENABLE_CURRENT_SENSE != 1) || \
    (DRV8701_CFG_ENABLE_VREF_CONTROL != 0 && DRV8701_CFG_ENABLE_VREF_CONTROL != 1) || \
    (DRV8701_CFG_ENABLE_IDRIVE_CONTROL != 0 && DRV8701_CFG_ENABLE_IDRIVE_CONTROL != 1) || \
    (DRV8701_CFG_ENABLE_CALLBACKS != 0 && DRV8701_CFG_ENABLE_CALLBACKS != 1)
#error "DRV8701 feature switches must be 0 or 1"
#endif

/** @brief Normalized drive duty upper bound (100%). */
#define DRV8701_DUTY_MAX 10000U
/** @brief Maximum IC input PWM frequency, not the board's safe frequency. */
#define DRV8701_PWM_MAX_HZ 100000UL
/** @brief Minimum software wake guard, TI SLVSCX5B section 6.5. */
#define DRV8701_WAKE_MIN_US 1000UL
/** @brief Minimum software sleep guard, TI SLVSCX5B section 6.5. */
#define DRV8701_SLEEP_MIN_US 100UL
/** @brief Maximum unambiguous relative interval for modular 32-bit deadlines. */
#define DRV8701_INTERVAL_MAX_US 0x7FFFFFFFUL
/** @brief Lowest recommended VREF for specified chopping accuracy. */
#define DRV8701_VREF_MIN_UV 300000UL
#endif
