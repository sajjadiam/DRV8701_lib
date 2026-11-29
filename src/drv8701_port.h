/** @file drv8701_port.h
 * @brief Platform contract; no MCU or scheduler dependencies.
 * @details All operations are bounded and non-blocking. Normal operations run
 * in the owner context. Only force_disable, critical_enter/exit and notify_work
 * may be invoked in an ISR; these must be IRQ-safe and non-blocking.
 */
#ifndef DRV8701_PORT_H
#define DRV8701_PORT_H

#include <stdbool.h>
#include <stdint.h>

/** @brief Port operation outcome. PENDING is valid only for ADC start. */
typedef enum {
    DRV8701_PORT_OK = 0, /**< Operation complete. */
    DRV8701_PORT_PENDING, /**< ADC accepted; completion follows asynchronously. */
    DRV8701_PORT_BUSY, /**< Not accepted; no side effects. */
    DRV8701_PORT_ERROR /**< Failure; output may be indeterminate. */
} drv8701_port_status_t;

/** @brief Normalized physical logic output mode. */
typedef enum {
    DRV8701_PIN_LOW = 0, /**< Constant low. */
    DRV8701_PIN_HIGH, /**< Constant high. */
    DRV8701_PIN_PWM_ACTIVE_HIGH, /**< High during drive fraction. */
    DRV8701_PIN_PWM_ACTIVE_LOW /**< Low during drive fraction. */
} drv8701_pin_mode_t;

/** @brief One coherent physical control-pair update, not a motor command. */
typedef struct {
    drv8701_pin_mode_t pin1; /**< PH or IN1. */
    drv8701_pin_mode_t pin2; /**< EN or IN2. */
    uint32_t frequency_hz; /**< Requested PWM frequency in Hz. */
    uint16_t duty; /**< Drive fraction in 0..10000, independent of polarity. */
} drv8701_bridge_output_t;

/** @brief Electrical IDRIVE choices with high-side VDS monitor enabled. */
typedef enum {
    DRV8701_IDRIVE_6MA = 0, /**< 6/12.5 mA source/sink. */
    DRV8701_IDRIVE_12_5MA, /**< 12.5/25 mA. */
    DRV8701_IDRIVE_25MA, /**< 25/50 mA. */
    DRV8701_IDRIVE_100MA, /**< 100/200 mA. */
    DRV8701_IDRIVE_150MA /**< 150/300 mA. */
} drv8701_idrive_t;

/** @brief Physical ADC result captured for a specific request. */
typedef struct {
    uint32_t request_id; /**< Token supplied by start_adc; copied unchanged. */
    uint32_t timestamp_us; /**< Monotonic acquisition time, not IRQ arrival time. */
    uint32_t voltage_uv; /**< Calibrated voltage at SO pin, in microvolts. */
    bool drive_window_valid; /**< Port verified valid shunt-conduction window. */
    bool saturated; /**< ADC or analog measurement saturated. */
} drv8701_adc_sample_t;

/** @brief Board/port capabilities, intersected with compiled and chip features. */
#define DRV8701_CAP_FAULT_INPUT UINT32_C(0x01) /**< Independent nFAULT input. */
#define DRV8701_CAP_SNSOUT_INPUT UINT32_C(0x02) /**< SNSOUT input. */
#define DRV8701_CAP_CURRENT_SENSE UINT32_C(0x04) /**< Asynchronous SO acquisition. */
#define DRV8701_CAP_VREF_CONTROL UINT32_C(0x08) /**< Adjustable VREF. */
#define DRV8701_CAP_IDRIVE_CONTROL UINT32_C(0x10) /**< Adjustable IDRIVE. */
#define DRV8701_CAP_DUAL_PWM UINT32_C(0x20) /**< Both control pins support PWM. */
#define DRV8701_CAP_SYNC_ADC UINT32_C(0x40) /**< Valid-window ADC triggering. */
#define DRV8701_CAP_PWM_PIN1 UINT32_C(0x80) /**< PH/IN1 can carry PWM. */
#define DRV8701_CAP_PWM_PIN2 UINT32_C(0x100) /**< EN/IN2 can carry PWM. */

/** @brief Platform-specific IRQ state; restore exactly the saved state. */
typedef uintptr_t drv8701_critical_token_t;

/** @brief Port operations. Context is supplied by the board integration.
 * @note A non-OK output operation triggers fail-safe handling, except BUSY
 * where explicitly documented. No operation may wait for peripherals.
 */
typedef struct {
    /** @brief Claim resources and establish nSLEEP low plus safe pin levels.
     * @param context Board context. @return OK or ERROR.
     */
    drv8701_port_status_t (*init)(void *context);
    /** @brief Release resources; keep nSLEEP low and motion inhibited.
     * @param context Board context. @return OK or ERROR.
     */
    drv8701_port_status_t (*deinit)(void *context);
    /** @brief Drive nSLEEP; high means awake request.
     * @param context Board context. @param awake Logical nSLEEP level.
     * @return OK after physical write, or ERROR.
     */
    drv8701_port_status_t (*set_sleep)(void *context, bool awake);
    /** @brief Apply both control pins coherently; reject unsupported waveforms.
     * @param context Board context. @param output Borrowed physical request.
     * @return OK when applied, or ERROR. No deferred completion.
     * @warning No unintended drive pulse or invalid half-bridge combination.
     */
    drv8701_port_status_t (*apply_bridge)(void *context, const drv8701_bridge_output_t *output);
    /** @brief IRQ-safe dominant inhibit: force nSLEEP low and prevent PWM re-enable.
     * @param context Board context. @return OK or ERROR; failure is latched.
     * @note Must dominate racing apply_bridge; set_sleep(true) releases inhibit
     * only on explicit owner recovery after synchronized fault checks.
     */
    drv8701_port_status_t (*force_disable)(void *context);
    /** @brief Read active-low nFAULT, normalized to asserted=true.
     * @param context Board context. @param active Output boolean.
     * @return OK or ERROR. Required for default safety profile.
     */
    drv8701_port_status_t (*read_fault)(void *context, bool *active);
    /** @brief Read SNSOUT, normalized to asserted=true.
     * @param context Board context. @param active Output boolean.
     * @return OK or ERROR. Optional.
     */
    drv8701_port_status_t (*read_snsout)(void *context, bool *active);
    /** @brief Start asynchronous SO capture for a unique token.
     * @param context Board context. @param request_id Completion token.
     * @return PENDING if accepted, BUSY without side effects, or ERROR.
     */
    drv8701_port_status_t (*start_adc)(void *context, uint32_t request_id);
    /** @brief Cancel ADC and quiesce its completion source before returning OK.
     * @param context Board context. @return OK or ERROR. Required with start_adc.
     */
    drv8701_port_status_t (*cancel_adc)(void *context);
    /** @brief Set actual VREF pin voltage, respecting AVDD and sleep power state.
     * @param context Board context. @param voltage_uv Pin voltage in microvolts.
     * @return OK only once stable, BUSY without change, or ERROR.
     */
    drv8701_port_status_t (*write_vref)(void *context, uint32_t voltage_uv);
    /** @brief Set one of five OCP-enabled IDRIVE levels using external hardware.
     * @param context Board context. @param level Approved drive strength.
     * @return OK once stable, BUSY without change, or ERROR.
     */
    drv8701_port_status_t (*write_idrive)(void *context, drv8701_idrive_t level);
    /** @brief Read monotonic modulo-2^32 microsecond time.
     * @param context Board context. @return Current counter value.
     */
    uint32_t (*get_time_us)(void *context);
    /** @brief Hint owner that processing is needed, optionally from ISR.
     * @param context Board context. May be NULL as an operation.
     * @warning Must not call driver APIs or block; notification loss is handled
     * by the integrator's service fallback.
     */
    void (*notify_work)(void *context);
    /** @brief Exclude all driver notification producers and preserve IRQ state.
     * @param context Board context. @return Token for paired exit.
     */
    drv8701_critical_token_t (*critical_enter)(void *context);
    /** @brief Restore state saved by critical_enter, including nested use.
     * @param context Board context. @param token Saved token.
     */
    void (*critical_exit)(void *context, drv8701_critical_token_t token);
} drv8701_port_ops_t;

/** @brief Immutable port descriptor, retained for the instance lifetime. */
typedef struct {
    void *context; /**< Board-owned hardware context; lifetime spans init/deinit. */
    drv8701_port_ops_t ops; /**< Operation table; optional operations may be NULL. */
    uint32_t capabilities; /**< Physical capability bitmask. */
    uint32_t min_pwm_hz; /**< Minimum realizable frequency, nonzero. */
    uint32_t max_pwm_hz; /**< Board-safe maximum, <= IC maximum. */
} drv8701_port_t;
#endif
