/**
 * @file drv8701_port.h
 * @brief MCU-independent hardware adaptation contract.
 *
 * @details Defines physical output requests, capability flags, ADC results and callbacks supplied
 *     by the board integration. The core does not access MCU registers or scheduler APIs directly.
 *
 * @note All port operations are bounded and non-blocking. Operations may be invoked
 * inside a short critical section; completion sources must not call back
 * synchronously from a port operation. Except where explicitly marked ISR-safe,
 *     operations execute in the serialized owner context.
 * @warning force_disable, critical_enter, critical_exit and notify_work must be safe when called in
 *     an ISR.
 * @see drv8701.h, drv8701_port_ops_t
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

/** @brief Independent nFAULT input. */
#define DRV8701_CAP_FAULT_INPUT UINT32_C(0x01)
/** @brief SNSOUT input. */
#define DRV8701_CAP_SNSOUT_INPUT UINT32_C(0x02)
/** @brief Asynchronous SO acquisition. */
#define DRV8701_CAP_CURRENT_SENSE UINT32_C(0x04)
/** @brief Adjustable VREF. */
#define DRV8701_CAP_VREF_CONTROL UINT32_C(0x08)
/** @brief Adjustable IDRIVE. */
#define DRV8701_CAP_IDRIVE_CONTROL UINT32_C(0x10)
/** @brief Both control pins support PWM. */
#define DRV8701_CAP_DUAL_PWM UINT32_C(0x20)
/** @brief Valid-window ADC triggering. */
#define DRV8701_CAP_SYNC_ADC UINT32_C(0x40)
/** @brief PH/IN1 can carry PWM. */
#define DRV8701_CAP_PWM_PIN1 UINT32_C(0x80)
/** @brief EN/IN2 can carry PWM. */
#define DRV8701_CAP_PWM_PIN2 UINT32_C(0x100)

/** @brief Platform-specific IRQ state; restore exactly the saved state. */
typedef uintptr_t drv8701_critical_token_t;

/** @brief Port operations. Context is supplied by the board integration.
 * @note A non-OK output operation triggers fail-safe handling, except BUSY
 * where explicitly documented. No operation may wait for peripherals.
 */
typedef struct {
    /**
     * @brief Claims the hardware resources for one instance.
     *
     * @details Establishes safe control pin levels and nSLEEP low before enabling notification
     *     sources. The board is responsible for safe levels during reset and before initialization.
     *
     * @param[in,out] context Board-owned context supplied by drv8701_port_t.
     *
     * @retval DRV8701_PORT_OK Resources claimed and safe levels established.
     * @retval DRV8701_PORT_ERROR The requested hardware operation failed.
     *
     * @note Execution context: serialized owner only. The operation must be bounded and
     *     non-blocking.
     */
    drv8701_port_status_t (*init)(void *context);
    /**
     * @brief Releases the hardware resources for one instance.
     *
     * @details Preserves the motion inhibit and nSLEEP low. Quiesces all interrupt and ADC
     *     completion producers associated with this instance before reporting success.
     *
     * @param[in,out] context Board-owned context supplied by drv8701_port_t.
     *
     * @retval DRV8701_PORT_OK All associated resources released and notification sources quiesced.
     * @retval DRV8701_PORT_ERROR The requested hardware operation failed.
     *
     * @note Execution context: serialized owner only. The operation must be bounded and
     *     non-blocking.
     */
    drv8701_port_status_t (*deinit)(void *context);
    /**
     * @brief Writes the physical nSLEEP control level.
     *
     * @details Changes only the requested sleep control state; hardware settling is handled by the
     *     core. A true request releases the dominant inhibit only as part of an authorized and
     *     synchronized wake or recovery sequence.
     *
     * @param[in,out] context Board-owned context supplied by drv8701_port_t.
     * @param[in] awake True drives nSLEEP high; false drives nSLEEP low.
     *
     * @retval DRV8701_PORT_OK The physical control write completed.
     * @retval DRV8701_PORT_ERROR The requested hardware operation failed.
     *
     * @note Execution context: serialized owner only. The operation must be bounded and
     *     non-blocking.
     * @warning Do not permit a racing write to override an active fault inhibit.
     */
    drv8701_port_status_t (*set_sleep)(void *context, bool awake);
    /**
     * @brief Applies a coherent control-pin and PWM configuration.
     *
     * @details Maps the physical pin modes, frequency and normalized duty to GPIO and timer
     *     outputs. Rejects unrealizable combinations rather than substituting waveforms. The update
     *     must avoid unintended drive pulses or forbidden half-bridge states.
     *
     * @param[in,out] context Board-owned context supplied by drv8701_port_t.
     * @param[in] output Borrowed physical output request, valid until the operation returns.
     *
     * @retval DRV8701_PORT_OK The requested coherent output configuration was applied.
     * @retval DRV8701_PORT_ERROR The requested hardware operation failed.
     *
     * @note Execution context: serialized owner only. The operation must be bounded and
     *     non-blocking.
     * @warning The emergency inhibit must dominate this operation even if an interrupt occurs
     *     during an update.
     */
    drv8701_port_status_t (*apply_bridge)(void *context, const drv8701_bridge_output_t *output);
    /**
     * @brief Immediately establishes a dominant motion inhibit.
     *
     * @details Forces nSLEEP low and prevents a racing or subsequent PWM/control update from
     *     enabling drive. The inhibit remains effective until an authorized synchronized wake or
     *     recovery releases it.
     *
     * @param[in,out] context Board-owned context supplied by drv8701_port_t.
     *
     * @retval DRV8701_PORT_OK The dominant inhibit was established.
     * @retval DRV8701_PORT_ERROR The requested hardware operation failed.
     *
     * @note Execution context: owner or ISR. The operation must be bounded and IRQ-safe.
     * @warning This is the immediate software protection path. It must not depend on owner
     *     scheduling, callbacks or event delivery.
     */
    drv8701_port_status_t (*force_disable)(void *context);
    /**
     * @brief Reads the normalized nFAULT input.
     *
     * @details Converts the active-low physical pin level to an asserted boolean. The core
     *     interprets signal validity according to power state. This operation cannot identify the
     *     underlying hardware fault category.
     *
     * @param[in] context Board-owned context supplied by drv8701_port_t.
     * @param[out] active True when the physical nFAULT input is low; false otherwise.
     *
     * @retval DRV8701_PORT_OK The input level was read.
     * @retval DRV8701_PORT_ERROR The requested hardware operation failed.
     *
     * @note Execution context: serialized owner only. The operation must be bounded and
     *     non-blocking.
     * @note Required unless the application explicitly allows unmonitored fault operation.
     */
    drv8701_port_status_t (*read_fault)(void *context, bool *active);
    /**
     * @brief Reads the normalized SNSOUT input.
     *
     * @details Converts the active-low current-chopping indicator to an asserted boolean. SNSOUT is
     *     not a fault code or a direct current measurement.
     *
     * @param[in] context Board-owned context supplied by drv8701_port_t.
     * @param[out] active True when the physical SNSOUT input is low; false otherwise.
     *
     * @retval DRV8701_PORT_OK The input level was read.
     * @retval DRV8701_PORT_ERROR The requested hardware operation failed.
     *
     * @note Execution context: serialized owner only. The operation must be bounded and
     *     non-blocking.
     * @note Optional; required when advertising DRV8701_CAP_SNSOUT_INPUT.
     */
    drv8701_port_status_t (*read_snsout)(void *context, bool *active);
    /**
     * @brief Starts an asynchronous acquisition of the SO voltage.
     *
     * @details Accepts a single acquisition token and configures the ADC trigger/conversion without
     *     waiting. The completion source must report the same token and the actual acquisition
     *     timestamp through drv8701_on_adc().
     *
     * @param[in,out] context Board-owned ADC and trigger context.
     * @param[in] request_id Request token; copy unchanged into the completion record.
     *
     * @retval DRV8701_PORT_PENDING Acquisition accepted; a completion notification will follow.
     * @retval DRV8701_PORT_BUSY Acquisition not accepted; no side effects.
     * @retval DRV8701_PORT_ERROR The requested hardware operation failed.
     *
     * @note Execution context: serialized owner only. The operation must be bounded and
     *     non-blocking.
     * @note Optional; pair with cancel_adc when advertising DRV8701_CAP_CURRENT_SENSE.
     */
    drv8701_port_status_t (*start_adc)(void *context, uint32_t request_id);
    /**
     * @brief Cancels the outstanding SO acquisition.
     *
     * @details Aborts or disarms the conversion and quiesces its completion source before returning
     *     success. The operation may not busy-wait for ADC/DMA completion.
     *
     * @param[in,out] context Board-owned context supplied by drv8701_port_t.
     *
     * @retval DRV8701_PORT_OK Acquisition canceled or already inactive, and its completion source
     *     quiesced.
     * @retval DRV8701_PORT_ERROR The requested hardware operation failed.
     *
     * @note Execution context: serialized owner only. The operation must be bounded and
     *     non-blocking.
     * @note Required when start_adc is provided.
     */
    drv8701_port_status_t (*cancel_adc)(void *context);
    /**
     * @brief Applies a requested voltage to the VREF pin.
     *
     * @details Controls the external DAC or reference actuator. The board must respect actual AVDD,
     *     analog input limits and the sleep-power state; a reported successful operation requires a
     *     stable output.
     *
     * @param[in,out] context Board-owned context supplied by drv8701_port_t.
     * @param[in] voltage_uv Requested VREF pin voltage in microvolts.
     *
     * @retval DRV8701_PORT_OK The requested stable voltage is applied.
     * @retval DRV8701_PORT_BUSY The request was not accepted; output is unchanged.
     * @retval DRV8701_PORT_ERROR The requested hardware operation failed.
     *
     * @note Execution context: serialized owner only. The operation must be bounded and
     *     non-blocking.
     * @note Optional; required when advertising DRV8701_CAP_VREF_CONTROL.
     */
    drv8701_port_status_t (*write_vref)(void *context, uint32_t voltage_uv);
    /**
     * @brief Selects an approved IDRIVE hardware setting.
     *
     * @details Controls the external gate-strength selection circuit. Only the normal OCP-enabled
     *     levels are accepted; the operation must not select the protection-disabled strap.
     *
     * @param[in,out] context Board-owned context supplied by drv8701_port_t.
     * @param[in] level Requested gate-drive strength from drv8701_idrive_t.
     *
     * @retval DRV8701_PORT_OK The requested stable setting is applied.
     * @retval DRV8701_PORT_BUSY The request was not accepted; output is unchanged.
     * @retval DRV8701_PORT_ERROR The requested hardware operation failed.
     *
     * @note Execution context: serialized owner only. The operation must be bounded and
     *     non-blocking.
     * @note Optional; required when advertising DRV8701_CAP_IDRIVE_CONTROL.
     */
    drv8701_port_status_t (*write_idrive)(void *context, drv8701_idrive_t level);
    /**
     * @brief Reads the shared monotonic microsecond counter.
     *
     * @details Returns a timestamp modulo 2^32. The source must not use adjustable wall-clock time;
     *     all driver timestamps and deadlines use this same timebase.
     *
     * @param[in] context Board-owned context supplied by drv8701_port_t.
     *
     * @return Current timestamp in microseconds, modulo 2^32.
     *
     * @note Execution context: serialized owner only. The operation must be bounded and
     *     non-blocking.
     */
    uint32_t (*get_time_us)(void *context);
    /**
     * @brief Notifies the owner that driver service may be required.
     *
     * @details Provides a scheduling hint only. The application may post a BEVH event, wake a task
     *     or set its own flag. Notification loss must be covered by the integrator's fallback
     *     service.
     *
     * @param[in,out] context Board-owned context supplied by drv8701_port_t.
     *
     * @note Execution context: owner or ISR. The operation must be bounded and IRQ-safe.
     * @note Optional; the operation pointer may be NULL.
     * @warning Do not call driver APIs or execute application callbacks from this operation.
     */
    void (*notify_work)(void *context);
    /**
     * @brief Enters a short driver-specific critical section.
     *
     * @details Excludes all relevant notification producers and saves the previous interrupt state.
     *     The mechanism must be valid for the board's interrupt nesting and ownership model.
     *
     * @param[in,out] context Board-owned context supplied by drv8701_port_t.
     *
     * @return Opaque token containing the state needed by the paired critical_exit call.
     *
     * @note Execution context: owner or ISR. The operation must be bounded and IRQ-safe.
     * @warning Do not use a blocking mutex on an ISR path.
     */
    drv8701_critical_token_t (*critical_enter)(void *context);
    /**
     * @brief Leaves a driver-specific critical section.
     *
     * @details Restores the exact interrupt state saved by critical_enter. Correctly handles nested
     *     critical sections without unconditionally enabling interrupts.
     *
     * @param[in,out] context Board-owned context supplied by drv8701_port_t.
     * @param[in] token Token returned by the matching critical_enter call.
     *
     * @note Execution context: owner or ISR. The operation must be bounded and IRQ-safe.
     * @pre A matching critical section is active.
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
