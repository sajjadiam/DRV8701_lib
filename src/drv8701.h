/**
 * @file drv8701.h
 * @brief Public interface for the DRV8701E/P motor gate driver.
 *
 * @details Defines the C11 API, configuration, diagnostics and caller-owned instance storage for
 *     full-bridge and half-bridge operation. The driver is non-blocking and scheduler-independent;
 *     it owns no heap, event queue, dispatcher or timer manager.
 *
 * @note Unless explicitly marked ISR-safe, functions must run in one serialized owner context.
 *     Getters are permitted from the optional callback; mutating APIs and process are not
 *     reentrant.
 * @note DRV8701_OK denotes completion of the software operation. DRV8701_PENDING denotes acceptance
 *     without completion. Neither implies mechanical motion or measured output.
 * @see drv8701_port.h, drv8701_config.h
 */
#ifndef DRV8701_H
#define DRV8701_H

#include <stdbool.h>
#include <stdint.h>
#include "drv8701_config.h"
#include "drv8701_port.h"

/** @brief Modulo-2^32 monotonic microsecond timestamp. */
typedef uint32_t drv8701_time_t;
/** @brief Caller-owned, statically allocatable driver instance. */
typedef struct drv8701_handle drv8701_handle_t;

/** @brief Hardware variant, fixed at initialization. */
typedef enum {
    DRV8701_MODEL_E = 0, /**< PH/EN. */
    DRV8701_MODEL_P /**< IN1/IN2. */
} drv8701_model_t;
/** @brief Physical board topology, not a runtime IC register. */
typedef enum {
    DRV8701_TOPOLOGY_FULL_BRIDGE = 0, /**< Four FETs. */
    DRV8701_TOPOLOGY_HALF_BRIDGE /**< SH2 half bridge per TI section 7.3.2. */
} drv8701_topology_t;
/** @brief Requested direction; reverse unsupported in half bridge. */
typedef enum {
    DRV8701_DIRECTION_FORWARD = 0, /**< Full forward or half drive. */
    DRV8701_DIRECTION_REVERSE /**< Full reverse. */
} drv8701_direction_t;
/** @brief PWM inactive interval semantics. */
typedef enum {
    DRV8701_PWM_DRIVE_BRAKE = 0, /**< Low-side slow decay. */
    DRV8701_PWM_DRIVE_COAST /**< High impedance, P only. */
} drv8701_pwm_mode_t;
/** @brief Lifecycle state, separate from commanded bridge state. */
typedef enum {
    DRV8701_STATE_UNINITIALIZED = 0, /**< No owned port. */
    DRV8701_STATE_SLEEP, /**< Sleep guard elapsed. */
    DRV8701_STATE_WAKING, /**< Wake guard pending. */
    DRV8701_STATE_READY, /**< Commands eligible. */
    DRV8701_STATE_SLEEPING, /**< Sleep guard pending. */
    DRV8701_STATE_FAULT, /**< Inhibited until explicit recovery. */
    DRV8701_STATE_RECOVERING, /**< Recovery sequence pending. */
    DRV8701_STATE_ERROR /**< Port failure; deinit/reinit required. */
} drv8701_state_t;
/** @brief Commanded output, not observed MOSFET or shaft state. */
typedef enum {
    DRV8701_BRIDGE_DISABLED = 0, /**< nSLEEP low/inhibit commanded. */
    DRV8701_BRIDGE_BRAKE, /**< Low-side brake. */
    DRV8701_BRIDGE_COAST, /**< P high impedance while awake. */
    DRV8701_BRIDGE_FORWARD, /**< Forward/half drive. */
    DRV8701_BRIDGE_REVERSE /**< Full reverse. */
} drv8701_bridge_state_t;
/** @brief Synchronous acceptance or completion result. */
typedef enum {
    DRV8701_OK = 0, /**< Completed. */
    DRV8701_PENDING, /**< Accepted, awaits process/ADC. */
    DRV8701_ERROR_INVALID_ARG, /**< Invalid pointer, enum or config. */
    DRV8701_ERROR_INVALID_STATE, /**< Operation forbidden in current state. */
    DRV8701_ERROR_NOT_INITIALIZED, /**< No initialized instance. */
    DRV8701_ERROR_UNSUPPORTED, /**< Chip/board/build lacks feature. */
    DRV8701_ERROR_BUSY, /**< Request not accepted; retry later. */
    DRV8701_ERROR_TIMEOUT, /**< Deadline exceeded. */
    DRV8701_ERROR_FAULT_ACTIVE, /**< Motion inhibited by fault latch. */
    DRV8701_ERROR_PORT, /**< Platform operation failed. */
    DRV8701_ERROR_NO_DATA, /**< No valid result available. */
    DRV8701_ERROR_OUT_OF_RANGE /**< Value exceeds approved limits. */
} drv8701_status_t;

/** @brief Latest SO sample; current is a magnitude estimate, not motor sign. */
typedef struct {
    drv8701_time_t timestamp_us; /**< Acquisition time. */
    uint32_t voltage_uv; /**< Actual SO voltage. */
    uint32_t current_ma; /**< Estimated shunt current magnitude. */
    bool valid; /**< Verified conduction window and valid calibration. */
    bool saturated; /**< Saturation invalidates current estimate. */
} drv8701_current_sample_t;
/** @brief Aggregated hardware fault and persistent software latch. */
typedef struct {
    bool input_known; /**< nFAULT level meaningful only when awake and monitored. */
    bool active; /**< Last known nFAULT assertion. */
    bool latched; /**< Motion inhibited even after nFAULT release. */
    bool disable_failed; /**< Emergency inhibit operation failed. */
    uint32_t count; /**< Saturating observed assertion count. */
    drv8701_time_t timestamp_us; /**< Last observed assertion. */
} drv8701_fault_info_t;
/** @brief Optional coalesced notification categories, not a lossless stream. */
typedef enum {
    DRV8701_EVENT_READY = 0, /**< Wake complete. */
    DRV8701_EVENT_SLEEP_ENTERED, /**< Sleep guard complete. */
    DRV8701_EVENT_STATE_CHANGED, /**< Lifecycle changed. */
    DRV8701_EVENT_BRIDGE_CHANGED, /**< Commanded bridge changed. */
    DRV8701_EVENT_PWM_CHANGED, /**< Applied PWM configuration changed. */
    DRV8701_EVENT_FAULT_ASSERTED, /**< Fault observed, even if already released. */
    DRV8701_EVENT_FAULT_RELEASED, /**< Observed release; does not clear a latch. */
    DRV8701_EVENT_FAULT_RECOVERED, /**< Explicit recovery completed, no motion. */
    DRV8701_EVENT_CURRENT_LIMIT_ASSERTED, /**< SNSOUT observed active. */
    DRV8701_EVENT_CURRENT_LIMIT_RELEASED, /**< SNSOUT observed inactive. */
    DRV8701_EVENT_CURRENT_SAMPLE, /**< Latest acquisition result updated. */
    DRV8701_EVENT_CURRENT_LIMIT_CHANGED, /**< Applied VREF target changed. */
    DRV8701_EVENT_IDRIVE_CHANGED, /**< Applied gate strength changed. */
    DRV8701_EVENT_ERROR /**< Async or port failure. */
} drv8701_event_type_t;
/** @brief Borrowed notification; use snapshot for associated latest data. */
typedef struct {
    drv8701_event_type_t type; /**< Category. */
    drv8701_time_t timestamp_us; /**< Processing time; fault assertion and ADC sample use observation/acquisition time. */
    drv8701_status_t status; /**< Result associated with notification. */
} drv8701_event_t;
/**
 * @brief Receives optional driver notifications in the owner context.
 *
 * @details Notifications are coalesced rather than queued. Use the corresponding getter for the
 *     latest complete record. The callback runs synchronously within drv8701_process().
 *
 * @param[in] handle Instance that generated the notification; access through read-only getters.
 * @param[in] event Borrowed event record, valid until the callback returns. Copy it before
 *     asynchronous posting.
 * @param[in] user_context Application-owned context supplied in drv8701_config_t; may be NULL.
 *
 * @warning Must be bounded and non-blocking. Do not call mutating driver APIs or reenter
 *     drv8701_process().
 * @see drv8701_event_t, drv8701_process()
 */
typedef void (*drv8701_event_callback_t) (
    drv8701_handle_t *handle,
    const drv8701_event_t *event,
    void *user_context
);

/** @brief Initial PWM settings. */
typedef struct {
    uint32_t frequency_hz; /**< Board-qualified frequency. */
    drv8701_pwm_mode_t mode; /**< Inactive interval. */
} drv8701_pwm_config_t;
/** @brief Board-specific current calibration and VREF limits. */
typedef struct {
    uint32_t shunt_uohm; /**< Shunt resistance in microohms, nonzero for conversion. */
    uint32_t amplifier_gain_milli; /**< Gain times 1000 (nominal 20000). */
    int32_t amplifier_offset_uv; /**< Calibrated SO offset, nominal 50000. */
    uint32_t initial_vref_uv; /**< Fixed or initial programmable VREF. */
    uint32_t max_vref_uv; /**< Board-qualified ceiling <= actual AVDD (never above 5200000 uV). */
    uint32_t max_current_ma; /**< Board-approved chopping setpoint ceiling. */
} drv8701_current_config_t;
/** @brief Gate strength fixed or initial setting and static protection metadata. */
typedef struct {
    drv8701_idrive_t initial_level; /**< Fixed or initial OCP-enabled strength. */
    bool high_side_ocp_disabled; /**< Fixed AVDD strap only; requires 25 mA level. */
    uint32_t allowed_levels; /**< Board-approved bitmask (1u << level). */
} drv8701_gate_config_t;
/** @brief Non-blocking intervals, all <= DRV8701_INTERVAL_MAX_US. */
typedef struct {
    uint32_t wakeup_us; /**< >= DRV8701_WAKE_MIN_US. */
    uint32_t sleep_us; /**< >= DRV8701_SLEEP_MIN_US. */
    uint32_t reversal_guard_us; /**< Minimum electrical neutral dwell, nonzero. */
    uint32_t recovery_timeout_us; /**< Maximum recovery duration and wake restoration timeout. */
    uint32_t adc_timeout_us; /**< Acquisition timeout when enabled. */
} drv8701_timing_config_t;
/** @brief Immutable configuration copied by init; port object must outlive handle. */
typedef struct {
    drv8701_model_t model; /**< Chip variant. */
    drv8701_topology_t topology; /**< Physical bridge topology. */
    drv8701_pwm_config_t pwm; /**< Initial PWM. */
    drv8701_current_config_t current; /**< Analog calibration and limits. */
    drv8701_gate_config_t gate; /**< Gate drive configuration. */
    drv8701_timing_config_t timing; /**< Guard intervals. */
    const drv8701_port_t *port; /**< Immutable port descriptor. */
    bool allow_unmonitored_fault; /**< Explicit opt-out of mandatory nFAULT. */
    bool external_ready_fault_qualification; /**< Default false. READY raw observation; owner must qualify and trip. */
    drv8701_event_callback_t callback; /**< Optional notification sink. */
    void *user_context; /**< Callback context. */
} drv8701_config_t;
/** @brief Coherent software state and last known electrical diagnostics. */
typedef struct {
    drv8701_state_t state; /**< Lifecycle. */
    drv8701_bridge_state_t bridge; /**< Applied logical output; pending fault inhibit overlays DISABLED. */
    drv8701_direction_t direction; /**< Last applied direction. */
    drv8701_pwm_mode_t pwm_mode; /**< Applied modulation. */
    uint16_t duty; /**< Applied drive fraction. */
    uint32_t pwm_frequency_hz; /**< Applied requested PWM frequency. */
    uint32_t vref_uv; /**< Configured/applied target, not measured voltage. */
    drv8701_idrive_t idrive; /**< Configured/applied level, not measured current. */
    bool analog_applied; /**< Awake analog targets confirmed by port. */
    bool current_limiting_known; /**< SNSOUT level meaningful. */
    bool current_limiting; /**< Latest known normalized SNSOUT level. */
    bool reversal_pending; /**< Neutral transition in progress. */
    drv8701_fault_info_t fault; /**< Persistent fault status. */
    drv8701_status_t last_error; /**< Last asynchronous error. */
} drv8701_snapshot_t;

/** @brief Private runtime storage exposed solely for static allocation. */
typedef struct {
    drv8701_snapshot_t snapshot; /**< Current owner snapshot. */
    drv8701_bridge_state_t target_bridge; /**< Pending logical command. */
    drv8701_direction_t target_direction; /**< Pending direction. */
    uint16_t target_duty; /**< Pending duty. */
    drv8701_time_t state_deadline_us; /**< Lifecycle/transition deadline. */
    drv8701_time_t reversal_deadline_us; /**< Neutral dwell deadline. */
    drv8701_time_t recovery_deadline_us; /**< Recovery timeout. */
    uint32_t pending_flags; /**< Coalesced work bits, not FIFO. */
    uint32_t notification_flags; /**< Coalesced callback bits. */
    uint32_t capabilities; /**< Effective capabilities. */
    bool initialized; /**< Resource ownership. */
    bool processing; /**< Reentrancy guard. */
    bool recovery_waking; /**< Recovery wake phase. */
    bool vref_restored; /**< VREF target confirmed during the current wake. */
    bool idrive_restored; /**< IDRIVE target confirmed during the current wake. */
} drv8701_runtime_t;
/** @brief ISR-shared mailbox; access only under the port synchronization contract. */
typedef struct {
    uint32_t flags; /**< Coalesced input notifications. */
    drv8701_fault_info_t fault; /**< Sticky, independent fault latch. */
    bool snsout_active; /**< Latest normalized SNSOUT. */
    drv8701_time_t snsout_timestamp_us; /**< Latest edge time. */
#if DRV8701_CFG_ENABLE_CURRENT_SENSE
    drv8701_adc_sample_t adc; /**< Latest accepted ADC completion. */
#endif
} drv8701_irq_mailbox_t;
/** @brief Concrete instance; zero initialize before first init. Do not copy or mutate.
 * @note After successful deinit it may be initialized again. Port must quiesce
 * callbacks/IRQ sources before deinit returns OK.
 */
struct drv8701_handle {
    drv8701_config_t config; /**< Private config copy. */
    drv8701_runtime_t runtime; /**< Private owner state. */
    drv8701_irq_mailbox_t irq; /**< Private synchronized input mailbox. */
#if DRV8701_CFG_ENABLE_CURRENT_SENSE
    drv8701_current_sample_t current; /**< Latest processed sample. */
    uint32_t adc_request_id; /**< Active/last acquisition token. */
    drv8701_time_t adc_deadline_us; /**< Capture timeout. */
    bool adc_pending; /**< Acquisition outstanding. */
    bool current_available; /**< At least one processed sample record exists. */
#endif
};

/**
 * @brief Initializes a caller-owned driver instance.
 *
 * @details Validates the configuration, claims the port and establishes safe outputs with nSLEEP
 *     low. The sleep-entry guard is completed by drv8701_process(). No wake or motion is requested.
 *
 * @param[in,out] handle Pointer to a zero-initialized instance, or an instance successfully
 *     deinitialized.
 * @param[in] config Configuration copied into the instance; the referenced port descriptor and
 *     contexts must remain valid throughout ownership.
 *
 * @retval DRV8701_PENDING Initialization accepted; service the sleep-entry guard until SLEEP.
 * @retval DRV8701_ERROR_INVALID_ARG A required pointer is NULL or an argument is invalid.
 * @retval DRV8701_ERROR_INVALID_STATE The current lifecycle or bridge state does not permit this
 *     operation.
 * @retval DRV8701_ERROR_UNSUPPORTED The requested feature is unavailable in the selected variant,
 *     topology, board, port, or build.
 * @retval DRV8701_ERROR_OUT_OF_RANGE The requested value exceeds a documented driver or board
 *     limit.
 * @retval DRV8701_ERROR_PORT A required port operation failed.
 *
 * @pre The instance is not already initialized and the board has safe reset-time output levels.
 * @note Execution context: serialized owner only; never from an ISR or a driver callback.
 * @see drv8701_process(), drv8701_deinit(), drv8701_wake_up()
 */
drv8701_status_t drv8701_init(drv8701_handle_t *handle, const drv8701_config_t *config);
/**
 * @brief Releases the resources owned by a driver instance.
 *
 * @details Inhibits motion, invalidates pending operations, quiesces ADC and interrupt producers
 *     and releases the port. No operation may block while waiting for a peripheral.
 *
 * @param[in,out] handle Pointer to the initialized driver instance.
 *
 * @retval DRV8701_OK Resources released and the instance may be initialized again.
 * @retval DRV8701_ERROR_INVALID_ARG A required pointer is NULL or an argument is invalid.
 * @retval DRV8701_ERROR_NOT_INITIALIZED The instance has not been initialized.
 * @retval DRV8701_ERROR_PORT A required port operation failed.
 *
 * @warning If resource release fails, do not reuse or destroy the instance; the inhibit is retained
 *     and the failure must be handled.
 * @note Execution context: serialized owner only; never from an ISR or a driver callback.
 * @see drv8701_init()
 */
drv8701_status_t drv8701_deinit(drv8701_handle_t *handle);
/**
 * @brief Requests entry into the hardware sleep state.
 *
 * @details Cancels pending motion and acquisition, applies safe control signals and lowers nSLEEP.
 *     The configured sleep guard is evaluated by drv8701_process(). A software fault latch is not
 *     cleared by sleep.
 *
 * @param[in,out] handle Pointer to the initialized driver instance.
 *
 * @retval DRV8701_OK The instance is already asleep.
 * @retval DRV8701_PENDING Sleep transition accepted; the guard remains outstanding.
 * @retval DRV8701_ERROR_INVALID_ARG A required pointer is NULL or an argument is invalid.
 * @retval DRV8701_ERROR_NOT_INITIALIZED The instance has not been initialized.
 * @retval DRV8701_ERROR_INVALID_STATE The current lifecycle or bridge state does not permit this
 *     operation.
 * @retval DRV8701_ERROR_PORT A required port operation failed.
 *
 * @note Execution context: serialized owner only; never from an ISR or a driver callback.
 * @see drv8701_wake_up(), drv8701_process(), drv8701_recover()
 */
drv8701_status_t drv8701_sleep(drv8701_handle_t *handle);
/**
 * @brief Requests a guarded wake-up transition.
 *
 * @details Prepares non-driving outputs, raises nSLEEP and starts the configured wake guard. READY
 *     requires elapsed guard time, applicable fault checks and confirmation of required analog
 *     settings. A previous motion command is never replayed.
 *
 * @param[in,out] handle Pointer to the initialized driver instance.
 *
 * @retval DRV8701_OK The instance is already ready.
 * @retval DRV8701_PENDING Wake-up accepted; completion requires drv8701_process().
 * @retval DRV8701_ERROR_INVALID_ARG A required pointer is NULL or an argument is invalid.
 * @retval DRV8701_ERROR_NOT_INITIALIZED The instance has not been initialized.
 * @retval DRV8701_ERROR_INVALID_STATE The current lifecycle or bridge state does not permit this
 *     operation.
 * @retval DRV8701_ERROR_BUSY The request was not accepted; retry when the conflicting operation is
 *     complete.
 * @retval DRV8701_ERROR_FAULT_ACTIVE The active fault or software latch prevents the operation.
 * @retval DRV8701_ERROR_PORT A required port operation failed.
 *
 * @pre The driver is asleep or already ready and no fault latch prevents wake-up.
 * @note Execution context: serialized owner only; never from an ISR or a driver callback.

 * @see drv8701_sleep(), drv8701_process(), drv8701_recover()
 */
drv8701_status_t drv8701_wake_up(drv8701_handle_t *handle);
/**
 * @brief Commands bridge drive in the specified direction.
 *
 * @details Applies the configured PWM mode and drive fraction. A direction reversal first enters a
 *     non-driving electrical state and observes the configured reversal guard. A zero duty selects
 *     the inactive state of the configured modulation.
 *
 * @param[in,out] handle Pointer to the initialized driver instance.
 * @param[in] direction Requested direction. Half-bridge operation supports
 *     DRV8701_DIRECTION_FORWARD only.
 * @param[in] duty Normalized drive fraction in the inclusive range 0 to DRV8701_DUTY_MAX (0.01
 *     percent per unit).
 *
 * @retval DRV8701_OK The requested output command was applied.
 * @retval DRV8701_PENDING A guarded direction reversal was accepted.
 * @retval DRV8701_ERROR_INVALID_ARG A required pointer is NULL or an argument is invalid.
 * @retval DRV8701_ERROR_NOT_INITIALIZED The instance has not been initialized.
 * @retval DRV8701_ERROR_INVALID_STATE The current lifecycle or bridge state does not permit this
 *     operation.
 * @retval DRV8701_ERROR_UNSUPPORTED The requested feature is unavailable in the selected variant,
 *     topology, board, port, or build.
 * @retval DRV8701_ERROR_BUSY The request was not accepted; retry when the conflicting operation is
 *     complete.
 * @retval DRV8701_ERROR_FAULT_ACTIVE The active fault or software latch prevents the operation.
 * @retval DRV8701_ERROR_OUT_OF_RANGE The requested value exceeds a documented driver or board
 *     limit.
 * @retval DRV8701_ERROR_PORT A required port operation failed.
 *
 * @pre The driver must be READY with a supported PWM configuration.
 * @note Execution context: serialized owner only; never from an ISR or a driver callback.
 * @warning The reversal guard does not establish zero motor current or mechanical standstill. The
 *     application must qualify the reversal for its load.
 * @see drv8701_set_duty(), drv8701_brake(), drv8701_coast()
 */
drv8701_status_t drv8701_drive (
    drv8701_handle_t *handle,
    drv8701_direction_t direction,
    uint16_t duty
);
/**
 * @brief Commands low-side electrical braking.
 *
 * @details Cancels pending motion and applies the variant-specific brake input combination. In full
 *     bridge, the low-side MOSFETs short the motor terminals; in half bridge, the active low-side
 *     MOSFET provides the corresponding decay path.
 *
 * @param[in,out] handle Pointer to the initialized driver instance.
 *
 * @retval DRV8701_OK The brake command was applied.
 * @retval DRV8701_ERROR_INVALID_ARG A required pointer is NULL or an argument is invalid.
 * @retval DRV8701_ERROR_NOT_INITIALIZED The instance has not been initialized.
 * @retval DRV8701_ERROR_INVALID_STATE The current lifecycle or bridge state does not permit this
 *     operation.
 * @retval DRV8701_ERROR_FAULT_ACTIVE The active fault or software latch prevents the operation.
 * @retval DRV8701_ERROR_PORT A required port operation failed.
 *
 * @pre The driver must be READY.
 * @note Execution context: serialized owner only; never from an ISR or a driver callback.
 * @warning Brake is an electrical output command, not a guarantee of mechanical standstill.
 * @see drv8701_coast(), drv8701_sleep()
 */
drv8701_status_t drv8701_brake(drv8701_handle_t *handle);
/**
 * @brief Commands the awake high-impedance output state.
 *
 * @details Cancels pending motion and selects the coast input combination on DRV8701P. DRV8701E
 *     does not support independent awake coast; the function must not substitute sleep or brake.
 *
 * @param[in,out] handle Pointer to the initialized driver instance.
 *
 * @retval DRV8701_OK The coast command was applied.
 * @retval DRV8701_ERROR_INVALID_ARG A required pointer is NULL or an argument is invalid.
 * @retval DRV8701_ERROR_NOT_INITIALIZED The instance has not been initialized.
 * @retval DRV8701_ERROR_INVALID_STATE The current lifecycle or bridge state does not permit this
 *     operation.
 * @retval DRV8701_ERROR_UNSUPPORTED The requested feature is unavailable in the selected variant,
 *     topology, board, port, or build.
 * @retval DRV8701_ERROR_FAULT_ACTIVE The active fault or software latch prevents the operation.
 * @retval DRV8701_ERROR_PORT A required port operation failed.
 *
 * @pre The driver must be READY.
 * @note Execution context: serialized owner only; never from an ISR or a driver callback.
 * @see drv8701_brake(), drv8701_sleep()
 */
drv8701_status_t drv8701_coast(drv8701_handle_t *handle);
/**
 * @brief Updates the drive fraction of an existing motion command.
 *
 * @details Updates the active or accepted pending drive command without selecting a new direction.
 *     A zero value selects the configured inactive PWM state. It does not implicitly start motion
 *     after an explicit brake or coast command.
 *
 * @param[in,out] handle Pointer to the initialized driver instance.
 * @param[in] duty Normalized drive fraction, 0 to DRV8701_DUTY_MAX inclusive.
 *
 * @retval DRV8701_OK The duty update was applied.
 * @retval DRV8701_PENDING The duty update belongs to an accepted guarded transition.
 * @retval DRV8701_ERROR_INVALID_ARG A required pointer is NULL or an argument is invalid.
 * @retval DRV8701_ERROR_NOT_INITIALIZED The instance has not been initialized.
 * @retval DRV8701_ERROR_INVALID_STATE The current lifecycle or bridge state does not permit this
 *     operation.
 * @retval DRV8701_ERROR_BUSY The request was not accepted; retry when the conflicting operation is
 *     complete.
 * @retval DRV8701_ERROR_FAULT_ACTIVE The active fault or software latch prevents the operation.
 * @retval DRV8701_ERROR_OUT_OF_RANGE The requested value exceeds a documented driver or board
 *     limit.
 * @retval DRV8701_ERROR_PORT A required port operation failed.
 *
 * @pre An eligible drive command must exist.
 * @note Execution context: serialized owner only; never from an ISR or a driver callback.
 * @see drv8701_drive(), drv8701_set_pwm_mode()
 */
drv8701_status_t drv8701_set_duty(drv8701_handle_t *handle, uint16_t duty);
/**
 * @brief Changes the configured PWM frequency.
 *
 * @details Validates the requested frequency against the IC limit and board/port limits. The change
 *     is permitted only without an active drive target, so it cannot introduce an unqualified
 *     frequency transition during motion.
 *
 * @param[in,out] handle Pointer to the initialized driver instance.
 * @param[in] frequency_hz Requested frequency in hertz, within the port's inclusive minimum and
 *     maximum and no greater than DRV8701_PWM_MAX_HZ.
 *
 * @retval DRV8701_OK The frequency setting was updated.
 * @retval DRV8701_ERROR_INVALID_ARG A required pointer is NULL or an argument is invalid.
 * @retval DRV8701_ERROR_NOT_INITIALIZED The instance has not been initialized.
 * @retval DRV8701_ERROR_INVALID_STATE The current lifecycle or bridge state does not permit this
 *     operation.
 * @retval DRV8701_ERROR_OUT_OF_RANGE The requested value exceeds a documented driver or board
 *     limit.
 * @retval DRV8701_ERROR_UNSUPPORTED The requested feature is unavailable in the selected variant,
 *     topology, board, port, or build.
 * @retval DRV8701_ERROR_FAULT_ACTIVE The active fault or software latch prevents the operation.
 * @retval DRV8701_ERROR_PORT A required port operation failed.
 *
 * @note Execution context: serialized owner only; never from an ISR or a driver callback.
 * @see drv8701_set_pwm_mode(), drv8701_get_snapshot()
 */
drv8701_status_t drv8701_set_pwm_frequency(drv8701_handle_t *handle, uint32_t frequency_hz);
/**
 * @brief Selects the behavior of the inactive PWM interval.
 *
 * @details Selects drive-brake or drive-coast. The latter is available only on DRV8701P with
 *     suitable port outputs. The core never substitutes a different modulation when the requested
 *     mode is unsupported.
 *
 * @param[in,out] handle Pointer to the initialized driver instance.
 * @param[in] mode Requested modulation from drv8701_pwm_mode_t.
 *
 * @retval DRV8701_OK The modulation setting was updated.
 * @retval DRV8701_ERROR_INVALID_ARG A required pointer is NULL or an argument is invalid.
 * @retval DRV8701_ERROR_NOT_INITIALIZED The instance has not been initialized.
 * @retval DRV8701_ERROR_INVALID_STATE The current lifecycle or bridge state does not permit this
 *     operation.
 * @retval DRV8701_ERROR_UNSUPPORTED The requested feature is unavailable in the selected variant,
 *     topology, board, port, or build.
 * @retval DRV8701_ERROR_FAULT_ACTIVE The active fault or software latch prevents the operation.
 * @retval DRV8701_ERROR_PORT A required port operation failed.
 *
 * @pre No active drive target.
 * @note Execution context: serialized owner only; never from an ISR or a driver callback.
 * @see drv8701_set_pwm_frequency(), drv8701_drive()
 */
drv8701_status_t drv8701_set_pwm_mode(drv8701_handle_t *handle, drv8701_pwm_mode_t mode);
/**
 * @brief Sets the nominal hardware current-chopping threshold.
 *
 * @details Converts the requested current magnitude to a VREF target using the configured shunt
 *     resistance, amplifier gain and offset. This adjusts the internal chopping threshold; it is
 *     not a closed-loop current controller or a guarantee of peak-current accuracy.
 *
 * @param[in,out] handle Pointer to the initialized driver instance.
 * @param[in] current_ma Requested chopping threshold in milliamperes; must satisfy the configured
 *     current and VREF limits.
 *
 * @retval DRV8701_OK The corresponding VREF target was applied and confirmed by the port.
 * @retval DRV8701_ERROR_INVALID_ARG A required pointer is NULL or an argument is invalid.
 * @retval DRV8701_ERROR_NOT_INITIALIZED The instance has not been initialized.
 * @retval DRV8701_ERROR_INVALID_STATE The current lifecycle or bridge state does not permit this
 *     operation.
 * @retval DRV8701_ERROR_UNSUPPORTED The requested feature is unavailable in the selected variant,
 *     topology, board, port, or build.
 * @retval DRV8701_ERROR_BUSY The request was not accepted; retry when the conflicting operation is
 *     complete.
 * @retval DRV8701_ERROR_FAULT_ACTIVE The active fault or software latch prevents the operation.
 * @retval DRV8701_ERROR_OUT_OF_RANGE The requested value exceeds a documented driver or board
 *     limit.
 * @retval DRV8701_ERROR_PORT A required port operation failed.
 *
 * @pre Driver READY, no active drive target, valid calibration and adjustable VREF.
 * @note Execution context: serialized owner only; never from an ISR or a driver callback.
 * @see drv8701_set_vref(), drv8701_current_config_t
 */
drv8701_status_t drv8701_set_current_limit(drv8701_handle_t *handle, uint32_t current_ma);
/**
 * @brief Sets the voltage applied to the VREF pin.
 *
 * @details Requests a board-qualified analog voltage. Fixed-reference boards cannot change VREF
 *     through software. A port reporting BUSY has not changed the output; the caller may retry
 *     without blocking.
 *
 * @param[in,out] handle Pointer to the initialized driver instance.
 * @param[in] voltage_uv Requested VREF pin voltage in microvolts, within the configured limits and
 *     the supported recommended range.
 *
 * @retval DRV8701_OK The port confirmed the stable requested voltage.
 * @retval DRV8701_ERROR_INVALID_ARG A required pointer is NULL or an argument is invalid.
 * @retval DRV8701_ERROR_NOT_INITIALIZED The instance has not been initialized.
 * @retval DRV8701_ERROR_INVALID_STATE The current lifecycle or bridge state does not permit this
 *     operation.
 * @retval DRV8701_ERROR_UNSUPPORTED The requested feature is unavailable in the selected variant,
 *     topology, board, port, or build.
 * @retval DRV8701_ERROR_BUSY The request was not accepted; retry when the conflicting operation is
 *     complete.
 * @retval DRV8701_ERROR_FAULT_ACTIVE The active fault or software latch prevents the operation.
 * @retval DRV8701_ERROR_OUT_OF_RANGE The requested value exceeds a documented driver or board
 *     limit.
 * @retval DRV8701_ERROR_PORT A required port operation failed.
 *
 * @pre Driver READY, no active drive target and adjustable VREF.
 * @note Execution context: serialized owner only; never from an ISR or a driver callback.
 * @warning The board must enforce actual AVDD and analog pin limits; a software target is not
 *     voltage feedback.
 * @see drv8701_set_current_limit(), drv8701_current_config_t
 */
drv8701_status_t drv8701_set_vref(drv8701_handle_t *handle, uint32_t voltage_uv);
/**
 * @brief Selects a board-approved gate-drive strength.
 *
 * @details Requests an external IDRIVE actuator to select one of the supported normal source/sink
 *     current levels. The function cannot select the high-side VDS-monitor-disabled strap
 *     configuration.
 *
 * @param[in,out] handle Pointer to the initialized driver instance.
 * @param[in] idrive Approved level from drv8701_idrive_t, enabled by the configured allowed-level
 *     mask.
 *
 * @retval DRV8701_OK The port confirmed the requested gate-drive setting.
 * @retval DRV8701_ERROR_INVALID_ARG A required pointer is NULL or an argument is invalid.
 * @retval DRV8701_ERROR_NOT_INITIALIZED The instance has not been initialized.
 * @retval DRV8701_ERROR_INVALID_STATE The current lifecycle or bridge state does not permit this
 *     operation.
 * @retval DRV8701_ERROR_UNSUPPORTED The requested feature is unavailable in the selected variant,
 *     topology, board, port, or build.
 * @retval DRV8701_ERROR_BUSY The request was not accepted; retry when the conflicting operation is
 *     complete.
 * @retval DRV8701_ERROR_FAULT_ACTIVE The active fault or software latch prevents the operation.
 * @retval DRV8701_ERROR_OUT_OF_RANGE The requested value exceeds a documented driver or board
 *     limit.
 * @retval DRV8701_ERROR_PORT A required port operation failed.
 *
 * @pre Driver READY, no active drive target and adjustable IDRIVE with high-side monitoring
 *     enabled.
 * @note Execution context: serialized owner only; never from an ISR or a driver callback.
 * @see drv8701_gate_config_t, drv8701_idrive_t
 */
drv8701_status_t drv8701_set_idrive(drv8701_handle_t *handle, drv8701_idrive_t idrive);
/**
 * @brief Starts one asynchronous SO acquisition.
 *
 * @details Requests a port ADC conversion with a request token. The result is captured by
 *     drv8701_on_adc() and consumed by drv8701_process(). At most one request can be outstanding,
 *     and acquisition is subject to the configured timeout.
 *
 * @param[in,out] handle Pointer to the initialized driver instance.
 *
 * @retval DRV8701_PENDING The port accepted the acquisition request.
 * @retval DRV8701_ERROR_INVALID_ARG A required pointer is NULL or an argument is invalid.
 * @retval DRV8701_ERROR_NOT_INITIALIZED The instance has not been initialized.
 * @retval DRV8701_ERROR_INVALID_STATE The current lifecycle or bridge state does not permit this
 *     operation.
 * @retval DRV8701_ERROR_UNSUPPORTED The requested feature is unavailable in the selected variant,
 *     topology, board, port, or build.
 * @retval DRV8701_ERROR_BUSY The request was not accepted; retry when the conflicting operation is
 *     complete.
 * @retval DRV8701_ERROR_FAULT_ACTIVE The active fault or software latch prevents the operation.
 * @retval DRV8701_ERROR_PORT A required port operation failed.
 *
 * @pre Driver READY and asynchronous SO acquisition supported.
 * @note Execution context: serialized owner only; never from an ISR or a driver callback.
 * @see drv8701_on_adc(), drv8701_get_current(), drv8701_process()
 */
drv8701_status_t drv8701_request_current(drv8701_handle_t *handle);
/**
 * @brief Copies the latest processed current-sense sample.
 *
 * @details This function neither starts nor waits for an ADC conversion. The returned record
 *     contains SO voltage, acquisition timestamp and a current-magnitude estimate. Check valid and
 *     saturated before using the estimate; a successful copy is not proof of a valid current
 *     measurement.
 *
 * @param[in] handle Pointer to the initialized driver instance.
 * @param[out] sample Destination for the most recently processed sample.
 *
 * @retval DRV8701_OK A sample record was copied; inspect its validity flags.
 * @retval DRV8701_ERROR_INVALID_ARG A required pointer is NULL or an argument is invalid.
 * @retval DRV8701_ERROR_NOT_INITIALIZED The instance has not been initialized.
 * @retval DRV8701_ERROR_UNSUPPORTED The requested feature is unavailable in the selected variant,
 *     topology, board, port, or build.
 * @retval DRV8701_ERROR_NO_DATA No sample record is available.
 *
 * @note Execution context: serialized owner or driver callback; not ISR-safe.
 * @see drv8701_request_current(), drv8701_current_sample_t
 */
drv8701_status_t drv8701_get_current (
    const drv8701_handle_t *handle,
    drv8701_current_sample_t *sample
);
/**
 * @brief Copies the synchronized fault information.
 *
 * @details Reports the last meaningful normalized nFAULT observation and the independent software
 *     latch, including the observed assertion count and inhibit failure status. This does not clear
 *     a fault. The aggregated nFAULT pin cannot identify a specific hardware fault cause.
 *
 * @param[in] handle Pointer to the initialized driver instance.
 * @param[out] fault Destination for the fault information; inspect input_known before interpreting
 *     active.
 *
 * @retval DRV8701_OK The fault information was copied.
 * @retval DRV8701_ERROR_INVALID_ARG A required pointer is NULL or an argument is invalid.
 * @retval DRV8701_ERROR_NOT_INITIALIZED The instance has not been initialized.
 *
 * @note Execution context: serialized owner or driver callback; not ISR-safe.
 * @see drv8701_on_fault(), drv8701_recover(), drv8701_fault_info_t
 */
drv8701_status_t drv8701_get_fault(const drv8701_handle_t *handle, drv8701_fault_info_t *fault);
/**
 * @brief Requests explicit recovery from a latched fault.
 *
 * @details Performs the guarded sleep/wake recovery sequence with fault verification. The latch is
 *     cleared only after successful recovery; any previous motion command remains invalid. The
 *     configured timeout bounds the recovery attempt.
 *
 * @param[in,out] handle Pointer to the initialized driver instance.
 *
 * @retval DRV8701_PENDING Recovery accepted; completion requires drv8701_process().
 * @retval DRV8701_ERROR_INVALID_ARG A required pointer is NULL or an argument is invalid.
 * @retval DRV8701_ERROR_NOT_INITIALIZED The instance has not been initialized.
 * @retval DRV8701_ERROR_INVALID_STATE The current lifecycle or bridge state does not permit this
 *     operation.
 * @retval DRV8701_ERROR_BUSY The request was not accepted; retry when the conflicting operation is
 *     complete.
 * @retval DRV8701_ERROR_PORT A required port operation failed.
 *
 * @pre The instance is in the recoverable FAULT state.
 * @note Execution context: serialized owner only; never from an ISR or a driver callback.
 * @warning A new explicit drive command is required after successful recovery. An ERROR state
 *     requires deinitialization and reinitialization.
 * @see drv8701_process(), drv8701_get_fault(), drv8701_drive()
 */
drv8701_status_t drv8701_recover(drv8701_handle_t *handle);
/**
 * @brief Copies the current coherent software-state snapshot.
 *
 * @details Reports lifecycle, commanded bridge output, PWM settings, analog targets and available
 *     diagnostics. It does not measure actual MOSFET state, motor motion, or applied analog
 *     voltages.
 *
 * @param[in] handle Pointer to the initialized driver instance.
 * @param[out] snapshot Destination for the synchronized software-state record.
 *
 * @retval DRV8701_OK The snapshot was copied.
 * @retval DRV8701_ERROR_INVALID_ARG A required pointer is NULL or an argument is invalid.
 * @retval DRV8701_ERROR_NOT_INITIALIZED The instance has not been initialized.
 *
 * @note Execution context: serialized owner or driver callback; not ISR-safe.
 * @see drv8701_snapshot_t, drv8701_get_fault()
 */
drv8701_status_t drv8701_get_snapshot (
    const drv8701_handle_t *handle,
    drv8701_snapshot_t *snapshot
);
/**
 * @brief Returns the effective capability mask of an instance.
 *
 * @details The result represents the supported intersection of hardware variant, topology,
 *     board/port capabilities and compile-time features.
 *
 * @param[in] handle Pointer to the initialized driver instance.
 *
 * @return Bitwise combination of DRV8701_CAP_* flags; zero if the handle is invalid or
 *     uninitialized.
 *
 * @note Execution context: serialized owner or driver callback; not ISR-safe.
 * @see drv8701_port_t, drv8701_config.h
 */
uint32_t drv8701_get_capabilities(const drv8701_handle_t *handle);
/**
 * @brief Advances the non-blocking driver state machine.
 *
 * @details Consumes coalesced ISR notifications, services due deadlines, advances guarded
 *     transitions and emits optional callbacks. Processing is bounded; there is no internal event
 *     queue, dispatcher or timer scheduler. The application decides when to call this function.
 *
 * @param[in,out] handle Pointer to the initialized driver instance.
 * @param[in] now_us Current monotonic timestamp in microseconds, from the same modulo-2^32 timebase
 *     used by the port.
 *
 * @retval DRV8701_OK The current processing pass completed without a pending operation.
 * @retval DRV8701_PENDING An accepted operation or additional processing remains outstanding.
 * @retval DRV8701_ERROR_INVALID_ARG A required pointer is NULL or an argument is invalid.
 * @retval DRV8701_ERROR_NOT_INITIALIZED The instance has not been initialized.
 * @retval DRV8701_ERROR_INVALID_STATE The current lifecycle or bridge state does not permit this
 *     operation.
 * @retval DRV8701_ERROR_TIMEOUT A monitored asynchronous operation exceeded its deadline.
 * @retval DRV8701_ERROR_FAULT_ACTIVE The active fault or software latch prevents the operation.
 * @retval DRV8701_ERROR_PORT A required port operation failed.
 *
 * @pre The timebase is monotonic modulo 2^32; relative intervals and service gaps must remain
 *     within the documented half-range.
 * @note Execution context: serialized owner only; never from an ISR or a driver callback.
 * @warning This function does not replace the immediate fault-inhibit path. The integrator must
 *     provide service fallback if scheduling notifications are lost.
 * @see drv8701_has_pending(), drv8701_next_deadline()
 */
drv8701_status_t drv8701_process(drv8701_handle_t *handle, drv8701_time_t now_us);
/**
 * @brief Reports whether immediate driver service is required.
 *
 * @details Examines pending work and due deadlines using the port's monotonic timebase. A future
 *     deadline alone does not imply that work is immediately due.
 *
 * @param[in] handle Pointer to the initialized driver instance.
 *
 * @retval true Immediate processing is required.
 * @retval false No immediate work is due, or the instance is invalid or uninitialized.
 *
 * @note Execution context: serialized owner or driver callback; not ISR-safe.
 * @see drv8701_process(), drv8701_next_deadline()
 */
bool drv8701_has_pending(const drv8701_handle_t *handle);
/**
 * @brief Retrieves the earliest outstanding time-based deadline.
 *
 * @details Returns the earliest active lifecycle, reversal, recovery or ADC deadline using
 *     wraparound-aware ordering. The application may use this timestamp to configure its own
 *     one-shot timer.
 *
 * @param[in] handle Pointer to the initialized driver instance.
 * @param[out] deadline_us Destination for the absolute modulo-2^32 timestamp in microseconds.
 *
 * @retval true A deadline exists and the destination was written.
 * @retval false No deadline exists or an argument is invalid; the destination is unchanged.
 *
 * @note Execution context: serialized owner or driver callback; not ISR-safe.
 * @see drv8701_process(), drv8701_has_pending()
 */
bool drv8701_next_deadline(const drv8701_handle_t *handle, drv8701_time_t *deadline_us);
/**
 * @brief Reports a normalized nFAULT observation to the driver.
 *
 * @details Default: meaningful assertion latches and invokes dominant inhibit independently
 *     of notifications. Explicit external_ready_fault_qualification changes only verified READY:
 *     raw assertions/releases update diagnostics without latching; the owner must qualify them
 *     and invoke drv8701_trip_qualified_fault(). Wake verification, port errors and existing
 *     latches remain fail-closed. Release never clears a latch or issues a grant.
 *     Callbacks and snapshot counters are coalesced, not lossless edge qualification.
 *
 * @param[in,out] handle Pointer to the initialized driver instance.
 * @param[in] active True for asserted nFAULT (physical low); false for deasserted nFAULT.
 * @param[in] timestamp_us Observation timestamp in the shared monotonic microsecond timebase.
 *
 * @pre Port ownership and fault notification sources are valid. Quiesce the source before releasing
 *     the instance.
 * @note Execution context: ISR or serialized owner. No application callback runs here.
 * @warning Sleep-state pin indications must not be interpreted as successful recovery. The board
 *     must distinguish power-state effects from genuine faults and implement a dominant inhibit.
 * @see drv8701_get_fault(), drv8701_recover(), drv8701_port_ops_t
 */
void drv8701_on_fault(drv8701_handle_t *handle, bool active, drv8701_time_t timestamp_us);

/**
 * @brief Immediately latch and inhibit an externally qualified READY fault.
 * @pre Serialized owner; opt-in external READY qualification; independently qualified event.
 * @return OK after successful inhibit (including an existing successful latch),
 *         ERROR_PORT if inhibit failed; deferred FAULT state is serviced by process().
 * @note Does not fabricate a raw assertion, clear a latch or restore drive.
 *       A qualified trip remains valid even when nFAULT has returned high.
 * @warning Never enable the opt-in without a complete bounded fault classifier,
 *          loss-aware edge capture, independent critical protection and board interlocks.
 *          The owner must not interpret raw high as clearance or a new grant.
 *          The port must reject a racing nonzero write with BUSY and no side effects
 *          for a raw-only interlock; actual port failures remain ERROR.
 */
drv8701_status_t drv8701_trip_qualified_fault(drv8701_handle_t *handle);
/**
 * @brief Reports a normalized SNSOUT observation.
 *
 * @details Captures the latest observed chopping indication and marks deferred work. Rapid
 *     transitions may coalesce; this is not a lossless edge counter and does not indicate an nFAULT
 *     condition.
 *
 * @param[in,out] handle Pointer to the initialized driver instance.
 * @param[in] active True for asserted SNSOUT (physical low); false for deasserted.
 * @param[in] timestamp_us Observation timestamp in the shared monotonic microsecond timebase.
 *
 * @pre Port ownership and SNSOUT notification sources are valid.
 * @note Execution context: ISR or serialized owner. No application callback runs here.
 * @see drv8701_process(), drv8701_get_snapshot()
 */
void drv8701_on_snsout(drv8701_handle_t *handle, bool active, drv8701_time_t timestamp_us);
/**
 * @brief Reports completion of a requested SO acquisition.
 *
 * @details Copies the supplied sample into the synchronized latest-result mailbox. A stale or
 *     unrelated request token must not complete the current request. A build without current-sense
 *     support ignores this notification.
 *
 * @param[in,out] handle Pointer to the initialized driver instance.
 * @param[in] sample Pointer to the acquisition record; borrowed only until the function returns.
 *
 * @pre The acquisition producer is associated with this initialized instance; quiesce it before
 *     deinitialization.
 * @note Execution context: ISR or serialized owner. No application callback runs here.
 * @see drv8701_request_current(), drv8701_get_current(), drv8701_adc_sample_t
 */
void drv8701_on_adc(drv8701_handle_t *handle, const drv8701_adc_sample_t *sample);
#endif
