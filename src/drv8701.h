/** @file drv8701.h
 * @brief Scheduler-independent non-blocking C11 DRV8701E/P driver contract.
 * @details Unless marked ISR-safe, calls are serialized by one owner. No heap,
 * internal event queue, dispatcher or scheduler. Getters may be called from
 * the optional callback; mutating APIs and process may not be reentered.
 * OK means applied in software, PENDING means accepted but incomplete.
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
    DRV8701_EVENT_FAULT_RELEASED, /**< Observed release; latch remains. */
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
    drv8701_time_t timestamp_us; /**< Observation or transition time. */
    drv8701_status_t status; /**< Result associated with notification. */
} drv8701_event_t;
/** @brief Optional owner-context callback invoked only by process.
 * @param handle Read-only access through documented getters.
 * @param event Borrowed until callback returns; copy before posting elsewhere.
 * @param user_context Application-owned pointer.
 * @warning Must be bounded, non-blocking and non-reentrant.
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
    uint32_t max_vref_uv; /**< Board-qualified ceiling <= actual AVDD. */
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
    uint32_t recovery_timeout_us; /**< Maximum recovery duration. */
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
    drv8701_event_callback_t callback; /**< Optional notification sink. */
    void *user_context; /**< Callback context. */
} drv8701_config_t;
/** @brief Coherent software state and last known electrical diagnostics. */
typedef struct {
    drv8701_state_t state; /**< Lifecycle. */
    drv8701_bridge_state_t bridge; /**< Applied logical output. */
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
#endif
};

/** @brief Validate and claim port with nSLEEP low; sleep guard completes via process.
 * @param handle Zero-initialized instance. @param config Configuration copied.
 * @return PENDING while sleep guard runs, or error. No automatic wake.
 */
drv8701_status_t drv8701_init(drv8701_handle_t *handle, const drv8701_config_t *config);
/** @brief Inhibit, quiesce IRQ/ADC and release port; no waiting.
 * @param handle Initialized instance. @return OK, or error with inhibit retained.
 */
drv8701_status_t drv8701_deinit(drv8701_handle_t *handle);
/** @brief Request sleep, invalidate motion and cancel acquisition.
 * @param handle Instance. @return PENDING, OK if already asleep, or error.
 */
drv8701_status_t drv8701_sleep(drv8701_handle_t *handle);
/** @brief Start guarded wake without replaying any motion.
 * @param handle Instance. @return PENDING, OK if ready, or error.
 */
drv8701_status_t drv8701_wake_up(drv8701_handle_t *handle);
/** @brief Apply or request a drive command; reversal requires neutral guard.
 * @param handle Ready instance. @param direction Direction (half: forward only).
 * @param duty 0..10000; zero selects modulation inactive state.
 * @return OK, PENDING for reversal, or error. No motor-stopped guarantee.
 */
drv8701_status_t drv8701_drive (
    drv8701_handle_t *handle,
    drv8701_direction_t direction,
    uint16_t duty
);
/** @brief Apply low-side brake and cancel pending motion.
 * @param handle Ready instance. @return OK or error; not mechanical standstill.
 */
drv8701_status_t drv8701_brake(drv8701_handle_t *handle);
/** @brief Apply awake high-Z (P only), cancel pending motion.
 * @param handle Ready instance. @return OK or UNSUPPORTED on E, or other error.
 */
drv8701_status_t drv8701_coast(drv8701_handle_t *handle);
/** @brief Change duty of existing drive target, respecting reversal/fault rules.
 * @param handle Ready instance. @param duty Normalized 0..10000.
 * @return OK, PENDING or error; no implicit start from brake/coast.
 */
drv8701_status_t drv8701_set_duty(drv8701_handle_t *handle, uint16_t duty);
/** @brief Change PWM frequency only while no drive target is active.
 * @param handle Instance. @param frequency_hz Board-qualified frequency.
 * @return OK or error.
 */
drv8701_status_t drv8701_set_pwm_frequency(drv8701_handle_t *handle, uint32_t frequency_hz);
/** @brief Change PWM modulation only while no drive target is active.
 * @param handle Instance. @param mode Requested modulation.
 * @return OK or UNSUPPORTED, or other error.
 */
drv8701_status_t drv8701_set_pwm_mode(drv8701_handle_t *handle, drv8701_pwm_mode_t mode);
/** @brief Set nominal chopping current using board calibration (not current servo).
 * @param handle Ready, non-driving instance. @param current_ma Target in mA.
 * @return OK, BUSY, UNSUPPORTED or error; rejects out-of-range target.
 */
drv8701_status_t drv8701_set_current_limit(drv8701_handle_t *handle, uint32_t current_ma);
/** @brief Set adjustable VREF within recommended and board limits.
 * @param handle Ready, non-driving instance. @param voltage_uv Target in uV.
 * @return OK, BUSY, UNSUPPORTED or error. Fixed VREF cannot be changed.
 */
drv8701_status_t drv8701_set_vref(drv8701_handle_t *handle, uint32_t voltage_uv);
/** @brief Set one board-approved OCP-enabled IDRIVE level.
 * @param handle Ready, non-driving instance. @param idrive Requested level.
 * @return OK, BUSY, UNSUPPORTED or error. Never disables high-side OCP.
 */
drv8701_status_t drv8701_set_idrive(drv8701_handle_t *handle, drv8701_idrive_t idrive);
/** @brief Request one asynchronous SO acquisition; at most one in flight.
 * @param handle Ready instance. @return PENDING, BUSY, UNSUPPORTED or error.
 */
drv8701_status_t drv8701_request_current(drv8701_handle_t *handle);
/** @brief Copy latest processed sample without triggering ADC.
 * @param handle Instance. @param sample Output record.
 * @return OK (inspect valid/saturated), NO_DATA, UNSUPPORTED or error.
 */
drv8701_status_t drv8701_get_current (
    const drv8701_handle_t *handle,
    drv8701_current_sample_t *sample
);
/** @brief Copy synchronized fault state; latch is independent of callback delivery.
 * @param handle Instance. @param fault Output record. @return OK or error.
 */
drv8701_status_t drv8701_get_fault(const drv8701_handle_t *handle, drv8701_fault_info_t *fault);
/** @brief Explicitly recover by guarded sleep/wake and fault verification.
 * @param handle Faulted instance. @return PENDING or error.
 * @warning Clears latch only after healthy wake; fresh drive command required.
 */
drv8701_status_t drv8701_recover(drv8701_handle_t *handle);
/** @brief Copy coherent state; commanded values are not physical feedback.
 * @param handle Instance. @param snapshot Output record. @return OK or error.
 */
drv8701_status_t drv8701_get_snapshot (
    const drv8701_handle_t *handle,
    drv8701_snapshot_t *snapshot
);
/** @brief Return effective board/chip/build capability mask.
 * @param handle Instance. @return Mask, or zero if invalid/uninitialized.
 */
uint32_t drv8701_get_capabilities(const drv8701_handle_t *handle);
/** @brief Advance bounded state transitions and deliver coalesced callbacks.
 * @param handle Instance. @param now_us Actual monotonic time in port timebase.
 * @return OK, PENDING or error. No FIFO drain or wait.
 */
drv8701_status_t drv8701_process(drv8701_handle_t *handle, drv8701_time_t now_us);
/** @brief Query immediate work, including overdue deadline using port clock.
 * @param handle Instance. @return True if service is due; false if invalid/idle.
 */
bool drv8701_has_pending(const drv8701_handle_t *handle);
/** @brief Get earliest active deadline in the modulo-32-bit timebase.
 * @param handle Instance. @param deadline_us Output timestamp.
 * @return True if a deadline exists; false leaves output unchanged.
 */
bool drv8701_next_deadline(const drv8701_handle_t *handle, drv8701_time_t *deadline_us);
/** @brief ISR-safe normalized nFAULT edge notification and immediate fault inhibit.
 * @param handle Instance. @param active True for asserted nFAULT.
 * @param timestamp_us Observation time. No callback executed here.
 * @warning Only arm after init ownership; quiesce before deinit. Sleep pin
 * indications are not interpreted as healthy recovery. Assertion during wake
 * inhibits motion; port must handle genuine fault versus power-state behavior.
 */
void drv8701_on_fault(drv8701_handle_t *handle, bool active, drv8701_time_t timestamp_us);
/** @brief ISR-safe SNSOUT notification; latest state wins, edges may coalesce.
 * @param handle Instance. @param active True for asserted SNSOUT.
 * @param timestamp_us Observation time. No application callback.
 */
void drv8701_on_snsout(drv8701_handle_t *handle, bool active, drv8701_time_t timestamp_us);
/** @brief ISR-safe ADC completion; copies sample; stale request tokens discarded.
 * @param handle Instance. @param sample Borrowed until return.
 * @note Disabled feature is a no-op; no application callback in ISR.
 */
void drv8701_on_adc(drv8701_handle_t *handle, const drv8701_adc_sample_t *sample);
#endif
