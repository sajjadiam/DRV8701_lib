# DRV8701 Library Architecture and Behavioral Contract

**Status:** Design specification, v0.2 — header contract published; not yet implemented or validated on hardware.

## 1. Scope and boundaries

The library provides MCU-independent control of TI DRV8701E and DRV8701P in **full and half-bridge modes** using C11. It controls gate-driver inputs and consumes hardware events. It is not a generic closed-loop speed/position/current motor controller, an RTOS scheduler or an electrical-safety certification layer.

It is explicitly **non-blocking, event-driven-ready and scheduler-independent**: state transitions are triggered by user commands, sampled/interrupt-driven input changes, and one-shot timing deadlines; no function sleeps while a device becomes ready.

## 2. Assumptions requiring board integration

- Full bridge uses four external MOSFETs. Half bridge uses SH2; GH1/GL1 are disconnected, SH1 has 330 ohms to GND per TI section 7.3.2, and E PH is tied low.
- Independent nSLEEP GPIO and two control signals, plus nFAULT (required by default) and optional SNSOUT.
- nFAULT/SNSOUT open-drain pull-ups are present and compatible with MCU IO voltage.
- PWM-capable timer output(s) support the intended modulation; whether PWM polarity and complementary transitions can be realized is a **port capability**.
- Optional ADC for SO and optional external actuators for VREF/IDRIVE. Neither is mandatory to command the bridge.
- A monotonic microsecond clock or equivalent deadlines exists. Its resolution, width and wake-up accuracy must be documented by the port.
- Reset-time pin levels are safe before the MCU configures GPIOs; firmware initialization alone cannot guarantee power-on safety.

## 3. Variant-dependent bridge behavior

### DRV8701E

| nSLEEP | PH | EN | State |
|---|---|---|---|
|0|X|X|Sleep, H-bridge High-Z|
|1|0|0|Brake (both low-side MOSFETs on)|
|1|1|0|Brake (both low-side MOSFETs on)|
|1|0|1|Reverse|
|1|1|1|Forward|

### DRV8701P

| nSLEEP | IN1 | IN2 | State |
|---|---|---|---|
|0|X|X|Sleep, H-bridge High-Z|
|1|0|0|Coast (High-Z)|
|1|0|1|Reverse|
|1|1|0|Forward|
|1|1|1|Brake (both low-side MOSFETs on)|

In each table, control values are logical voltage levels, not HAL timer duty fractions. The driver validates the selected PWM modulation. A request for independent awake Coast on E is unsupported; Sleep is not an equivalent substitute.

### Half bridge (awake, logical pin1/pin2)
| State | E PH/EN | P IN1/IN2 |
|---|---|---|
| Drive | 01 | 01 |
| Brake | 00 | 11 |
| Coast | unsupported | 00 |
| Forbidden | 11 | 10 |

Reverse is unsupported in half bridge. E PH remains low. The core encodes both pins; the port applies coherent physical output, including active-low PWM where required.

## 4. Execution and ownership

There is no internal FIFO, dispatcher, timer manager, event budget or dependency on BEVH. Owner-context commands may apply bounded hardware operations immediately; incomplete operations return PENDING. The application schedules process periodically or using notifications and next_deadline. A lost one-shot event must not stall the driver forever: the integrator provides a fallback service. All time checks use actual monotonic time in the same timebase. No internal on_timer entry is needed.

ISR functions capture pending flags, latest SNSOUT/ADC data and an independent sticky fault latch. Notifications coalesce; they do not preserve every edge or order. The fault count saturates; the emergency inhibit dominates a concurrent drive write even if application notification fails. Port critical sections cover all producers and must restore the previous IRQ state. Only the owner calls normal APIs; optional callbacks execute inside process, may read getters, and must be short and non-reentrant. Callback payloads are borrowed and must be copied before asynchronous posting.

## 5. State machine

Proposed states:

| State | Driver meaning | Allowed progress |
|---|---|---|
| `UNINITIALIZED` | No port ownership established | `init` -> `SLEEPING` -> `SLEEP` |
| `SLEEP` | nSLEEP low | wake -> `WAKING` |
| `WAKING` | nSLEEP high, settling timer outstanding | deadline + healthy fault pin -> `READY`; fault -> `FAULT` |
| `READY` | Awake and no active software fault latch | drive, brake, coast (P), sleep or fault |
| `FAULT` | Software latch prevents any commanded motion | explicit recover -> `RECOVERING` -> `READY` after guarded sleep/wake and healthy nFAULT |
| `ERROR` | Port failure; fail-safe state | deinit/reinit |

`READY` denotes command eligibility, not confirmation that the motor is stopped, rotating or drawing a particular current. Desired bridge state is represented separately. Avoid representing direction, PWM duty, current and faults in one overloaded enum.

### Proposed transition guarantees

- `init`: validate configuration; establish safe pin levels first, then register callbacks/interrupts; never inadvertently assert motion.
- `wake`: request only; do not block. Once settling deadline expires, inspect nFAULT before entering READY.
- `drive`: update the target only when policy permits; prevent stale commands from replaying after a fault. Include a command-generation counter or clear pending target on fault.
- `brake`: explicit low-side brake. This is electrical short braking, not guaranteed mechanical standstill.
- `coast`: only P while awake; E returns `UNSUPPORTED` without changing outputs.
- `sleep`: assert safe PWM/GPIO state before lowering nSLEEP; nSLEEP low eventually makes gate outputs High-Z.
- `fault asserted`: hardware disables gate drive according to fault type; software latches FAULT and commands a safe MCU output state without waiting for the callback to return.
- `fault released`: notify application; retain software fault latch until explicit recovery.

## 6. Timing and scheduling

Datasheet section 6.5 gives sleep entry `tSLEEP` **100 us** and wake-up `tWAKE` **1 ms** (specified as maximum in the table). These are hardware timing bounds, **not** function delay requirements.

Proposed wake-up scheduling:

```text
wake request at t0
  -> nSLEEP := HIGH
  -> ready_deadline := t0 + configured_wake_guard_us
  -> return immediately
one-shot timer reaches deadline
  -> external owner schedules process()
  -> process() checks deadline and fault input
  -> READY event, or fault event
```

The default wake guard shall be **at least 1 ms**; additional margin is a board/test-specific choice. No busy-waiting. If `process()` is serviced late, READY is late; never claim precise scheduler latency without measurement. Deadline comparisons use unsigned modular arithmetic; relative intervals <= 0x7fffffff us and servicing within the unambiguous half-range.

## 7. PWM contract

A PWM request is defined as *(direction, duty, modulation)*, where the modulation describes the behavior during the inactive portion of the PWM period. E supports drive-to-brake via EN. P supports drive-to-coast and drive-to-brake with the necessary polarity/channel capabilities of the MCU timer.

Use a normalized duty integer (exactly `0..10000` representing `0..100%`) so public API avoids floating-point and MCU-specific timer counts; the port maps to its timer resolution. PWM update should be hardware-atomic / preload-synchronized if the MCU supports it.

For P, physically simultaneous timer changes may be required to avoid unintended transient bridge states. A non-atomic pair of sequential GPIO writes must not be described as glitch-free. At 0% and 100%, the requested modulation and state must have explicitly defined semantics.

Direction changes under load are *not* automatically safe merely because the IC handles gate dead time. Motor inertia, energy and current rise require a separate application-level reversal strategy or a specified policy.

## 8. Fault, current and safety model

- nFAULT is an **active-low aggregated fault output**; it does not report a unique fault code. UVLO, CPUV, OCP, PDF and TSD are covered by the chip's protection system.
- Device auto-retry/recovery may occur without MCU intervention. The library's **default software latch does not auto-resume motion**.
- The OCP hardware retry interval is around **3 ms** in the datasheet; not a software retry schedule to copy blindly.
- SNSOUT active-low reports threshold/chopping events. It must be debounced or rate-limited *as an event stream* when necessary, not misclassified as nFAULT.
- SO gives current sense amplifier output. Calibration and ADC conversion are integration responsibilities; current readings are only valid in documented operating windows and require a board-specific shunt value.
- VREF current limit adjustment is conditional on available adjustable analog hardware. Fixed VREF is a valid hardware configuration and makes `set_current_limit` unsupported.
- Fast, critical hardware shutdown is not contingent on MCU task or callbacks.
- No FIFO exists; fault state is latched separately from coalesced notifications. A failed force_disable enters ERROR; hardware safety remains a board responsibility.

## 9. Header-level contracts

- Concrete zero-initialized handle; copied config, immutable port descriptor lifetime; no heap. Optional feature switches must match in every translation unit. Public functions remain declared when features are disabled.
- Reversal: command neutral first, then wait a nonzero configured electrical guard; no claim of zero winding current or mechanical standstill. A new reversal command during transition is BUSY; brake/sleep/fault cancel the target. Duty 0 does not implicitly restart when set_duty is called from explicit brake/coast.
- ADC: one outstanding token; stale completions are discarded; timeout and sleep cancel acquisition. Acquisition timestamps reflect sampling, not ISR arrival. Only a verified conduction window supports a valid current magnitude. No claim of signed motor current.
- Adjustable analog outputs are changed only awake and non-driving; port OK means stable, BUSY means unchanged. Board must prevent VREF/IDRIVE backfeeding unpowered AVDD during sleep. Last confirmed analog targets are restored on each wake before READY. BUSY means no change and is retried at 100 us intervals within the configured recovery_timeout_us, which also bounds ordinary wake. A port must return OK only for stable applied output. The board must qualify IDRIVE transitions and avoid momentarily selecting the high-side protection-disabled region.
- IDRIVE board mask restricts five normal levels. Fixed high-side OCP-disabled strap is metadata, requires 25 mA and no adjustable IDRIVE. nFAULT opt-out is explicit; fault protection cannot be guaranteed in that profile.
- Recovery never replays motion. Fault-latch checks and dominant hardware inhibit are synchronized with drive writes. Sleep nFAULT level is not a healthy status; after guarded wake sample the pin. If fault indication prevents wake, recovery fails safe.
- All timestamps use the same microsecond source. No callback ordering or lossless edge-history guarantee. Effective capabilities and snapshot distinguish unavailable signal from inactive signal.

### API constraints

- Public functions must have **no more than four parameters**; use configuration/request structs for larger cohesive inputs, not concealed long argument lists.
- All API operations return an explicit status code or a documented out-parameter.
- Avoid ambiguous `stop()` semantics: keep distinct `brake`, `coast`, `sleep` functions.
- The port interface must expose exact capabilities: GPIO write/read, PWM configuration/update, monotonic time/deadlines and optional ADC/DAC.
- All hardware-dependent callbacks return success/failure where meaningful; no silent partial initialization.
- Error results distinguish `INVALID_ARG`, `NOT_INITIALIZED`, `BUSY`, `UNSUPPORTED`, `FAULT_ACTIVE`, `PORT_ERROR`.
- No heap allocation, synchronous wait, implicit threads or SPI-like register API.

## 10. Repository layout

- All core library `.c` and `.h` files must reside together in the flat `src/` directory (including `drv8701.c`, `drv8701.h`  `drv8701_port.h` and `drv8701_config.h`). Do not create a separate `include/` directory.
- All test sources, mocks, fixtures and test-specific build files must reside under `tests/`. Tests include the core headers from `src/` rather than duplicating them.
- Optional platform-specific integration adapters belong under `ports/<platform>/`; usage examples belong under `examples/`. Neither directory is part of the portable core.
- Design and coding documentation belongs under `docs/`; the project README stays at the repository root.

The core is compiled with `src/` as an include path. Test and optional platform-integration dependencies must not leak into core headers. Initial folders may contain `.gitkeep` until implementation begins.

## 11. Verification plan

**Host-side:** exhaustive truth-table tests, invalid state requests, duty boundary values, wake timers, delayed dispatch, 32-bit timer wrap, faults during wake, multiple instances, coalesced flags, repeated edges, ISR-main interleaving simulations, lost external notifications, reentrancy rejection and port failure injection.

**Target hardware:** oscilloscope/logic-analyzer checks of PH/EN and IN1/IN2 PWM shape, synchronous updates, nSLEEP timing, fault response, ADC current sampling windows, load-dependent reversal and real motor transients. Electrical protection and worst-case thermal behavior require separate hardware validation.

## 12. Source of truth

TI, *DRV8701 Brushed DC Motor Full-Bridge Gate Driver*, document **SLVSCX5B, Rev B (July 2015)**, sections 5, 6.5, 7.3.1 and 7.3.13, [PDF](https://www.ti.com/lit/ds/symlink/drv8701.pdf).

Architecture decisions in this file (software fault latch, callbacks, coalesced mailboxes, duty normalization) are **library policy**, not claims that these behaviors exist inside the DRV8701 IC.

## Review clarifications

- A driver fault latch is a safety gate, not a mechanical stop or proof that the external FETs are off. The snapshot overlays a latched inhibit while lifecycle reporting may await owner processing.
- READY and RECOVERED are coalesced notifications of an observed transition. A later IRQ can invalidate readiness before or during any callback. Never treat a callback as permission to bypass the live latch.
- Reversal history survives sleep and recovery; a new opposite-direction command still observes a neutral guard. The application must ensure that the load permits the reversal.
- ADC timeout vs completion is decided under producer exclusion. A completion already in the mailbox may be processed late if its acquisition timestamp is within the original request window and not in the future. A retired token cannot be revived. The last sample is historical, not live feedback.
- The port must bound critical-section latency, and ensure dominant inhibit does not depend on a callback or on owner scheduling. Host tests do not establish real IRQ response time.
