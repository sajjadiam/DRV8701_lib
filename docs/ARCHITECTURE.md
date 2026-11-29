# DRV8701 Library Architecture and Behavioral Contract

**Status:** Design specification, v0.1 — not yet implemented or validated on hardware.

## 1. Scope and boundaries

The library provides MCU-independent control of TI DRV8701E and DRV8701P in **full H-bridge mode** using C11. It controls gate-driver inputs and consumes hardware events. It is not a generic closed-loop speed/position/current motor controller, an RTOS scheduler or an electrical-safety certification layer.

It is explicitly **event-driven and non-blocking**: state transitions are triggered by user commands, sampled/interrupt-driven input changes, and one-shot timing deadlines; no function sleeps while a device becomes ready.

## 2. Assumptions requiring board integration

- Full H-bridge with four external MOSFETs; normal motor-current path and pinout per TI reference design.
- Independent nSLEEP GPIO and two control signals, plus optional nFAULT and SNSOUT inputs.
- nFAULT/SNSOUT open-drain pull-ups are present and compatible with MCU IO voltage.
- PWM-capable timer output(s) support the intended modulation; whether PWM polarity and complementary transitions can be realized is a **port capability**.
- Optional ADC for SO and optional DAC/other actuator for VREF. Neither is mandatory to command the bridge.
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

## 4. Event loop and ownership model

```text
GPIO edge (nFAULT / SNSOUT)       ADC/DMA complete       One-shot timer
           |                            |                      |
           v                            v                      v
  short notification entry     short notification      deadline flag
           \___________________________|______________________/
                                       |
                                       v
                          drv8701_process(now_us)
                                       |
                           validate inputs / fault latch
                                       |
                         advance finite-state machine
                                       |
                           apply bounded GPIO/PWM updates
                                       |
                          dispatch queued application events
                                       |
                              schedule next deadline
```

Public commands are constant or bounded time. Event processing is bounded by a documented maximum events-per-dispatch. No unbounded `while` loop drains work until the queue is empty; work remaining is reported or re-scheduled. If no work and no deadline is pending, the library does nothing.

For MCU portability, callback signatures, context pointer and port ops are injected at initialization. One instance owns its state; no global singleton is required. The callback executes in application context via `process`, not ISR context. The first version does not permit driver API reentrancy from callbacks.

The application must either call `process` when notified, or make a deferred task runnable. A one-shot timer is armed for the earliest outstanding deadline. Event notifications need a thread-safe/ISR-safe synchronization strategy supplied and tested by the port.

## 5. State machine

Proposed states:

| State | Driver meaning | Allowed progress |
|---|---|---|
| `UNINITIALIZED` | No port ownership established | `init` -> `SLEEP` |
| `SLEEP` | nSLEEP low | wake -> `WAKING` |
| `WAKING` | nSLEEP high, settling timer outstanding | deadline + healthy fault pin -> `READY`; fault -> `FAULT` |
| `READY` | Awake and no active software fault latch | drive, brake, coast (P), sleep or fault |
| `FAULT` | Software latch prevents any commanded motion | explicit acknowledgement + healthy inputs -> `READY` or `SLEEP` per policy |
| `ERROR` | Port/configuration/queue fault; fail-safe state | deinit or explicitly designed reset path |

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
  -> driver notification
  -> process() checks deadline and fault input
  -> READY event, or fault event
```

The default wake guard shall be **at least 1 ms**; additional margin is a board/test-specific choice. No busy-waiting. If `process()` is serviced late, READY is late; never claim precise scheduler latency without measurement. Deadline wraparound and time monotonicity are explicit port invariants.

## 7. PWM contract

A PWM request is defined as *(direction, duty, modulation)*, where the modulation describes the behavior during the inactive portion of the PWM period. E supports drive-to-brake via EN. P supports drive-to-coast and drive-to-brake with the necessary polarity/channel capabilities of the MCU timer.

Use a normalized duty integer (for example `0..10000` representing `0..100%`) so public API avoids floating-point and MCU-specific timer counts; the final resolution and rounding behavior will be specified with the port API. PWM update should be hardware-atomic / preload-synchronized if the MCU supports it.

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
- Queue saturation or loss of mandatory fault event is a fail-safe condition; fault state itself is latched separately so it cannot be lost with an event notification.

## 9. API constraints (design targets)

- Public functions must have **no more than four parameters**; use configuration/request structs for larger cohesive inputs, not concealed long argument lists.
- All API operations return an explicit status code or a documented out-parameter.
- Avoid ambiguous `stop()` semantics: keep distinct `brake`, `coast`, `sleep` functions.
- The port interface must expose exact capabilities: GPIO write/read, PWM configuration/update, monotonic time/deadlines and optional ADC/DAC.
- All hardware-dependent callbacks return success/failure where meaningful; no silent partial initialization.
- Error results distinguish `INVALID_ARG`, `NOT_INITIALIZED`, `BUSY`, `UNSUPPORTED`, `FAULT_ACTIVE`, `PORT_ERROR`, `QUEUE_OVERFLOW`.
- No heap allocation, synchronous wait, implicit threads or SPI-like register API.

## 10. Repository layout

- All core library `.c` and `.h` files must reside together in the flat `src/` directory (including `drv8701.c`, `drv8701.h` and `drv8701_port.h`). Do not create a separate `include/` directory.
- All test sources, mocks, fixtures and test-specific build files must reside under `tests/`. Tests include the core headers from `src/` rather than duplicating them.
- Optional platform-specific integration adapters belong under `ports/<platform>/`; usage examples belong under `examples/`. Neither directory is part of the portable core.
- Design and coding documentation belongs under `docs/`; the project README stays at the repository root.

The core is compiled with `src/` as an include path. Test and optional platform-integration dependencies must not leak into core headers. Initial folders may contain `.gitkeep` until implementation begins.

## 11. Verification plan

**Host-side:** exhaustive truth-table tests, invalid state requests, duty boundary values, wake timers, delayed dispatch, 32-bit timer wrap, faults during wake, multiple instances, event ordering, repeated edges, ISR-main interleaving simulations, overflowing event queue, reentrancy rejection and port failure injection.

**Target hardware:** oscilloscope/logic-analyzer checks of PH/EN and IN1/IN2 PWM shape, synchronous updates, nSLEEP timing, fault response, ADC current sampling windows, load-dependent reversal and real motor transients. Electrical protection and worst-case thermal behavior require separate hardware validation.

## 12. Source of truth

TI, *DRV8701 Brushed DC Motor Full-Bridge Gate Driver*, document **SLVSCX5B, Rev B (July 2015)**, sections 5, 6.5, 7.3.1 and 7.3.13, [PDF](https://www.ti.com/lit/ds/symlink/drv8701.pdf).

Architecture decisions in this file (software fault latch, callbacks, event queue, duty normalization) are **library policy**, not claims that these behaviors exist inside the DRV8701 IC.
