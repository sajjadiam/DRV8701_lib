# DRV8701 C11 Driver Library

[![Standard](https://img.shields.io/badge/C-C11-blue)](https://www.open-std.org/jtc1/sc22/wg14/www/docs/n1570.pdf)

A portable, non-blocking, event-driven C11 driver for the Texas Instruments **DRV8701E** (PH/EN) and **DRV8701P** (IN1/IN2) external-MOSFET brushed-DC motor gate drivers.

> **Status:** Architecture specification / planned API. No implementation or hardware validation yet.

## Goals

- One common public API with variant-specific control encoding.
- Non-blocking commands, wake-up/recovery state machine and deferred event delivery.
- No dynamic allocation, blocking delays, background threads or mandatory polling at a fixed frequency.
- Hardware abstraction independent of STM32 HAL, RTOS or a specific timer peripheral.
- Multiple independent device instances.
- Explicit handling of faults, wake-up timing, PWM topology and unsupported modes.
- Unit-testable on a host computer, with hardware-in-the-loop validation later.

## Hardware scope

The IC controls **four external N-channel MOSFETs** (full H-bridge). It is not itself a power MOSFET bridge. Both variants share gate drive, nSLEEP, nFAULT, SNSOUT, SO, VREF and IDRIVE features. The driver communicates through discrete logic and analog signals; **DRV8701 has no SPI or I2C register interface**.

### H-bridge truth table (nSLEEP = 1)

| Desired state | DRV8701E: PH, EN | DRV8701P: IN1, IN2 |
| --- | --- | --- |
| Forward | 1, 1 | 1, 0 |
| Reverse | 0, 1 | 0, 1 |
| Brake, low-side slow decay | X, 0 | 1, 1 |
| Coast, high impedance | Not supported while awake | 0, 0 |
| Sleep | nSLEEP = 0 | nSLEEP = 0 |

Source: TI datasheet, section 7.3.1, Tables 1 and 2. The mapping assumes **full H-bridge mode**; half-bridge operation uses different truth tables and is out of initial scope.

**Do not silently translate `Coast` into `Sleep` or `Brake`.** `Sleep` additionally disables internal regulators and requires wake-up sequencing. A request for unsupported awake Coast on E returns `DRV8701_STATUS_UNSUPPORTED`.

## Architecture

```text
Application
  | commands + callback events
DRV8701 Public API
  | validation, target state, fault policy
DRV8701 Event-driven State Machine
  | variant-specific bridge encoding
DRV8701 Port Interface (user-implemented)
  | GPIO + PWM + clock/timer + optional ADC/DAC
MCU / RTOS / Bare metal
```

**One instance owns one physical device.** An instance never owns global HAL state and does not allocate memory.

Repository layout (planned source files):

```text
src/drv8701.h              Public types, commands and callbacks
src/drv8701_port.h         MCU-agnostic port contract
src/drv8701.c              Common state machine and variant encoding
ports/stm32/               Optional STM32 example integration
examples/                  Bare-metal and RTOS use cases
tests/                     Host-side state, timing and fault tests
docs/ARCHITECTURE.md       Behavioral specification
docs/CODING_GUIDELINES.md  Mandatory C11 / Doxygen conventions
```

All core C source and header files reside together in `src/`; no separate `include/` directory is used. All tests, mocks and fixtures belong under `tests/`. Directories are initialized with `.gitkeep`; the listed core source files are planned, not implemented yet.

## Non-blocking and event-driven contract

- Public commands validate inputs, update requested state and return immediately. They **must not wait** for wake-up, PWM periods, ADC conversions, fault recovery or motor deceleration.
- `drv8701_process(handle, now_us)` advances only pending transitions and drains deferred input events with **bounded work**. The application invokes it on startup, after events, and on scheduled deadlines. It is *not* a busy-loop requirement.
- `drv8701_next_deadline(handle, &deadline_us)` lets the application arm a one-shot timer; `drv8701_on_timer(handle, now_us)` can be used to signal expiration. A platform tick is allowed, but not required.
- GPIO interrupts and ADC DMA completions call dedicated lightweight notification functions, which only capture inputs or enqueue flags. **Callbacks are delivered from `drv8701_process()`**, never from inside the interrupt handler.
- Callback dispatch is synchronous, bounded and non-reentrant. The default v1 policy prohibits calling driver commands from inside driver callbacks; applications should queue their own work. This restriction should be documented in the public header.
- Process/command access is single-owner, unless the integrating application serializes access. ISR notifications require a port-defined critical-section/atomic strategy, not `volatile` alone.
- The timebase is a monotonic counter, not RTC wall time. Handle wraparound using signed-difference arithmetic with explicitly bounded intervals (or a 64-bit monotonic timebase where available).
- On queue overflow, latch an error and enter the configured safe state. No critical fault may be silently discarded.

### Planned events

| Event | Meaning |
| --- | --- |
| `DRV8701_EVENT_READY` | Wake-up settling interval completed; outputs can be commanded |
| `DRV8701_EVENT_STATE_CHANGED` | Driver's *commanded* bridge state changed (not measured shaft movement) |
| `DRV8701_EVENT_FAULT_ASSERTED` | nFAULT input became active |
| `DRV8701_EVENT_FAULT_RELEASED` | nFAULT input became inactive; **not** an automatic permission to resume motion |
| `DRV8701_EVENT_CURRENT_LIMIT` | SNSOUT asserted; current chopping/limiting indication |
| `DRV8701_EVENT_CURRENT_SAMPLE` | An optional ADC current sample became available |
| `DRV8701_EVENT_RECOVERY_REQUIRED` | Fault policy requires explicit application acknowledgement |
| `DRV8701_EVENT_ERROR` | Port operation, timing or queue error |

Fault subtype must not be inferred from nFAULT alone. It indicates multiple hardware conditions; distinguishing them requires supplementary evidence and possibly external measurements.

## Wake-up and fault policy

1. Initialization configures inputs and safe output states **before** asserting nSLEEP.
2. A wake request sets nSLEEP high and starts a *non-blocking* wait; the datasheet lists a **maximum 1 ms wake-up time**. A configurable safety margin may be introduced and validated by hardware testing.
3. No forward/reverse command is applied until wake-up completes, nFAULT is checked and the requested state is valid.
4. nFAULT assertion immediately requests a safe MCU-side output state; hardware protection remains the primary fast path. The library latches an application fault state independent of the IC's automatic retry behavior.
5. **No automatic motor restart after a detected fault by default**, even if the IC itself recovers. Explicit acknowledgement and a fresh command are required.
6. Direction reversal requires a documented transition policy: immediate command reversal is not assumed safe for every motor. A configurable deceleration/stop policy belongs in a higher motor-control layer unless concrete electrical requirements justify driver-level logic.

**Safety limitation:** software notification latency is not a substitute for hardware overcurrent, undervoltage, short-circuit and thermal protection. nFAULT and SNSOUT are open-drain signals and need appropriate external pull-ups.

## PWM and analog interfaces

- E: PH selects direction, EN accepts the enable PWM; low part of PWM corresponds to **brake/slow decay**.
- P: IN1/IN2 support multiple PWM schemes; the software must explicitly select **drive–coast** or **drive–brake** modulation and configure the port accordingly.
- PWM frequency and duty granularity are port capabilities. The driver reports unsupported port modes instead of silently changing modulation.
- **Duty = 0 is defined by the selected modulation**, not globally as a universal motor-off command. Explicit `brake()` and `coast()` commands must be available subject to variant capabilities.
- VREF setting is software-controlled **only if an external DAC/PWM-filter/adjustable-reference circuit is fitted**; otherwise it is a fixed board setting.
- IDRIVE is established by external resistor/hardware configuration and is **not** a runtime software register.
- SO current readout requires ADC support and board-specific sense resistance, analog scaling, timing and calibration; avoid claiming current sign or validity where the datasheet does not guarantee them.
- SNSOUT indicates current-chopping threshold activity and is **not interchangeable with nFAULT**.

## Implementation milestones

1. Finalize public API contracts, enums, state diagrams and port capability flags.
2. Host-side tests for E/P truth tables, sleep/wake timing and unsupported commands.
3. Implement ISR notifications, deferred event processing and deadline scheduling.
4. Add fault latch, explicit recovery, callback tests and overflow handling.
5. Add PWM abstractions and optional ADC/DAC features.
6. Verify behavior using a logic analyzer and real DRV8701E/P evaluation hardware.

## Documentation and references

- [TI DRV8701 datasheet, SLVSCX5B (Rev. B)](https://www.ti.com/lit/ds/symlink/drv8701.pdf): Tables 1–4, sections 6.5 and 7.3, and protection descriptions.
- [C11 language draft N1570](https://www.open-std.org/jtc1/sc22/wg14/www/docs/n1570.pdf) (informative public draft; ISO/IEC 9899:2011 is the normative standard).
- [Doxygen documenting the code](https://www.doxygen.nl/manual/docblocks.html).

For behavioral detail, see [`docs/ARCHITECTURE.md`](docs/ARCHITECTURE.md). Code contributions follow [`docs/CODING_GUIDELINES.md`](docs/CODING_GUIDELINES.md).
