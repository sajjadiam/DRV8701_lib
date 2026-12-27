# DRV8701 C11 Driver Library

[![Standard](https://img.shields.io/badge/C-C11-blue)](https://www.open-std.org/jtc1/sc22/wg14/www/docs/n1570.pdf)

A portable, non-blocking, event-driven-ready, scheduler-independent C11 driver for the Texas Instruments **DRV8701E** (PH/EN) and **DRV8701P** (IN1/IN2) external-MOSFET brushed-DC motor gate drivers.

> **Status:** All 25 portable APIs implemented; the core hardening revision passed host CI. An STM32F407 E-only reference port and integration example are included. Adapter CI and hardware validation remain separate; not production-qualified.

## Goals

- One common public API with variant-specific control encoding.
- Non-blocking commands, wake-up/recovery state machine and optional coalesced callbacks.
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

Source: TI datasheet, section 7.3.1, Tables 1 and 2. Full bridge is shown above. Half bridge is also supported: E holds PH low (EN=1 drive, EN=0 brake); P uses 01 drive, 11 brake, 00 coast, and forbids 10. Follow TI section 7.3.2 for physical SH2 wiring.

**Do not silently translate `Coast` into `Sleep` or `Brake`.** `Sleep` additionally disables internal regulators and requires wake-up sequencing. A request for unsupported awake Coast on E returns `DRV8701_ERROR_UNSUPPORTED`.

## Architecture

```text
Application
  | commands + callback events
DRV8701 Public API
  | validation, target state, fault policy
DRV8701 Non-blocking State Machine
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
src/drv8701_config.h       Build-wide feature configuration
src/drv8701.c              Common state machine and variant encoding
ports/stm32/               Optional STM32 example integration
examples/                  Bare-metal and RTOS use cases
tests/                     Host-side state, timing and fault tests
docs/ARCHITECTURE.md       Behavioral specification
docs/CODING_GUIDELINES.md  Mandatory C11 / Doxygen conventions
```

All core C source and header files reside together in `src/`; no separate `include/` directory is used. All tests, mocks and fixtures belong under `tests/`. Directories are initialized with `.gitkeep`; the headers, core implementation and host tests exist.

## Non-blocking, scheduler-independent contract

- No internal FIFO, event dispatcher, timer manager or BEVH/RTOS dependency.
- The owner invokes `drv8701_process(handle, now_us)` periodically or after external events/deadlines. It checks elapsed monotonic microseconds, never merely trusts a timer event.
- `drv8701_has_pending()` reports immediate work; `drv8701_next_deadline()` exposes the earliest deadline for external scheduling. Lost notification fallback is the application's responsibility.
- ISR notifications capture coalesced flags/latest samples; nFAULT immediately invokes an independent dominant inhibit path. Optional callback runs only in process, not ISR. Notifications are not a lossless history.
- Single owner; port critical sections protect ISR shared data. No mutating calls or process from callbacks. Callback event pointers are borrowed.
- Feature macros may compile optional implementations out; public signatures stay available and return UNSUPPORTED when applicable.
- Time is unsigned modulo 2^32 microseconds, with relative intervals <= 2^31-1 us and bounded service latency.

## Wake-up and fault policy

1. Initialization holds nSLEEP low and enters SLEEPING until its guard elapses.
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
- IDRIVE is fixed by hardware or adjusted through optional external circuitry; only five OCP-enabled levels are programmable. The fixed AVDD strap can be recorded as board metadata.
- SO current readout requires ADC support and board-specific sense resistance, analog scaling, timing and calibration; avoid claiming current sign or validity where the datasheet does not guarantee them.
- SNSOUT indicates current-chopping threshold activity and is **not interchangeable with nFAULT**.

## STM32 reference integration

A CMSIS-only, fixed-resource STM32F407 port is available for DRV8701E,
full/half bridge with drive-brake PWM and fixed analog settings.
See [port instructions](ports/stm32/README.md) and the
[owner-context example](examples/stm32f407_e/motor_example.c).
The reference port does not support DRV8701P, ADC, SNSOUT or adjustable
analog settings. These remain available through a suitable custom port.

## Host tests

```sh
cc -std=c11 -Wall -Wextra -Wpedantic -Wconversion -Wsign-conversion -Werror -Isrc src/drv8701.c tests/test_lifecycle.c -o test_lifecycle
./test_lifecycle
```

The fixture is single-threaded; it does not validate real interrupt races or electrical behavior. A port must support safe inhibit and cleanup after an unsuccessful resource claim, and must keep its safety operations usable until successful deinit. The core supports fixed and adjustable analog hardware. Adjustable targets are restored before READY; BUSY is retried within the configured wake/recovery timeout. SO samples are valid only in a port-qualified shunt conduction window. ADC timeout retains the last historical sample; check its timestamp and validity. Fault notification must be connected to a properly qualified ISR; the port must guarantee that force_disable dominates racing output writes. The fixture does not validate interrupt latency, hardware protection, or motor safety. Do not operate power hardware until the port and electrical behavior are verified.

## Implementation milestones

1. Header contract published; review before implementing.
2. Host-side tests for E/P truth tables, sleep/wake timing and unsupported commands.
3. Implement ISR notifications, coalesced notifications and external deadline integration.
4. Add fault latch, explicit recovery, callback tests and lost-notification handling.
5. Add PWM abstractions and optional ADC/DAC features.
6. Verify behavior using a logic analyzer and real DRV8701E/P evaluation hardware.

## Documentation and references

- [TI DRV8701 datasheet, SLVSCX5B (Rev. B)](https://www.ti.com/lit/ds/symlink/drv8701.pdf): Tables 1–4, sections 6.5 and 7.3, and protection descriptions.
- [C11 language draft N1570](https://www.open-std.org/jtc1/sc22/wg14/www/docs/n1570.pdf) (informative public draft; ISO/IEC 9899:2011 is the normative standard).
- [Doxygen documenting the code](https://www.doxygen.nl/manual/docblocks.html).

For behavioral detail, see [`docs/ARCHITECTURE.md`](docs/ARCHITECTURE.md). Code contributions follow [`docs/CODING_GUIDELINES.md`](docs/CODING_GUIDELINES.md).


## Optional external READY nFAULT qualification

`external_ready_fault_qualification` defaults to false. The default immediate fault inhibit is unchanged. The opt-in is for a board with independently validated bounded fault qualification and critical protection. It is effective only after verified wake; raw READY assertions are observations, not qualified trips. Nonzero output writes are rejected while the raw input is active; neutral requests remain available. A qualified owner calls `drv8701_trip_qualified_fault()` even if the raw pin has released. This immediately invokes force-disable and latches; no automatic grant, recovery or restart is introduced. Polling is a fallback, not lossless edge capture. A port must return BUSY without side effects for a racing raw-only nonzero-write interlock. Port errors and wake faults remain fail-closed. Snapshot duty is commanded, not measured. Rebuild all translation units against the same configuration layout. See TI SLVSCX5B section 7.3.13, Table 7: https://www.ti.com/lit/ds/symlink/drv8701.pdf . No qualification timing defaults are assigned by the library.
