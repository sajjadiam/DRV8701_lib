# STM32F407 reference port — DRV8701E

**Scope:** First reference adapter, CMSIS register access, E full/half bridge,
drive-brake only, fixed VREF and IDRIVE, nFAULT monitoring. The portable core
also supports P and optional analog features, but this adapter intentionally
does not advertise those capabilities. Not a production-qualified motor controller.

## Hardware allocation

| Signal | STM32F407 | Configuration |
| --- | --- | --- |
| PH | PA5 | GPIO push-pull, initially low |
| EN | PA6 | TIM3_CH1, AF2, initially forced inactive |
| nSLEEP | PB0 | GPIO push-pull, initially low |
| nFAULT | PB1 | GPIO input, EXTI1 falling edge |
| Timebase | TIM2 | 32-bit free-running 1 MHz counter |
| PWM | TIM3 | Dedicated 16-bit upcounter, active-high CH1 |

The pin assignment is an example, not an assumed board schematic. Check the
selected package and conflicts with other peripherals. The port owns TIM2,
TIM3, EXTI1 and the listed pin configuration exclusively. Only one such fixed
resource instance may exist; do not initialize these timers with CubeMX/HAL
elsewhere. GPIO clocks are shared and are intentionally left enabled on deinit
to retain safe pin levels. The core itself remains multi-instance.

### Electrical prerequisites

- External pull-downs hold nSLEEP and EN low during MCU reset and before
  initialization. Verify against the DRV8701 input thresholds and board leakage.
- nFAULT is open-drain; fit an external pull-up to the compatible 3.3 V logic
  rail. The port uses falling-edge-only EXTI so a short asserted pulse cannot be
  lost merely because its level recovers before the ISR runs.
- Connect the MCU/driver logic reference appropriately; design grounding,
  transient protection, FET gate network, shunt, decoupling and supply limits
  using the TI datasheet. Half-bridge wiring must follow TI section 7.3.2.
- Fixed VREF and IDRIVE are physical circuit settings, not MCU output
  registers. Populate matching metadata in the driver configuration.
- The software inhibit drives nSLEEP low first, then forces EN inactive.
  GPIO pad readback is a diagnostic, not verification of external MOSFET state.
  The board must provide an independent protection/disable path when the hazard
  analysis requires it. EXTI and PRIMASK cannot guarantee bounded latency under
  arbitrary application behavior. This is not a safety-rated emergency stop.

## Timing and PWM

Supply the actual TIM2/TIM3 input clock, not the APB1 bus clock. On STM32F407,
if the APB1 prescaler is 1, timer input clock equals PCLK1; otherwise it is
twice PCLK1. Typical HCLK=168 MHz, APB1=/4 gives PCLK1=42 MHz and TIMxCLK=84 MHz.
The adapter accepts whole-MHz timer clocks from 10 to 84 MHz and fixes TIM2
PSC to TIMxCLK/1 MHz - 1. Do not change clocks, halt TIM2 in debug, or enter
a mode that stops it while the instance owns the hardware.

TIM3 PSC=0, period is rounded to nearest timer count:

- ARR = round(TIMxCLK / f_requested) - 1
- CCR1 = round((ARR+1) * duty / 10000)
- Intermediate duties retain at least one timer count in each interval.
- 0% and 100% are forced inactive and forced active respectively; no timer
  endpoint trick is required.

At 84 MHz and 20 kHz: ARR=4199; 50% gives CCR1=2100. Requested frequency
and duty are quantized, not measured; actual minimum useful pulse duration
depends on the DRV8701/FET hardware. The 10–30 kHz reference range is an
integration choice, not a TI-mandated or board-certified operating range.

Every applied waveform forces EN inactive first, updates PH only after
confirming EN pad low, and then starts the new waveform. The PWM phase
restarts on every update; the transition may truncate the previous pulse.
This is not a seamless per-cycle PWM modulation adapter. An opposite
nonzero drive cannot be applied while a prior EN drive remains active.
The core owns the reversal dwell; the application qualifies motor current
and mechanical reversal. A failed pad read returns an error instead of waiting.

## Ownership, interrupt and scheduling

Compile the portable core with the adapter using the STM32F407xx CMSIS
device header and CMSIS-Core. There is no STM32 HAL dependency.
Use the same core feature macros in every translation unit.

See [motor_example.c](../../examples/stm32f407_e/motor_example.c) for a
minimal integration with an existing clock/startup project. Call
motor_example_init() after clock setup. The example holds nSLEEP low and
does not automatically wake or drive the motor. Merge EXTI1_IRQHandler into
the project if its startup/application already defines the handler.

In the serialized main loop call motor_example_service() regularly.
The port's optional notify_work callback is intentionally NULL; periodic
owner service is the fallback. An external scheduler can use
drv8701_has_pending() and drv8701_next_deadline(), but must also provide
periodic fault-poll fallback. For BEVH, map the scheduler externally, not in
the portable core.

Example commands after an explicit application event (first validate with
logic power only and motor supply disconnected):

```c
drv8701_handle_t *motor = motor_example_handle();
drv8701_snapshot_t snapshot = {0};

/* When an explicit wake event arrives and SLEEP was confirmed: */
drv8701_status_t status = drv8701_wake_up(motor);

/* Continue owner service until READY; inspect both status and latch. */
status = drv8701_get_snapshot(motor, &snapshot);
if (status == DRV8701_OK && snapshot.state == DRV8701_STATE_READY &&
    !snapshot.fault.latched) {
    /* A separate explicit motion event may now submit a qualified duty. */
    /* status = drv8701_drive(motor, DRV8701_DIRECTION_FORWARD, duty); */
}
```

The example values (1.05 V VREF, 50 mOhm shunt, 25 mA IDRIVE, 20 kHz,
2 ms reversal guard) are metadata and illustrative settings, not hardware
recommendations. Explicitly review and modify them for the actual board.
Never treat a READY notification as a motion command.

## Validation and references

Host register-model tests exercise configuration, timer math, inhibit and
fault routing. The model does not emulate peripheral timing, GPIO propagation,
EXTI W1C semantics, interrupt priorities or actual timer waveforms. CI also
cross-compiles the core, port and example for Cortex-M4 using ST's device
headers and Arm CMSIS-Core. Neither check substitutes for a linked target
firmware and hardware-in-the-loop validation.

Before connecting motor power: scope nSLEEP/PH/EN from reset, test 0/50/100%
PWM and direction changes, measure actual nFAULT-to-inhibit latency (including
worst-case interrupt masking), inject brief/held nFAULT, verify recovery and
no auto-restart, then qualify analog settings, FET switching, supply and load.
The P variant requires a separate two-output adapter with a verified coherent
update strategy; do not adapt this PH/EN port by merely changing the model enum.

References:
- [ST RM0090](https://www.st.com/resource/en/reference_manual/dm00031020-stm32f4xx-reference-manual-stmicroelectronics.pdf):
  RCC, GPIO, EXTI, SYSCFG, general-purpose TIM2–TIM5.
- [ST STM32F407 datasheet](https://www.st.com/resource/en/datasheet/stm32f407ie.pdf):
  pin alternate-function mapping, APB1 timer limits.
- [Arm CMSIS-Core register access](https://arm-software.github.io/CMSIS_6/main/Core/group__Core__Register__gr.html):
  PRIMASK save/restore.
- [TI DRV8701 datasheet](https://www.ti.com/lit/ds/symlink/drv8701.pdf):
  sections 6.5, 7.3.1, 7.3.2 and protection descriptions.
