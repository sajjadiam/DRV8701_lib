# DRV8701 C11 Coding and Documentation Guidelines

**Scope:** Mandatory rules for all source files, tests, ports and future contributions.

## 1. Language, portability and quality

- Use **ISO C11** (`-std=c11`); write standard C rather than C++ or compiler-specific syntax in the core.
- Compile with `-Wall -Wextra -Wpedantic -Wconversion -Wsign-conversion` where practical; document justified suppressions. Treat warnings as errors in CI on supported compilers.
- Use `<stdint.h>`, `<stdbool.h>`, `<stddef.h>` and explicitly sized integer types for peripheral data and time/duty representations.
- No heap allocation (`malloc`, `calloc`, `realloc`, `free`) in the driver.
- No blocking loops, `sleep`, `HAL_Delay`, busy-waiting, or unbounded work in public operations.
- Keep MCU-specific HAL code in the port layer. Never expose HAL types in public core headers.
- No hidden global singleton. All mutable driver state belongs to an explicit instance unless justified.
- Avoid undefined behavior, implementation-dependent bitfield layout, reliance on implicit integer promotion or unvalidated narrowing.
- Maintain clear module boundaries; no speculative abstractions or unused configuration toggles.

## 2. Naming conventions

| Kind | Convention | Example |
|---|---|---|
| Public functions | `drv8701_` + `snake_case` | `drv8701_set_pwm()` |
| Private functions | `static` + `drv8701_` + `snake_case` | `drv8701_apply_outputs()` |
| Types | `drv8701_..._t` | `drv8701_config_t` |
| Enumeration values | `DRV8701_...` | `DRV8701_OK` |
| Macros | `DRV8701_...` | `DRV8701_MAX_EVENTS` |
| Local variables and fields | `snake_case` | `wake_deadline_us` |
| Header guards | `DRV8701_<FILE>_H` | `DRV8701_PORT_H` |

Prefer names describing electrical behavior (e.g. `brake`, `coast`, `sleep`), not generic `stop` with hidden semantics. Name current and time units in identifiers (`current_ma`, `timeout_us`).

## 3. Function formatting

Prefer a **single-line signature** when it fits comfortably within **100 columns**:

```c
void drv8701_notify_fault(drv8701_t *driver, bool asserted);
```

If it exceeds that length, put **one parameter per line**:

```c
drv8701_status_t drv8701_configure_pwm(
    drv8701_t *driver,
    const drv8701_pwm_config_t *config,
    drv8701_pwm_mode_t mode
);
```

Rules:

- **Maximum 4 parameters per function** (public, static and port callbacks alike). Prefer 1–3.
- Use a struct when four parameters do not express a natural, cohesive operation; do not hide unrelated inputs in a catch-all struct merely to satisfy the count.
- Opening brace of a function goes on a new line; braces for control flow stay on the same line as the statement.
- Use **4 spaces**, no tabs, a final newline and no trailing whitespace.
- Use `const` for read-only pointers, and `static` for file-local helpers.
- One responsibility per function; aim for **under 40 logical lines** of executable code. Exceed only when splitting would reduce clarity; review any function above **60 lines**.
- Prefer early returns for invalid input and errors; do not nest deeply (target <= 3 levels).
- Avoid multiple side effects in one expression and avoid clever conditional macros.

## 4. Doxygen in headers

Every **public function, callback typedef, public structure, enum and macro with non-obvious semantics** must be documented in the corresponding public header. Full documentation covers purpose, inputs, outputs, return values, preconditions, state changes, side effects, timing/ISR/thread context and limitations where applicable.

Prefer concise one-line Doxygen for obvious declarations:

```c
/** @brief Returns the current software state. */
drv8701_state_t drv8701_get_state(const drv8701_t *driver);
```

Use multi-line Doxygen when parameters or behavior require details:

```c
/**
 * @brief Requests a non-blocking wake-up transition.
 * @param[in,out] driver Initialized driver instance.
 * @return DRV8701_PENDING if accepted, or an error status.
 * @pre The instance is initialized and not in an unrecoverable error state.
 * @note Completion is reported later by DRV8701_EVENT_READY.
 * @warning Do not call from ISR or from a driver callback.
 */
drv8701_status_t drv8701_wake(drv8701_t *driver);
```

Doxygen conventions:

- Put Doxygen blocks **above declarations in `.h`**, not duplicated above implementations in `.c`.
- Use `@brief`, `@param[in]`, `@param[out]`, `@param[in,out]`, `@return` and `@retval` where useful.
- Use `@note`, `@warning`, `@pre`, `@post` sparingly, where they prevent misunderstandings.
- Document accepted ranges, scaling and units (e.g. `0..10000` duty units).
- Document how a function behaves if it is called in the wrong state or from ISR.
- Every public enum constant should have a clear meaning; use `/**< ... */` inline comments if appropriate.
- **No gratuitous multi-line comments:** one line if adequate, otherwise formatted multi-line text.

## 5. Short comments for static functions

Every file-local `static` function in a `.c` file **must have a short purpose comment**, normally one line, describing *why it exists* or its non-obvious effect. Detailed Doxygen is optional for these helpers.

```c
/* Map the requested logical bridge state to DRV8701P input levels. */
static drv8701_status_t drv8701_encode_p_state(
    drv8701_bridge_state_t state,
    bool *in1,
    bool *in2
)
{
    /* Implementation. */
}
```

Avoid comments that merely repeat the function name. For non-obvious timing, ISR safety or nontrivial arithmetic, add a short rationale, including any datasheet section reference.

## 5.1. C source organization (AS608 reference)

Use [AS608_lib/src/as608.c](https://github.com/sajjadiam/AS608_lib/blob/main/src/as608.c) as the structural reference, not as a replacement for the rules above.

- Begin with a short file description and the owning header, followed by standard-library includes, private constants/enums and shared helpers.
- Use the following separator for each public API, with stable numbering matching its position in the public header:

```c
/* =========================================================================
 * API 01: drv8701_init
 * ========================================================================= */
```

- Place API-specific static helpers immediately before their public function, inside the numbered section. Shared helpers belong before the first API that uses them. Avoid unnecessary forward declarations.
- Keep API 20 (drv8701_process) physically last, after the command and notification handlers it uses. Preserve its number.
- Add concise datasheet section references to hardware-dependent sections and short comments above every static function.
- Preserve the DRV8701-specific naming, brace placement, four-parameter limit, bounded execution and short-function rules even where AS608 differs.
- Do not add dummy or success-returning placeholders for unimplemented APIs. Each implementation increment must state its supported subset and include corresponding tests.

## 6. Scheduler-independent / non-blocking coding rules

- ISR handlers shall only record state, set coalesced flags or copy the latest sample; nFAULT additionally uses immediate dominant inhibit. They shall never invoke application callbacks or wait for the main loop.
- Optional coalesced callbacks are delivered from `drv8701_process` in application context and must be short.
- `process` performs bounded state transitions and fixed-size flag handling; no internal FIFO, dispatcher, timer manager or event budget.
- Every time-based transition uses a monotonic clock and exposed deadline, not blocking sleep. Application owns all scheduling.
- Handle interrupt/main concurrency using documented atomics or narrow port-defined critical sections. `volatile` alone does not ensure atomicity or synchronization.
- Maintain explicit pending-target vs applied-state semantics. Faults invalidate pending motion unless policy explicitly permits otherwise.
- Never silently auto-restart a motor after a fault.
- Retain error visibility for lost external notifications, port failures and invalid state transitions.

## 7. Error handling and numerical correctness

- Never discard an error from a hardware write or initialization step.
- Verify pointers and enum values at API boundaries. Do not duplicate validation at every internal call site without cause.
- Use explicit bounds for PWM duty, sense resistor, reference voltage and ADC scaling.
- Apply saturated or checked arithmetic for counts, deadlines and unit conversions.
- Avoid floating-point in high-frequency paths when fixed-point calculations are adequate; floating-point is permitted if justified and tested.
- Separate measured, commanded and inferred quantities in naming and documentation.
- Avoid false precision: hardware limits, clock resolution, ADC offset/gain and current measurement windows are part of the API contract.

## 8. Files and include discipline

- All core library `.c` and `.h` files must reside together in the flat `src/` directory (including `drv8701.c`, `drv8701.h`, `drv8701_port.h` and `drv8701_config.h`). Do not create a separate `include/` directory.
- All test sources, mocks, fixtures and test-specific build files must reside under `tests/`. Tests include the core headers from `src/` rather than duplicating them.
- Optional platform-specific integration adapters belong under `ports/<platform>/`; usage examples belong under `examples/`. Neither directory is part of the portable core.
- Design and coding documentation belongs under `docs/`; the project README stays at the repository root.

- Public headers must be self-contained and compile when included alone.
- Prefer include guards over pragma-once for maximum C11 portability.
- Headers expose only required declarations; internal helpers stay in `.c`.
- Do not expose hardware registers, MCU-specific GPIO types or undocumented mutable globals.
- Use designated initializers where they improve clarity; initialize all members deterministically.
- Avoid macros that evaluate function-like arguments multiple times; prefer `static inline` for tiny typed helpers when justified.

## 9. Tests and review criteria

Every behavioral change needs a matching test. Minimum tests:

- Exhaustive E/P truth-table mappings and unsupported modes.
- State transitions and invalid commands.
- 0%/100% PWM boundaries and mode-specific inactive intervals.
- Wake timing, deferred events, missed deadlines and clock wraparound.
- Fault asserted/released transitions, no auto-restart, coalescing and lost notification fallback.
- ISR-to-main notifications, fault-inhibit races and multi-instance isolation.
- Port API error injection, ADC/DAC optional features and signal polarity.

Use host builds with GCC/Clang, strict warnings and sanitizers where supported. Validate electrical behavior on a real board separately from unit tests.

## 10. Pull request checklist

- [ ] Compiles as ISO C11 with configured warnings.
- [ ] All functions and callbacks have no more than 4 parameters.
- [ ] Core `.c` and `.h` files are colocated in `src/`; test files are under `tests/`.
- [ ] Public header declarations are fully documented with Doxygen.
- [ ] Every `static` function has a concise explanatory comment.
- [ ] No blocking call, heap allocation or unbounded processing loop.
- [ ] All mutable state belongs to an instance; concurrency assumptions are explicit.
- [ ] No safety-critical state is silently lost; fault policy is maintained.
- [ ] Functions stay short, readable and testable.
- [ ] Updated tests cover behavior and meaningful error paths.
- [ ] Any new device-specific claim references the exact TI datasheet section.

## References

- ISO/IEC 9899:2011 (C11); public committee draft [N1570](https://www.open-std.org/jtc1/sc22/wg14/www/docs/n1570.pdf).
- [Doxygen documentation blocks](https://www.doxygen.nl/manual/docblocks.html).
- [Texas Instruments DRV8701 datasheet (SLVSCX5B)](https://www.ti.com/lit/ds/symlink/drv8701.pdf).
