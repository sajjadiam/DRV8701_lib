# Core review — initial hardening

Scope: portable C11 core, public contracts, host tests. Hardware and STM32 port are not validated.

Baseline: commit `58f1317`, GitHub Actions run 46370004772 passed.

| Finding | Change |
| --- | --- |
| First inhibit failure could be lost when a retry succeeded | Preserve the sticky disable_failed diagnostic before retry. |
| Pending ADC token remained live after a cancellation failure | Retire the token under producer exclusion before cancellation; clear ADC work in ERROR. |
| ADC completion/timeout was split across critical sections | Atomically decide completion or timeout; reject future acquisition timestamps. |
| Deadline ordering used pairwise half-range comparison | Compare overdue/future deadlines relative to one clock observation. |
| Sleep/recovery erased last energized direction | Preserve reversal history until deinit. |
| READY publication was separate from fault verification | Publish READY under the same exclusion; suppress pending READY/RECOVERED on consumed fault. |
| Snapshot could report drive despite newly latched fault | Overlay commanded inhibit immediately; lifecycle remains owner state. |
| Analog BUSY could mask fault; applied target could be stale | Prioritize fault status and retain confirmed target writes. |
| VREF ceiling could exceed specified AVDD range | Cap configured adjustable VREF at 5.2 V; actual board AVDD remains a lower bound on permitted maximum. |

TI SLVSCX5B section 6.5, tables 1–5, equation 1 and section 7.4 checked. Nominal current arithmetic is dimensionally correct; 64-bit bounds checked. 50 mOhm, gain 20, offset 50 mV, VREF 3.3 V yields 3.25 A nominal. Real threshold tolerance and overshoot are board-specific.

Remaining qualification: physical gate-driver timing and reset/power-state behavior; worst-case interrupt masking and fault-to-inhibit latency; coherent timer update and ADC conduction-window qualification; hardware-specific analog settling and backfeed; loaded motor reversal, supply transients, thermal limits. Host mock tests do not demonstrate those properties. Callback delivery is not atomic with future IRQs and cannot authorize motion without a live admission check. Re-init requires a quiesced producer; token wrap is safe only under the cancellation/completion contract.

Regression tests added for inhibit failure, post-sleep reversal, snapshot fault overlay, ADC future timestamp and cancel failure. CI for this revision must be verified separately.
