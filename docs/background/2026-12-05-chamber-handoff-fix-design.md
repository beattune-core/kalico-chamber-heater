# Chamber heater: stop the print-start overshoot (macro fix, stage A)

Date: 2026-12-05 · Printer: honserus · File: `~/printer_data/config/macros/chamber_heater.cfg`

## Why
Chamber overshoots target by 5+ °C at print start, worst when preheated.
Measured (ABS, CHAMBER=65 CHAMBER_MIN=50, chamber 64.45 °C at start): fin target
set to 120 °C by `_CHAMBER_HEATUP_WAIT`, then held at 120 for the whole PRINT_START
(Z-tilt, touch, mesh, M109) because the 10 s `chamber_heater_control` loop cannot
run until PRINT_START finishes. Chamber peaked at 71.2 °C. Holding 65 °C needs a fin
target of only ~72 °C.

## Goals / non-goals
- Goal: the fin target that is in place when control leaves the loop's hands is a
  holding value, not the 120 °C burst.
- Goal: no full burst when the chamber is preheated.
- Non-goal: soak logic (already correct: soak only if chamber at start < CHAMBER_MIN).
- Non-goal: safety caps (`ratio`, `body_max`, `air_max`) unchanged.
- Anti-goal: anything that can make `TEMPERATURE_WAIT` hang (fin target too low to
  ever reach the wait threshold).

## Approaches (picked: 3)
1. Macro fixes only: low effort, but the loop still freezes during long macros.
2. Python extra on the reactor timer: removes the freeze at the source; a full
   refactor in its own repo.
3. **Both: macro fixes now (this doc), Python extra later as a separate project.**
   Adopting Nesquirt/Smart_Heated_Chamber_For_Klipper was rejected: same
   delayed_gcode freeze, its M191 schedules the loop then blocks it, it overrides
   SET_HEATER_TEMPERATURE globally, and it doesn't fit our hardware model.

## Design
1. **Burst sized to the gap.** `_CHAMBER_HEATUP_WAIT` sets the fin target to
   `min(target + 10 + 5·(target − chamber), cap, air_max)` instead of always the cap.
   Cold chamber → still 120; near target → small push.
2. **No burst when already there.** If chamber ≥ wait threshold, skip the
   heat-up and `TEMPERATURE_WAIT`; go straight to the handoff.
3. **Handoff sets a holding value.** After the wait, a new macro
   `_CHAMBER_HANDOFF` (rendered after the wait, so it reads the live chamber temp)
   sets the fin target to the loop's own formula, capped like the loop, without
   the rate limit, and records it as `fin_target`. Then the loop is scheduled.
4. **Integral kept near target.** Reset the integral only when the chamber is
   outside `i_band`.
5. **Loop rate limit upward only.** Step 6 of `chamber_heater_control` limits only
   increases (+8 °C/cycle); decreases apply immediately.

## Verify
Klipper restart, then one preheated and one cold print start: watch
`heater_generic chamber` and the fin target via Moonraker's temperature_store.
Pass: overshoot ≤ ~1.5 °C over target, and the wait always releases.

## Left to the builder
Exact Jinja; the `chamber + 2` floor and `active` handling in the handoff mirror
the loop's steps 4–5.
