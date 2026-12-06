# kalico-chamber-heater: design

Date: 2026-12-05 · Repo: `beattune-core/kalico-chamber-heater` · First user: honserus (Kalico, CoreXY)

## Intent and why

honserus heats its chamber with a 500 W PTC element (fin heater) and measures chamber air with a
BME280. Today a Jinja `delayed_gcode` loop (`macros/chamber_heater.cfg`, 303 lines) computes the fin
target every 10 s. Two failures drive this project:

1. **Print-start overshoot.** The macro loop shares the G-code queue, so it cannot run during
   `TEMPERATURE_WAIT`, `M190`/`M109`, `G4` or long macros like PRINT_START. At print start the fin target
   was set to 120 °C and stayed there through Z-tilt, probing, mesh and M109. Measured 2026-12-04 (ABS,
   goal 65 °C): chamber peaked at 71.4 °C; holding 65 °C needs only ~72 °C fins.
2. **Door-open shutdown.** Opening the door (2026-12-04 23:57) let the PTC fans pull room air through
   the fins. At full power the fins fell 114 → 74 °C in ~35 s, the fin target was still 120, and
   `verify_heater heater_chamber` shut Klipper down ("not heating at expected rate"). User confirmed:
   door, not the 150 °C thermal switch.

The fix is a Kalico plugin that runs the chamber controller on Klipper's reactor timer, which keeps
running during G-code waits. It should be publishable later for other users, so nothing
honserus-specific is hard-coded.

## Goals

- Chamber holds its goal with overshoot ≤ ~1.5 °C, including across PRINT_START.
- `M191` is a real, cancellable wait with a configurable timeout, and heating continues while it waits.
- A pause command lets the user open the door mid-print without a shutdown.
- A dead heater or detached fin thermistor is still caught (see Safety).
- Generic config so other printers can use it; README written for strangers.
- Tested controller logic, replaying real honserus log data.

## Non-goals

- No legacy support for the old macros, `CHAMBER=`/`CHAMBER_MIN=` print-start params or `_CHAMBER_HEATUP_WAIT`.
- No autotune/calibration command in v1 (gains are tuned by hand with a runtime command).
- No exhaust/vent fan control, no CPAP-flap coupling (the flap only routes air; the module ignores it).
- No CI in v1 (tests run locally).

## Anti-goals

- A wait that can hang forever (unless the user set `wait_timeout = 0`).
- Weakening heater fault detection compared to today.
- Overwriting a fin target the user set by hand while the module is idle.
- A test suite of copy-pasted test functions that breaks whenever a config option is added.

## Constraints

- Kalico fork (`beattune-core/kalico`, honserus `~/klipper`), Python 3.13 in `~/klippy-env`.
- Kalico loads plugins from `klippy/plugins/` via `pkgutil.iter_modules`, so a package directory works.
  A plugin name that also exists in `klippy/extras` is an error; `chamber_heater` is free.
- Kalico has no native `M141`/`M191`. Waits should use `gcmd.wait_while(check)` like `TEMPERATURE_WAIT`
  in `klippy/extras/heaters.py`. Print cancel does NOT fire the interrupt token; see the M191 fix note below.
- **`verify_heater` is nearly blind to a moving target.** In `klippy/extras/verify_heater.py`, while the
  fins are more than `hysteresis` below target, any target change re-enters "approaching" mode
  (only +`heating_gain` °C needed within `check_gain_time`, 900 s on honserus), and `last_target` only
  updates when the heater is in range. A controller that moves the fin target every cycle therefore
  defeats the "can't maintain target" check. The module must carry its own heater watchdog (Safety).
- No runtime dependencies beyond Klipper/Kalico. Controller logic must import without klippy so tests run
  on Windows (uv Python) and on the Pi.

## Hardware on honserus (reference config, not code defaults)

- `[heater_generic heater_chamber]`: PTC on SSR PA3, NTC 3950 on PF4 in the fins (reads fin, not air),
  Klipper PID `pid_v`, `max_temp 150`, `[verify_heater heater_chamber]` hysteresis 15, max_error 600,
  check_gain_time 900, heating_gain 1. Best fin temp ever at full power: ~114 °C.
- `[heater_fan chamber_heater_fan]` PD13 (two 5032 fans through the PTC), heater_temp 50.
- `[heater_generic chamber]`: BME280 on a virtual pin (fake heater, never heats). Its target is the
  chamber goal and Mainsail's chamber field; max_temp 90; `[verify_heater chamber]` hysteresis 150.
- A non-monitored 150 °C thermal switch on the PTC (normally closed). Never trip it.

## Approaches

**Control law** (picked B)
- A. Straight port of the macro formula, 10 s cycle. Known behaviour, keeps its quirks (i_band integral).
- **B. Two-stage controller:** outer PI on chamber air sets the fin target; Klipper's PID holds the fins.
  Anti-windup by conditional integration. Same structure as the macro, cleaned up. Picked: removes the
  reasons for the old burst/handoff/rate-limit workarounds instead of porting them.
  Changed 2026-12-05 after closed-loop sim: integration band + negative integral (user decision).

**How the goal reaches the printer** (picked B)
- A. Orca "activate temperature control" alone: Orca writes `M191` at the top of the file, before the
  start G-code, so the chamber heats with the bed cold and PRINT_START loses control of the heat-up.
- **B. `M141 S[chamber_temperature]` in Orca's machine start G-code before `PRINT_START`.** Orca then
  emits no `M191` of its own (`custom_gcode_sets_temperature` check in Orca `GCode.cpp` ~L4413).
  PRINT_START_HEATSOAK reads the goal and runs bed + park + fan + `M191`. Picked: keeps bed-assisted heat-up.

**Door open** (picked D)
- A. Detect and pause automatically (fins falling fast at full power). Chosen first, then dropped by
  the user in favour of D: heuristics plus resume logic, and a door left open still ends in a shutdown.
- B. Leash the fin target to fin temp + ~10 °C: no detection, but verify_heater goes blind.
- C. Loosen verify_heater: weakens fault detection permanently; a long opening still trips.
- **D. Manual pause command** (`CHAMBER_HEATER_PAUSE`/`RESUME`), pressed before opening the door.
  Picked by the user. Forgetting it: the watchdog shuts Klipper down after ~`watchdog_time`, which
  the user accepts (same outcome as today, later).

**Rejected earlier:** macro fixes first (all thrown away once the module is live; background in
`docs/background/2026-12-05-chamber-handoff-fix-design.md`); adopting
Nesquirt/Smart_Heated_Chamber_For_Klipper (same delayed_gcode freeze, its M191 schedules then blocks its
own loop, overrides `SET_HEATER_TEMPERATURE` globally, different hardware model); a `delayed_gcode`
loop in the module (the root cause).

## Design

### Shape

- Plugin package `chamber_heater/` (symlinked into `klippy/plugins/chamber_heater`), config section
  `[chamber_heater]`.
- Two layers:
  - **Core** (pure Python, no klippy imports): controller, safety model, pause state, watchdog,
    wait-condition. Takes plain numbers in, returns decisions out. Owns all timing via `eventtime`
    arguments, never reads clocks itself.
  - **Glue** (Klipper): config parsing, reactor timer, object lookups, G-code commands, status, stats.
    Nothing in the glue decides control behaviour.
- `install.sh` (symlink, git-exclude in the Klipper checkout, Moonraker `update_manager` snippet in README),
  `examples/chamber_heater.cfg`, README.

### Config (`[chamber_heater]`)

All names are proposals; builder may rename for consistency. Honserus values in brackets where they
differ from the generic default.

| Option | Meaning | Default |
|---|---|---|
| `fin_heater` | heater the module drives | required [`heater_chamber`] |
| `chamber_sensor` | air sensor object; if it is a `heater_generic`, its target is the goal | required [`heater_generic chamber`] |
| `cycle_time` | controller period, s | 2.0 |
| `kp` | °C fin per °C chamber error | 5.0 |
| `ki` | °C fin per °C·s | 0.015 (= old 0.15 per 10 s cycle) |
| `bias` | fin offset over goal, °C | 10.0 |
| `integral_max` | integral clamp, °C (lower clamp −bias) | 40.0 |
| `integral_band` | integral only accumulates while \| goal − chamber \| ≤ this, °C | 2.0 |
| `min_fin_delta` | fin target below chamber + this → 0 | 2.0 |
| `ratio`, `body_max` | thermal-switch model: cap = chamber + (body_max − chamber)/ratio | 1.0, 120 (no generic default for body_max: required) |
| `max_fin_temp` | absolute fin ceiling (old `air_max`) | required [120] |
| `wait_tolerance` | `M191` releases at goal − this | 1.0 |
| `wait_timeout` | `M191` timeout, min; 0 = none | 60 |
| `full_power` | fin power at/above which the watchdog counts it as full power | 0.95 |
| `watchdog_gain`, `watchdog_time` | at full power and well below target, fins must rise this much within this time | 2 °C, 300 s |

Validate ranges at config load (e.g. `ratio > 0`, `max_fin_temp` ≤ fin heater `max_temp`).

### Controller cycle (every `cycle_time`)

Inputs: goal G, chamber temp Tc, fin temp Tf, fin power P, eventtime.

1. **G ≤ 0 (off):** if the module was driving the fins, set fin target 0 once and reset state
   (integral 0, watchdog and pause cleared). Then idle without touching the fin heater, so a hand-set
   fin target survives.
2. **Paused:** fin target stays 0; integral frozen; see Manual pause.
3. **Run:** e = G − Tc. Raw = G + bias + kp·e + I.
   cap = min(Tc + (body_max − Tc)/ratio, max_fin_temp). Target = clamp(raw, 0, cap).
   If target < Tc + min_fin_delta → 0; otherwise round half up to whole °C within
   [ceil(Tc + min_fin_delta), floor(cap)], keeping the last whole-degree target the controller chose
   (not the heater's actual target, so a hand-set value is still overwritten) while it is in that range
   and the unrounded value is within 0.75 °C of it (also across a switch-off at the threshold). A step
   away from a kept target lands at least 0.25 °C inside the limits that follow Tc (the on threshold
   always, the cap only when ratio ≠ 1 and the body_max term is the lower one), and stays put if no such
   degree lies on the way; a kept target pushed out of range goes to plain rounding clamped to the range,
   with no margin. The target is never below 1 °C. With no whole degree in range the unrounded target is used. Rounding never decides
   on/off and never drops the target below the threshold; a target ≤ 0 is off.
   Integrate (I += ki·e·dt, clamp [−bias, integral_max]) only while |e| ≤ integral_band and it doesn't
   push further into a clamp: skip when the cap holds the target (raw ≥ cap, or plain rounding would exceed the upper whole-degree limit in use: floor(cap), or on a step with a moving cap floor(cap − 0.25) but not below the kept target) and e > 0,
   or target == 0 and e < 0.
4. Write the fin target when it differs by ≥ 0.1 °C from the fin heater's *actual* current target.
   While the goal is > 0 the module owns the fin heater: a hand-set fin target is overwritten on the
   next cycle (documented: set the goal to 0 to drive the PTC by hand). *(Builder-check call.)*

**Goal source** *(builder-check call)*: if `chamber_sensor` is a `heater_generic`, the goal is read
from its `.target` every cycle, so Mainsail and `SET_HEATER_TEMPERATURE` changes take effect;
`M141` above its `max_temp` errors (Klipper's own check). For a plain sensor the goal lives in the
module and is lost on restart.

The old burst, handoff, 8 °C/cycle rate limit and on/off hysteresis are dropped: the loop runs
continuously, so they have no job. If tuning on the printer shows ringing, the builder may add an
optional rate limit (default off).

TURN_OFF_HEATERS needs no special handling: it sets the fake chamber heater's target to 0, so the next
cycle goes to step 1, and it zeroes the fin heater directly.

### Manual pause (user requirement)

For opening the door mid-print on purpose, before the fins can trip anything:
- `CHAMBER_HEATER_PAUSE`: fin target 0, integral frozen, watchdog disarmed, status
  `state: paused`, one message. Stays paused until resumed; no automatic resume.
- `CHAMBER_HEATER_RESUME`: back to normal control from the frozen state; the watchdog re-arms from
  the current fin temperature.
- *(My call:)* a new goal via `M141`/`M191`, a goal of 0, or `TURN_OFF_HEATERS` clears a manual pause,
  so the next print never starts silently paused. Pausing while the goal is 0 is a no-op with a message.
- The `M191` timeout keeps counting while paused.
- Python commands don't show up as Mainsail macro buttons, so the honserus config adds thin
  `gcode_macro` wrappers (rollout below).

There is no automatic door detection (user decision, 2026-12-05). Watchdog response stays a Klipper
shutdown: the manual pause is the way to open the door; forgetting it ends in a watchdog shutdown.

### Safety

- **Own heater watchdog** (because verify_heater can't watch a moving target): while P ≥ `full_power`
  and Tf < target − 5, the fins must rise by `watchdog_gain` within `watchdog_time`. Otherwise the
  module calls `printer.invoke_shutdown` with a clear message naming the fin heater.
  Not armed while paused. Window rule *(builder-check call)*: arm when the condition starts, reference
  = Tf at arming; when Tf ≥ reference + `watchdog_gain`, re-arm with the new Tf as reference (so a slow
  steady rise passes); disarm and reset when the condition breaks (P < `full_power` or Tf ≥ target − 5).
  Target changes do not reset it.
- Over-temperature *(builder-check call)*: the module adds no hard over-temp action beyond the cap;
  the fin heater's own `max_temp` (Klipper shutdown) covers it. A detached fin thermistor reads low and can't rise at full power, so the watchdog fires.
- verify_heater on the fin heater stays in the user's config as a backstop.
- Cap from the thermal-switch model is applied every cycle (`ratio` 1.0 on honserus; it is a model,
  not a free knob; lowering it below 1 needs real trip data, documented in the README).
- Chamber sensor reading invalid/missing → fin target 0 and status `fault`; recovers automatically
  when readings are valid again; a running `M191` keeps waiting (its timeout covers it). *(Builder-check call.)*
- Klipper shutdown: the reactor stops and Klipper turns heaters off; the module must not fight that.

### G-code interface

- `M141 S<t>`: set goal (no wait). S0 → off. If the chamber sensor is a `heater_generic`, set its
  target (so Mainsail shows it and its `max_temp` applies); otherwise store the goal in the module.
- `M191 S<t>`: set goal, then wait until Tc ≥ t − `wait_tolerance`. Uses `gcmd.wait_while` without
  the G-code lock; reports temperatures like M105 while waiting. On timeout raises a G-code error
  (print stops) and leaves the goal unchanged. S0 → like `M141 S0`, no wait.
  *(Builder-check calls:)* the wait condition reads the current goal on every check, so an `M141`
  during the wait retargets it. It keeps waiting through a manual pause.
  *(Fix 2026-12-05, PR #1:)* Kalico's print cancel (`CANCEL_PRINT` → `virtual_sdcard.do_cancel`, or
  `action:cancel` for streamed prints) never fires the interrupt token. The wait is aborted by two
  explicit signals instead: (a) the module's `TURN_OFF_HEATERS` wrapper (every common cancel macro
  calls it, for SD and streamed prints; a hand-typed one also means "stop"), and (b) the
  `print_stats:cancelled_printing` event (sent only by `do_cancel`, never on a normal print end),
  which also sets the goal to 0 like `TURN_OFF_HEATERS`, for cancel macros that skip it.
  Each running wait holds its own abort reason (`_waits` list), so overlapping waits are handled. After
  re-taking the lock (so the cancel macro has finished) an aborted wait raises
  `<cmd>: <reason>, wait aborted` (neutral wording: the wait may come from the console). The raise is required: the wait runs inside the
  calling macro (`PRINT_START`), whose remaining commands are already queued, and only a G-code error
  stops them. During an SD print any G-code error also runs the `[virtual_sdcard]` `on_error_gcode`.
  A goal of 0 without an abort signal (`M141 S0`, `M191 S0`, chamber target 0) ends the wait with an
  info message and the macro continues. Not covered: a streamed print cancelled by a macro that never
  calls `TURN_OFF_HEATERS`, and an `SDCARD_RESET_FILE`-only cancel (Kalico rejects it while the SD
  work handler sits in the wait, `cmd_from_sd`). Must not regress to "return normally on cancel".
  The raise re-runs a custom `[virtual_sdcard] on_error_gcode` after the cancel macro (no other way
  to stop a macro in Kalico); the README shows a `print_stats.state != "cancelled"` guard around the user's cleanup as one option. mainsail.cfg's `on_error_gcode: CANCEL_PRINT` works too and the README says so: it undoes PAUSE macro side effects, at the cost of real errors ending as `cancelled`. After a cancel it also
  makes `print_stats` send `error_printing` (state stays `cancelled`); accepted, same cause.
  *(idle_timeout:)* Kalico's heater waits hold the G-code lock, which keeps `idle_timeout` from
  firing; these waits release it. During an SD print (the wait runs in the reactor greenlet that runs
  the current SD line: at connect the module wraps `virtual_sdcard.gcode` so `run_script` notes that
  greenlet. `is_cmd_from_sd()` is not enough, as it stays set while the SD line sits in any lock-free
  wait, also manual_probe's, and a console wait started then must not count as the SD line) each check pushes `idle_timeout.timeout_timer`
  to now + max(`idle_timeout`, 2 s) while the state is `Ready` or `Printing` (the floor covers checks 1 s apart; holding `Printing` too keeps the switch to `Ready`, which re-arms for `idle_timeout`, from landing between two checks; `Idle` is left alone), so it fires at the earliest one window after the
  wait ends. Otherwise its `TURN_OFF_HEATERS` would abort a long heat-up. The value itself is never
  written (macros and `SET_IDLE_TIMEOUT` see the configured one; an earlier version changed it and
  could leave it raised). Not done with `wait_timeout = 0`: the wait has no limit of its own then,
  and holding idle_timeout would leave the heaters on without any limit. Console waits and streamed prints are not held: idle_timeout stays their safety
  limit, since nobody may be watching the heaters. Skipped when idle_timeout is disabled
  (`idle_timeout <= 0`).
  Waits are tracked as plain objects and removed by identity (overlapping waits must not be mixed up).
  *(PAUSE:)* cannot be honoured inside the wait: Kalico's `virtual_sdcard.do_pause` returns at once
  while `cmd_from_sd` and pauses after the current macro, and `RESUME` before that fails with
  "SD busy". The pause macro has already parked and saved state, so letting the rest of
  `PRINT_START` run would print from the park position and a later `RESUME` would restore stale
  state. So in an SD print a change of `pause_resume.is_paused` to true during the wait (checked as a
  transition each second, so a RESUME then PAUSE inside the wait counts) aborts it (`print paused`).
  A PAUSE that came during an earlier lock-free step of the same SD line (`is_paused` set when the
  wait starts but not when the SD line started) aborts it at once, without releasing the G-code lock (queued console commands must not run first). The wrapper notes `is_paused` at
  each SD line start: a line only starts while the print runs, so a pause set then is a leftover
  (`SDCARD_RESET_FILE` or `SDCARD_PRINT_FILE` during a pause leave `is_paused`/`sd_paused` set) and
  is ignored. After `run_without_gcode_lock` returns (lock held again), the wait checks once more
  for that transition: a PAUSE macro that held the lock when the last check passed (it yields
  before `PAUSE_BASE` sets `is_paused`) is only visible then.
  The print then ends as `error`, or as `cancelled` when `on_error_gcode` runs `CANCEL_PRINT`
  (the wait still has `current_file` open, so `do_cancel` runs before `note_error`).
  The PAUSE macro's own side effects (Mainsail's PAUSE sets its client `idle_timeout` and stores the
  value for RESUME/CANCEL_PRINT to restore) are undone only if `on_error_gcode` runs the cancel macro
  (mainsail.cfg's `on_error_gcode: CANCEL_PRINT` does); the module does not know them.
  Any aborted SD wait ends the print, so whatever the abort reason (a cancel can overwrite
  `print paused`, and a PAUSE can follow another abort), if a pause is set the wait resets
  `sd_paused` and then runs `CLEAR_PAUSE` (otherwise the pause would stay set for the next print
  and a later `CANCEL_PRINT` would act on the ended file). A failing `CLEAR_PAUSE` is logged, so
  the wait's own error is still the one raised. `CLEAR_PAUSE` runs through the wait's `gcmd.run_script`.
  *(cancel before the wait:)* a cancel during an earlier lock-free step leaves no wait to abort, and the
  SD line goes on. So in the SD line, with `print_stats.state == "cancelled"`, `M141`/`M191` with a goal
  above 0 and `CHAMBER_HEATER_WAIT` raise `<cmd>: print cancelled` before setting or checking the goal
  (a cancel clears the goal, so `CHAMBER_HEATER_WAIT` checks before its "no chamber goal" check).
  Streamed prints have no such marker (known gap, in the README): a later `M191` in the same macro
  heats and waits again.
  *(TURN_OFF_HEATERS:)* the wrapper aborts the waits and clears the goal through `_set_goal(0)` in a
  `finally`, also when the base command raises (a heater in PID calibration; a heater-mode chamber
  then still has its target). If clearing the goal raises too, that is logged, so the base command's error stays the one raised and the controller is still reset.
  If `virtual_sdcard` is configured but cannot be wrapped (no `greenlet`, or no `gcode` attribute), the module logs a warning naming the cause (SD waits then act
  as console waits). Streamed and console waits ignore PAUSE: the host pauses a streamed print after the macro.
  `CHAMBER_HEATER_PAUSE` (the heater's own pause) does not abort the wait.
- `CHAMBER_HEATER_WAIT MINIMUM=<m>` *(added 2026-12-05 after rollout, user decision: restore the early
  start, Orca's `chamber_minimal_temperature`)*: same wait as `M191` without setting the goal; releases at
  Tc ≥ min(m, goal − `wait_tolerance`). Error if the goal is 0 at the call.
  `wait_timeout = 0` means no timeout by the user's explicit choice; `[idle_timeout]` then stays the
  limit, also in an SD print (the README warns that a heat-up longer than it aborts). A goal the cap can't reach ends in the timeout.
- `CHAMBER_HEATER_STATUS`: one-line summary (state, goal, chamber, fin target/temp, P and I terms, cap).
- `SET_CHAMBER_HEATER KP= KI= BIAS= …`: runtime tuning, not persisted (the user edits the config after).
- `CHAMBER_HEATER_PAUSE` / `CHAMBER_HEATER_RESUME`: see Manual pause.
- Status object `chamber_heater`: state (`off|heating|holding|paused|fault`), goal, fin_target,
  cap, integral, p_term, waiting, watchdog info.
- Implement `stats(eventtime)` so Klipper's per-second `Stats` lines in klippy.log carry the module's
  state, fin target, integral and cap; future log replays and tuning depend on this.

### honserus rollout (live config, not in the repo)

- Install the plugin, add Moonraker `[update_manager chamber_heater]`.
- `macros/chamber_heater.cfg` → only the `[chamber_heater]` section with honserus values; delete the
  state macro, loop, `_CHAMBER_HEATUP_WAIT`, `_HEATSOAK_CORE`, Jinja `M141`/`M191`. `HEATSOAK`
  (standalone) calls `M191` directly. Add Mainsail buttons: `gcode_macro CHAMBER_PAUSE` /
  `CHAMBER_RESUME` wrapping the module commands.
- `PRINT_START_SETTINGS`: drop `CHAMBER`/`CHAMBER_MIN` and the related variables.
- `PRINT_START_HEATSOAK`: goal = `printer['heater_generic chamber'].target`. Goal 0 → unchanged
  bed-only branch. Otherwise: bed 110, park, `M106 S255`, `M191 S<goal>`, 5-min soak only if the
  chamber was below goal − wait_tolerance at PRINT_START, then `M190`.
- User changes Orca: machine start G-code gets `M141 S[chamber_temperature]` before `PRINT_START`,
  "activate temperature control" behaviour as in Approaches B.
- Restart Klipper, poll `/printer/info` until ready.
- Verify on the printer: one cold and one preheated ABS print start (overshoot ≤ ~1.5 °C, wait always
  releases);
  `M191` with a 1-min timeout and the chamber cold (clean error); `TURN_OFF_HEATERS` (fins to 0);
  `CHAMBER_PAUSE`, door open mid-print, `CHAMBER_RESUME` (no shutdown).

### Tests (user requirement: robust, extended rather than duplicated)

- pytest, core only; runs with `uv run pytest` on Windows and python3 on the Pi. No CI.
- One fixture/builder for config (defaults in one place; tests override only what they care about), so
  adding an option never breaks existing tests.
- Parametrized tables for controller cases (cold start, near goal, above goal, cap active, goal 0,
  invalid sensor) instead of one function per case.
- A small first-order plant simulation (fins + chamber) to check closed-loop properties: reaches goal,
  overshoot bound, no integral windup, watchdog fires on a dead heater, not on a
  slow-rising heater, manual pause/resume (no watchdog trigger while paused; cleared by a new
  goal).
- Log replays: trimmed `Stats` extracts from honserus klippy.log in `tests/data/` (Dec 4 heat-up and door event
  around t=21148–21550; a steady hold around t=19200–21100; the Dec 3 fin drop around t=6960–7130, cause
  unconfirmed). Assert behaviour (no false watchdog during the heat-up ramp or the hold; the watchdog would catch
  the Dec 4 door fall if it lasted past `watchdog_time`), not internals.
- Assert behaviour and invariants, not exact intermediate numbers, so retuning defaults doesn't break tests.

## Left to the builder

- Exact package/module layout inside `chamber_heater/`, class names, status field names.
- Plant-model constants for the sim (fit loosely to the log data).
- Whether `M191` reports temps via the heaters object's M105 formatter or its own.
- Message wording; README structure.
- Install script details (mirror `~/cpap-flap` / CFlap's approach).
