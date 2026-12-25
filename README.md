# kalico-chamber-heater

A [Kalico](https://github.com/KalicoCrew/kalico) plugin that holds a 3D printer's chamber at a goal temperature with a heater element in the airflow ("fin heater") and an air temperature sensor.

It adds `M141` (set chamber temperature), `M191` (set and wait), `CHAMBER_HEATER_WAIT` (wait for a minimum chamber temperature, for an early print start), a manual pause for opening the door, and its own heater watchdog.

## What it does and why

The controller is a two-stage loop. An outer PI controller looks at the chamber air error and decides a target temperature for the fins. Klipper's normal heater PID then holds the fins at that target.

It runs on Klipper's reactor timer, not in a `delayed_gcode` loop. A `delayed_gcode` loop shares the G-code queue, so it stops running during `TEMPERATURE_WAIT`, `M190`/`M109`, `G4` and long macros such as a print-start routine. With a macro loop the fin target stays frozen at its last value through all of those, which causes chamber overshoot at print start. The reactor timer keeps running during G-code waits, so control continues while `M191` waits.

Other behaviour:

- `M191` is a real wait: heating continues, print cancel or `TURN_OFF_HEATERS` ends it (and skips the rest of `PRINT_START`), and it has a configurable timeout.
- Early print start: `CHAMBER_HEATER_WAIT MINIMUM=<t>` releases the print once the chamber reaches a minimum temperature (Orca's "Minimal" chamber temperature) while the chamber keeps heating to the goal. Unlike a macro loop, control keeps running through the rest of the print start, so starting early doesn't cause overshoot. See [Slicer setup](#slicer-setup).
- The fin target is capped by a simple thermal-switch model, so the element never targets a temperature that could trip its protection.
- The module ships its own watchdog for a dead heater or detached fin thermistor (see Safety).

## Requirements

- Kalico (the module uses `klippy/plugins/`; stock Klipper has no plugin loader).
- A heater for the fins that Klipper controls (for example a `[heater_generic]`), with a thermistor that reads the fin temperature.
- A chamber air sensor. If it is a `[heater_generic]` (a "fake" heater around a sensor), its target becomes the chamber goal, so Mainsail's chamber field and `SET_HEATER_TEMPERATURE` work. A plain sensor also works; the goal then lives inside the module and is lost on restart.
- Python 3 and `uv` only if you want to run the tests.

## Install

```bash
git clone https://github.com/beattune-core/kalico-chamber-heater.git ~/kalico-chamber-heater
cd ~/kalico-chamber-heater
./install.sh            # or ./install.sh /path/to/kalico if it is not ~/klipper
```

`install.sh` is safe to run again. It symlinks `chamber_heater/` into `<kalico>/klippy/plugins/` and adds that path to the checkout's `.git/info/exclude` so it does not show up as untracked. It stops with an error if `klippy/plugins` does not exist (Kalico required).

Add a `[chamber_heater]` section to your printer config (see `examples/chamber_heater.cfg`) and restart Klipper.

To let Moonraker update the plugin, add this to `moonraker.conf`:

```ini
[update_manager chamber_heater]
type: git_repo
path: ~/kalico-chamber-heater
origin: https://github.com/beattune-core/kalico-chamber-heater.git
primary_branch: main
managed_services: klipper
```

## Configuration

Section `[chamber_heater]`. All values are numbers except the two object names. Invalid values are rejected when Klipper starts, and the error names the option.

| Option | Default | Meaning |
|---|---|---|
| `fin_heater` | required | Name of the heater the module drives, for example `heater_chamber`. |
| `chamber_sensor` | required | Chamber air sensor object, for example `heater_generic chamber`. If it is a heater, its target is the goal. |
| `body_max` | required | Highest safe temperature of the heater body, deg C (> 0). Used in the cap below. |
| `max_fin_temp` | required | Absolute fin target ceiling, deg C. Must be > 0 and <= the fin heater's `max_temp`. |
| `cycle_time` | 2.0 | Controller period in seconds, 0.5 to 30. |
| `kp` | 5.0 | Deg C of fin target per deg C of chamber error. |
| `ki` | 0.015 | Deg C of fin target per deg C * second of error. |
| `bias` | 10.0 | Fin target offset above the goal, deg C. |
| `integral_max` | 40.0 | Upper clamp of the integral term, deg C. |
| `integral_band` | 2.0 | The integral only accumulates while the chamber is within this many deg C of the goal (`abs(goal - chamber) <= integral_band`). 0 disables the integral. The integral is clamped to `[-bias, integral_max]`. |
| `min_fin_delta` | 2.0 | If the computed fin target is below chamber + this, the target is set to 0 (no point heating fins that cannot warm the air). |
| `ratio` | 1.0 | Thermal-switch model factor, > 0. See the cap formula and Safety. |
| `wait_tolerance` | 1.0 | `M191` releases when chamber >= goal - this, deg C. |
| `wait_timeout` | 60 | `M191` timeout in minutes. 0 means no timeout; `[idle_timeout]` then always applies, also in an SD print (see Safety). |
| `full_power` | 0.95 | Fin heater power (0 to 1] at or above which the watchdog counts "full power". It is a fraction of the fin heater's `max_power`, not of 1.0. |
| `watchdog_gain` | 2.0 | At full power the fins must rise this many deg C ... |
| `watchdog_time` | 300 | ... within this many seconds, or Klipper shuts down. |
| `watchdog_margin` | 5.0 | The watchdog is only armed while fin temp < fin target - margin. Set it so that `max_fin_temp - margin` is below the full-power plateau of your fins. |

Control law, once per `cycle_time`, with error `e = goal - chamber`:

```
raw    = goal + bias + kp * e + integral
cap    = min(chamber + (body_max - chamber) / ratio, max_fin_temp)
target = clamp(raw, 0, cap)          # 0 if target < chamber + min_fin_delta,
                                     # else rounded to whole deg C (never above cap)
```

Rounding stays within `ceil(chamber + min_fin_delta)` and `floor(cap)`, so it never drops the target below the on threshold or lifts it above the cap. If no whole degree fits in that range, the unrounded target is used. The last whole-degree target the module chose is kept while it stays in that range and the unrounded value is less than 0.75 degC away from it, so sensor noise does not flip it every cycle. Both limits follow the chamber reading, so a step away from a kept target only goes to a degree at least 0.25 degC inside them (a cap set by `max_fin_temp`, or with `ratio` 1, is fixed and used as is); if no such degree lies on the way, the target stays where it is. A kept target that a limit has pushed out of range moves to the nearest whole degree inside it, with no margin. The kept target survives a switch-off at the threshold, so noise on a limit causes at most one step, not a flip every cycle.

The integral gathers `ki * e * dt` only inside `integral_band`, and not while that would push further into a clamp (target held by the cap with `e > 0`, or target at 0 with `e < 0`). A stalled or late timer can add at most one bounded step.

`kp`, `ki`, `bias`, `integral_max`, `integral_band` and `min_fin_delta` can be tuned at runtime. Everything else, including every safety option, is config only.

## G-code reference

| Command | Parameters | Effect |
|---|---|---|
| `M141` | `S<temp>` | Set the chamber goal and return. `S0` turns the module off. Clears a manual pause. |
| `M191` | `S<temp>` | Set the goal and wait until chamber >= goal - `wait_tolerance`. `S0` behaves like `M141 S0` (no wait). Prints temperatures while waiting. The wait runs without the G-code lock, so `CHAMBER_HEATER_PAUSE`, `M141`, `SET_HEATER_TEMPERATURE`, `TURN_OFF_HEATERS` and `CANCEL_PRINT` work during `M191`, and so do other console commands. A goal change during the wait (`M141`) re-targets it; `M141 S0` ends it and the calling macro continues. A print cancel or `TURN_OFF_HEATERS` during the wait ends it with an error (`M191: print cancelled, wait aborted` or `M191: heaters turned off, wait aborted`), so the rest of the calling macro (e.g. `PRINT_START`) does not run. Cancel is detected for SD prints cancelled through `CANCEL_PRINT` (Kalico's `CANCEL_PRINT`, or a macro that calls the renamed base command) and, through `TURN_OFF_HEATERS`, for any print whose cancel macro calls it (Mainsail and Fluidd macros do). Not detected: a streamed print cancelled by a macro without `TURN_OFF_HEATERS`, and a cancel macro that relies only on `SDCARD_RESET_FILE` (Kalico rejects that command while an SD print sits in `M191`). During an SD print the error also runs the `[virtual_sdcard]` `on_error_gcode` (default: `TURN_OFF_HEATERS`), as any G-code error in a print does, so after a cancel it runs once more after your cancel macro, and `print_stats` also sends its `error_printing` event (the print state stays `cancelled`); see Safety. During an SD print the wait keeps pushing back the printer's `[idle_timeout]` timer (the wait doesn't hold the G-code lock, so idle_timeout would otherwise turn the heaters off during a long heat-up), except with `wait_timeout: 0`, so idle_timeout fires at the earliest one normal window after the wait ends. This module never changes its configured value (your `PAUSE` macro may, see Safety). Console waits and streamed prints keep idle_timeout as their limit (see Safety). A `PAUSE` during the wait of an SD print, or one that came earlier in the same macro line, aborts it with `M191: print paused, wait aborted` and ends the print (see Safety); in a streamed print the pause takes effect after the calling macro, as usual. A pause left set from an earlier print (for example after `SDCARD_RESET_FILE` during a pause) does not count. After a cancel, `M141`/`M191` with a goal above 0 and `CHAMBER_HEATER_WAIT` later in the same SD line fail with `<cmd>: print cancelled` instead of heating again. A streamed print has no such check: if it is cancelled while `PRINT_START` sits in an earlier step (not one of this module's waits), a later `M191` in the same macro sets the goal again and waits (up to `wait_timeout`), and the rest of the macro runs. Running `TURN_OFF_HEATERS` once that wait starts ends it and the rest of the macro. On timeout it raises `M191: chamber did not reach <t> °C within <n> min` and stops the print. |
| `CHAMBER_HEATER_WAIT` | `MINIMUM=<temp>` | Wait like `M191` but release at min(`MINIMUM`, goal - `wait_tolerance`), and leave the goal unchanged: for an early print start while the chamber keeps heating to the goal (Orca's "Minimal" chamber temperature). Errors if no goal is set. Same timeout, cancel, pause and unlocked-wait behaviour as `M191`. |
| `SET_CHAMBER_HEATER` | `KP=` `KI=` `BIAS=` `INTEGRAL_MAX=` `INTEGRAL_BAND=` `MIN_FIN_DELTA=` | Change tuning at runtime (not saved). With no parameters it prints the current values. Unknown options, config-only (safety) options and bad values are rejected with an error naming the option, and the old values stay. |
| `CHAMBER_HEATER_STATUS` | none | One line: state, goal, chamber temp, `fin_target`, `fin_temp`, P term, integral, cap. |
| `CHAMBER_HEATER_PAUSE` | none | Fin target to 0, integral frozen, watchdog disarmed. Stays paused until resumed. |
| `CHAMBER_HEATER_RESUME` | none | Back to normal control; the watchdog re-arms from the current fin temperature. |

`TURN_OFF_HEATERS` is extended: after the normal behaviour the module goal is set to 0 and any pause is cleared. Cancelling an SD print does the same, even when the cancel macro does not call `TURN_OFF_HEATERS`.

A new goal via `M141`/`M191` also clears a pause, so a print never starts silently paused. The `M191` timeout keeps counting while paused.

The `chamber_heater` status object (for Mainsail/macros, `printer.chamber_heater`) has: `state` (`off`, `heating`, `holding`, `paused`, `fault`), `goal`, `fin_target`, `cap`, `integral`, `p_term`, `waiting`, `watchdog_armed`, `watchdog_elapsed`. Klipper's per-second `Stats` lines in `klippy.log` also carry the state, fin target, integral and cap.

`state` is `fault` when the chamber sensor reads invalid or stale; the fin target is 0 then, and control recovers by itself when readings return.

## Slicer setup

Orca Slicer writes an `M191` at the top of the file when you enable chamber temperature control, before your start G-code runs, so the chamber would heat with the bed cold. Instead, put this in Machine start G-code, before your print-start macro:

```gcode
{if activate_chamber_temp_control[0]}
M141 S[chamber_temperature]
{endif}
PRINT_START ...
```

Orca then emits no `M191` of its own. The `{if}` keeps the filament's "Activate temperature control" checkbox working: unticked, no `M141` is sent, so the chamber is left as it is (a running preheat keeps going) and Orca adds nothing either, as it only writes its own `M191` when the box is ticked. Unticking it in the filament profile without saving is a quick way to skip the chamber for calibration prints. In your print-start macro call `M191 S<goal>` where you want to wait, for example after the bed is heating and the toolhead is parked. If the chamber sensor is a `heater_generic`, the macro can read the goal from `printer["heater_generic chamber"].target`.

### Early start at a minimal chamber temperature

To start printing before the chamber reaches the goal, set the filament's "Minimal" chamber temperature in Orca (next to the chamber Target). Orca emits no command for it, so pass it to your print-start macro:

```gcode
{if activate_chamber_temp_control[0]}
M141 S[chamber_temperature]
{endif}
PRINT_START ... CHAMBER_MIN={if activate_chamber_temp_control[0]}[chamber_minimal_temperature]{else}0{endif}
```

With the checkbox unticked, `CHAMBER_MIN` is 0, so the macro below does not wait.

In the macro, wait with `CHAMBER_HEATER_WAIT` instead of `M191`. It leaves the goal unchanged, and the chamber keeps heating to the goal during the rest of the print start:

```jinja
{% set goal = printer["heater_generic chamber"].target | float %}
{% set min_chamber = params.CHAMBER_MIN | default(0) | float %}
{% if goal > 0 %}
  # 0/unset or a value at/above the goal: wait for the goal, like M191
  CHAMBER_HEATER_WAIT MINIMUM={min_chamber if 0 < min_chamber < goal else goal}
{% endif %}
```

For a door button, add macros that wrap the pause commands (see `examples/chamber_heater.cfg`):

```gcode
[gcode_macro CHAMBER_PAUSE]
gcode:
    CHAMBER_HEATER_PAUSE

[gcode_macro CHAMBER_RESUME]
gcode:
    CHAMBER_HEATER_RESUME
```

## Safety

- **Own watchdog.** Klipper's `verify_heater` cannot watch a heater whose target keeps moving: while the heater is far below target, every target change puts it back into the lenient "approaching" check. This module checks the fin heater itself. While the heater is at `full_power` or more and the fins are more than `watchdog_margin` below target, the fins must rise `watchdog_gain` deg C within `watchdog_time` seconds. If not, it calls a Klipper shutdown with a message naming the heater. A slow steady rise passes (each rise of `watchdog_gain` restarts the window). A detached fin thermistor reads low and cannot rise, so it is caught too. The watchdog is not armed while paused.
- **Keep `verify_heater` on the fin heater** as a backstop. The module's own hard over-temperature protection is the cap plus the heater's `max_temp`.
- **Thermal-switch cap.** The fin target never exceeds `chamber + (body_max - chamber) / ratio`. Leave `ratio` at 1.0. Only go below 1 with real data showing at what temperature your heater's protection trips; it is a model, not a free knob.
- **Choose `watchdog_margin` for your hardware.** If your fins plateau below `max_fin_temp - 5` at full power, a slow heat-up with the target at the cap, or a goal the heater cannot reach, would trigger the watchdog instead of an `M191` timeout. Set `watchdog_margin` so that `max_fin_temp - watchdog_margin` is below your plateau.
- **The module owns the fin heater while the goal is above 0.** Any fin target you set by hand is overwritten on the next cycle. Set the goal to 0 (`M141 S0`) to drive the fin heater yourself; while the goal is 0 the module does not touch it. During a running `M191`/`CHAMBER_HEATER_WAIT` this ends the wait and the print continues.
- **Before `PID_CALIBRATE` on the fin heater**, set the chamber goal to 0 (`M141 S0`). The module owns the fin heater while the goal is above 0 and would overwrite the calibration target.
- **Door open.** Opening the door lets fans pull room air through the fins and the fin temperature drops quickly while the controller is at full power. Run `CHAMBER_HEATER_PAUSE` before opening it and `CHAMBER_HEATER_RESUME` after closing it. There is no automatic door detection. If you forget, the watchdog shuts Klipper down after about `watchdog_time` seconds.
- **`wait_timeout: 0` has no wait limit.** With no timeout, an `M191` that is waiting while the heater is paused (or the goal is unreachable) waits until you cancel the print or `[idle_timeout]` turns the heaters off, which aborts the wait. With `wait_timeout: 0` the wait does not hold `[idle_timeout]`, so a heat-up longer than the idle `timeout` also aborts.
- **`[idle_timeout]` during a wait.** During an SD print (with `wait_timeout` above 0) the wait keeps `[idle_timeout]` from firing, so only `wait_timeout` limits a long heat-up. A wait typed in the console or sent by a streamed print keeps `[idle_timeout]` as its safety limit, because nobody may be watching the heaters. If the chamber needs longer than the idle `timeout` (default 600 s, often shorter than a chamber heat-up), the heaters turn off, the wait aborts with `heaters turned off, wait aborted`, and the print stops. For streamed prints, set the idle `timeout` above your longest chamber heat-up, or print from the SD card (virtual SD, as Mainsail and Fluidd do).
- **`PAUSE` during a wait ends the print.** Kalico cannot pause an SD print in the middle of a macro. The pause macro parks the head at once, but the print only pauses after `PRINT_START` finishes, and `RESUME` fails until then. So in an SD print a `PAUSE` during the wait aborts it with `M191: print paused, wait aborted`, the pause is cleared, and the print ends. It ends as `error`, unless your `on_error_gcode` runs `CANCEL_PRINT` (as `mainsail.cfg` does): then it ends as `cancelled`, the abort message is not in the print history, and because the pause is already cleared, `CANCEL_PRINT` acts as for a running print (with `park_at_cancel` it parks once more). A streamed print pauses on the host side after the calling macro, as before. Neither `RESUME` nor `CANCEL_PRINT` runs, so whatever your `PAUSE` macro changed stays until one of them runs: Mainsail's `PAUSE` sets its client `idle_timeout` (if configured) and only `RESUME`/`CANCEL_PRINT` restore the old one. Mainsail's `mainsail.cfg` sets `on_error_gcode: CANCEL_PRINT`, which does this; with another `on_error_gcode` (see the next point), run `CANCEL_PRINT` once after such an abort, or restore the timeout with `SET_IDLE_TIMEOUT`. To keep the print going, run `CHAMBER_HEATER_PAUSE` instead: it pauses only the chamber heater, and the wait keeps going.
- **`on_error_gcode` runs when a wait aborts.** The wait has to raise a G-code error to stop the rest of `PRINT_START` (Kalico has no other way to stop a running macro), and during an SD print `virtual_sdcard` answers any error with `on_error_gcode`. After a cancel during a wait it therefore runs once more, after your cancel macro.
  - Kalico's default (`TURN_OFF_HEATERS`) is harmless.
  - Mainsail's `mainsail.cfg` sets `on_error_gcode: CANCEL_PRINT`. That works with this module: it undoes what your `PAUSE` macro changed (see above), and after a cancel the second run only repeats its retract, heaters-off and park steps. As with any print error under this setting, a real error (an `M191` timeout, for example) then ends the print as `cancelled`, and its message is lost from the print history.
  - To keep error messages, use your own cleanup instead of `CANCEL_PRINT`, skip it when the print was already cancelled, and keep `TURN_OFF_HEATERS` outside the check. After a `PAUSE` abort, then run `CANCEL_PRINT` once yourself (see above).
  ```ini
  [virtual_sdcard]
  on_error_gcode:
    TURN_OFF_HEATERS
    {% if printer.print_stats.state != "cancelled" %}
      _PARK_AFTER_ERROR  ; your own cleanup macro
    {% endif %}
  ```
- On Klipper shutdown the module stops and does not fight Klipper turning the heaters off.

## Tuning

Start from the defaults. Change values live and watch `CHAMBER_HEATER_STATUS` and the temperature graph:

```gcode
SET_CHAMBER_HEATER KP=6 KI=0.02
SET_CHAMBER_HEATER INTEGRAL_BAND=3
SET_CHAMBER_HEATER            ; print current values
```

Runtime changes are not saved. When you are happy, copy the values into `[chamber_heater]` and restart.

- `bias` and `kp` set how hard the fins are driven for a given error; `ki` removes the remaining steady offset.
- `integral_band` prevents integral windup during a cold heat-up: the integral stays at its value while the chamber is far from the goal and only starts accumulating near it. Its range goes negative (down to `-bias`) so the integral can cancel `bias` and remove a steady offset above the goal. Set it to 0 to run as a pure P controller with bias.
- If the chamber rings around the goal, lower `kp` or `ki`. If it sits below the goal, raise `bias` or `ki`.

## Tests

```bash
uv run pytest
```

The tests cover the control logic with a simple plant simulation and replays of real log data. They need no Klipper.
