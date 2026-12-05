# kalico-chamber-heater Implementation Plan

> Note (2026-12-05): integral_band and the [−bias, integral_max] integral clamp were added during execution (user decision); the spec is authoritative where this plan's task text differs.

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** A Kalico plugin `[chamber_heater]` that runs a two-stage chamber controller on the reactor timer, with a real `M191` wait, manual pause/resume and its own heater watchdog.

**Architecture:** Pure-Python core (settings, controller, watchdog, wait condition) that takes numbers plus `eventtime` and returns decisions; a thin Klipper glue module (`chamber_heater/__init__.py`) that parses config, runs the reactor timer, applies decisions and registers G-code. Tests cover the core only: parametrized tables, a closed-loop plant sim and replays of trimmed honserus `Stats` log lines.

**Tech Stack:** Python ≥3.9 (honserus runs 3.13), pytest via `uv run pytest` (Windows) or `python3 -m pytest` (Pi), Kalico `klippy/plugins/` loader, bash `install.sh`.

**Spec:** `docs/superpowers/specs/2026-12-05-chamber-heater-design.md`

## Global Constraints

- No klippy imports anywhere in `chamber_heater/` (the glue only uses objects handed to it). Every module starts with `from __future__ import annotations`; no `match`, no `kw_only` dataclasses.
- No runtime dependencies beyond Kalico. pytest is a dev-only dependency.
- Plugin name and config section: `chamber_heater`. Status object name: `chamber_heater`.
- Core never reads clocks; all timing comes from `eventtime` arguments.
- Defaults (verbatim from spec): `cycle_time 2.0`, `kp 5.0`, `ki 0.015`, `bias 10.0`, `integral_max 40.0`, `integral_band 2.0`, `min_fin_delta 2.0`, `ratio 1.0`, `wait_tolerance 1.0`, `wait_timeout 60` (minutes, 0 = none), `full_power 0.95`, `watchdog_gain 2.0`, `watchdog_time 300`. `fin_heater`, `chamber_sensor`, `body_max`, `max_fin_temp` are required.
- **Added option (deviation, needs user OK):** `watchdog_margin`, default `5.0` (the spec's fixed "target − 5"); honserus sets `15`. Reason in Review Focus #1.
- Tests: one settings builder (`make_settings`), parametrized tables, assert behaviour/invariants not exact intermediate numbers. Never copy-paste a test per case.
- No CI, no test steps beyond what this plan lists (user rule).
- Live printer (honserus) steps run inline with the user, never by a subagent. Read-only inventory before any change; no `.pre-*`/backup copies of config files (klipper-backup tracks them in git).

## Review Focus

1. **Fins plateau below `target − 5` at full power.** honserus fins top out at ~114 °C while `max_fin_temp` is 120. With the spec's fixed 5 °C margin, a late heat-up (chamber rising < ~0.4 °C/min, target still at cap) or an unreachable goal leaves the fins flat at 114 < 115 at full power, and the watchdog shuts Klipper down where the spec expects an `M191` timeout. Fix: `watchdog_margin` option (honserus 15, same as its verify_heater hysteresis). Pinned by Task 5 (unreachable goal → timeout, no shutdown) and Task 6 (Dec 4 heat-up replay with honserus settings).
2. **Chamber sensor goes stale mid-heat** (`get_temp` returns exactly `0.0` once readings are stale; BME280 dropout). Expected: fin target 0, state `fault`, automatic recovery, a running `M191` keeps waiting. Pinned by Task 4 table row + recovery test and Task 3 (`None` temp → WAITING).
3. **Late or stalled reactor timer** (e.g. a long-blocking command delays the cycle by minutes). Expected: the integral grows by at most one bounded step, not `ki·e·(huge dt)`. Decision: `dt = min(eventtime − last_run, 3 × cycle_time)`. Pinned by Task 4.
4. **Bad runtime tuning** (`SET_CHAMBER_HEATER KI=-1`, `KP=nan`, or an unknown/safety key). Expected: rejected with an error naming the option, old settings kept. Safety options (`ratio`, `body_max`, `max_fin_temp`, watchdog_*) are config-only. Pinned by Task 1.
5. **Plain (non-`heater_generic`) chamber sensor + `TURN_OFF_HEATERS` / print cancel.** The spec's "no special handling" only holds for a `heater_generic` goal; with a plain sensor the module goal would survive and re-heat the fins on the next cycle. Decision: the glue wraps `TURN_OFF_HEATERS` (call original, then module goal 0 and `clear_pause()`). Core side pinned by Task 4 (goal 0 → write 0 once, pause cleared); glue side checked in Task 8 Step 3.

## Waves

| Wave | Tasks (parallel, worktrees) | Model |
|---|---|---|
| 1 | T1 | sonnet |
| 2 | T2, T3, T7 | sonnet, haiku, haiku |
| 3 | T4, T6 | sonnet, sonnet |
| 4 | T5, T8 | sonnet, sonnet |
| 5 | T9 | sonnet |
| 6 | T10, T11 (inline with user, serial) | main session |

---

### Task 1: Package scaffold and settings

**Model:** sonnet · **Depends on:** — · **Files:**
- Create: `pyproject.toml`, `.gitignore`, `chamber_heater/__init__.py` (empty placeholder, one docstring line), `chamber_heater/settings.py`, `tests/conftest.py`, `tests/test_settings.py`

**Interfaces:**
- Produces:
  - `class SettingsError(ValueError)`
  - `@dataclass(frozen=True) class Settings` with fields in this order: `body_max: float`, `max_fin_temp: float`, then defaulted `cycle_time=2.0, kp=5.0, ki=0.015, bias=10.0, integral_max=40.0, min_fin_delta=2.0, ratio=1.0, wait_tolerance=1.0, wait_timeout=60.0, full_power=0.95, watchdog_gain=2.0, watchdog_time=300.0, watchdog_margin=5.0`
  - `RUNTIME_TUNABLE: tuple[str, ...] = ("kp", "ki", "bias", "integral_max", "min_fin_delta")`
  - `def validate(s: Settings, fin_heater_max_temp: float) -> None` (raises `SettingsError` whose message starts with the option name)
  - `def tuned(s: Settings, fin_heater_max_temp: float, **changes: float) -> Settings` (rejects keys not in `RUNTIME_TUNABLE`, returns `dataclasses.replace` result after `validate`)
  - `tests/conftest.py`: fixture `make_settings` returning a callable `(**overrides) -> Settings` with base `body_max=120, max_fin_temp=120`; constant `HONSERUS = {"body_max": 120.0, "max_fin_temp": 120.0, "watchdog_margin": 15.0}` and `FIN_MAX_TEMP = 150.0`.

Validation rules (all values must also be finite): `0.5 ≤ cycle_time ≤ 30`; `kp, ki, integral_max, min_fin_delta, wait_tolerance, wait_timeout, watchdog_margin ≥ 0`; `ratio > 0`; `body_max > 0`; `0 < max_fin_temp ≤ fin_heater_max_temp`; `0 < full_power ≤ 1`; `watchdog_gain > 0`; `watchdog_time > 0`. `bias` only finite.

`pyproject.toml`: `[project] name = "kalico-chamber-heater"`, `requires-python = ">=3.9"`, no dependencies; `[dependency-groups] dev = ["pytest>=8"]`; `[tool.pytest.ini_options] testpaths = ["tests"]`, `pythonpath = ["."]`. `.gitignore`: `__pycache__/`, `.venv/`, `.pytest_cache/`, `uv.lock`.

- [ ] **Step 1: Write the failing tests** in `tests/test_settings.py`:
  - `test_defaults_validate(make_settings)`: `validate(make_settings(), FIN_MAX_TEMP)` returns None.
  - `test_invalid_values_rejected` parametrized over `(option, value)`: `("cycle_time", 0.1)`, `("cycle_time", 31)`, `("kp", -1)`, `("ki", float("nan"))`, `("ratio", 0)`, `("max_fin_temp", 151)`, `("max_fin_temp", 0)`, `("full_power", 0)`, `("full_power", 1.01)`, `("watchdog_gain", 0)`, `("watchdog_time", 0)`, `("watchdog_margin", -1)`, `("wait_timeout", -1)`, `("bias", float("inf"))` → `pytest.raises(SettingsError, match=f"^{option}")`.
  - `test_tuned_applies_and_keeps_rest`: `tuned(s, 150, kp=3.0).kp == 3.0` and every other field equal to `s`'s.
  - `test_tuned_rejects_unknown_or_safety_key` parametrized over `"ratio"`, `"max_fin_temp"`, `"watchdog_time"`, `"nope"` → `SettingsError`.
  - `test_tuned_rejects_bad_value`: `tuned(s, 150, ki=-1)` raises; `s` unchanged (frozen).
- [ ] **Step 2: Run** `uv run pytest tests/test_settings.py -q` → FAIL (import error).
- [ ] **Step 3: Implement** `chamber_heater/settings.py` per the interface above.
- [ ] **Step 4: Run** `uv run pytest -q` → all pass.
- [ ] **Step 5: Commit** `feat: settings dataclass, validation and test scaffold`.

---

### Task 2: Heater watchdog

**Model:** sonnet · **Depends on:** T1 · **Files:** Create `chamber_heater/watchdog.py`, `tests/test_watchdog.py`

**Interfaces:**
- Consumes: `Settings` (fields `full_power`, `watchdog_gain`, `watchdog_time`, `watchdog_margin`).
- Produces: `class Watchdog`:
  - `__init__(self, settings: Settings)`; public attribute `settings` (replaceable).
  - `update(self, eventtime: float, fin_temp: float, fin_target: float, fin_power: float) -> str | None` — returns a message (no heater name; the glue prefixes it) when it fires, else None.
  - `reset(self) -> None`
  - `status(self, eventtime: float) -> dict` with keys `armed: bool`, `reference: float | None`, `elapsed: float` (0 when disarmed).

Rule (spec Safety): condition = `fin_power ≥ full_power and fin_temp < fin_target − watchdog_margin`. Condition false → disarm/reset. Condition true and disarmed → arm, `reference = fin_temp`, `armed_at = eventtime`. Armed and `fin_temp ≥ reference + watchdog_gain` → re-arm at current temp/time. Armed and `eventtime − armed_at ≥ watchdog_time` → return message like `"fins rose only %.1f °C in %.0f s at full power (need %.1f); heater or fin thermistor fault"`. Target changes do not reset.

- [ ] **Step 1: Write failing tests.** One helper `run(wd, samples) -> list[tuple[float, str | None]]` feeding `(t, temp, target, power)` tuples; one parametrized table `test_watchdog_scenarios(case)` with columns `name, samples (generator), expect_fire, fire_window`:
  - `dead_heater`: temp 60 flat, target 120, power 1.0, 1 Hz for 400 s → fires, first fire at `t ∈ [300, 302]`.
  - `detached_thermistor`: temp 25 flat, target 100 → fires.
  - `slow_riser`: temp +2.1 °C every 250 s (linear), target 120, 1200 s → never fires.
  - `power_drops`: dead-heater series but power 0.5 at t=200..210 → no fire before t=510.
  - `near_target`: temp 116, target 120 (inside default margin 5) → never fires.
  - `target_changes`: dead-heater series with target alternating 110/120 every 10 s → fires (target change does not reset).
  - `wide_margin`: honserus margin 15, temp 114 flat, target 120 → never fires (Review Focus #1).
  - Plus `test_reset_disarms`: after 299 s of dead-heater samples, `reset()`, continue → no fire until 300 s after the next arming; and `test_status_fields` checks `armed/reference/elapsed`.
- [ ] **Step 2: Run** `uv run pytest tests/test_watchdog.py -q` → FAIL.
- [ ] **Step 3: Implement** `Watchdog`.
- [ ] **Step 4: Run** `uv run pytest -q` → pass.
- [ ] **Step 5: Commit** `feat: fin heater watchdog`.

---

### Task 3: M191 wait condition

**Model:** haiku · **Depends on:** T1 · **Files:** Create `chamber_heater/wait.py`, `tests/test_wait.py`

**Interfaces:**
- Produces: `class WaitOutcome(enum.Enum): WAITING, REACHED, OFF, TIMEOUT` and `class WaitCondition`:
  - `__init__(self, start: float, timeout_min: float, tolerance: float)`
  - `check(self, eventtime: float, goal: float, chamber_temp: float | None) -> WaitOutcome`

Order of checks: `goal ≤ 0` → OFF; `chamber_temp is not None and chamber_temp ≥ goal − tolerance` → REACHED; `timeout_min > 0 and eventtime − start ≥ timeout_min·60` → TIMEOUT; else WAITING. The goal is passed on every check (retargeting during a wait).

- [ ] **Step 1: Write failing test** `test_wait_outcomes`, one parametrized table `(eventtime, goal, temp, timeout_min, expected)` with start 0, tolerance 1.0: `(10, 65, 64.0, 60, REACHED)`, `(10, 65, 63.9, 60, WAITING)`, `(10, 0, 30, 60, OFF)`, `(3600, 65, 50, 60, TIMEOUT)`, `(3599, 65, 50, 60, WAITING)`, `(10**6, 65, 50, 0, WAITING)`, `(10, 65, None, 60, WAITING)`, `(3600, 65, 64.5, 60, REACHED)`, `(10, 70, 66, 60, WAITING)` (retarget upward).
- [ ] **Step 2: Run** `uv run pytest tests/test_wait.py -q` → FAIL.
- [ ] **Step 3: Implement.**
- [ ] **Step 4: Run** `uv run pytest -q` → pass.
- [ ] **Step 5: Commit** `feat: M191 wait condition`.

---

### Task 4: Controller

**Model:** sonnet · **Depends on:** T1, T2 · **Files:** Create `chamber_heater/controller.py`, `tests/test_controller.py`

**Interfaces:**
- Consumes: `Settings`, `Watchdog(settings).update/reset/status`.
- Produces:
  - `@dataclass(frozen=True) class Inputs: eventtime: float; goal: float; chamber_temp: float | None; fin_temp: float; fin_target: float; fin_power: float` (`fin_target` = the fin heater's actual current target; `chamber_temp None` = invalid).
  - `@dataclass(frozen=True) class Decision: state: str; write_target: float | None; target: float; cap: float; p_term: float; integral: float; shutdown: str | None` (`state ∈ {"off","heating","holding","paused","fault"}`; `write_target None` = don't touch the fin heater).
  - `class Controller`: `__init__(self, settings: Settings)`; attributes `settings`, `watchdog: Watchdog`; `set_settings(self, s: Settings) -> None` (also sets `watchdog.settings`); `update(self, inp: Inputs) -> Decision`; `pause(self) -> str`; `resume(self) -> str`; `clear_pause(self) -> None`; property `paused: bool`.

Cycle (spec "Controller cycle", plus decisions marked ★):
1. `goal ≤ 0`: if the module was driving the fins (`_active`), `write_target = 0.0` once, then reset integral, watchdog, pause, `_active = False`. Otherwise `write_target None`. State `off`.
2. ★ Goal differs from the previous cycle's goal → `clear_pause()` (covers Mainsail/SET_HEATER_TEMPERATURE changes).
3. Paused → target 0, integral frozen, watchdog reset, state `paused`. ★ Chamber invalid → same, state `fault`. Both reset the dt baseline and keep `_active = True`.
4. Run: `e = goal − Tc`; `p_term = kp·e`; `raw = goal + bias + p_term + I`; `cap = min(Tc + (body_max − Tc)/ratio, max_fin_temp)`; `target = clamp(raw, 0, cap)`; `target < Tc + min_fin_delta → 0`. Integrate `I += ki·e·dt`, clamp `[0, integral_max]`, skipped when `raw ≥ cap and e > 0` or `target == 0 and e < 0`. ★ `dt = 0` on the first run cycle after off/pause/fault, else `min(eventtime − last_run, 3·cycle_time)`. State `holding` if `Tc ≥ goal − wait_tolerance` else `heating`. `shutdown = watchdog.update(eventtime, fin_temp, fin_target, fin_power)`. `_active = True`.
5. For states other than `off`: `write_target = target` when `|target − inp.fin_target| ≥ 0.1`, else None.

`pause()`: when last goal ≤ 0 → return `"Chamber heater is off; nothing to pause"` and change nothing; else set paused, reset watchdog, return a one-line message telling the user to `CHAMBER_HEATER_RESUME` when the door is closed. `resume()`: clear paused (watchdog re-arms naturally from the current fin temp on the next run cycle), return a message; when not paused, say so.

- [ ] **Step 1: Write failing tests.** A module-level `make_inputs(**overrides)` builder (defaults `eventtime=0, goal=65, chamber_temp=64, fin_temp=70, fin_target=70, fin_power=0.5`). Tests:
  - `test_single_cycle_cases` — one parametrized table `(name, settings_overrides, input_overrides, expect)` where `expect` is a predicate on `Decision`:
    - `cold_start` (Tc 25): `target == cap == 120`, state heating.
    - `near_goal` (Tc 64.5): `Tc + min_fin_delta ≤ target < cap`, state holding.
    - `above_goal` (Tc 70): `target == 0`.
    - `cap_by_ratio` (`ratio=2`, Tc 60): `cap == 90` and `target == 90`.
    - `cap_by_max_fin` (`max_fin_temp=100`, Tc 25): `cap == 100`.
    - `invalid_sensor` (chamber None, fin_target 80): state fault, `write_target == 0`.
    - `idle_hand_set` (goal 0, fresh controller, fin_target 80): state off, `write_target is None`.
    - `small_change` (fin_target within 0.05 of computed target): `write_target is None`.
  - `test_goal_zero_after_active_writes_zero_once`: run cycles, then goal 0 twice → first `write_target == 0`, second `None`, integral 0.
  - `test_hand_set_overwritten_while_active`: active, then input fin_target 40 → `write_target == target`.
  - `test_integral_bounded_and_no_windup_at_cap`: 500 cycles at Tc 25 (cap active) → integral stays 0; 2000 cycles at Tc 64 with `raw < cap` → `0 ≤ integral ≤ integral_max`.
  - `test_late_timer_bounds_integral_step` (Review Focus #3): two run cycles 1000 s apart → integral increase `≤ ki·e·3·cycle_time + 1e-9`.
  - `test_fault_recovers`: fault cycle, then valid reading → state heating/holding, integral unchanged across the fault.
  - `test_pause_resume`: pause → `write_target 0`, state paused for 50 cycles, integral unchanged, `watchdog.status()["armed"] is False` even with dead-heater inputs; resume → next decision state heating/holding, target > 0.
  - `test_pause_cleared_by` parametrized over `goal_change` (65→70), `goal_zero`, `clear_pause_call` → `paused is False` afterwards.
  - `test_pause_when_off_is_noop`: goal 0 cycle, `pause()` message contains "off", `paused is False`.
  - `test_watchdog_shutdown_surfaces`: dead-heater inputs (Tc 30, fin 30 flat, power 1.0, fin_target 120) every 2 s for 320 s → some `Decision.shutdown` is a non-empty string.
  - `test_set_settings_applies_to_watchdog`: `set_settings(...watchdog_margin=15)` → `controller.watchdog.settings.watchdog_margin == 15`.
- [ ] **Step 2: Run** `uv run pytest tests/test_controller.py -q` → FAIL.
- [ ] **Step 3: Implement** `Controller` per the cycle above.
- [ ] **Step 4: Run** `uv run pytest -q` → pass.
- [ ] **Step 5: Commit** `feat: two-stage chamber controller with pause and fault handling`.

---

### Task 5: Plant simulation and closed-loop tests

**Model:** sonnet · **Depends on:** T3, T4 · **Files:** Create `tests/plant.py`, `tests/test_closed_loop.py`

**Interfaces:**
- Consumes: `Controller`, `Inputs`, `Decision`, `WaitCondition`, `WaitOutcome`, `make_settings`, `HONSERUS`.
- Produces (test-only): `@dataclass class Plant` with state `fin_temp, chamber_temp, fin_target`, knobs `heater_ok: bool = True`, `heater_scale: float = 1.0`, `door_open: bool = False`, `bed_on: bool = True`, method `step(self, dt: float) -> float` (advances, returns fin power 0..1); and `def simulate(controller, plant, goal_fn, duration_s, dt=1.0, events=None) -> list[Trace]` where `Trace` holds `t, goal, chamber_temp, fin_temp, fin_target, power, decision`, the controller runs every `cycle_time`, and `events` is a dict `{t: callable(controller, plant)}`.

Plant: two first-order nodes (fins, chamber air) plus room loss and bed heat; the fin heater is a simple proportional loop (`power = clamp((fin_target − fin_temp)·0.2, 0, 1)`, 0 when target 0; `heater_ok False` → heat input 0; `heater_scale` scales heat input). Constants are the builder's, but must hit these anchors (assert them in `test_plant_anchors` so a retuned plant can't drift): (a) full power, chamber held at 60 → fins settle in 110–118 °C; (b) fins held at 72, bed on, room 22 → chamber settles in 63–67 °C; (c) cold start (22 °C) with fins at 120 target reaches 60 °C in 15–45 min. `door_open` multiplies chamber loss by ≥10.

- [ ] **Step 1: Write failing tests** (all parametrized where it says so; goal list `[50, 65]`, start temps `[22, goal − 0.5]`):
  - `test_plant_anchors` (anchors above).
  - `test_reaches_goal_without_overshoot[goal, start]`: honserus settings, 90 min sim → chamber ≥ goal − wait_tolerance at some point and `max(chamber) ≤ goal + 1.5`; no shutdown.
  - `test_integral_stays_in_bounds[goal, start]`: every decision `0 ≤ integral ≤ integral_max`.
  - `test_dead_heater_triggers_shutdown`: `heater_ok=False`, cold start → first shutdown before `watchdog_time + 3·cycle_time`.
  - `test_slow_heater_no_shutdown`: `heater_scale` chosen so fins still rise ≥ `watchdog_gain` per `watchdog_time` → no shutdown in 90 min.
  - `test_unreachable_goal_times_out_not_shutdown` (Review Focus #1): honserus settings, goal 90, `wait_timeout=20`; drive a `WaitCondition` with the trace → outcome TIMEOUT at ~20 min and no `Decision.shutdown` in the whole run.
  - `test_pause_door_resume`: at goal 65 steady, event pause + `door_open=True` for 10 min, then door closed + resume → no shutdown, fin_target 0 throughout the pause, chamber back to ≥ goal − 1 within 30 min.
  - `test_new_goal_clears_pause`: paused, then goal 70 via `goal_fn` → controller no longer paused, fins heat.
- [ ] **Step 2: Run** `uv run pytest tests/test_closed_loop.py -q` → FAIL.
- [ ] **Step 3: Implement** `tests/plant.py`.
- [ ] **Step 4: Run** `uv run pytest -q` → pass. If an overshoot or anchor test fails with spec defaults, **do not loosen the bound or bend the plant to pass**: report the numbers back (controller retune is the user's call).
- [ ] **Step 5: Commit** `test: closed-loop plant simulation`.

---

### Task 6: Log replay tests

**Model:** sonnet · **Depends on:** T2, T7 · **Files:** Create `tests/logreplay.py`, `tests/test_log_replay.py`

**Interfaces:**
- Consumes: `Watchdog`, `HONSERUS`, data files from T7.
- Produces: `@dataclass(frozen=True) class Sample: t: float; fin_target: float; fin_temp: float; fin_power: float; goal: float; chamber_temp: float` and `def parse_stats(path: Path, fin: str = "heater_chamber", chamber: str = "chamber") -> list[Sample]`. Parse with `^Stats (\d+\.\d+):` and `(\w+): target=([\d.]+) temp=([\d.-]+) pwm=([\d.]+)` collected into a dict by name (`\w+` keeps `heater_chamber` and `chamber` apart). Skip lines missing either heater.

- [ ] **Step 1: Write failing tests:**
  - `test_parse_stats`: each data file parses to ≥ 100 samples, `t` strictly increasing.
  - `test_no_false_watchdog` parametrized over `dec04_heatup_door.log` (only samples before the logged shutdown), `dec04_hold.log`, `dec03_fin_drop.log` (cause unconfirmed; segment < `watchdog_time`, kept as a regression input): feed each sample into `Watchdog(make_settings(**HONSERUS))` → never fires.
  - `test_door_fall_caught_if_prolonged`: Dec 4 door segment, then append synthetic samples holding the last fin temp, power 1.0, target 120 at 1 Hz for `watchdog_time + 10` s → fires.
- [ ] **Step 2: Run** `uv run pytest tests/test_log_replay.py -q` → FAIL.
- [ ] **Step 3: Implement** `tests/logreplay.py`.
- [ ] **Step 4: Run** `uv run pytest -q` → pass. If the Dec 4 heat-up fires with honserus settings, stop and report (Review Focus #1 is then not solved by the margin).
- [ ] **Step 5: Commit** `test: replay honserus klippy.log Stats extracts`.

---

### Task 7: Fetch and trim honserus log extracts

**Model:** haiku · **Depends on:** — · **Files:** Create `tests/data/dec04_heatup_door.log`, `tests/data/dec04_hold.log`, `tests/data/dec03_fin_drop.log`, `tests/data/README.md`

Read-only on the printer (`ssh pi@honserus.home.beattune.de`). Do not run any G-code or restart anything.

- [ ] **Step 1: Find the source files.** `ls ~/printer_data/logs/klippy.log*`; identify the Dec 4 session by `grep -l "not heating at expected rate"` plus `grep -n "^Start printer at"` dates, and the Dec 3 session by its `Start printer at` date containing `Stats 69[6-9]`/`70`/`71` lines. If several files match or none does, stop and report what you found.
- [ ] **Step 2: Extract and trim.** For each window — Dec 4 `21118–21580` (includes the shutdown line), Dec 4 `19200–21100`, Dec 3 `6930–7160` — keep only `Stats` lines in range and reduce each to `Stats <t>: heater_chamber: target=… temp=… pwm=… chamber: target=… temp=… pwm=…` (same field text as the original; drop everything else, e.g. with `sed -E`/`awk` on the Pi, then `scp` the results). Each file must stay < 200 KB.
- [ ] **Step 3: Verify:** every line matches `^Stats [0-9.]+: heater_chamber: target=[0-9]+ temp=[0-9.]+ pwm=[0-9.]+ chamber: target=[0-9]+ temp=[0-9.]+ pwm=[0-9.]+$` (`grep -cvE` prints 0), and report first/last `t` and line count per file.
- [ ] **Step 4: Write `tests/data/README.md`:** source file name, date, `t` window and what each extract shows (one line each, from the spec's Tests section).
- [ ] **Step 5: Commit** `test: add trimmed honserus Stats extracts`.

---

### Task 8: Klipper glue

**Model:** sonnet · **Depends on:** T1–T4 · **Files:** Modify `chamber_heater/__init__.py` (replace placeholder)

**Interfaces:**
- Consumes: `Settings`, `validate`, `tuned`, `RUNTIME_TUNABLE`, `SettingsError`, `Controller`, `Inputs`, `Decision`, `WaitCondition`, `WaitOutcome` (relative imports `from .settings import …`).
- Produces: `def load_config(config) -> ChamberHeater`; `class ChamberHeater` with `get_status(self, eventtime) -> dict` and `stats(self, eventtime) -> tuple[bool, str]`.

Decisions for the glue (the rest is idiomatic Klipper plugin code):
- Config: `fin_heater`, `chamber_sensor` via `config.get`; every `Settings` field via `config.getfloat(name, default)` (required ones without default). Validation happens at `klippy:connect` once the fin heater's `max_temp` is known; `SettingsError` → `config.error`.
- Objects at connect: `pheaters = printer.load_object(config, "heaters")` (in `__init__`), fin heater via `pheaters.lookup_heater(fin_heater)`, chamber via `printer.lookup_object(chamber_sensor)`. Heater mode = chamber object has `set_temp` (a `heater_generic`); goal = its `get_temp()[1]`; otherwise goal lives in `self._goal`.
- Readings: `fin_temp, fin_target = fin.get_temp(eventtime)`; `fin_power = fin.get_status(eventtime)["power"]`; chamber temp → `None` when not finite or `≤ 0.0` (stale readings return exactly 0.0).
- Timer: registered on `klippy:ready` at `reactor.NOW`, returns `eventtime + cycle_time`; `klippy:shutdown` sets a flag and the timer returns `reactor.NEVER`. Writes use `fin.set_temp(value)` directly (not `pheaters.set_temperature`, which touches the toolhead lookahead from a timer). `Decision.shutdown` → `printer.invoke_shutdown(f"chamber_heater: heater '{fin_heater}': {msg}")`, return NEVER. Any exception in the cycle → `logging.exception`, `invoke_shutdown("chamber_heater internal error: …")`, return NEVER. After pause/resume/M141/M191/TURN_OFF_HEATERS, kick the timer with `reactor.update_timer(timer, reactor.NOW)`.
- `M141 S<t>` (`minval=0`, S required): heater mode → `chamber.set_temp(S)` (Klipper's range check raises), else `self._goal = S`; `controller.clear_pause()`.
- `M191 S<t>`: as M141; `S == 0` returns. Skip waiting when `printer.get_start_args().get("debugoutput") is not None`. Else `WaitCondition(now, settings.wait_timeout, settings.wait_tolerance)`, `self._waiting = True`, `gcmd.wait_while(check)` where `check` reports `pheaters._get_temp(eventtime)` via `gcode.respond_raw` (same line format as `TEMPERATURE_WAIT`) and stores the outcome; `finally: self._waiting = False`. After the wait, TIMEOUT → `gcmd.error("M191: chamber did not reach %.1f °C within %.0f min")`; the goal is left as is.
- `TURN_OFF_HEATERS` (Review Focus #5): in `__init__` after loading heaters, `prev = gcode.register_command("TURN_OFF_HEATERS", None)` and re-register a wrapper (same help text) that calls `prev(gcmd)`, then sets `self._goal = 0`, `controller.clear_pause()`, kicks the timer.
- `SET_CHAMBER_HEATER` with optional `KP KI BIAS INTEGRAL_MAX MIN_FIN_DELTA` (`gcmd.get_float(name, None)`) → `tuned(...)`, `SettingsError` → `gcmd.error`; reply with the active values (no params = just reply).
- `CHAMBER_HEATER_STATUS`: one `respond_info` line `state goal chamber fin_target/fin_temp p_term integral cap`.
- `CHAMBER_HEATER_PAUSE` / `CHAMBER_HEATER_RESUME`: `respond_info(controller.pause()/resume())`, kick timer.
- `get_status` keys: `state, goal, fin_target, cap, integral, p_term, waiting, watchdog_armed, watchdog_elapsed` (before the first cycle: `state "off"`, zeros, False).
- `stats`: `(state != "off", "chamber_heater: state=%s goal=%.1f fin_target=%.1f integral=%.2f cap=%.1f" % …)`.

- [ ] **Step 1: Implement** `chamber_heater/__init__.py`.
- [ ] **Step 2: Verify import and compile without klippy:** `uv run python -c "import chamber_heater, chamber_heater.controller; print('ok')"` → `ok`; `uv run python -m compileall -q chamber_heater` → no output; `uv run pytest -q` → pass.
- [ ] **Step 3: Self-check against Review Focus #2 and #5** by reading the code: stale reading → `None`; `TURN_OFF_HEATERS` wrapper calls the original first. Note any deviation in the commit body.
- [ ] **Step 4: Commit** `feat: Kalico glue, G-code commands and status`.

---

### Task 9: install.sh, example config, README

**Model:** sonnet · **Depends on:** T8 · **Files:** Create `install.sh`, `examples/chamber_heater.cfg`, `README.md`

- [ ] **Step 1: `install.sh`** (`#!/usr/bin/env bash`, `set -euo pipefail`, idempotent): optional arg `KLIPPER_DIR` (default `~/klipper`); fail with a clear message if `$KLIPPER_DIR/klippy/plugins` is missing ("Kalico required"); `ln -sfn "$REPO_DIR/chamber_heater" "$KLIPPER_DIR/klippy/plugins/chamber_heater"`; append `klippy/plugins/chamber_heater` to `$KLIPPER_DIR/.git/info/exclude` only if absent; print the Moonraker snippet and "restart Klipper". Verify: `bash -n install.sh` → no output; run it twice against a temp dir with `klippy/plugins` and `.git/info/` → one symlink, exclude line present once.
- [ ] **Step 2: `examples/chamber_heater.cfg`:** a commented `[chamber_heater]` section listing every option with its default (required ones with honserus values as examples, `watchdog_margin` with the "set so `max_fin_temp − margin` is below your fins' full-power plateau" note), plus the `gcode_macro CHAMBER_PAUSE` / `CHAMBER_RESUME` wrappers and the Orca start G-code line `M141 S[chamber_temperature]` before `PRINT_START`.
- [ ] **Step 3: `README.md`** for strangers: what it does and why (reactor timer vs `delayed_gcode`), requirements (Kalico, a fin heater + air sensor), install (clone, `install.sh`, Moonraker `[update_manager chamber_heater]` with `type: git_repo`, `path: ~/kalico-chamber-heater`, `origin: https://github.com/beattune-core/kalico-chamber-heater.git`, `primary_branch: main`, `managed_services: klipper`), config reference table (all options incl. `watchdog_margin`), G-code reference, slicer setup, safety (own watchdog and why verify_heater can't watch a moving target; keep verify_heater as backstop; `ratio < 1` only with real trip data; goal > 0 means the module owns the fin heater, set goal 0 to drive it by hand; `wait_timeout = 0` + a forgotten pause waits until cancelled), tuning with `SET_CHAMBER_HEATER` then edit config, running tests (`uv run pytest`).
- [ ] **Step 4: Commit** `docs: README, example config and installer`.

---

### Task 10: honserus rollout (inline with user)

**Model:** main session, with the user · **Depends on:** T1–T9 merged to the feature branch

Live printer. Read-only inventory first, present the change list, then apply. The user owns all restarts beyond the one Klipper restart they approve.

- [ ] **Step 1: Inventory (read-only):** current `macros/chamber_heater.cfg`, `PRINT_START_SETTINGS`, `PRINT_START_HEATSOAK`, `HEATSOAK`, every file defining `M141`/`M191`/`_CHAMBER_*`; `ls ~/klipper/klippy/plugins`; Kalico branch and `~/klippy-env/bin/python --version`.
- [ ] **Step 2: Install:** clone the repo (feature branch) to `~/kalico-chamber-heater`, run `install.sh`, add `[update_manager chamber_heater]` to `moonraker.conf`.
- [ ] **Step 3: Config edits** (spec "honserus rollout"): `macros/chamber_heater.cfg` → only `[chamber_heater]` with honserus values (`fin_heater: heater_chamber`, `chamber_sensor: heater_generic chamber`, `body_max: 120`, `max_fin_temp: 120`, `watchdog_margin: 15`) plus `CHAMBER_PAUSE`/`CHAMBER_RESUME` wrappers; delete the old state macro, loop, `_CHAMBER_HEATUP_WAIT`, `_HEATSOAK_CORE`, Jinja `M141`/`M191` (they would clash with the plugin's commands). `HEATSOAK` calls `M191`. `PRINT_START_SETTINGS` drops `CHAMBER`/`CHAMBER_MIN`. `PRINT_START_HEATSOAK`: goal `printer['heater_generic chamber'].target`; goal 0 → unchanged bed-only branch; else bed 110, park, `M106 S255`, `M191 S<goal>`, 5-min soak only if the chamber was below `goal − 1.0` at PRINT_START, then `M190`.
- [ ] **Step 4: Restart Klipper** (user approves), poll `curl -s localhost:7125/printer/info` until `state: ready`; `CHAMBER_HEATER_STATUS` → `state=off`.
- [ ] **Step 5: User changes Orca** start G-code: `M141 S[chamber_temperature]` before `PRINT_START`.

### Task 11: Printer verification (inline with user)

**Depends on:** T10 · Spec "Verify on the printer". Record each result in the PR description.

- [ ] Cold ABS print start: overshoot ≤ ~1.5 °C over goal, `M191` releases.
- [ ] Preheated ABS print start: same bounds; no soak.
- [ ] `M191` timeout: temporarily `wait_timeout: 1` in config + Klipper restart, chamber cold, `M191 S65` → clean G-code error after ~1 min, goal still 65; restore `60` and restart.
- [ ] `TURN_OFF_HEATERS` while heating → fins 0 and stay 0 (status `off`).
- [ ] Mid-print `CHAMBER_PAUSE`, door open ~2 min, close, `CHAMBER_RESUME` → no shutdown, chamber recovers.
- [ ] klippy.log `Stats` lines contain `chamber_heater: state=…`.
- [ ] Then: finishing-a-development-branch (PR), report models used and any expensive fix rounds.
