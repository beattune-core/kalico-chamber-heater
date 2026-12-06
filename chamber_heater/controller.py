from __future__ import annotations

import math
from dataclasses import dataclass

from .settings import Settings
from .watchdog import Watchdog

WRITE_EPSILON = 0.1
# A whole-degree fin target only moves once the unrounded target is this far
# from it, so sensor noise around an x.5 boundary does not flip it every cycle.
ROUND_HYSTERESIS = 0.75
# A whole-degree target only steps to a degree at least this far inside a limit
# that follows the chamber reading (on threshold, moving cap), so noise on the
# limit around a whole degree does not flip it every cycle.
STEP_MARGIN = 0.25


def _round_half_up(value: float) -> float:
    whole = math.floor(value)
    return float(whole + (value - whole >= 0.5))


@dataclass(frozen=True)
class Inputs:
    eventtime: float
    goal: float
    chamber_temp: float | None  # None = invalid reading
    fin_temp: float
    fin_target: float  # the fin heater's actual current target
    fin_power: float


@dataclass(frozen=True)
class Decision:
    state: str  # off | heating | holding | paused | fault
    write_target: float | None  # None = leave the fin heater alone
    target: float
    cap: float
    p_term: float
    integral: float
    shutdown: str | None


class Controller:
    """Two-stage chamber controller: chamber goal in, fin heater target out."""

    def __init__(self, settings: Settings):
        self.settings = settings
        self.watchdog = Watchdog(settings)
        self._integral = 0.0
        self._paused = False
        self._active = False  # module has been driving the fin heater
        self._last_goal: float | None = None
        self._last_run: float | None = None  # None = next run cycle has dt 0
        self._whole = 0.0  # last whole-degree fin target chosen; 0 = none

    @property
    def paused(self) -> bool:
        return self._paused

    def set_settings(self, s: Settings) -> None:
        self.settings = s
        self.watchdog.settings = s
        self._integral = min(max(self._integral, -max(s.bias, 0.0)), s.integral_max)

    def clear_pause(self) -> None:
        self._paused = False

    def pause(self) -> str:
        if self._last_goal is None or self._last_goal <= 0:
            return "Chamber heater is off; nothing to pause"
        self._paused = True
        self.watchdog.reset()
        return "Chamber heater paused; run CHAMBER_HEATER_RESUME when the door is closed"

    def resume(self) -> str:
        if not self._paused:
            return "Chamber heater is not paused"
        self._paused = False
        return "Chamber heater resumed"

    def update(self, inp: Inputs) -> Decision:
        s = self.settings
        goal = inp.goal
        previous_goal = self._last_goal
        self._last_goal = goal

        if goal <= 0:
            write = 0.0 if self._active else None
            self._integral = 0.0
            self.watchdog.reset()
            self._paused = False
            self._active = False
            self._last_run = None
            self._whole = 0.0
            return Decision("off", write, 0.0, 0.0, 0.0, 0.0, None)

        if previous_goal is not None and goal != previous_goal:
            self.clear_pause()

        chamber = inp.chamber_temp
        if self._paused or chamber is None:
            self.watchdog.reset()
            self._active = True
            self._last_run = None
            self._whole = 0.0
            state = "paused" if self._paused else "fault"
            return Decision(
                state, self._write(0.0, inp), 0.0, 0.0, 0.0, self._integral, None
            )

        e = goal - chamber
        p_term = s.kp * e
        raw = goal + s.bias + p_term + self._integral
        cap = min(chamber + (s.body_max - chamber) / s.ratio, s.max_fin_temp)
        target = min(max(raw, 0.0), cap)
        at_cap = raw >= cap
        on_threshold = chamber + s.min_fin_delta
        if target <= 0 or target < on_threshold:
            # _whole is kept: when on/off chatters at the threshold, the next
            # on cycle steps from it with the margin instead of picking a new
            # degree each time.
            target = 0.0
        else:
            # Whole degrees for the fin heater. Rounded after the on/off
            # decision, so rounding never turns it off.
            # The cap follows the chamber reading (and its noise) only while
            # the body_max/ratio term is the lower one and ratio != 1.
            cap_moves = s.ratio != 1 and cap < s.max_fin_temp
            target, clamped = self._whole_degrees(target, on_threshold, cap, cap_moves)
            at_cap = at_cap or clamped

        if self._last_run is None:
            dt = 0.0
        else:
            dt = min(inp.eventtime - self._last_run, 3 * s.cycle_time)
        self._last_run = inp.eventtime
        if abs(e) <= s.integral_band and not (
            (at_cap and e > 0) or (target == 0 and e < 0)
        ):
            self._integral = min(
                max(self._integral + s.ki * e * dt, -max(s.bias, 0.0)), s.integral_max
            )

        state = "holding" if chamber >= goal - s.wait_tolerance else "heating"
        shutdown = self.watchdog.update(
            inp.eventtime, inp.fin_temp, inp.fin_target, inp.fin_power
        )
        self._active = True
        return Decision(
            state, self._write(target, inp), target, cap, p_term, self._integral, shutdown
        )

    def _whole_degrees(
        self, value: float, on_threshold: float, cap: float, cap_moves: bool
    ) -> tuple[float, bool]:
        """Whole deg C fin target for the unrounded value, and whether the
        upper limit in use holds it below plain rounding (a clamp for
        anti-windup).

        The target always lies within [ceil(on_threshold), floor(cap)]; with
        no whole degree in that range the unrounded value is used. The last
        whole target this controller chose (not the heater's actual target, so
        a hand-set value is still overwritten) is kept while it is in range
        and the value is within ROUND_HYSTERESIS of it. The limits follow the
        chamber reading, so a step away from a kept target stays STEP_MARGIN
        inside them: down only to a degree at least that far above the on
        threshold, up only to one at least that far below a moving cap, or not
        at all if no such degree lies between the kept target and plain
        rounding. Noise on a limit then cannot flip the target every cycle. A
        kept target that has fallen out of range is replaced by plain rounding
        clamped to the range, with no margin.
        """
        current = self._whole
        plain = _round_half_up(value)
        lo = max(float(math.ceil(on_threshold - 1e-9)), 1.0)  # 0 would mean off
        hi = float(math.floor(cap + 1e-9))
        if current > 0 and lo <= current <= hi:
            if abs(value - current) < ROUND_HYSTERESIS:
                return current, plain > hi
            lo = min(max(float(math.ceil(on_threshold + STEP_MARGIN)), 1.0), current)
            if cap_moves:
                hi = max(float(math.floor(cap - STEP_MARGIN)), current)
        if lo > hi:
            self._whole = 0.0
            return value, False
        self._whole = min(max(plain, lo), hi)
        return self._whole, plain > hi

    @staticmethod
    def _write(target: float, inp: Inputs) -> float | None:
        return target if abs(target - inp.fin_target) >= WRITE_EPSILON else None
