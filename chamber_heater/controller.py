from __future__ import annotations

import math
from dataclasses import dataclass

from .settings import Settings
from .watchdog import Watchdog

WRITE_EPSILON = 0.1
# A whole-degree fin target only moves once the unrounded target is this far
# from it, so sensor noise around an x.5 boundary does not flip it every cycle.
ROUND_HYSTERESIS = 0.75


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
            return Decision("off", write, 0.0, 0.0, 0.0, 0.0, None)

        if previous_goal is not None and goal != previous_goal:
            self.clear_pause()

        chamber = inp.chamber_temp
        if self._paused or chamber is None:
            self.watchdog.reset()
            self._active = True
            self._last_run = None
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
        if target < on_threshold:
            target = 0.0
        else:
            # Whole degrees for the fin heater, kept within
            # [ceil(on_threshold), floor(cap)] so rounding never drops it below
            # the on threshold (or the chamber) and never lifts it above the
            # cap. With no whole degree in that range, keep the unrounded value.
            lo = max(float(math.ceil(on_threshold)), 1.0)  # 0 would mean off
            hi = float(math.floor(cap))
            if lo <= hi:
                plain = _round_half_up(target)
                if plain > hi:
                    # The cap holds the output below what plain rounding of
                    # raw asks for: a clamp for anti-windup.
                    at_cap = True
                target = self._whole_degrees(target, inp.fin_target, lo, hi)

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

    @staticmethod
    def _whole_degrees(value: float, current: float, lo: float, hi: float) -> float:
        """Round half up to whole deg C within [lo, hi], with hysteresis
        around the current whole-degree fin target if it is in that range."""
        if lo <= current <= hi and current == math.floor(current):
            if abs(value - current) < ROUND_HYSTERESIS:
                return current
        return min(max(_round_half_up(value), lo), hi)

    @staticmethod
    def _write(target: float, inp: Inputs) -> float | None:
        return target if abs(target - inp.fin_target) >= WRITE_EPSILON else None
