from __future__ import annotations

import enum


class WaitOutcome(enum.Enum):
    WAITING = "waiting"
    REACHED = "reached"
    OFF = "off"
    TIMEOUT = "timeout"


class WaitCondition:
    """Decides the outcome of an M191 wait on each check.

    The goal is passed on every check so a wait follows retargeting. All
    timing comes from the eventtime argument; this class never reads a clock.
    """

    def __init__(self, start: float, timeout_min: float, tolerance: float):
        self._start = start
        self._timeout_s = timeout_min * 60.0
        self._tolerance = tolerance

    def check(self, eventtime: float, goal: float, chamber_temp: float | None) -> WaitOutcome:
        if goal <= 0:
            return WaitOutcome.OFF
        if chamber_temp is not None and chamber_temp >= goal - self._tolerance:
            return WaitOutcome.REACHED
        if self._timeout_s > 0 and eventtime - self._start >= self._timeout_s:
            return WaitOutcome.TIMEOUT
        return WaitOutcome.WAITING
