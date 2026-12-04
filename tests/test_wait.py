from __future__ import annotations

import pytest

from chamber_heater.wait import WaitCondition, WaitOutcome

WAITING = WaitOutcome.WAITING
REACHED = WaitOutcome.REACHED
OFF = WaitOutcome.OFF
TIMEOUT = WaitOutcome.TIMEOUT


@pytest.mark.parametrize(
    "eventtime, goal, temp, timeout_min, expected",
    [
        (10, 65, 64.0, 60, REACHED),
        (10, 65, 63.9, 60, WAITING),
        (10, 0, 30, 60, OFF),
        (3600, 65, 50, 60, TIMEOUT),
        (3599, 65, 50, 60, WAITING),
        (10**6, 65, 50, 0, WAITING),
        (10, 65, None, 60, WAITING),
        (3600, 65, 64.5, 60, REACHED),
        (10, 70, 66, 60, WAITING),
    ],
)
def test_wait_outcomes(eventtime, goal, temp, timeout_min, expected):
    wait = WaitCondition(start=0, timeout_min=timeout_min, tolerance=1.0)
    assert wait.check(eventtime, goal, temp) is expected
