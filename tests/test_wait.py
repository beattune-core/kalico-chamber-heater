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


@pytest.mark.parametrize(
    "minimum, goal, temp, expected",
    [
        (50, 65, 50.0, REACHED),  # early start at the minimum
        (50, 65, 49.9, WAITING),
        (70, 65, 64.0, REACHED),  # minimum above goal: falls back to goal - tolerance
        (50, 45, 44.0, REACHED),  # goal lowered below minimum mid-wait
        (50, 0, 60, OFF),
        (50, 65, None, WAITING),
    ],
)
def test_wait_minimum(minimum, goal, temp, expected):
    wait = WaitCondition(start=0, timeout_min=60, tolerance=1.0, minimum=minimum)
    assert wait.check(10, goal, temp) is expected


def test_wait_minimum_times_out():
    wait = WaitCondition(start=0, timeout_min=60, tolerance=1.0, minimum=50)
    assert wait.check(3600, 65, 45) is TIMEOUT
