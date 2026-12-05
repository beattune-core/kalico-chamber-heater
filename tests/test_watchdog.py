from __future__ import annotations

import pytest
from conftest import HONSERUS

from chamber_heater.watchdog import Watchdog


def run(wd, samples):
    """Feed (t, temp, target, power) tuples; return [(t, message-or-None)]."""
    return [(t, wd.update(t, temp, target, power)) for t, temp, target, power in samples]


def dead_heater(seconds=400, temp=60.0, target=120.0, power=1.0):
    return ((t, temp, target, power) for t in range(seconds + 1))


def slow_riser():
    return ((t, 60.0 + 2.1 * t / 250.0, 120.0, 1.0) for t in range(1201))


def power_drops():
    return ((t, 60.0, 120.0, 0.5 if 200 <= t <= 210 else 1.0) for t in range(501))


def target_changes():
    return ((t, 60.0, 110.0 if (t // 10) % 2 == 0 else 120.0, 1.0) for t in range(401))


CASES = [
    ("dead_heater", {}, dead_heater, True, (300, 302)),
    ("detached_thermistor", {}, lambda: dead_heater(temp=25.0, target=100.0), True, (300, 302)),
    ("slow_riser", {}, slow_riser, False, None),
    ("power_drops", {}, power_drops, False, None),
    ("near_target", {}, lambda: dead_heater(temp=116.0), False, None),
    ("target_changes", {}, target_changes, True, (300, 302)),
    ("wide_margin", HONSERUS, lambda: dead_heater(temp=114.0), False, None),
]


@pytest.mark.parametrize(
    "overrides, make_samples, expect_fire, fire_window",
    [c[1:] for c in CASES],
    ids=[c[0] for c in CASES],
)
def test_watchdog_scenarios(make_settings, overrides, make_samples, expect_fire, fire_window):
    wd = Watchdog(make_settings(**overrides))
    fires = [(t, m) for t, m in run(wd, make_samples()) if m]
    if not expect_fire:
        assert fires == []
        return
    low, high = fire_window
    assert fires and low <= fires[0][0] <= high
    assert "fins rose only" in fires[0][1]


def test_reset_disarms(make_settings):
    wd = Watchdog(make_settings())
    assert all(m is None for _, m in run(wd, dead_heater(299)))
    wd.reset()
    later = [(t + 299, temp, target, p) for t, temp, target, p in dead_heater(400)]
    fires = [t for t, m in run(wd, later) if m]
    assert fires and fires[0] == 299 + 300


def test_status_fields(make_settings):
    wd = Watchdog(make_settings())
    st = wd.status(0.0)
    assert st["armed"] is False
    assert st["reference"] is None
    assert st["elapsed"] == 0
    wd.update(10.0, 60.0, 120.0, 1.0)
    st = wd.status(40.0)
    assert st["armed"] is True
    assert st["reference"] == 60.0
    assert st["elapsed"] == 30.0
    wd.update(50.0, 60.0, 120.0, 0.0)
    assert wd.status(60.0)["armed"] is False
