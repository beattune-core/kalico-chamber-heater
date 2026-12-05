from __future__ import annotations

from pathlib import Path

import pytest
from conftest import HONSERUS
from logreplay import parse_stats

from chamber_heater.watchdog import Watchdog

DATA = Path(__file__).parent / "data"
LOGS = ["dec04_heatup_door.log", "dec04_hold.log", "dec03_fin_drop.log"]


def replay(wd, samples):
    return [wd.update(s.t, s.fin_temp, s.fin_target, s.fin_power) for s in samples]


@pytest.mark.parametrize("name", LOGS)
def test_parse_stats(name):
    samples = parse_stats(DATA / name)
    assert len(samples) >= 100
    times = [s.t for s in samples]
    assert all(a < b for a, b in zip(times, times[1:]))


@pytest.mark.parametrize("name", LOGS)
def test_no_false_watchdog(make_settings, name):
    wd = Watchdog(make_settings(**HONSERUS))
    assert not any(replay(wd, parse_stats(DATA / name)))


def test_door_fall_caught_if_prolonged(make_settings):
    settings = make_settings(**HONSERUS)
    wd = Watchdog(settings)
    samples = parse_stats(DATA / "dec04_heatup_door.log")
    assert not any(replay(wd, samples))
    last = samples[-1]
    fired = [
        wd.update(last.t + i, last.fin_temp, 120.0, 1.0)
        for i in range(1, int(settings.watchdog_time) + 11)
    ]
    assert fired[-1]
