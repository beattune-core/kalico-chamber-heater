from __future__ import annotations

import dataclasses

import pytest
from conftest import FIN_MAX_TEMP

from chamber_heater.settings import Settings, SettingsError, tuned, validate


def test_defaults_validate(make_settings):
    assert validate(make_settings(), FIN_MAX_TEMP) is None


@pytest.mark.parametrize(
    "option, value",
    [
        ("cycle_time", 0.1),
        ("cycle_time", 31),
        ("kp", -1),
        ("integral_band", -1),
        ("ki", float("nan")),
        ("ratio", 0),
        ("max_fin_temp", 151),
        ("max_fin_temp", 0),
        ("full_power", 0),
        ("full_power", 1.01),
        ("watchdog_gain", 0),
        ("watchdog_time", 0),
        ("watchdog_margin", -1),
        ("wait_timeout", -1),
        ("bias", float("inf")),
    ],
)
def test_invalid_values_rejected(make_settings, option, value):
    with pytest.raises(SettingsError, match=f"^{option}"):
        validate(make_settings(**{option: value}), FIN_MAX_TEMP)


@pytest.mark.parametrize("name, value", [("kp", 3.0), ("integral_band", 4.0)])
def test_tuned_applies_and_keeps_rest(make_settings, name, value):
    s = make_settings()
    t = tuned(s, FIN_MAX_TEMP, **{name: value})
    assert getattr(t, name) == value
    for f in dataclasses.fields(Settings):
        if f.name != name:
            assert getattr(t, f.name) == getattr(s, f.name)


@pytest.mark.parametrize("key", ["ratio", "max_fin_temp", "watchdog_time", "nope"])
def test_tuned_rejects_unknown_or_safety_key(make_settings, key):
    with pytest.raises(SettingsError):
        tuned(make_settings(), FIN_MAX_TEMP, **{key: 1.0})


def test_tuned_rejects_bad_value(make_settings):
    s = make_settings()
    with pytest.raises(SettingsError, match="^ki"):
        tuned(s, FIN_MAX_TEMP, ki=-1)
    assert s.ki == 0.015
