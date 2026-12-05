from __future__ import annotations

import dataclasses
import math
from dataclasses import dataclass


class SettingsError(ValueError):
    """Raised when a setting is invalid; the message starts with the option name."""


@dataclass(frozen=True)
class Settings:
    body_max: float
    max_fin_temp: float
    cycle_time: float = 2.0
    kp: float = 5.0
    ki: float = 0.015
    bias: float = 10.0
    integral_max: float = 40.0
    integral_band: float = 2.0
    min_fin_delta: float = 2.0
    ratio: float = 1.0
    wait_tolerance: float = 1.0
    wait_timeout: float = 60.0
    full_power: float = 0.95
    watchdog_gain: float = 2.0
    watchdog_time: float = 300.0
    watchdog_margin: float = 5.0


# Options that may be changed at runtime; everything else is config-only.
RUNTIME_TUNABLE = ("kp", "ki", "bias", "integral_max", "integral_band", "min_fin_delta")

_NON_NEGATIVE = (
    "kp",
    "ki",
    "integral_max",
    "integral_band",
    "min_fin_delta",
    "wait_tolerance",
    "wait_timeout",
    "watchdog_margin",
)


def validate(s: Settings, fin_heater_max_temp: float) -> None:
    for f in dataclasses.fields(s):
        value = getattr(s, f.name)
        if not math.isfinite(value):
            raise SettingsError(f"{f.name} must be finite, got {value}")

    def check(name: str, ok: bool, rule: str) -> None:
        if not ok:
            raise SettingsError(f"{name} must be {rule}, got {getattr(s, name)}")

    check("cycle_time", 0.5 <= s.cycle_time <= 30.0, "between 0.5 and 30")
    for name in _NON_NEGATIVE:
        check(name, getattr(s, name) >= 0, ">= 0")
    check("ratio", s.ratio > 0, "> 0")
    check("body_max", s.body_max > 0, "> 0")
    check(
        "max_fin_temp",
        0 < s.max_fin_temp <= fin_heater_max_temp,
        f"> 0 and <= the fin heater's max_temp ({fin_heater_max_temp})",
    )
    check("full_power", 0 < s.full_power <= 1, "> 0 and <= 1")
    check("watchdog_gain", s.watchdog_gain > 0, "> 0")
    check("watchdog_time", s.watchdog_time > 0, "> 0")


def tuned(s: Settings, fin_heater_max_temp: float, **changes: float) -> Settings:
    for key in changes:
        if key not in RUNTIME_TUNABLE:
            raise SettingsError(
                f"{key} cannot be changed at runtime (allowed: {', '.join(RUNTIME_TUNABLE)})"
            )
    new = dataclasses.replace(s, **changes)
    validate(new, fin_heater_max_temp)
    return new
