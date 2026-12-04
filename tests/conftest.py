from __future__ import annotations

import pytest

from chamber_heater.settings import Settings

HONSERUS = {"body_max": 120.0, "max_fin_temp": 120.0, "watchdog_margin": 15.0}
FIN_MAX_TEMP = 150.0


@pytest.fixture
def make_settings():
    def build(**overrides):
        base = {"body_max": 120, "max_fin_temp": 120}
        base.update(overrides)
        return Settings(**base)

    return build
