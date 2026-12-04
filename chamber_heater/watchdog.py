from __future__ import annotations

from .settings import Settings


class Watchdog:
    """Detects a fin heater that is at full power but not heating the fins."""

    def __init__(self, settings: Settings):
        self.settings = settings
        self._reference: float | None = None
        self._armed_at = 0.0

    def reset(self) -> None:
        self._reference = None

    def update(
        self, eventtime: float, fin_temp: float, fin_target: float, fin_power: float
    ) -> str | None:
        s = self.settings
        if not (fin_power >= s.full_power and fin_temp < fin_target - s.watchdog_margin):
            self.reset()
            return None
        if self._reference is None or fin_temp >= self._reference + s.watchdog_gain:
            self._reference = fin_temp
            self._armed_at = eventtime
            return None
        if eventtime - self._armed_at >= s.watchdog_time:
            return (
                "fins rose only %.1f °C in %.0f s at full power (need %.1f); "
                "heater or fin thermistor fault"
                % (fin_temp - self._reference, eventtime - self._armed_at, s.watchdog_gain)
            )
        return None

    def status(self, eventtime: float) -> dict:
        if self._reference is None:
            return {"armed": False, "reference": None, "elapsed": 0}
        return {
            "armed": True,
            "reference": self._reference,
            "elapsed": eventtime - self._armed_at,
        }
