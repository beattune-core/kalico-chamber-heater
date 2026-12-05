from __future__ import annotations

import re
from dataclasses import dataclass
from pathlib import Path

_STATS = re.compile(r"^Stats (\d+\.\d+):")
_HEATER = re.compile(r"(\w+): target=([\d.]+) temp=([\d.-]+) pwm=([\d.]+)")


@dataclass(frozen=True)
class Sample:
    t: float
    fin_target: float
    fin_temp: float
    fin_power: float
    goal: float
    chamber_temp: float


def parse_stats(path: Path, fin: str = "heater_chamber", chamber: str = "chamber") -> list[Sample]:
    samples = []
    for line in Path(path).read_text().splitlines():
        m = _STATS.match(line)
        if not m:
            continue
        heaters = {h[0]: h[1:] for h in _HEATER.findall(line)}
        if fin not in heaters or chamber not in heaters:
            continue
        f_target, f_temp, f_pwm = map(float, heaters[fin])
        c_target, c_temp, _ = map(float, heaters[chamber])
        samples.append(Sample(float(m[1]), f_target, f_temp, f_pwm, c_target, c_temp))
    return samples
