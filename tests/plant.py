"""Test-only plant model: heater fins, chamber air, room loss and bed heat."""
from __future__ import annotations

from dataclasses import dataclass
from typing import Callable, Optional

ROOM = 22.0
FIN_HEAT_CAPACITY = 1500.0  # J/K
CHAMBER_HEAT_CAPACITY = 8000.0  # J/K
FIN_MAX_POWER = 190.0  # W
FIN_TO_CHAMBER = 3.0  # W/K (forced air)
FIN_TO_ROOM = 0.2  # W/K, housing leak
CHAMBER_TO_ROOM = 0.5  # W/K
BED_HEAT = 2.0  # W into the chamber
DOOR_LOSS_FACTOR = 12.0
FIN_LOOP_GAIN = 0.2  # fin heater's own proportional loop, 1/K


@dataclass
class Plant:
    fin_temp: float = ROOM
    chamber_temp: float = ROOM
    fin_target: float = 0.0
    heater_ok: bool = True
    heater_scale: float = 1.0
    door_open: bool = False
    bed_on: bool = True

    def power(self) -> float:
        if self.fin_target <= 0:
            return 0.0
        return min(max((self.fin_target - self.fin_temp) * FIN_LOOP_GAIN, 0.0), 1.0)

    def step(self, dt: float) -> float:
        p = self.power()
        heat = p * FIN_MAX_POWER * self.heater_scale if self.heater_ok else 0.0
        fin_to_chamber = FIN_TO_CHAMBER * (self.fin_temp - self.chamber_temp)
        loss_factor = DOOR_LOSS_FACTOR if self.door_open else 1.0
        chamber_loss = CHAMBER_TO_ROOM * loss_factor * (self.chamber_temp - ROOM)
        bed = BED_HEAT if self.bed_on else 0.0
        d_fin = heat - fin_to_chamber - FIN_TO_ROOM * (self.fin_temp - ROOM)
        d_chamber = fin_to_chamber + bed - chamber_loss
        self.fin_temp += d_fin / FIN_HEAT_CAPACITY * dt
        self.chamber_temp += d_chamber / CHAMBER_HEAT_CAPACITY * dt
        return p


@dataclass
class Trace:
    t: float
    goal: float
    chamber_temp: float
    fin_temp: float
    fin_target: float
    power: float
    decision: Optional[object]  # set on steps where the controller ran


def simulate(
    controller,
    plant: Plant,
    goal_fn: Callable[[float], float],
    duration_s: float,
    dt: float = 1.0,
    events: Optional[dict] = None,
) -> list:
    from chamber_heater.controller import Inputs

    events = events or {}
    traces = []
    power = 0.0
    next_run = 0.0
    steps = int(round(duration_s / dt))
    for i in range(steps):
        t = i * dt
        if t in events:
            events[t](controller, plant)
        goal = goal_fn(t)
        decision = None
        if t >= next_run:
            next_run = t + controller.settings.cycle_time
            decision = controller.update(
                Inputs(t, goal, plant.chamber_temp, plant.fin_temp, plant.fin_target, power)
            )
            if decision.write_target is not None:
                plant.fin_target = decision.write_target
        power = plant.step(dt)
        traces.append(
            Trace(t, goal, plant.chamber_temp, plant.fin_temp, plant.fin_target, power, decision)
        )
    return traces
