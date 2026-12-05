from __future__ import annotations

import pytest
from conftest import HONSERUS
from plant import Plant, simulate as _simulate

from chamber_heater.controller import WRITE_EPSILON, Controller
from chamber_heater.wait import WaitCondition, WaitOutcome

GOALS = [50, 65]


def settle(plant, steps=200000, dt=5.0):
    for _ in range(steps):
        plant.step(dt)


def simulate(controller, *args, **kwargs):
    """Run the sim and check the safety invariant on every step with a decision."""
    traces = _simulate(controller, *args, **kwargs)
    limit = controller.settings.max_fin_temp
    for tr in traces:
        if tr.decision is not None:
            assert 0 <= tr.fin_target <= tr.decision.cap + WRITE_EPSILON, tr
            assert tr.decision.cap <= limit, tr
    return traces


def decisions(traces):
    return [tr.decision for tr in traces if tr.decision is not None]


def run(make_settings, goal, start, minutes=90, **plant_kw):
    s = make_settings(**HONSERUS)
    plant = Plant(fin_temp=start, chamber_temp=start, **plant_kw)
    traces = simulate(Controller(s), plant, lambda t: goal, minutes * 60)
    return s, traces


def test_plant_anchors():
    # (a) full power, chamber held at 60
    p = Plant(fin_temp=60, chamber_temp=60, fin_target=1000)
    for _ in range(200000):
        p.step(5.0)
        p.chamber_temp = 60
    assert 110 <= p.fin_temp <= 118
    # (b) fins held at 72, bed on, room 22
    p = Plant(fin_temp=72, chamber_temp=22)
    for _ in range(200000):
        p.step(5.0)
        p.fin_temp = 72
    assert 63 <= p.chamber_temp <= 67
    # (c) cold start, fins target 120
    p = Plant(fin_target=120)
    t = 0.0
    while p.chamber_temp < 60 and t < 7200:
        p.step(1.0)
        t += 1.0
    assert 15 * 60 <= t <= 45 * 60


@pytest.mark.parametrize("goal", GOALS)
@pytest.mark.parametrize("start", ["cold", "near"])
def test_reaches_goal_without_overshoot(make_settings, goal, start):
    s, traces = run(make_settings, goal, 22.0 if start == "cold" else goal - 0.5)
    chamber = [tr.chamber_temp for tr in traces]
    assert max(chamber) >= goal - s.wait_tolerance
    assert max(chamber) <= goal + 1.5, f"overshoot {max(chamber) - goal:.2f}"
    assert abs(chamber[-1] - goal) <= 0.5, f"end offset {chamber[-1] - goal:.2f}"
    assert not [d for d in decisions(traces) if d.shutdown]


@pytest.mark.parametrize("goal", GOALS)
@pytest.mark.parametrize("start", ["cold", "near"])
def test_integral_stays_in_bounds(make_settings, goal, start):
    s, traces = run(make_settings, goal, 22.0 if start == "cold" else goal - 0.5)
    for d in decisions(traces):
        assert -s.bias <= d.integral <= s.integral_max


def test_dead_heater_triggers_shutdown(make_settings):
    s, traces = run(make_settings, 65, 22.0, heater_ok=False)
    first = next(tr.t for tr in traces if tr.decision and tr.decision.shutdown)
    assert first < s.watchdog_time + 3 * s.cycle_time


def test_slow_heater_no_shutdown(make_settings):
    s, traces = run(make_settings, 65, 22.0, heater_scale=0.6)
    assert not [d for d in decisions(traces) if d.shutdown]
    assert max(tr.chamber_temp for tr in traces) >= 65 - s.wait_tolerance


def test_unreachable_goal_times_out_not_shutdown(make_settings):
    # Ruling R3: pick a goal above the plant's steady-state chamber temp at the cap.
    s = make_settings(**HONSERUS, wait_timeout=20)
    goal = 130
    plant = Plant()
    wait = WaitCondition(0.0, s.wait_timeout, s.wait_tolerance)
    traces = simulate(Controller(s), plant, lambda t: goal, 30 * 60)
    outcomes = [(tr.t, wait.check(tr.t, goal, tr.chamber_temp)) for tr in traces]
    first_end = next((t, o) for t, o in outcomes if o is not WaitOutcome.WAITING)
    assert first_end[1] is WaitOutcome.TIMEOUT
    assert first_end[0] == pytest.approx(20 * 60, abs=s.cycle_time)
    # the goal really is unreachable: steady state at the cap stays out of tolerance
    steady = Plant(fin_temp=s.max_fin_temp, chamber_temp=s.max_fin_temp - 20, fin_target=s.max_fin_temp)
    settle(steady)
    assert steady.chamber_temp < goal - s.wait_tolerance
    assert max(tr.chamber_temp for tr in traces) < goal - s.wait_tolerance
    assert not [d for d in decisions(traces) if d.shutdown]


def test_pause_door_resume(make_settings):
    s = make_settings(**HONSERUS)
    plant = Plant(fin_temp=65, chamber_temp=65)
    ctrl = Controller(s)

    def pause(c, p):
        c.pause()
        p.door_open = True

    def resume(c, p):
        p.door_open = False
        c.resume()

    t_pause, t_resume = 40 * 60, 50 * 60
    traces = simulate(
        ctrl, plant, lambda t: 65, 100 * 60, events={t_pause: pause, t_resume: resume}
    )
    assert not [d for d in decisions(traces) if d.shutdown]
    during = [tr for tr in traces if t_pause + s.cycle_time < tr.t < t_resume]
    assert all(tr.fin_target == 0 for tr in during)
    after = [tr for tr in traces if t_resume <= tr.t <= t_resume + 30 * 60]
    assert after[-1].chamber_temp >= 65 - 1


def test_new_goal_clears_pause(make_settings):
    s = make_settings(**HONSERUS)
    plant = Plant(fin_temp=65, chamber_temp=65)
    ctrl = Controller(s)
    t_pause, t_goal = 20 * 60, 30 * 60
    traces = simulate(
        ctrl,
        plant,
        lambda t: 70 if t >= t_goal else 65,
        40 * 60,
        events={t_pause: lambda c, p: c.pause()},
    )
    assert not ctrl.paused
    paused_at = [tr for tr in traces if t_pause + s.cycle_time < tr.t < t_goal]
    assert all(tr.fin_target == 0 for tr in paused_at)
    assert traces[-1].fin_target > 0 and traces[-1].fin_temp > 65
