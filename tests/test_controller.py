from __future__ import annotations

import pytest

from chamber_heater.controller import Controller, Inputs


def make_inputs(**overrides) -> Inputs:
    base = dict(
        eventtime=0, goal=65, chamber_temp=64, fin_temp=70, fin_target=70, fin_power=0.5
    )
    base.update(overrides)
    return Inputs(**base)


def run_cycles(controller, count, start=0.0, step=2.0, **overrides):
    decision = None
    for i in range(count):
        decision = controller.update(make_inputs(eventtime=start + i * step, **overrides))
    return decision


@pytest.mark.parametrize(
    "name, settings_overrides, input_overrides, expect",
    [
        (
            "cold_start",
            {},
            {"chamber_temp": 25},
            lambda d: d.target == d.cap == 120 and d.state == "heating",
        ),
        (
            "near_goal",
            {},
            {"chamber_temp": 64.5},
            lambda d: 64.5 + 2.0 <= d.target < d.cap and d.state == "holding",
        ),
        ("above_goal", {}, {"chamber_temp": 70}, lambda d: d.target == 0),
        (
            "cap_by_ratio",
            {"ratio": 2},
            {"chamber_temp": 60},
            lambda d: d.cap == 90 and d.target == 90,
        ),
        (
            "cap_by_max_fin",
            {"max_fin_temp": 100},
            {"chamber_temp": 25},
            lambda d: d.cap == 100,
        ),
        (
            "invalid_sensor",
            {},
            {"chamber_temp": None, "fin_target": 80},
            lambda d: d.state == "fault" and d.write_target == 0,
        ),
        (
            "idle_hand_set",
            {},
            {"goal": 0, "fin_target": 80},
            lambda d: d.state == "off" and d.write_target is None,
        ),
        ("small_change", {}, {"chamber_temp": 25, "fin_target": 119.95}, None),
    ],
)
def test_single_cycle_cases(make_settings, name, settings_overrides, input_overrides, expect):
    controller = Controller(make_settings(**settings_overrides))
    decision = controller.update(make_inputs(**input_overrides))
    if expect is None:  # small_change: fin_target within 0.05 of computed target
        assert abs(decision.target - 120) < 1e-9
        assert decision.write_target is None
    else:
        assert expect(decision), (name, decision)


def test_goal_zero_after_active_writes_zero_once(make_settings):
    controller = Controller(make_settings())
    run_cycles(controller, 10)
    first = controller.update(make_inputs(eventtime=100, goal=0))
    second = controller.update(make_inputs(eventtime=102, goal=0))
    assert first.state == "off" and first.write_target == 0.0
    assert second.write_target is None
    assert second.integral == 0


def test_hand_set_overwritten_while_active(make_settings):
    controller = Controller(make_settings())
    run_cycles(controller, 5)
    decision = controller.update(make_inputs(eventtime=20, fin_target=40))
    assert decision.write_target == decision.target


def test_integral_bounded_and_no_windup_at_cap(make_settings):
    s = make_settings()
    controller = Controller(s)
    decision = run_cycles(controller, 500, chamber_temp=25)
    assert decision.integral == 0
    decision = run_cycles(controller, 2000, start=1000, chamber_temp=64)
    assert decision.integral == s.integral_max  # clamp reached inside the band


def test_integral_frozen_outside_band(make_settings):
    s = make_settings()
    controller = Controller(s)
    first = run_cycles(controller, 5, chamber_temp=65 - s.integral_band - 1)
    last = run_cycles(controller, 100, start=100, chamber_temp=65 - s.integral_band - 1)
    assert first.integral == last.integral == 0


def test_integral_goes_negative_and_saturates_at_minus_bias(make_settings):
    # With the default min_fin_delta the "target below chamber + delta -> 0" rule stops
    # integration before -bias is reached, so disable that rule to test the clamp itself.
    s = make_settings(min_fin_delta=-100)
    controller = Controller(s)
    decision = run_cycles(controller, 2000, chamber_temp=66)
    assert decision.integral == -s.bias


def test_late_timer_bounds_integral_step(make_settings):
    s = make_settings()
    controller = Controller(s)
    first = controller.update(make_inputs(eventtime=0))
    second = controller.update(make_inputs(eventtime=1000))
    e = 65 - 64
    assert second.integral - first.integral <= s.ki * e * 3 * s.cycle_time + 1e-9


def test_fault_recovers(make_settings):
    controller = Controller(make_settings())
    before = run_cycles(controller, 20)
    fault = controller.update(make_inputs(eventtime=50, chamber_temp=None))
    after = controller.update(make_inputs(eventtime=52))
    assert fault.state == "fault"
    assert after.state in ("heating", "holding")
    assert fault.integral == before.integral
    assert after.integral == before.integral  # dt baseline reset: no step on recovery


def test_pause_resume(make_settings):
    controller = Controller(make_settings())
    before = run_cycles(controller, 10)
    controller.pause()
    dead = dict(chamber_temp=30, fin_temp=30, fin_target=120, fin_power=1.0)
    for i in range(50):
        d = controller.update(make_inputs(eventtime=100 + i * 2, **dead))
        assert d.state == "paused"
        assert d.target == 0
        assert d.write_target == 0
        assert d.integral == before.integral
        assert controller.watchdog.status(100 + i * 2)["armed"] is False
    controller.resume()
    d = controller.update(make_inputs(eventtime=300, chamber_temp=30))
    assert d.state in ("heating", "holding")
    assert d.target > 0


@pytest.mark.parametrize("how", ["goal_change", "goal_zero", "clear_pause_call"])
def test_pause_cleared_by(make_settings, how):
    controller = Controller(make_settings())
    run_cycles(controller, 5)
    controller.pause()
    assert controller.paused is True
    if how == "goal_change":
        controller.update(make_inputs(eventtime=20, goal=70))
    elif how == "goal_zero":
        controller.update(make_inputs(eventtime=20, goal=0))
    else:
        controller.clear_pause()
    assert controller.paused is False


def test_pause_when_off_is_noop(make_settings):
    controller = Controller(make_settings())
    controller.update(make_inputs(goal=0))
    assert "off" in controller.pause()
    assert controller.paused is False


def test_watchdog_shutdown_surfaces(make_settings):
    controller = Controller(make_settings())
    decisions = [
        controller.update(
            make_inputs(
                eventtime=i * 2.0,
                chamber_temp=30,
                fin_temp=30,
                fin_target=120,
                fin_power=1.0,
            )
        )
        for i in range(161)
    ]
    assert any(d.shutdown for d in decisions)


def test_set_settings_applies_to_watchdog(make_settings):
    controller = Controller(make_settings())
    controller.set_settings(make_settings(watchdog_margin=15))
    assert controller.settings.watchdog_margin == 15
    assert controller.watchdog.settings.watchdog_margin == 15


@pytest.mark.parametrize(
    "chamber, lowered, bound",
    [
        (64, {"integral_max": 0.01}, 0.01),
        (66, {"bias": 0.01, "min_fin_delta": -100}, -0.01),
    ],
    ids=["integral_max", "bias"],
)
def test_set_settings_reclamps_integral(make_settings, chamber, lowered, bound):
    s = make_settings(min_fin_delta=-100)
    controller = Controller(s)
    before = run_cycles(controller, 2000, chamber_temp=chamber).integral
    assert abs(before) > abs(bound)
    controller.set_settings(make_settings(**{**{"min_fin_delta": -100}, **lowered}))
    # immediately, before any further update() could clamp it
    assert abs(controller._integral) <= abs(bound) + 1e-9
