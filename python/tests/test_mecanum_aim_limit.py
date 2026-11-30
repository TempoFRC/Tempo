"""the aim evaluator under a mecanum turn limit against the core's parity table
``mecanumAimLimit.json``, which the Java and C++ evaluators replay too, and a
standalone replanner that reads the limit from its native handle."""

from __future__ import annotations

import ctypes
import json
import math
from dataclasses import replace
from pathlib import Path

import pytest

from .conftest import requires_native
from tempo.config import _ResolvedConfig

_TABLE = json.loads((Path(__file__).parent.parent.parent / "tests" / "fixtures" / "api"
                     / "mecanumAimLimit.json").read_text())
_TOLERANCE = 1e-12
_LOOP_S = 0.02
_TICKS = 5
# Sample after translation stops so the planned heading is constant.
_AT_REST_S = 10.0


@requires_native
@pytest.mark.parametrize("step", _TABLE["steps"])
def test_limited_steps_match_the_core(step):
    from tempo._native import _fast

    out = (ctypes.c_double * 2)()
    assert _fast.tempo_aim_limited_step_v1(
        step["from"], step["target"], step["lastRate"], step["dt"],
        step["rate"], step["acceleration"], out) == 1
    assert abs(out[0] - step["expectedHeading"]) <= _TOLERANCE, step
    assert abs(out[1] - step["expectedRate"]) <= _TOLERANCE, step


@requires_native
@pytest.mark.parametrize("scenario", _TABLE["scenarios"], ids=lambda s: s["name"])
def test_aim_scenarios_match_the_core(scenario):
    from tempo._aim import Aim
    from tempo.aim_evaluator import AimEvaluator
    from tempo.condition import Condition
    from tempo._geometry import _Point, _Pose

    ticks = scenario["ticks"]
    # one aim on a state condition: armed while the tick says so. Its target
    # and cap are the same on every tick of a scenario.
    target, cap = ticks[0]["target"], ticks[0]["cap"]
    tick = {}
    aim = Aim.heading(lambda: target).when(Condition.when(lambda: tick["armed"]))
    if cap is not None:
        aim = aim.turning_at(cap)
    evaluator = AimEvaluator([aim], None, _Point(0.0, 0.0), _Point(10.0, 0.0),
                             None, 0.0, scenario["maxRateRadS"])
    evaluator._planned_from(lambda now_s: tick["planned"])
    evaluator._turn_limit_from(
        lambda now_s: None if tick["limit"] is None else tuple(tick["limit"]))
    pose = _Pose(1.0, 0.0, 0.0)
    name = scenario["name"]
    for row in ticks:
        assert (row["target"], row["cap"]) == (target, cap), f"{name}: one aim per scenario"
        tick.update(row)
        commanded = evaluator.override_rad(pose, row["t"])
        expected = row["expected"]
        if expected is None:
            assert math.isnan(commanded), f"{name} at {row['t']}: {commanded}"
        else:
            assert not math.isnan(commanded), f"{name} at {row['t']}: none, expected {expected}"
            assert abs(commanded - expected) <= _TOLERANCE, f"{name} at {row['t']}"


def _config(mecanum: bool):
    from tempo.types import ReplanSettings, TrajectoryConstraints, FollowerGains
    config = _ResolvedConfig(
        replan_settings=ReplanSettings.defaults(),
        constraints=TrajectoryConstraints(5.0, 6.0, 7.0, 0.0, 0.0),
        gains=FollowerGains(3.0, 0.0, 0.1, 4.0, 0.0, 0.1),
        robot_radius_m=0.4,
    )
    if not mecanum:
        return config
    return replace(config, drivetrain_type="mecanum",
                   mecanum=_ResolvedConfig.Mecanum(strafe_efficiency=0.6))


def _replanner(pack, config):
    from tempo._heading_spec import HeadingSpec
    from tempo._aim import Aim
    from tempo.alliance import Alliance
    from tempo.replanner import Replanner
    from tempo._geometry import _Point, _Pose

    return Replanner.build(pack, config, Alliance.NEUTRAL, HeadingSpec.hold(0.0),
                           _Pose(4.0, 4.0, 0.0), _Point(7.0, 4.0), 0.0,
                           aims=[Aim.heading(lambda: math.pi / 2)])


def _headings(replanner):
    """the heading override over the replanner's first ticks, at rest on the end."""
    from tempo._geometry import _Pose

    end = _Pose(7.0, 4.0, 0.0)
    headings = [replanner._compute_heading_override(end, _AT_REST_S + _LOOP_S * i)
                for i in range(_TICKS)]
    assert all(math.isfinite(h) for h in headings), headings
    return headings


@requires_native
def test_a_mecanum_replanner_steers_its_aim_under_the_wheel_limit(minimal_pack):
    with _replanner(minimal_pack, _config(True)) as replanner:
        headings = _headings(replanner)
        # from rest, each loop's turn rate changes by at most the limit's
        # acceleration, the limit the native handle gives for that loop.
        previous_rate = 0.0
        for i in range(1, _TICKS):
            limit = replanner._aim_turn_limit(_AT_REST_S + _LOOP_S * i)
            assert limit is not None, "a mecanum replanner limits the turn"
            rate = (headings[i] - headings[i - 1]) / _LOOP_S
            assert rate > 0.0, f"turning toward the aim at tick {i}"
            assert rate <= limit[0] + 1e-9, (i, rate)
            assert rate - previous_rate <= limit[1] * _LOOP_S + 1e-9, (i, rate, previous_rate)
            previous_rate = rate
        assert headings[0] == replanner._planned_heading_rad(_AT_REST_S), "from the plan at rest"
        assert headings[-1] < math.pi / 2, "still short of the aim"


@requires_native
def test_a_swerve_replanner_steers_its_aim_as_before(minimal_pack):
    with _replanner(minimal_pack, _config(False)) as swerve, \
            _replanner(minimal_pack, _config(True)) as mecanum:
        assert swerve._aim_turn_limit(0.0) is None, "a swerve turn has no wheel limit"
        assert mecanum._aim_turn_limit(0.0) is not None
        # with no angular-velocity limit configured, the plain command takes the
        # aim's heading at once; the limited one starts from the plan's heading.
        assert _headings(swerve) == [math.pi / 2] * _TICKS
        limited = _headings(mecanum)
        assert limited[0] == mecanum._planned_heading_rad(_AT_REST_S)
        assert limited[0] < limited[1] < limited[-1] < math.pi / 2, limited


@requires_native
def test_proportional_saturation_matches_the_core():
    from tempo._native import _lib
    fixture = json.loads((Path(__file__).parents[2] / "tests/fixtures/api/mecanumSaturation.json").read_text())
    for row in fixture["cases"]:
        vector = ctypes.c_double * 3
        out = vector()
        assert _lib.tempo_mecanum_limit_command_v1(row["efficiency"], row["radius"], row["margin"],
            row["speed"], row["acceleration"], row["dt"], vector(*row["command"]), vector(*row["previous"]), out) == 1
        assert list(out) == pytest.approx(row["expected"], abs=1e-12), row["name"]


@requires_native
def test_fixed_point_aim_is_native_planned_rotation(minimal_pack):
    from tempo._heading_spec import HeadingSpec
    from tempo._aim import Aim
    from tempo.alliance import Alliance
    from tempo.replanner import Replanner
    from tempo._geometry import _Point, _Pose

    with Replanner.build(minimal_pack, _config(True), Alliance.NEUTRAL, HeadingSpec.hold(0.0),
                         _Pose(4.0, 4.0, 0.0), _Point(7.0, 4.0), 0.0,
                         aims=[Aim.toward(_Point(4.0, 1000.0))]) as replanner:
        assert replanner._planned_heading_rad(0.0) == pytest.approx(0.0, abs=1e-12)
        assert replanner._planned_heading_rad(60.0) == pytest.approx(math.atan2(996.0, -3.0), abs=1e-6)
        assert math.isnan(replanner._compute_heading_override(_Pose(4.0, 4.0, 0.0), 0.0))


@requires_native
@pytest.mark.parametrize("case", [_TABLE["movingPlanRejoin"], _TABLE["tightMovingPlanRejoin"], _TABLE["faceTravelMovingPlanRejoin"]])
def test_live_interruption_rejoins_a_moving_plan(case):
    from tempo._aim import Aim
    from tempo.aim_evaluator import AimEvaluator
    from tempo.condition import Condition
    from tempo._geometry import _Point, _Pose

    armed = False
    evaluator = AimEvaluator([Aim.heading(lambda: 1.0).when(Condition.when(lambda: armed))],
                             None, _Point(0, 0), _Point(10, 0), None, 0.0, 4.0)
    evaluator._planned_aims = True
    evaluator._fixed_aims_planned = not case.get("faceTravel", False)
    evaluator._planned_from(lambda now: case["rate"] * now)
    evaluator._planned_rate = lambda now: case["rate"]
    evaluator._rotation_tolerance_rad = case["rotationTolerance"]
    evaluator._turn_limit_from(lambda now: tuple(case["limit"]))
    for row in case["ticks"]:
        armed = row["armed"]
        actual = evaluator.override_rad(_Pose(0, 0, 0), row["t"])
        if row["expected"] is None:
            assert math.isnan(actual), row
        else:
            assert actual == pytest.approx(row["expected"], abs=1e-12)


@requires_native
def test_face_travel_keeps_fixed_point_aims_reactive(minimal_pack):
    from tempo._heading_spec import HeadingSpec
    from tempo._aim import Aim
    from tempo.alliance import Alliance
    from tempo.replanner import Replanner
    from tempo._geometry import _Point, _Pose

    with Replanner.build(minimal_pack, _config(True), Alliance.NEUTRAL, HeadingSpec.face_travel_(0.0),
                         _Pose(4.0, 4.0, 0.0), _Point(7.0, 4.0), 0.0,
                         aims=[Aim.toward(_Point(4.0, 1000.0))]) as replanner:
        assert math.isfinite(replanner._compute_heading_override(_Pose(4.0, 4.0, 0.0), 0.0))
        assert replanner._compute_heading_override(_Pose(4.0, 4.0, 0.0), 0.02) > 0.0

    from tempo.condition import Condition
    armed = True
    with Replanner.build(minimal_pack, _config(True), Alliance.NEUTRAL, HeadingSpec.face_travel_(0.0),
                         _Pose(4.0, 4.0, 0.0), _Point(7.0, 4.0), 0.0,
                         aims=[Aim.toward(_Point(4.0, 1000.0)).when(Condition.when(lambda: armed))]) as replanner:
        replanner._compute_heading_override(_Pose(4.0, 4.0, 0.0), 0.0)
        assert replanner._compute_heading_override(_Pose(4.0, 4.0, 0.0), 0.02) > 0.0
        armed = False
        assert math.isnan(replanner._compute_heading_override(_Pose(4.0, 4.0, 0.0), 0.04))
