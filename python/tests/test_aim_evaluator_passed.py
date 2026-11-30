"""the standalone replanner's :class:`~tempo.aim_evaluator.AimEvaluator`
measures ``passed(id)`` as a route's ``run(passed(...))`` does: the robot's
projection onto the segment against the element's. It sees no arrival, so an
element at or past the end, or closer to it than the end tolerance, arms once
the robot's projection comes within that tolerance of the end. Mirrors the C++
``ReactiveEvaluatorTest`` passed cases."""

from __future__ import annotations

import math

import pytest

from .conftest import _MINIMAL_PACK_TOML, requires_native

# centered at (4, 4).
_CORNER = """
[[field.zones]]
id = "cornerZone"
type = "rectangle"
minM = [2.0, 2.0]
maxM = [6.0, 6.0]
"""


@pytest.fixture
def corner_pack():
    from tempo.game_pack import GamePack
    with GamePack.from_toml(_MINIMAL_PACK_TOML + _CORNER) as pack:
        yield pack


def _evaluator(pack, end, tolerance_m=0.0):
    from tempo._aim import Aim
    from tempo.aim_evaluator import AimEvaluator
    from tempo.condition import Condition
    from tempo._geometry import _Point
    aims = [Aim.heading(1.0).when(Condition.passed("cornerZone"))]
    return AimEvaluator(aims, pack, _Point(0.0, 4.0), end, None, tolerance_m)


def _armed(evaluator, x, y, t):
    from tempo._geometry import _Pose
    return not math.isnan(evaluator.override_rad(_Pose(x, y, 0.0), t))


@requires_native
def test_passed_arms_on_the_robots_projection_not_its_distance(corner_pack):
    from tempo._geometry import _Point
    # cornerZone projects to 0.4 along (0, 4) -> (10, 4). At (3, 7) the robot
    # is 4.24 m from the start, 0.42 of the leg, but only 0.3 along it.
    evaluator = _evaluator(corner_pack, _Point(10.0, 4.0), 0.05)
    assert not _armed(evaluator, 3.0, 7.0, 0.0)
    assert _armed(evaluator, 4.0, 7.0, 0.02)


@requires_native
def test_passed_past_or_near_the_end_arms_within_the_end_tolerance(corner_pack):
    from tempo._geometry import _Point
    # 1.33 along the 3 m (0, 4) -> (3, 4): arms 5 cm short of the end.
    past = _evaluator(corner_pack, _Point(3.0, 4.0), 0.05)
    assert not _armed(past, 2.94, 4.0, 0.0)
    assert _armed(past, 2.96, 4.0, 0.02)
    # 3 cm short of the end of (0, 4) -> (4.03, 4), inside the 5 cm
    # tolerance: arms 5 cm short too, before the robot reaches it.
    near = _evaluator(corner_pack, _Point(4.03, 4.0), 0.05)
    assert not _armed(near, 3.97, 4.0, 0.0)
    assert _armed(near, 3.99, 4.0, 0.02)
    # with no end tolerance an element past the end arms on the target line.
    exact = _evaluator(corner_pack, _Point(3.0, 4.0))
    assert not _armed(exact, 2.99, 4.0, 0.0)
    assert _armed(exact, 3.0, 4.0, 0.02)


@requires_native
def test_the_replanner_hands_its_evaluator_the_default_translation_tolerance(corner_pack):
    from dataclasses import replace

    from tempo._heading_spec import HeadingSpec
    from tempo._aim import Aim
    from tempo.alliance import Alliance
    from tempo.condition import Condition
    from tempo.config import _ResolvedConfig
    from tempo.replanner import Replanner
    from tempo.types import FollowerGains, ReplanSettings, TrajectoryConstraints
    from tempo._geometry import _Point, _Pose
    config = replace(
        _ResolvedConfig(
            replan_settings=ReplanSettings.defaults(),
            constraints=TrajectoryConstraints(5.0, 6.0, 7.0, 0.0, 0.0),
            gains=FollowerGains(3.0, 0.0, 0.1, 4.0, 0.0, 0.1),
            robot_radius_m=0.4,
        ),
        default_translation_tolerance_m=0.2,
    )
    aims = [Aim.heading(1.0).when(Condition.passed("cornerZone"))]
    with Replanner.build(corner_pack, config, Alliance.NEUTRAL, HeadingSpec.hold(0.0),
                         _Pose(0.0, 8.0, 0.0), _Point(3.0, 8.0), 0.0,
                         aims=aims) as replanner:
        evaluator = replanner._reactive_eval
        # (0, 8) -> (3, 8): cornerZone projects to 1.33, so it arms 20 cm short.
        assert not _armed(evaluator, 2.79, 8.0, 0.0)
        assert _armed(evaluator, 2.81, 8.0, 0.02)


def _windowed(pack, progress):
    from tempo._aim import Aim
    from tempo.aim_evaluator import AimEvaluator
    from tempo._geometry import _Point
    # an aim from 0.2 to 0.5 inside one from 0.1 to the end of the leg.
    aims = [Aim.supplied(lambda: 1.0).from_(0.1),
            Aim.supplied(lambda: 2.0).from_(0.2).until(0.5)]
    evaluator = AimEvaluator(aims, pack, _Point(0.0, 4.0), _Point(10.0, 4.0))
    evaluator._progress_from(lambda pose, now_s: progress[0])
    return evaluator


@requires_native
def test_a_window_retires_at_its_end_and_never_rearms(corner_pack):
    from tempo._geometry import _Pose
    progress = [0.0]
    evaluator = _windowed(corner_pack, progress)
    pose = _Pose(0.0, 4.0, 0.0)

    def heading_at(fraction, t):
        progress[0] = fraction
        return evaluator.override_rad(pose, t)

    assert math.isnan(heading_at(0.05, 0.00))
    assert heading_at(0.15, 0.02) == pytest.approx(1.0)
    assert heading_at(0.30, 0.04) == pytest.approx(2.0)
    # the window ends: the heading returns to the aim armed before it.
    assert heading_at(0.50, 0.06) == pytest.approx(1.0)
    # a replan that reads an earlier fraction does not arm the window again.
    assert heading_at(0.30, 0.08) == pytest.approx(1.0)


@requires_native
def test_a_supplied_aim_resolves_by_the_type_it_returns(corner_pack):
    from tempo._aim import Aim
    from tempo.aim_evaluator import AimEvaluator
    from tempo._geometry import _Point, _Pose

    class Rotation:
        def radians(self):
            return -0.5

    value = [None]
    evaluator = AimEvaluator([Aim.supplied(lambda: value[0]).from_(0.0)], corner_pack,
                             _Point(0.0, 4.0), _Point(10.0, 4.0))
    pose = _Pose(1.0, 1.0, 0.0)
    assert math.isnan(evaluator.override_rad(pose, 0.0))
    value[0] = 0.75
    assert evaluator.override_rad(pose, 0.02) == pytest.approx(0.75)
    value[0] = Rotation()
    assert evaluator.override_rad(pose, 0.04) == pytest.approx(-0.5)
    value[0] = _Point(1.0, 3.0)
    assert evaluator.override_rad(pose, 0.06) == pytest.approx(math.pi / 2)
    value[0] = _Point(float("nan"), 3.0)
    assert math.isnan(evaluator.override_rad(pose, 0.08))
