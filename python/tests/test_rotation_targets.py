"""rotation_target and aim_target: how each form lowers, the shared argument
and freeze messages in ``tests/fixtures/api/rotationMessages.json``, and the
differential-drive refusal. Mirrors the Java ``AimAuthoringTest`` and the C++
rotation tests; every binding reads the same message texts."""

from __future__ import annotations

import json
import math
from pathlib import Path

import pytest

from tempo.composer import Composer
from tempo.condition import Condition
from tempo._route_serializer import _aims_obj
from tempo._geometry import _Point, _Pose

from .conftest import requires_native

_MESSAGES = json.loads(
    (Path(__file__).resolve().parents[2] / "tests/fixtures/api/rotationMessages.json").read_text())
HUB = _Point(8.0, 4.0)


def _message(section: str, key: str, **values) -> str:
    return _MESSAGES[section][key]["message"].format(**values)


@pytest.fixture(autouse=True)
def _configured():
    import tempo.tempo_facade as facade
    from .conftest import _make_test_config
    previous = facade.Tempo._active_config
    facade.Tempo._active_config = _make_test_config()
    yield
    facade.Tempo._active_config = previous


def _leg() -> Composer:
    return Composer.start_at(_Pose(0.0, 0.0, 0.5)).to(_Point(5.0, 0.0))


def _segments(composer: Composer):
    composer._close_open_leg()
    return composer._segments


def _aims(composer: Composer) -> list:
    return _aims_obj(_segments(composer)[0].aims)


class _Rotation:
    def __init__(self, rad: float) -> None:
        self._rad = rad

    def radians(self) -> float:
        return self._rad


def test_the_fixture_names_the_python_error_kinds():
    kinds = _MESSAGES["errorKinds"]
    assert kinds["argument"]["python"] == "ValueError"
    assert kinds["state"]["python"] == "RuntimeError"


# rotation_target


def test_rotation_targets_stack_as_keyframes_along_the_leg():
    composer = (_leg().rotation_target(0.75, 1.0)
                .rotation_target(0.25, _Rotation(-0.5), 2.0)
                .rotation_target(0.5, 0.25, turn_rate=3.0))
    spec = _segments(composer)[0]
    frames = [(k.at_fraction, k.angle_rad, k.max_turn_rate_rad_s)
              for k in spec.rotation.keyframes]
    assert frames == [(0.25, -0.5, 2.0), (0.5, 0.25, 3.0), (0.75, 1.0, None)]
    assert spec.aims == []


def test_a_rotation_target_at_the_end_sets_the_next_legs_start_heading():
    composer = _leg().rotation_target(1.0, 1.25)
    composer.to(_Point(6.0, 0.0))
    first, second = _segments(composer)
    assert first.rotation.keyframes[-1].angle_rad == 1.25
    assert second.rotation.start_heading_rad == 1.25


@pytest.mark.parametrize("fraction, spelled", [
    (-0.1, "-0.1"), (1.5, "1.5"), (math.nan, "NaN"), (math.inf, "Infinity")])
def test_rotation_target_position_outside_the_leg_is_refused(fraction, spelled):
    with pytest.raises(ValueError) as raised:
        _leg().rotation_target(fraction, 1.0)
    assert str(raised.value) == _message("authoring", "targetPosition", value=spelled)


@pytest.mark.parametrize("heading, spelled", [
    (math.nan, "NaN"), (math.inf, "Infinity"), (_Rotation(-math.inf), "-Infinity")])
def test_rotation_target_heading_must_be_finite(heading, spelled):
    with pytest.raises(ValueError) as raised:
        _leg().rotation_target(0.5, heading)
    assert str(raised.value) == _message("authoring", "targetHeading", value=spelled)


@pytest.mark.parametrize("rate, spelled", [
    (0.0, "0.0"), (-1.0, "-1.0"), (math.nan, "NaN"), (math.inf, "Infinity")])
def test_a_turn_rate_must_be_positive_and_finite(rate, spelled):
    expected = _message("authoring", "turnRate", value=spelled)
    with pytest.raises(ValueError) as raised:
        _leg().rotation_target(0.5, 1.0, rate)
    assert str(raised.value) == expected
    with pytest.raises(ValueError) as raised:
        _leg().aim_target(HUB, turn_rate=rate)
    assert str(raised.value) == expected
    with pytest.raises(ValueError) as raised:
        _leg().aim_target(0.5, HUB, rate)
    assert str(raised.value) == expected


def test_a_rejected_target_leaves_the_leg_unchanged():
    composer = _leg()
    with pytest.raises(ValueError):
        composer.rotation_target(0.5, 1.0, -1.0)
    with pytest.raises(ValueError):
        composer.aim_target(0.7, 0.2, HUB)
    spec = _segments(composer)[0]
    assert spec.rotation.keyframes == [] and spec.aims == []


# aim_target


def test_a_whole_drive_aim_arms_at_the_start():
    assert _aims(_leg().aim_target(HUB)) == [
        {"kind": "TOWARD_POINT", "x": 8.0, "y": 4.0, "atFraction": 0.0}]


def test_a_whole_drive_aim_clears_the_waypoint_heading():
    composer = Composer.start_at(_Pose(0.0, 0.0, 0.5)).to(5.0, 0.0, 1.0).aim_target(HUB)
    spec = _segments(composer)[0]
    assert spec.rotation.keyframes == []
    assert len(spec.aims) == 1


def test_an_aim_from_a_fraction_holds_to_the_end():
    assert _aims(_leg().aim_target(0.4, HUB)) == [
        {"kind": "TOWARD_POINT", "x": 8.0, "y": 4.0, "atFraction": 0.4}]


def test_a_window_carries_its_end():
    assert _aims(_leg().aim_target(0.2, 0.7, HUB)) == [
        {"kind": "TOWARD_POINT", "x": 8.0, "y": 4.0, "atFraction": 0.2, "untilFraction": 0.7}]


def test_a_window_to_the_end_of_the_leg_carries_no_end():
    assert _aims(_leg().aim_target(0.2, 1.0, HUB)) == [
        {"kind": "TOWARD_POINT", "x": 8.0, "y": 4.0, "atFraction": 0.2}]


def test_a_condition_starts_an_aim():
    predicate = lambda: True  # noqa: E731
    assert _aims(_leg().aim_target(Condition.when(predicate), HUB)) == [
        {"kind": "TOWARD_POINT", "x": 8.0, "y": 4.0, "conditionKind": "PREDICATE"}]
    assert _aims(_leg().aim_target(Condition.entered("zone"), HUB)) == [
        {"kind": "TOWARD_POINT", "x": 8.0, "y": 4.0,
         "conditionKind": "ENTERED", "conditionName": "zone"}]


def test_a_turn_rate_comes_last_positionally_or_by_keyword():
    expected = {"kind": "TOWARD_POINT", "x": 8.0, "y": 4.0, "atFraction": 0.0,
                "turnRateRadS": 2.0}
    assert _aims(_leg().aim_target(HUB, 2.0)) == [expected]
    assert _aims(_leg().aim_target(HUB, turn_rate=2.0)) == [expected]
    assert _aims(_leg().aim_target(0.2, 0.7, HUB, 3)) == [
        {"kind": "TOWARD_POINT", "x": 8.0, "y": 4.0, "atFraction": 0.2,
         "untilFraction": 0.7, "turnRateRadS": 3.0}]
    assert _aims(_leg().aim_target(Condition.always(), HUB, 1.5)) == [
        {"kind": "TOWARD_POINT", "x": 8.0, "y": 4.0, "conditionKind": "ALWAYS",
         "turnRateRadS": 1.5}]
    with pytest.raises(TypeError):
        _leg().aim_target(HUB, 2.0, turn_rate=2.0)


def test_a_pose_and_wpimath_shaped_points_aim_at_their_translation():
    class Translation:
        def X(self):  # noqa: N802
            return 3.0

        def Y(self):  # noqa: N802
            return 2.0

    assert _aims(_leg().aim_target(_Pose(8.0, 4.0, 1.0)))[0] == {
        "kind": "TOWARD_POINT", "x": 8.0, "y": 4.0, "atFraction": 0.0}
    assert _aims(_leg().aim_target(Translation()))[0] == {
        "kind": "TOWARD_POINT", "x": 3.0, "y": 2.0, "atFraction": 0.0}


def test_a_callable_is_a_supplied_target():
    composer = _leg().aim_target(0.3, 0.8, lambda: HUB)
    assert _aims(composer) == [{"kind": "SUPPLIED", "atFraction": 0.3, "untilFraction": 0.8}]
    assert _aims(_leg().aim_target(lambda: 0.5)) == [{"kind": "SUPPLIED", "atFraction": 0.0}]


def test_an_aim_needs_a_point_last():
    with pytest.raises(TypeError):
        _leg().aim_target()
    with pytest.raises(TypeError):
        _leg().aim_target(0.5, 0.7)
    with pytest.raises(TypeError):
        _leg().aim_target(object())
    with pytest.raises(ValueError):
        _leg().aim_target(None)
    with pytest.raises(TypeError):
        _leg().aim_target(0.1, 0.2, 0.3, HUB, 1.0)


@pytest.mark.parametrize("args, spelled", [
    ((1.5, HUB), "1.5"), ((-0.1, HUB), "-0.1"), ((math.nan, HUB), "NaN"),
    ((-0.2, 0.5, HUB), "-0.2"), ((0.2, 1.1, HUB), "1.1")])
def test_an_aim_position_outside_the_leg_is_refused(args, spelled):
    with pytest.raises(ValueError) as raised:
        _leg().aim_target(*args)
    assert str(raised.value) == _message("authoring", "aimPosition", value=spelled)


@pytest.mark.parametrize("start, end, spelled", [
    (0.7, 0.2, ("0.7", "0.2")), (0.5, 0.5, ("0.5", "0.5")), (1.0, 1.0, ("1.0", "1.0"))])
def test_a_window_must_start_before_it_ends(start, end, spelled):
    with pytest.raises(ValueError) as raised:
        _leg().aim_target(start, end, HUB)
    assert str(raised.value) == _message("authoring", "aimWindow",
                                         **{"from": spelled[0], "to": spelled[1]})


def test_conditions_that_cannot_start_an_aim_are_refused():
    conditions = {"progress": Condition.progress(0.5), "remaining": Condition.remaining(1.0),
                  "match_time": Condition.match_time(3.0)}
    rejected = _MESSAGES["authoring"]["aimCondition"]["rejected"]["python"]
    assert sorted(conditions) == sorted(rejected)
    for kind, condition in conditions.items():
        with pytest.raises(ValueError) as raised:
            _leg().aim_target(condition, HUB)
        assert str(raised.value) == _message("authoring", "aimCondition", kind=kind)


def test_the_removed_rotation_spellings_are_gone():
    import tempo
    assert not hasattr(tempo, "Aim")
    assert "Aim" not in tempo.__all__
    assert not hasattr(Composer, "facing")
    assert not hasattr(Composer, "hold_heading")


# the differential-drive refusal at freeze


@pytest.fixture
def tank(minimal_pack):
    import tempo.tempo_facade as facade
    from tempo.config import _ResolvedConfig
    from tempo.types import FollowerGains, ReplanSettings, TrajectoryConstraints

    facade.Tempo._active_config = _ResolvedConfig(
        replan_settings=ReplanSettings.defaults(),
        constraints=TrajectoryConstraints(4.5, 5.0, 6.0, 0.0, 0.0),
        gains=FollowerGains.defaults(),
        robot_radius_m=0.2,
        drivetrain_type="differential",
        track_width_m=0.6,
    )
    return minimal_pack


def _tank_route() -> Composer:
    return Composer.start_at(_Pose(2.0, 2.0, 0.0)).to(_Point(4.0, 2.0))


@requires_native
def test_a_rotation_target_on_a_tank_leg_is_refused_at_freeze(tank):
    route = _tank_route().to(_Point(6.0, 2.0)).rotation_target(0.5, 1.0)
    with pytest.raises(RuntimeError) as raised:
        route._freeze()
    assert str(raised.value) == _message("freeze", "tankRotationTarget", leg=2)
    # a rotation target at the end is still a rotation target.
    with pytest.raises(RuntimeError) as raised:
        _tank_route().rotation_target(1.0, 1.0)._freeze()
    assert str(raised.value) == _message("freeze", "tankRotationTarget", leg=1)


@requires_native
def test_an_aim_target_on_a_tank_leg_is_refused_at_freeze(tank):
    with pytest.raises(RuntimeError) as raised:
        _tank_route().aim_target(_Point(8.0, 8.0))._freeze()
    assert str(raised.value) == _message("freeze", "tankAimTarget", leg=1)
    with pytest.raises(RuntimeError) as raised:
        _tank_route().to(_Point(6.0, 2.0)).to(_Point(8.0, 2.0)).aim_target(
            0.2, 0.5, lambda: None)._freeze()
    assert str(raised.value) == _message("freeze", "tankAimTarget", leg=3)


@requires_native
def test_a_tank_leg_with_both_names_the_rotation_target(tank):
    route = _tank_route().aim_target(_Point(8.0, 8.0)).rotation_target(0.5, 1.0)
    with pytest.raises(RuntimeError) as raised:
        route._freeze()
    assert str(raised.value) == _message("freeze", "tankRotationTarget", leg=1)


@requires_native
def test_a_tank_keeps_a_waypoint_heading_only_where_it_stops(tank):
    from tempo.arrival import Arrival

    def built(route):
        auto = route._new_runtime_for_testing()
        try:
            auto._ensure_native()
            assert auto._native_rt is not None
        finally:
            auto.close()

    # the last leg, and a leg the next one leaves from a stop or a wait.
    built(Composer.start_at(_Pose(2.0, 2.0, 0.0)).to(4.0, 2.0)
          .to(_Pose(6.0, 4.0, math.pi / 2)))
    built(Composer.start_at(_Pose(2.0, 2.0, 0.0)).to(4.0, 2.0, 0.0)
          .arrival(Arrival.STOP).to(6.0, 4.0))
    built(Composer.start_at(_Pose(2.0, 2.0, 0.0)).to(_Pose(4.0, 2.0, 0.0))
          .arrival(Arrival.pause(0.5)).to(6.0, 4.0))
    # carried through: refused, naming the leg.
    with pytest.raises(RuntimeError) as raised:
        (Composer.start_at(_Pose(2.0, 2.0, 0.0)).to(4.0, 2.0)
         .to(6.0, 2.0, 0.0).to(8.0, 4.0))._freeze()
    assert str(raised.value) == _message("freeze", "tankWaypointHeading", leg=2)
    with pytest.raises(RuntimeError) as raised:
        (Composer.start_at(_Pose(2.0, 2.0, 0.0)).to(_Pose(4.0, 2.0, 0.0))
         .arrival(Arrival.through(0.5)).to(6.0, 4.0))._freeze()
    assert str(raised.value) == _message("freeze", "tankWaypointHeading", leg=1)


@requires_native
def test_a_tank_waypoint_heading_on_an_arrive_with_leg_is_accepted(tank):
    class Align:
        def initialize(self): pass
        def execute(self): pass
        def isFinished(self): return True
        def end(self, interrupted): pass
        def getRequirements(self): return set()
        def getName(self): return "align"

    # the leg after an arrive_with leg always starts from a stop.
    route = (Composer.start_at(_Pose(2.0, 2.0, 0.0)).to(4.0, 2.0, 0.0)
             .arrive_with(Align()).to(6.0, 4.0))
    auto = route._new_runtime_for_testing()
    try:
        auto._ensure_native()
        assert auto._native_rt is not None
    finally:
        auto.close()


@requires_native
def test_a_standalone_replanner_aims_within_the_lowered_angular_limit(minimal_pack):
    """the limit an aim turns at is the robot's angular velocity lowered by the
    drive's own angular constraint, the limit the planned profile uses."""
    from dataclasses import replace

    from tempo._aim import Aim
    from tempo.alliance import Alliance
    from tempo.replanner import Replanner
    from tempo.types import TrajectoryConstraints
    from .conftest import _make_test_config

    base = _make_test_config()
    for robot, leg, expected in ((3.0, 1.5, 1.5), (1.0, 2.0, 1.0), (3.0, 0.0, 3.0)):
        config = replace(base, max_angular_velocity_radps=robot,
                         constraints=TrajectoryConstraints(5.0, 6.0, 7.0, 0.0, 0.0, 0.0, leg))
        with Replanner.build(minimal_pack, config, Alliance.NEUTRAL, None,
                             _Pose(2.0, 5.0, 0.0), _Point(8.0, 5.0), 0.0,
                             aims=[Aim.toward(_Point(8.0, 9.0)).from_(0.0)]) as replanner:
            assert replanner._reactive_eval._max_rate_rad_s == expected


@requires_native
def test_a_tank_leg_reports_a_target_before_its_waypoint_heading(tank):
    with pytest.raises(RuntimeError) as raised:
        (Composer.start_at(_Pose(2.0, 2.0, 0.0)).to(4.0, 2.0, 0.0)
         .rotation_target(0.5, 1.0).to(6.0, 4.0))._freeze()
    assert str(raised.value) == _message("freeze", "tankRotationTarget", leg=1)
    with pytest.raises(RuntimeError) as raised:
        (Composer.start_at(_Pose(2.0, 2.0, 0.0)).to(4.0, 2.0)
         .aim_target(0.5, _Point(8.0, 8.0)).rotation_target(1.0, 0.0)
         .to(6.0, 4.0))._freeze()
    assert str(raised.value) == _message("freeze", "tankRotationTarget", leg=1)


def test_validation_reads_the_position_first_then_the_heading_then_the_rate():
    with pytest.raises(ValueError) as raised:
        _leg().rotation_target(1.5, math.nan, -1.0)
    assert str(raised.value) == _message("authoring", "targetPosition", value="1.5")
    with pytest.raises(ValueError) as raised:
        _leg().rotation_target(0.5, math.nan, -1.0)
    assert str(raised.value) == _message("authoring", "targetHeading", value="NaN")
    # an aim target's positions come before its point and its rate.
    with pytest.raises(ValueError) as raised:
        _leg().aim_target(1.5, object(), -1.0)
    assert str(raised.value) == _message("authoring", "aimPosition", value="1.5")
    with pytest.raises(ValueError) as raised:
        _leg().aim_target(0.7, 0.2, object())
    assert str(raised.value) == _message("authoring", "aimWindow", **{"from": "0.7", "to": "0.2"})
    with pytest.raises(ValueError) as raised:
        _leg().aim_target(Condition.progress(0.5), object())
    assert str(raised.value) == _message("authoring", "aimCondition", kind="progress")


@requires_native
def test_a_supplied_value_of_the_wrong_type_ends_the_run(minimal_pack):
    answers = iter([0.5, "north"])
    route = (Composer.start_at(_Pose(2.0, 5.0, 0.0)).to(_Point(8.0, 5.0))
             .aim_target(lambda: next(answers)))
    auto = route._new_runtime_for_testing()
    try:
        auto.tick(_Pose(2.0, 5.0, 0.0), 0.0)
        with pytest.raises(TypeError) as raised:
            auto.tick(_Pose(2.0, 5.0, 0.0), 0.02)
        message = str(raised.value)
        assert message.startswith("[Tempo] an aim target's callable returned str 'north'")
        assert "Translation2d" in message and "Rotation2d" in message and "None" in message
        assert not auto._is_tick_fault(raised.value)
        assert auto.phase is auto.Phase.CANCELLED
        assert auto.is_complete(0.04)
    finally:
        auto.close()


@requires_native
def test_the_core_accepts_windows_and_supplied_aims(minimal_pack):
    route = (Composer.start_at(_Pose(2.0, 5.0, 0.0)).to(_Point(8.0, 5.0))
             .aim_target(0.2, 0.6, _Point(8.0, 9.0))
             .aim_target(Condition.always(), lambda: 0.5, 2.0))
    auto = route._new_runtime_for_testing()
    try:
        auto._ensure_native()
        assert auto._native_rt is not None
        assert auto.tick(_Pose(2.0, 5.0, 0.0), 0.0) is not None
    finally:
        auto.close()
