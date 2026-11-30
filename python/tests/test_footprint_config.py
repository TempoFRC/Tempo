"""frame, bumper and whole-outline geometry, validation and copies."""

from dataclasses import FrozenInstanceError
import math

import pytest

import tempo
from tempo.config import (
    BumperConfigs,
    Corner,
    LimitsConfigs,
    MecanumConfigs,
    RobotFootprint,
    TempoConfig,
)
from tempo._geometry import _Point
from .conftest import config_refusal, requires_native


def _base() -> TempoConfig:
    return (TempoConfig().with_mecanum(MecanumConfigs())
            .with_limits(LimitsConfigs().max_velocity(4.0).max_acceleration(3.0)))


def _framed(bumpers=None, width=0.6, length=0.7) -> TempoConfig:
    config = _base().with_frame(width, length)
    return config if bumpers is None else config.with_bumpers(bumpers)


def _outline(bumpers=None, width=0.6, length=0.7) -> RobotFootprint:
    return _framed(bumpers, width, length).resolved_footprint()


def _xy(footprint: RobotFootprint) -> list:
    return [(p.x_m, p.y_m) for p in footprint._vertices]


def _assert_outline(footprint: RobotFootprint, expected: list) -> None:
    actual = _xy(footprint)
    assert len(actual) == len(expected)
    for got, want in zip(actual, expected):
        assert got == pytest.approx(want, abs=1e-12)


@requires_native
@pytest.mark.parametrize("side,heading", [
    ("front_thickness", 0), ("back_thickness", math.pi),
    ("left_thickness", -math.pi / 2), ("right_thickness", math.pi / 2),
])
def test_asymmetric_bumper_changes_native_route_and_clears_wall(side, heading):
    from tempo.alliance import Alliance
    from tempo._heading_spec import HeadingSpec
    from tempo.game_pack import GamePack
    from tempo.replanner import Replanner
    from tempo._geometry import _Pose

    toml = """[meta]
name="bumper clearance"
year=2026
version=1
[field]
lengthM=12.0
widthM=12.0
origin="alwaysBlue"
symmetry="none"
[[obstacles]]
id="wall"
shape="rectangle"
minM=[5.6,4.0]
maxM=[6.6,6.0]
"""
    with GamePack.from_toml(toml) as pack:
        for thickness in (0, 0.4):
            bumpers = getattr(BumperConfigs(), side)(thickness)
            config = _framed(bumpers, 0.6, 0.6)._resolved()
            assert config.robot_radius_m == pytest.approx(math.hypot(0.3 + thickness, 0.3))
            with Replanner.build(pack, config, Alliance.BLUE, HeadingSpec.hold(heading),
                                 _Pose(5, 2, heading), _Point(5, 8), 0) as planner:
                poses = planner.planned_poses(1000)
                assert len(poses) == 1000
                for pose in poses:
                    overlaps = (pose.x + 0.3 + thickness > 5.6 + 1e-7
                                and pose.x - 0.3 < 6.6 - 1e-7
                                and pose.y + 0.3 > 4 + 1e-7
                                and pose.y - 0.3 < 6 - 1e-7)
                    assert not overlaps, f"Bumper contact at {pose}"
                detour = max(abs(pose.x - 5) for pose in poses)
                assert detour < 1e-7 if thickness == 0 else detour > 0.09
                assert poses[-1].x == pytest.approx(5, abs=1e-5)
                assert poses[-1].y == pytest.approx(8, abs=1e-5)


def test_root_exports_the_bumper_config():
    assert tempo.BumperConfigs is BumperConfigs
    assert "BumperConfigs" in tempo.__all__
    assert "Corner" in tempo.__all__
    assert not hasattr(BumperConfigs, "builder")
    assert not hasattr(BumperConfigs, "build")


@pytest.mark.parametrize("thickness_m", [0.0, 0.075, 0.2])
def test_frame_and_uniform_bumpers(thickness_m):
    bumpers = BumperConfigs()
    assert bumpers.thickness(thickness_m) is bumpers
    x, y = 0.35 + thickness_m, 0.3 + thickness_m
    outline = _outline(bumpers)
    _assert_outline(outline, [(x, -y), (x, y), (-x, y), (-x, -y)])
    assert outline.circumradius_m == pytest.approx(math.hypot(x, y))


def test_omitted_bumpers_resolve_the_frame_outline():
    assert _outline() == RobotFootprint.rectangle(0.6, 0.7)


def test_a_side_beats_the_general_thickness_in_either_order():
    after = (BumperConfigs().thickness(0.1).front_thickness(0.2).back_thickness(0.05)
             .left_thickness(0.03).right_thickness(0.0))
    before = (BumperConfigs().front_thickness(0.2).back_thickness(0.05)
              .left_thickness(0.03).right_thickness(0.0).thickness(0.1))
    expected = [(0.55, -0.3), (0.55, 0.33), (-0.4, 0.33), (-0.4, -0.3)]
    _assert_outline(_outline(after), expected)
    _assert_outline(_outline(before), expected)


@pytest.mark.parametrize("method", [
    "thickness", "front_thickness", "back_thickness", "left_thickness", "right_thickness",
    "round_corners", "chamfer_corners",
])
def test_every_bumper_call_returns_the_same_object(method):
    bumpers = BumperConfigs()
    assert getattr(bumpers, method)(0.05) is bumpers


@pytest.mark.parametrize("method, arguments", [
    ("round_corner", (Corner.FRONT_LEFT, 0.05)),
    ("chamfer_corner", (Corner.FRONT_LEFT, 0.05)),
    ("square_corner", (Corner.FRONT_LEFT,)),
])
def test_every_corner_call_returns_the_same_object(method, arguments):
    bumpers = BumperConfigs()
    assert getattr(bumpers, method)(*arguments) is bumpers


def test_unset_corners_are_square():
    assert len(_outline(BumperConfigs().thickness(0.1)).vertices) == 4


def test_each_corner_shape_has_its_geometry():
    size = 0.04
    x, y = 0.45, 0.4
    chamfered = _outline(BumperConfigs().thickness(0.1).chamfer_corner(Corner.FRONT_RIGHT, size))
    _assert_outline(chamfered, [(x - size, -y), (x, -y + size), (x, y), (-x, y), (-x, -y)])

    rounded = _outline(BumperConfigs().thickness(0.1).round_corner(Corner.FRONT_RIGHT, size))
    assert len(rounded.vertices) == 4 - 1 + 5
    points = _xy(rounded)[:5]
    center = (x - size, -y + size)
    for point in points:
        assert math.hypot(point[0] - center[0], point[1] - center[1]) == pytest.approx(size)
    assert points[0] == pytest.approx((x - size, -y))
    assert points[-1] == pytest.approx((x, -y + size))


def test_a_corner_beats_the_all_corners_shape_in_either_order():
    after = (BumperConfigs().thickness(0.08).chamfer_corners(0.03)
             .round_corner(Corner.FRONT_LEFT, 0.04).square_corner(Corner.BACK_RIGHT))
    before = (BumperConfigs().round_corner(Corner.FRONT_LEFT, 0.04)
              .square_corner(Corner.BACK_RIGHT).thickness(0.08).chamfer_corners(0.03))
    assert _xy(_outline(after)) == _xy(_outline(before))
    # front-right chamfered (2), front-left rounded (5), back-left chamfered (2), back-right square
    assert len(_outline(after).vertices) == 2 + 5 + 2 + 1


def test_the_later_of_round_and_chamfer_corners_wins():
    assert _xy(_outline(BumperConfigs().round_corners(0.04).chamfer_corners(0.03))) == _xy(
        _outline(BumperConfigs().chamfer_corners(0.03)))
    assert _xy(_outline(BumperConfigs().chamfer_corners(0.03).round_corners(0.04))) == _xy(
        _outline(BumperConfigs().round_corners(0.04)))


def test_calling_a_setter_twice_keeps_the_last_value():
    assert _xy(_outline(BumperConfigs().thickness(0.2).thickness(0.1))) == _xy(
        _outline(BumperConfigs().thickness(0.1)))
    assert _xy(_outline(BumperConfigs().front_thickness(0.2).front_thickness(0.1))) == _xy(
        _outline(BumperConfigs().front_thickness(0.1)))
    assert _xy(_outline(BumperConfigs().round_corner(Corner.BACK_LEFT, 0.05)
                        .chamfer_corner(Corner.BACK_LEFT, 0.02))) == _xy(
        _outline(BumperConfigs().chamfer_corner(Corner.BACK_LEFT, 0.02)))


def test_with_bumpers_copies_the_group():
    bumpers = BumperConfigs().thickness(0.1).round_corner(Corner.FRONT_LEFT, 0.04)
    config = _framed(bumpers)
    expected = _xy(config.resolved_footprint())
    bumpers.front_thickness(0.3).chamfer_corners(0.02).square_corner(Corner.FRONT_LEFT)
    assert _xy(config.resolved_footprint()) == expected


@pytest.mark.parametrize("invalid", [-0.1, 0.0, math.nan, math.inf, -math.inf, None, "invalid"])
@pytest.mark.parametrize("axis", [0, 1])
def test_frame_dimensions_must_be_finite_and_positive(invalid, axis):
    dimensions = [0.6, 0.7]
    dimensions[axis] = invalid
    with pytest.raises(ValueError, match="frame"):
        TempoConfig().with_frame(*dimensions)


@pytest.mark.parametrize("invalid", [-0.1, math.nan, math.inf, -math.inf, None, "invalid"])
@pytest.mark.parametrize("method", [
    "thickness", "front_thickness", "back_thickness", "left_thickness", "right_thickness",
])
def test_invalid_thickness_does_not_change_the_group(invalid, method):
    bumpers = BumperConfigs().thickness(0.08).chamfer_corners(0.03)
    expected = _xy(_outline(bumpers))
    with pytest.raises(ValueError, match="thickness"):
        getattr(bumpers, method)(invalid)
    assert _xy(_outline(bumpers)) == expected


@pytest.mark.parametrize("invalid", [0.0, -0.1, math.nan, math.inf])
@pytest.mark.parametrize("method, words", [
    ("round_corners", "round radius"), ("chamfer_corners", "chamfer size"),
])
def test_invalid_all_corner_size_is_refused(invalid, method, words):
    with pytest.raises(ValueError, match=words):
        getattr(BumperConfigs(), method)(invalid)


@pytest.mark.parametrize("method, arguments", [
    ("round_corner", (None, 0.04)),
    ("chamfer_corner", ("front", 0.04)),
    ("square_corner", (None,)),
])
def test_invalid_corner_does_not_change_the_group(method, arguments):
    bumpers = BumperConfigs().thickness(0.08)
    expected = _xy(_outline(bumpers))
    with pytest.raises(ValueError, match="corner"):
        getattr(bumpers, method)(*arguments)
    assert _xy(_outline(bumpers)) == expected


@pytest.mark.parametrize("method, words", [
    ("round_corner", "round radius"), ("chamfer_corner", "chamfer size"),
])
def test_invalid_one_corner_size_is_refused(method, words):
    with pytest.raises(ValueError, match=words):
        getattr(BumperConfigs(), method)(Corner.FRONT_LEFT, 0.0)


def test_a_whole_outline_with_a_frame_or_bumpers_is_refused_when_resolved():
    circle = RobotFootprint.circle(0.45)
    for config in (_base().with_footprint(circle).with_bumpers(BumperConfigs().thickness(0.1)),
                   _base().with_bumpers(BumperConfigs().thickness(0.1)).with_footprint(circle),
                   _base().with_footprint(circle).with_frame(0.6, 0.7)):
        with pytest.raises(ValueError) as refused:
            config._resolved()
        assert str(refused.value) == config_refusal("footprintAndFrame")


def test_bumpers_need_a_frame():
    with pytest.raises(ValueError) as refused:
        _base().with_bumpers(BumperConfigs().thickness(0.1))._resolved()
    assert str(refused.value) == config_refusal("bumpersNoFrame")


def test_with_bumpers_takes_only_the_group():
    for invalid in (0.1, None):
        with pytest.raises(ValueError, match="BumperConfigs"):
            TempoConfig().with_bumpers(invalid)


def test_with_footprint_takes_only_an_outline():
    for invalid in (0.1, None, BumperConfigs()):
        with pytest.raises(ValueError, match="RobotFootprint"):
            TempoConfig().with_footprint(invalid)


def test_a_whole_custom_outline_is_kept():
    vertices = [_Point(0.3, 0.0), _Point(0.0, 0.3), _Point(-0.3, 0.0)]
    custom = RobotFootprint.polygon(vertices)
    assert _base().with_footprint(custom).resolved_footprint() == custom


def test_resolved_values_are_frozen_and_independent_of_later_calls():
    bumpers = BumperConfigs().thickness(0.08)
    config = _framed(bumpers)
    resolved = config._resolved()
    expected = resolved.resolved_footprint()
    bumpers.front_thickness(0.2).round_corner(Corner.FRONT_LEFT, 0.04)
    config.with_frame(0.8, 0.8)
    assert resolved.resolved_footprint() == expected
    assert config.resolved_footprint() != expected
    with pytest.raises(FrozenInstanceError):
        resolved.footprint = RobotFootprint.circle(0.1)
    with pytest.raises(FrozenInstanceError):
        expected.circumradius_m = 0.1


def test_the_last_outline_call_wins():
    config = _base().with_footprint(RobotFootprint.circle(0.4)).with_footprint(
        RobotFootprint.circle(0.5))
    assert config.robot_radius_m == pytest.approx(0.5)
    assert _framed(width=0.5, length=0.5).with_frame(0.6, 0.7).resolved_footprint() == (
        RobotFootprint.rectangle(0.6, 0.7))
