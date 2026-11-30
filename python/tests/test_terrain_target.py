"""targeted crossing descriptors and their native planning transports."""

import ctypes
import json
import math

import pytest

from tempo import Alliance, Composer, Tempo, Terrain
from tempo._geometry import _Point, _Pose
from tempo._heading_spec import HeadingSpec
from tempo._route_serializer import serialize
from tempo._structs import CCrossing, CCrossingTarget, CTargetState
from tempo._native import _lib
from tempo.config import _ResolvedConfig
from tempo.game_pack import GamePack
from tempo.replanner import Replanner
from tempo.terrain import _crossing_parts
from tempo.types import FollowerGains, ReplanSettings, TempoException, TrajectoryConstraints


@pytest.fixture
def target_pack():
    pack = GamePack.from_toml('''
[meta]
name = "Target crossing"
year = 2026
version = 1
[field]
lengthM = 16.0
widthM = 8.0
origin = "alwaysBlue"
symmetry = "none"
[[terrain]]
id = "unused"
shape = "rectangle"
minM = [0.2, 0.2]
maxM = [0.4, 0.4]
alliance = "neutral"
[[terrain]]
id = "block"
shape = "rectangle"
minM = [7.0, 2.0]
maxM = [9.0, 6.0]
alliance = "neutral"
''')
    try:
        Tempo.use_game_pack_for_testing(pack)
        Tempo.configure(_ResolvedConfig(ReplanSettings.defaults(), TrajectoryConstraints(5, 6, 8.1, 0, 0),
                                    FollowerGains.defaults(), robot_radius_m=0.1))
        yield pack
    finally:
        Tempo.reset_for_testing()


def test_pose_target_uses_the_pose_heading():
    crossing = Terrain.named("block").target(_Pose(8, 5, 0.4))
    assert _crossing_parts((crossing, 0)) == ("block", 0, _Point(8, 5), 0.4)


def test_target_descriptors_are_immutable_and_each_call_replaces_heading():
    plain = Terrain.named("block")
    targeted = plain.target(_Pose(8, 5, 1.7))
    overridden = targeted.target(_Pose(8, 5, 1.7), 0.4)
    assert _crossing_parts((plain, 0)) == ("block", 0, None, None)
    assert _crossing_parts((targeted, 0)) == ("block", 0, _Point(8, 5), 1.7)
    assert _crossing_parts((overridden, 0)) == ("block", 0, _Point(8, 5), 0.4)
    assert _crossing_parts((overridden.target(_Point(3, 4)), 0)) == ("block", 0, _Point(3, 4), None)
    assert _crossing_parts((overridden.target(3, 4), 0)) == ("block", 0, _Point(3, 4), None)
    assert _crossing_parts((overridden.target(_Pose(3, 4, 0.8)), 0)) == ("block", 0, _Point(3, 4), 0.8)
    assert not hasattr(Terrain, "facing")


def test_pose_target_accepts_robotpy_and_named_pose_coordinate_spellings():
    class Rotation:
        def __init__(self, value): self.value = value
        def radians(self): return self.value

    class RobotPyPose:
        def X(self): return 8
        def Y(self): return 5
        def rotation(self): return Rotation(1.7)

    class NamedPose:
        def getX(self): return 8
        def getY(self): return 5
        def getRotation(self): return Rotation(1.7)

    for value in [RobotPyPose(), NamedPose()]:
        assert _crossing_parts((Terrain.named("block").target(value), 0)) == (
            "block", 0, _Point(8, 5), 1.7)
        for crossing in [Terrain.named("block").target(value, Rotation(0)),
                         Terrain.named("block").target(value, heading_rad=Rotation(0))]:
            assert _crossing_parts((crossing, 0)) == ("block", 0, _Point(8, 5), 0)


def test_point_and_xy_heading_overrides_accept_zero():
    terrain = Terrain.named("block")
    for crossing in [terrain.target(_Point(8, 5), 0),
                     terrain.target(_Point(8, 5), heading_rad=0),
                     terrain.target(8, 5, heading_rad=0)]:
        assert _crossing_parts((crossing, 0)) == ("block", 0, _Point(8, 5), 0)
    with pytest.raises(TypeError, match="only once"):
        terrain.target(_Pose(8, 5, 1.7), 0, heading_rad=0.4)
    with pytest.raises(TypeError, match="point, pose, or x/y"):
        terrain.target(8, heading_rad=0.4)


def test_real_robotpy_and_saved_pose_targets():
    pytest.importorskip("wpimath")
    from tempo.wpi import Pose
    from . import _robotpy as geometry

    terrain = Terrain.named("block")
    for pose in [geometry.Pose2d(8, 5, geometry.Rotation2d(0.6)), Pose.at(8, 5).heading(0.6)]:
        assert _crossing_parts((terrain.target(pose), 0))[3] == pytest.approx(0.6)
        assert _crossing_parts((terrain.target(pose, geometry.Rotation2d(0)), 0))[3] == 0
        assert _crossing_parts((terrain.target(pose, heading_rad=geometry.Rotation2d(0.3)), 0))[3] == pytest.approx(0.3)
    assert _crossing_parts((terrain.target(geometry.Translation2d(8, 5)), 0))[3] is None


@pytest.mark.parametrize("rotation_name,x_name,y_name", [
    ("rotation", "X", "Y"), ("getRotation", "getX", "getY"),
])
def test_missing_pose_rotation_rejects_inheritance_but_allows_override(rotation_name, x_name, y_name):
    class MissingRotationPose:
        reads = 0

        def missing_rotation(self):
            self.reads += 1
            return None

    pose = MissingRotationPose()
    setattr(pose, x_name, lambda: 8)
    setattr(pose, y_name, lambda: 5)
    setattr(pose, rotation_name, pose.missing_rotation)
    terrain = Terrain.named("block")
    with pytest.raises(ValueError, match="pose heading must not be None"):
        terrain.target(pose)
    assert pose.reads == 1
    pose.reads = 0
    for crossing in [terrain.target(pose, 0), terrain.target(pose, heading_rad=0)]:
        assert _crossing_parts((crossing, 0)) == ("block", 0, _Point(8, 5), 0)
    assert pose.reads == 0


@pytest.mark.parametrize("invalid", [math.nan, math.inf, -math.inf])
def test_nonfinite_target_values_are_rejected(invalid):
    class InvalidHeadingPose:
        def X(self): return 8
        def Y(self): return 5
        def rotation(self): return invalid

    terrain = Terrain.named("block")
    with pytest.raises(ValueError, match="must be finite"):
        terrain.target(invalid, 5)
    with pytest.raises(ValueError, match="must be finite"):
        terrain.target(8, invalid)
    with pytest.raises(ValueError, match="must be finite"):
        terrain.target(8, 5, heading_rad=invalid)
    with pytest.raises(ValueError, match="must be finite"):
        terrain.target(InvalidHeadingPose())
    with pytest.raises(ValueError, match="must be finite"):
        terrain.target(_Pose(invalid, 5, 0.2), 0)
    with pytest.raises(ValueError, match="must be finite"):
        terrain.target(_Pose(8, 5, 0.2), invalid)
    assert _crossing_parts((terrain.target(InvalidHeadingPose(), 0), 0))[3] == 0


def test_heading_without_target_is_rejected_at_authoring(target_pack):
    composer = Composer.start_at(_Pose(1, 4, 0.2)).to(_Point(15, 4))
    with pytest.raises(ValueError, match="heading requires a target"):
        composer.cross(Terrain("block", _heading_rad=0.4))


def test_target_layout_preserves_frozen_crossing_layout():
    assert ctypes.sizeof(CCrossing) == 16
    assert ctypes.sizeof(CCrossingTarget) == 32
    assert CCrossingTarget.crossing_index.offset == 0
    assert CCrossingTarget.target_x_m.offset == 8
    assert CCrossingTarget.target_y_m.offset == 16
    assert CCrossingTarget.heading_rad.offset == 24


@pytest.mark.parametrize("crossing,heading", [
    (Terrain.named("block").target(_Point(8, 5)), None),
    (Terrain.named("block").target(_Pose(8, 5, 1.7)), 1.7),
    (Terrain.named("block").target(_Pose(8, 5, 1.7), 0), 0),
    (Terrain.named("block").target(8, 5, heading_rad=0.4), 0.4),
    (Terrain.named("block").target(_Point(8, 5), 0.6), 0.6),
])
def test_native_auto_json_preserves_position_and_optional_heading(target_pack, crossing, heading):
    composer = Composer.start_at(_Pose(1, 4, 0.2)).to(_Point(15, 4)).cross(crossing)
    with composer._new_runtime_for_testing() as auto:
        payload = json.loads(serialize(_Pose(1, 4, 0.2), Alliance.BLUE,
                                       auto._segments_view(), 0, [], 0))
    target = payload["segments"][0]["crossings"][0]["target"]
    expected = {"xM": 8, "yM": 5}
    if heading is not None:
        expected["headingRad"] = heading
    assert target == expected


@pytest.mark.parametrize("heading", [None, 0.4, 0])
@pytest.mark.parametrize("vias,caps", [([], []), ([_Point(12, 4)], []), ([_Point(12, 4)], [0.8])])
def test_direct_constructor_preserves_targets_with_optional_vias(target_pack, heading, vias, caps):
    terrain = Terrain.named("block")
    if heading is None:
        crossing = terrain.target(_Point(8, 5))
    elif heading == 0:
        crossing = terrain.target(_Pose(8, 5, 1.7), 0)
    else:
        crossing = terrain.target(_Pose(8, 5, heading))
    with Replanner.build(
        target_pack, Tempo.config(), Alliance.BLUE, HeadingSpec.hold(0.2),
        _Pose(1, 4, 0.2), _Point(15, 4), 0, 0,
        cross_order=[(crossing, 0)], via_points=vias, via_speed_caps=caps,
    ) as replanner:
        poses = replanner.planned_poses(1000)
        headings = replanner.sampled_rotation_headings(1000)
        assert min(math.hypot(p.x - 8, p.y - 5) for p in poses) < 0.04
        inside = [h for p, h in zip(poses, headings) if 7.2 < p.x < 8.8]
        assert inside
        assert all(h == pytest.approx(0.2 if heading is None else heading, abs=1e-6)
                   for h in inside)
        # Terrain [7,9], body radius .1, and .02 clearance set the crossing endpoints.
        for x, speed in [(6.88, math.inf), (9.12, math.inf)] + ([(12, 0.8)] if caps else []):
            lower, upper = 0, 30
            for _ in range(40):
                middle = (lower + upper) / 2
                if replanner.target_pose(middle).x < x:
                    lower = middle
                else:
                    upper = middle
            target = CTargetState()
            assert _lib.tempo_replanner_target_state(replanner._handle, upper, ctypes.byref(target))
            assert math.hypot(target.vx_mps, target.vy_mps) > 0.1
            assert math.hypot(target.vx_mps, target.vy_mps) <= speed + 1e-6
            if x != 12:
                assert target.vy_mps == pytest.approx(0, abs=1e-6)


def test_composer_runtime_keeps_target(target_pack):
    composer = Composer.start_at(_Pose(1, 4, 0.2)).origin_alliance(Alliance.BLUE)
    composer.to(_Point(15, 4)).cross(Terrain.named("block").target(_Point(8, 5)))
    with composer._new_runtime_for_testing() as auto:
        auto.tick(_Pose(1, 4, 0.2), 0)
        assert min(math.hypot(p.x - 8, p.y - 5) for p in auto.planned_path()) < 0.15


def test_direct_constructor_rejects_target_outside_named_terrain(target_pack):
    with pytest.raises(TempoException):
        Replanner.build(target_pack, Tempo.config(), Alliance.BLUE, HeadingSpec.hold(0.2),
                        _Pose(1, 4, 0.2), _Point(15, 4), 0, 0,
                        cross_order=[(Terrain.named("block").target(6, 5), 0)])


@pytest.mark.parametrize("later_leg", [False, True])
def test_composer_preserves_targeted_crossings_on_any_leg(target_pack, later_leg):
    route = Composer.start_at(_Pose(1, 4, 0.2)).origin_alliance(Alliance.BLUE)
    if later_leg:
        route.to(_Point(3, 4))
    route.to(_Point(15, 4)).cross(Terrain.named("block").target(8, 5))
    with route._new_runtime_for_testing() as runtime:
        crossings = runtime._segments_view()[-1].crossings
        assert _crossing_parts(crossings[0])[2] == _Point(8, 5)
