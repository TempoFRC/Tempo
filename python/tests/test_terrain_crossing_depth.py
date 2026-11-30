"""automatic crossing depth and its native allowance representation."""

import inspect
import json
import math
import sys

import pytest

import tempo
from tempo import Alliance, Composer, Tempo, Terrain
from tempo._geometry import _Point, _Pose
from tempo._heading_spec import HeadingSpec
from tempo._route_serializer import serialize
from tempo.replanner import Replanner
from tempo.terrain import _crossing_parts

from .test_terrain_target import target_pack


def _crossing(terrain):
    composer = Composer.start_at(_Pose(1, 7, 0.2)).to(_Point(15, 7)).cross(terrain)
    with composer._new_runtime_for_testing() as auto:
        return auto._segments_view()[0].crossings[0]


def test_crossing_options_belong_to_the_terrain_descriptor():
    assert tuple(inspect.signature(Composer.cross).parameters) == ("self", "terrain")
    assert not hasattr(tempo, "Detour")
    assert not hasattr(Terrain, "inset")


def test_crossing_depth_is_immutable_and_each_call_replaces_it(target_pack):
    plain = Terrain.named("block")
    shallow = plain.crossing_depth(0.5)
    deep = shallow.crossing_depth(1)
    cleared = deep.crossing_depth(0)
    assert _crossing(plain) == ("block", 0)
    assert _crossing(shallow) == ("block", 1)
    assert _crossing(deep) == ("block", 2)
    assert _crossing(cleared) == ("block", 0)


@pytest.mark.parametrize("invalid", [-0.1, math.nan, math.inf, -math.inf])
def test_crossing_depth_rejects_nonfinite_or_negative_values(invalid):
    with pytest.raises(ValueError, match=r"\[Tempo\].*crossing depth"):
        Terrain.named("block").crossing_depth(invalid)


def test_crossing_depth_rejects_native_allowance_overflow(target_pack):
    for invalid in [sys.float_info.max, math.nextafter(sys.float_info.max / 2, math.inf)]:
        with pytest.raises(ValueError, match=r"\[Tempo\].*crossing depth"):
            Terrain.named("block").crossing_depth(invalid)
    crossing = _crossing(Terrain.named("block").crossing_depth(sys.float_info.max / 2))
    assert crossing[1] == sys.float_info.max


@pytest.mark.parametrize("target", [
    lambda terrain: terrain.target(8, 5),
    lambda terrain: terrain.target(8, 5, heading_rad=0),
    lambda terrain: terrain.target(_Point(8, 5)),
    lambda terrain: terrain.target(_Point(8, 5), 0),
    lambda terrain: terrain.target(_Pose(8, 5, 0.4)),
    lambda terrain: terrain.target(_Pose(8, 5, 0.4), 0),
])
def test_positive_crossing_depth_and_target_are_mutually_exclusive(target):
    terrain = Terrain.named("block")
    with pytest.raises(ValueError, match=r"\[Tempo\].*crossing depth.*target"):
        target(terrain).crossing_depth(0.1)
    with pytest.raises(ValueError, match=r"\[Tempo\].*crossing depth.*target"):
        target(terrain.crossing_depth(0.1))


def test_zero_depth_preserves_target_position_and_heading(target_pack):
    terrain = Terrain.named("block")
    targeted = terrain.target(_Pose(8, 5, 0.4))
    for crossing in [targeted.crossing_depth(0),
                     targeted.crossing_depth(-0.0),
                     terrain.crossing_depth(0).target(_Pose(8, 5, 0.4)),
                     terrain.crossing_depth(1).crossing_depth(0).target(_Pose(8, 5, 0.4))]:
        assert _crossing_parts(_crossing(crossing)) == ("block", 0, _Point(8, 5), 0.4)
    assert _crossing_parts((targeted, 0)) == ("block", 0, _Point(8, 5), 0.4)


def test_crossing_depth_serializes_as_twice_the_physical_distance(target_pack):
    start = _Pose(1, 7, 0.2)
    composer = Composer.start_at(start).to(_Point(15, 7)).cross(
        Terrain.named("block").crossing_depth(1))
    with composer._new_runtime_for_testing() as auto:
        payload = json.loads(serialize(start, Alliance.BLUE, auto._segments_view(), 0, [], 0))
    assert payload["segments"][0]["crossings"] == [{"id": "block", "allowanceM": 2}]


def test_crossing_depth_preserves_native_automatic_crossing_geometry(target_pack):
    crossing = _crossing(Terrain.named("block").crossing_depth(1))

    def build(crossings):
        return Replanner.build(target_pack, Tempo.config(), Alliance.BLUE,
                               HeadingSpec.hold(0.2), _Pose(1, 7, 0.2), _Point(15, 7),
                               0, 0, cross_order=crossings)

    with build([crossing]) as actual, build([("block", 2)]) as expected, \
            build([("block", 0)]) as boundary:
        poses = actual.planned_poses(500)
        assert poses == expected.planned_poses(500)
        assert actual.sampled_rotation_headings(500) == expected.sampled_rotation_headings(500)
        assert min(p.y for p in poses) < min(p.y for p in boundary.planned_poses(500)) - 0.5
