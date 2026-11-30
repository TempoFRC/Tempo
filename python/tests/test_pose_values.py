"""The flat-value converters a route log hands the path and zones through
(``out_pose_values``, ``out_point_values``) return the poses and points the
per-value converters return, headings wrapped the same way, with and without
wpiutil's struct unpacking."""
import math

import pytest

pytest.importorskip("wpimath")

from tempo import _geometry  # noqa: E402
from tempo._geometry import (  # noqa: E402
    _Point, _Pose, out_point_values, out_points, out_pose_values, out_poses)

_HEADINGS = (0.0, 1.0, -1.0, math.pi, -math.pi, 3.5, -3.5, 7.0, -12.25, 1e-12)


def _values():
    flat = []
    for i, heading in enumerate(_HEADINGS):
        flat += [0.5 * i - 1.25, 8.0 - 0.75 * i, heading]
    return flat


def _same_poses(left, right):
    assert len(left) == len(right)
    for a, b in zip(left, right):
        assert a.x == b.x and a.y == b.y
        assert a.rotation().radians() == b.rotation().radians()
        assert a.rotation().cos() == b.rotation().cos()
        assert a.rotation().sin() == b.rotation().sin()


def test_pose_values_match_per_pose_conversion():
    flat = _values()
    expected = out_poses([_Pose(flat[i], flat[i + 1], flat[i + 2])
                          for i in range(0, len(flat), 3)])
    _same_poses(out_pose_values(flat), expected)


def test_pose_values_without_struct_unpacking(monkeypatch):
    flat = _values()
    expected = out_poses([_Pose(flat[i], flat[i + 1], flat[i + 2])
                          for i in range(0, len(flat), 3)])
    monkeypatch.setattr(_geometry, "_UNPACK", None)
    _same_poses(out_pose_values(flat), expected)


def test_pose_values_ignore_a_partial_triple_and_take_empty():
    assert out_pose_values([]) == []
    assert len(out_pose_values(_values() + [1.0, 2.0])) == len(_HEADINGS)


def test_point_values_match_per_point_conversion():
    flat = [0.25 * i - 3.0 for i in range(18)]
    expected = out_points([_Point(flat[i], flat[i + 1]) for i in range(0, len(flat), 2)])
    for unpack in (True, False):
        if not unpack:
            _geometry._UNPACK = None
        try:
            got = out_point_values(flat)
        finally:
            _geometry._UNPACK = _geometry._UNRESOLVED
        assert [(p.x, p.y) for p in got] == [(p.x, p.y) for p in expected]


def test_pose_values_in_range_take_the_packed_route_with_the_same_bits(monkeypatch):
    flat = [0.0, 1.0, 0.25, 2.0, 3.0, -math.pi, 4.0, 5.0, math.pi, 6.0, 7.0, -0.0]
    expected = out_poses([_Pose(flat[i], flat[i + 1], flat[i + 2])
                          for i in range(0, len(flat), 3)])
    packed = []
    real = _geometry._packed
    monkeypatch.setattr(_geometry, "_packed", lambda values, n: packed.append(n) or real(values, n))
    _same_poses(out_pose_values(flat), expected)
    assert packed == [len(flat)]


def test_pose_values_out_of_range_or_nan_are_wrapped_first(monkeypatch):
    real = _geometry._packed
    for heading in (3.5, -7.0, float("nan")):
        flat = [0.0, 0.0, 0.5, 1.0, 1.0, heading]
        packed = []
        monkeypatch.setattr(_geometry, "_packed",
                            lambda values, n: packed.append(n) or real(values, n))
        got = out_pose_values(flat)
        assert packed == []
        assert len(got) == 2
        if heading == heading:
            assert got[1].rotation().radians() == _geometry._wrap_pi(heading)
