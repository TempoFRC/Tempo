"""wpimath geometry objects must coerce through the authoring surface.

the docs teach `Composer.start_at(wpimath Pose2d)` and `.to(...)`; robotpy's
geometry API is X()/Y()/rotation() on 2026 and x/y/rotation() on 2027, not the
Java getX()/getY()/getRotation().
"""
import math

import pytest

pytest.importorskip("wpimath")

from . import _robotpy as wpimath_geometry  # noqa: E402
from ._robotpy import call  # noqa: E402

from tempo import Composer  # noqa: E402


@pytest.fixture(autouse=True)
def _configured():
    import tempo.tempo_facade as facade

    from .conftest import _make_test_config

    previous = facade.Tempo._active_config
    facade.Tempo._active_config = _make_test_config()
    yield
    facade.Tempo._active_config = previous

from tempo.composer import _aim_toward, _point_and_heading  # noqa: E402
from tempo._geometry import _Point  # noqa: E402


def test_wpimath_pose_and_translation_coerce():
    Pose2d = wpimath_geometry.Pose2d
    Rotation2d = wpimath_geometry.Rotation2d
    Translation2d = wpimath_geometry.Translation2d

    route = (
        Composer.start_at(Pose2d(7.58, 5.85, call(Rotation2d, "fromDegrees", 180)))
        .to(Pose2d(5.27, 4.95, call(Rotation2d, "fromDegrees", -120)))
        .to(Translation2d(1.13, 7.00))
        .to(2.0, 2.0)
    )
    assert len(route._segments) == 2
    assert route._segments[0].target == _Point(5.27, 4.95)
    assert route._segments[1].target == _Point(1.13, 7.00)
    start = route._start_pose
    assert start.x_m == pytest.approx(7.58)
    assert start.y_m == pytest.approx(5.85)
    assert abs(abs(start.heading_rad) - 3.14159265) < 1e-3

    point, heading = _point_and_heading(Translation2d(1.13, 7.00))
    assert point == _Point(1.13, 7.00) and heading is None
    aim = _aim_toward(Translation2d(4.489, 4.026))
    assert aim.point == _Point(4.489, 4.026)


def test_wpimath_rotation_is_a_heading_and_a_pose_is_a_point():
    Rotation2d = wpimath_geometry.Rotation2d
    route = Composer.start_at(
        wpimath_geometry.Pose2d(0.0, 0.0, call(Rotation2d, "fromDegrees", 0))
    ).to(wpimath_geometry.Translation2d(1.0, 0.0)).rotation_target(0.5, call(Rotation2d, "fromDegrees", 90))
    route.to(2.0, 0.0, call(Rotation2d, "fromDegrees", -90))
    route.to(3.0, 0.0).aim_target(
        0.25, wpimath_geometry.Pose2d(4.0, 2.0, call(Rotation2d, "fromDegrees", 30)))
    route._close_open_leg()
    first, second, third = route._segments
    assert first.rotation.keyframes[0].at_fraction == 0.5
    assert first.rotation.keyframes[0].angle_rad == pytest.approx(math.pi / 2)
    assert second.rotation.keyframes[-1].angle_rad == pytest.approx(-math.pi / 2)
    assert third.aims[0].point == _Point(4.0, 2.0)
    assert third.aims[0].at_fraction == 0.25


def test_a_supplied_rotation_or_translation_fills_its_slots():
    import ctypes
    from tempo._native_auto import _write_supplied

    slots = (ctypes.c_double * 2)()
    _write_supplied(slots, 0, wpimath_geometry.Rotation2d(0.5))
    assert slots[0] == pytest.approx(0.5) and math.isnan(slots[1])
    _write_supplied(slots, 0, wpimath_geometry.Translation2d(1.5, 2.5))
    assert list(slots) == [1.5, 2.5]
    _write_supplied(slots, 0, wpimath_geometry.Pose2d(3.0, 4.0, wpimath_geometry.Rotation2d(1.0)))
    assert list(slots) == [3.0, 4.0]


def test_driver_station_fallback_is_blue():
    # Java is the spec: no alliance signal means BLUE, the default frame of
    # reference. This environment has no Driver Station, so the fallback runs.
    from tempo.alliance import Alliance

    assert Alliance.from_driver_station() == Alliance.BLUE

