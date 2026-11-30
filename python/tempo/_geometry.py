"""Tempo's own pose, point and speeds values, and the conversions at the public
boundary.

The public API takes and returns ``wpimath`` geometry: ``Pose2d``,
``Translation2d``, ``Rotation2d`` and ``ChassisSpeeds`` (``ChassisVelocities``
where the installed robotpy spells it that way). Every installed wheel depends
on robotpy, so a robot always receives wpimath values. Without robotpy, the
core still imports and runs, and the outputs are the private values below,
which answer the same reads: ``X()``, ``Y()``, ``x``, ``y``,
``rotation().radians()`` and ``translation()`` on a pose, ``X()``, ``Y()``,
``x``, ``y``, ``angle()`` and ``norm()`` on a point, and ``vx``, ``vy`` and
``omega`` on speeds.

Inputs accept a wpimath value, any object with that read API (or the Java-style
``getX()``/``getY()``/``getRotation()``), and the plain-number forms each entry
point documents: an ``(x, y)`` pair for a point and an ``(x, y, heading_rad)``
triple for a pose.

all distances are in meters, all angles in radians, all speeds in m/s or rad/s.
"""

from __future__ import annotations

import array
import math
import struct
import sys
from dataclasses import dataclass
from typing import Any, ClassVar, Iterable, List, Optional, Tuple

from . import _wpilib_version


def _wrap_pi(a: float) -> float:
    """Wrap angle to [-π, π] with the core's wrap_pi arithmetic, so a flip
    returns the core's bits (the cases in tests/fixtures/api/mirroredHeadings.json).

    an angle in range comes back unchanged. Any other finite angle takes
    math.fmod by 2π, which is exact, and one correction by 2π. A NaN angle
    comes back NaN, which the host's finite-pose checks refuse, and an infinite
    one raises ValueError from math.fmod; the core maps both to 0. The Java and
    C++ Mirroring wraps match on every finite angle."""
    if -math.pi <= a <= math.pi:
        return float(a)
    r = math.fmod(a, math.tau)
    if r > math.pi:
        return r - math.tau
    if r < -math.pi:
        return r + math.tau
    return r


@dataclass(frozen=True)
class _Rotation:
    """a heading in radians, read as wpimath's ``Rotation2d`` is read."""

    value_rad: float

    def radians(self) -> float:
        return self.value_rad

    def degrees(self) -> float:
        return math.degrees(self.value_rad)

    def cos(self) -> float:
        return math.cos(self.value_rad)

    def sin(self) -> float:
        return math.sin(self.value_rad)


@dataclass(frozen=True)
class _Point:
    """a 2D field position in meters."""

    x_m: float
    y_m: float

    ORIGIN: ClassVar["_Point"]  # assigned below

    def X(self) -> float:  # noqa: N802 - wpimath's spelling
        return self.x_m

    def Y(self) -> float:  # noqa: N802 - wpimath's spelling
        return self.y_m

    @property
    def x(self) -> float:
        return self.x_m

    @property
    def y(self) -> float:
        return self.y_m

    def angle(self) -> _Rotation:
        return _Rotation(math.atan2(self.y_m, self.x_m))

    def norm(self) -> float:
        return math.hypot(self.x_m, self.y_m)

    def distance(self, other: Any) -> float:
        other = as_point(other, "point")
        return math.hypot(self.x_m - other.x_m, self.y_m - other.y_m)

    def __repr__(self) -> str:
        return f"Translation2d({self.x_m:.3f}m, {self.y_m:.3f}m)"


_Point.ORIGIN = _Point(0.0, 0.0)  # type: ignore[attr-defined]


@dataclass(frozen=True)
class _Pose:
    """a 2D field pose: position in meters + heading in radians, wrapped to [-π, π]."""

    x_m: float
    y_m: float
    heading_rad: float

    ORIGIN: ClassVar["_Pose"]  # assigned below

    def __post_init__(self) -> None:
        object.__setattr__(self, "heading_rad", _wrap_pi(self.heading_rad))

    def with_heading(self, new_heading_rad: float) -> "_Pose":
        return _Pose(self.x_m, self.y_m, new_heading_rad)

    def to_point(self) -> _Point:
        return _Point(self.x_m, self.y_m)

    def X(self) -> float:  # noqa: N802 - wpimath's spelling
        return self.x_m

    def Y(self) -> float:  # noqa: N802 - wpimath's spelling
        return self.y_m

    @property
    def x(self) -> float:
        return self.x_m

    @property
    def y(self) -> float:
        return self.y_m

    def rotation(self) -> _Rotation:
        return _Rotation(self.heading_rad)

    def translation(self) -> _Point:
        return _Point(self.x_m, self.y_m)

    def __repr__(self) -> str:
        return f"Pose2d({self.x_m:.3f}m, {self.y_m:.3f}m, {self.heading_rad:.3f}rad)"


_Pose.ORIGIN = _Pose(0.0, 0.0, 0.0)  # type: ignore[attr-defined]


@dataclass(frozen=True)
class _Speeds:
    """Robot-frame velocity: vx, vy (m/s) and omega (rad/s)."""

    vx_mps: float
    vy_mps: float
    omega_rad_ps: float

    ZERO: ClassVar["_Speeds"]  # assigned below

    @property
    def vx(self) -> float:
        return self.vx_mps

    @property
    def vy(self) -> float:
        return self.vy_mps

    @property
    def omega(self) -> float:
        return self.omega_rad_ps

    def __repr__(self) -> str:
        return f"ChassisSpeeds(vx={self.vx_mps:.3f}, vy={self.vy_mps:.3f}, omega={self.omega_rad_ps:.3f})"


_Speeds.ZERO = _Speeds(0.0, 0.0, 0.0)  # type: ignore[attr-defined]


class _Wpimath:
    """the wpimath classes the public boundary builds, resolved once."""

    __slots__ = ("Pose2d", "Rotation2d", "Translation2d", "ChassisSpeeds")

    def __init__(self, pose: Any, rotation: Any, translation: Any, speeds: Any) -> None:
        self.Pose2d = pose
        self.Rotation2d = rotation
        self.Translation2d = translation
        self.ChassisSpeeds = speeds


_UNRESOLVED = object()
_wpimath_cache: Any = _UNRESOLVED


def wpimath() -> Optional[_Wpimath]:
    """the wpimath geometry and kinematics classes, or None without robotpy.
    Once the WPILib version check has let Tempo run and the classes are
    resolved, a call is two reads: the robot loop asks several times a loop."""
    global _wpimath_cache
    # _wpilib_version.passed() written out: the loop asks this several times
    if (_wpimath_cache is not _UNRESOLVED and _wpilib_version._checked
            and _wpilib_version._refusal is None):
        return _wpimath_cache
    _wpilib_version.require()
    if _wpimath_cache is _UNRESOLVED:
        from ._wpi_compat import wpimath_type
        try:
            _wpimath_cache = _Wpimath(*(wpimath_type(name) for name in _Wpimath.__slots__))
        except ImportError:
            _wpimath_cache = None
    return _wpimath_cache


def out_pose(pose: Optional[_Pose]) -> Any:
    """``pose`` as the public API returns it: a wpimath ``Pose2d``, or the
    private pose without robotpy. None stays None."""
    if pose is None:
        return None
    w = wpimath()
    if w is None:
        return pose
    return w.Pose2d(pose.x_m, pose.y_m, w.Rotation2d(pose.heading_rad))


def out_poses(poses: Iterable[_Pose]) -> List[Any]:
    return [out_pose(p) for p in poses]


_UNPACK: Any = _UNRESOLVED


def _unpack_array() -> Any:
    """wpiutil's struct array unpacking, ``unpackArray`` on RobotPy 2026 and
    ``unpack_array`` on 2027, or None where this robotpy has neither."""
    global _UNPACK
    if _UNPACK is _UNRESOLVED:
        try:
            from wpiutil import wpistruct
        except ImportError:
            wpistruct = None
        _UNPACK = (getattr(wpistruct, "unpackArray", None)
                   or getattr(wpistruct, "unpack_array", None))
    return _UNPACK


def out_pose_values(values: List[float]) -> List[Any]:
    """flat ``[x, y, heading, ...]`` values as the public API returns poses:
    what ``out_poses`` returns for the same poses, each heading wrapped to
    [-π, π] as ``_Pose`` wraps it.

    With robotpy the list comes from one ``wpistruct.unpackArray`` of the
    packed values (a ``Pose2d`` struct is its x, y and heading as three
    doubles), which builds the poses in C++: 3.2 ms for 250 on a roboRIO 2,
    against 20 ms through one ``_Pose`` and one ``Pose2d`` per pose
    (2026-11-03). It runs on the robot loop each time a route logs a new
    plan."""
    count = len(values) // 3
    raw = values[2:3 * count:3]
    w = wpimath()
    unpack = _unpack_array() if w is not None else None
    if unpack is not None and _in_range(raw):
        # every heading is in [-π, π], where wrapping keeps it, so the
        # values go to unpackArray as they are, packed in C
        try:
            return list(unpack(w.Pose2d, _packed(values, 3 * count)))
        except (TypeError, ValueError, RuntimeError):
            pass
    headings = [_wrap_pi(h) for h in raw]
    if w is None:
        return [_Pose(values[3 * i], values[3 * i + 1], headings[i]) for i in range(count)]
    flat = list(values[:3 * count])
    flat[2::3] = headings
    if unpack is not None:
        try:
            return list(unpack(w.Pose2d, struct.pack(f"<{3 * count}d", *flat)))
        except (TypeError, ValueError, RuntimeError):
            pass
    return [w.Pose2d(flat[3 * i], flat[3 * i + 1], w.Rotation2d(flat[3 * i + 2]))
            for i in range(count)]


def out_pose_bytes(raw: bytes) -> List[Any]:
    """the poses of flat ``[x, y, heading, ...]`` native doubles held in
    ``raw``, as :func:`out_pose_values` returns them for the same values. With
    robotpy on a little-endian machine, headings in [-π, π] go to
    ``unpackArray`` as the bytes they are, with no list of floats built."""
    values = array.array("d")
    values.frombytes(raw[:len(raw) - len(raw) % 8])
    count = len(values) // 3
    w = wpimath()
    unpack = _unpack_array() if w is not None else None
    if unpack is not None and sys.byteorder == "little" and _in_range(values[2:3 * count:3]):
        try:
            return list(unpack(w.Pose2d, raw[:24 * count]))
        except (TypeError, ValueError, RuntimeError):
            pass
    return out_pose_values(values.tolist())


def _in_range(headings: List[float]) -> bool:
    """whether every one of ``headings`` is a number in [-π, π], read in C:
    a NaN makes the sum NaN, which fails both comparisons."""
    if not headings:
        return True
    total = sum(headings)
    return (total == total and -math.pi <= min(headings)
            and max(headings) <= math.pi)


def _packed(values: List[float], n: int) -> bytes:
    """the first ``n`` of ``values`` as little-endian doubles, as
    ``struct.pack("<nd", ...)`` writes them."""
    if sys.byteorder == "little":
        return array.array("d", values[:n]).tobytes()
    return struct.pack(f"<{n}d", *values[:n])


def out_point_values(values: List[float]) -> List[Any]:
    """flat ``[x, y, ...]`` values as the public API returns points, as
    ``out_points`` does, built by ``out_pose_values``'s route: one
    ``unpackArray`` of the packed values where robotpy has it."""
    count = len(values) // 2
    w = wpimath()
    if w is None:
        return [_Point(values[2 * i], values[2 * i + 1]) for i in range(count)]
    unpack = _unpack_array()
    if unpack is not None:
        try:
            return list(unpack(w.Translation2d, _packed(values, 2 * count)))
        except (TypeError, ValueError, RuntimeError):
            pass
    return [w.Translation2d(values[2 * i], values[2 * i + 1]) for i in range(count)]


def out_point(point: Optional[_Point]) -> Any:
    """``point`` as the public API returns it: a wpimath ``Translation2d``, or
    the private point without robotpy. None stays None."""
    if point is None:
        return None
    w = wpimath()
    if w is None:
        return point
    return w.Translation2d(point.x_m, point.y_m)


def out_points(points: Iterable[_Point]) -> List[Any]:
    return [out_point(p) for p in points]


def out_speeds(speeds: Optional[_Speeds]) -> Any:
    """``speeds`` as the public API returns them: a wpimath ``ChassisSpeeds``
    (``ChassisVelocities`` on robotpy 2027), or the private speeds without
    robotpy. None stays None."""
    if speeds is None:
        return None
    w = wpimath()
    if w is None:
        return speeds
    return w.ChassisSpeeds(speeds.vx_mps, speeds.vy_mps, speeds.omega_rad_ps)


def point_xy(value: Any) -> "tuple[float, float] | None":
    """(x, y) from a pose or translation in any WPILib spelling: ``X()``/``Y()``
    (robotpy 2026), ``getX()``/``getY()`` (Java-style), or numeric ``x``/``y``
    properties (every robotpy year, and the only one robotpy 2027.0.0a7 keeps).
    None when the value has none of them."""
    if isinstance(value, (_Point, _Pose)):
        return value.x_m, value.y_m
    if hasattr(value, "X") and hasattr(value, "Y"):
        return float(value.X()), float(value.Y())
    if hasattr(value, "getX") and hasattr(value, "getY"):
        return float(value.getX()), float(value.getY())
    x, y = getattr(value, "x", None), getattr(value, "y", None)
    if _is_number(x) and _is_number(y):
        return float(x), float(y)
    return None


def xy_of(value: Any) -> "tuple[float, float] | None":
    """(x, y) from a pose or translation (:func:`point_xy`) or an ``(x, y)``
    pair; None when the value is not point-like."""
    xy = point_xy(value)
    if xy is not None:
        return xy
    if isinstance(value, tuple) and len(value) == 2 and all(_is_number(v) for v in value):
        return float(value[0]), float(value[1])
    return None


def heading_of(value: Any) -> "float | None":
    """heading in radians from a pose (``rotation()`` or ``getRotation()``);
    None when the value carries no rotation."""
    if isinstance(value, _Pose):
        return value.heading_rad
    rot = None
    if hasattr(value, "rotation") and callable(getattr(value, "rotation")):
        rot = value.rotation()
    elif hasattr(value, "getRotation"):
        rot = value.getRotation()
    if rot is None:
        return None
    return float(rot.radians())


def _is_number(value: Any) -> bool:
    return isinstance(value, (int, float)) and not isinstance(value, bool)


def pose_numbers(value: Any) -> Tuple[float, float, float]:
    """x, y and heading of a public pose input (:func:`as_pose` takes the same
    ones) as the drivetrain gave them: the heading is not wrapped, and a
    number that is not finite comes back as it is, for the core to refuse."""
    w = wpimath()
    if w is not None and type(value) is w.Pose2d:
        return value.x, value.y, value.rotation().radians()
    if isinstance(value, _Pose):
        return value.x_m, value.y_m, value.heading_rad
    if (isinstance(value, tuple) and len(value) == 3
            and all(_is_number(v) for v in value)):
        return float(value[0]), float(value[1]), float(value[2])
    pose = as_pose(value)
    return pose.x_m, pose.y_m, pose.heading_rad


def as_pose(value: Any, what: str = "pose") -> _Pose:
    """the private pose behind a public pose input: a wpimath ``Pose2d`` (or
    anything with its read API) or an ``(x, y, heading_rad)`` triple. The
    heading wraps to [-π, π]."""
    if isinstance(value, _Pose):
        return value
    w = wpimath()
    if w is not None and type(value) is w.Pose2d:
        # the robot loop's case: one read per component, nothing probed.
        return _Pose(value.x, value.y, value.rotation().radians())
    if value is None:
        raise ValueError(f"{what} must not be None")
    if (isinstance(value, tuple) and len(value) == 3
            and all(_is_number(v) for v in value)):
        return _Pose(float(value[0]), float(value[1]), float(value[2]))
    xy = xy_of(value)
    heading = heading_of(value)
    if xy is None or heading is None:
        raise TypeError(
            f"{what} must be a wpimath Pose2d or an (x, y, heading_rad) tuple; got {type(value)}")
    return _Pose(xy[0], xy[1], heading)


def as_point(value: Any, what: str = "point") -> _Point:
    """the private point behind a public point input: a wpimath
    ``Translation2d`` or ``Pose2d`` (its translation), anything with their read
    API, or an ``(x, y)`` pair."""
    if isinstance(value, _Point):
        return value
    if value is None:
        raise ValueError(f"{what} must not be None")
    xy = xy_of(value)
    if xy is None:
        raise TypeError(
            f"{what} must be a wpimath Translation2d or an (x, y) tuple; got {type(value)}")
    return _Point(xy[0], xy[1])


def as_speeds(value: Any, what: str = "speeds") -> _Speeds:
    """the private speeds behind a public speeds input: a wpimath
    ``ChassisSpeeds`` (``vx``, ``vy``, ``omega``), anything with those
    attributes, or a ``(vx, vy, omega)`` triple."""
    if isinstance(value, _Speeds):
        return value
    w = wpimath()
    if w is not None and type(value) is w.ChassisSpeeds:
        # the robot loop's case: one read per component, nothing probed.
        return _Speeds(value.vx, value.vy, value.omega)
    if value is None:
        raise ValueError(f"{what} must not be None")
    if (isinstance(value, tuple) and len(value) == 3
            and all(_is_number(v) for v in value)):
        return _Speeds(float(value[0]), float(value[1]), float(value[2]))
    if all(hasattr(value, a) for a in ("vx", "vy", "omega")):
        return _Speeds(float(value.vx), float(value.vy), float(value.omega))
    raise TypeError(
        f"{what} must be a wpimath ChassisSpeeds or a (vx, vy, omega) tuple; got {type(value)}")
