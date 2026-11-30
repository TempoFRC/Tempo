from __future__ import annotations
import enum
import math
import numbers
import threading
from dataclasses import dataclass, field, fields, replace
from typing import TYPE_CHECKING, Any, Callable, Dict, Iterable, List, Optional, Sequence, Tuple, Union
from .replan_mode import ReplanMode
from .types import ReplanSettings, TrajectoryConstraints, FollowerGains, PIDConstants
from ._value_key import ByIdentity
from ._geometry import _Point, as_point, out_points, point_xy, xy_of
from .wheel_tread import WheelTread
from . import _core_math

if TYPE_CHECKING:
    from wpimath.geometry import Translation2d  # type: ignore[import]


_DEFAULT_TRANSLATION_TOLERANCE_M = 0.05
_DEFAULT_ROTATION_TOLERANCE_RAD = math.radians(3.0)

# a module offset is a wpimath Translation2d, anything with (x_m, y_m)
# attributes, or a plain (x, y) tuple.
Offset = Union[Tuple[float, float], "object"]

# a tunable setting: a plain SI number, or a callable that answers one.
_Tunable = Union[float, Callable[[], float]]


# the checked answers a rebuild reads on this thread in place of the callables
_held = threading.local()


class _Reader(ByIdentity):
    """one live setting: a team's callable and what makes a value of its
    answer, raising for an answer the setting refuses. Calling it reads the
    callable, except inside :func:`_with_answers`, where it answers what the
    robot loop sampled, so a rebuild on a helper thread runs no team code."""

    __slots__ = ("source", "parse")

    def __init__(self, source: Callable[[], Any], parse: Callable[[Any], Any]) -> None:
        self.source = source
        self.parse = parse

    def answer(self) -> Any:
        """the callable's answer now, as a value of this setting."""
        return self.parse(self.source())

    def __call__(self) -> Any:
        answers = getattr(_held, "answers", None)
        return self.answer() if answers is None else answers[self]


def _with_answers(answers: Dict[_Reader, Any], read: Callable[[], Any]) -> Any:
    """run ``read`` with every :class:`_Reader` answering from ``answers``."""
    _held.answers = answers
    try:
        return read()
    finally:
        _held.answers = None


class _LiveValues:
    """the callables a config section was given in place of numbers, one
    reader per setting, under the name a refusal gives it. A setting given a
    plain number later drops its callable, so only settings that are still
    live are sampled."""

    def __init__(self) -> None:
        self._readers: Dict[str, _Reader] = {}

    def set(self, setting: str, reader: _Reader) -> None:
        self._readers[setting] = reader

    def clear(self, setting: str) -> None:
        self._readers.pop(setting, None)

    def add_all(self, other: "_LiveValues") -> None:
        self._readers.update(other._readers)

    def __bool__(self) -> bool:
        return bool(self._readers)

    def items(self) -> Iterable[Tuple[str, _Reader]]:
        return self._readers.items()

    def answers(self) -> Dict[_Reader, Any]:
        """every live setting's value now; a callable that fails raises."""
        return {reader: reader.answer() for reader in self._readers.values()}


def _reader(source: Callable[[], Any], check: Callable[[float], float]) -> _Reader:
    """a reader of ``source`` that validates each answer with ``check``."""
    return _Reader(source, lambda answer: check(float(answer)))


def _read(value):
    """a setting's current value: a reader is called, a number is itself."""
    return value() if callable(value) else value


def _setting(live: _LiveValues, name: str, value, check: Callable[[float], float]):
    """the stored form of a numeric setting: the number, checked now, or a
    reader of the callable that checks each answer, which makes it live."""
    if value is None:
        raise ValueError(f"{name} must not be None")
    if callable(value):
        reader = _reader(value, check)
        live.set(name, reader)
        return reader
    live.clear(name)
    return check(float(value))


def _non_negative_angular(name: str) -> Callable[[float], float]:
    def check(value: float) -> float:
        if math.isnan(value) or value < 0:
            raise ValueError(f"{name} must not be negative or NaN; got {value}")
        return value
    return check


def _finite_non_negative(name: str) -> Callable[[float], float]:
    def check(value: float) -> float:
        if not math.isfinite(value) or value < 0:
            raise ValueError(f"{name} must be finite and non-negative")
        return value
    return check


def _positive(name: str) -> Callable[[float], float]:
    def check(value: float) -> float:
        if not math.isfinite(value) or value <= 0:
            raise ValueError(f"{name} must be positive; got {value}")
        return value
    return check


def _tolerance(name: str) -> Callable[[float], float]:
    def check(value: float) -> float:
        if not math.isfinite(value) or value <= 0:
            raise ValueError(f"{name} must be finite and positive; got {value}")
        return value
    return check


def _margin(meters: float) -> float:
    if not math.isfinite(meters) or meters < 0.0:
        raise ValueError(f"[Tempo] obstacle margin must be finite and non-negative; got {meters}")
    return meters


def _terrain_cap_answer(cap: str) -> Callable[[float], float]:
    """the check on a terrain cap's callable. NaN says the callable failed,
    and would otherwise lift the cap."""
    def check(value: float) -> float:
        if math.isnan(value):
            raise ValueError(f"terrain cap {cap} must be a number; got NaN")
        return value
    return check


def _lag(seconds: float) -> float:
    if not math.isfinite(seconds) or seconds < 0:
        raise ValueError(f"follower_latency_s must be finite and non-negative; got {seconds}")
    return seconds


def _frozen_offset(offset: Offset) -> Offset:
    """``offset`` as a value no later change can reach: a point, a WPILib
    translation and a pair of numbers stand for themselves, and any other form
    is read now into an ``(x, y)`` pair. What cannot be read stays as given and
    is refused where it is used."""
    if isinstance(offset, _Point) or type(offset).__module__.startswith("wpimath."):
        return offset
    if type(offset) is tuple and len(offset) == 2 and all(
            isinstance(value, numbers.Real) for value in offset):
        return offset
    try:
        xy = (offset.x_m, offset.y_m) if hasattr(offset, "x_m") else xy_of(offset)
        x, y = xy if xy is not None else (offset[0], offset[1])
    except (TypeError, IndexError, KeyError, ValueError):
        return offset
    if not (isinstance(x, numbers.Real) and isinstance(y, numbers.Real)):
        return offset
    return float(x), float(y)


def _offset_norm(o: Offset) -> float:
    xy = (o.x_m, o.y_m) if hasattr(o, "x_m") else xy_of(o)
    x, y = xy if xy is not None else (o[0], o[1])
    return _core_math.hypot(x, y)


# Bumpers (per-side thickness + mix-and-match corner shapes)

class Corner(enum.Enum):
    """the four frame corners (robot frame: +X forward, +Y left)."""
    #: the front-left corner (+X, +Y).
    FRONT_LEFT = "FRONT_LEFT"
    #: the front-right corner (+X, -Y).
    FRONT_RIGHT = "FRONT_RIGHT"
    #: the back-left corner (-X, +Y).
    BACK_LEFT = "BACK_LEFT"
    #: the back-right corner (-X, -Y).
    BACK_RIGHT = "BACK_RIGHT"


@dataclass(frozen=True)
class _SquareCorner:
    """sharp 90 degree corner."""


@dataclass(frozen=True)
class _ChamferCorner:
    """straight bevel cutting ``size_m`` off each adjacent edge."""
    size_m: float


@dataclass(frozen=True)
class _RoundCorner:
    """circular arc of radius ``radius_m`` tangent to both edges."""
    radius_m: float


_SQUARE_CORNER = _SquareCorner()


def _chamfer_corner(size_m: float) -> _ChamferCorner:
    size_m = float(size_m)
    if not math.isfinite(size_m) or size_m <= 0:
        raise ValueError(f"chamfer size must be positive; got {size_m}")
    return _ChamferCorner(size_m)


def _round_corner(radius_m: float) -> _RoundCorner:
    radius_m = float(radius_m)
    if not math.isfinite(radius_m) or radius_m <= 0:
        raise ValueError(f"round radius must be positive; got {radius_m}")
    return _RoundCorner(radius_m)


def _bumper_thickness(thickness_m: float) -> float:
    try:
        thickness_m = float(thickness_m)
    except (TypeError, ValueError, OverflowError) as exc:
        raise ValueError("[Tempo] bumper thickness must be finite and nonnegative") from exc
    if not math.isfinite(thickness_m) or thickness_m < 0:
        raise ValueError("[Tempo] bumper thickness must be finite and nonnegative")
    return thickness_m


def _require_corner(corner: "Corner") -> "Corner":
    if not isinstance(corner, Corner):
        raise ValueError("[Tempo] bumper corner must be a Corner")
    return corner


class BumperConfigs:
    """the bumpers around the frame given to :meth:`TempoConfig.with_frame`.
    Each side has its own thickness and each corner its own shape::

        BumperConfigs().thickness(0.083).front_thickness(0.089).round_corners(0.025)

    Thickness is measured outward from the frame side: front = +X, back = -X,
    left = +Y, right = -Y. A side's own thickness beats :meth:`thickness` and a
    corner's own shape beats :meth:`round_corners` and :meth:`chamfer_corners`,
    in whichever order they were written. Between those two, the later call
    wins. A corner with no shape is square. Sizes are meters.
    """

    def __init__(self) -> None:
        self._all_sides: Optional[float] = None
        self._sides: Dict[str, float] = {}
        self._all_corners: Any = None
        self._corners: Dict[Corner, Any] = {}

    def thickness(self, meters: float) -> "BumperConfigs":
        """all four sides.

        :param meters: bumper thickness, in meters; finite and not negative

        :returns: this ``BumperConfigs``, for chaining
        """
        self._all_sides = _bumper_thickness(meters)
        return self

    def front_thickness(self, meters: float) -> "BumperConfigs":
        """the front (+X) side.

        :param meters: front bumper thickness, in meters; finite and not negative

        :returns: this ``BumperConfigs``, for chaining
        """
        self._sides["front"] = _bumper_thickness(meters)
        return self

    def back_thickness(self, meters: float) -> "BumperConfigs":
        """the back (-X) side.

        :param meters: back bumper thickness, in meters; finite and not negative

        :returns: this ``BumperConfigs``, for chaining
        """
        self._sides["back"] = _bumper_thickness(meters)
        return self

    def left_thickness(self, meters: float) -> "BumperConfigs":
        """the left (+Y) side.

        :param meters: left bumper thickness, in meters; finite and not negative

        :returns: this ``BumperConfigs``, for chaining
        """
        self._sides["left"] = _bumper_thickness(meters)
        return self

    def right_thickness(self, meters: float) -> "BumperConfigs":
        """the right (-Y) side.

        :param meters: right bumper thickness, in meters; finite and not negative

        :returns: this ``BumperConfigs``, for chaining
        """
        self._sides["right"] = _bumper_thickness(meters)
        return self

    def round_corners(self, radius: float) -> "BumperConfigs":
        """all four corners, rounded.

        :param radius: arc radius, in meters; positive

        :returns: this ``BumperConfigs``, for chaining
        """
        self._all_corners = _round_corner(radius)
        return self

    def chamfer_corners(self, size: float) -> "BumperConfigs":
        """all four corners, cut straight.

        :param size: length cut off each adjacent edge, in meters; positive

        :returns: this ``BumperConfigs``, for chaining
        """
        self._all_corners = _chamfer_corner(size)
        return self

    def round_corner(self, corner: Corner, radius: float) -> "BumperConfigs":
        """one corner, rounded.

        :param corner: the corner to shape
        :param radius: arc radius, in meters; positive

        :returns: this ``BumperConfigs``, for chaining
        """
        self._corners[_require_corner(corner)] = _round_corner(radius)
        return self

    def chamfer_corner(self, corner: Corner, size: float) -> "BumperConfigs":
        """one corner, cut straight.

        :param corner: the corner to shape
        :param size: length cut off each adjacent edge, in meters; positive

        :returns: this ``BumperConfigs``, for chaining
        """
        self._corners[_require_corner(corner)] = _chamfer_corner(size)
        return self

    def square_corner(self, corner: Corner) -> "BumperConfigs":
        """one corner stays sharp, whatever the all-corners shape is.

        :param corner: the corner to keep square

        :returns: this ``BumperConfigs``, for chaining
        """
        self._corners[_require_corner(corner)] = _SQUARE_CORNER
        return self

    def _thicknesses(self) -> Tuple[float, float, float, float]:
        """``(front, back, left, right)`` in meters."""
        general = 0.0 if self._all_sides is None else self._all_sides
        return tuple(self._sides.get(side, general)
                     for side in ("front", "back", "left", "right"))

    def _corner_style(self, corner: Corner) -> Any:
        own = self._corners.get(corner)
        if own is not None:
            return own
        return _SQUARE_CORNER if self._all_corners is None else self._all_corners

    def _copy(self) -> "BumperConfigs":
        out = BumperConfigs()
        out._all_sides = self._all_sides
        out._sides = dict(self._sides)
        out._all_corners = self._all_corners
        out._corners = dict(self._corners)
        return out


# Robot footprint (resolved outline + circumradius)

_ROUND_CORNER_SEGMENTS = 4
_CIRCLE_SEGMENTS = 32


def _add_corner(out: List[_Point], corner: _Point,
                din_x: float, din_y: float, dout_x: float, dout_y: float, style) -> None:
    cx, cy = corner.x_m, corner.y_m
    if isinstance(style, _SquareCorner):
        out.append(_Point(cx, cy))
        return
    if isinstance(style, _ChamferCorner):
        t = style.size_m
        out.append(_Point(cx - din_x * t, cy - din_y * t))
        out.append(_Point(cx + dout_x * t, cy + dout_y * t))
        return
    # round
    r = style.radius_m
    enter_x = cx - din_x * r
    enter_y = cy - din_y * r
    center_x = cx + (dout_x - din_x) * r
    center_y = cy + (dout_y - din_y) * r
    v0x = enter_x - center_x
    v0y = enter_y - center_y
    for i in range(_ROUND_CORNER_SEGMENTS + 1):
        a = (math.pi / 2.0) * i / _ROUND_CORNER_SEGMENTS
        cos_a, sin_a = _core_math.cos(a), _core_math.sin(a)
        rx = v0x * cos_a - v0y * sin_a
        ry = v0x * sin_a + v0y * cos_a
        out.append(_Point(center_x + rx, center_y + ry))


@dataclass(frozen=True)
class RobotFootprint:
    """the robot's full outline (frame + bumpers), as a polygon plus circumradius.

    the planner uses :attr:`circumradius_m` (rotation-safe). ``vertices`` is the
    exact outline as wpimath ``Translation2d`` corners, for telemetry and
    proximity features.
    """

    _vertices: tuple
    circumradius_m: float
    # the rectangular drivetrain frame the outline wraps and its bumpers, (length, width,
    # front, back, left, right) in meters, None when unknown
    _frame_and_bumpers_m: Optional[tuple] = field(default=None, compare=False, repr=False)

    @property
    def vertices(self) -> list:
        """the outline as wpimath ``Translation2d`` corners, robot frame.

        :returns: the vertices, in meters
        """
        return out_points(self._vertices)

    @staticmethod
    def _from_vertices(verts: List[_Point]) -> "RobotFootprint":
        m = max((_core_math.hypot(p.x_m, p.y_m) for p in verts), default=0.0)
        if m <= 0:
            raise ValueError("footprint circumradius must be positive")
        return RobotFootprint(tuple(verts), m)

    @staticmethod
    def rectangle(width_m: float, length_m: float) -> "RobotFootprint":
        """a rectangular outside footprint.

        :param width_m: total left-to-right size (Y), in meters; positive
        :param length_m: total front-to-back size (X), in meters; positive

        :returns: the footprint
        """
        if width_m <= 0 or length_m <= 0:
            raise ValueError(
                f"footprint dimensions must be positive; got width={width_m}, length={length_m}")
        x = length_m / 2.0
        y = width_m / 2.0
        return RobotFootprint._from_vertices(
            [_Point(x, -y), _Point(x, y), _Point(-x, y), _Point(-x, -y)])

    @staticmethod
    def square(side_m: float) -> "RobotFootprint":
        """a square outside footprint.

        :param side_m: total side length, in meters; positive

        :returns: the footprint
        """
        return RobotFootprint.rectangle(side_m, side_m)

    @staticmethod
    def circle(radius_m: float) -> "RobotFootprint":
        """a round-frame robot.

        :param radius_m: distance from the center to the outer edge, in meters; positive

        :returns: the footprint, a 32-sided polygon
        """
        if radius_m <= 0:
            raise ValueError(f"circle radius must be positive; got {radius_m}")
        verts = []
        for i in range(_CIRCLE_SEGMENTS):
            a = 2.0 * math.pi * i / _CIRCLE_SEGMENTS
            verts.append(_Point(radius_m * _core_math.cos(a), radius_m * _core_math.sin(a)))
        return RobotFootprint(tuple(verts), radius_m)

    @staticmethod
    def hexagon(inradius_m: float) -> "RobotFootprint":
        """a regular hexagon with flats centered on the axes.

        :param inradius_m: distance from the center to a flat side's midpoint (apothem), in meters;
            positive

        :returns: the footprint
        """
        if inradius_m <= 0:
            raise ValueError(f"hexagon inradius must be positive; got {inradius_m}")
        circ = inradius_m / _core_math.cos(math.pi / 6.0)
        verts = []
        for i in range(6):
            a = math.pi / 6.0 + 2.0 * math.pi * i / 6.0
            verts.append(_Point(circ * _core_math.cos(a), circ * _core_math.sin(a)))
        return RobotFootprint(tuple(verts), circ)

    @staticmethod
    def polygon(vertices: Iterable["Translation2d"]) -> "RobotFootprint":
        """an outline from wpimath ``Translation2d`` corners or ``(x, y)``
        pairs, in meters, robot frame.

        :param vertices: at least three outline vertices

        :returns: the footprint
        """
        vs = [as_point(v, "footprint vertex") for v in vertices]
        if len(vs) < 3:
            raise ValueError("footprint polygon needs at least 3 vertices")
        return RobotFootprint._from_vertices(vs)

    @staticmethod
    def _framed(width_m: float, length_m: float,
                bumpers: Optional[BumperConfigs] = None) -> "RobotFootprint":
        """the exact outer outline of a rectangular frame with ``bumpers``
        around it, or the frame alone with none."""
        bumpers = BumperConfigs() if bumpers is None else bumpers
        front, back, left, right = bumpers._thicknesses()
        half_len = length_m / 2.0
        half_wid = width_m / 2.0
        xf = half_len + front
        xb = -(half_len + back)
        yl = half_wid + left
        yr = -(half_wid + right)

        v: List[_Point] = []
        _add_corner(v, _Point(xf, yr), 1, 0, 0, 1, bumpers._corner_style(Corner.FRONT_RIGHT))
        _add_corner(v, _Point(xf, yl), 0, 1, -1, 0, bumpers._corner_style(Corner.FRONT_LEFT))
        _add_corner(v, _Point(xb, yl), -1, 0, 0, -1, bumpers._corner_style(Corner.BACK_LEFT))
        _add_corner(v, _Point(xb, yr), 0, -1, 1, 0, bumpers._corner_style(Corner.BACK_RIGHT))
        outline = RobotFootprint._from_vertices(v)
        return RobotFootprint(outline._vertices, outline.circumradius_m,
                              (length_m, width_m, front, back, left, right))


# Physics-derived module hardware

_G = 9.81


@dataclass(frozen=True)
class _ModuleSpec:
    """the resolved hardware of one swerve module, which derives
    :class:`TrajectoryConstraints` from physics.

    ``drive_motor`` is a WPILib/RobotPy ``DCMotor`` (``wpimath.system.plant``)
    with the gear reduction applied. It is duck-typed: ``.torque(current)`` and
    ``.withReduction(ratio)`` are called, and an exposed stall-current rating
    bounds available torque. A current-at-speed function calibrates drivetrain
    loss from ``max_drive_speed_mps``, the measured wheel speed at 12 V.
    Torque-only custom models retain a zero-loss estimate. Importing this
    module does not require robotpy.

    :param wheel_radius_m: wheel radius, in meters; e.g. ``0.0508`` for a 4-inch wheel
    :param max_drive_speed_mps: measured max wheel surface speed at 12 V, in meters per second
    :param wheel_cof: coefficient of friction between wheel and carpet
    :param drive_motor: one drive motor with the gear reduction applied
    :param drive_current_limit_a: stator current limit per drive motor, in amps
    :param drive_motor_count: drive motors per module; almost always 1. Defaults to 1.
    :param supply_current_limit_a: supply (battery-side) current limit per drive motor,
        in amps, or ``None`` for none. Defaults to ``None``.
    """

    wheel_radius_m: float
    max_drive_speed_mps: float
    wheel_cof: float
    drive_motor: object  # wpimath DCMotor (reduction applied); duck-typed
    drive_current_limit_a: float
    drive_motor_count: int = 1
    supply_current_limit_a: Optional[float] = None
    _base_motor: object = field(default=None, init=False, repr=False, compare=False)
    _drive_ratio: Optional[float] = field(default=None, init=False, repr=False, compare=False)
    _estimated_speed: bool = field(default=False, init=False, repr=False, compare=False)

    def __post_init__(self) -> None:
        if not math.isfinite(self.wheel_radius_m) or self.wheel_radius_m <= 0:
            raise ValueError(f"wheel_radius_m must be finite and positive; got {self.wheel_radius_m}")
        if not math.isfinite(self.max_drive_speed_mps) or self.max_drive_speed_mps <= 0:
            raise ValueError(f"max_drive_speed_mps must be finite and positive; got {self.max_drive_speed_mps}")
        if not math.isfinite(self.wheel_cof) or self.wheel_cof <= 0:
            raise ValueError(f"wheel_cof must be finite and positive; got {self.wheel_cof}")
        if not math.isfinite(self.drive_current_limit_a) or self.drive_current_limit_a <= 0:
            raise ValueError(f"drive_current_limit_a must be finite and positive; got {self.drive_current_limit_a}")
        if not isinstance(self.drive_motor_count, int) or self.drive_motor_count < 1:
            raise ValueError(f"drive_motor_count must be a positive integer; got {self.drive_motor_count}")
        supply = self.supply_current_limit_a
        if supply is not None and (not math.isfinite(supply) or supply <= 0):
            raise ValueError(f"supply_current_limit_a must be finite and positive; got {supply}")

    @classmethod
    def from_gearing(
        cls,
        wheel_radius_m: float,
        max_drive_speed_mps: float,
        wheel_cof: float,
        base_motor: object,
        gear_reduction: float,
        drive_current_limit_a: float,
        drive_motor_count: int = 1,
    ) -> "_ModuleSpec":
        """Build from an un-reduced motor and an absolute reduction.

        :param wheel_radius_m: wheel radius, in meters
        :param max_drive_speed_mps: measured maximum wheel speed at 12 V, in meters per second
        :param wheel_cof: coefficient of friction between wheel and carpet
        :param base_motor: motor model for one drive motor before reduction
        :param gear_reduction: motor rotations per wheel rotation; finite and positive
        :param drive_current_limit_a: stator current limit per motor, in amps
        :param drive_motor_count: drive motors per module. Defaults to 1.

        :returns: a module retaining its base motor and absolute reduction
        """
        from ._wpi_compat import motor_with_reduction

        cls._validate_ratio(gear_reduction)
        result = cls(
            wheel_radius_m, max_drive_speed_mps, wheel_cof,
            motor_with_reduction(base_motor, gear_reduction),
            drive_current_limit_a, drive_motor_count,
        )
        object.__setattr__(result, "_base_motor", base_motor)
        object.__setattr__(result, "_drive_ratio", gear_reduction)
        return result

    @staticmethod
    def _validate_ratio(drive_ratio: float) -> None:
        if not math.isfinite(drive_ratio) or drive_ratio <= 0:
            raise ValueError(f"[Tempo] driveRatio must be finite and positive; got {drive_ratio}")

    @staticmethod
    def _estimated_max_speed(drive_motor: object, wheel_radius_m: float) -> float:
        from ._wpi_compat import MOTOR_FREE_SPEED, resolve

        free_speed = resolve(drive_motor, *MOTOR_FREE_SPEED)
        if free_speed is None:
            raise TypeError("drive motor must expose a free speed (rad/s); pass a wpimath DCMotor")
        return float(free_speed) * wheel_radius_m

    @classmethod
    def _from_estimated_gearing(
        cls, wheel_radius_m: float, wheel_cof: float, base_motor: object,
        gear_reduction: float, drive_current_limit_a: float,
    ) -> "_ModuleSpec":
        from ._wpi_compat import motor_with_reduction

        cls._validate_ratio(gear_reduction)
        geared_motor = motor_with_reduction(base_motor, gear_reduction)
        result = cls(
            wheel_radius_m, cls._estimated_max_speed(geared_motor, wheel_radius_m),
            wheel_cof, geared_motor, drive_current_limit_a,
        )
        object.__setattr__(result, "_base_motor", base_motor)
        object.__setattr__(result, "_drive_ratio", gear_reduction)
        object.__setattr__(result, "_estimated_speed", True)
        return result

    def _with_values(self, **changes) -> "_ModuleSpec":
        result = replace(self, **changes)
        object.__setattr__(result, "_base_motor", self._base_motor)
        object.__setattr__(result, "_drive_ratio", self._drive_ratio)
        object.__setattr__(result, "_estimated_speed", self._estimated_speed)
        return result

    def drive_wheel_torque_nm(self) -> float:
        """Wheel-side torque at the per-motor current limit, capped at stall current,
        scaled by the number of geared drive motors.

        :returns: the wheel torque, in newton-meters
        """
        from ._wpi_compat import motor_wheel_torque

        return motor_wheel_torque(self.drive_motor, self.drive_current_limit_a, self.drive_motor_count)

    def derive_constraints(self, robot_mass_kg: float, num_modules: int = 4) -> TrajectoryConstraints:
        """derive :class:`TrajectoryConstraints` from hardware physics.

        Straight-line acceleration is min(net wheel force / mass, COF * 9.81).
        Net force from rest subtracts the static share of the loss calibrated at
        the measured 12 V drive speed; the rest of that loss grows with speed, and
        the planner lowers acceleration at speed to match.
        Centripetal acceleration is COF * 9.81. These separate peaks coincide
        when grip limits acceleration; profiling shares their combined demand.

        :param robot_mass_kg: total robot mass in kilograms (bumpers included)
        :param num_modules: number of swerve modules. Defaults to 4.

        :returns: trajectory constraints derived from hardware physics
        """
        if not math.isfinite(robot_mass_kg) or robot_mass_kg <= 0:
            raise ValueError(f"robot_mass_kg must be finite and positive; got {robot_mass_kg}")
        if not isinstance(num_modules, int) or num_modules < 1:
            raise ValueError(f"num_modules must be a positive integer; got {num_modules}")
        max_vel = self.max_drive_speed_mps

        from ._wpi_compat import net_motor_wheel_torque, report_drive_calibration

        # a preset's estimate is the model free speed itself, so only an explicit speed
        # carries a claim the motor model can contradict.
        if not self._estimated_speed:
            report_drive_calibration("drive module", self.drive_motor, self.drive_current_limit_a,
                                     self.max_drive_speed_mps, self.wheel_radius_m)
        net_torque = net_motor_wheel_torque(
            self.drive_motor, self.drive_current_limit_a, self.drive_motor_count,
            self.max_drive_speed_mps, self.wheel_radius_m)
        if net_torque <= 0:
            raise ValueError("Drive current budget cannot overcome calibrated drivetrain losses at 12 V")
        accel_from_torque = net_torque / self.wheel_radius_m * num_modules / robot_mass_kg
        accel_from_friction = self.wheel_cof * _G
        max_accel = min(accel_from_torque, accel_from_friction)

        max_centripetal = self.wheel_cof * _G
        return TrajectoryConstraints(max_vel, max_accel, max_centripetal, 0.0, 0.0)

    def derive_feedforward_latency(self, robot_mass_kg: float, num_modules: int = 4) -> float:
        """conservative physics-seeded feedforward lead (s) for the time-controlled followers, from
        the same hardware model the constraints come from. Estimates the open-loop velocity
        time constant
        ``tau = (mass/num_modules)*wheel_radius*max_drive_speed / (stall_torque*motor_count)`` and
        takes a conservative, clamped fraction. A starting point: an explicit
        ``with_lag(...)`` overrides it. returns 0 if the motor model exposes no stall
        torque.

        :param robot_mass_kg: total robot mass in kilograms (bumpers included)
        :param num_modules: number of drive modules. Defaults to 4.

        :returns: the feedforward lead, in seconds (0 to 0.05)
        """
        from ._wpi_compat import MOTOR_STALL_TORQUE, resolve

        stall = resolve(self.drive_motor, *MOTOR_STALL_TORQUE)
        if stall is None:
            return 0.0
        stall_torque = stall * self.drive_motor_count
        from ._authoring import query
        return query({"op": "latency", "mass": robot_mass_kg / num_modules,
                      "radius": self.wheel_radius_m, "speed": self.max_drive_speed_mps,
                      "torque": stall_torque})


@dataclass(frozen=True)
class _DifferentialSide:
    """one gearbox of a differential/tank drive: a WPILib ``DCMotor`` with the gear
    reduction applied (``.withReduction(...)``), how many of them, the
    wheel radius, and the current limit. A current-at-speed function calibrates
    drivetrain loss; torque-only models retain the zero-loss estimate.
    use :meth:`from_gearing` to apply the reduction.

    :param drive_motor: one drive motor with the gear reduction applied
    :param motor_count: how many drive motors are on this side; at least 1
    :param wheel_radius_m: wheel radius, in meters
    :param drive_current_limit_a: drive current limit of each motor, in amps
    """

    drive_motor: object  # wpimath DCMotor (reduction applied); duck-typed
    motor_count: int
    wheel_radius_m: float
    drive_current_limit_a: float

    def __post_init__(self) -> None:
        if not isinstance(self.motor_count, int) or self.motor_count < 1:
            raise ValueError(f"motor_count must be a positive integer; got {self.motor_count}")
        if not math.isfinite(self.wheel_radius_m) or self.wheel_radius_m <= 0:
            raise ValueError(f"wheel_radius_m must be finite and positive; got {self.wheel_radius_m}")
        if not math.isfinite(self.drive_current_limit_a) or self.drive_current_limit_a <= 0:
            raise ValueError(
                f"drive_current_limit_a must be finite and positive; got {self.drive_current_limit_a}")

    @classmethod
    def from_gearing(cls, base_motor: object, gear_reduction: float, motor_count: int,
                     wheel_radius_m: float, drive_current_limit_a: float) -> "_DifferentialSide":
        """one gearbox side from an un-reduced motor and its reduction.

        :param base_motor: motor model for one drive motor before reduction
        :param gear_reduction: motor rotations per wheel rotation
        :param motor_count: how many drive motors are on this side; at least 1
        :param wheel_radius_m: wheel radius, in meters
        :param drive_current_limit_a: drive current limit of each motor, in amps

        :returns: the side, with the reduction applied to the motor
        """
        from ._wpi_compat import motor_with_reduction

        return cls(motor_with_reduction(base_motor, gear_reduction),
                   motor_count, wheel_radius_m, drive_current_limit_a)

    def tractive_force_n(self) -> float:
        """Wheel-side tractive force (N) at the per-motor current limit, capped at
        nominal-voltage stall current. The motor includes the reduction.

        :returns: the tractive force, in newtons
        """
        from ._wpi_compat import motor_wheel_torque

        return motor_wheel_torque(self.drive_motor, self.drive_current_limit_a, self.motor_count) / self.wheel_radius_m


@dataclass(frozen=True)
class _DifferentialSpec:
    """physical hardware for a differential/tank drivetrain, independent left and
    right gearboxes plus a track width, that derives :class:`TrajectoryConstraints`
    from physics (the differential analogue of :class:`_ModuleSpec`).

    FRC R502 limits a robot to 4 propulsion motors, so
    ``left.motor_count + right.motor_count`` must be at most 4.

    :param left: the left gearbox
    :param right: the right gearbox
    :param max_drive_speed_mps: measured top speed at 12 V, in meters per second
    :param track_width_m: distance between the left and right wheels, in meters
    :param wheel_cof: coefficient of friction. Defaults to 1.1 (Colson on carpet).
    """

    left: _DifferentialSide
    right: _DifferentialSide
    max_drive_speed_mps: float
    track_width_m: float
    wheel_cof: float = 1.1

    def __post_init__(self) -> None:
        total = self.left.motor_count + self.right.motor_count
        if total > 4:
            raise ValueError(
                f"differential drive has {total} propulsion motors; FRC R502 allows at most 4")
        if not math.isfinite(self.max_drive_speed_mps) or self.max_drive_speed_mps <= 0:
            raise ValueError(
                f"max_drive_speed_mps must be finite and positive; got {self.max_drive_speed_mps}")
        if not math.isfinite(self.track_width_m) or self.track_width_m <= 0:
            raise ValueError(f"track_width_m must be finite and positive; got {self.track_width_m}")
        if not math.isfinite(self.wheel_cof) or self.wheel_cof <= 0:
            raise ValueError(f"wheel_cof must be finite and positive; got {self.wheel_cof}")

    def derive_constraints(self, robot_mass_kg: float) -> TrajectoryConstraints:
        """derive constraints from tank physics: top speed = the rated drive speed;
        acceleration = the tighter of summed net two-side force and traction.
        the rated drive speed calibrates each gearbox's loss at 12 V, and a
        launch from rest pays its static share.

        :param robot_mass_kg: total robot mass in kilograms (bumpers included)

        :returns: the derived constraints
        """
        if not math.isfinite(robot_mass_kg) or robot_mass_kg <= 0:
            raise ValueError(f"robot_mass_kg must be finite and positive; got {robot_mass_kg}")
        max_vel = self.max_drive_speed_mps
        from ._wpi_compat import net_motor_wheel_torque, report_drive_calibration

        # one shared speed calibrates both gearboxes, so each is checked against its own
        # motor model and current limit.
        for label, side in (("left gearbox", self.left), ("right gearbox", self.right)):
            report_drive_calibration(label, side.drive_motor, side.drive_current_limit_a,
                                     self.max_drive_speed_mps, side.wheel_radius_m)
        force = sum(net_motor_wheel_torque(
            side.drive_motor, side.drive_current_limit_a, side.motor_count,
            self.max_drive_speed_mps, side.wheel_radius_m) / side.wheel_radius_m
            for side in (self.left, self.right))
        if force <= 0:
            raise ValueError("Drive current budget cannot overcome calibrated drivetrain losses at 12 V")
        accel_from_torque = force / robot_mass_kg
        accel_from_friction = self.wheel_cof * _G
        max_accel = min(accel_from_torque, accel_from_friction)
        max_centripetal = self.wheel_cof * _G
        return TrajectoryConstraints(max_vel, max_accel, max_centripetal, 0.0, 0.0)

    def derive_feedforward_latency(self, robot_mass_kg: float) -> float:
        """conservative physics-seeded feedforward lead (s): the differential analogue of
        :meth:`_ModuleSpec.derive_feedforward_latency`. ``tau = mass*wheel_radius*
        max_drive_speed / total_stall_torque``; a clamped fraction. An explicit
        ``with_lag(...)`` overrides it. Returns 0 if the motors expose no stall torque.

        :param robot_mass_kg: total robot mass in kilograms (bumpers included)

        :returns: the feedforward lead, in seconds
        """
        from ._wpi_compat import MOTOR_STALL_TORQUE, resolve

        sl = resolve(self.left.drive_motor, *MOTOR_STALL_TORQUE)
        sr = resolve(self.right.drive_motor, *MOTOR_STALL_TORQUE)
        if sl is None or sr is None:
            return 0.0
        stall_torque = sl * self.left.motor_count + sr * self.right.motor_count
        from ._authoring import query
        return query({"op": "latency", "mass": robot_mass_kg,
                      "radius": self.left.wheel_radius_m, "speed": self.max_drive_speed_mps,
                      "torque": stall_torque})

# Terrain crossing speed caps (robot-side)

@dataclass
class TerrainConfigs:
    """Robot-side terrain-crossing speed caps, given to
    :meth:`TempoConfig.with_terrain`.

    a terrain zone is crossed only when a segment opts in with
    ``Composer.cross(...)`` (terrain is a hard obstacle otherwise). When crossed,
    the robot's speed is capped only while inside that terrain's zone to the
    configured value, an optional whole-robot :attr:`default_cap_mps` plus an
    optional per-``id`` override. No entry for a crossed terrain means crossing
    at full speed to preserve momentum over bumps.

    ::

        terrain = (TerrainConfigs()
                   .default_cap(2.0)        # every crossed terrain, unless overridden
                   .cap("bump", 1.0))       # this one is slower

    Each cap also takes a callable, which makes it live: Tempo samples it at
    5 Hz and the next route it builds uses the new value. A configured robot
    reads its caps as numbers from ``Tempo.config().terrain``.
    """

    default_cap_mps: _Tunable = float("nan")   # NaN / non-finite / <= 0 => no default cap
    per_id_caps: dict = field(default_factory=dict)  # terrain id -> cap m/s

    def cap_for(self, terrain_id: str) -> float:
        """the speed cap (m/s) for the terrain with ``terrain_id``, its per-id
        override if set, else the default cap, else ``+inf`` (no cap). A per-id
        override that is not finite and positive leaves that terrain uncapped
        whatever the default, in Java and C++ too
        (``tests/fixtures/api/terrainCaps.json``). What the call returns for
        such an override differs: ``inf`` here, an empty optional from C++'s
        ``cap_for``, and the override as stored from Java's ``capFor``, which
        its callers read as uncapped. A ``None`` override, or a ``None``
        default, counts as unset.

        :param terrain_id: the terrain's game-pack id

        :returns: the cap in meters per second; ``inf`` means uncapped
        """
        read = self._values()
        v = read.per_id_caps.get(terrain_id)
        if v is not None:
            v = float(v)
            return v if math.isfinite(v) and v > 0.0 else float("inf")
        d = read.default_cap_mps
        if d is not None and math.isfinite(d) and d > 0.0:
            return float(d)
        return float("inf")

    def default_cap(self, mps: _Tunable) -> "TerrainConfigs":
        """the speed cap inside any crossed terrain that has no per-id override.
        A non-finite or non-positive value leaves crossings uncapped by default.
        A callable's answer of NaN is refused and the active config stays.

        :param mps: the cap, in meters per second, or a callable that returns it

        :returns: this ``TerrainConfigs``, for chaining
        """
        self.default_cap_mps = (_reader(mps, _terrain_cap_answer("default")) if callable(mps)
                                else float(mps))
        return self

    def cap(self, id: str, mps: _Tunable) -> "TerrainConfigs":  # noqa: A002
        """the speed cap inside the terrain with ``id`` when it is crossed.
        Overrides :meth:`default_cap` for that id; a non-finite or non-positive
        value leaves that terrain uncapped. A callable's answer of NaN is refused
        and the active config stays.

        :param id: the terrain's game-pack id
        :param mps: the cap, in meters per second, or a callable that returns it

        :returns: this ``TerrainConfigs``, for chaining
        """
        self.per_id_caps[id] = (_reader(mps, _terrain_cap_answer(id)) if callable(mps)
                                else float(mps))
        return self

    def _copy(self) -> "TerrainConfigs":
        return TerrainConfigs(self.default_cap_mps, dict(self.per_id_caps))

    def _sources(self) -> Dict[str, _Reader]:
        """the readers of the caps given a callable, by setting."""
        out = {f"terrain.cap.{terrain_id}": cap for terrain_id, cap in self.per_id_caps.items()
               if callable(cap)}
        if callable(self.default_cap_mps):
            out["terrain.default_cap"] = self.default_cap_mps
        return out

    def _values(self) -> "TerrainConfigs":
        """these caps as numbers, each callable read once; this object where
        none is a callable."""
        if not self._sources():
            return self
        return TerrainConfigs(_read(self.default_cap_mps),
                              {terrain_id: _read(cap)
                               for terrain_id, cap in self.per_id_caps.items()})


# separate domain configs (parts)

class Sensitivity(enum.Enum):
    """how touchy the replanner is about drift, relative to the derived
    threshold (arrival tolerance + robot size). Used as the named values of
    :meth:`ReplanningConfigs.drift`, which also accepts an exact
    distance in meters."""

    HIGH = 0.5   #: replan at half the derived drift threshold, reroutes sooner
    LOW = 2.0    #: tolerate double the derived drift threshold before rerouting

_UNMEASURED_WHEEL_COF = 1.0


def _finite_positive(name: str, value: float) -> float:
    value = float(value)
    if not math.isfinite(value) or value <= 0:
        raise ValueError(f"{name} must be finite and positive; got {value}")
    return value


def _finite_positive_check(name: str) -> Callable[[float], float]:
    return lambda value: _finite_positive(name, value)


def _unset(settings) -> str:
    """the names of the settings left at ``None``, in order, joined for a refusal."""
    return ", ".join(name for name, value in settings if value is None)


class ModuleConfigs:
    """the swerve module, one spec for all four. Start from a preset in
    :class:`~tempo.swerve_modules.SwerveModules` and change what differs, or
    build one from nothing::

        SwerveModules.SDS.MK5n(SwerveModules.SdsMk5Gear.R2, DCMotor.krakenX60FOC(1), 80, 60)
            .wheel_radius(0.0495).cof(1.45).top_speed(4.62)

        ModuleConfigs().wheel_radius(0.0508).motor(DCMotor.krakenX60FOC(1))
            .ratio(6.75).stator_current_limit(60)

    :meth:`wheel_radius`, :meth:`motor`, :meth:`ratio` and
    :meth:`stator_current_limit` are required, and a missing one is reported
    when the config is resolved. Without :meth:`top_speed` the speed is
    estimated from the geared motor's free speed, and without :meth:`cof` the
    grip is an unmeasured 1.0. Each call changes this object and returns it.

    :meth:`cof`, :meth:`top_speed`, :meth:`stator_current_limit` and
    :meth:`supply_current_limit` also take a callable, which makes them live:
    Tempo samples it at 5 Hz, and the next route it builds uses the limits the
    new value gives, as if it had been stated at startup. A preset's own
    arguments stay numbers.
    """

    def __init__(self) -> None:
        self._live = _LiveValues()
        self._wheel_radius_m: Optional[float] = None
        self._wheel_cof: Optional[float] = None
        self._top_speed_mps: Optional[float] = None
        self._base_motor: object = None
        self._motor_count: int = 1
        self._ratio: Optional[float] = None
        self._stator_current_limit_a: Optional[float] = None
        self._supply_current_limit_a: Optional[float] = None

    def wheel_radius(self, meters: float) -> "ModuleConfigs":
        """the wheel radius.

        :param meters: wheel radius, in meters; finite and positive

        :returns: this ``ModuleConfigs``, for chaining
        """
        self._wheel_radius_m = _finite_positive("wheel_radius_m", meters)
        return self

    def cof(self, value: _Tunable) -> "ModuleConfigs":
        """the effective wheel/carpet coefficient of friction.

        :param value: coefficient of friction, or a callable that returns it; finite and positive

        :returns: this ``ModuleConfigs``, for chaining
        """
        self._wheel_cof = _setting(self._live, "module.cof", value,
                                   _finite_positive_check("wheel_cof"))
        return self

    def tread(self, tread: "WheelTread") -> "ModuleConfigs":
        """the wheel tread, which sets the grip to that tread's starting
        coefficient.

        :param tread: the wheel tread

        :returns: this ``ModuleConfigs``, for chaining
        """
        if not isinstance(tread, WheelTread):
            raise TypeError("wheel_tread must be a WheelTread")
        return self.cof(tread.cof())

    def top_speed(self, mps: _Tunable) -> "ModuleConfigs":
        """the robot's real top speed at 12 V, kept whatever the gearing or
        wheel radius.

        :param mps: measured maximum wheel speed at 12 V, in meters per second, or a callable
            that returns it

        :returns: this ``ModuleConfigs``, for chaining
        """
        self._top_speed_mps = _setting(self._live, "module.top_speed", mps,
                                       _finite_positive_check("max_drive_speed_mps"))
        return self

    def motor(self, motor: object) -> "ModuleConfigs":
        """the drive motor, before any reduction.

        :param motor: motor model for one drive motor

        :returns: this ``ModuleConfigs``, for chaining
        """
        if motor is None:
            raise TypeError("base_motor must not be None")
        self._base_motor = motor
        return self

    def motor_count(self, count: int) -> "ModuleConfigs":
        """the drive motors per module; 1 unless set.

        :param count: drive motors per module; at least 1

        :returns: this ``ModuleConfigs``, for chaining
        """
        if not isinstance(count, int) or count < 1:
            raise ValueError(f"drive_motor_count must be a positive integer; got {count}")
        self._motor_count = count
        return self

    def ratio(self, ratio: float) -> "ModuleConfigs":
        """the drive reduction.

        :param ratio: motor rotations per wheel rotation; finite and positive

        :returns: this ``ModuleConfigs``, for chaining
        """
        ratio = float(ratio)
        _ModuleSpec._validate_ratio(ratio)
        self._ratio = ratio
        return self

    def stator_current_limit(self, amps: _Tunable) -> "ModuleConfigs":
        """the per-motor stator current limit.

        :param amps: stator current limit per drive motor, in amps, or a callable that returns
            it; finite and positive

        :returns: this ``ModuleConfigs``, for chaining
        """
        self._stator_current_limit_a = _setting(self._live, "module.stator_current_limit", amps,
                                                _finite_positive_check("drive_current_limit_a"))
        return self

    def supply_current_limit(self, amps: _Tunable) -> "ModuleConfigs":
        """the per-motor supply (battery-side) current limit.

        A motor controller's supply current is about its motor current times the
        share of the bus voltage it applies, so the supply limit leaves the launch
        alone and takes more torque the faster the motor turns. Planned
        acceleration at speed follows it. A drive whose limits change with the
        robot's mode states the one it runs in autonomous. A curve measured by
        the calibration routines already includes it.

        :param amps: supply current limit per drive motor, in amps, or a callable that returns
            it; finite and positive

        :returns: this ``ModuleConfigs``, for chaining
        """
        self._supply_current_limit_a = _setting(
            self._live, "module.supply_current_limit", amps,
            _finite_positive_check("supply_current_limit_a"))
        return self

    def _spec(self) -> "_ModuleSpec":
        missing = _unset((
            ("wheel_radius", self._wheel_radius_m), ("motor", self._base_motor),
            ("ratio", self._ratio), ("stator_current_limit", self._stator_current_limit_a)))
        if missing:
            raise ValueError("ModuleConfigs needs wheel_radius, motor, ratio and"
                             f" stator_current_limit; missing {missing}")
        # every callable read once, so the values one spec holds belong together
        stated_cof = _read(self._wheel_cof)
        top_speed = _read(self._top_speed_mps)
        stator = _read(self._stator_current_limit_a)
        supply = _read(self._supply_current_limit_a)
        cof = _UNMEASURED_WHEEL_COF if stated_cof is None else stated_cof
        if top_speed is None:
            spec = _ModuleSpec._from_estimated_gearing(
                self._wheel_radius_m, cof, self._base_motor, self._ratio, stator)
        else:
            spec = _ModuleSpec.from_gearing(
                self._wheel_radius_m, top_speed, cof, self._base_motor, self._ratio, stator)
        return spec._with_values(drive_motor_count=self._motor_count,
                                 supply_current_limit_a=supply)

    def _copy(self) -> "ModuleConfigs":
        import copy
        out = copy.copy(self)
        out._live = _LiveValues()
        out._live.add_all(self._live)
        return out

    @property
    def wheel_radius_m(self) -> float:
        """the wheel radius, in meters."""
        return self._spec().wheel_radius_m

    @property
    def max_drive_speed_mps(self) -> float:
        """the top speed at 12 V, stated or estimated, in meters per second."""
        return self._spec().max_drive_speed_mps

    @property
    def wheel_cof(self) -> float:
        """the wheel/carpet coefficient of friction."""
        return self._spec().wheel_cof

    @property
    def drive_motor(self) -> object:
        """one drive motor with the gear reduction applied."""
        return self._spec().drive_motor

    @property
    def drive_current_limit_a(self) -> float:
        """the stator current limit per drive motor, in amps."""
        return self._spec().drive_current_limit_a

    @property
    def drive_motor_count(self) -> int:
        """the drive motors per module."""
        return self._motor_count

    @property
    def supply_current_limit_a(self) -> Optional[float]:
        """the supply current limit per drive motor, in amps, or ``None``."""
        return _read(self._supply_current_limit_a)

    def drive_wheel_torque_nm(self) -> float:
        """Wheel-side torque at the per-motor current limit, capped at stall current,
        scaled by the number of geared drive motors.

        :returns: the wheel torque, in newton-meters
        """
        return self._spec().drive_wheel_torque_nm()

    def derive_constraints(self, robot_mass_kg: float, num_modules: int = 4) -> TrajectoryConstraints:
        """derive :class:`TrajectoryConstraints` from hardware physics.

        :param robot_mass_kg: total robot mass in kilograms (bumpers included)
        :param num_modules: number of swerve modules. Defaults to 4.

        :returns: trajectory constraints derived from hardware physics
        """
        return self._spec().derive_constraints(robot_mass_kg, num_modules)

    def derive_feedforward_latency(self, robot_mass_kg: float, num_modules: int = 4) -> float:
        """conservative physics-seeded feedforward lead (s), from the same
        hardware model the constraints come from.

        :param robot_mass_kg: total robot mass in kilograms (bumpers included)
        :param num_modules: number of drive modules. Defaults to 4.

        :returns: the feedforward lead, in seconds (0 to 0.05)
        """
        return self._spec().derive_feedforward_latency(robot_mass_kg, num_modules)


class TankSideConfigs:
    """one gearbox of a tank drive. :meth:`motor`, :meth:`ratio`,
    :meth:`wheel_radius` and :meth:`stator_current_limit` are required, and a
    missing one is reported when the config is resolved. Each call changes this
    object and returns it.

    ::

        TankSideConfigs().motor(DCMotor.krakenX60FOC(1)).motor_count(2)
            .ratio(8.45).wheel_radius(0.0762).stator_current_limit(60)
    """

    def __init__(self) -> None:
        self._base_motor: object = None
        self._motor_count: int = 1
        self._ratio: Optional[float] = None
        self._wheel_radius_m: Optional[float] = None
        self._stator_current_limit_a: Optional[float] = None

    def motor(self, motor: object) -> "TankSideConfigs":
        """the drive motor, before any reduction.

        :param motor: motor model for one drive motor

        :returns: this ``TankSideConfigs``, for chaining
        """
        if motor is None:
            raise TypeError("base_motor must not be None")
        self._base_motor = motor
        return self

    def motor_count(self, count: int) -> "TankSideConfigs":
        """the motors on this side; 1 unless set.

        :param count: how many drive motors are on this side; at least 1

        :returns: this ``TankSideConfigs``, for chaining
        """
        if not isinstance(count, int) or count < 1:
            raise ValueError(f"motor_count must be a positive integer; got {count}")
        self._motor_count = count
        return self

    def ratio(self, ratio: float) -> "TankSideConfigs":
        """the drive reduction.

        :param ratio: motor rotations per wheel rotation; finite and positive

        :returns: this ``TankSideConfigs``, for chaining
        """
        ratio = float(ratio)
        _ModuleSpec._validate_ratio(ratio)
        self._ratio = ratio
        return self

    def wheel_radius(self, meters: float) -> "TankSideConfigs":
        """the wheel radius.

        :param meters: wheel radius, in meters; finite and positive

        :returns: this ``TankSideConfigs``, for chaining
        """
        self._wheel_radius_m = _finite_positive("wheel_radius_m", meters)
        return self

    def stator_current_limit(self, amps: float) -> "TankSideConfigs":
        """the stator current limit of each motor.

        :param amps: stator current limit per motor, in amps; finite and positive

        :returns: this ``TankSideConfigs``, for chaining
        """
        self._stator_current_limit_a = _finite_positive("drive_current_limit_a", amps)
        return self

    def _side(self, name: str = "this side") -> "_DifferentialSide":
        missing = _unset((
            ("motor", self._base_motor), ("ratio", self._ratio),
            ("wheel_radius", self._wheel_radius_m),
            ("stator_current_limit", self._stator_current_limit_a)))
        if missing:
            raise ValueError("TankSideConfigs needs motor, ratio, wheel_radius and"
                             f" stator_current_limit; {name} is missing {missing}")
        return _DifferentialSide.from_gearing(self._base_motor, self._ratio, self._motor_count,
                                              self._wheel_radius_m, self._stator_current_limit_a)

    def _copy(self) -> "TankSideConfigs":
        import copy
        return copy.copy(self)


class TankConfigs:
    """a tank drivetrain: two :class:`TankSideConfigs`, its top speed and its
    track width. All four are required, and a missing one is reported when the
    config is resolved. FRC R502 limits a robot to 4 propulsion motors. Each
    call changes this object and returns it.

    ::

        TankConfigs().left(side).right(side).top_speed(4.2).track_width(0.56)
    """

    def __init__(self) -> None:
        self._left: Optional[TankSideConfigs] = None
        self._right: Optional[TankSideConfigs] = None
        self._top_speed_mps: Optional[float] = None
        self._track_width_m: Optional[float] = None
        self._wheel_cof: float = 1.1

    @staticmethod
    def _require_side(side: TankSideConfigs) -> TankSideConfigs:
        if not isinstance(side, TankSideConfigs):
            raise TypeError("a tank side must be a TankSideConfigs")
        return side._copy()

    def left(self, side: TankSideConfigs) -> "TankConfigs":
        """the left gearbox, copied.

        :param side: the left side

        :returns: this ``TankConfigs``, for chaining
        """
        self._left = self._require_side(side)
        return self

    def right(self, side: TankSideConfigs) -> "TankConfigs":
        """the right gearbox, copied.

        :param side: the right side

        :returns: this ``TankConfigs``, for chaining
        """
        self._right = self._require_side(side)
        return self

    def top_speed(self, mps: float) -> "TankConfigs":
        """the robot's real top speed at 12 V.

        :param mps: measured top speed at 12 V, in meters per second; finite and positive

        :returns: this ``TankConfigs``, for chaining
        """
        self._top_speed_mps = _finite_positive("max_drive_speed_mps", mps)
        return self

    def track_width(self, meters: float) -> "TankConfigs":
        """the distance between the left and right wheels.

        :param meters: track width, in meters; finite and positive

        :returns: this ``TankConfigs``, for chaining
        """
        self._track_width_m = _finite_positive("track_width_m", meters)
        return self

    def cof(self, value: float) -> "TankConfigs":
        """the wheel grip; 1.1 (Colson on carpet) unless set.

        :param value: coefficient of friction; finite and positive

        :returns: this ``TankConfigs``, for chaining
        """
        self._wheel_cof = _finite_positive("wheel_cof", value)
        return self

    def _spec(self) -> "_DifferentialSpec":
        missing = _unset((
            ("left", self._left), ("right", self._right), ("top_speed", self._top_speed_mps),
            ("track_width", self._track_width_m)))
        if missing:
            raise ValueError("TankConfigs needs left, right, top_speed and track_width;"
                             f" missing {missing}")
        return _DifferentialSpec(self._left._side("the left side"),
                                 self._right._side("the right side"), self._top_speed_mps,
                                 self._track_width_m, self._wheel_cof)

    def _copy(self) -> "TankConfigs":
        out = TankConfigs()
        out._left = None if self._left is None else self._left._copy()
        out._right = None if self._right is None else self._right._copy()
        out._top_speed_mps = self._top_speed_mps
        out._track_width_m = self._track_width_m
        out._wheel_cof = self._wheel_cof
        return out


_MECANUM_WHEELS = ("front-left", "front-right", "back-left", "back-right")


def _require_mecanum_margin(margin: float) -> float:
    margin = float(margin)
    if not math.isfinite(margin) or margin < 0.0 or margin >= 1.0:
        raise ValueError("[Tempo] mecanum margin must be finite, at least 0 and below 1")
    return margin


def _require_strafe_efficiency(efficiency: float) -> float:
    efficiency = float(efficiency)
    if not math.isfinite(efficiency) or efficiency <= 0.0 or efficiency > 1.0:
        raise ValueError("[Tempo] mecanum strafe efficiency must be above 0 and at most 1;"
                         f" got {efficiency!r}")
    return efficiency


def _wheel_offset_xy(offset: Any) -> Tuple[float, float]:
    if hasattr(offset, "x_m") and hasattr(offset, "y_m"):
        return float(offset.x_m), float(offset.y_m)
    xy = point_xy(offset)
    if xy is not None:
        return xy
    if (isinstance(offset, (tuple, list)) and len(offset) == 2
            and all(isinstance(v, (int, float)) and not isinstance(v, bool) for v in offset)):
        return float(offset[0]), float(offset[1])
    raise TypeError("[Tempo] a mecanum wheel offset is an (x, y) pair or a Translation2d;"
                    f" got {type(offset).__name__}")


def _require_wheel_offsets(offsets: Sequence[Any]) -> Tuple[Tuple[float, float], ...]:
    """the four offsets, FL, FR, BL, BR, checked wheel by wheel, as (x, y) tuples."""
    if len(offsets) != len(_MECANUM_WHEELS):
        raise ValueError("[Tempo] mecanum wheel offsets are four, FL, FR, BL, BR;"
                         f" got {len(offsets)}")
    out = []
    for wheel, offset in zip(_MECANUM_WHEELS, offsets):
        if offset is None:
            raise ValueError("[Tempo] mecanum wheel offsets need all four wheels;"
                             f" the {wheel} offset is missing")
        x, y = _wheel_offset_xy(offset)
        if not (math.isfinite(x) and math.isfinite(y)):
            raise ValueError("[Tempo] mecanum wheel offsets must be finite;"
                             f" the {wheel} offset is not")
        out.append((x, y))
    return tuple(out)


class MecanumConfigs:
    """the mecanum drivetrain. Holonomic: Tempo emits a ``ChassisSpeeds`` that
    ``MecanumDriveKinematics`` turns into wheel speeds. The planner limits
    speed by direction relative to the robot, so strafing runs slower than
    driving forward, and the wheels share their speed between translation and
    turning. Mecanum has no steerable modules to derive limits from, so pair it
    with :meth:`TempoConfig.with_limits`.

    ::

        MecanumConfigs().strafe_efficiency(0.75).wheel_offsets(fl, fr, bl, br)

    Without :meth:`wheel_offsets`, the planner takes the turning radius from
    the footprint.
    """

    #: the share of commanded sideways speed a mecanum wheel delivers when unset.
    DEFAULT_STRAFE_EFFICIENCY = 0.8

    def __init__(self) -> None:
        self._strafe_efficiency = MecanumConfigs.DEFAULT_STRAFE_EFFICIENCY
        self._mecanum_margin = 0.0
        self._wheel_offsets: Optional[Tuple[Tuple[float, float], ...]] = None

    def strafe_efficiency(self, value: float) -> "MecanumConfigs":
        """the share of commanded sideways speed the wheels deliver, since the
        rollers slip when strafing. Finite, above 0 and at most 1; default 0.8.
        Measure it by commanding a pure strafe and dividing the speed the robot
        reaches by the speed commanded.

        :param value: the share of commanded sideways speed delivered, in (0, 1]

        :returns: this ``MecanumConfigs``, for chaining
        """
        self._strafe_efficiency = _require_strafe_efficiency(value)
        return self

    def margin(self, value: float) -> "MecanumConfigs":
        """Fraction of wheel speed and acceleration held for battery sag and roller slip.

        :param value: the fraction held back, in [0, 1); 0 by default

        :returns: this ``MecanumConfigs``, for chaining
        """
        self._mecanum_margin = _require_mecanum_margin(value)
        return self

    def wheel_offsets(self, *offsets: Offset) -> "MecanumConfigs":
        """the four wheel positions FL, FR, BL, BR in the robot frame (+x
        forward, +y left, meters), each an ``(x, y)`` pair or a
        ``Translation2d``. The planner takes the turning radius, the largest
        ``|x| + |y|`` over the wheels, from them; without them it uses the
        footprint.

        :param offsets: the four wheel positions FL, FR, BL, BR in the robot frame, in meters

        :returns: this ``MecanumConfigs``, for chaining
        """
        self._wheel_offsets = _require_wheel_offsets(offsets)
        return self

    def _resolve(self) -> "_ResolvedConfig.Mecanum":
        return _ResolvedConfig.Mecanum(self._strafe_efficiency, self._wheel_offsets,
                                       self._mecanum_margin)

    def _copy(self) -> "MecanumConfigs":
        import copy
        return copy.copy(self)


class LimitsConfigs:
    """how hard routes may drive. Leave it out and the limits are derived from
    the drivetrain.

    With a drive model (a swerve module with the mass and four module
    offsets, a tank's two sides), a value here replaces the estimate Tempo
    derives, up to the drivetrain's ceiling from simple physics: the
    theoretical wheel free speed, the force at the drive current limit over
    the mass within grip, and grip for cornering. A value above a ceiling
    plans at the ceiling. Measured limits are ceilings in place of those.
    With neither, as on mecanum, the values here stand.

    ::

        LimitsConfigs().max_velocity(4.5).max_acceleration(3.0).max_centripetal(5.0)

    Every limit also takes a callable, which makes it live: Tempo samples it
    at 5 Hz and the next route it builds uses the new value. A route warmed
    while disabled is built again::

        LimitsConfigs().max_velocity(lambda: max_speed.get())
    """

    def __init__(self) -> None:
        self._live = _LiveValues()
        self._max_velocity_mps = None
        self._max_acceleration_mps2 = None
        self._max_centripetal_mps2 = None
        self._max_angular_velocity_rad_s = None
        self._max_angular_acceleration_rad_s2 = None
        # the whole constraint set from of(); a setter changes one value of it.
        self._full: Optional[TrajectoryConstraints] = None

    @staticmethod
    def of(constraints: TrajectoryConstraints) -> "LimitsConfigs":
        """the whole constraint set, start speed, end speed and steer-rate cap
        included. Each limit is still held within the drivetrain's ceilings,
        and a setter called on the result changes only that value.

        :param constraints: the whole constraint set

        :returns: a new ``LimitsConfigs``
        """
        if constraints is None:
            raise ValueError("constraints must not be None")
        out = LimitsConfigs()
        out._full = constraints
        return out

    def max_velocity(self, mps) -> "LimitsConfigs":
        """Top speed (m/s) routes may command, or a callable answering it.

        :param mps: the top speed, in meters per second and finite and positive, or a callable
            that returns it

        :returns: this ``LimitsConfigs``, for chaining
        """
        self._max_velocity_mps = _setting(
            self._live, "limits.max_velocity", mps, _positive("max_velocity_mps"))
        return self

    def max_acceleration(self, mps2) -> "LimitsConfigs":
        """Peak acceleration (m/s^2) routes may command, or a callable answering it.

        :param mps2: the peak acceleration, in meters per second squared and finite and
            positive, or a callable that returns it

        :returns: this ``LimitsConfigs``, for chaining
        """
        self._max_acceleration_mps2 = _setting(
            self._live, "limits.max_acceleration", mps2, _positive("max_acceleration_mps2"))
        return self

    def max_centripetal(self, mps2) -> "LimitsConfigs":
        """Peak centripetal (cornering) acceleration (m/s^2), or a callable
        answering it; defaults to the acceleration cap when one is named here,
        else the drivetrain's.

        :param mps2: the peak centripetal acceleration, in meters per second squared and
            finite and positive, or a callable that returns it

        :returns: this ``LimitsConfigs``, for chaining
        """
        self._max_centripetal_mps2 = _setting(
            self._live, "limits.max_centripetal", mps2, _positive("max_centripetal_mps2"))
        return self

    def max_angular_velocity(self, radps) -> "LimitsConfigs":
        """Chassis max angular velocity (rad/s): the rate routes plan their
        turns within. The planner slew-limits the reference heading to it.
        Heading feedback adds to the planned rate and may pass it, up to the
        turn rate the drivetrain's free speed gives. Omit it, or pass zero, and
        routes turn within the rate that drives the outermost module at the
        robot's full speed (full speed over the largest module offset). A
        stated rate can rise above that one up to the theoretical wheel free
        speed over the largest module offset (a measured turn rate where the
        robot was calibrated); a rate above that, an infinite one included,
        plans and runs at it. Without a drive model an infinite rate leaves
        the turn uncapped. A tank or mecanum drive takes a finite rate.

        A callable makes it live: Tempo samples it at 5 Hz and the next route
        it builds uses the new value.

        :param radps: the rotation-rate ceiling, in radians per second, or a callable that
            returns it; zero derives it, and a value above the drivetrain's ceiling plans at
            the ceiling

        :returns: this ``LimitsConfigs``, for chaining
        """
        self._max_angular_velocity_rad_s = _setting(
            self._live, "limits.max_angular_velocity", radps,
            _non_negative_angular("max_angular_velocity_radps"))
        return self

    def max_angular_acceleration(self, radps2) -> "LimitsConfigs":
        """Chassis angular acceleration limit for planned rotation. The
        commanded turn rate, heading feedback included, changes by no more from
        one loop to the next than the angular acceleration the force at the
        drive current limit within grip gives.

        Omit it, or pass zero, and routes take the angular acceleration the
        wheels' force at the robot's full acceleration gives the chassis. A
        stated limit can rise above that one up to the angular acceleration
        the force at the drive current limit within grip gives (a measured
        one where the robot was calibrated); a limit above that, positive
        infinity included, plans and runs at it. Without a drive model
        positive infinity leaves the turn rate free to step. A tank or mecanum
        drive takes a finite limit. A callable makes it live.

        :param radps2: the angular acceleration limit, in radians per second squared, or a
            callable that returns it; zero derives it, and a value above the drivetrain's
            ceiling plans at the ceiling

        :returns: this ``LimitsConfigs``, for chaining
        """
        self._max_angular_acceleration_rad_s2 = _setting(
            self._live, "limits.max_angular_acceleration", radps2,
            _non_negative_angular("max_angular_acceleration_radps2"))
        return self

    def _copy(self) -> "LimitsConfigs":
        import copy
        out = copy.copy(self)
        out._live = _LiveValues()
        out._live.add_all(self._live)
        return out

    def _states_limits(self) -> bool:
        return self._states_linear() or any(value is not None for value in (
            self._max_angular_velocity_rad_s, self._max_angular_acceleration_rad_s2))

    def _states_linear(self) -> bool:
        return self._full is not None or any(value is not None for value in (
            self._max_velocity_mps, self._max_acceleration_mps2, self._max_centripetal_mps2))

    def _place_angular(self, settings: "_ConfigSettings", swerve: bool) -> None:
        """put the stated turn limits where the drivetrain reads them. A swerve
        robot's are robot-wide caps, which bound a leg with limits of its own
        too. A tank or mecanum drive's are part of its constraint set, and
        take finite values."""
        pairs = (("_max_angular_velocity_rad_s", "_max_angular_velocity_radps",
                  "max_angular_velocity_rad_s", "angular velocity", "limits.max_angular_velocity"),
                 ("_max_angular_acceleration_rad_s2", "_max_angular_acceleration_radps2",
                  "max_angular_acceleration_rad_s2", "angular acceleration",
                  "limits.max_angular_acceleration"))
        for own, robot_wide, in_set, label, setting in pairs:
            stated = getattr(self, own)
            if stated is None:
                continue
            if swerve:
                setattr(settings, robot_wide, stated)
                setattr(self, own, None)
                if self._full is not None:
                    self._full = replace(self._full, **{in_set: 0.0})
            elif callable(stated):
                finite = _finite_non_negative(label)
                reader = _Reader(stated.source,
                                 lambda answer, parse=stated.parse, check=finite:
                                 check(parse(answer)))
                setattr(self, own, reader)
                self._live.set(setting, reader)
            else:
                _finite_non_negative(label)(stated)

    def _resolve_against(
            self, hardware: Optional[TrajectoryConstraints]) -> TrajectoryConstraints:
        """the constraints this section asks for, in place of the ones the drivetrain
        derives. The core holds each within the drivetrain's ceilings when it
        resolves the speed levels (``drive_model::ResolvedConfig``), and everything
        that plans reads them from there.

        A speed ceiling on its own is a choice about how fast to drive a path, not a
        statement about the drivetrain, so it keeps ``hardware``'s acceleration limit.
        A cornering cap named beside it is still a choice and still applies, as the
        angular caps do. ``hardware`` is ``None`` when the config was not built from a
        drivetrain, and then the section has to carry a whole constraint set.
        """
        velocity = _read(self._max_velocity_mps)
        acceleration = _read(self._max_acceleration_mps2)
        centripetal = _read(self._max_centripetal_mps2)
        angular_velocity = _read(self._max_angular_velocity_rad_s)
        angular_acceleration = _read(self._max_angular_acceleration_rad_s2)
        if self._full is not None:
            full = self._full
            return replace(
                full,
                max_velocity_mps=full.max_velocity_mps if velocity is None else velocity,
                max_acceleration_mps2=(full.max_acceleration_mps2 if acceleration is None
                                       else acceleration),
                max_centripetal_mps2=(full.max_centripetal_mps2 if centripetal is None
                                      else centripetal),
                max_angular_velocity_rad_s=(full.max_angular_velocity_rad_s
                                            if angular_velocity is None else angular_velocity),
                max_angular_acceleration_rad_s2=(
                    full.max_angular_acceleration_rad_s2 if angular_acceleration is None
                    else angular_acceleration))
        if hardware is None:
            if velocity is not None and acceleration is None:
                raise ValueError(
                    "LimitsConfigs needs .max_acceleration(...) beside "
                    ".max_velocity(...), or a drivetrain to take the acceleration from")
            if velocity is None:
                raise ValueError(
                    "LimitsConfigs needs .max_velocity(...) beside "
                    ".max_acceleration(...), or a drivetrain to take the velocity from")
        if acceleration is None:
            # Boundary velocities and the steer-rate cap come from the drivetrain too:
            # they describe the same hardware, not the speed the author picked.
            return replace(
                hardware,
                max_velocity_mps=hardware.max_velocity_mps if velocity is None else velocity,
                max_centripetal_mps2=(hardware.max_centripetal_mps2 if centripetal is None
                                      else centripetal),
                max_angular_velocity_rad_s=(hardware.max_angular_velocity_rad_s
                                            if angular_velocity is None else angular_velocity),
                max_angular_acceleration_rad_s2=(
                    hardware.max_angular_acceleration_rad_s2 if angular_acceleration is None
                    else angular_acceleration))
        if velocity is None:
            velocity = hardware.max_velocity_mps
        if centripetal is None:
            centripetal = acceleration
        return TrajectoryConstraints(
            velocity, acceleration, centripetal, 0.0, 0.0, 0.0,
            angular_velocity or 0.0, angular_acceleration or 0.0)


_UNSET: Any = object()


def _drift_threshold(meters: float) -> float:
    if not math.isfinite(meters) or meters <= 0:
        raise ValueError(f"drift threshold must be positive; got {meters}")
    return meters


def _replan_rate(hz: float) -> float:
    if not math.isfinite(hz) or hz <= 0:
        raise ValueError(f"replan rate must be positive; got {hz} Hz")
    return hz


def _replan_blend(seconds: float) -> float:
    if not math.isfinite(seconds) or seconds < 0:
        raise ValueError(f"blend duration must be >= 0; got {seconds}")
    return seconds


class ReplanningConfigs:
    """when and how Tempo replans. Optional. Given to
    :meth:`TempoConfig.with_replanning` for the robot and to
    ``Composer.replanning(...)`` for a leg.

    ::

        ReplanningConfigs()                     # derived drift, <= 10 Hz, 250 ms blend
        ReplanningConfigs.off()                 # never replan

        ReplanningConfigs().drift(Sensitivity.HIGH).rate(8.0).blend(0.3) \\
            .opening_first(True).mode(ReplanMode.NEW_PATH)

    :meth:`drift`, :meth:`rate` and :meth:`blend` also take a callable. On the
    robot's config it is live: Tempo samples it at 5 Hz and the next route it
    builds uses the new value. On a leg it is read when the route is built, and
    the built route keeps that value. A setting a leg leaves out follows the
    robot's config each time the route is built.

    Where planning runs, on Tempo's helper threads or in the robot loop, is
    :meth:`PlanningConfigs.in_background`.
    """

    # Explicit per-leg settings. Unspecified settings inherit the built config,
    # including its rate limit and opening-first choice.
    _NAMED_THRESHOLD = 1
    _NAMED_RATE = 2
    _NAMED_BLEND = 4
    _NAMED_ASYNC = 8
    _NAMED_MODE = 16
    # which named setting each ReplanSettings field a callable can answer is
    _NAMED_BY_FIELD = {"tracking_error_threshold_m": _NAMED_THRESHOLD,
                       "min_interval_s": _NAMED_RATE,
                       "blend_duration_s": _NAMED_BLEND}

    def __init__(self) -> None:
        self._settings = ReplanSettings.defaults()
        # Derived-threshold scaling (threshold from arrival tolerance + robot
        # size, not a constant); None = the exact threshold in settings stands.
        self._scale: Optional[float] = 1.0
        self._named = 0
        self._live = _LiveValues()
        # the ReplanSettings fields a callable answers, each with its reader
        self._readers: Dict[str, Callable[[], float]] = {}
        self._reported_failure = False

    @staticmethod
    def off() -> "ReplanningConfigs":
        """never replan: follow the originally planned route to the end.

        :returns: a replanning config with replanning disabled
        """
        out = ReplanningConfigs()
        out._settings = ReplanSettings.defaults().disabled()
        out._scale = None
        return out

    def drift(self, meters) -> "ReplanningConfigs":
        """how far off the path triggers a replan: the exact drift in meters,
        or :attr:`Sensitivity.HIGH` to reroute at half the derived threshold
        and :attr:`Sensitivity.LOW` to tolerate double.

        :param meters: the tracking error that triggers a replan, in meters, finite and
            positive, a callable that returns it, or a :class:`Sensitivity` scale on the derived
            threshold

        :returns: this ``ReplanningConfigs``, for chaining
        """
        if isinstance(meters, Sensitivity):
            self._live.clear("replanning.drift")
            self._readers.pop("tracking_error_threshold_m", None)
            self._settings = replace(
                self._settings,
                tracking_error_threshold_m=ReplanSettings.defaults().tracking_error_threshold_m)
            self._scale = meters.value
            self._named &= ~self._NAMED_THRESHOLD
            return self
        stated = _setting(self._live, "replanning.drift", meters, _drift_threshold)
        self._place("tracking_error_threshold_m", stated, lambda m: m)
        self._scale = None
        self._named |= self._NAMED_THRESHOLD
        return self

    def rate(self, hz: _Tunable) -> "ReplanningConfigs":
        """Replan rate ceiling: "at most this many times a second". Default 10 Hz.

        :param hz: the most replans per second, in hertz, finite and positive, or a callable
            that returns it

        :returns: this ``ReplanningConfigs``, for chaining
        """
        stated = _setting(self._live, "replanning.rate", hz, _replan_rate)
        self._place("min_interval_s", stated, lambda rate: 1.0 / rate)
        self._named |= self._NAMED_RATE
        return self

    def blend(self, seconds: _Tunable) -> "ReplanningConfigs":
        """how long (s) the old route blends into the new one. Default 250 ms.

        :param seconds: time over which the new route blends in, in seconds, finite and not
            negative, zero for no blend, or a callable that returns it

        :returns: this ``ReplanningConfigs``, for chaining
        """
        stated = _setting(self._live, "replanning.blend", seconds, _replan_blend)
        self._place("blend_duration_s", stated, lambda blend: blend)
        self._named |= self._NAMED_BLEND
        return self

    def opening_first(self, enabled: bool = _UNSET):
        """with a value, whether a leg whose path is longer than 8 m plans its
        first 3 m first, so the robot starts driving while the rest is planned
        and arrives as a replan. Default ``False``: each leg is planned whole
        before it drives. The opening's plan differs from the whole leg's, so
        the path driven differs too. A replay runtime, such as ``SimRun``'s,
        and a standalone ``Replanner`` also take that leg's replans from a
        worker instead of the tick. It never moves planning onto or off the
        robot loop; that is :meth:`PlanningConfigs.in_background`. With no
        argument, reads the setting.

        :param enabled: ``True`` to plan a long leg's opening before the rest

        :returns: this ``ReplanningConfigs``, for chaining; with no argument, the setting
        """
        if enabled is _UNSET:
            return self._settings.async_replan
        self._settings = self._settings.with_async_replan(bool(enabled))
        self._named |= self._NAMED_ASYNC
        return self

    def mode(self, mode: ReplanMode = _UNSET):
        """with a value, where a replan heads after the robot is pushed off
        its path. ``ReplanMode.REJOIN_PATH`` (the default) plans back onto the
        planned path at the nearest point ahead and follows it, so a path
        shaped on purpose, such as a sweep over game pieces, is still driven;
        with no clear way back it drives a new path to the leg's end and logs
        the ``rejoin`` warning. ``ReplanMode.NEW_PATH`` plans a new path
        straight to the leg's end. With no argument, reads the setting.

        :param mode: where a replan heads

        :returns: this ``ReplanningConfigs``, for chaining; with no argument, the mode
        """
        if mode is _UNSET:
            return self._settings.mode
        self._settings = self._settings.with_mode(mode)
        self._named |= self._NAMED_MODE
        return self

    def settings(self) -> ReplanSettings:
        """Runtime settings before derivation. The drift threshold is 0.25 m
        regardless of :class:`Sensitivity`; the resolved threshold depends on
        arrival tolerance and robot size. See :meth:`resolve_against` for a leg's
        settings and ``Tempo.config().replan_settings`` for the robot's settings.

        :returns: the settings as given, before derivation, each callable read once
        """
        if not self._readers:
            return self._settings
        return replace(self._settings,
                       **{name: read() for name, read in self._readers.items()})

    def _place(self, setting: str, stated: Any, value_of: Callable[[float], float]) -> None:
        """keep ``stated``, a checked number or a reader, as ``setting``'s value."""
        if callable(stated):
            self._readers[setting] = lambda: value_of(stated())
        else:
            self._readers.pop(setting, None)
            self._settings = replace(self._settings, **{setting: value_of(stated)})

    def _unread_settings(self) -> ReplanSettings:
        """the settings with no callable read: a leg's until its route is built."""
        return self._settings

    def _read_for_leg(self) -> "_LegReplanning":
        """what a leg states, with each callable read once. A callable that
        raises or answers an invalid value leaves its setting to the robot's
        config, and one line says so."""
        named = self._named
        answers: Dict[str, float] = {}
        for setting, read in self._readers.items():
            try:
                answers[setting] = read()
            except Exception as rejected:  # noqa: BLE001 - a team's callable can raise anything
                named &= ~self._NAMED_BY_FIELD[setting]
                if not self._reported_failure:
                    self._reported_failure = True
                    from . import _live_config
                    _live_config.say_ignored(rejected)
        return _LegReplanning(replace(self._settings, **answers), named, self._scale)

    def resolve_against(self, global_config) -> ReplanSettings:
        """what this config means on a leg of a route, resolved against the robot's
        config: the :class:`Sensitivity` scale applied to that robot's
        *derived* threshold, and every knob the author did not name inherited from
        the robot rather than reset to the record defaults. A callable is read
        here, once, and a setting whose callable fails takes the robot's value.

        :param global_config: the robot's config, or ``None`` to return
            :meth:`settings` unchanged

        :returns: the settings for the leg
        """
        if global_config is None:
            return self.settings()
        return self._read_for_leg().against(global_config.replan_settings)

    def _copy(self) -> "ReplanningConfigs":
        import copy
        out = copy.copy(self)
        out._live = _LiveValues()
        out._live.add_all(self._live)
        out._readers = dict(self._readers)
        out._reported_failure = False
        return out


@dataclass(frozen=True)
class _LegReplanning:
    """a leg's :class:`ReplanningConfigs` with its callables read: the values
    it states, which of them are named, and its :class:`Sensitivity` scale.
    The settings it leaves out come from the robot's settings at each build.

    :param stated: the settings as stated, each callable's answer in place
    :param named: which settings the leg states
    :param scale: the scale on the robot's drift threshold, or ``None``
    """

    stated: ReplanSettings
    named: int
    scale: Optional[float]

    def against(self, robot: ReplanSettings) -> ReplanSettings:
        """the leg's settings under the robot's ``robot`` settings.

        :param robot: the robot's replanning settings

        :returns: the settings for the leg
        """
        stated, named = self.stated, self.named
        if named & ReplanningConfigs._NAMED_THRESHOLD:
            threshold = stated.tracking_error_threshold_m
        elif self.scale is not None:
            threshold = robot.tracking_error_threshold_m * self.scale
        else:
            threshold = robot.tracking_error_threshold_m
        return ReplanSettings(
            stated.enabled,
            threshold,
            (stated.min_interval_s if named & ReplanningConfigs._NAMED_RATE
             else robot.min_interval_s),
            (stated.blend_duration_s if named & ReplanningConfigs._NAMED_BLEND
             else robot.blend_duration_s),
            (stated.async_replan if named & ReplanningConfigs._NAMED_ASYNC
             else robot.async_replan),
            (stated.mode if named & ReplanningConfigs._NAMED_MODE
             else robot.mode))


def _legs_under(legs: Sequence[Any], replanning: Sequence[Optional[_LegReplanning]],
                robot: ReplanSettings) -> Sequence[Any]:
    """``legs`` with each one that has its own replanning config resolved
    against the robot's settings ``robot``; ``legs`` itself where none has."""
    if not replanning:
        return legs
    out = list(legs)
    for index, (leg, own) in enumerate(zip(legs, replanning)):
        if own is not None:
            settings = own.against(robot)
            if leg.replan_settings != settings:
                out[index] = replace(leg, replan_settings=settings)
    return out


# the refusal of a negative preplan_ahead, as
# tests/fixtures/api/planningSettings.json words it for every binding; {units}
# is the value given.
_NEGATIVE_PREPLAN_AHEAD = "[Tempo] the planning units kept ahead must be 0 or more; got {units}"


class PlanningConfigs:
    """where and when Tempo plans, robot-wide. Optional::

        planning = (PlanningConfigs()
                    .in_background(True)          # default
                    .warm_while_disabled(True)    # default
                    .preplan_ahead(2))            # default

    ``Auto.warmup()`` and ``TempoAutos.pre_plan(...)`` still run when robot
    code calls them, whatever this config says. A route's own
    ``Composer.preplan_ahead(n)`` overrides :meth:`preplan_ahead` for that
    route.
    """

    def __init__(self) -> None:
        # None: not stated, so a process with TEMPO_PLANNING_MODE=replay off a
        # robot still replays.
        self._background: Optional[bool] = None
        self._warm = True
        self._preplan_ahead = 2

    def in_background(self, enabled: bool) -> "PlanningConfigs":
        """whether plans and route builds run on Tempo's helper threads
        (``True``, the default) or in the robot loop that needs them
        (``False``). With ``False`` a run repeats tick for tick and its plans
        are the same, but each plan and build stalls the loop that waits for it
        for as long as it takes, tens of milliseconds on a roboRIO at a leg
        start or replan. A warm-up while disabled then builds and plans on the
        loop that asks for it. Stated either way, it applies on a real robot too;
        ``False`` prints one line on the console when the first route is
        built.

        :param enabled: ``True`` to plan on helper threads, ``False`` to plan in the robot loop

        :returns: this ``PlanningConfigs``, for chaining
        """
        self._background = bool(enabled)
        return self

    def warm_while_disabled(self, enabled: bool) -> "PlanningConfigs":
        """whether Tempo builds every registered auto as it is configured, as
        the auto is frozen and after each run, and plans the auto picked on a
        ``TempoAutos`` chooser on each disabled loop. Default ``True``. With
        ``False`` Tempo does none of that on its own, and each auto's first
        start builds its route and plans its first leg as it starts, which
        holds the robot at rest until that plan is ready (29 to 164 ms a plan,
        measured on a roboRIO). A warm-up robot code asks for still runs:
        ``Auto.warmup()``, and the pick of a ``TempoAutos.pre_plan(...)`` supplier.

        :param enabled: ``True`` to build and plan autos while disabled

        :returns: this ``PlanningConfigs``, for chaining
        """
        self._warm = bool(enabled)
        return self

    def preplan_ahead(self, units: int) -> "PlanningConfigs":
        """how many later planning units a route keeps planned ahead while
        driving and while it warms up. Default 2; 0 plans each unit as it
        starts, which holds the robot at each one until its plan lands. Larger
        values cost background CPU and memory, not loop time.

        Raises ``ValueError`` if ``units`` is negative.

        :param units: planning units kept ready ahead; 0 or more

        :returns: this ``PlanningConfigs``, for chaining
        """
        if isinstance(units, bool) or not isinstance(units, int):
            raise TypeError(f"preplan_ahead must be an int; got {units!r}")
        if units < 0:
            raise ValueError(_NEGATIVE_PREPLAN_AHEAD.replace("{units}", str(units)))
        self._preplan_ahead = units
        return self

    def _copy(self) -> "PlanningConfigs":
        import copy
        return copy.copy(self)


#: where a calibration saves its result, under the directory :meth:`MeasuredConfigs.saved_file` names.
_SAVED_CALIBRATION = ("tempo", "calibration.json")

# the measured-limit keys of a result's ``measured`` block, in the order the
# setters take them.
_MEASURED_KEYS = ("maxVelocityMps", "maxAccelerationMps2", "maxDecelerationMps2",
                  "maxAngularVelocityRadS", "maxAngularAccelerationRadS2", "lagS",
                  "steeringLagS", "wheelRadiusM")


def _measured_positive(what: str, value: float) -> float:
    value = float(value)
    if not math.isfinite(value) or value <= 0.0:
        raise ValueError(f"[Tempo] a measured {what} must be finite and positive; got {value}")
    return value


def _or_nan(value: Optional[float]) -> float:
    return math.nan if value is None else value


class MeasuredConfigs:
    """limits measured on the robot by :class:`~tempo.calibration.TempoCalibration`.
    Each measured value takes the place of the one Tempo derives from the
    motor, gearing, current limit and wheel friction; a limit stated in
    :class:`LimitsConfigs` stays a ceiling over it. Routes plan their
    acceleration with the smaller of the measured acceleration and
    deceleration, under the measured acceleration at each speed where the
    drive speeds up, and a swerve leg that turns while it drives keeps its
    speed plus its turn rate within the module speed fitted to the measured
    turning headroom. Given to :meth:`TempoConfig.with_measured`.

    Paste the block a calibration prints, or load the file it saved::

        TempoConfig().with_measured(MeasuredConfigs()
            .max_velocity(3.962).max_acceleration(8.104)
            .acceleration_at(1.21, 8.104).acceleration_at(2.37, 6.82)
            .acceleration_at(3.30, 4.10)
            .max_deceleration(7.951)
            .max_angular_velocity(11.03).max_angular_acceleration(37.07)
            .lag(0.042).steering_lag(0.031)
            .turning_at(0.99, 8.31, 30.2).turning_at(1.98, 5.52, 22.1))

        TempoConfig().with_measured(MeasuredConfigs.saved())

    Numbers are SI: meters per second, meters per second squared, radians
    per second, radians per second squared and seconds.
    """

    #: the file a calibration saves its result to, under the directory :meth:`saved_file` names.
    SAVED_FILE = "/".join(_SAVED_CALIBRATION)

    # where saved() and a calibration read and write instead; None for the default.
    _saved_file_override: Optional[Any] = None

    def __init__(self) -> None:
        # None where not measured, so equal limits compare equal
        self._max_velocity_mps: Optional[float] = None
        self._max_acceleration_mps2: Optional[float] = None
        self._max_deceleration_mps2: Optional[float] = None
        self._max_angular_velocity_rad_s: Optional[float] = None
        self._max_angular_acceleration_rad_s2: Optional[float] = None
        self._lag_s: Optional[float] = None
        self._steering_lag_s: Optional[float] = None
        self._wheel_radius_m: Optional[float] = None
        self._acceleration: List[Tuple[float, float]] = []
        self._turning: List[Tuple[float, float, float]] = []

    @staticmethod
    def saved() -> "MeasuredConfigs":
        """the limits the last calibration saved on this robot
        (:meth:`saved_file`), else the copy kept in
        ``deploy/tempo/calibration.json``, else none, with a printed note. A
        file on the robot that cannot be read, as a power cut during a save
        can leave it, is ignored with a printed warning. A deploy copy that
        cannot be read raises ``ValueError``.

        :returns: the saved limits, or empty limits when no file exists
        """
        from . import _console
        import sys
        file = MeasuredConfigs.saved_file()
        ignored = False
        # every read of the robot's file is inside the handler: before Python
        # 3.14 is_file() raises where a directory above the file cannot be searched
        try:
            if file.is_file():
                return MeasuredConfigs._read(file)
        except (_Unreadable, OSError) as damaged:
            ignored = True
            _console.say_here(f"[Tempo] ignored the saved calibration in {file}: it cannot be read"
                              f" ({damaged}). Run the calibration again to replace it.",
                              file=sys.stderr)
        if MeasuredConfigs._saved_file_override is None:
            deployed = _deployed_calibration()
            try:
                present = deployed.is_file()
            except OSError as error:
                raise ValueError(f"[Tempo] cannot read {deployed}: {error}") from error
            if present:
                return MeasuredConfigs.from_file(deployed)
        if not ignored:
            _console.say_here(f"[Tempo] no saved calibration in {file}; routes plan with the configured"
                              " limits until one runs.", file=sys.stderr)
        return MeasuredConfigs()

    @staticmethod
    def from_file(path: Any) -> "MeasuredConfigs":
        """the measured limits in ``path``, a calibration's saved result.

        :param path: a calibration's saved result file, a ``Path`` or a string

        :returns: the limits in the file. Raises ``ValueError`` if the file cannot be read
            or does not hold a calibration's result
        """
        from pathlib import Path
        if path is None:
            raise ValueError("file must not be None")
        file = Path(path)
        try:
            return MeasuredConfigs._read(file)
        except _Unreadable as error:
            raise ValueError(f"[Tempo] cannot read {file}: {error}") from error.__cause__

    @staticmethod
    def _read(file: Any) -> "MeasuredConfigs":
        """the limits in ``file``; :class:`_Unreadable` says why there are none."""
        try:
            text = file.read_text(encoding="utf-8")
        except (OSError, UnicodeError) as error:
            raise _Unreadable(str(error)) from error
        if not text.strip():
            raise _Unreadable("the file is empty")
        try:
            return MeasuredConfigs.from_json(text)
        except Exception as error:  # noqa: BLE001 - any parse failure means the same
            # the JSON parser's own errors name neither the file nor Tempo
            raise _Unreadable(str(error)) from error

    @staticmethod
    def from_json(text: str) -> "MeasuredConfigs":
        """the measured limits in ``text``: a calibration's result
        (``tempo.calibration/v1``) or its ``measured`` block alone.

        :param text: a ``tempo.calibration/v1`` result, or its ``measured`` block

        :returns: the limits in the JSON
        """
        import json
        if text is None:
            raise ValueError("json must not be None")
        root = json.loads(text)
        if not isinstance(root, dict):
            raise ValueError("[Tempo] measured limits are a JSON object")
        block = root.get("measured", root)
        if not isinstance(block, dict):
            raise ValueError("[Tempo] measured: expected an object")
        out = MeasuredConfigs()
        setters = (out.max_velocity, out.max_acceleration, out.max_deceleration,
                   out.max_angular_velocity, out.max_angular_acceleration, out.lag,
                   out.steering_lag)
        for key, setter in zip(_MEASURED_KEYS, setters):
            value = block.get(key)
            if value is not None:
                setter(_json_number(value, "measured." + key))
        radius = block.get("wheelRadiusM")
        if radius is not None:
            out._wheel_radius_m = _measured_positive(
                "wheel radius", _json_number(radius, "measured.wheelRadiusM"))
        for point in _json_points(block, "acceleration", 2, "[speed, acceleration] pairs"):
            out.acceleration_at(*point)
        for point in _json_points(block, "turning", 3, "[speed, rate, acceleration] triples"):
            out.turning_at(*point)
        out._require_acceleration_from_rest()
        return out

    def _require_acceleration_from_rest(self) -> None:
        """refuse an acceleration curve whose slowest point has no acceleration:
        the core refuses a curve that starts at none, and a config built on one
        plans with an acceleration of zero. A curve is checked whole, as a file
        is read and as a config takes these limits, since points may be added
        in any order."""
        if self._acceleration and min(self._acceleration, key=lambda p: p[0])[1] <= 0.0:
            raise ValueError("[Tempo] measured.acceleration: the slowest point needs a positive"
                             " acceleration")

    @staticmethod
    def saved_file() -> Any:
        """where a calibration saves its result on this robot, a ``Path``:
        ``/home/lvuser/tempo/calibration.json`` on a roboRIO and
        ``/home/systemcore/tempo/calibration.json`` on a SystemCore, the files
        Java and C++ use, which a deploy leaves alone. In simulation it is
        ``tempo/calibration.json`` beside ``robot.py``.

        :returns: the path a calibration saves to and :meth:`saved` reads first
        """
        from pathlib import Path
        override = MeasuredConfigs._saved_file_override
        if override is not None:
            return override
        from . import _wpi_compat
        directory = _wpi_compat.robot_data_directory_or_none()
        return Path(directory if directory is not None else Path.cwd()).joinpath(
            *_SAVED_CALIBRATION)

    @staticmethod
    def saved_file_for_testing(path: Any) -> None:
        """save to and read from ``path`` instead; None restores the default.
        A test seam.

        :param path: the file to use, or ``None`` for the default
        """
        from pathlib import Path
        MeasuredConfigs._saved_file_override = None if path is None else Path(path)

    def max_velocity(self, mps: float) -> "MeasuredConfigs":
        """the measured top speed (m/s).

        :param mps: the measured top speed, in meters per second; finite and positive

        :returns: this ``MeasuredConfigs``, for chaining
        """
        self._max_velocity_mps = _measured_positive("top speed", mps)
        return self

    def max_acceleration(self, mps2: float) -> "MeasuredConfigs":
        """the measured acceleration (m/s^2).

        :param mps2: the measured acceleration, in meters per second squared; finite and positive

        :returns: this ``MeasuredConfigs``, for chaining
        """
        self._max_acceleration_mps2 = _measured_positive("acceleration", mps2)
        return self

    def acceleration_at(self, speed: float, acceleration: float) -> "MeasuredConfigs":
        """one point of the acceleration curve: the acceleration (m/s^2) the
        robot reached while speeding up through ``speed``. Routes speed up
        within the curve, read on a straight line between points, the slowest
        point's below them and the fastest's beyond them; a point reading more
        than a slower one is lowered to it.

        :param speed: the speed of the point, in meters per second; not negative
        :param acceleration: the acceleration reached through that speed, in meters per second
            squared; not negative

        :returns: this ``MeasuredConfigs``, for chaining
        """
        speed, acceleration = float(speed), float(acceleration)
        if (not math.isfinite(speed) or speed < 0.0
                or not math.isfinite(acceleration) or acceleration < 0.0):
            raise ValueError("[Tempo] an acceleration point needs a finite speed and"
                             f" acceleration, neither negative; got {speed},"
                             f" {acceleration}")
        self._acceleration.append((speed, acceleration))
        return self

    def max_deceleration(self, mps2: float) -> "MeasuredConfigs":
        """the measured braking deceleration (m/s^2).

        :param mps2: the measured braking deceleration, in meters per second squared; finite and
            positive

        :returns: this ``MeasuredConfigs``, for chaining
        """
        self._max_deceleration_mps2 = _measured_positive("deceleration", mps2)
        return self

    def max_angular_velocity(self, radps: float) -> "MeasuredConfigs":
        """the measured top turn rate in place (rad/s).

        :param radps: the measured top turn rate, in radians per second; finite and positive

        :returns: this ``MeasuredConfigs``, for chaining
        """
        self._max_angular_velocity_rad_s = _measured_positive("turn rate", radps)
        return self

    def max_angular_acceleration(self, radps2: float) -> "MeasuredConfigs":
        """the measured angular acceleration in place (rad/s^2).

        :param radps2: the measured angular acceleration, in radians per second squared;
            finite and positive

        :returns: this ``MeasuredConfigs``, for chaining
        """
        self._max_angular_acceleration_rad_s2 = _measured_positive(
            "angular acceleration", radps2)
        return self

    def lag(self, seconds: float) -> "MeasuredConfigs":
        """the measured command lag (s): how long after a command the
        drivetrain moves with it. It becomes the follower latency unless
        :meth:`TempoConfig.with_lag` states one.

        :param seconds: the measured command lag, in seconds; not negative

        :returns: this ``MeasuredConfigs``, for chaining
        """
        seconds = float(seconds)
        if not math.isfinite(seconds) or seconds < 0.0:
            raise ValueError(
                f"[Tempo] a measured lag must be finite and not negative; got {seconds}")
        self._lag_s = seconds
        return self

    def steering_lag(self, seconds: float) -> "MeasuredConfigs":
        """the measured steering lag (s) of a swerve drive: how long after a
        command the robot travels in the direction commanded, where
        :meth:`lag` is how long after it the wheels reach the speed
        commanded. Where the follower latency is the measured lag, the
        direction of the route's motion is sent this much ahead and its speed
        the lag ahead.

        :param seconds: the measured steering lag, in seconds; not negative

        :returns: this ``MeasuredConfigs``, for chaining
        """
        seconds = float(seconds)
        if not math.isfinite(seconds) or seconds < 0.0:
            raise ValueError(
                f"[Tempo] a measured steering lag must be finite and not negative; got {seconds}")
        self._steering_lag_s = seconds
        return self

    def turning_at(self, speed: float, rate: float, acceleration: float) -> "MeasuredConfigs":
        """one point of the turning headroom: the turn rate (rad/s) and
        angular acceleration (rad/s^2) the robot reached while driving at
        ``speed``.

        :param speed: the speed of the point, in meters per second; not negative
        :param rate: the turn rate reached at that speed, in radians per second; not negative
        :param acceleration: the angular acceleration reached at that speed, in radians per
            second squared; finite and positive

        :returns: this ``MeasuredConfigs``, for chaining
        """
        speed, rate = float(speed), float(rate)
        if (not math.isfinite(speed) or speed < 0.0
                or not math.isfinite(rate) or rate < 0.0):
            raise ValueError("[Tempo] a turning point needs a finite speed and turn rate,"
                             f" neither negative; got {speed}, {rate}")
        self._turning.append((speed, rate,
                              _measured_positive("turning acceleration", acceleration)))
        return self

    @property
    def max_velocity_mps(self) -> float:
        """the measured top speed (m/s), NaN where not measured."""
        return _or_nan(self._max_velocity_mps)

    @property
    def max_acceleration_mps2(self) -> float:
        """the measured acceleration (m/s^2), NaN where not measured."""
        return _or_nan(self._max_acceleration_mps2)

    @property
    def max_deceleration_mps2(self) -> float:
        """the measured deceleration (m/s^2), NaN where not measured."""
        return _or_nan(self._max_deceleration_mps2)

    @property
    def max_angular_velocity_rad_s(self) -> float:
        """the measured top turn rate (rad/s), NaN where not measured."""
        return _or_nan(self._max_angular_velocity_rad_s)

    @property
    def max_angular_acceleration_rad_s2(self) -> float:
        """the measured angular acceleration (rad/s^2), NaN where not measured."""
        return _or_nan(self._max_angular_acceleration_rad_s2)

    @property
    def lag_s(self) -> float:
        """the measured command lag (s), NaN where not measured."""
        return _or_nan(self._lag_s)

    @property
    def steering_lag_s(self) -> float:
        """the measured steering lag (s), NaN where not measured."""
        return _or_nan(self._steering_lag_s)

    @property
    def wheel_radius_m(self) -> float:
        """the wheel radius (m) a calibration measured, NaN where not measured."""
        return _or_nan(self._wheel_radius_m)

    @property
    def acceleration_points(self) -> List[Tuple[float, float]]:
        """the acceleration curve, ``(speed, acceleration)`` per point."""
        return list(self._acceleration)

    @property
    def turning_points(self) -> List[Tuple[float, float, float]]:
        """the turning headroom, ``(speed, rate, acceleration)`` per point."""
        return list(self._turning)

    @property
    def planning_acceleration_mps2(self) -> float:
        """the acceleration routes plan with: the smaller of the measured
        acceleration (else the acceleration curve's slowest point) and
        deceleration, NaN with neither."""
        launch = self._max_acceleration_mps2
        if launch is None and self._acceleration:
            launch = min(self._acceleration)[1]
        if launch is None:
            return self.max_deceleration_mps2
        if self._max_deceleration_mps2 is None:
            return launch
        return min(launch, self._max_deceleration_mps2)

    def is_empty(self) -> bool:
        """whether nothing was measured.

        :returns: ``True`` if no value or point is set
        """
        return (not self._acceleration and not self._turning
                and all(value is None for value in self._values()))

    def to_json(self) -> Dict[str, Any]:
        """the route config's ``measured`` block.

        :returns: the measured values as a dict, unset values left out
        """
        out: Dict[str, Any] = {key: value for key, value in zip(_MEASURED_KEYS, self._values())
                               if value is not None}
        if self._acceleration:
            out["acceleration"] = [list(point) for point in self._acceleration]
        if self._turning:
            out["turning"] = [list(point) for point in self._turning]
        return out

    def _values(self) -> Tuple[Optional[float], ...]:
        return (self._max_velocity_mps, self._max_acceleration_mps2, self._max_deceleration_mps2,
                self._max_angular_velocity_rad_s, self._max_angular_acceleration_rad_s2,
                self._lag_s, self._steering_lag_s, self._wheel_radius_m)

    def _copy(self) -> "MeasuredConfigs":
        import copy
        out = copy.copy(self)
        out._acceleration = list(self._acceleration)
        out._turning = list(self._turning)
        return out

    def __eq__(self, other: object) -> bool:
        return (isinstance(other, MeasuredConfigs) and self._values() == other._values()
                and self._acceleration == other._acceleration
                and self._turning == other._turning)

    def __hash__(self) -> int:
        return hash((self._values(), tuple(self._acceleration), tuple(self._turning)))

    def __repr__(self) -> str:
        import json
        return "MeasuredConfigs" + json.dumps(self.to_json(), separators=(",", ":"))


def _json_number(value: Any, what: str) -> float:
    """a JSON number. A string or a boolean is refused, as the core refuses it
    in a config."""
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"[Tempo] {what}: expected a number")
    return float(value)


def _json_points(block: Any, key: str, size: int, shape: str) -> List[Tuple[float, ...]]:
    """the points under ``key``, each ``size`` numbers; none where the key is
    absent or null."""
    value = block.get(key)
    if value is None:
        return []
    what = "measured." + key
    if not isinstance(value, list):
        raise ValueError(f"[Tempo] {what}: expected {shape}")
    out = []
    for point in value:
        if not isinstance(point, list) or len(point) != size:
            raise ValueError(f"[Tempo] {what}: expected {shape}")
        out.append(tuple(_json_number(x, what) for x in point))
    return out


class _Unreadable(Exception):
    """why a file gave no measured limits."""


def _deployed_calibration() -> Any:
    """the calibration a deploy carries, ``deploy/tempo/calibration.json``."""
    from ._pack_selection import deploy_directory
    return deploy_directory().joinpath(*_SAVED_CALIBRATION)


class _OwnCopy:
    """a field of :class:`_ResolvedConfig` holding a mutable group. The config
    keeps its value to itself and each read answers a new copy, so a read-back
    changed by its caller never reaches what routes plan with.

    :param empty: makes the value of a field left at ``None``, or ``None`` to
        keep it
    """

    def __init__(self, empty: Optional[Callable[[], Any]] = None) -> None:
        self._empty = empty

    def __set_name__(self, owner: type, name: str) -> None:
        self._key = f"_own_{name}"

    def __get__(self, config: Any, owner: Optional[type] = None) -> Any:
        if config is None:
            return None
        held = config.__dict__[self._key]
        return None if held is None else held._copy()

    def __set__(self, config: Any, value: Any) -> None:
        if value is None and self._empty is not None:
            value = self._empty()
        config.__dict__[self._key] = value


@dataclass(frozen=True)
class _ResolvedConfig:
    """the values a :class:`TempoConfig` resolves to, which the runtime reads.
    ``Tempo.config()`` answers one.

    :param replan_settings: replanning settings
    :param constraints: trajectory limits routes plan with
    :param gains: follower PID gains
    :param robot_radius_m: obstacle-clearance radius, the footprint's circumradius, in meters
    :param preplan_ahead: planning units a route keeps ready while driving. Defaults to 2.
    :param default_translation_tolerance_m: distance from a waypoint that counts as arrived where
        a leg sets none, in meters. Defaults to 0.05.
    :param default_rotation_tolerance_rad: heading error that counts as arrived where a leg sets
        none, in radians. Defaults to 3 degrees.
    :param drivetrain_type: ``"swerve"`` (the default), ``"mecanum"`` or ``"differential"``
    :param track_width_m: track width of a differential drivetrain, in meters; 0 otherwise
    :param footprint: the robot's exact outline, or ``None`` for a circle of ``robot_radius_m``
    :param max_angular_velocity_radps: chassis angular velocity limit, in radians per second; 0
        when unset
    :param follower_latency_s: the follower's feedforward lead, in seconds; 0 for none
    :param follower_latency_estimated: whether the lead is the drive model's estimate, with no
        ``with_lag(...)`` stated and no calibrated lag
    :param follower_latency_calibrated: whether the lead is the measured limits' lag, with no
        ``with_lag(...)`` stated
    :param terrain: terrain cross-speed caps
    :param module_config: the swerve module hardware, or ``None``
    :param robot_mass_kg: robot mass, in kilograms; 0 when not built from hardware
    :param module_offsets_m: module offsets from the robot center, in meters, or ``None``
    :param differential_config: the tank hardware, or ``None``
    :param max_angular_acceleration_radps2: chassis angular acceleration limit, in radians per
        second squared; 0 when unset
    :param obstacle_margin_m: preferred obstacle gap beyond the body, in meters. Defaults to 0.10.
    :param selected_game_pack: the selected ``GamePack`` or ``GamePacks`` member, or ``None``
    :param mecanum: the mecanum settings, or ``None`` for swerve and tank
    :param background_planning: whether plans run on helper threads, or ``None`` when unstated
    :param warm_while_disabled: whether autos are built and planned while disabled. Defaults to
        ``True``.
    :param measured_limits: limits measured on the robot, or ``None``
    """

    @dataclass(frozen=True)
    class Mecanum:
        """the mecanum settings of a ``"mecanum"`` drivetrain.

        ``strafe_efficiency`` is the share of commanded sideways speed the
        wheels deliver, in (0, 1]; the planner limits speed by direction
        relative to the robot with it, so a strafe runs slower than a forward
        drive. ``wheel_offsets`` are the four wheel positions FL, FR, BL, BR in
        the robot frame (+x forward, +y left, meters) as ``(x, y)`` tuples, or
        ``None`` when not given; the planner shares wheel speed with turning
        about the largest ``|x| + |y|`` among them, and takes that radius from
        the footprint without them.

        :param strafe_efficiency: the share of commanded sideways speed the wheels deliver, in
            (0, 1]. Defaults to 0.8.
        :param wheel_offsets: the four wheel positions FL, FR, BL, BR in the robot frame, in
            meters, or ``None``
        :param mecanum_margin: fraction of wheel speed and acceleration the plan leaves unused,
            in [0, 1). Defaults to 0.
        """

        strafe_efficiency: float = 0.8
        wheel_offsets: Optional[Tuple[Tuple[float, float], ...]] = None
        mecanum_margin: float = 0.0

        def __post_init__(self) -> None:
            object.__setattr__(self, "strafe_efficiency",
                               _require_strafe_efficiency(self.strafe_efficiency))
            object.__setattr__(self, "mecanum_margin", _require_mecanum_margin(self.mecanum_margin))
            if self.wheel_offsets is not None:
                object.__setattr__(self, "wheel_offsets",
                                   _require_wheel_offsets(self.wheel_offsets))

        def turn_radius_m(self) -> Optional[float]:
            """the turning radius the planner shares wheel speed with: the
            largest ``|x| + |y|`` over the wheel offsets, or ``None`` without
            them.

            :returns: the turning radius in meters, or ``None``
            """
            if self.wheel_offsets is None:
                return None
            return max(abs(x) + abs(y) for x, y in self.wheel_offsets)

    replan_settings: ReplanSettings
    constraints: TrajectoryConstraints
    gains: FollowerGains
    robot_radius_m: float
    # how many future planning units every route keeps ready while driving
    # (PlanningConfigs.preplan_ahead); a Composer can override inline with
    # .preplan_ahead(n) for one route.
    preplan_ahead: int = 2
    default_translation_tolerance_m: float = _DEFAULT_TRANSLATION_TOLERANCE_M
    default_rotation_tolerance_rad: float = _DEFAULT_ROTATION_TOLERANCE_RAD
    # drivetrain: "swerve" (default) or "differential". track_width_m is meaningful
    # only for differential, it feeds the tank-feasible trajectory + Control.standard().
    drivetrain_type: str = "swerve"
    track_width_m: float = 0.0
    footprint: Optional[RobotFootprint] = None
    # Chassis max angular velocity (rad/s) as configured; 0 = unset. For holonomic drives
    # the planner slew-limits the reference heading to it, so a face-travel reversal at a
    # sharp node (e.g. a tight back-and-forth auto) or an uncapped rotation keyframe ramps at a
    # trackable rate instead of stepping; heading feedback adds to that rate and may pass
    # it, up to the turn rate the drivetrain's free speed gives. Unset,
    # routes take full speed over the largest module offset; positive infinity, like any
    # rate above the drivetrain's ceiling, plans and runs at that ceiling, and leaves the
    # turn uncapped only where the config has no drive model. Ignored for differential (heading is coupled to travel). Mirrors the
    # Java ``maxAngularVelocityRadps``.
    max_angular_velocity_radps: float = 0.0
    # sensor + actuation latency (s) the time-controlled follower leads its feedforward by;
    # 0 = none. Cancels the residual along-track lag (~v·latency) left after the half-tick
    # midpoint correction, so the robot sits on the commanded position. Mirrors Java
    # ``followerLatencyS``.
    follower_latency_s: float = 0.0
    # whether follower_latency_s is the drive model's estimate. A route starts on an estimate
    # and leads by the lag it measures on the drivetrain once that reads more than half a loop
    # longer. A stated or calibrated latency is kept as it is. Mirrors Java
    # ``followerLatencyEstimated``.
    follower_latency_estimated: bool = False
    # whether follower_latency_s is the measured limits' lag, with none stated. On a swerve
    # drive the follower then leads the direction of its feedforward by the measured steering
    # lag; a stated latency leads speed and direction alike, whatever its value. Mirrors Java
    # ``followerLatencyCalibrated``.
    follower_latency_calibrated: bool = False
    # Robot-side terrain-crossing speed caps (see :class:`TerrainConfigs`).
    # applied only inside a terrain zone a segment opts into with
    # ``Composer.cross(...)``; empty (the default) means every crossed terrain is
    # driven at full speed.
    terrain: "TerrainConfigs" = _OwnCopy(TerrainConfigs)
    # Hardware-derived configs retain their module model, mass, and offsets.
    module_config: Optional["_ModuleSpec"] = None
    robot_mass_kg: float = 0.0
    module_offsets_m: Optional[tuple] = None
    differential_config: Optional["_DifferentialSpec"] = None
    # Chassis angular acceleration in rad/s^2 as configured; zero = unset, where routes
    # plan and run at the angular acceleration the wheels' force at the robot's full
    # acceleration gives the chassis. Positive infinity, like any limit above the
    # drivetrain's ceiling, plans and runs at that ceiling, and leaves the turn rate free
    # to step only where the config has no drive model.
    max_angular_acceleration_radps2: float = 0.0

    obstacle_margin_m: float = 0.10
    selected_game_pack: object = None
    # the mecanum settings of a "mecanum" drivetrain; None for swerve and tank.
    mecanum: Optional["_ResolvedConfig.Mecanum"] = None
    # whether plans and route builds run on Tempo's helper threads (True) or in
    # the robot loop that needs them (False), as PlanningConfigs.in_background
    # stated it; None where the config leaves it to Tempo, which plans on the
    # helper threads.
    background_planning: Optional[bool] = None
    # whether Tempo builds registered autos as it is configured and plans the
    # chosen auto on each disabled loop (PlanningConfigs.warm_while_disabled).
    warm_while_disabled: bool = True
    # the limits measured on the robot (MeasuredConfigs), or None.
    measured_limits: Optional["MeasuredConfigs"] = _OwnCopy()

    def __post_init__(self) -> None:
        if self.selected_game_pack is not None:
            from .game_pack import GamePack
            from .game_packs import GamePacks
            if not isinstance(self.selected_game_pack, (GamePack, GamePacks)):
                raise ValueError("[Tempo] game pack must be a GamePack or GamePacks member")
        if not math.isfinite(self.obstacle_margin_m) or self.obstacle_margin_m < 0.0:
            raise ValueError(f"[Tempo] obstacle margin must be finite and non-negative; got {self.obstacle_margin_m}")
        if math.isnan(self.max_angular_acceleration_radps2) or self.max_angular_acceleration_radps2 < 0.0:
            raise ValueError(
                "max_angular_acceleration_radps2 must not be negative or NaN; "
                f"got {self.max_angular_acceleration_radps2}")
        if self.robot_radius_m <= 0:
            raise ValueError(f"robot_radius_m must be positive; got {self.robot_radius_m}")
        # Java reaches this field only through setPreplanAhead(int), so a wrong value
        # cannot compile there. Python's positional constructor has no such guard: a field
        # removed ahead of this one slides the next positional value into it, which would
        # otherwise surface as an int() crash deep inside Composer freeze.
        if isinstance(self.preplan_ahead, bool) or not isinstance(self.preplan_ahead, int):
            raise TypeError(
                f"preplan_ahead must be an int; got {self.preplan_ahead!r}")

    def has_module_physics(self) -> bool:
        """True when the config retains four modules\' hardware parameters.

        :returns: ``True`` for a config built from swerve module hardware
        """
        return (self.module_config is not None
                and self.module_offsets_m is not None
                and len(self.module_offsets_m) == 4)

    def is_differential(self) -> bool:
        """True when a differential/tank drivetrain was configured.

        :returns: ``True`` for ``drivetrain_type == "differential"``
        """
        return self.drivetrain_type == "differential"

    def with_constraints(self, new_constraints: TrajectoryConstraints) -> "_ResolvedConfig":
        """returns a copy with different :class:`TrajectoryConstraints`, used internally by
        per-segment Replanner builds.

        :param new_constraints: the trajectory limits for the copy

        :returns: a new ``_ResolvedConfig``; this one is unchanged
        """
        return replace(self, constraints=new_constraints)

    def with_gains(self, new_gains: FollowerGains) -> "_ResolvedConfig":
        """copy with different follower PID :class:`FollowerGains`. Used internally
        by per-segment Replanner builds when a segment overrides the gains via
        ``Composer.gains(...)``.

        :param new_gains: the follower gains for the copy

        :returns: a new ``_ResolvedConfig``; this one is unchanged
        """
        return replace(self, gains=new_gains)

    def _with_live_gains(self, gains: FollowerGains) -> "_ResolvedConfig":
        """this config with new follower gains, for the robot loop: every other
        value is shared, none of them read or checked again.

        :param gains: the follower gains for the copy

        :returns: a new ``_ResolvedConfig`` that is not live until registered
        """
        out = object.__new__(type(self))
        out.__dict__.update(self.__dict__)
        out.__dict__["gains"] = gains
        out.__dict__.pop("_live_recipe", None)
        out.__dict__.pop("_core_handle", None)
        return out

    def with_replan_settings(self, new_replan_settings: ReplanSettings) -> "_ResolvedConfig":
        """copy with different :class:`ReplanSettings`. Used internally by
        per-segment Replanner builds when a segment overrides replanning via
        ``Composer.replanning(...)`` / ``Composer.no_replanning()``.

        :param new_replan_settings: the replanning settings for the copy

        :returns: a new ``_ResolvedConfig``; this one is unchanged
        """
        return replace(self, replan_settings=new_replan_settings)

    def resolved_footprint(self) -> RobotFootprint:
        """the authored footprint, or the circle derived from the robot radius.

        the derived circle is 32 vertices and the config is immutable, so it is
        built on the first call and kept: freeze, route serialization and every
        Replanner.build ask for it again.

        :returns: the footprint
        """
        if self.footprint is not None:
            return self.footprint
        derived = self.__dict__.get("_derived_footprint")
        if derived is None:
            derived = RobotFootprint.circle(self.robot_radius_m)
            object.__setattr__(self, "_derived_footprint", derived)
        return derived

    @property
    def is_holonomic(self) -> bool:
        """True when heading can be commanded independently of the direction of travel."""
        return self.drivetrain_type != "differential"


class _ConfigSettings:
    """what a :class:`TempoConfig` states, with everything it left out
    resolved into a :class:`_ResolvedConfig`: derived constraints, derived
    replan threshold, physics-seeded follower latency and footprint fallbacks.
    """

    def __init__(self) -> None:
        # the callables among the settings below, sampled to tell when a live
        # config changed.
        self._live = _LiveValues()
        self._replan_settings: ReplanSettings = ReplanSettings.defaults()
        # a FollowerGains, or a callable answering one.
        self._gains = FollowerGains.defaults()
        self._constraints: Optional[TrajectoryConstraints] = None
        # Kept unresolved until the config resolves: resolving it needs the hardware-derived set.
        self._trajectory_config: Optional[LimitsConfigs] = None
        self._footprint: Optional[RobotFootprint] = None
        self._robot_radius_m: Optional[float] = None
        self._module_offsets: Optional[Sequence[Offset]] = None
        self._module: Optional[_ModuleSpec] = None
        self._differential_config: Optional[_DifferentialSpec] = None
        self._differential_mass_kg: float = 0.0
        self._mass_kg: Optional[float] = None
        self._translation_tolerance_m: float = _DEFAULT_TRANSLATION_TOLERANCE_M
        self._rotation_tolerance_rad: float = _DEFAULT_ROTATION_TOLERANCE_RAD
        self._drivetrain_type: str = "swerve"
        self._mecanum: Optional[_ResolvedConfig.Mecanum] = None
        self._replan_threshold_m: Optional[float] = None
        self._replan_scale: Optional[float] = None
        self._replan_async: bool = False
        self._replan_disabled: bool = False
        self._track_width_m: float = 0.0
        self._max_angular_velocity_radps: float = 0.0
        self._max_angular_acceleration_radps2: float = 0.0
        self._selected_game_pack = None
        self._preplan_ahead: int = 2
        self._background_planning: Optional[bool] = None
        self._warm_while_disabled: bool = True
        self._obstacle_margin_m: float = 0.10
        self._terrain: TerrainConfigs = TerrainConfigs()
        self._follower_latency_s: float = 0.0
        self._follower_latency_explicit: bool = False
        # Physics-seeded feedforward lead from the drivetrain; used unless with_lag(...) states
        # one.
        self._derived_follower_latency_s: float = 0.0
        # limits measured on the robot, or None
        self._measured: Optional[MeasuredConfigs] = None
        # whether self._constraints came from the differential drive's hardware model
        self._constraints_from_differential: bool = False
        # the groups holding callables, read once each time the config resolves
        self._module_source: Optional[ModuleConfigs] = None
        self._replanning_source: Optional[ReplanningConfigs] = None
        self._terrain_source: Optional[TerrainConfigs] = None

    def _drivetrain(self, kind: str) -> "_ConfigSettings":
        self._drivetrain_type = kind
        return self

    def _replan_at(self, threshold_m: float) -> "_ConfigSettings":
        """Replan once the robot is more than ``threshold_m`` off the planned path.

        If omitted, derive the threshold from arrival tolerance and footprint.
        """
        if not math.isfinite(threshold_m) or threshold_m <= 0:
            raise ValueError(f"replan threshold must be positive; got {threshold_m}")
        self._replan_threshold_m = float(threshold_m)
        self._replan_scale = None
        return self

    def _replan_eagerly(self) -> "_ConfigSettings":
        """Reroute on smaller drift than the derived default."""
        self._replan_scale = 0.5
        self._replan_threshold_m = None
        return self

    def _replan_patiently(self) -> "_ConfigSettings":
        """Tolerate more drift before rerouting than the derived default."""
        self._replan_scale = 2.0
        self._replan_threshold_m = None
        return self

    def _replan_opening_first(self) -> "_ConfigSettings":
        """on every leg longer than 8 m, plan its first 3 m and start driving
        while the rest is planned (:meth:`ReplanningConfigs.opening_first`
        for every leg). A replay runtime, such as ``SimRun``'s, and a standalone
        ``Replanner`` also take that leg's replans from a worker. Off by
        default."""
        self._replan_async = True
        return self

    def _no_replanning(self) -> "_ConfigSettings":
        """never reroute: keep following the trajectory given, however far off it drifts."""
        self._replan_disabled = True
        return self

    def _pid(self, translation_kp, rotation_kp=None) -> "_ConfigSettings":
        """Path-tracking PID: proportional gain for translation, then rotation."""
        if isinstance(translation_kp, PIDConstants):
            return self._set_gains(translation_kp, rotation_kp)
        return self._set_gains(PIDConstants(translation_kp), PIDConstants(rotation_kp))

    def _replanning(self, settings: ReplanSettings) -> "_ConfigSettings":
        self._replan_settings = settings
        return self

    def _set_gains(self, gains_or_translation, rotation: Optional[PIDConstants] = None) -> "_ConfigSettings":
        """set follower gains from a :class:`FollowerGains`, or a translation +
        rotation :class:`PIDConstants` pair."""
        for name in ("gains.translation", "gains.rotation",
                     "gains.translation_kp", "gains.rotation_kp"):
            self._live.clear(name)
        if rotation is not None:
            self._gains = FollowerGains(gains_or_translation, rotation)
        else:
            self._gains = gains_or_translation
        return self

    def _trajectories(self, constraints: TrajectoryConstraints) -> "_ConfigSettings":
        """Trajectories section: explicit constraints (alternative to deriving
        from hardware)."""
        return self._set_constraints(constraints)

    def _set_constraints(self, constraints: TrajectoryConstraints) -> "_ConfigSettings":
        self._constraints = constraints
        self._constraints_from_differential = False
        return self

    def _modules(self, module: "_ModuleSpec") -> "_ConfigSettings":
        """physical parameters of the swerve modules (one spec, all four); see
        :class:`~tempo.swerve_modules.SwerveModules`."""
        if module is None:
            raise ValueError("module must not be None")
        self._module = module
        self._drivetrain_type = "swerve"
        return self

    def _mass(self, mass_kg: float) -> "_ConfigSettings":
        """total robot mass in kilograms, bumpers and battery included."""
        mass_kg = float(mass_kg)
        if not math.isfinite(mass_kg) or mass_kg <= 0:
            raise ValueError(f"mass must be positive; got {mass_kg}")
        self._mass_kg = mass_kg
        return self

    def _differential(self, config: "_DifferentialSpec",
                     robot_mass_kg: float) -> "_ConfigSettings":
        """configure a differential/tank drivetrain: derive constraints from the
        two-side physics and record the drivetrain type + track width so
        ``Control.standard()`` and the tank-feasible trajectory read them
        from config (no need to pass the track width per follower)."""
        self._constraints = config.derive_constraints(robot_mass_kg)
        self._constraints_from_differential = True
        self._differential_config = config
        self._differential_mass_kg = robot_mass_kg
        self._derived_follower_latency_s = config.derive_feedforward_latency(robot_mass_kg)
        self._drivetrain_type = "differential"
        self._track_width_m = config.track_width_m
        return self

    def _set_footprint(self, footprint: RobotFootprint) -> "_ConfigSettings":
        """set the robot outline from a whole-robot :class:`RobotFootprint`."""
        self._footprint = footprint
        return self

    def _set_robot_radius_m(self, radius_m: float) -> "_ConfigSettings":
        self._robot_radius_m = radius_m
        return self

    def _set_module_offsets(self, offsets: Iterable[Offset]) -> "_ConfigSettings":
        self._module_offsets = list(offsets)
        return self

    def _tolerances(self, translation_m, rotation_rad) -> "_ConfigSettings":
        """Per-segment arrival tolerance. Defaults to 5 cm / 3 deg.

        Both are distances a leg must close to count as arrived, so both must be
        finite and positive. A NaN or negative tolerance makes the arrival
        comparison false forever and the leg holds until its own deadline.

        Either may be a callable, which makes it live: the next route Tempo
        builds uses a new value, and a value that is not finite and positive is
        ignored and the previous one kept.
        """
        self._translation_tolerance_m = _setting(
            self._live, "translation_tolerance", translation_m,
            _tolerance("translation_tolerance_m"))
        self._rotation_tolerance_rad = _setting(
            self._live, "rotation_tolerance", rotation_rad,
            _tolerance("rotation_tolerance_rad"))
        return self

    def _obstacle_margin(self, meters) -> "_ConfigSettings":
        """Preferred gap beyond the physical body. Default 0.10 m; zero disables it.

        The planner favors this gap within a small drive-time budget. A
        callable makes it live: the next route Tempo builds uses a new value.
        """
        self._obstacle_margin_m = _setting(self._live, "obstacle_margin", meters, _margin)
        return self

    def _max_angular_velocity(self, rad_per_sec: float) -> "_ConfigSettings":
        """Chassis max angular velocity (rad/s): the robot's rotation-rate ceiling.
        for holonomic drives the planner slew-limits the reference heading to it so a
        face-travel reversal at a sharp node, or an uncapped rotation keyframe, ramps
        instead of stepping. Omit it (or 0) and routes take full speed over the
        largest module offset."""
        self._max_angular_velocity_radps = rad_per_sec
        return self

    def _set_terrain(self, config: "TerrainConfigs") -> "_ConfigSettings":
        """set robot-side terrain-crossing speed caps (see
        :class:`TerrainConfigs`). Applied only inside terrain a segment opts
        into with ``Composer.cross(...)``; omit to cross every terrain at full
        speed."""
        if config is None:
            raise ValueError("terrain config must not be None")
        self._terrain = config
        return self

    def _follower_latency(self, latency_s: float) -> "_ConfigSettings":
        """sensor + actuation latency (s) the time-controlled follower leads its
        feedforward by, to cancel the residual along-track lag (~v·latency) and sit on
        the commanded position. Pass the robot's measured control latency; omit for none."""
        self._follower_latency_s = _setting(self._live, "lag", latency_s, _lag)
        self._follower_latency_explicit = True
        return self

    def _build(self, said: Optional[set] = None) -> _ResolvedConfig:
        """validate the parts and resolve the config from a copy of these
        settings. A config resolved from any callable is live: Tempo samples the
        callables at 5 Hz and installs a rebuilt config when one answers
        something new, and ``said`` holds the calibration warnings it printed."""
        # the config resolves from a copy, so a later change to these settings
        # or to a part handed to them leaves the config as built.
        settings = self._snapshot()
        if not settings._live:
            return settings._resolve()
        from . import _live_config
        said = set() if said is None else said
        answers = settings._live.answers()

        def rebuild(held: Dict[_Reader, Any]) -> _ResolvedConfig:
            return _with_answers(
                held, lambda: _live_config.saying_once(said, settings._resolve))

        def gains(held: Dict[_Reader, Any]) -> FollowerGains:
            return _with_answers(held, lambda: _read(settings._gains))

        built = rebuild(answers)
        _live_config.register(built, _live_config.Recipe(
            settings._live, rebuild, gains, answers, settings._motors_are_wpilib()))
        return built

    def _motors_are_wpilib(self) -> bool:
        """whether every motor a rebuild reads is a WPILib ``DCMotor``, so a
        helper thread can build the config without running a team's code."""
        motors: List[Any] = []
        if self._module_source is not None:
            motors.append(self._module_source._base_motor)
        if self._module is not None:
            motors.extend((self._module._base_motor, self._module.drive_motor))
        if self._differential_config is not None:
            motors.extend((self._differential_config.left.drive_motor,
                           self._differential_config.right.drive_motor))
        return all(motor is None or type(motor).__module__.startswith("wpimath.")
                   for motor in motors)

    def _snapshot(self) -> "_ConfigSettings":
        """a copy of every setting, the trajectory section included, sharing the callables."""
        import copy
        settings = copy.copy(self)
        settings._live = _LiveValues()
        settings._live.add_all(self._live)
        if self._trajectory_config is not None:
            trajectory = copy.copy(self._trajectory_config)
            trajectory._live = _LiveValues()
            trajectory._live.add_all(self._trajectory_config._live)
            settings._trajectory_config = trajectory
        if self._module_offsets is not None:
            settings._module_offsets = list(self._module_offsets)
        return settings

    def _resolve(self) -> _ResolvedConfig:
        return self._with_groups_read()._resolve_values()

    def _with_groups_read(self) -> "_ConfigSettings":
        """these settings with each group that holds callables read once."""
        if (self._module_source is None and self._replanning_source is None
                and self._terrain_source is None):
            return self
        import copy
        out = copy.copy(self)
        if self._module_source is not None:
            out._module = self._module_source._spec()
        if self._replanning_source is not None:
            out._replan_settings = self._replanning_source.settings()
            if self._replanning_source._named & ReplanningConfigs._NAMED_THRESHOLD:
                out._replan_threshold_m = out._replan_settings.tracking_error_threshold_m
        if self._terrain_source is not None:
            out._terrain = self._terrain_source._values()
        return out

    def _resolve_values(self) -> _ResolvedConfig:
        # every callable read once, so the values one config holds belong together.
        translation_tolerance = _read(self._translation_tolerance_m)
        rotation_tolerance = _read(self._rotation_tolerance_rad)
        gains = _read(self._gains)
        if gains is None:
            raise ValueError("gains must not be None")
        if not all(math.isfinite(term) for term in (
                gains.kp_xy, gains.ki_xy, gains.kd_xy,
                gains.kp_theta, gains.ki_theta, gains.kd_theta)):
            raise ValueError(f"follower gains must be finite; got {gains}")
        retain_physics = (self._module is not None and self._mass_kg is not None
                          and self._module_offsets is not None
                          and len(self._module_offsets) == 4)
        resolved = _ResolvedConfig(
            replan_settings=self._resolve_replanning(translation_tolerance),
            constraints=self._resolve_constraints(),
            gains=gains,
            robot_radius_m=self._resolve_radius(),
            preplan_ahead=self._preplan_ahead,
            background_planning=self._background_planning,
            warm_while_disabled=self._warm_while_disabled,
            obstacle_margin_m=_read(self._obstacle_margin_m),
            selected_game_pack=self._selected_game_pack,
            default_translation_tolerance_m=translation_tolerance,
            default_rotation_tolerance_rad=rotation_tolerance,
            drivetrain_type=self._drivetrain_type,
            track_width_m=self._track_width_m,
            footprint=self._resolve_footprint(),
            max_angular_velocity_radps=_read(self._max_angular_velocity_radps),
            max_angular_acceleration_radps2=_read(self._max_angular_acceleration_radps2),
            follower_latency_s=self._resolve_follower_latency(),
            follower_latency_estimated=(
                not self._follower_latency_explicit
                and (self._measured is None or math.isnan(self._measured.lag_s))),
            follower_latency_calibrated=(
                not self._follower_latency_explicit
                and self._measured is not None and not math.isnan(self._measured.lag_s)),
            terrain=self._terrain,
            module_config=self._module if retain_physics else None,
            robot_mass_kg=self._mass_kg if retain_physics else self._differential_mass_kg,
            module_offsets_m=(tuple(self._module_offsets) if retain_physics else None),
            differential_config=self._differential_config,
            mecanum=((self._mecanum or _ResolvedConfig.Mecanum())
                     if self._drivetrain_type == "mecanum" else None),
            measured_limits=self._measured,
        )
        return resolved

    def _resolve_constraints(self) -> TrajectoryConstraints:
        # the drivetrain-derived set first, so a trajectory section that names only a
        # speed ceiling can keep the acceleration and cornering limits that came out of
        # the hardware model.
        hardware: Optional[TrajectoryConstraints] = None
        if self._constraints is not None:
            hardware = (self._measured_over(self._constraints)
                        if self._constraints_from_differential else self._constraints)
        elif (self._module is not None and self._mass_kg is not None
                and self._module_offsets):
            hardware = self._measured_over(self._module.derive_constraints(
                self._mass_kg, len(self._module_offsets)))
        # turn limits alone give a route no speed, so they need a drive model to sit on
        section = self._trajectory_config
        if section is not None and (section._states_linear() or hardware is not None):
            return section._resolve_against(hardware)
        if hardware is not None:
            return hardware
        raise ValueError(
            "TempoConfig needs limits to plan with: with_limits, or with_module with"
            " with_mass and with_module_offsets, or with_tank")

    def _measured_over(self, derived: TrajectoryConstraints) -> TrajectoryConstraints:
        """``derived`` with the measured top speed and planning acceleration in
        place of the motor model's; a limit the team states still applies over
        them."""
        measured = self._measured
        if measured is None:
            return derived
        velocity = measured.max_velocity_mps
        acceleration = measured.planning_acceleration_mps2
        return replace(
            derived,
            max_velocity_mps=derived.max_velocity_mps if math.isnan(velocity) else velocity,
            max_acceleration_mps2=(derived.max_acceleration_mps2 if math.isnan(acceleration)
                                   else acceleration))

    # a stated with_lag(...) always wins, then a measured lag.
    # Otherwise, when the config came from a hardware model, derive a
    # conservative physics-seeded feedforward lead. Else 0.
    def _resolve_follower_latency(self) -> float:
        if self._follower_latency_explicit:
            return _read(self._follower_latency_s)
        if self._measured is not None and not math.isnan(self._measured.lag_s):
            return self._measured.lag_s
        if (self._module is not None and self._mass_kg is not None
                and self._module_offsets):
            return self._module.derive_feedforward_latency(
                self._mass_kg, len(self._module_offsets))
        if self._derived_follower_latency_s:
            return self._derived_follower_latency_s
        return self._follower_latency_s

    def _resolve_replanning(self, translation_tolerance_m: float) -> ReplanSettings:
        """resolve replanning, deriving the numbers the author left unset.

        the drift threshold scales with how precisely this robot must arrive and how big it is:
        3x the translation tolerance or 0.4x the robot radius, whichever is larger, times the
        :class:`Sensitivity` scale. The rate limit and the blend window come from the base
        settings. The replan mode names no threshold, so settings that differ from the defaults
        only in their mode still take the derived one. A distance stated with
        :meth:`ReplanningConfigs.drift` is kept exactly, whatever its value.
        """
        base = self._replan_settings
        if self._replan_disabled:
            return base.disabled()
        threshold = base.tracking_error_threshold_m
        if self._replan_threshold_m is not None:
            threshold = self._replan_threshold_m
        elif (self._replan_scale is not None
              or base.with_mode(ReplanMode.REJOIN_PATH) == ReplanSettings.defaults()):
            derived = max(3.0 * translation_tolerance_m, 0.4 * self._resolve_radius())
            threshold = derived * (self._replan_scale if self._replan_scale is not None else 1.0)
        return ReplanSettings(
            enabled=base.enabled,
            tracking_error_threshold_m=threshold,
            min_interval_s=base.min_interval_s,
            blend_duration_s=base.blend_duration_s,
            async_replan=base.async_replan or self._replan_async,
            mode=base.mode,
        )

    def _resolve_radius(self) -> float:
        if self._footprint is not None:
            return self._footprint.circumradius_m
        if self._robot_radius_m is not None:
            return self._robot_radius_m
        if self._module_offsets:
            return max(_offset_norm(o) for o in self._module_offsets) + 0.08
        raise ValueError(
            "TempoConfig needs the robot's outline: with_frame, with_footprint or"
            " with_module_offsets")

    def _resolve_footprint(self) -> RobotFootprint:
        if self._footprint is not None:
            return self._footprint
        if self._robot_radius_m is not None:
            return RobotFootprint.circle(self._robot_radius_m)
        if self._module_offsets:
            return RobotFootprint.circle(max(_offset_norm(o) for o in self._module_offsets) + 0.08)
        raise ValueError(
            "TempoConfig needs the robot's outline: with_frame, with_footprint or"
            " with_module_offsets")


# the read-only values a TempoConfig answers, resolved on first read.
_RESOLVED_READS = frozenset(f.name for f in fields(_ResolvedConfig)) | frozenset((
    "has_module_physics", "is_differential", "resolved_footprint", "is_holonomic"))


class TempoConfig:
    """the robot's config, one statement from ``TempoConfig()``::

        CONFIG = (TempoConfig()
            .with_module(SwerveModules.SDS.MK4i(
                SwerveModules.SdsMk4iGear.L3, DCMotor.krakenX60FOC(1), 60))
            .with_module_offsets((0.279, 0.279), (0.279, -0.279),
                                 (-0.279, 0.279), (-0.279, -0.279))
            .with_mass(54)
            .with_frame(0.66, 0.66)
            .with_bumpers(BumperConfigs().thickness(0.083)))

    Every call changes this object and returns it, so a call on its own line
    works, and the order of the calls never matters. A plain number is SI. A
    group handed to a ``with_`` call is copied, so changing it afterward does
    not change the config, and ``Tempo.configure(...)`` copies the config, so
    changing it afterward does nothing until the next configure.

    A bad value raises on its own call. A problem with the config as a whole,
    such as a missing drivetrain, raises when the config is configured or one
    of its values is read. Reading ``constraints``, ``replan_settings``,
    ``gains``, ``robot_radius_m`` and the other resolved values answers what
    the config resolves to now.
    """

    if TYPE_CHECKING:
        replan_settings: ReplanSettings
        constraints: TrajectoryConstraints
        gains: FollowerGains
        robot_radius_m: float
        preplan_ahead: int
        default_translation_tolerance_m: float
        default_rotation_tolerance_rad: float
        drivetrain_type: str
        track_width_m: float
        footprint: Optional[RobotFootprint]
        max_angular_velocity_radps: float
        follower_latency_s: float
        follower_latency_estimated: bool
        follower_latency_calibrated: bool
        terrain: TerrainConfigs
        robot_mass_kg: float
        module_offsets_m: Optional[tuple]
        max_angular_acceleration_radps2: float
        obstacle_margin_m: float
        selected_game_pack: object
        background_planning: Optional[bool]
        warm_while_disabled: bool
        measured_limits: Optional[MeasuredConfigs]
        is_holonomic: bool

    def __init__(self) -> None:
        self._module: Optional[ModuleConfigs] = None
        self._module_offsets: Optional[List[Offset]] = None
        self._tank: Optional[TankConfigs] = None
        self._mecanum: Optional[MecanumConfigs] = None
        self._mass_kg: Optional[float] = None
        self._frame: Optional[Tuple[float, float]] = None
        self._bumpers: Optional[BumperConfigs] = None
        self._footprint: Optional[RobotFootprint] = None
        self._gains: Any = None
        self._gain_sources = _LiveValues()
        self._tolerance: Optional[Tuple[Any, Any]] = None
        self._lag_s: Any = None
        self._limits: Optional[LimitsConfigs] = None
        self._measured: Optional[MeasuredConfigs] = None
        self._margin: Any = None
        self._planning: Optional[PlanningConfigs] = None
        self._replanning: Optional[ReplanningConfigs] = None
        self._terrain: Optional[TerrainConfigs] = None
        self._game_pack: Any = None
        self._resolved_values: Optional[_ResolvedConfig] = None
        # the calibration warnings this config has printed while live
        self._said: set = set()

    def __getattr__(self, name: str) -> Any:
        if name in _RESOLVED_READS:
            return getattr(self._resolved(), name)
        raise AttributeError(f"'TempoConfig' object has no attribute {name!r}")

    def _changed(self) -> "TempoConfig":
        self._resolved_values = None
        return self

    def with_module(self, module: ModuleConfigs) -> "TempoConfig":
        """the swerve module, from a preset in
        :class:`~tempo.swerve_modules.SwerveModules` or :class:`ModuleConfigs`.

        :param module: the module spec shared by all four modules

        :returns: this ``TempoConfig``, for chaining
        """
        if module is None:
            raise ValueError("module must not be None")
        if not isinstance(module, ModuleConfigs):
            raise TypeError(f"with_module takes a ModuleConfigs; got {type(module).__name__}")
        self._module = module._copy()
        return self._changed()

    def with_module_offsets(self, *offsets: Offset) -> "TempoConfig":
        """where each swerve module is relative to the robot center: FL, FR,
        BL, BR, as four positions or one list of them.

        :param offsets: module positions in the robot frame (+x forward, +y left), in meters, in the
            order FL, FR, BL, BR; each a ``Translation2d`` or an ``(x, y)`` pair

        :returns: this ``TempoConfig``, for chaining
        """
        if len(offsets) == 1 and isinstance(offsets[0], (list, tuple)) and not (
                len(offsets[0]) == 2
                and all(isinstance(v, (int, float)) for v in offsets[0])):
            offsets = tuple(offsets[0])
        if not offsets:
            raise ValueError("with_module_offsets needs at least one offset")
        self._module_offsets = [_frozen_offset(offset) for offset in offsets]
        return self._changed()

    def with_tank(self, tank: TankConfigs) -> "TempoConfig":
        """a tank drivetrain.

        :param tank: the two sides, top speed and track width

        :returns: this ``TempoConfig``, for chaining
        """
        if tank is None:
            raise ValueError("tank must not be None")
        if not isinstance(tank, TankConfigs):
            raise TypeError(f"with_tank takes a TankConfigs; got {type(tank).__name__}")
        self._tank = tank._copy()
        return self._changed()

    def with_mecanum(self, mecanum: MecanumConfigs) -> "TempoConfig":
        """a mecanum drivetrain.

        :param mecanum: the mecanum settings

        :returns: this ``TempoConfig``, for chaining
        """
        if mecanum is None:
            raise ValueError("mecanum must not be None")
        if not isinstance(mecanum, MecanumConfigs):
            raise TypeError(f"with_mecanum takes a MecanumConfigs; got {type(mecanum).__name__}")
        self._mecanum = mecanum._copy()
        return self._changed()

    def with_mass(self, mass: float) -> "TempoConfig":
        """total robot mass, bumpers and battery included.

        :param mass: total robot mass, in kilograms; finite and positive

        :returns: this ``TempoConfig``, for chaining
        """
        mass = float(mass)
        if not math.isfinite(mass) or mass <= 0:
            raise ValueError(f"mass must be positive; got {mass}")
        self._mass_kg = mass
        return self._changed()

    def with_frame(self, width: float, length: float) -> "TempoConfig":
        """the frame size, without bumpers.

        :param width: frame width left to right (Y), in meters; finite and positive
        :param length: frame length front to back (X), in meters; finite and positive

        :returns: this ``TempoConfig``, for chaining
        """
        try:
            width_m = float(width)
            length_m = float(length)
        except (TypeError, ValueError, OverflowError) as exc:
            raise ValueError(
                "[Tempo] frame width_m and length_m must be finite and positive") from exc
        if (not math.isfinite(width_m) or width_m <= 0
                or not math.isfinite(length_m) or length_m <= 0):
            raise ValueError("[Tempo] frame width_m and length_m must be finite and positive")
        self._frame = (width_m, length_m)
        return self._changed()

    def with_bumpers(self, bumpers: BumperConfigs) -> "TempoConfig":
        """the bumpers around the frame. Leave it out for none.

        :param bumpers: the bumpers

        :returns: this ``TempoConfig``, for chaining
        """
        if not isinstance(bumpers, BumperConfigs):
            raise ValueError("[Tempo] bumpers must be a BumperConfigs")
        self._bumpers = bumpers._copy()
        return self._changed()

    def with_footprint(self, outline: RobotFootprint) -> "TempoConfig":
        """a whole custom outline, bumpers included, in place of the frame and
        bumpers.

        :param outline: the whole-robot outline

        :returns: this ``TempoConfig``, for chaining
        """
        if not isinstance(outline, RobotFootprint):
            raise ValueError("[Tempo] footprint must be a RobotFootprint")
        self._footprint = outline
        return self._changed()

    def with_pid(self, translation, rotation) -> "TempoConfig":
        """the path-tracking gains: two :class:`PIDConstants`, two proportional
        gains, or a callable that returns a proportional gain, which makes that
        gain live. Tempo samples a callable at 5 Hz and a running route takes a
        new value at once, on the leg it is driving and every later one. For
        live kI and kD use :meth:`with_tunable_pid`.

        :param translation: the gains on translation error
        :param rotation: the gains on heading error

        :returns: this ``TempoConfig``, for chaining
        """
        if translation is None or rotation is None:
            raise ValueError("gains must not be None")
        sources = _LiveValues()
        pair = []
        for name, value in (("gains.translation_kp", translation),
                            ("gains.rotation_kp", rotation)):
            if callable(value):
                reader = _Reader(value, _kp_answer)
                sources.set(name, reader)
                pair.append(reader)
            else:
                pair.append(_pid_constants(value))
        if sources:
            self._gains = lambda: FollowerGains(_read(pair[0]), _read(pair[1]))
        else:
            gains = FollowerGains(_pid_constants(translation), _pid_constants(rotation))
            _require_finite_gains(gains)
            self._gains = gains
        self._gain_sources = sources
        return self._changed()

    def with_tunable_pid(self, translation, rotation) -> "TempoConfig":
        """the path-tracking PID gains, read live from two callables that each
        return :class:`PIDConstants`. Tempo samples them at 5 Hz and a running
        route takes a new value at once, on the leg it is driving and every
        later one.

        :param translation: returns the PID gains on translation error
        :param rotation: returns the PID gains on heading error

        :returns: this ``TempoConfig``, for chaining
        """
        if not callable(translation) or not callable(rotation):
            raise ValueError("with_tunable_pid takes two callables that return PIDConstants")
        sources = _LiveValues()
        pair = (_Reader(translation, _tunable_answer), _Reader(rotation, _tunable_answer))
        sources.set("gains.translation", pair[0])
        sources.set("gains.rotation", pair[1])
        self._gains = lambda: FollowerGains(pair[0](), pair[1]())
        self._gain_sources = sources
        return self._changed()

    def with_tolerance(self, translation, rotation) -> "TempoConfig":
        """how close counts as arrived where a leg sets none. Defaults to
        5 cm and 3 degrees.

        Both are distances a leg must close to count as arrived, so both must be
        finite and positive. A NaN or negative tolerance makes the arrival
        comparison false forever and the leg holds until its own deadline. A
        derived replan threshold follows the translation tolerance.

        Either may be a callable, which makes it live: the next route Tempo
        builds uses a new value, and a value that is not finite and positive is
        ignored and the previous one kept.

        :param translation: distance from a waypoint that counts as arrived, in meters, or a
            callable that returns it
        :param rotation: heading error that counts as arrived, in radians, or a callable that
            returns it

        :returns: this ``TempoConfig``, for chaining
        """
        checked = _LiveValues()
        _setting(checked, "translation_tolerance", translation,
                 _tolerance("translation_tolerance_m"))
        _setting(checked, "rotation_tolerance", rotation,
                 _tolerance("rotation_tolerance_rad"))
        self._tolerance = (translation, rotation)
        return self._changed()

    def with_lag(self, seconds: _Tunable) -> "TempoConfig":
        """sensor + actuation latency the follower leads its feedforward by.
        Omit to use the physics-seeded lead derived from the module and mass,
        which a route replaces with the lag it measures on the drivetrain once
        that reads more than half a loop longer. Standard control also
        anticipates the planned rotation during this delay when converting
        field-relative commands to the robot frame.

        The same delay sets where a route brakes for a stop: the follower counts
        the motion its recent commands still owe as in flight. A route also
        measures how far the drivetrain trails its commands while they ramp, and
        once that lag is longer than this latency by more than half a loop it
        brakes for stops by the measured lag; the feedforward keeps leading by
        this latency. The physics-seeded lead is at most 50 ms; measure the delay
        on the robot.

        Zero means no lead; a negative latency would lag the feedforward instead
        of leading it, and a non-finite one reaches the follower as a non-finite
        command. A callable makes it live: the next route Tempo builds uses a
        new value.

        :param seconds: the feedforward lead, in seconds, or a callable that returns it; finite
            and not negative, zero for none

        :returns: this ``TempoConfig``, for chaining
        """
        stated = _setting(_LiveValues(), "lag", seconds, _lag)
        self._lag_s = seconds if callable(seconds) else stated
        return self._changed()

    def with_limits(self, limits: LimitsConfigs) -> "TempoConfig":
        """the speed and acceleration caps.

        :param limits: the caps

        :returns: this ``TempoConfig``, for chaining
        """
        if not isinstance(limits, LimitsConfigs):
            raise TypeError("with_limits takes a LimitsConfigs")
        self._limits = limits._copy()
        return self._changed()

    def with_measured(self, measured: MeasuredConfigs) -> "TempoConfig":
        """the limits a calibration measured.

        :param measured: the measured limits

        :returns: this ``TempoConfig``, for chaining
        """
        if not isinstance(measured, MeasuredConfigs):
            raise TypeError("with_measured takes a MeasuredConfigs")
        measured._require_acceleration_from_rest()
        self._measured = measured._copy()
        return self._changed()

    def with_obstacle_margin(self, meters) -> "TempoConfig":
        """a preferred gap beyond the physical body. Default 0.10 m; zero
        disables it.

        The planner favors this gap within a small drive-time budget. A
        callable makes it live: the next route Tempo builds uses a new value.

        :param meters: preferred gap beyond the body, in meters, or a callable that returns it;
            finite and not negative

        :returns: this ``TempoConfig``, for chaining
        """
        _setting(_LiveValues(), "obstacle_margin", meters, _margin)
        self._margin = meters
        return self._changed()

    def with_planning(self, planning: PlanningConfigs) -> "TempoConfig":
        """when and where Tempo plans.

        :param planning: the planning settings

        :returns: this ``TempoConfig``, for chaining
        """
        if not isinstance(planning, PlanningConfigs):
            raise TypeError("with_planning takes a PlanningConfigs")
        self._planning = planning._copy()
        return self._changed()

    def with_replanning(self, replanning: ReplanningConfigs) -> "TempoConfig":
        """when and how Tempo replans.

        :param replanning: the replanning settings

        :returns: this ``TempoConfig``, for chaining
        """
        if not isinstance(replanning, ReplanningConfigs):
            raise TypeError("with_replanning takes a ReplanningConfigs")
        self._replanning = replanning._copy()
        return self._changed()

    def with_terrain(self, terrain: TerrainConfigs) -> "TempoConfig":
        """speed caps over terrain.

        :param terrain: the caps

        :returns: this ``TempoConfig``, for chaining
        """
        if not isinstance(terrain, TerrainConfigs):
            raise TypeError("with_terrain takes a TerrainConfigs")
        self._terrain = terrain._copy()
        return self._changed()

    def with_game_pack(self, pack) -> "TempoConfig":
        """a shipped game pack or one loaded with ``GamePack.load(...)``. A
        shipped pack loads when the config is installed, and Tempo owns a
        loaded pack once the config is installed. With no pack, Tempo uses
        ``deploy/tempo/game.toml``, then the pack bundled for the season.

        :param pack: a ``GamePacks`` member or a ``GamePack``

        :returns: this ``TempoConfig``, for chaining
        """
        from .game_pack import GamePack
        from .game_packs import GamePacks
        if not isinstance(pack, (GamePack, GamePacks)):
            raise ValueError("[Tempo] game pack must be a GamePack or GamePacks member")
        self._game_pack = pack
        return self._changed()

    def _settings(self) -> "_ConfigSettings":
        """this config's settings, each group copied, with the whole-config
        checks that need no resolving."""
        given = [call for call, part in (("with_module", self._module),
                                         ("with_tank", self._tank),
                                         ("with_mecanum", self._mecanum)) if part is not None]
        if not given:
            raise ValueError("TempoConfig needs one drivetrain: with_module, with_tank or"
                             " with_mecanum")
        if len(given) > 1:
            raise ValueError(f"TempoConfig takes one drivetrain; got {given[0]} and {given[1]}")
        settings = _ConfigSettings()
        tank = None
        if self._module_offsets is not None:
            settings._set_module_offsets(self._module_offsets)
        if self._module is not None:
            if self._module._live:
                settings._drivetrain_type = "swerve"
                settings._module_source = self._module
                settings._live.add_all(self._module._live)
            else:
                settings._modules(self._module._spec())
            settings._mass_kg = self._mass_kg
        elif self._tank is not None:
            if self._mass_kg is None:
                raise ValueError("TempoConfig needs with_mass beside with_tank")
            tank = self._tank._spec()
        else:
            settings._drivetrain_type = "mecanum"
            settings._mecanum = self._mecanum._resolve()
        if self._footprint is not None:
            if self._frame is not None or self._bumpers is not None:
                raise ValueError(
                    "TempoConfig takes with_footprint or with_frame with with_bumpers, not both")
            settings._footprint = self._footprint
        elif self._frame is not None:
            settings._footprint = RobotFootprint._framed(*self._frame, self._bumpers)
        elif self._bumpers is not None:
            raise ValueError("TempoConfig needs with_frame beside with_bumpers")
        if self._limits is not None:
            section = self._limits._copy()
            section._place_angular(settings, self._module is not None)
            settings._live.add_all(section._live)
            if section._states_limits():
                settings._trajectory_config = section
        if self._gains is not None:
            settings._gains = self._gains
            settings._live.add_all(self._gain_sources)
        if self._tolerance is not None:
            settings._tolerances(*self._tolerance)
        if self._lag_s is not None:
            settings._follower_latency(self._lag_s)
        if self._measured is not None and not self._measured.is_empty():
            settings._measured = self._measured._copy()
        if self._margin is not None:
            settings._obstacle_margin(self._margin)
        if self._planning is not None:
            settings._background_planning = self._planning._background
            settings._warm_while_disabled = self._planning._warm
            settings._preplan_ahead = self._planning._preplan_ahead
        if self._replanning is not None:
            settings._replan_scale = self._replanning._scale
            if self._replanning._live:
                settings._replanning_source = self._replanning
                settings._live.add_all(self._replanning._live)
            else:
                settings._replan_settings = self._replanning.settings()
                if self._replanning._named & ReplanningConfigs._NAMED_THRESHOLD:
                    settings._replan_threshold_m = (
                        self._replanning.settings().tracking_error_threshold_m)
        if self._terrain is not None:
            sources = self._terrain._sources()
            if sources:
                settings._terrain_source = self._terrain
                for name, source in sources.items():
                    settings._live.set(name, source)
            else:
                settings._terrain = self._terrain._copy()
        settings._selected_game_pack = self._game_pack
        if tank is not None:
            # last, once the settings know whether they are live: a live config
            # resolves on every read and prints each calibration warning once
            if settings._live:
                from . import _live_config
                _live_config.saying_once(
                    self._said, lambda: settings._differential(tank, self._mass_kg))
            else:
                settings._differential(tank, self._mass_kg)
        return settings

    def _resolved(self) -> _ResolvedConfig:
        """the values this config resolves to. A config with no callables is
        resolved once per change; a live one reads its callables each time."""
        held = self._resolved_values
        if held is not None:
            return held
        settings = self._settings()
        built = settings._build(self._said)
        if not settings._live:
            self._resolved_values = built
        return built


def _pid_constants(value: Any) -> PIDConstants:
    return value if isinstance(value, PIDConstants) else PIDConstants(float(value))


def _finite_constants(constants: PIDConstants) -> PIDConstants:
    if not all(math.isfinite(term) for term in (constants.kp, constants.ki, constants.kd)):
        raise ValueError(f"follower gains must be finite; got {constants}")
    return constants


def _kp_answer(answer: Any) -> PIDConstants:
    """the gains of a ``with_pid`` callable's answer, a proportional gain."""
    if isinstance(answer, PIDConstants):
        raise ValueError("with_pid takes a callable that returns a kP; with_tunable_pid takes"
                         " one that returns PIDConstants")
    return _finite_constants(PIDConstants(float(answer)))


def _tunable_answer(answer: Any) -> PIDConstants:
    """the gains of a ``with_tunable_pid`` callable's answer, ``PIDConstants``."""
    if not isinstance(answer, PIDConstants):
        raise ValueError("with_tunable_pid takes two callables that return PIDConstants")
    return _finite_constants(answer)


def _require_finite_gains(gains: FollowerGains) -> None:
    if not all(math.isfinite(term) for term in (
            gains.kp_xy, gains.ki_xy, gains.kd_xy,
            gains.kp_theta, gains.ki_theta, gains.kd_theta)):
        raise ValueError(f"follower gains must be finite; got {gains}")
