"""
Aim: one reactive rotation target on a leg, the internal carrier behind
``Composer.aim_target(...)`` and the host :class:`~tempo.aim_evaluator.AimEvaluator`.

An aim names where the robot points (a fixed heading, a field point, a pose's
translation, or a live supplier), when it arms (a fraction of the distance
along the leg, or a :class:`~tempo.condition.Condition`), optionally where its
window ends (``until_fraction``), and an optional turn-rate cap.

A ``HEADING`` aim with no condition is static: it bakes into the segment's
deterministic heading profile without per-tick aim evaluation. Other aims are
resolved each tick against the live robot pose.

``SUPPLIED`` is one zero-argument callable whose value each tick is either a
point (a wpimath ``Translation2d`` or ``Pose2d``, or an ``(x, y)`` pair) or a
heading (float radians, a wpimath ``Rotation2d``); ``None`` means no value that
tick. A Python callable cannot be classified before it runs, so the host
resolves it by the type of what it returns.

Immutable; every modifier returns a new ``Aim``.
"""

from __future__ import annotations

import enum
import math
from typing import Any, Callable, Optional, Tuple, Union

from ._mirroring import Mirroring
from ._geometry import _Point, _Pose, point_xy
from . import _core_math


class Aim:

    class Kind(enum.Enum):
        HEADING = "HEADING"                    # a fixed field-frame angle
        SUPPLIED_HEADING = "SUPPLIED_HEADING"  # a dynamically-supplied angle
        TOWARD_POINT = "TOWARD_POINT"          # point at a fixed field point
        TOWARD_POSE = "TOWARD_POSE"            # point at a fixed pose's translation
        TOWARD_SUPPLIER = "TOWARD_SUPPLIER"    # point at a dynamically-supplied point
        SUPPLIED = "SUPPLIED"                  # a supplied point or heading

    __slots__ = (
        "_kind", "_angle_rad", "_angle_supplier", "_point", "_pose",
        "_point_supplier", "_supplier", "_at_fraction", "_until_fraction",
        "_condition", "_turn_rate_rad_s",
    )

    def __init__(
        self,
        kind: "Aim.Kind",
        angle_rad: Optional[float] = None,
        angle_supplier: Optional[Callable[[], Optional[float]]] = None,
        point: Optional[_Point] = None,
        pose: Optional[_Pose] = None,
        point_supplier: Optional[Callable[[], Optional[_Point]]] = None,
        supplier: Optional[Callable[[], Any]] = None,
        at_fraction: Optional[float] = None,
        until_fraction: Optional[float] = None,
        condition=None,
        turn_rate_rad_s: Optional[float] = None,
    ) -> None:
        self._kind = kind
        self._angle_rad = angle_rad
        self._angle_supplier = angle_supplier
        self._point = point
        self._pose = pose
        self._point_supplier = point_supplier
        self._supplier = supplier
        # Activation: at most one of these is set. Both None = whole segment.
        self._at_fraction = at_fraction
        # the window end, only with at_fraction; None = to the end of the leg.
        self._until_fraction = until_fraction
        self._condition = condition
        self._turn_rate_rad_s = turn_rate_rad_s

    # targets

    @staticmethod
    def heading(angle: Union[float, Callable[[], Optional[float]]]) -> "Aim":
        """a fixed field-frame heading in radians, or a zero-arg callable
        supplying one fresh each tick."""
        if angle is None:
            raise ValueError("angle must not be None")
        if callable(angle):
            return Aim(Aim.Kind.SUPPLIED_HEADING, angle_supplier=angle)
        return Aim(Aim.Kind.HEADING, angle_rad=float(angle))

    @staticmethod
    def toward(
        target: Union[_Point, _Pose, Callable[[], Optional[_Point]]]
    ) -> "Aim":
        """Point at a fixed field point, a fixed pose's translation, or a point
        supplied fresh each tick."""
        if isinstance(target, _Pose):
            return Aim(Aim.Kind.TOWARD_POSE, pose=target)
        if isinstance(target, _Point):
            return Aim(Aim.Kind.TOWARD_POINT, point=target)
        if callable(target):
            return Aim(Aim.Kind.TOWARD_SUPPLIER, point_supplier=target)
        raise TypeError(
            f"Aim.toward expects a point, a pose, or a callable; got {type(target)}"
        )

    @staticmethod
    def supplied(supplier: Callable[[], Any]) -> "Aim":
        """a live target read each tick: a point to face, or a heading."""
        if not callable(supplier):
            raise TypeError(f"Aim.supplied expects a callable; got {type(supplier)}")
        return Aim(Aim.Kind.SUPPLIED, supplier=supplier)

    # modifiers

    def _with(self, **overrides) -> "Aim":
        base = dict(
            kind=self._kind,
            angle_rad=self._angle_rad,
            angle_supplier=self._angle_supplier,
            point=self._point,
            pose=self._pose,
            point_supplier=self._point_supplier,
            supplier=self._supplier,
            at_fraction=self._at_fraction,
            until_fraction=self._until_fraction,
            condition=self._condition,
            turn_rate_rad_s=self._turn_rate_rad_s,
        )
        base.update(overrides)
        return Aim(**base)

    def from_(self, fraction: float) -> "Aim":
        """Arm at this fraction of the distance along the leg's planned path (0
        leaving the previous waypoint, 1 arriving). A fixed heading becomes a
        keyframe there. Clears any condition set by :meth:`when`."""
        fraction = float(fraction)
        if not math.isfinite(fraction) or not 0.0 <= fraction <= 1.0:
            raise ValueError(f"fraction must be in [0, 1]; got {fraction}")
        return self._with(at_fraction=fraction, condition=None)

    def until(self, fraction: float) -> "Aim":
        """End this aim's window at this fraction of the distance along the leg.
        Needs :meth:`from_` first; the end must come after the start."""
        fraction = float(fraction)
        if self._at_fraction is None:
            raise ValueError("a window end needs a start fraction")
        if not math.isfinite(fraction) or not self._at_fraction < fraction <= 1.0:
            raise ValueError(
                f"window end must be after {self._at_fraction} and at most 1; got {fraction}")
        return self._with(until_fraction=fraction)

    def when(self, condition) -> "Aim":
        """arm this aim on ``condition``. A state condition (``inside``,
        ``when``) steers only while it holds and arms again when it holds
        again; an edge condition (``entered``, ``exited``, ``passed``) arms at
        the event and stays armed for the segment."""
        if condition is None:
            raise ValueError("condition must not be None")
        return self._with(at_fraction=None, until_fraction=None, condition=condition)

    def turning_at(self, rate_rad_s: float) -> "Aim":
        """Cap the heading reference's angular speed. A static keyframe can be
        reached late when the cap prevents reaching its angle at the requested
        fraction. A reactive aim takes its resolved heading on first activation;
        the cap applies to subsequent reference changes while that aim is active.
        """
        rate = float(rate_rad_s)
        if not math.isfinite(rate) or rate <= 0.0:
            raise ValueError(f"turn rate must be positive; got {rate}")
        return self._with(turn_rate_rad_s=rate)

    # queries

    @property
    def kind(self) -> "Aim.Kind":
        return self._kind

    @property
    def is_static(self) -> bool:
        """True when this is a fixed angle not gated on a ``Condition``, the
        only case that bakes into the deterministic heading profile."""
        return self._kind is Aim.Kind.HEADING and self._condition is None

    @property
    def heading_rad(self) -> float:
        """the fixed heading in radians. Raises unless this is a ``HEADING`` aim."""
        if self._angle_rad is None:
            raise ValueError("heading_rad is only valid for a fixed-heading Aim")
        return self._angle_rad

    @property
    def point(self) -> Optional[_Point]:
        return self._point

    @property
    def pose(self) -> Optional[_Pose]:
        return self._pose

    @property
    def supplier(self) -> Optional[Callable[[], Any]]:
        """the live supplier of a ``SUPPLIED`` aim, or ``None``."""
        return self._supplier

    @property
    def at_fraction(self) -> Optional[float]:
        """The keyframe or activation fraction set by :meth:`from_`, or ``None``."""
        return self._at_fraction

    @property
    def until_fraction(self) -> Optional[float]:
        """the window end set by :meth:`until`, or ``None`` for the end of the leg."""
        return self._until_fraction

    @property
    def condition(self):
        """the arming condition set by :meth:`when`, or ``None``."""
        return self._condition

    @property
    def turn_rate_rad_s(self) -> Optional[float]:
        """the slew cap set by :meth:`turning_at`, or ``None``."""
        return self._turn_rate_rad_s

    # resolution

    def resolve_heading_rad(self, robot_pose: _Pose) -> Optional[float]:
        """the commanded field-frame heading (radians) this aim implies for
        ``robot_pose``, resolved *this tick*. ``None`` only when a supplier
        yields no value, which tells the caller to fall back to the baked
        profile."""
        k = self._kind
        if k is Aim.Kind.HEADING:
            return self._angle_rad
        if k is Aim.Kind.SUPPLIED_HEADING:
            r = self._angle_supplier()
            return None if r is None else float(r)
        if k is Aim.Kind.TOWARD_POINT:
            return _aim_at(self._point.x_m, self._point.y_m, robot_pose)
        if k is Aim.Kind.TOWARD_POSE:
            return _aim_at(self._pose.x_m, self._pose.y_m, robot_pose)
        if k is Aim.Kind.TOWARD_SUPPLIER:
            p = self._point_supplier()
            return None if p is None else _aim_at(p.x_m, p.y_m, robot_pose)
        if k is Aim.Kind.SUPPLIED:
            heading, point = supplied_value(self._supplier())
            if heading is not None:
                return heading
            if point is not None:
                return _aim_at(point[0], point[1], robot_pose)
        return None

    def baked_heading_rad(self, from_point: _Point) -> Optional[float]:
        """the heading a fixed target implies when standing at ``from_point``,
        how a ``toward(...)`` aim bakes for a drive whose end position is known
        ahead of time. ``None`` for supplier-backed aims."""
        k = self._kind
        if k is Aim.Kind.HEADING:
            return self._angle_rad
        if k is Aim.Kind.TOWARD_POINT:
            return _core_math.atan2(
                self._point.y_m - from_point.y_m, self._point.x_m - from_point.x_m
            )
        if k is Aim.Kind.TOWARD_POSE:
            return _core_math.atan2(
                self._pose.y_m - from_point.y_m, self._pose.x_m - from_point.x_m
            )
        return None

    def armed_by_default(self) -> "Aim":
        """this aim armed from the start of the segment when it carries no
        activation of its own."""
        if self._at_fraction is None and self._condition is None:
            return self.from_(0.0)
        return self

    # mirroring

    def flipped(self, center: Optional[_Point], symmetry: int = 0) -> "Aim":
        """Alliance-mirror about ``center``. Fixed angles and fixed points/poses
        flip; supplier-backed aims pass through unchanged, since their values
        are resolved live and already carry whatever alliance the supplier
        applied."""
        k = self._kind
        if k is Aim.Kind.HEADING:
            return self._with(angle_rad=Mirroring.flip_heading(self._angle_rad, symmetry))
        if k is Aim.Kind.TOWARD_POINT:
            return self._with(point=Mirroring.flip_point(self._point, center, symmetry))
        if k is Aim.Kind.TOWARD_POSE:
            return self._with(pose=Mirroring.flip_pose(self._pose, center, symmetry))
        return self

    def __repr__(self) -> str:
        parts = [f"Aim.{self._kind.name}"]
        if self._at_fraction is not None:
            parts.append(f".from_({self._at_fraction})")
        if self._until_fraction is not None:
            parts.append(f".until({self._until_fraction})")
        if self._condition is not None:
            parts.append(f".when({self._condition.kind.name})")
        if self._turn_rate_rad_s is not None:
            parts.append(f".turning_at({self._turn_rate_rad_s} rad/s)")
        return "".join(parts)


def supplied_value(value: Any) -> Tuple[Optional[float], Optional[Tuple[float, float]]]:
    """``(heading, point)`` read from one value a ``SUPPLIED`` aim's callable
    returned: a number or anything with ``radians()`` is a heading; a wpimath
    ``Translation2d`` or ``Pose2d`` is a point (its translation). ``(None, None)`` for ``None``, and for a non-finite value.
    """
    if value is None:
        return None, None
    if isinstance(value, (_Point, _Pose)):
        x, y = value.x_m, value.y_m
    elif isinstance(value, (int, float)) and not isinstance(value, bool):
        h = float(value)
        return (h, None) if math.isfinite(h) else (None, None)
    elif (xy := point_xy(value)) is not None:
        x, y = xy
    elif hasattr(value, "radians"):
        h = float(value.radians())
        return (h, None) if math.isfinite(h) else (None, None)
    else:
        raise unusable_supplied_value(value)
    if not (math.isfinite(x) and math.isfinite(y)):
        return None, None
    return None, (x, y)


def unusable_supplied_value(value: Any) -> TypeError:
    """the error for a value an aim target's callable returned that is neither
    a point, a heading nor ``None``. Raised inside the tick, it ends the run as
    any robot-code callback that raises does."""
    shown = repr(value)
    if len(shown) > 60:
        shown = shown[:57] + "..."
    return TypeError(
        f"[Tempo] an aim target's callable returned {type(value).__name__} {shown};"
        " it must return a point to face (Translation2d, Pose2d), a"
        " heading (a float in radians, Rotation2d), or None for no value this tick")


def _aim_at(tx: float, ty: float, robot_pose: _Pose) -> float:
    return _core_math.atan2(ty - robot_pose.y_m, tx - robot_pose.x_m)
