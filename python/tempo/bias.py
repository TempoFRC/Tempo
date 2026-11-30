"""Curve shape at one waypoint (:class:`Bias`)."""

from __future__ import annotations

import math
from typing import Any, Tuple

from . import _core_math

REACH_ERROR = "Bias reach must be a positive, finite distance."
DIRECTION_ERROR = "Bias direction must be a finite angle."


def _direction_rad(direction: Any) -> float:
    if direction is None:
        raise ValueError(DIRECTION_ERROR)
    if hasattr(direction, "radians"):
        return float(direction.radians())
    if isinstance(direction, bool):
        raise TypeError("Bias direction must be radians or a Rotation2d; got a bool")
    return float(direction)


def _reach_m(reach: Any) -> float:
    if reach is None or isinstance(reach, bool):
        raise ValueError(REACH_ERROR)
    return float(reach)


class Bias:
    """A curve shape at one waypoint: the path passes through the waypoint heading
    in ``direction``, and ``reach`` is how far the curve's control point sits
    from the waypoint on each side, as a control point does in a Bezier path. A
    longer reach holds the direction longer and swings wider before the curve
    bends toward its neighbors. The waypoint itself never moves.

    One reach applies on both sides: the leg arriving at the waypoint ends along
    the direction and the leg leaving it starts along it. A bias on a route's
    last waypoint is the direction the robot arrives from. A bias on the start
    pose, given to ``Composer.start_at(pose, bias)``, is the direction the first
    leg leaves the start in when the robot starts from rest. The direction is in
    the field frame the route is authored in, and mirrors with the route for the
    other alliance. A ``CurveStyle.STRAIGHT`` leg runs along its chord and takes
    no bias, so a bias beside one shapes only the curved leg on its other side,
    and only where the robot stops at the waypoint; driving through it, that leg
    meets the straight one along its chord.

    If the biased curve would collide, the core cuts the reach by 30%, up to
    eight times, then tries it clamped to the neighboring route point, and keeps
    the first shorter bias that clears, printing a warning that it was shortened. Only when none clears is the leg planned around the
    obstacle without the bias, with a warning that it was dropped. A
    differential drive takes a waypoint bias the same way; its start bias must
    point along the start heading or straight back from it.

    ``Composer.start_at(start).to(5.0, 3.0, Bias.toward(Angles.deg(30), 0.8))``
    """

    __slots__ = ("_direction_rad", "_reach_m")

    def __init__(self, direction_rad: float, reach_m: float) -> None:
        """a bias from a direction in radians and a reach in meters; :meth:`toward`
        takes other units.

        :param direction_rad: the direction the path passes through the waypoint, in
            radians, in the authored field frame
        :param reach_m: how far the control point sits from the waypoint on each side,
            in meters; positive
        """
        if not math.isfinite(direction_rad):
            raise ValueError(DIRECTION_ERROR)
        if not math.isfinite(reach_m) or reach_m <= 0.0:
            raise ValueError(REACH_ERROR)
        self._direction_rad = direction_rad
        self._reach_m = reach_m

    @staticmethod
    def toward(direction: Any, reach: Any) -> "Bias":
        """A bias along ``direction`` (radians, ``Angles.deg(...)`` or a WPILib
        ``Rotation2d``), with a reach of ``reach`` meters (or
        ``Distances.inches(...)``).

        :param direction: the direction the path passes through the waypoint, in radians
            or a wpimath ``Rotation2d``, in the authored field frame
        :param reach: how far the control point sits from the waypoint on each side, in
            meters; positive

        :returns: the bias
        """
        return Bias(_direction_rad(direction), _reach_m(reach))

    @property
    def direction_rad(self) -> float:
        """The direction, radians in the authored field frame."""
        return self._direction_rad

    @property
    def reach_m(self) -> float:
        """How far the control point sits from the waypoint on each side, meters."""
        return self._reach_m

    def vector(self) -> Tuple[float, float]:
        """The field-frame vector ``(reach*cos(direction), reach*sin(direction))``.
        The correctly rounded sine and cosine keep it bit-identical to the Java and
        C++ bindings.

        :returns: the vector, in meters
        """
        return (self._reach_m * _core_math.cos(self._direction_rad),
                self._reach_m * _core_math.sin(self._direction_rad))

    def __eq__(self, other: object) -> bool:
        return (isinstance(other, Bias)
                and self._direction_rad == other._direction_rad
                and self._reach_m == other._reach_m)

    def __hash__(self) -> int:
        return hash((self._direction_rad, self._reach_m))

    def __repr__(self) -> str:
        return f"Bias.toward({self._direction_rad} rad, {self._reach_m} m)"
