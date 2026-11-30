"""a leg's target chosen as its run starts: robot code's callable, read once on
the robot loop as the route's command starts, after which the leg drives to that
value as to any fixed target. Its value is in the field frame the robot drives
in, so it is never mirrored; a pose also names the heading the leg arrives at, a
point names none."""

from __future__ import annotations

import math
from typing import Any, Callable, Optional, Tuple

#: tests/fixtures/api/pointToPoint.json, messages.supplierMissing
SUPPLIER_MISSING = "[Tempo] a target supplier is required; got none"


class _NoTarget(Exception):
    """the supplier answered no target."""


def _empty(waypoint: int) -> str:
    # tests/fixtures/api/pointToPoint.json, messages.supplierEmpty
    return (f"[Tempo] the target supplier of waypoint {waypoint} answered no target as its"
            " route started; the drive fails")


def _value(answer: Any) -> Tuple[float, float, float]:
    """(x, y, heading) from what a supplier answered: a wpimath pose, a
    point or translation, or an (x, y) pair; NaN heading for a point."""
    from .composer import _heading_of, _xy_of
    from ._geometry import _Point, _Pose

    nan = math.nan
    if answer is None:
        raise _NoTarget()
    if isinstance(answer, _Pose):
        return answer.x_m, answer.y_m, answer.heading_rad
    if isinstance(answer, _Point):
        return answer.x_m, answer.y_m, nan
    xy = _xy_of(answer)
    if xy is not None:
        heading = _heading_of(answer)
        return xy[0], xy[1], nan if heading is None else heading
    if isinstance(answer, (tuple, list)) and len(answer) == 2:
        return float(answer[0]), float(answer[1]), nan
    raise TypeError(
        "a target supplier answers a pose or a point; got"
        f" {type(answer).__name__}")


class TargetSupplier:
    """one supplied target: a callable answering a pose or a point."""

    __slots__ = ("_target",)

    def __init__(self, target: Callable[[], Any]) -> None:
        self._target = target

    def read(self, waypoint: int) -> Tuple[Optional[Tuple[float, float, float]], Optional[str]]:
        """read the supplier once: ``((x, y, heading), None)`` in meters and
        radians, NaN for a point's heading, or ``(None, line)`` with the
        console line saying why the drive to waypoint ``waypoint`` (counting
        from 1) fails: the supplier answered no target, or raised. Never
        raises what the supplier raised."""
        try:
            x, y, heading = _value(self._target())
        except _NoTarget:
            return None, _empty(waypoint)
        except Exception as error:  # noqa: BLE001 - robot code's failure is the drive's
            # tests/fixtures/api/pointToPoint.json, messages.supplierThrew
            return None, (f"[Tempo] the target supplier of waypoint {waypoint} threw as its"
                          f" route started ({error!r}); the drive fails")
        if not (math.isfinite(x) and math.isfinite(y)):
            return None, _empty(waypoint)
        return (x, y, heading), None

    def source(self) -> Callable[[], Any]:
        """the callable this target reads, for an auto's content fingerprint."""
        return self._target
