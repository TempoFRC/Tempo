"""Field dimensions, zone membership, and alliance mirroring from the game pack
loaded by ``Tempo.configure``."""

from __future__ import annotations

from ._mirroring import Mirroring
from typing import TYPE_CHECKING, Any

from ._geometry import _Pose, as_point, as_pose, out_point, out_pose

if TYPE_CHECKING:
    from wpimath.geometry import Translation2d  # type: ignore[import]


class Field:
    """static entry points; never instantiated."""

    def __init__(self) -> None:
        raise TypeError("Field is a static entry point")

    @staticmethod
    def _pack():
        from .tempo_facade import Tempo

        return Tempo.pack()

    @staticmethod
    def length() -> float:
        """field length, from the loaded game pack.

        :returns: the field length, in meters
        """
        return Field._pack().field_length_m()

    @staticmethod
    def width() -> float:
        """field width, from the loaded game pack.

        :returns: the field width, in meters
        """
        return Field._pack().field_width_m()

    @staticmethod
    def center() -> "Translation2d":
        """the mirroring center of the field.

        :returns: the pack's mirroring center, in meters
        """
        return Field._pack().field_center()

    @staticmethod
    def contains(zone_id: str, point: "Translation2d") -> bool:
        """whether ``point`` (a wpimath ``Translation2d`` or an ``(x, y)``
        pair) is inside the named zone.

        :param zone_id: the zone's id in the game pack
        :param point: the point to test, in meters, in the field frame

        :returns: True when the point is inside the zone
        """
        return Field._pack().point_in_zone(point, zone_id)

    @staticmethod
    def mirror(value: Any) -> Any:
        """``value`` mirrored to the other alliance, about the pack's mirroring
        center: a wpimath ``Pose2d`` (or ``(x, y, heading_rad)``) comes back a
        ``Pose2d``, a ``Translation2d`` (or ``(x, y)``) a ``Translation2d``.

        :param value: the pose or point to mirror, in meters and radians

        :returns: the mirrored pose or point
        """
        pack = Field._pack()
        center = pack._center()
        if _is_pose(value):
            return out_pose(Mirroring.flip_pose(as_pose(value), center, pack.symmetry_code()))
        return out_point(Mirroring.flip_point(as_point(value), center, pack.symmetry_code()))


def _is_pose(value: Any) -> bool:
    if isinstance(value, _Pose):
        return True
    if isinstance(value, tuple):
        return len(value) == 3
    return callable(getattr(value, "rotation", None)) or hasattr(value, "getRotation")
