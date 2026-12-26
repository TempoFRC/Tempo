"""the bundled field's poses, in the frame the installed WPILib measures from.

WPILib 2027 beta 1 moved the field origin from the blue alliance's corner to
the field center and turned +X to point at the blue alliance wall. Tempo
bundles its packs in the installed WPILib's frame, so a route on the bundled
pack is written in that frame too. The tests name their spots from the blue
corner, and each helper here gives the installed frame's value for one.

The frame is read from RobotPy itself, not from Tempo, so a Tempo that picks
the wrong pack fails the tests.
"""

from __future__ import annotations

import math
from typing import Any

from _year import STARTS_AND_ENDS, Pose2d, Rotation2d, Translation2d

#: whether the installed WPILib measures from the field center.
FIELD_CENTER = STARTS_AND_ENDS

#: the bundled REBUILT 2026 field.
FIELD_LENGTH_M = 16.541
FIELD_WIDTH_M = 8.0693


def _is_pose(value: Any) -> bool:
    return hasattr(value, "translation")


def installed(value: Any) -> Any:
    """``value``, a pose or point measured from the blue corner, in the
    installed frame. The turn is its own inverse, so this also reads a robot's
    pose back from the blue corner."""
    if not FIELD_CENTER:
        return value
    point = Translation2d(FIELD_LENGTH_M / 2 - value.x, FIELD_WIDTH_M / 2 - value.y)
    return Pose2d(point, value.rotation() + Rotation2d(math.pi)) if _is_pose(value) else point


def pose(x: float, y: float, degrees: float = 0.0) -> Pose2d:
    """the installed frame's pose for (``x``, ``y``) from the blue corner."""
    return installed(Pose2d(x, y, Rotation2d(math.radians(degrees))))


def point(x: float, y: float) -> Translation2d:
    """the installed frame's point for (``x``, ``y``) from the blue corner."""
    return installed(Translation2d(x, y))


def xy(x: float, y: float) -> tuple:
    """the installed frame's (x, y) for one from the blue corner."""
    spot = point(x, y)
    return spot.x, spot.y


def facing(degrees: float) -> float:
    """the installed frame's heading, radians, for one in the blue corner's frame."""
    return math.radians(degrees + 180.0 if FIELD_CENTER else degrees)


def red(value: Pose2d) -> Pose2d:
    """``value``, in the installed frame, rotated about the field's center."""
    turn = value.rotation() + Rotation2d(math.pi)
    if FIELD_CENTER:
        return Pose2d(-value.x, -value.y, turn)
    return Pose2d(FIELD_LENGTH_M - value.x, FIELD_WIDTH_M - value.y, turn)


def on(station: str, value: Pose2d) -> Pose2d:
    """where a blue-written ``value`` is on ``station``'s alliance."""
    return red(value) if station.startswith("Red") else value
