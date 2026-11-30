"""
Pure-static helpers for the centerRotate alliance-mirror transform.

Transform: x' = 2*cx - x, y' = 2*cy - y, theta' = wrap(theta + pi)

for fieldCenter-origin packs: cx=cy=0, so x'=-x, y'=-y.
for alwaysBlue-origin packs: use the fieldCenter() pivot.
"""

from __future__ import annotations
import math
from typing import NamedTuple, Optional, TYPE_CHECKING
from .alliance import Alliance
from .types import _wrap_pi
from ._geometry import _Pose, _Point

if TYPE_CHECKING:
    from ._heading_spec import HeadingSpec


class _AllianceFrame(NamedTuple):
    alliance: Alliance
    flipped: bool
    center: Optional[_Point]
    symmetry: int

    def pose(self, authored: Optional[_Pose]) -> Optional[_Pose]:
        return (Mirroring.flip_pose(authored, self.center, self.symmetry)
                if authored is not None and self.flipped else authored)


def _resolve_alliance_frame(origin: Alliance, current: Optional[Alliance]) -> _AllianceFrame:
    from .tempo_facade import Tempo

    alliance = current if current is not None else Alliance.NEUTRAL
    flipped = origin.is_opposite_of(alliance)
    return _AllianceFrame(alliance, flipped,
                          Tempo.pack()._center() if flipped else None,
                          Tempo.pack().symmetry_code() if flipped else 0)


class Mirroring:

    @staticmethod
    def flip_point(p: _Point, center: Optional[_Point] = None, symmetry: int = 0) -> _Point:
        """Mirror a point. If center is None, uses field-center origin (x'=-x, y'=-y).

        symmetry (C5): 0 rotational, 1 mirror (reflect across the vertical
        center line, y preserved), 2 none, which dispatches as rotational to
        match the core's runtime behavior.
        """
        if symmetry == 1:
            cx = 0.0 if center is None else center.x_m
            return _Point(2.0 * cx - p.x_m, p.y_m)
        if center is None:
            return _Point(-p.x_m, -p.y_m)
        return _Point(2.0 * center.x_m - p.x_m, 2.0 * center.y_m - p.y_m)

    @staticmethod
    def flip_pose(p: _Pose, center: Optional[_Point] = None, symmetry: int = 0) -> _Pose:
        """Mirror a pose. If center is None, uses field-center origin.

        Mirror symmetry maps headings to pi - theta (a direction reflected
        across a vertical line).
        """
        if symmetry == 1:
            cx = 0.0 if center is None else center.x_m
            return _Pose(2.0 * cx - p.x_m, p.y_m, _wrap_pi(math.pi - p.heading_rad))
        if center is None:
            return _Pose(-p.x_m, -p.y_m, _wrap_pi(p.heading_rad + math.pi))
        x = 2.0 * center.x_m - p.x_m
        y = 2.0 * center.y_m - p.y_m
        return _Pose(x, y, _wrap_pi(p.heading_rad + math.pi))

    @staticmethod
    def flip_heading(rad: float, symmetry: int = 0) -> float:
        if symmetry == 1:
            return _wrap_pi(math.pi - rad)
        return _wrap_pi(rad + math.pi)

    @staticmethod
    def flip__heading_spec(
        rotation: "HeadingSpec",
        center: Optional[_Point] = None,
        symmetry: int = 0,
    ) -> "HeadingSpec":
        """Mirror a :class:`HeadingSpec` across the field center. Each
        keyframe angle and the start heading are flipped by π; ``face_travel``
        is preserved (its heading derives from the already-mirrored path
        geometry). The π flip is independent of the pivot, so ``center`` is
        accepted for signature symmetry but unused."""
        return rotation.flipped(
            Mirroring.flip_heading(rotation.start_heading_rad, symmetry),
            lambda r: Mirroring.flip_heading(r, symmetry),
        )


# convenience aliases matching the Java API
def flip(p: "_Pose | _Point", center: Optional[_Point] = None):
    if isinstance(p, _Pose):
        return Mirroring.flip_pose(p, center)
    return Mirroring.flip_point(p, center)
