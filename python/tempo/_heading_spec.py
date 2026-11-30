"""
HeadingSpec: the baked heading profile for one segment, and an implementation
detail of how a rotation reaches the core.

Callers do not author one directly: a route says where to point with
``.rotation_target(...)``, ``to(x, y, heading)`` and ``.facing_travel()``, and
those lower to this on the way to the native side.

HeadingSpec is the per-segment rotation carrier; the Python mirror of the Rust
``HeadingSpec`` and the Java ``HeadingSpec``.

Flows Composer -> TempoAuto -> Replanner -> native. A ``HeadingSpec`` bakes a
deterministic heading profile: a starting heading plus an ascending list of
keyframes that pin the commanded angle at given path fractions. The native core
interpolates between them (respecting any ``max_turn_rate_rad_s`` cap) to
produce the heading reference.

- An empty keyframe list = hold ``start_heading_rad`` for the whole segment,
  unless ``free_heading`` is set.
- ``free_heading``: the leg requires no heading (its waypoint names none and
  no rotation target, aim or face-travel decides it). The core chooses the leg's
  heading: it holds when nothing later requires one and otherwise starts
  turning toward the next required heading.
- ``face_travel`` (differential drives) couples heading to the path tangent;
  keyframes are ignored when set.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Callable, List, Optional


@dataclass(frozen=True)
class Keyframe:
    """one pinned heading along the segment.

    - ``at_fraction``: path fraction in [0, 1] where this angle applies.
    - ``angle_rad``: commanded field-frame heading (radians).
    - ``max_turn_rate_rad_s``: optional cap on angular velocity reaching this
      keyframe; ``None`` = no cap (maps to NaN on the wire).
    """

    at_fraction: float
    angle_rad: float
    max_turn_rate_rad_s: Optional[float] = None


@dataclass(frozen=True)
class LockMarker:
    """one Rotation Lock or Key: ``at_fraction`` of the leg's path distance,
    in [0, 1], and ``key`` True for a Key, False for a Lock."""

    at_fraction: float
    key: bool


class HeadingSpec:

    __slots__ = ("start_heading_rad", "face_travel", "keyframes", "rotation_locks",
                 "free_heading")

    def __init__(
        self,
        start_heading_rad: float,
        face_travel: bool,
        keyframes: Optional[List[Keyframe]] = None,
        rotation_locks: Optional[List[LockMarker]] = None,
        free_heading: bool = False,
    ) -> None:
        # the leg requires no heading (``to(x, y)``, nothing else turns it): the core chooses
        # one for it. Serialized only when set.
        self.free_heading: bool = bool(free_heading)
        # Rotation Locks and Keys in authored order; the core resolves them
        # across legs.
        self.rotation_locks: List[LockMarker] = list(rotation_locks) if rotation_locks else []
        self.start_heading_rad: float = float(start_heading_rad)
        self.face_travel: bool = bool(face_travel)
        # immutable copy; never None.
        self.keyframes: List[Keyframe] = list(keyframes) if keyframes else []

    # factories

    @staticmethod
    def hold(start_heading_rad: float) -> "HeadingSpec":
        """hold a constant heading for the whole segment (no keyframes)."""
        return HeadingSpec(start_heading_rad, False, [])

    @staticmethod
    def face_travel_(start_heading_rad: float) -> "HeadingSpec":
        """Face the travel direction (differential drives); keyframes ignored.

        named ``face_travel_`` (trailing underscore) to avoid colliding with the
        ``face_travel`` instance attribute. Also exposed as
        :meth:`facing_travel`."""
        return HeadingSpec(start_heading_rad, True, [])

    # friendlier alias for the face-travel factory.
    @staticmethod
    def facing_travel(start_heading_rad: float) -> "HeadingSpec":
        return HeadingSpec(start_heading_rad, True, [])

    @staticmethod
    def to_angle(start_heading_rad: float, end_angle_rad: float) -> "HeadingSpec":
        """single end keyframe: start at ``start_heading_rad``, arrive at
        ``end_angle_rad`` by the end of the segment."""
        return HeadingSpec(
            start_heading_rad, False, [Keyframe(1.0, end_angle_rad, None)]
        )

    # queries

    def target_heading_rad(self) -> Optional[float]:
        """the determinate end heading this rotation aims for, or ``None`` when
        there is none to be 'within' (a face-travel segment)."""
        if self.face_travel:
            return None
        if not self.keyframes:
            return self.start_heading_rad
        return self.keyframes[-1].angle_rad

    # mirroring

    def flipped(
        self,
        flipped_start_heading_rad: float,
        flip_angle: Callable[[float], float],
    ) -> "HeadingSpec":
        """Alliance-flip mirror: each keyframe angle and the start heading are
        flipped via ``flip_angle``; ``face_travel`` preserved."""
        flipped_kfs = [
            Keyframe(kf.at_fraction, flip_angle(kf.angle_rad), kf.max_turn_rate_rad_s)
            for kf in self.keyframes
        ]
        return HeadingSpec(flipped_start_heading_rad, self.face_travel, flipped_kfs,
                           self.rotation_locks, self.free_heading)

    def __eq__(self, other: object) -> bool:
        if not isinstance(other, HeadingSpec):
            return NotImplemented
        return (
            self.start_heading_rad == other.start_heading_rad
            and self.face_travel == other.face_travel
            and self.free_heading == other.free_heading
            and self.keyframes == other.keyframes
            and self.rotation_locks == other.rotation_locks
        )

    def __hash__(self) -> int:
        return hash((self.start_heading_rad, self.face_travel, self.free_heading,
                     tuple(self.keyframes), tuple(self.rotation_locks)))

    def __repr__(self) -> str:
        return (
            f"HeadingSpec(start={self.start_heading_rad:.3f}, "
            f"face_travel={self.face_travel}, keyframes={self.keyframes})"
        )
