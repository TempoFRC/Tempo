from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True)
class RobotExtension:
    """Directional temporary growth of the robot footprint.

    Robot frame: +X front, +Y left.
    """

    front_m: float = 0.0
    back_m: float = 0.0
    left_m: float = 0.0
    right_m: float = 0.0

    def __post_init__(self) -> None:
        for name, value in (
            ("front_m", self.front_m),
            ("back_m", self.back_m),
            ("left_m", self.left_m),
            ("right_m", self.right_m),
        ):
            if value < 0 or value != value or value in (float("inf"), float("-inf")):
                raise ValueError(f"{name} must be finite and >= 0; got {value}")

    @staticmethod
    def none() -> "RobotExtension":
        return RobotExtension()

    @staticmethod
    def front(meters: float) -> "RobotExtension":
        return RobotExtension.rect(meters, 0.0, 0.0, 0.0)

    @staticmethod
    def back(meters: float) -> "RobotExtension":
        return RobotExtension.rect(0.0, meters, 0.0, 0.0)

    @staticmethod
    def left(meters: float) -> "RobotExtension":
        return RobotExtension.rect(0.0, 0.0, meters, 0.0)

    @staticmethod
    def right(meters: float) -> "RobotExtension":
        return RobotExtension.rect(0.0, 0.0, 0.0, meters)

    @staticmethod
    def rect(front_m: float, back_m: float, left_m: float, right_m: float) -> "RobotExtension":
        return RobotExtension(float(front_m), float(back_m), float(left_m), float(right_m))

    def union(self, other: "RobotExtension") -> "RobotExtension":
        """Per-direction max of this extension and ``other``."""
        return RobotExtension.rect(
            max(self.front_m, other.front_m),
            max(self.back_m, other.back_m),
            max(self.left_m, other.left_m),
            max(self.right_m, other.right_m),
        )

    @property
    def is_none(self) -> bool:
        return self == RobotExtension.none()
