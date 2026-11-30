from __future__ import annotations
from dataclasses import dataclass


class Junction:
    """How the robot transitions between consecutive Composer segments.

    ``SMOOTH`` is an explicit 70% carry-speed cap. Composer defaults to
    ``Arrival.THROUGH``, equivalent to ``smooth(1.0)``.
    """

    @dataclass(frozen=True)
    class Smooth:
        """maintain velocity through the waypoint at the given fraction."""
        velocity_fraction: float

        def __post_init__(self) -> None:
            if not (0.0 < self.velocity_fraction <= 1.0):
                raise ValueError(
                    f"velocity_fraction must be in (0, 1]; got {self.velocity_fraction}"
                )

    @dataclass(frozen=True)
    class Stop:
        """decelerate to rest at the waypoint, then accelerate from rest."""

    @dataclass(frozen=True)
    class Wait:
        """stop at the waypoint and wait duration_s seconds."""
        duration_s: float

        def __post_init__(self) -> None:
            if not self.duration_s >= 0.0:
                raise ValueError(
                    f"duration_s must be non-negative; got {self.duration_s}"
                )

    SMOOTH: "Junction.Smooth"
    STOP: "Junction.Stop"

    @staticmethod
    def smooth(velocity_fraction: float) -> "Junction.Smooth":
        """smooth junction with a custom carry-speed cap.

        :param velocity_fraction: the carry-speed cap, as a fraction of the lower
            adjacent maximum velocity, in (0, 1]

        :returns: the smooth junction
        """
        return Junction.Smooth(velocity_fraction)

    @staticmethod
    def wait(duration_s: float) -> "Junction.Wait":
        """stop and wait at the waypoint for the given seconds.

        :param duration_s: how long to wait at the waypoint, in seconds; non-negative

        :returns: the wait junction
        """
        return Junction.Wait(duration_s)


Junction.SMOOTH = Junction.Smooth(0.7)  # type: ignore[attr-defined]
Junction.STOP = Junction.Stop()         # type: ignore[attr-defined]
