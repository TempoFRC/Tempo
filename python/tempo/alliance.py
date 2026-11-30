from __future__ import annotations
import enum

from . import _wpi_compat


class Alliance(enum.Enum):
    """Alliance affiliation for pathfinding and auto-flip."""

    #: the blue alliance.
    BLUE = 0
    #: the red alliance.
    RED = 1
    #: no alliance: nothing mirrors.
    NEUTRAL = 2

    @property
    def code(self) -> int:
        """encoded value crossing the FFI boundary: 0 for blue, 1 for red, 2
        for neutral."""
        return self.value

    @staticmethod
    def from_driver_station() -> "Alliance":
        """read current alliance from WPILib DriverStation. Falls back to BLUE
        when no alliance signal is present, matching the Java wrapper (and
        PathPlanner's convention): blue is the default frame of reference.

        :returns: the Driver Station alliance, or BLUE when it is not known
        """
        opt = _wpi_compat.alliance()
        if opt is None:
            return Alliance.BLUE
        # RobotPy returns an Optional[DriverStation.Alliance] whose members are
        # named kRed and kBlue; the k prefix and case are dropped so a Red or
        # RED spelling reads the same.
        name = str(getattr(opt, "name", "")).lower()
        if name.startswith("k"):
            name = name[1:]
        if name == "red":
            return Alliance.RED
        return Alliance.BLUE

    def is_opposite_of(self, other: "Alliance") -> bool:
        """whether this alliance is the opposite of ``other``.

        :param other: the alliance to compare with

        :returns: True for blue against red or red against blue; False whenever
            either is neutral
        """
        return (self == Alliance.BLUE and other == Alliance.RED) or \
               (self == Alliance.RED and other == Alliance.BLUE)
