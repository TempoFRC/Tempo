"""
Core value types for Tempo. No WPILib dependency, safe to import everywhere.
Poses, points and speeds are wpimath geometry on the public API; see
``tempo._geometry``.

all distances are in meters, all angles in radians, all speeds in m/s or rad/s.
Field origin: (0,0) = blue alliance DS south-left corner; +X toward red; +Y toward scoring table.
"""

from __future__ import annotations
from dataclasses import FrozenInstanceError, dataclass

# the angle wrap lives with the private geometry; re-exported for its callers.
from ._geometry import _wrap_pi  # noqa: F401
from .replan_mode import ReplanMode


class TempoException(Exception):
    """raised when a Tempo native operation fails."""


@dataclass(frozen=True)
class PIDConstants:
    """PID gains for a single control axis. Mirrors PathPlanner's PIDConstants.

    ``PIDConstants(5.0)`` / ``PIDConstants(5.0, kd=0.1)`` / ``PIDConstants(5.0, 0.0, 0.1)``.

    :param kp: proportional gain
    :param ki: integral gain (usually 0 for a well-modelled drivetrain). Defaults to 0.
    :param kd: derivative gain. Defaults to 0.
    """

    kp: float
    ki: float = 0.0
    kd: float = 0.0


class FollowerGains:
    """PID gains for the trajectory follower: one :class:`PIDConstants` for
    translation (xy) and one for rotation (theta).

    build it the PathPlanner way::

        FollowerGains(PIDConstants(8.0, 0.0, 0.0), PIDConstants(6.0, 0.0, 0.0))

    or with the six-float shorthand::

        FollowerGains(8.0, 0.0, 0.0, 6.0, 0.0, 0.0)
    """

    __slots__ = ("translation", "rotation")

    def __init__(self, *args) -> None:
        """gains from two :class:`PIDConstants` or the six-float shorthand. Raises ``TypeError`` for any
        other argument list.

        :param args: two :class:`PIDConstants` (translation, then rotation), or six floats
            ``(kp_xy, ki_xy, kd_xy, kp_theta, ki_theta, kd_theta)``
        """
        if len(args) == 2 and all(isinstance(a, PIDConstants) for a in args):
            translation, rotation = args
        elif len(args) == 6:
            translation = PIDConstants(args[0], args[1], args[2])
            rotation = PIDConstants(args[3], args[4], args[5])
        else:
            raise TypeError(
                "FollowerGains expects either (PIDConstants, PIDConstants) or six "
                "floats (kp_xy, ki_xy, kd_xy, kp_theta, ki_theta, kd_theta)"
            )
        object.__setattr__(self, "translation", translation)
        object.__setattr__(self, "rotation", rotation)

    def __setattr__(self, name: str, value: object) -> None:
        raise FrozenInstanceError(f"cannot assign to field {name!r}")

    def __delattr__(self, name: str) -> None:
        raise FrozenInstanceError(f"cannot delete field {name!r}")

    def __reduce__(self):
        return FollowerGains, (self.translation, self.rotation)

    @staticmethod
    def defaults() -> "FollowerGains":
        """Starting gains for a swerve drivetrain: proportional 8 (translation) and 6 (rotation).

        :returns: the default gains
        """
        return FollowerGains(PIDConstants(8.0, 0.0, 0.0), PIDConstants(6.0, 0.0, 0.0))

    # Flat accessors, used by the native FFI bridge (replanner.py) and tests.
    @property
    def kp_xy(self) -> float:
        """proportional gain of the translation axis, ``translation.kp``."""
        return self.translation.kp

    @property
    def ki_xy(self) -> float:
        """integral gain of the translation axis, ``translation.ki``."""
        return self.translation.ki

    @property
    def kd_xy(self) -> float:
        """derivative gain of the translation axis, ``translation.kd``."""
        return self.translation.kd

    @property
    def kp_theta(self) -> float:
        """proportional gain of the rotation axis, ``rotation.kp``."""
        return self.rotation.kp

    @property
    def ki_theta(self) -> float:
        """integral gain of the rotation axis, ``rotation.ki``."""
        return self.rotation.ki

    @property
    def kd_theta(self) -> float:
        """derivative gain of the rotation axis, ``rotation.kd``."""
        return self.rotation.kd

    def __eq__(self, other: object) -> bool:
        return (
            isinstance(other, FollowerGains)
            and self.translation == other.translation
            and self.rotation == other.rotation
        )

    def __hash__(self) -> int:
        return hash((self.translation, self.rotation))

    def __repr__(self) -> str:
        return f"FollowerGains(translation={self.translation!r}, rotation={self.rotation!r})"


@dataclass(frozen=True)
class TrajectoryConstraints:
    """velocity / acceleration constraints for a trajectory segment.

    :param max_velocity_mps: top speed, in meters per second
    :param max_acceleration_mps2: top linear acceleration, in meters per second squared
    :param max_centripetal_mps2: top centripetal acceleration in turns, in meters per second
        squared
    :param start_velocity_mps: speed at the start of the profile, in meters per second.
        Defaults to 0.
    :param end_velocity_mps: speed at the end of the profile, in meters per second. Defaults to 0.
    :param max_steer_rate_radps: module steer-rate cap, in radians per second; 0 (the default)
        means no cap
    :param max_angular_velocity_rad_s: top turn rate, in radians per second; 0 (the default)
        inherits the robot configuration's value
    :param max_angular_acceleration_rad_s2: top turn acceleration, in radians per second squared;
        0 (the default) inherits the robot configuration's value
    """

    max_velocity_mps: float
    max_acceleration_mps2: float
    max_centripetal_mps2: float
    start_velocity_mps: float = 0.0
    end_velocity_mps: float = 0.0
    # Opt-in cap on how fast the swerve modules can slew their azimuth (rad/s).
    # Caps speed at ``max_steer_rate / |curvature|`` so the optimizer and profiler
    # stop planning corners the modules cannot turn through; this binds tighter than
    # centripetal in tight corners. ``0.0`` (default) disables the cap.
    max_steer_rate_radps: float = 0.0
    # Zero inherits the robot's chassis rotation limit.
    max_angular_velocity_rad_s: float = 0.0
    max_angular_acceleration_rad_s2: float = 0.0


@dataclass(frozen=True)
class ReplanSettings:
    """Drift-triggered replanning configuration. :meth:`defaults` gives the
    recommended starting values.

    :param enabled: whether mid-leg replanning runs at all
    :param tracking_error_threshold_m: tracking error that triggers a replan, in meters
    :param min_interval_s: shortest time between two replans, in seconds
    :param blend_duration_s: time over which the new plan blends in, in seconds
    :param async_replan: whether replans plan on a background thread while the current
        trajectory keeps running
    :param mode: where a replan heads after the robot is pushed off its path
    """

    enabled: bool
    tracking_error_threshold_m: float
    min_interval_s: float
    blend_duration_s: float
    async_replan: bool
    # where a replan heads after the robot is pushed off its path; see
    # :class:`tempo.ReplanMode`.
    mode: ReplanMode

    def __post_init__(self) -> None:
        if not isinstance(self.mode, ReplanMode):
            raise TypeError(f"mode must be a ReplanMode; got {self.mode!r}")

    @staticmethod
    def defaults() -> "ReplanSettings":
        """conservative defaults: replanning on, 0.25 m error threshold, 10 Hz max rate, 250 ms
        blend window, synchronous replans that rejoin the planned path. These match the Rust
        core's ``ReplanSettings::default()``.

        :returns: the default settings
        """
        return ReplanSettings(
            enabled=True,
            tracking_error_threshold_m=0.25,
            min_interval_s=0.1,
            blend_duration_s=0.25,
            async_replan=False,
            mode=ReplanMode.REJOIN_PATH,
        )

    def disabled(self) -> "ReplanSettings":
        """a copy with replanning turned off (the path is held).

        :returns: a new ``ReplanSettings``
        """
        import dataclasses
        return dataclasses.replace(self, enabled=False)

    def with_async_replan(self, on: bool = True) -> "ReplanSettings":
        """a copy with background-thread replans toggled.

        when on, the tick that trips the tracking-error threshold kicks
        planning onto a worker thread and keeps following the current
        trajectory; the new route is swapped in (with the usual blend) on the
        first tick after planning completes, the control tick stays
        wait-free. Off by default (synchronous replans are deterministic
        tick-for-tick). The initial segment plan is always synchronous. In an
        auto on a robot the same flag makes a leg longer than 8 m plan its
        opening first (``ReplanningConfigs.opening_first``).

        :param on: ``True`` to plan replans on a background thread. Defaults to ``True``.

        :returns: a new ``ReplanSettings``
        """
        import dataclasses
        return dataclasses.replace(self, async_replan=on)

    def with_mode(self, mode: ReplanMode) -> "ReplanSettings":
        """a copy with the given :class:`tempo.ReplanMode`: where a replan
        heads after the robot is pushed off its path. ``REJOIN_PATH`` (the
        default) returns to the planned path ahead and follows it;
        ``NEW_PATH`` plans a new path straight to the leg's end.

        :param mode: where a replan heads

        :returns: a new ``ReplanSettings``
        """
        if not isinstance(mode, ReplanMode):
            raise TypeError(f"mode must be a ReplanMode; got {mode!r}")
        import dataclasses
        return dataclasses.replace(self, mode=mode)
