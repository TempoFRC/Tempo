from __future__ import annotations
from dataclasses import dataclass
from enum import Enum
from typing import TYPE_CHECKING, Any, Callable, Optional

if TYPE_CHECKING:
    from wpimath.geometry import Pose2d  # type: ignore[import]
    from wpimath.kinematics import ChassisSpeeds  # type: ignore[import]


@dataclass(frozen=True)
class ControlContext:
    """what a custom control receives each tick.

    Tempo supplies the planned pose and field-frame velocity alongside the
    measured robot pose and ``suggested``, Tempo's robot-relative command for
    this tick. Poses are wpimath ``Pose2d`` and ``suggested`` a wpimath
    ``ChassisSpeeds``. A filter edits ``suggested``; a full custom control may
    ignore it.
    """
    robot_pose: "Pose2d"
    setpoint_pose: "Pose2d"
    setpoint_vx_mps: float
    setpoint_vy_mps: float
    suggested: "ChassisSpeeds"
    elapsed_s: float
    timestamp_s: float = 0.0
    dt_s: float = 0.0
    setpoint_omega_rad_ps: float = 0.0


class PathFollower:
    """Stateful robot-relative controller. Factories provide independent leg state."""

    def compute(self, ctx: ControlContext) -> "ChassisSpeeds":
        """the robot-relative command for this tick: a wpimath ``ChassisSpeeds``
        or a ``(vx, vy, omega)`` triple.

        :param ctx: the planned and measured state for this tick

        :returns: the robot-relative command for this tick
        """
        raise NotImplementedError

    def __call__(self, ctx: ControlContext) -> "ChassisSpeeds":
        return self.compute(ctx)

    def initialize(self, ctx: ControlContext) -> None:
        """called before the first compute, never during warmup.

        :param ctx: the state for the first tick
        """
        self.reset(ctx)

    def reset(self, ctx: ControlContext) -> None:
        """reset history after a replaced/rebased plan or a native hold.

        :param ctx: the state for the current tick
        """

    def end(self, interrupted: bool) -> None:
        """called once when an acquired controller ends; disposal and failures interrupt.

        Cancellation during factory acquisition ends the controller before initialization.

        :param interrupted: whether the controller ended early: by cancellation,
            disposal or a failure
        """

# an output filter: edit a robot-relative wpimath ChassisSpeeds.
SpeedsFilter = Callable[[Any], Any]


class Control:
    """standard trajectory control with optional controller and output-filter hooks.

    Holonomic drivetrains use timed feedforward and PID. Tank drivetrains resolve
    to RAMSETE when the route is lowered. Tempo owns planning and completion.
    """

    class Base(Enum):
        """drivetrain-specific native implementations: ``TRAJECTORY`` is timed
        feedforward and PID for holonomic drivetrains, ``DIFFERENTIAL`` is RAMSETE for
        differential drivetrains."""
        TRAJECTORY = 0
        DIFFERENTIAL = 2

    def __init__(self, base: "Control.Base", scalar: float = 0.0,
                 track_m: float = 0.0, hook: Optional[PathFollower] = None,
                 family: str = "fixed") -> None:
        """a control on ``base``; robot code uses :meth:`standard` or :meth:`custom`.

        :param base: the drivetrain implementation, a :class:`Control.Base`
        :param scalar: reserved; unused
        :param track_m: the differential track width, in meters, or 0 for none
        :param hook: a custom controller, or ``None`` for built-in control
        :param family: ``"fixed"`` keeps ``base``; ``"standard"`` resolves to the
            differential base on a tank drivetrain
        """
        if not isinstance(base, Control.Base):
            raise ValueError("base must be a standard control drivetrain implementation")
        if family not in ("fixed", "standard"):
            raise ValueError("unsupported control family; use Control.standard()")
        self._base = base
        self._track_m = track_m
        self._hook = hook
        self._family = family
        self._factory = None

    @staticmethod
    def standard() -> "Control":
        """timed feedforward and PID, with automatic RAMSETE resolution for tank drivetrains.

        :returns: the standard control
        """
        return Control(Control.Base.TRAJECTORY, family="standard")

    @staticmethod
    def custom(follower=None, *, factory=None) -> "Control":
        """Replace the output with a caller-supplied robot-relative controller.

        Its output is exempt from Tempo's leg limits. Motion prediction and native
        commands use that output; suggestions keep their own slew history.
        The controller is responsible for its bounds.
        This also applies to controllers created by ``factory``.

        :param follower: computes the robot-relative command each tick
        :param factory: called for each driving leg, and each run, to make its
            controller; in place of ``follower``

        :returns: a control that drives with the controller
        """
        if factory is not None:
            if follower is not None or not callable(factory):
                raise TypeError("custom control accepts a follower or a callable factory")
            control = Control(Control.Base.TRAJECTORY)
            control._factory = factory
            return control
        if not callable(follower):
            raise TypeError("custom follower must be callable")
        return Control(Control.Base.TRAJECTORY, hook=follower)

    @staticmethod
    def _of_base(base: "Control.Base", scalar: float = 0.0,
                 track_m: float = 0.0) -> "Control":
        return Control(base, scalar, track_m)

    def then_filter(self, filt: SpeedsFilter) -> "Control":
        """Transform the built-in or custom controller's robot-relative output.

        The result is exempt from Tempo's leg limits. Motion prediction and native
        commands use that output; suggestions keep their own slew history.
        The filter is responsible for its own bounds.

        :param filt: transforms the robot-relative output each tick

        :returns: a new control with ``filt`` applied to its output
        """
        if not callable(filt):
            raise TypeError("filter must be callable")
        def filtered(inner):
            class Filtered(PathFollower):
                def initialize(self, ctx):
                    _lifecycle(inner, "initialize", ctx)

                def reset(self, ctx):
                    _lifecycle(inner, "reset", ctx)

                def end(self, interrupted):
                    _lifecycle(inner, "end", interrupted)

                def compute(self, ctx):
                    if inner is None:
                        return filt(ctx.suggested)
                    from ._geometry import as_speeds, out_speeds
                    return filt(out_speeds(as_speeds(inner(ctx), "custom controller output")))
            return Filtered()

        control = Control(self._base, 0.0, self._track_m,
                          None if self._factory else filtered(self._hook), self._family)
        if self._factory:
            control._factory = lambda: filtered(self.hook)
        return control

    @property
    def resolved_base(self) -> "Control.Base":
        """the base this control runs on: the differential base for a standard control
        on a tank drivetrain, else :attr:`base`."""
        from .tempo_facade import Tempo

        try:
            tank = Tempo.config().is_differential()
        except RuntimeError:
            tank = False
        if self._family == "standard" and tank:
            return Control.Base.DIFFERENTIAL
        return self._base

    @property
    def _is_heading_coupled(self) -> bool:
        """Tank heading follows the path tangent instead of authored rotation."""
        return self.resolved_base is Control.Base.DIFFERENTIAL

    @property
    def base(self) -> "Control.Base":
        """the drivetrain implementation this control was built with."""
        return self._base

    @property
    def scalar(self) -> float:
        """Reserved scalar in the serialized route and native configuration."""
        return 0.0

    @property
    def track_m(self) -> float:
        """the differential track width, in meters, or 0 for none."""
        return self._track_m

    @property
    def hook(self) -> Optional[PathFollower]:
        """the controller for this activation, or ``None`` for built-in control; a
        factory makes a fresh one on each read."""
        if self._factory is None:
            return self._hook
        follower = self._factory()
        if not callable(follower):
            raise TypeError("controller factory must return a callable follower")
        return follower

    @property
    def _has_hook(self) -> bool:
        return self._hook is not None or self._factory is not None

    @property
    def _kind_code(self) -> int:
        """Native codes: 0 for standard holonomic, 2 for standard differential."""
        return self.resolved_base.value


def _lifecycle(follower, name, value):
    callback = getattr(follower, name, None)
    if callback is None and name == "initialize":
        callback = getattr(follower, "reset", None)
    if callback is not None:
        callback(value)
