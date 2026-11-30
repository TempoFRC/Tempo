"""headless simulation of a whole authored route rather than a single
start/end pair. The Python mirror of Java's ``com.tempo.sim.SimRun`` /
``SimAssert``::

    run = SimRun.of(route).with_realism(Realism.typical()).go()
    run.final_pose; run.duration_s; run.max_error_m; run.frames; run.write_csv("run.csv")

    SimAssert.that(route).finishes_within(5.0).stays_within(0.15).ends_within(0.05).check()
    SimAssert.that(route).fires_in_order("deploy", "shoot").never_fires("eject").check()

Ticks the TempoAuto at 50 Hz with a holonomic point-mass, advancing blocking
phases immediately (a simulation runs no Commands) and arriving legs by the
configured tolerance, the way the WPILib adapter does on a robot. An
``arrive_with`` command reaches its waypoint at the handover: the robot stands
there at rest. Bounds are plain seconds/meters, Python's standing units
convention.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import TYPE_CHECKING, Any, List, Optional

from .._geometry import _Speeds, _Point, _Pose, as_pose, out_pose, out_speeds
from ._engine import Realism

if TYPE_CHECKING:
    from wpimath.geometry import Pose2d  # type: ignore[import]
    from wpimath.kinematics import ChassisSpeeds  # type: ignore[import]


@dataclass(frozen=True)
class Frame:
    """one recorded tick: the reported pose (wpimath ``Pose2d``), the
    robot-relative command (wpimath ``ChassisSpeeds``), and ``error_m``, the
    distance from the follower's expected pose."""

    time_s: float
    _pose: _Pose
    _command: _Speeds
    error_m: float

    @property
    def pose(self) -> "Pose2d":
        return out_pose(self._pose)

    @property
    def command(self) -> "ChassisSpeeds":
        return out_speeds(self._command)


@dataclass(frozen=True)
class Fired:
    """one hook the route scheduled: when (``time_s``), the ``command`` that
    would have been scheduled (never run), its ``name`` (the command's own
    ``getName()``, else its class name), the leg that was current
    (``segment_index``) and the ``phase`` the auto was in. The phase tells a
    ``run_before`` apart from a ``run_after`` on the same leg."""

    time_s: float
    command: Any
    name: str
    segment_index: int
    phase: Any


def _names(fired: List[Fired]) -> str:
    """the fired names as a list reads in the Java and C++ messages."""
    return "[" + ", ".join(f.name for f in fired) + "]"


_TICK_S = 0.02
_MAX_DURATION_S = 60.0


def _require_stepped(status: int) -> None:
    """``tempo_sim_physics_step`` reports 0 only when the core panicked inside
    the step, leaving the output buffer holding the previous tick. Continuing
    would record a run that silently stopped advancing, so the run fails."""
    if status != 0:
        return
    from .._native import _lib
    from ..types import TempoException

    raw = _lib.tempo_last_error()
    detail = raw.decode("utf-8") if raw else ""
    raise TempoException(
        f"tempo: sim physics step failed: {detail or 'unknown error'}")


class SimRun:
    """see module docstring. Build with :meth:`of`, execute with :meth:`go`."""

    def __init__(self, route) -> None:
        if route is None:
            raise ValueError("route must not be None")
        self._route = route
        self._realism = Realism.none()
        self._frames: List[Frame] = []
        self._fired: List[Fired] = []
        self._final_pose: Optional[_Pose] = None
        self._duration_s = 0.0
        self._max_error_m = 0.0
        self._last_target: Optional[_Point] = None
        self._ran = False
        self._live_start: Optional[_Pose] = None

    @staticmethod
    def of(route) -> "SimRun":
        return SimRun(route)

    def starting_at(self, pose: "Pose2d") -> "SimRun":
        """start the simulated robot at ``pose`` (a wpimath ``Pose2d`` or an
        ``(x, y, heading_rad)`` triple), in the field frame, for a route with no
        start pose (``Tempo.to(...)``), which starts wherever the robot is."""
        if pose is None:
            raise ValueError("pose must not be None")
        self._live_start = as_pose(pose)
        return self

    def with_realism(self, realism: Realism) -> "SimRun":
        if realism is None:
            raise ValueError("realism must not be None")
        self._realism = realism
        return self

    def go(self) -> "SimRun":
        """execute the simulation.

        the point-mass integrator and the seeded realism streams run in the
        Rust core (``sim_physics``), so a seeded run produces the same frames
        in Java, Python, and C++. This loop owns what a robot program would:
        ticking the runtime, advancing blocking phases instantly (a simulation
        runs no Commands), and arriving legs by tolerance.
        """
        import ctypes

        from .._native import _lib
        from ..tempo_facade import Tempo
        from ..types import TempoException

        self._frames.clear()
        self._fired.clear()
        self._max_error_m = 0.0
        # a runtime comes from freezing the route (the same seam Setlist and
        # schedule use). The loop below ticks as fast as it can, so each plan
        # lands on the tick that asks for it, as on any machine.
        auto = self._route._new_runtime(self._route._freeze())
        auto._replay_planning()
        realism = self._realism
        translation_tol_m = Tempo.config().default_translation_tolerance_m
        rotation_tol_rad = Tempo.config().default_rotation_tolerance_rad

        if auto._awaits_live_start():
            if self._live_start is None:
                auto.close()
                raise RuntimeError(
                    "[Tempo] a route with no start pose starts wherever the robot is;"
                    " say where with SimRun.starting_at(pose)")
            auto._start_from(self._live_start)
        elif self._live_start is not None:
            auto.close()
            raise RuntimeError(
                "[Tempo] SimRun.starting_at(pose) places the robot for a route with no start"
                " pose; this route starts at its own")
        if auto._reads_targets_at_start():
            failure = auto._read_targets()
            if failure is not None:
                auto.close()
                raise RuntimeError(failure[1])
        start = self._live_start if auto._starts_at_live_pose() else auto._start_pose
        def new_physics(pose: _Pose):
            """the point-mass physics this run's realism describes, at rest at
            ``pose``."""
            physics = _lib.tempo_sim_physics_new(
                pose.x_m, pose.y_m, pose.heading_rad,
                _TICK_S, realism.motor_lag_tau_s, realism.accel_limit_mps2,
                realism.odom_sigma_xy_m, realism.odom_sigma_theta_rad,
                realism.loop_jitter_sigma_s, realism.seed)
            if not physics:
                raise TempoException("sim physics rejected the realism parameters")
            return physics

        try:
            sim = new_physics(start)
        except TempoException:
            auto.close()
            raise

        true_pose = start
        reported = start
        step = (ctypes.c_double * 8)()
        t = 0.0
        # a physics session placed at a waypoint counts its clock from zero;
        # the run's clock goes on from the handover.
        clock_base_s = 0.0
        try:
            while t <= _MAX_DURATION_S and not auto.is_complete(t):
                cmd = auto._tick(reported, t)
                # the pose the follower drove from this tick. Placing the robot
                # at an arrive_with waypoint moves it without the follower, so
                # that frame's error is measured from where it handed over.
                tracked = reported

                phase = auto.phase
                if phase in (auto.Phase.PRE_BLOCKING, auto.Phase.POST_BLOCKING):
                    # a simulation runs no Commands: blocking work completes
                    # instantly. The decision to schedule them is still
                    # recorded, the only trace of a run_before or run_after.
                    self._record(auto._drain_pending_blocking_commands(), t, auto, phase)
                    auto._notify_blocking_done(t)
                elif phase == auto.Phase.HANDED_OFF:
                    # a simulation runs no Commands: the arrive_with command
                    # reaches the waypoint at once, and the robot stands there
                    # at rest, at the leg's end heading or, with none, the
                    # heading it handed over at. The next leg starts from there.
                    self._record(auto._drain_pending_schedule_commands(), t, auto, phase)
                    arrival = auto._take_arrival()
                    if arrival is not None:
                        self._record([arrival], t, auto, phase)
                    waypoint = auto._current_segment_target()
                    if waypoint is not None:
                        heading = auto._current_target_heading_rad()
                        arrived = _Pose(
                            waypoint.x_m, waypoint.y_m,
                            true_pose.heading_rad if heading is None else heading)
                        placed = new_physics(arrived)
                        _lib.tempo_sim_physics_free(sim)
                        sim = placed
                        true_pose = arrived
                        reported = arrived
                        clock_base_s = t
                    auto._notify_handoff_done(t)
                elif phase == auto.Phase.DRIVING:
                    target = auto._current_segment_target()
                    if target is not None:
                        self._last_target = target
                    # Per-segment arrive_within overrides the config defaults,
                    # the same resolution the robot adapter does.
                    spec = auto._current_segment_spec()
                    tol = (spec.translation_tolerance_m
                           if spec is not None
                           and spec.translation_tolerance_m is not None
                           else translation_tol_m)
                    rot_tol = (spec.rotation_tolerance_rad
                               if spec is not None
                               and spec.rotation_tolerance_rad is not None
                               else rotation_tol_rad)
                    # the same arrival predicate the robot runs, heading term
                    # included: distance alone would mark a leg arrived while
                    # its heading still lags the target.
                    if auto._arrived_by_tolerance(reported, tol, rot_tol):
                        auto._notify_segment_arrived_by_tolerance(t)
                self._record(auto._drain_pending_schedule_commands(), t, auto, phase)

                expected = auto._expected_pose(t)
                error_m = 0.0 if expected is None else math.hypot(
                    tracked.x_m - expected.x_m, tracked.y_m - expected.y_m)
                self._max_error_m = max(self._max_error_m, error_m)
                self._frames.append(Frame(t, reported, cmd, error_m))

                _require_stepped(_lib.tempo_sim_physics_step(
                    sim, cmd.vx_mps, cmd.vy_mps, cmd.omega_rad_ps, step))
                true_pose = _Pose(step[0], step[1], step[2])
                reported = _Pose(step[3], step[4], step[5])
                t = clock_base_s + step[6]
        finally:
            _lib.tempo_sim_physics_free(sim)
            auto.close()
        self._final_pose = true_pose
        self._duration_s = t
        self._ran = True
        return self

    def _record(self, commands, t: float, auto, phase) -> None:
        from .._wpi_compat import name_of

        for command in commands:
            self._fired.append(
                Fired(t, command, name_of(command), auto._current_segment, phase))

    def _require_ran(self) -> None:
        if not self._ran:
            raise RuntimeError("call go() first")

    @property
    def final_pose(self) -> "Pose2d":
        """where the simulated robot ended, a wpimath ``Pose2d``."""
        self._require_ran()
        return out_pose(self._final_pose)

    @property
    def duration_s(self) -> float:
        self._require_ran()
        return self._duration_s

    @property
    def max_error_m(self) -> float:
        self._require_ran()
        return self._max_error_m

    @property
    def frames(self) -> List[Frame]:
        self._require_ran()
        return list(self._frames)

    @property
    def fired(self) -> List[Fired]:
        """every hook this route scheduled, in the order it scheduled them.
        The commands do not execute, so the record is the schedule decision
        alone, not that the command finished."""
        self._require_ran()
        return list(self._fired)

    def fired_any(self, name: str) -> bool:
        """whether a hook named ``name`` fired at any point in the run."""
        self._require_ran()
        return any(f.name == name for f in self._fired)

    def first_fired_at(self, name: str) -> float:
        """when the hook named ``name`` first fired, or NaN if it never did."""
        self._require_ran()
        return next((f.time_s for f in self._fired if f.name == name), math.nan)

    def write_csv(self, path) -> None:
        self._require_ran()
        with open(path, "w", encoding="utf-8") as f:
            f.write("time_s,x,y,heading,vx,vy,omega,error_m\n")
            for fr in self._frames:
                f.write(
                    f"{fr.time_s:.4f},{fr._pose.x_m:.4f},{fr._pose.y_m:.4f},"
                    f"{fr._pose.heading_rad:.4f},{fr._command.vx_mps:.4f},"
                    f"{fr._command.vy_mps:.4f},{fr._command.omega_rad_ps:.4f},"
                    f"{fr.error_m:.4f}\n")


class SimAssert:
    """fluent headless regression checks over a whole authored route."""

    def __init__(self, route) -> None:
        self._route = route
        self._realism = Realism.none()
        self._finishes_within_s: Optional[float] = None
        self._stays_within_m: Optional[float] = None
        self._ends_within_m: Optional[float] = None
        self._fires: List[str] = []
        self._never_fires: List[str] = []
        self._fires_in_order: Optional[List[str]] = None

    @staticmethod
    def that(route) -> "SimAssert":
        return SimAssert(route)

    def with_realism(self, realism: Realism) -> "SimAssert":
        self._realism = realism
        return self

    def finishes_within(self, seconds: float) -> "SimAssert":
        self._finishes_within_s = float(seconds)
        return self

    def stays_within(self, meters: float) -> "SimAssert":
        self._stays_within_m = float(meters)
        return self

    def ends_within(self, meters: float) -> "SimAssert":
        self._ends_within_m = float(meters)
        return self

    def fires(self, command_name: str) -> "SimAssert":
        """a hook with this name must fire at some point in the run. Matched
        by name, so a command asserted on needs a fixed one
        (``cmd.withName("shoot")``); ``SimRun.fired`` also carries the
        command itself."""
        if command_name is None:
            raise ValueError("command_name must not be None")
        self._fires.append(command_name)
        return self

    def never_fires(self, command_name: str) -> "SimAssert":
        """a hook with this name must not fire at any point in the run."""
        if command_name is None:
            raise ValueError("command_name must not be None")
        self._never_fires.append(command_name)
        return self

    def fires_in_order(self, *command_names: str) -> "SimAssert":
        """these hooks must fire, and in this relative order. Other hooks may
        fire between them."""
        self._fires_in_order = list(command_names)
        return self

    def check(self) -> SimRun:
        """run one :class:`SimRun`; raise ``AssertionError`` on the first violated bound."""
        run = SimRun.of(self._route).with_realism(self._realism).go()
        if self._finishes_within_s is not None and run.duration_s > self._finishes_within_s:
            raise AssertionError(
                f"route took {run.duration_s:.2f} s, bound was {self._finishes_within_s:.2f} s")
        if self._stays_within_m is not None and run.max_error_m > self._stays_within_m:
            raise AssertionError(
                f"tracking error peaked at {run.max_error_m:.3f} m,"
                f" bound was {self._stays_within_m:.3f} m")
        if self._ends_within_m is not None:
            target = run._last_target
            if target is None:
                raise AssertionError("route never reached a driving phase")
            final = run._final_pose
            d = math.hypot(final.x_m - target.x_m, final.y_m - target.y_m)
            if d > self._ends_within_m:
                raise AssertionError(
                    f"ended {d:.3f} m from the final target,"
                    f" bound was {self._ends_within_m:.3f} m")
        fired = run.fired
        for name in self._fires:
            if not run.fired_any(name):
                raise AssertionError(
                    f'hook "{name}" never fired; the run scheduled {_names(fired)}')
        for name in self._never_fires:
            if run.fired_any(name):
                raise AssertionError(
                    f'hook "{name}" fired at {run.first_fired_at(name):.2f} s'
                    " and should not have")
        if self._fires_in_order is not None:
            actual = [f.name for f in fired]
            at = 0
            for name in self._fires_in_order:
                try:
                    at = actual.index(name, at) + 1
                except ValueError:
                    raise AssertionError(
                        "hooks fired out of order or not at all: expected"
                        f" [{', '.join(self._fires_in_order)}]; got {_names(fired)}"
                    ) from None
        return run
