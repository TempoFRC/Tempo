"""
TempoCommand: drives a TempoAuto as a WPILib command.

handles:
  - Phase state machine (PRE_BLOCKING -> DRIVING [-> HANDED_OFF] -> POST_BLOCKING
    -> WAITING)
  - The route's run_before/run/run_after commands
  - Blocking waits for runBefore/runAfter
  - Tolerance-based segment completion
  - Universal stalled-or-timeout fail-case watchdog
  - A warm-up seam (``warmup()``) that builds the runtime and first plan
    while disabled, and a 5 Hz sample of a live config's callables
  - A refused core tick, or a custom controller that raises, ends the run at
    rest; any other exception from the tick ends the command and propagates

a route command publishes nothing on its own. What it logs, and where, is
what :class:`tempo.logging.TempoLogging` was given: each run reads the
installed consumers as it starts and hands them the items they asked for on
the loop. A skipped leg is announced once on the console, by index and
target.

the arrival predicate itself lives on TempoAuto (``_arrived_by_tolerance``),
shared with the headless SimRun harness so simulation and robot judge a route the
same way.

hook commands run as part of this command, the way a command group runs its
members: it initializes, executes and ends them itself and never schedules
them, so a hook cannot interrupt the route or the auto around it. A command
built by Setlist or Composer requires every hook command's subsystems as well
as the drivetrain. A ``run_on_failure`` recovery outlives its route: the auto
that runs the route keeps executing it and does not finish until it has.
"""

from __future__ import annotations
from .. import _console
from .. import _first_plan
import math
import sys
import time
import weakref
from typing import Any, Callable, Dict, List, Optional, Sequence, Tuple

from .._command_base import Command, finished

from .. import _wpi_compat
from ..types import TempoException
from .._geometry import _Pose, as_pose, as_speeds, out_pose, out_speeds, pose_numbers
from ..tempo_auto import TempoAuto
from .._run_merge import Recoveries
from ..tempo_facade import Tempo
from ._auto_run import (
    AutoRun, _requirements, blocker_among, conflicts, interrupt_among, refused)
from ._scheduler_port import REAL as _REAL_SCHEDULER
from .. import _background
from .. import _build_inputs
from .. import _loop_alliance
from ._live_gains import LiveGains
from .. import _live_config
from .. import _loop_priority
from .. import _native_hooks
from .. import _planning_mode
from . import _route_build
from ._route_build import RouteBuild, resets as _resets
from . import _warm_selection
from .warm_progress import NOT_WARMED, WarmProgress
from ._command_cleanup import cleanup
from ._route_log import RouteLog
from . import _route_log

ChassisSpeeds = _wpi_compat.wpimath_type("ChassisSpeeds")
Pose2d = _wpi_compat.wpimath_type("Pose2d")


# every hook and recovery a command built directly scheduled on its own, by
# identity, from the scheduler starting it until it ends. They take over from
# one another as WPILib would, across routes too, so the held-subsystem check
# lets them through; the same command run later by anything else is held like
# any other.
_SCHEDULED_BY_ROUTES: Dict[int, Any] = {}
# requested by such a command and not started yet. The scheduler starts what
# it takes by the end of the loop it was requested in, so what is left when the
# next loop starts was refused, and a later start of the same command is not
# Tempo's.
_PENDING_BY_ROUTES: Dict[int, Any] = {}
# the schedulers that report to the two records above, each registered once,
# held weakly.
_WATCHED_SCHEDULERS: "weakref.WeakValueDictionary[int, Any]" = (
    weakref.WeakValueDictionary())


def _started_by_scheduler(command: Any) -> None:
    if _PENDING_BY_ROUTES.get(id(command)) is command:
        del _PENDING_BY_ROUTES[id(command)]
        _SCHEDULED_BY_ROUTES[id(command)] = command


def _forget_scheduled_by_route(command: Any) -> None:
    if _SCHEDULED_BY_ROUTES.get(id(command)) is command:
        del _SCHEDULED_BY_ROUTES[id(command)]


def _drop_pending_by_routes() -> None:
    _PENDING_BY_ROUTES.clear()


def _scheduled_by_routes(command: Any) -> bool:
    return _SCHEDULED_BY_ROUTES.get(id(command)) is command


# what a route command says of its start, the same in every binding
# (tests/fixtures/api/routeStart.json).
# the error a start's build that its start could not adopt fails the drive with.
START_BUILD_REJECTED = ("the runtime built for the start no longer matched the route, its"
                        " game pack or its alliance")
START_HELD_AFTER_S = 1.0
START_HELD = ("[Tempo] the route's start has waited 1 s for its runtime to be built;"
              " the robot holds at rest until it lands")
BUILD_FAILED = "[Tempo] the route's runtime could not be built ({error}); the drive fails"
# how long a warmed runtime's plans stand landed before its route builds a spare
# for the opposite alliance: a pick held this long is likely the one a match
# runs, and a pick changed sooner never builds one.
SPARE_AFTER_S = 1.0


def _failure_text(failure: BaseException) -> str:
    """what ``failure`` said, or ``unknown failure`` where it said nothing."""
    try:
        return str(failure) or "unknown failure"
    except Exception:  # noqa: BLE001 - a __str__ that raises says nothing
        return "unknown failure"


def _tick_fault_line(reason: str) -> str:
    """the line Java and C++ print for a tick fault."""
    return f"[Tempo] auto tick failed: {reason}; commanding zero and ending this route"


class TempoCommand(Command):
    """WPILib Command that drives a TempoAuto to completion.

    a command built by Setlist or Composer runs its hook commands as part of
    itself, the way a command group runs its members, and requires every hook
    command's subsystems as well as the drivetrain, so a hook cannot interrupt
    the route or the auto around it. A ``run_on_failure`` recovery outlives its
    route and runs in the auto; when the auto's steps finish with a recovery
    still running, the auto ends and schedules the recovery on its own, holding
    only its subsystems.

    the runtime factory's route is only known once it runs, so a command built
    directly requires the drivetrain alone and schedules its hook commands on
    their own; they end when the route ends, and a ``run_on_failure`` recovery
    outlives it. A hook that requires a subsystem this command holds is skipped
    with a console line."""

    def __init__(
        self,
        drive_subsystem: Any,
        pose_getter: Callable[[], Pose2d],
        pose_setter: Callable[[Pose2d], None],
        velocity_runner: Callable[[ChassisSpeeds], None],
        runtime_factory: Callable[[], TempoAuto],
        reset_policy: str = "authored",
        *, _clock=None, _scheduler=None,
    ) -> None:
        """a command that builds its route from ``runtime_factory`` as it
        initializes and drives it.

        :param drive_subsystem: the drive subsystem the command requires
        :param pose_getter: returns the robot's current field-frame pose each
            loop
        :param pose_setter: resets the robot's pose estimator
        :param velocity_runner: applies robot-relative ``ChassisSpeeds``; zero
            speeds stop the robot
        :param runtime_factory: builds the route runtime when the command
            initializes
        :param reset_policy: whether a run resets odometry to the route's start
            pose: ``"authored"`` as the route says, ``"force_reset"`` on every
            run, or ``"force_no_reset"`` never. Defaults to ``"authored"``
        :param _clock: a test seam: the clock the run reads, in seconds.
            Defaults to the robot timestamp
        :param _scheduler: a test seam: the scheduler the command reports to.
            Defaults to the commands2 scheduler

        :raises ValueError: for an unknown ``reset_policy``
        """
        super().__init__()
        self._pose_getter = pose_getter
        self._pose_setter = pose_setter
        from ._drive_output import DriveOutput
        self._velocity_runner = DriveOutput.wrap(velocity_runner)
        self._build_brake = None
        self._hold_constraints = lambda: Tempo.config().constraints
        self._hold_track_width = lambda: (Tempo.config().track_width_m
                                         if Tempo.config().is_differential() else 0.0)
        self._runtime_factory = runtime_factory
        self._drive_subsystem = drive_subsystem
        self._clock = _clock if _clock is not None else _wpi_compat.robot_timestamp
        self._scheduler = _scheduler if _scheduler is not None else _REAL_SCHEDULER
        # True once Tempo declared the route's hooks, which then run as part of
        # this command; False for a command built directly, which schedules them.
        self._inline_hooks = False
        # hooks this command scheduled on their own and ends with the route.
        self._scheduled_hooks: List[Any] = []
        # hooks and recoveries requested this tick, in order, scheduled once
        # the tick is over so no schedule lands in the middle of it.
        self._requested_schedules: List[Any] = []
        self._requested_hooks: List[Any] = []
        if reset_policy not in ("authored", "force_reset", "force_no_reset"):
            raise ValueError(f"unknown reset policy: {reset_policy}")
        self._reset_policy = reset_policy
        self._auto: Optional[TempoAuto] = None
        # what the run's first leg drove, once the core has decided it
        self._plan_source: Optional[str] = None
        self._ended = False
        self._live_gains = LiveGains()
        # the comparison of a warmed route with a settled config on the helper:
        # (warmed, config, task, inputs)
        self._comparison: Optional[tuple] = None
        # a throwaway run of Tempo's own (tempo._route_warmup): its start
        # leaves the autos robot code warms alone
        self._private = False
        # planning values that differ from the warmed runtime's, and the poll
        # they were first seen on; None while they match.
        self._settling_config = None
        self._settling_since_poll = 0
        # A runtime built while disabled (see warmup), adopted by the next
        # initialize() if its alliance still matches, and the build or warm-up
        # of one still in flight on a helper thread, whose result becomes the
        # ready runtime when the loop collects it. A runtime handed to a
        # warm-up belongs to it until it lands.
        self._ready_auto: Optional[TempoAuto] = None
        self._build: Optional[RouteBuild] = None
        # a runtime of the same route resolved for another alliance, built
        # while disabled with no plans, or the ready runtime an alliance change
        # set aside: (runtime, live start). An alliance change to its alliance
        # swaps it in, so the change builds nothing. The build of one still in
        # flight and the alliance it was asked for, and when the ready
        # runtime's plans were first seen landed, from which a spare is built
        # SPARE_AFTER_S later. Only a route whose factory builds one fixed
        # definition keeps a spare: a Setlist's (_fixed_route).
        self._spare: Optional[tuple] = None
        self._spare_build: Optional[RouteBuild] = None
        self._spare_wanted: Any = None
        self._spare_failed = False
        self._landed_since: Optional[float] = None
        self._fixed_route = False
        # the route has no start pose and starts wherever the robot is: each
        # runtime starts from the robot's pose the loop reads, the ready one
        # from the pose read as its build began.
        self._starts_at_live_pose = False
        # a leg reads its target from a supplier as each run starts, on the
        # loop: the runtime is built then, never ahead.
        self._reads_targets_at_start = False
        # the drivetrain's measured robot-relative speeds, read before each
        # tick and handed to the route; None reports nothing.
        self._measured_speeds: Optional[Callable[[], Any]] = None
        # the runtime the loop made as a start began, kept when its supplier failed.
        self._failed_start = None
        # the team callback a start is calling, left set by one that raises,
        # and the one a kept start failure names
        self._start_callback: Optional[str] = None
        self._failed_callback: Optional[str] = None
        # _start_run is under way, so its runtime is the failed start's
        self._starting_run = False
        # this start has readied its live runtime, once.
        self._live_prepared = False
        # the error of the start's second missed build (failed, or not
        # adoptable), and the route it left, until the start fails the drive
        # with it.
        self._build_failure = None
        # how many builds the start under way asked for missed.
        self._start_misses = 0
        # when a Setlist join began holding at rest for this route's runtime,
        # and whether it said so.
        self._join_held_since: Optional[float] = None
        self._join_held_said = False
        # when the start under way began holding, and whether it said so.
        self._pending_since = 0.0
        self._start_held_said = False
        # a run of this command has started: its auto plans nothing more ahead
        # of it.
        self._started_in_run = False
        self._ready_live_start: Optional[_Pose] = None
        self._build_live_start: Optional[_Pose] = None
        # the build in flight is the one a start asked for, and the runtime it
        # lands is the one that start runs: it was built from the inputs the
        # start's loop captured.
        self._build_for_start_flag = False
        self._warmed_for_start = False
        # whether the ready runtime's plans are asked for (its first plan
        # landed, for a route from its authored start, and its later legs'
        # asked for), and when the last warm-up that had not done so finished,
        # so the loop asks again about every second.
        self._warm_planned: bool = False
        # whether every plan asked for had landed when a warm-up last read the
        # progress
        self._warm_landed = False
        # whether the warm-up is still to read which of the ready runtime's
        # plans found no route: one has landed unplanned since it last read, or
        # the last plan landed while a run asked ahead of this route's start
        self._no_route_check_due = False
        # whether this warm-up is a running auto's, asking ahead of this
        # route's start on an enabled loop, where nothing is read or printed
        self._planning_ahead_of_start = False
        self._warm_attempt_ended: float = 0.0
        # the plan counts the running warm-up read from the core, which its own
        # pre-plan report takes in place of a second read; None outside a
        # warm-up and once taken.
        self._warm_counts: Optional[Tuple[int, int]] = None
        # the warmed runtime whose first loop's logging was built ahead
        self._log_previewed: Optional[TempoAuto] = None
        # the last failure a background build reported, so a route that cannot
        # be built is said once.
        self._warm_failure: Optional[str] = None
        # from initialize to end, whether the scheduler runs this command or a
        # larger command does.
        self._running: bool = False
        # initialize found the runtime's build in flight: the run starts on the
        # first execute after it lands.
        self._start_pending: bool = False
        # whether the loop waits for a build in flight rather than start the
        # run when it lands, in place of what the planning mode decides
        # (_waits_for_builds); None for the planning mode's.
        self._waits_for_builds_override: Optional[bool] = None
        # the alliance a Setlist mixing blue and red routes resolves where the
        # alliance source answers neutral, as its runtimes resolve it; None, or
        # a None answer, where there is none.
        self._alliance_fallback: Optional[Callable[[], Any]] = None
        self._adopted_warm: bool = False
        self._start_time_s: float = 0.0
        # the route itself is over (completed, cancelled or interrupted); a
        # standalone command can still be running the recoveries it started.
        self._route_done: bool = False
        # the run of the auto this route is a step of, and whether this
        # route's last leg ends on a static heading. None when the command runs
        # on its own, in which case it keeps its own run for its recoveries.
        self._shared_run: Optional[AutoRun] = None
        self._static_exit_heading: bool = True
        # the last leg's arrive_within, None where it keeps the configured
        # default.
        self._exit_translation_tolerance_m: Optional[float] = None
        self._exit_rotation_tolerance_rad: Optional[float] = None
        self._own_run: Optional[AutoRun] = None
        # told when a leg of this run fails; None when nothing listens.
        self._leg_failure_listener: Optional[Callable[[], None]] = None
        # skipped plus missed legs seen so far this run, for the listener.
        self._leg_failures_seen = 0
        # hook commands this route is running, and those started this tick,
        # whose first execute is the next tick, as it would be for a scheduled
        # command.
        self._running_hooks: List[Any] = []
        self._started_hooks: List[Any] = []
        # the run_before/run_after hook the current blocking phase waits for,
        # and those written after it, which start one at a time in written
        # order as each before them ends.
        self._active_blocking: List[Any] = []
        self._queued_blocking: List[Any] = []
        # whether the latest run's last leg failed.
        self._last_leg_failed = False
        # whether the latest run ended as it started, with no runtime to drive.
        self._failed_at_start = False
        # the arrive_with command driving the leg handed to it, the leg it was
        # handed, and whether it has initialized: it starts on the first loop
        # the route sends the drivetrain nothing, so the two never drive on
        # one loop.
        self._arrival: Optional[Any] = None
        self._arrival_segment: int = -1
        self._arrival_initialized: bool = False
        # whether the route sent the drivetrain its command this loop.
        self._route_wrote: bool = False
        self._fail_case_segment_index: int = -1
        self._fail_case_fired: bool = False
        # set when the core refused a tick or a custom controller raised in
        # one. The run is over from that tick on: the chassis is commanded to
        # rest and isFinished() reports done, so the scheduler ends the command
        # instead of it driving on a fault.
        self._faulted: bool = False
        self._tick_count: int = 0
        # the robot clock the current tick read, which the live config polls on.
        self._tick_clock_s: float = 0.0
        # what this run hands the logging consumers; None when nothing consumes.
        self._route_log: Optional[RouteLog] = None
        # set while _end_early() ends the run.
        self._ending_early = False
        # which of its auto's routes this one is, counting from 0, for the
        # logged state.
        self._step: int = 0
        # how many skipped legs have already been announced on the console, so
        # the report is one line per leg rather than one line per tick.
        self._reported_skipped_legs: int = 0
        # the motion the route before this one in a Setlist left the robot
        # with, field-frame (vx, vy, omega), which the next run starts from;
        # None to start at rest.
        self._flow_entry: Optional[tuple] = None
        # what the latest run left the robot doing as it ended moving into
        # the next drive, (vx, vy, omega, handover distance); None where it
        # ended at rest or still runs.
        self._flow_left: Optional[tuple] = None

        self.addRequirements(drive_subsystem)

    def _set_step(self, step: int) -> None:
        """this route is step ``step`` of its auto, counting from 0, for the
        logged state."""
        self._step = step

    def _auto_name(self) -> str:
        """the name of the auto this route runs in: its run's, else its own."""
        run = self._shared_run
        name = run.auto_name if run is not None else None
        return name if name is not None else self.getName()

    def _require_hooks(self, hooks) -> "TempoCommand":
        """run the route's hooks as part of this command and require the
        subsystems of every one of them, so the scheduler and any group this
        command joins treat them as its own."""
        self._inline_hooks = True
        for hook in hooks:
            requirements = _requirements(hook)
            if requirements:
                self.addRequirements(*requirements)
        return self

    def _in_run(self, run: AutoRun, static_exit_heading: bool,
                exit_translation_tolerance_m: Optional[float] = None,
                exit_rotation_tolerance_rad: Optional[float] = None) -> "TempoCommand":
        """run as a step of ``run``: count ``Condition.match_time`` from the
        moment that auto started, hand recoveries that outlive this route to
        it, and when the route ends report whether its last leg ends on a
        static heading and the arrival tolerance that leg accepts, None where
        it keeps the configured default."""
        self._shared_run = run
        self._static_exit_heading = static_exit_heading
        self._exit_translation_tolerance_m = exit_translation_tolerance_m
        self._exit_rotation_tolerance_rad = exit_rotation_tolerance_rad
        return self

    def _set_reset_policy(self, policy: str) -> None:
        """how the next run treats odometry: a Setlist route step decides as
        its drive starts whether it is the first route of its auto to start."""
        if policy not in ("authored", "force_reset", "force_no_reset"):
            raise ValueError(f"unknown reset policy: {policy}")
        self._reset_policy = policy

    def _on_leg_failure(self, listener: Optional[Callable[[], None]]) -> None:
        """call ``listener`` each time a leg of a run fails: the
        stall-or-deadline watchdog fires, the core fires a leg's fail case, or
        a leg is skipped or ends outside its arrival tolerance."""
        self._leg_failure_listener = listener

    # the commands a Setlist run's step runs itself, and where the core's
    # starts and ends of them go.
    _step_owned: tuple = ()
    _step_sink: Optional[Callable[[Any, bool], None]] = None

    def _step_hooks(self, owned: Sequence[Any],
                    sink: Callable[[Any, bool], None]) -> "TempoCommand":
        """hand the core's starts and ends of ``owned``, a Setlist run's own
        state triggers and run_while commands, to ``sink``: the run's step runs
        them across its connecting drive and its route."""
        self._step_owned = tuple(owned)
        self._step_sink = sink
        return self

    def _runs_hook(self, command: Any) -> bool:
        """whether ``command`` runs as one of this route's hooks, here or in
        its run."""
        return self._hook_running(command)

    def _hook_blocker_for(self, incoming: Any) -> Optional[Any]:
        """the running hook of this route that refuses to give way to
        ``incoming``, or None."""
        return self._hook_blocker(incoming) if self._inline_hooks else None

    def _claim_hooks_for(self, incoming: Any) -> None:
        """interrupt this route's hooks that are ``incoming`` or share a
        subsystem with it."""
        if self._inline_hooks:
            self._claim_hooks(incoming)

    def _upcoming_start(self) -> Optional[_Pose]:
        """the runtime-frame start of the route this command will run next,
        building its runtime ahead of initialize() when none is waiting. The
        next initialize adopts that runtime. None while a build is in flight in
        the robot planning mode: the urgent helper builds it, and the caller
        asks again on a later loop. Anything that raises is kept for the
        route's own start, which fails the drive: this answers None and
        ``_start_failed`` True."""
        self._start_callback = None
        try:
            return self._read_upcoming_start()
        except Exception as failure:  # noqa: BLE001 - it fails this drive alone
            self._keep_start_failure(failure)
            return None

    def _upcoming_start_ahead(self) -> Optional[_Pose]:
        """``_upcoming_start`` asked ahead of this route's turn: what raises
        answers None, and the join asks again when the route's turn comes."""
        self._start_callback = None
        try:
            return self._read_upcoming_start()
        except Exception:  # noqa: BLE001 - the route's own join reports it
            self._start_callback = None
            return None

    def _read_upcoming_start(self) -> Optional[_Pose]:
        if not self._ready_to_start():
            return None
        if self._ready_auto is None:
            # the replay planning mode, where a loop waits for what it needs:
            # the runtime is built here.
            made = self._runtime_factory()
            try:
                if made._awaits_live_start():
                    live = self._live_pose()
                    made._start_from(live)
                    self._ready_live_start = live
            except BaseException:
                made.close()
                raise
            self._ready_auto = made
            self._warm_planned = False
        return self._ready_auto._runtime_start_pose()

    def _live_start(self) -> Optional[_Pose]:
        """the robot's pose where the route starts at it, else None."""
        return self._live_pose() if self._starts_at_live_pose else None

    def _live_pose(self) -> _Pose:
        return as_pose(self._calling("pose callback", self._pose_getter))

    def _calling(self, callback: str, call: Callable[..., Any], *args: Any) -> Any:
        """``call`` a team callback a start depends on. One that raises leaves
        its name in ``_start_callback``, so the failed start can say which."""
        self._start_callback = callback
        answer = call(*args)
        self._start_callback = None
        return answer

    def _join_pose(self) -> Optional[_Pose]:
        """the robot's pose for a Setlist join deciding this route's start. A
        callback that raises fails the start: this answers None and
        ``_start_failed`` True."""
        try:
            return self._live_pose()
        except Exception as failure:  # noqa: BLE001 - it fails this drive alone
            self._keep_start_failure(failure)
            return None

    def _ready_to_start(self) -> bool:
        """collect the build this command started, and say whether a start can
        go ahead now: False while a build is in flight in the robot planning
        mode, which then moves to the urgent helper, and True once the ready
        runtime is one the start can adopt. A runtime built ahead of the start
        is adopted only for the live alliance and the same game pack, and
        unless a comparison on the helper found its route different from what
        the active config builds; any other is closed. One nothing has compared
        yet starts as built. Where nothing is left to adopt,
        the urgent helper builds the runtime when the loop does not wait, and
        the loop builds it in the replay planning mode."""
        # a finished rebuild goes in first; one still in flight never holds a
        # start, and applies to the next route built
        _live_config.land()
        while self._build is not None:
            if self._build.landed():
                result = self._build.take()
            elif self._waits_for_builds:
                result = self._build.join()
            else:
                self._build.hurry()
                return False
            failed_route = result.auto
            for_start = self._build_for_start_flag
            if self._land(result):
                break
            if not for_start:
                continue
            # the start's own build failed: a second miss fails the drive
            # (_fail_build), and a first builds again
            failure = result.failure
            if not self._start_build_missed(
                    f"{type(failure).__name__}: {failure}", failed_route):
                return False
            if self._reads_targets_at_start:
                # its targets are read on the loop as the runtime is made
                # again (_prepare_live_start), never by the factory
                self._live_prepared = False
                break
            self._build_for_start()
            return False
        # a runtime built for the start meets the same checks as any other: the
        # alliance or the config can change while it is built.
        if self._ready_auto is not None:
            replan = not self._adoptable(self._ready_auto, starting=True)
            if replan:
                # a limit, tolerance, gap or the game pack changed after the
                # warm-up and before the start, too late for the warm-up's
                # debounce: the run starts on the new values.
                _console.say("[Tempo] limits changed since the auto was prepared; preparing it again",
                      file=sys.stderr)
                self._settling_config = None
            if replan or not self._ready_auto.warm_consistent():
                stale = self._ready_auto
                self._ready_auto = None
                self._warm_planned = False
                stale.close()
                if self._warmed_for_start:
                    self._warmed_for_start = False
                    # the start's own build is not adoptable: a second miss
                    # fails the drive, and a first builds again
                    if not self._start_build_missed(START_BUILD_REJECTED, stale):
                        return False
                    if self._reads_targets_at_start:
                        self._live_prepared = False
        # a route that reads a supplied target as it starts has its runtime
        # readied by the start itself (_prepare_live_start), from what it reads
        # on the loop.
        if (self._ready_auto is None and not self._waits_for_builds
                and (not self._reads_targets_at_start or self._live_prepared)):
            # the loop never builds a route: the urgent helper does, and the
            # start goes ahead on the first loop after it lands.
            self._build_for_start()
            return False
        return True

    def _start_build_missed(self, error: str, route: Any) -> bool:
        """count a build the start asked for that failed or that it could not
        adopt: True while the start builds again, False on the second miss,
        which leaves ``error`` and ``route`` for _fail_build."""
        self._start_misses += 1
        if self._start_misses < 2:
            return True
        self._build_failure = (error, route)
        return False

    def _build_for_start(self) -> None:
        """build the runtime the start under way runs on the urgent helper."""
        self._build_live_start = self._live_start()
        self._build = RouteBuild.urgent(
            self._runtime_factory, self._live_alliance(), self._reset_policy,
            self._build_live_start)
        self._build_for_start_flag = True

    @property
    def _waits_for_builds(self) -> bool:
        """whether the loop waits for a build in flight: where the planning
        mode has a tick wait for each plan it needs
        (:func:`tempo._background.loop_waits`), read as the active config says
        now. A test assigns it to decide in its place."""
        forced = self._waits_for_builds_override
        return forced if forced is not None else _background.loop_waits()

    @_waits_for_builds.setter
    def _waits_for_builds(self, waits: bool) -> None:
        self._waits_for_builds_override = waits

    def _adoptable(self, warmed: TempoAuto, starting: bool = False) -> bool:
        """whether a start can adopt ``warmed``, a runtime built ahead of it:
        built on the active game pack, under the background planning the
        active config states, from the route the factory would build now. A
        route with no start pose is serialized only as a run names the robot's
        pose; the start compares that pose itself (_prepare_live_start), and
        the runtime is compared by the planning values of the config it was
        built under."""
        built_pack = warmed._built_pack() if warmed._built_pack is not None else None
        if not Tempo.is_ready():
            return built_pack is None and _live_config.same_route_inputs(
                warmed._built_config, None)
        if built_pack is not Tempo.pack():
            return False
        config = Tempo.config()
        if warmed._built_config is config:
            return True
        # on a real robot an unstated and a stated True setting both name the
        # robot mode, which the serialized route alone cannot tell apart.
        if not _planning_mode.adopts(_planning_mode.stated(warmed._built_config),
                                     _planning_mode.stated(config)):
            return False
        # a route with no start pose, or one whose targets the start read, is
        # built from what the loop read as it started, which the factory
        # cannot build again: its runtime is compared by the config.
        if (warmed._start_pose is None or not warmed._was_built()
                or self._reads_targets_at_start):
            return _live_config.same_route_inputs(warmed._built_config, config)
        if starting and not self._waits_for_builds:
            # a start never serializes a route to decide: a runtime nothing has
            # compared with this config starts as built, and the new values
            # reach the next route built
            held = self._comparison
            found = (None if held is None or held[0] is not warmed or held[1] is not config
                     else self._verdict(held))
            return found is None or found
        now = self._runtime_factory()
        if now._start_pose is None:
            return _live_config.same_route_inputs(warmed._built_config, config)
        if not now._builds_as(warmed):
            return False
        # the same route under a rebuilt config: the next check takes the
        # identity path instead of comparing again.
        warmed._built_config = config
        return True

    def _land(self, result) -> bool:
        """take in a build that landed: its runtime becomes the ready one. A
        failure closes what the build made, is said once, and returns False."""
        for_start = self._build_for_start_flag
        # a runtime built with no plans asks for them on the next warm-up,
        # without the pause between attempts that did ask.
        unplanned = self._build is not None and not self._build.asks_for_plans()
        self._build = None
        self._warm_landed = False
        self._build_for_start_flag = False
        self._landed_since = None
        self._spare_failed = False
        self._warm_attempt_ended = time.monotonic() - (1.0 if unplanned else 0.0)
        if result.failure is not None:
            if result.auto is not None:
                result.auto.close()
            self._ready_auto = None
            self._warm_planned = False
            failure = result.failure
            text = f"{type(failure).__name__}: {failure}"
            if text != self._warm_failure:
                self._warm_failure = text
                _console.say(f"[Tempo] warm-up of a route failed: {text}", file=sys.stderr)
            return False
        self._warm_failure = None
        if result.auto is not None:
            self._ready_auto = result.auto
            self._ready_live_start = self._build_live_start
            self._warm_planned = result.planned
            self._warmed_for_start = for_start
            self._no_route_check_due = not result.planned
        return True

    def _report_no_route(self) -> None:
        """print, once each, the ready runtime's plans that found no route
        (``tests/fixtures/api/noRouteWarning.json``)."""
        if self._ready_auto is None:
            return
        for line in self._ready_auto._no_route_lines(self._auto_name()):
            _console.say(line, file=sys.stderr)

    def _upcoming_flipped(self) -> bool:
        """whether the route _upcoming_start prepared runs mirrored."""
        return self._ready_auto is not None and self._ready_auto.is_flipped

    def _plans_due_ahead(self) -> bool:
        """whether this route, which its running auto has yet to reach, still
        has plans to ask for: its runtime is being built, or was built with its
        plans unasked, or holds plans that have yet to land, as when the robot
        is enabled before the warm-up has landed. A later leg that starts where
        the leg before it ends is asked for only once that leg's plan lands,
        which reading the progress takes in, so the route is asked until every
        plan has landed. Reads no native state: the last warm-up's reading
        stands. Mirrors Java ``RouteCommand.plansDueAhead``."""
        if self._started_in_run or self._reads_targets_at_start or self._waits_for_builds:
            return False
        return (self._build is not None or self._ready_auto is None
                or not self._warm_planned or not self._warm_landed)

    def _plan_ahead_of_start(self) -> bool:
        """ask for those plans as the warm-up would have, while the auto
        drives the routes before this one: take in a build that landed, and
        hand the helper below the loop the plan requests the start stopped.
        Returns whether more is left to ask for."""
        if not self._plans_due_ahead():
            return False
        # the robot is driving the routes before this one: where it stands now
        # is not where this route starts
        self._planning_ahead_of_start = True
        try:
            self._warmup_here()
        finally:
            self._planning_ahead_of_start = False
        return self._plans_due_ahead()

    def _holds_warmup(self) -> bool:
        """whether a warm-up left a runtime, or a build of one, for the next
        run."""
        return self._build is not None or self._ready_auto is not None

    def _take_warmup(self, other: "TempoCommand") -> None:
        """take over the runtime, or the build of one, that the warm-up of
        ``other`` left for its next run, where this command holds none:
        ``other`` is the same route of the same auto compiled for another
        root, so what it built is what this command would have. Mirrors Java
        ``RouteCommand.takeWarmup``."""
        if (self._running or other._running or self._holds_warmup()
                or not other._holds_warmup()):
            return
        self._ready_auto, other._ready_auto = other._ready_auto, None
        self._build, other._build = other._build, None
        self._ready_live_start, other._ready_live_start = other._ready_live_start, None
        self._build_live_start, other._build_live_start = other._build_live_start, None
        self._warm_planned, other._warm_planned = other._warm_planned, False
        self._warm_landed, other._warm_landed = other._warm_landed, False
        self._warm_attempt_ended = other._warm_attempt_ended
        self._warmed_for_start, other._warmed_for_start = other._warmed_for_start, False
        self._build_for_start_flag, other._build_for_start_flag = (
            other._build_for_start_flag, False)

    def _discard_upcoming(self) -> None:
        """close a runtime built ahead of a run that will not come, releasing
        its handle. A build in flight is dropped without waiting: queued work
        never runs, and running work closes what it built on its own
        thread."""
        self._drop_comparison()
        self._build_brake = None
        self._build_for_start_flag = False
        self._warmed_for_start = False
        self._build_failure = None
        self._failed_callback = None
        if self._build is not None:
            dropped = self._build
            self._build = None
            dropped.discard()
        if self._ready_auto is not None:
            discarded = self._ready_auto
            self._ready_auto = None
            discarded.close()
        self._drop_spare()
        # a registered auto's route left with nothing built is built again
        # ahead of its next pick (_refresh_prebuilt)
        from .. import _auto_registry
        _auto_registry.refresh_due()

    def _prebuild(self, between_loops: bool = False) -> None:
        """build the runtime of the next run on the background helper, with
        no plans, when nothing is built or being built for it: a registered
        auto's routes as Tempo is configured, so a start nobody warmed adopts a
        runtime instead of waiting for one. Only where the loop does not wait
        for builds, since a replay loop builds what it needs as it starts. A
        route that starts at the robot's pose or reads its targets as it
        starts is built as it starts, from what the loop reads then.
        ``between_loops`` starts the build only once a robot loop has ended
        with room for it before the next (``_background.submit_between_loops``)."""
        if (self._running or self._build is not None or self._ready_auto is not None
                or not self._builds_ahead()):
            return
        self._build = RouteBuild.unplanned(
            self._runtime_factory, self._live_alliance(), self._reset_policy,
            between_loops)

    def _builds_ahead(self) -> bool:
        """whether this route builds its runtime ahead of a run with no plans:
        not where the loop waits for builds, nor for a route built from what
        the loop reads as it starts, nor before Tempo is configured."""
        return not (self._waits_for_builds or self._starts_at_live_pose
                    or self._reads_targets_at_start or not Tempo.is_ready())

    def _refresh_prebuilt(self) -> bool:
        """build again, with no plans, the runtime of a registered auto's route
        that no warm-up holds: one its warm-up dropped (an auto deselected
        for STALE_EPOCHS loops, another auto starting) or one built ahead for
        an alliance since changed, which is closed. A pick of the auto then
        asks only for plans, as its first pick did, and hands no build to the
        helper. Returns whether a build was handed over; the caller hands over
        one per loop, while the helpers are idle."""
        if self._running or self._scheduler.is_scheduled(self) or not self._builds_ahead():
            return False
        build = self._build
        if build is not None:
            # a build with no plans that landed and no warm-up took is taken
            # in here, so its alliance is checked as a ready runtime's is; a
            # failure stays for the auto's pick to report
            if not build.landed() or build.asks_for_plans() or build.failed():
                return False
            self._land(build.take())
        stale = self._ready_auto
        if stale is not None:
            if self._warm_planned or stale.warm_consistent():
                return False
            self._ready_auto = None
            _background.release(stale.close)
        self._prebuild(between_loops=True)
        return self._build is not None

    def _say_start_held(self) -> None:
        """say once that the start under way has held at rest for
        START_HELD_AFTER_S waiting for its runtime."""
        if (not self._start_held_said
                and time.monotonic() - self._pending_since >= START_HELD_AFTER_S):
            self._start_held_said = True
            _console.say(START_HELD, file=sys.stderr)

    def _stop_output(self) -> None:
        """Release the drivetrain with zero when a pending step ends."""
        self._build_brake = None
        from .._geometry import _Speeds
        self._velocity_runner(out_speeds(_Speeds.ZERO))

    def _hold_at_rest(self, flow: Optional[tuple] = None) -> tuple:
        """Slow within the upcoming leg's limits while its runtime builds,
        from ``flow`` (field vx, vy and turn rate) where nothing measured or
        sent gives the chassis's motion. Returns the field vx, vy and turn
        rate it commanded."""
        from ._drive_output import BuildBrake
        if self._build_brake is None:
            self._build_brake = BuildBrake()
        motion = self._velocity_runner.last
        if motion is None and self._measured_speeds is not None:
            measured = self._calling("measured speeds callback", self._measured_speeds)
            motion = as_speeds(measured) if measured is not None else None
        if motion is not None and not all(math.isfinite(v) for v in (
                motion.vx_mps, motion.vy_mps, motion.omega_rad_ps)):
            motion = None
        pose = self._calling("pose callback", self._pose_getter)
        heading = as_pose(pose).heading_rad if pose is not None else math.nan
        if motion is None and flow is not None and all(
                math.isfinite(v) for v in (flow[0], flow[1], flow[2], heading)):
            from .._geometry import _Speeds
            cos, sin = math.cos(heading), math.sin(heading)
            motion = _Speeds(flow[0] * cos + flow[1] * sin, -flow[0] * sin + flow[1] * cos,
                             flow[2])
        if motion is None:
            from .._geometry import _Speeds
            motion = _Speeds.ZERO
        command = self._build_brake.step(
            self._clock(), as_pose(pose).heading_rad if pose is not None else math.nan, motion,
            self._hold_constraints(), Tempo.config(), self._hold_track_width())
        self._calling("drive output callback", self._velocity_runner, command)
        braked = as_speeds(command)
        if not math.isfinite(heading):
            return (0.0, 0.0, 0.0)
        cos, sin = math.cos(heading), math.sin(heading)
        return (braked.vx_mps * cos - braked.vy_mps * sin,
                braked.vx_mps * sin + braked.vy_mps * cos, braked.omega_rad_ps)

    def _hold_for_join(self, flow: Optional[tuple] = None) -> tuple:
        """slow to rest while a Setlist join waits for this route's runtime,
        from the motion ``flow`` names where the route before ended moving
        into this one (``_hold_at_rest``), and say once, as a pending start
        does, that it has held for START_HELD_AFTER_S. Returns the field vx,
        vy and turn rate it commanded. A hold that raises fails the start: it
        commands nothing more and ``_start_failed`` answers True."""
        self._start_callback = None
        try:
            braked = self._hold_at_rest(flow)
        except Exception as failure:  # noqa: BLE001 - it fails this drive alone
            if self._start_callback is None:
                self._start_callback = "hold at rest"
            self._keep_start_failure(failure)
            return (0.0, 0.0, 0.0)
        now = time.monotonic()
        if self._join_held_since is None:
            self._join_held_since = now
        elif (not self._join_held_said
                and now - self._join_held_since >= START_HELD_AFTER_S):
            self._join_held_said = True
            _console.say(START_HELD, file=sys.stderr)
        return braked

    def _hurry_build(self) -> None:
        """the run of the auto this route belongs to has started: a build
        still in flight for it moves to the urgent helper."""
        if self._build is not None and not self._build.landed():
            self._build.hurry()

    def _planned_exit(self) -> Optional[tuple]:
        """where the running route's last plan hands the robot to the next
        drive, (x, y, heading, vx, vy, omega) in the runtime frame, or None."""
        if self._auto is None or self._route_done:
            return None
        return self._auto._planned_exit()

    def _expect_entry(self, state: tuple) -> bool:
        """have the runtime the next run starts on plan its first leg ahead
        from ``state``, where the drive before it plans to hand the robot
        over. False while that runtime is still being built, so a later loop
        asks again."""
        if self._running or self._starts_at_live_pose or self._reads_targets_at_start:
            return False
        if self._upcoming_start_ahead() is None or self._ready_auto is None:
            return False
        return self._ready_auto._expect_entry(state)

    def _settle_warmup_for_testing(self) -> None:
        """wait for the build or warm-up in flight and take it in, without
        hurrying it."""
        if self._build is not None:
            self._land(self._build.settle())

    @property
    def _warmed_auto(self) -> Optional[TempoAuto]:
        """the runtime built ahead of a run, once the build its warm-up
        started has finished: the seam a test reads, which waits for the
        background work rather than hurry it."""
        self._settle_warmup_for_testing()
        return self._ready_auto

    def _reference_now(self) -> Optional[_Pose]:
        """the reference pose the route is tracking now, or None when it is
        not driving."""
        if self._auto is None or self._route_done:
            return None
        return self._auto._expected_pose(self._clock() - self._start_time_s)

    def warmup(self) -> None:
        """Build the runtime and its plans while disabled. Does nothing when
        already warm and the alliance has not changed, or while running,
        whether scheduled or inside a larger command. Only a routine that drives
        from its authored start plans its first leg here; a first leg from the live
        pose cannot be precomputed. Every later leg whose start the route fixes
        is planned too, so a run driven as authored plans none of them
        (:meth:`warm_progress`). A command robot code stops warming, such as an
        auto deselected on the chooser, frees what its warm-up built once 50
        disabled loops have warmed other commands and not it, and builds it
        again when it is warmed again; one auto starting frees the others'.

        the runtime is built, and its plan made, on a helper thread; a call
        only starts that work, or takes in what it finished, so the loop that
        calls it pays a field read and at most a hand-off. The alliance the
        runtime resolves its frame against is read here, on the loop. The first
        ``initialize()`` after the work finished adopts the runtime. One that
        comes sooner never waits for it on a robot: the build moves to the
        urgent helper and the run starts on the first loop after it lands.
        Where the loop waits for the work it needs
        (:func:`tempo._background.loop_waits`), it waits, as a replay tick
        waits for each plan, and so does this warm-up: it builds and plans on
        the calling loop."""
        # a live run holds its own runtime; one built now would wait behind it.
        if self._running or self._scheduler.is_scheduled(self):
            return
        _loop_priority.check_once()
        _warm_selection.warming(self)
        _live_config.poll(self._clock())
        try:
            self._warmup_here()
            _route_log.pre_plan(self.getName(), self)
        finally:
            self._warm_counts = None

    def _preview_log(self) -> None:
        """once the warmed runtime's first plan has landed, build what its
        run's first loop hands the logging consumers (:func:`_route_log.preview`),
        once per runtime."""
        auto = self._ready_auto
        counts = self._warm_counts
        if (auto is None or counts is None or counts[0] < 1
                or auto is self._log_previewed):
            return
        self._log_previewed = auto
        _route_log.preview(auto)

    def _warmup_here(self) -> None:
        """:meth:`warmup` without counting as a command robot code warms: a
        Setlist's warm-up of its own routes."""
        if (self._running or self._scheduler.is_scheduled(self)
                or self._reads_targets_at_start):
            return
        # where the loop waits for what it needs, the warm-up builds and plans
        # on this loop.
        waits = self._waits_for_builds
        self._take_spare()
        if self._build is not None:
            if self._build.landed():
                self._land(self._build.take())
            elif waits:
                self._land(self._build.settle())
            else:
                # a build ahead of the run with no plans, a registered auto's,
                # asks for them now, so they land with the runtime rather than
                # a loop after it.
                self._build.ask_for_plans()
                return
        if (self._ready_auto is None and self._warm_failure is not None
                and not self._warm_retry_due()):
            return
        if self._ready_auto is not None and self._planning_settled(self._ready_auto):
            # a limit, tolerance or gap changed while disabled and has held:
            # plan again with it.
            _console.say("[Tempo] limits changed while disabled; preparing the auto again",
                         file=sys.stderr)
            stale = self._ready_auto
            self._ready_auto = None
            self._warm_planned = False
            _background.release(stale.close)
            self._drop_spare()
        if self._ready_auto is not None:
            if self._ready_auto.warm_consistent():
                # a first plan that found no route never counts as planned, so
                # it is read as each attempt that leaves the runtime unplanned lands
                if self._no_route_check_due and not self._planning_ahead_of_start:
                    self._no_route_check_due = False
                    self._report_no_route()
                # a runtime whose junctions a worker is still negotiating takes
                # its plans on a later warmup; a warmed one needs nothing
                if not self._warm_planned and self._warm_retry_due():
                    target = self._ready_auto
                    self._ready_auto = None
                    self._build_live_start = self._ready_live_start
                    self._build = RouteBuild.plan(
                        target, self._runtime_factory, self._live_alliance(),
                        self._reset_policy)
                    if waits:
                        self._land(self._build.settle())
                    return
                # a route that may start its run and keeps the robot's own
                # pose has its first leg planned from where the robot rests
                # too, whether or not its authored start has a route: on every
                # loop this command holds the runtime, which a helper asking
                # again for the authored plan holds meanwhile. Where the loop
                # waits for its plans the core plans nothing from the pose,
                # and a runtime with no first plan would plan in place.
                warmed = self._ready_auto
                if ((self._warm_planned or not waits)
                        and not self._planning_ahead_of_start):
                    policy = self._reset_policy
                    if warmed._pose_policy != policy:
                        warmed._pose_policy = policy
                        warmed._pose_wanted = _route_build.warms_from_live_pose(
                            policy, warmed)
                    if warmed._pose_wanted and warmed._pose_due():
                        # a getter with no pose to give yet plans nothing from it
                        reported = self._pose_getter()
                        if reported is not None:
                            x_m, y_m, heading_rad = pose_numbers(reported)
                            warmed._warm_from_step(x_m, y_m, heading_rad, self._clock)
                if self._warm_planned:
                    # a later leg that starts from where the leg before it ends
                    # is asked for once that leg's plan lands, which reading the
                    # progress takes in
                    self._warm_counts = self._ready_auto._warm_progress()
                    counts = self._warm_counts
                    landed = counts is not None and counts[0] == counts[1]
                    # the later legs' plans are read once, as the last one
                    # lands; a run asking ahead of this route's start leaves
                    # the read to the next warm-up of a robot that is disabled
                    # again
                    if landed and not self._warm_landed:
                        if self._planning_ahead_of_start:
                            self._no_route_check_due = True
                        else:
                            self._report_no_route()
                    self._warm_landed = landed
                    self._build_spare(self._warm_counts)
                    self._preview_log()
                return
            # a rebuild costs seconds on the RIO. Repeated prints with the same
            # alliances mean the consistency check is flapping, which shows up
            # as re-warm churn while disabled.
            _console.say("[Tempo] warm runtime discarded: resolved alliance changed",
                  file=sys.stderr)
            stale = self._ready_auto
            self._ready_auto = None
            self._warm_planned = False
            if self._set_aside(stale):
                return
        if not waits and _route_build.constructing():
            # another route's build has yet to make its runtime: this one is
            # handed over on a later warm-up, so no loop carries two.
            return
        self._build_live_start = self._live_start()
        self._build = RouteBuild.ahead(
            self._runtime_factory, self._live_alliance(), self._reset_policy,
            self._build_live_start)
        if waits:
            self._land(self._build.settle())

    def _keeps_spare(self) -> bool:
        """whether this route keeps a runtime for another alliance: one whose
        factory builds a fixed definition, so a runtime built earlier is the
        runtime a build now would make; not where the loop waits for its
        builds, nor for a route built from what the loop reads as it
        starts."""
        return self._fixed_route and not (
            self._waits_for_builds or self._starts_at_live_pose or self._reads_targets_at_start)

    def _set_aside(self, stale: TempoAuto) -> bool:
        """an alliance change left ``stale``, the ready runtime, resolved for
        the alliance before it. The spare becomes the ready runtime where it
        resolves the live alliance and a start could adopt it, and ``stale``
        becomes the spare. Returns whether the spare was swapped in; where it
        was not, the caller builds the ready runtime."""
        spare, self._spare = self._spare, None
        if self._spare_build is not None:
            self._spare_build.discard()
            self._spare_build = None
        self._spare_failed = False
        self._landed_since = None
        if not self._keeps_spare():
            _background.release(stale.close)
            if spare is not None:
                _background.release(spare[0].close)
            return False
        swapped = (spare is not None and not spare[0]._closed
                   and spare[0].warm_consistent() and self._adoptable(spare[0]))
        if spare is not None and not swapped:
            _background.release(spare[0].close)
        self._spare = (stale, self._ready_live_start)
        if not swapped:
            return False
        # the swapped-in runtime asks for its plans now, as a rebuilt one
        # would, and lands as a build does: until they stand it reports itself
        # not warmed.
        target, self._ready_live_start = spare
        self._build_live_start = self._ready_live_start
        self._build = RouteBuild.plan(
            target, self._runtime_factory, self._live_alliance(), self._reset_policy)
        return True

    def _build_spare(self, counts: Optional[tuple]) -> None:
        """build, on the background helper and with no plans, a runtime of
        this route for the alliance opposite the ready runtime's, once the
        ready runtime's plans have all stood landed for SPARE_AFTER_S and
        the helpers are idle, so an alliance change swaps it in instead of
        building. ``counts`` is the ready runtime's warm progress."""
        if counts is None or counts[0] != counts[1]:
            self._landed_since = None
            return
        now = time.monotonic()
        if self._landed_since is None:
            self._landed_since = now
            return
        if (self._spare_build is not None or self._spare_failed or not self._keeps_spare()
                or now - self._landed_since < SPARE_AFTER_S):
            return
        from ..alliance import Alliance
        resolved = self._ready_auto.runtime_alliance
        opposite = {Alliance.BLUE: Alliance.RED, Alliance.RED: Alliance.BLUE}.get(resolved)
        if opposite is None or not _background.idle():
            return
        if self._spare is not None:
            if self._spare[0].runtime_alliance is opposite:
                return
            _background.release(self._spare[0].close)
            self._spare = None
        self._spare_wanted = opposite
        self._spare_build = RouteBuild.unplanned(
            self._runtime_factory, opposite, self._reset_policy)

    def _take_spare(self) -> None:
        """take in a spare build that landed. A failure is not said: the
        ready runtime's own build reports the route's failures, and an
        alliance change without a spare builds as it always has. A runtime
        that resolved another alliance than the one asked for, a route of a
        fixed alliance, is closed and none is built again."""
        build = self._spare_build
        if build is None or not build.landed():
            return
        self._spare_build = None
        result = build.take()
        if result.failure is not None:
            self._spare_failed = True
            if result.auto is not None:
                _background.release(result.auto.close)
            return
        if result.auto is None:
            return
        if result.auto.runtime_alliance is not self._spare_wanted:
            self._spare_failed = True
            _background.release(result.auto.close)
            return
        self._spare = (result.auto, None)

    def _drop_spare(self) -> None:
        """release the spare runtime and any build of one."""
        if self._spare_build is not None:
            self._spare_build.discard()
            self._spare_build = None
        if self._spare is not None:
            spare = self._spare[0]
            self._spare = None
            _background.release(spare.close)
        self._spare_failed = False
        self._landed_since = None

    def _planning_settled(self, warmed) -> bool:
        """whether the active config plans differently from the one ``warmed``
        was built with, and those planning values have held for
        ``SETTLE_POLLS`` polls. A callable that keeps moving never settles, so
        the warmed route is not rebuilt on every poll. Where the loop does not
        wait, the background helper compares the warmed route with each new
        config as it lands, so a start finds the answer ready: the comparison
        writes the route again under that config, which on a roboRIO took
        about 10 ms."""
        current = self._current_config()
        if self._built_under(warmed, current):
            self._settling_config = None
            self._drop_comparison()
            return False
        waits = self._waits_for_builds
        found = None if waits else self._compared(warmed, current)
        if found:
            warmed._built_config = current
            self._settling_config = None
            self._drop_comparison()
            return False
        polls = _live_config.polls()
        if (self._settling_config is None
                or not _live_config.same_planning(self._settling_config, current)):
            self._settling_config = current
            self._settling_since_poll = polls
            return False
        if polls - self._settling_since_poll < _live_config.SETTLE_POLLS:
            return False
        if waits:
            found = self._adoptable(warmed)
        if found is None:
            return False
        self._settling_config = None
        self._drop_comparison()
        if found:
            warmed._built_config = current
        return not found

    @staticmethod
    def _built_under(warmed: TempoAuto, config: Any) -> bool:
        """whether ``warmed`` was built under ``config`` itself and the active
        game pack."""
        if warmed._built_config is not config:
            return False
        built_pack = warmed._built_pack() if warmed._built_pack is not None else None
        return built_pack is (Tempo.pack() if Tempo.is_ready() else None)

    def _compared(self, warmed: TempoAuto, config: Any) -> Optional[bool]:
        """whether a start could adopt ``warmed`` under ``config``, as the
        background helper found, or None while it has yet to. A comparison
        that fails counts as not adoptable, and the build that follows reports
        the reason."""
        held = self._comparison
        if held is None or held[0] is not warmed or held[1] is not config:
            self._drop_comparison()
            inputs = _build_inputs.capture()
            task = _background.submit_between_loops(
                lambda: inputs.run(lambda: self._adoptable(warmed)), lambda: True)
            self._comparison = (warmed, config, task, inputs)
            return None
        return self._verdict(held)

    @staticmethod
    def _verdict(held: tuple) -> Optional[bool]:
        """what the comparison ``held`` found, or None while it runs."""
        task = held[2]
        if not task.done():
            return None
        try:
            return bool(task.result())
        except Exception:  # noqa: BLE001 - the build that follows reports it
            return False

    def _drop_comparison(self) -> None:
        """stop a comparison no longer wanted. One that never ran lets its
        inputs go here."""
        held, self._comparison = self._comparison, None
        if held is not None and held[2].discard():
            held[3].release()

    @staticmethod
    def _current_config():
        from ..tempo_facade import Tempo

        return Tempo.config() if Tempo.is_ready() else None

    def warm_progress(self) -> WarmProgress:
        """how this route's pre-planning stands: the plans its warm-up asked
        for, the first leg's where the route drives from its authored start and
        each later leg's whose start the route fixes, and how many have landed.
        Not ready while the runtime is still being built, while the plans are
        still to be asked for, or while the command runs. Mirrors Java
        ``TempoCommand.warmProgress()``."""
        if self._reads_targets_at_start and not self._running:
            # nothing is planned ahead of a route that reads its targets as it starts
            return WarmProgress(0, 0, True)
        if self._running or self._build is not None or self._ready_auto is None:
            return NOT_WARMED
        # the counts this warm-up already read, taken once; any other read asks
        # the core
        counts, self._warm_counts = self._warm_counts, None
        if counts is None:
            counts = self._ready_auto._warm_progress()
        if counts is None:
            return NOT_WARMED
        landed, asked = counts
        return WarmProgress(landed, asked, self._warm_planned and landed == asked)

    def plan_source(self) -> Optional[str]:
        """what the run's first leg drove: ``"warm-adopted plan"`` where the
        core drove the plan the warm-up made, or ``"live plan (...)"`` naming
        why it planned from the robot's pose instead (no warmed plan, start
        offset beyond tolerance, clearance check failed, heading beyond
        tolerance, or a plan that did not fit the robot's motion). None until
        the core has decided, as the first leg starts driving. Mirrors Java
        ``TempoCommand.planSource()``, in the words of
        ``tests/fixtures/api/firstPlanSource.json``."""
        if self._auto is not None:
            decided = _first_plan.label(self._auto._first_plan_source())
            if decided is not None:
                self._plan_source = decided
        return self._plan_source

    def _drop_warmup(self) -> None:
        """drop the runtime and plans the warm-up built, unless this command
        runs."""
        if self._running or self._scheduler.is_scheduled(self):
            return
        self._discard_upcoming()

    def _live_alliance(self) -> Any:
        """the alliance a runtime of this occurrence resolves now, read on the
        loop for a build to resolve its frame against: what the alliance source
        answers, or the occurrence's fallback where the source answers neutral,
        so a build presets the alliance its runtime's consistency check
        expects."""
        from ..alliance import Alliance
        live = _loop_alliance.note(self._calling("alliance callback", Tempo._live_alliance))
        if (live is None or live == Alliance.NEUTRAL) and self._alliance_fallback is not None:
            fallback = self._calling("alliance callback", self._alliance_fallback)
            if fallback is not None:
                return fallback
        return live

    def _warm_retry_due(self) -> bool:
        return time.monotonic() - self._warm_attempt_ended >= 1.0

    def _will_reset(self, auto: TempoAuto) -> bool:
        return _resets(self._reset_policy, auto)

    def initialize(self) -> None:
        """start a run: adopt the runtime the warm-up built, or build one, and
        reset odometry where the run resets it."""
        if not self._private:
            _loop_priority.check_once()
            # the plans other autos make ahead stop as this one starts
            _warm_selection.starting(self)
        # a run that was never ended (initialize() re-entered by the scheduler
        # without end()) still owns a core runtime; it is released here rather
        # than leaked behind the new one.
        if self._running:
            self.end(True)
        self._running = True
        self._started_in_run = True
        self._plan_source = None
        self._ended = False
        self._route_done = False
        self._start_misses = 0
        self._join_held_since = None
        self._join_held_said = False
        self._live_prepared = False
        self._start_held_said = False
        self._pending_since = time.monotonic()
        # a build in flight never holds the loop: the run starts on the first
        # execute after it lands, and until then this command holds the
        # chassis at rest, from this loop on.
        self._start_pending = not self._start_now() and not self._route_done
        if self._start_pending:
            self._auto = None
            self._hold_or_fail(False)

    def _start_now(self) -> bool:
        """start the run if it can start now; False while it cannot. Anything
        that raises here fails the drive and ends the run, which answers True,
        and nothing reaches the robot loop."""
        self._start_callback = None
        try:
            if not self._can_start():
                return False
            self._start_pending = False
            self._start_run()
        except Exception as failure:  # noqa: BLE001 - it fails this drive alone
            self._fail_at_start(failure)
        return True

    def _hold_or_fail(self, say_long_hold: bool) -> None:
        """hold the chassis at rest for the start under way; a hold that raises
        fails the drive."""
        self._start_callback = None
        try:
            self._hold_at_rest()
            if say_long_hold:
                self._say_start_held()
        except Exception as failure:  # noqa: BLE001 - it fails this drive alone
            if self._start_callback is None:
                self._start_callback = "hold at rest"
            self._fail_at_start(failure)

    def _fail_at_start(self, failure: Exception) -> None:
        """end the start under way as failed. A failure while a failed start
        was ending, such as a drive callback that also raises as the chassis
        is stopped, is said and goes no further."""
        self._start_pending = False
        self._flow_left = None
        if self._route_done:
            self._say_ending_failed(failure)
            return
        try:
            self._keep_start_failure(failure)
            self._fail_build()
        except Exception as ending:  # noqa: BLE001 - nothing reaches the robot loop
            self._route_done = True
            self._say_ending_failed(ending)

    @staticmethod
    def _say_ending_failed(failure: BaseException) -> None:
        _console.fatal("[Tempo] ending the failed route start also failed "
                       f"({_failure_text(failure)})")

    def _keep_start_failure(self, failure: Exception) -> None:
        """keep ``failure`` for this route's start, which fails the drive,
        naming the team callback that raised, and let go of what was made for
        that start. The first leg's recovery is still read from it."""
        callback, self._start_callback = self._start_callback, None
        made = self._auto if self._starting_run else self._failed_start
        self._starting_run = False
        self._failed_start = None
        route = made if made is not None else self._ready_auto
        self._discard_upcoming()
        if made is not None:
            made.close()
        error = (_failure_text(failure) if callback is not None
                 else f"{type(failure).__name__}: {failure}")
        self._build_failure = (error, route)
        self._failed_callback = callback

    def _can_start(self) -> bool:
        """whether the run can start now: _ready_to_start, and for a route
        that starts from the robot's pose or reads a supplied target, its
        runtime readied once by _prepare_live_start. False while a build is in
        flight, and once a supplier failure has ended the run."""
        if self._build_failure is not None or not self._ready_to_start():
            if self._build_failure is not None:
                self._fail_build()
            return False
        if ((not self._starts_at_live_pose and not self._reads_targets_at_start)
                or self._live_prepared):
            return True
        self._live_prepared = True
        failure = self._prepare_live_start()
        if failure is not None:
            self._fail_run(failure)
            return False
        return self._ready_to_start()

    def _prepare_live_start(self):
        """ready the runtime of a route that starts from the robot's pose or
        reads a supplied target, on the loop as the run starts, without
        building it here: a warmed runtime started within the arrival tolerance
        of where the robot is now is taken as it is; otherwise a runtime
        started from the robot's pose, its targets read, is built on the urgent
        helper and the run holds the chassis at rest until it lands. Returns
        the failure of a supplier that answered no target or raised, with
        nothing built."""
        from ._route_join import needs_connector
        live = self._live_pose() if self._starts_at_live_pose else None
        config = Tempo.config()
        # a warmed runtime arrives within the tolerance it was built with
        built = (self._ready_auto._built_config if self._ready_auto is not None else None) or config
        if (self._ready_auto is not None and not self._reads_targets_at_start
                and live is not None and self._ready_live_start is not None
                and not needs_connector(live, self._ready_live_start, True,
                                        config.is_differential(),
                                        built.default_translation_tolerance_m,
                                        built.default_rotation_tolerance_rad)):
            return None
        if self._ready_auto is not None:
            stale = self._ready_auto
            self._ready_auto = None
            self._warm_planned = False
            _background.release(stale.close)
        fresh = self._runtime_factory()
        self._failed_start = fresh
        if fresh._awaits_live_start():
            fresh._start_from(live if live is not None else self._live_pose())
        if fresh._reads_targets_at_start():
            failure = fresh._read_targets()
            if failure is not None:
                return failure
        self._build_live_start = live
        self._build = RouteBuild.urgent_existing(
            fresh, self._runtime_factory, self._live_alliance(), self._reset_policy)
        self._failed_start = None
        self._build_for_start_flag = True
        return None

    def _start_failed(self) -> bool:
        """whether the start under way failed to build its runtime twice: a
        Setlist join then starts the route, which fails the drive."""
        return self._build_failure is not None

    def _fail_build(self) -> None:
        """fail the drive whose runtime could not be built twice, as a
        supplier failure does: the console says why, the first leg's
        run_on_failure recovery runs where the failed build left a route to
        read it from, and the command finishes at rest without raising."""
        error, route = self._build_failure
        callback, self._failed_callback = self._failed_callback, None
        self._build_failure = None
        recovery = None
        segments = getattr(route, "_segments", None) if route is not None else None
        if segments:
            recovery = segments[0].fail_case_fallback
        line = (f"[Tempo] the route's start failed: the {callback} threw ({error}); "
                "the drive fails" if callback is not None
                else BUILD_FAILED.format(error=error))
        self._failed_start = None
        self._fail_run((0, line, recovery))

    def _fail_run(self, failure) -> None:
        """end the run that starts now as failed, before it drives: a supplied
        target could not be read. The console says why, the leg's
        run_on_failure recovery runs as a failed leg's does, the run's
        leg-failure listener hears of it, and the command finishes with the
        chassis at rest."""
        _leg, line, recovery = failure
        self._failed_at_start = True
        self._auto = self._failed_start
        self._failed_start = None
        self._adopted_warm = False
        self._start_time_s = self._clock()
        self._active_blocking.clear()
        self._queued_blocking.clear()
        self._running_hooks.clear()
        self._started_hooks.clear()
        self._arrival = None
        self._scheduled_hooks.clear()
        self._requested_schedules.clear()
        self._requested_hooks.clear()
        self._own_run = AutoRun() if self._shared_run is None else None
        self._leg_failures_seen = 0
        self._faulted = False
        self._tick_count = 0
        self._reported_skipped_legs = 0
        self._route_log = None
        _console.fatal(line)
        ending = [self._schedule_requested, self._leg_failed, self._finish_route]
        if recovery is not None:
            ending.insert(0, lambda: self._adopt_recovery(recovery))
        cleanup(*ending)

    def _start_run(self) -> None:
        """start the run on the runtime _ready_to_start left: one warmed while
        disabled is adopted. Its clock is anchored at t=0 and the time base
        restarts right here, so a warmed runtime is indistinguishable from a
        cold one, minus the first plan stalling the first enabled tick. With
        none, in the replay planning mode, the runtime is built here."""
        self._starting_run = True
        self._failed_at_start = False
        self._drop_spare()
        self._drop_comparison()
        if self._ready_auto is not None:
            self._auto = self._ready_auto
            self._ready_auto = None
            # a runtime the start itself asked for was built cold.
            self._adopted_warm = not self._warmed_for_start
            self._warmed_for_start = False
        else:
            self._auto = self._runtime_factory()
            self._adopted_warm = False
        if self._auto._awaits_live_start():
            self._auto._start_from(self._live_pose())
        self._flow_left = None
        entry, self._flow_entry = self._flow_entry, None
        if entry is not None:
            self._auto._flow_in(*entry)
        if self._auto._reads_targets_at_start():
            # a runtime built again after its start's build failed reads here
            failure = self._auto._read_targets()
            if failure is not None:
                self._starting_run = False
                self._failed_start = self._auto
                self._fail_run(failure)
                return
        self._live_gains.reset(self._auto)
        self._start_time_s = self._clock()
        self._active_blocking.clear()
        self._queued_blocking.clear()
        self._running_hooks.clear()
        self._started_hooks.clear()
        self._arrival = None
        self._arrival_segment = -1
        self._arrival_initialized = False
        self._scheduled_hooks.clear()
        self._requested_schedules.clear()
        self._requested_hooks.clear()
        self._own_run = AutoRun() if self._shared_run is None else None
        self._leg_failures_seen = 0
        self._fail_case_segment_index = -1
        self._fail_case_fired = False
        self._faulted = False
        self._tick_count = 0
        self._reported_skipped_legs = 0
        self._route_log = RouteLog.begin(self._auto, self._auto_name(), self._step)

        # seed odometry to the runtime-frame start (mirrored on the opposite alliance),
        # which is where the robot physically sits. Seeding the authored start offsets
        # the whole auto by the field mirror on red.
        wpi_start = out_pose(self._auto._runtime_start_pose())
        if self._will_reset(self._auto):
            # a getter that reads a once-per-loop snapshot shows the reset a
            # loop or more later; the route rests until its pose leaves this
            # reading or reaches the start.
            raw = self._calling("pose callback", self._pose_getter)
            nan = float("nan")
            before = as_pose(raw) if raw is not None else _Pose(nan, nan, nan)
            self._calling("pose reset callback", self._pose_setter, wpi_start)
            self._auto._await_start_reset(before)
        self._starting_run = False

    def execute(self) -> None:
        """run one loop of the route: tick the core, drive the result and run
        the hooks due."""
        try:
            if self._start_pending and not self._start_now():
                if not self._route_done:
                    self._hold_or_fail(True)
                    return
                # a supplier failed as the run started: the run has ended
                self._start_pending = False
            if not self._route_done:
                self._execute_tick()
                if (self._own_run is not None and self._auto is not None
                        and self._auto.is_complete(self._tick_clock_s - self._start_time_s)):
                    self._finish_route()
            if self._own_run is not None and not self._own_run.idle():
                self._own_run.execute()
        except BaseException:
            try:
                self.end(True)
            except BaseException:
                pass
            raise

    def _execute_tick(self) -> None:
        if self._auto is None or self._faulted:
            return
        route_log = self._route_log
        loop_start = (time.perf_counter()
                      if route_log is not None and route_log.times_loops else 0.0)
        self._tick_clock_s = self._clock()
        now = self._tick_clock_s - self._start_time_s
        self._tick_count += 1
        # one pose read per tick: pose-estimator getters are typically locked
        # against the odometry thread and allocate a fresh Pose2d. Converted
        # once too, since the arrival check below wants the same Tempo-frame pose.
        robot_pose = self._pose_getter()
        tempo_pose = as_pose(robot_pose)

        run = self._shared_run
        if self._tick_count == 1 and run is not None and not math.isnan(run.start_s):
            # match_time counts from the start of the auto this route is a step
            # of, in this command's time base, which starts at its own initialize.
            self._auto._anchor_auto_clock(run.start_s - self._start_time_s)

        measured = self._measured_speeds() if self._measured_speeds is not None else None
        if measured is None and self._tick_count == 1:
            measured = self._velocity_runner.last
        if measured is not None:
            motion = as_speeds(measured, "robot-relative speeds")
            self._auto._set_measured_motion(
                motion.vx_mps, motion.vy_mps, motion.omega_rad_ps)
        self._build_brake = None

        # Drive the auto
        try:
            cmd = self._auto._tick(tempo_pose, now)
        except Exception as error:
            # the core refused the tick, or a custom controller or output filter
            # raised inside it: the run ends at rest. Anything else, such as an
            # end_when predicate that raised, reaches execute(), which ends the
            # command and raises it, as Java's adapter does.
            if not self._auto._is_tick_fault(error):
                raise
            self._fault(error)
            return
        wpi_cmd = out_speeds(cmd)
        # a leg handed to its arrive_with command is that command's to drive. A
        # command whose leg the tick took back, on its give-up time or its
        # end_when check, or moved past into the next leg's handoff, ends
        # before anything else drives this loop.
        self._route_wrote = False
        phase = self._auto.phase
        if phase is TempoAuto.Phase.DONE:
            # a route that ended moving into the next drive hands it the
            # drivetrain on this loop: that drive sends this loop's command
            self._flow_left = self._auto._flowed_out()
        if self._arrival is not None and (
                phase is not TempoAuto.Phase.HANDED_OFF
                or self._auto._current_segment != self._arrival_segment):
            self._end_arrival_cut_short()
            # the command's end is robot code, which can move the route
            phase = self._auto.phase
        if phase is not TempoAuto.Phase.HANDED_OFF and self._flow_left is None:
            self._velocity_runner.send(wpi_cmd, cmd)
            self._route_wrote = True

        # start the hooks that fired this tick (run_during and run); a
        # recovery the core fired for a skipped leg goes to the run that
        # outlives the route.
        self._start_fired()
        handed_to = self._auto._take_arrival()
        if handed_to is not None:
            self._start_arrival(handed_to, now)
        if self._leg_failure_listener is not None:
            self._check_leg_failures()
        if self._arrival is not None:
            self._run_arrival(now)

        # blocking phases: start on entry, advance once every blocking hook has ended.
        # The hooks above are robot code, so the phase is read again, and the
        # leg with it from the same status.
        phase, segment = self._auto._phase_and_segment()
        if phase in (TempoAuto.Phase.PRE_BLOCKING, TempoAuto.Phase.POST_BLOCKING):
            # the first hook starts on entry; the rest start in written order,
            # each once the one before it has ended.
            pending = self._auto._drain_pending_blocking_commands()
            started_this_tick = bool(pending)
            if started_this_tick:
                self._active_blocking = []
                self._queued_blocking = list(pending)
                self._advance_blocking()
            # a hook started this tick has its first execute on the next one, so
            # completion is not polled until then.
            if not started_this_tick and not self._advance_blocking():
                self._auto._notify_blocking_done(now)

        # DRIVING-phase tolerance + fail-case checks
        if phase == TempoAuto.Phase.DRIVING:
            spec = self._auto._segment_spec(segment)
            if spec is not None:
                trans_tol, rot_tol = self._resolve_tolerances(spec)

                # compare against the RUNTIME-frame target/heading (mirrored on the opposite
                # alliance) so arrival converges on red; the robot's pose is runtime-frame too.
                # the predicate itself lives on TempoAuto, which knows when a leg has
                # no determinate heading to be within. SimRun calls the same method,
                # so sim and robot agree.
                arrived = self._auto._arrived_by_tolerance(tempo_pose, trans_tol, rot_tol)

                if arrived:
                    self._auto._notify_segment_arrived_by_tolerance(now)
                    # the arrival fires run(passed(...)) on every element the
                    # robot has not reached. Those hooks start on this loop, the
                    # one the arrival happened on, as the recorded traces and
                    # SimRun have them, and before the leg's run_after, which
                    # starts on the next. The windows the arrival ends end here
                    # too.
                    self._start_fired()
                    arrived_to = self._auto._take_arrival()
                    if arrived_to is not None:
                        self._start_arrival(arrived_to, now)
                else:
                    seg_idx = segment
                    if seg_idx != self._fail_case_segment_index:
                        self._fail_case_segment_index = seg_idx
                        self._fail_case_fired = False

                    stalled = self._auto.wedged()
                    timed_out = False
                    if spec.fail_case_timeout_s is not None:
                        seg_elapsed = self._auto._current_segment_elapsed_s(now)
                        timed_out = seg_elapsed >= spec.fail_case_timeout_s

                    if not self._fail_case_fired and (stalled or timed_out):
                        self._fail_case_fired = True
                        if spec.fail_case_fallback is not None:
                            self._adopt_recovery(spec.fail_case_fallback)
                        self._auto._notify_segment_failed(now)
                        self._leg_failed()

        if self._running_hooks or self._started_hooks or self._active_blocking:
            self._execute_hooks()
        if self._requested_schedules:
            self._schedule_requested()

        # Legs the planner could not route. The auto skips them and keeps
        # going, so without this line the only evidence is a robot that did
        # less than it was told. Reported once per leg, by index and target.
        if self._auto.skipped_segments() != self._reported_skipped_legs:
            self._report_skipped_legs()
        if route_log is not None:
            route_tick_s = (time.perf_counter() - loop_start
                            if route_log.times_loops else math.nan)
            route_log.tick(self._auto, robot_pose, wpi_cmd, now, route_tick_s)
        # the live config is sampled at most every 200 ms; a tick in between
        # compares one reference.
        self._live_gains.update(self._auto.apply_gains, self._tick_clock_s)

    def _fault(self, error: Exception) -> None:
        """a tick failed: stop the chassis, cancel the auto, and end the
        command. Not a throw, because an exception out of execute() takes the
        whole robot program down mid-match; the message goes to the driver
        station and stderr instead."""
        self._faulted = True
        self._velocity_runner(ChassisSpeeds())
        if self._auto is not None:
            self._auto._faulted_leg()
            self._auto.cancel()
        if isinstance(error, TempoException):
            reason = str(error)
        else:
            reason = f"custom controller failed: {type(error).__name__}: {error}"
        self._say_fault(_tick_fault_line(reason))

    @staticmethod
    def _say_fault(message: str) -> None:
        """put a fault's line on the driver station and standard error."""
        _wpi_compat.report_error(message)
        _console.fatal(message)

    def isFinished(self) -> bool:
        """whether the route has finished, or its run has ended.

        :returns: True once the route is done
        """
        # a drive whose runtime could not be built has ended with no runtime
        if self._auto is None and not self._route_done:
            return False
        if self._own_run is not None:
            # a command the scheduler runs directly ends with its route and
            # hands running recoveries to a tail; one inside a larger command
            # runs them to the end.
            return self._route_done and (
                self._own_run.idle() or self._scheduler.is_scheduled(self))
        if self._faulted or self._route_done:
            return True
        # the core decides completion from its own state, whatever the time
        # handed over, so the clock read on this loop's tick stands in
        return self._auto.is_complete(self._tick_clock_s - self._start_time_s)

    def _end_early(self) -> None:
        """end the run before its route finishes, as a Setlist run's end_when
        or give_up_after does: interrupted, with the route's state left at
        done rather than cancelled."""
        self._ending_early = True
        try:
            self.end(True)
        finally:
            self._ending_early = False

    def end(self, interrupted: bool) -> None:
        """end the run and release its runtime; an interrupted route stops the
        chassis.

        :param interrupted: whether the command was interrupted before its
            route finished
        """
        if interrupted:
            # an interrupted route hands the drivetrain to nothing: it stops
            self._flow_left = None
        self._build_brake = None
        self._ended = True
        self._running = False
        self._build_failure = None
        operations = []
        if self._start_pending:
            # the run never started: its build is dropped without waiting.
            self._start_pending = False
            operations.append(self._discard_upcoming)
        if not self._route_done:
            if interrupted and self._route_log is not None and self._auto is not None:
                phase = (TempoAuto.Phase.DONE if self._ending_early
                         else TempoAuto.Phase.CANCELLED)
                operations.append(lambda: self._route_log.ended(self._auto, phase))
            operations.append(lambda: self._finish_route(interrupted))
        recoveries = self._own_run
        if recoveries is not None and not recoveries.idle():
            if interrupted:
                # an interrupted auto ends everything it started.
                operations.append(recoveries.end)
            else:
                operations.extend(
                    lambda tail=tail: self._scheduler.schedule(tail)
                    for tail in recoveries.hand_off())
        cleanup(*operations)

    def _finish_route(self, interrupted: bool = False) -> None:
        """the route is over: release its runtime, end every hook still
        running, and stop the chassis. Recoveries it started keep running in
        its auto. A route interrupted after a fault starts none."""
        self._route_done = True
        failure: Optional[BaseException] = None
        if self._auto is not None:
            # a leg skipped on the route's last ticks has not reached the paced
            # report yet. These run while the route's hooks still run, so a
            # whole-run recovery a leg failure or fault starts meets them under
            # the claim rule.
            try:
                cleanup(self._report_skipped_legs, self._check_leg_failures,
                        self._note_last_leg, lambda: self._fail_on_fault(interrupted))
            except BaseException as error:
                failure = error
        operations = []
        if self._auto is not None:
            self.plan_source()
            operations.append(self._auto.cancel)
            # the run is over, so the core runtime behind it (its preplan
            # cache, trajectories and the pack reference it holds) is
            # released here rather than at the next scheduling. close()
            # snapshots everything a post-match report reads, so the auto
            # stays answerable afterwards.
            operations.append(self._auto.close)
        # an arrive_with command still driving ends with its route.
        operations.append(self._end_arrival_cut_short)
        # hooks belong to the route: an intake spun up by a run hook stops when
        # the route ends, however it ends.
        self._active_blocking.clear()
        self._queued_blocking.clear()
        hooks = self._running_hooks + self._started_hooks
        self._running_hooks = []
        self._started_hooks = []
        operations.extend(lambda h=h: h.end(True) for h in hooks)
        scheduled = self._scheduled_hooks
        self._scheduled_hooks = []
        self._requested_schedules = []
        self._requested_hooks = []
        # cancelled whether or not the scheduler has taken it up yet: inside its
        # loop it queues the cancel behind a schedule made on this tick, so a
        # hook fired on the loop the route ends still starts, and ends with the
        # route.
        operations.extend(lambda h=h: self._scheduler.cancel(h) for h in scheduled)
        try:
            cleanup(*operations)
        except BaseException as error:
            if failure is None:
                failure = error
        # a hook that failed to end leaves no next drive to take the motion
        # on: the chassis stops
        if failure is not None:
            self._flow_left = None
        operations = []
        if self._flow_left is None:
            operations.append(lambda: self._velocity_runner(ChassisSpeeds()))
        if self._shared_run is not None:
            operations.append(self._report_route_end)
        try:
            cleanup(*operations)
        except BaseException as error:
            if failure is None:
                failure = error
        if failure is not None:
            raise failure

    def _report_route_end(self) -> None:
        """tell the shared run how this route ended: its exit heading kind and
        the arrival tolerance its last leg accepts."""
        config = self._running_config()
        translation = (self._exit_translation_tolerance_m
                       if self._exit_translation_tolerance_m is not None
                       else config.default_translation_tolerance_m)
        rotation = (self._exit_rotation_tolerance_rad
                    if self._exit_rotation_tolerance_rad is not None
                    else config.default_rotation_tolerance_rad)
        self._shared_run.route_ended(self._static_exit_heading, translation, rotation,
                                     self._flow_left)

    def _note_last_leg(self) -> None:
        """whether the route's last leg, as it ended, failed."""
        last = len(self._auto._segments) - 1
        self._last_leg_failed = last in self._auto._failed_segment_indices()

    def _fail_on_fault(self, interrupted: bool) -> None:
        """a run a fault stopped has failed, whether a tick faulted or a custom
        controller's end() raised outside one. A leg still driving when it hit
        starts its recovery; an arrived or failed leg, or one that never drove,
        starts none of its own. The leg-failure listener hears of it, which
        starts a whole run's recovery once. A controller's end() that raised after the last leg ended
        without failing prints its line and fails nothing, and an interrupted
        run starts no recovery."""
        if self._failed_at_start:
            return
        reason = self._auto._fault_reason()
        if not self._faulted and reason is None:
            return
        if self._auto._fault_after_last_leg():
            self._say_fault(f"[Tempo] {reason}; the route's last leg had already ended")
            if not self._faulted:
                return
        elif not self._faulted:
            self._say_fault(_tick_fault_line(reason))
        if interrupted:
            return
        self._faulted = True
        # a leg's failure the core fired on the faulted tick was never drained
        for command, ended in self._auto._drain_hook_events():
            if not ended and self._auto._is_failure_fallback(command):
                self._adopt_recovery(command)
        leg = self._auto._faulted_leg()
        spec = self._auto._segment_spec(leg)
        started = (leg in self._auto._failed_segment_indices()
                   or (self._fail_case_fired and self._fail_case_segment_index == leg))
        if spec is not None and spec.fail_case_fallback is not None and not started:
            self._adopt_recovery(spec.fail_case_fallback)
        self._schedule_requested()
        self._leg_failed()

    def _run_failed(self) -> bool:
        """whether the latest run stopped short of its route's end: its runtime
        could not be built or its start failed, a fault stopped it, or its
        last leg failed by giving up on its time, stalling, owing a required
        crossing or having no route. A leg that ended outside its tolerance has
        not failed. A Setlist run skips its run_after commands when this is
        true, since they are written for the end of the path, and fails when
        its connecting drive ended so."""
        return self._failed_at_start or self._faulted or self._last_leg_failed

    def _leg_failed(self) -> None:
        """tell the leg-failure listener, if any, that a leg failed."""
        if self._leg_failure_listener is not None:
            self._leg_failure_listener()

    def _check_leg_failures(self) -> None:
        """with a leg-failure listener, tell it about each leg the core has
        skipped or ended outside its arrival tolerance since the last look."""
        if self._leg_failure_listener is None or self._auto is None:
            return
        failures = self._auto.skipped_segments() + self._auto.missed_segments()
        if failures > self._leg_failures_seen:
            self._leg_failures_seen = failures
            self._leg_failed()

    def _report_skipped_legs(self) -> bool:
        """print the console line for every skipped leg not yet reported, one
        per leg. Returns whether any was new."""
        skipped = self._auto.skipped_segment_indices()
        if len(skipped) == self._reported_skipped_legs:
            return False
        for index in skipped[self._reported_skipped_legs:]:
            _console.say(self._auto._skipped_leg_message(index), file=sys.stderr)
        self._reported_skipped_legs = len(skipped)
        return True

    # hooks

    def _start_hook(self, hook: Any) -> bool:
        """start ``hook``. A hook already running keeps running. Run as part of
        this command, it takes over from a running hook or recovery that is the
        same command or shares a subsystem with it, as WPILib would, unless
        that one does not allow interruption. Scheduled on its own, the
        scheduler decides. Returns whether it runs."""
        if not self._inline_hooks:
            if self._hook_running(hook):
                return True
            if not self._schedulable(hook, "hook"):
                return False
            self._requested_hooks.append(hook)
            self._requested_schedules.append(hook)
            self._log_command(hook)
            return True
        if self._hook_running(hook):
            return True
        if not self._held(hook, "hook"):
            return False
        blocker = self._hook_blocker(hook)
        if blocker is None:
            blocker = self._run().blocker(hook)
        if blocker is not None:
            _console.say(refused(hook, blocker), file=sys.stderr)
            return False
        self._claim_hooks(hook)
        self._run().claim(hook)
        bind = getattr(hook, "_bind_run", None)
        if callable(bind):
            bind(self._run())
        # held before it starts, so one whose start raises still ends with the
        # route.
        self._started_hooks.append(hook)
        try:
            hook.initialize()
        except Exception as failure:
            _native_hooks.note_failure(hook, failure)
            raise
        self._log_command(hook)
        return True

    def _start_arrival(self, command: Any, now: float) -> None:
        """hand the leg to its arrive_with command: it runs as part of this
        command, which holds the drivetrain, so no scheduler takes the
        drivetrain from the route. It takes over from a running hook or
        recovery that shares a subsystem with it, as a hook does. One that does
        not allow interruption refuses it with a console line, and the leg goes
        back to Tempo, which drives the arrival itself. So does a command a
        route command built directly cannot hold, one that requires more than
        the drivetrain. The command starts on the first loop the route sends
        the drivetrain nothing."""
        if self._arrival is not None:
            self._end_arrival_cut_short()
        if not self._inline_hooks:
            outside = self._outside_the_route(command)
            if outside is not None:
                _console.say(outside, file=sys.stderr)
                self._auto._notify_handoff_refused(now)
                return
        blocker = self._hook_blocker(command)
        if blocker is None:
            blocker = self._run().blocker(command)
        if blocker is not None:
            _console.say(refused(command, blocker), file=sys.stderr)
            self._auto._notify_handoff_refused(now)
            return
        self._claim_hooks(command)
        self._run().claim(command)
        self._arrival = command
        self._arrival_segment = self._auto._current_segment
        self._arrival_initialized = False

    def _outside_the_route(self, command: Any) -> Optional[str]:
        """the line refusing ``command`` on a route command built directly,
        which holds the drivetrain alone, when the command requires anything
        else; None when it requires the drivetrain at most."""
        others = sorted(_subsystem_name(requirement)
                        for requirement in _requirements(command)
                        if requirement is not self._drive_subsystem)
        if not others:
            return None
        return (f"[Tempo] arriveWith command '{_name(command)}' requires "
                f"{', '.join(others)} besides the drivetrain, which a route command "
                "built through the public TempoCommand constructor does not hold; "
                "Tempo drives the arrival")

    def _end_arrival_cut_short(self) -> None:
        """end an arrive_with command whose leg the core took back, or
        moved past, before Tempo drives. One that never initialized ends
        unstarted."""
        if self._arrival is None:
            return
        driving, self._arrival = self._arrival, None
        started = self._arrival_initialized
        self._arrival_segment = -1
        self._arrival_initialized = False
        if started:
            driving.end(True)

    def _run_arrival(self, now: float) -> None:
        """one loop of the arrive_with command. Its end is the leg's arrival.
        The leg leaving HANDED_OFF without it, on its give-up time or its
        end_when check, ends it interrupted."""
        if self._arrival is None:
            return
        if (self._auto.phase is not TempoAuto.Phase.HANDED_OFF
                or self._auto._current_segment != self._arrival_segment):
            self._end_arrival_cut_short()
            return
        if self._route_wrote:
            return
        if not self._arrival_initialized:
            self._arrival_initialized = True
            try:
                self._arrival.initialize()
            except Exception as failure:
                _native_hooks.note_failure(self._arrival, failure)
                raise
        try:
            self._arrival.execute()
        except Exception as failure:
            _native_hooks.note_failure(self._arrival, failure)
            raise
        if finished(self._arrival):
            done, self._arrival = self._arrival, None
            self._arrival_segment = -1
            self._arrival_initialized = False
            done.end(False)
            self._auto._notify_handoff_done(now)
            # the end fires the leg's passed triggers, and its fail case when
            # it owes a required crossing or trigger, on this loop
            self._start_fired()

    def _end_window(self, command: Any) -> None:
        if self._inline_hooks:
            running = False
            for hooks in (self._running_hooks, self._started_hooks):
                if command in hooks:
                    hooks.remove(command)
                    running = True
            if running:
                command.end(True)
        else:
            self._schedule_requested()
            if command in self._scheduled_hooks:
                self._scheduled_hooks.remove(command)
                self._scheduler.cancel(command)

    def _start_fired(self) -> None:
        """start the hooks the core fired since the last drain (run_during and
        run); a recovery the core fired for a failed leg goes to the run
        that outlives the route."""
        for c, ended in self._auto._drain_hook_events():
            if self._step_sink is not None and any(c is own for own in self._step_owned):
                self._step_sink(c, ended)
            elif ended:
                self._end_window(c)
            elif self._auto._is_failure_fallback(c):
                self._adopt_recovery(c)
                self._leg_failed()
            else:
                self._start_hook(c)

    def _log_command(self, command: Any) -> None:
        """hand ``command``, which this route just started, to the commands
        consumer."""
        if self._route_log is not None:
            self._route_log.command(_name(command), self._auto._current_segment)

    def _adopt_recovery(self, recovery: Any) -> None:
        """start ``recovery``, which outlives this route: in the run of this
        command's auto, or scheduled on its own for a command built
        directly."""
        if isinstance(recovery, Recoveries):
            # the path's recovery and the run's, on one leg: each runs.
            for member in recovery.members:
                self._adopt_recovery(member)
            return
        if not self._inline_hooks:
            if (not any(recovery is c for c in self._requested_schedules)
                    and not self._scheduler.is_scheduled(recovery)
                    and self._schedulable(recovery, "recovery")):
                self._requested_schedules.append(recovery)
                self._log_command(recovery)
            return
        if not self._held(recovery, "recovery"):
            return
        blocker = self._hook_blocker(recovery)
        if blocker is None:
            blocker = self._run().blocker(recovery)
        if blocker is not None:
            _console.say(refused(recovery, blocker), file=sys.stderr)
            return
        self._claim_hooks(recovery)
        self._run().adopt(recovery)
        self._log_command(recovery)

    def _held(self, command: Any, what: str) -> bool:
        """whether ``command`` stays off the drivetrain this route drives; one
        that needs it is skipped with a console line."""
        if self._drive_subsystem in _requirements(command):
            _console.say(_held_line(command, what, self._drive_subsystem), file=sys.stderr)
            return False
        return True

    def _schedulable(self, command: Any, what: str) -> bool:
        """whether ``command`` can be scheduled beside this one without taking
        a subsystem this command holds, or one another scheduled command
        holds: that one may be an auto this command runs in. Taking over from
        a subsystem's default command, or from a hook or recovery a route
        command like this one scheduled, is fine. A command that would take a
        held subsystem is skipped with a console line."""
        held = set(self.getRequirements())
        requirements = sorted(_requirements(command), key=_subsystem_name)
        shared = [r for r in requirements if r in held]
        if shared:
            _console.say(_held_line(command, what, shared[0]), file=sys.stderr)
            return False
        for requirement in requirements:
            owner = self._scheduler.requiring(requirement)
            if (owner is not None and owner is not self
                    and owner is not self._scheduler.default_command(requirement)
                    and not _scheduled_by_routes(owner)):
                _console.say(f"[Tempo] {what} command '{_name(command)}' requires"
                      f" {_subsystem_name(requirement)}, which '{_name(owner)}' holds;"
                      " skipped", file=sys.stderr)
                return False
        return True

    def _run(self) -> AutoRun:
        if self._shared_run is not None:
            return self._shared_run
        if self._own_run is None:
            self._own_run = AutoRun()
        return self._own_run

    def _hook_running(self, hook: Any) -> bool:
        """whether ``hook`` runs: as one of this route's hooks, or, inside an
        auto, as a whole-run command of the route step this route belongs
        to."""
        if not self._inline_hooks:
            return (any(hook is h for h in self._requested_hooks)
                    or self._scheduler.is_scheduled(hook))
        return (any(hook is h for h in self._running_hooks)
                or any(hook is h for h in self._started_hooks)
                or (self._shared_run is not None and self._shared_run.runs_step_hook(hook)))

    def _record_scheduled_by_route(self, command: Any) -> None:
        """note that a route command like this one is about to schedule
        ``command``: it counts as the route's once the scheduler starts it,
        until it ends."""
        scheduler = self._scheduler.identity()
        if _WATCHED_SCHEDULERS.get(id(scheduler)) is not scheduler:
            _WATCHED_SCHEDULERS[id(scheduler)] = scheduler
            self._scheduler.on_command_initialize(_started_by_scheduler)
            self._scheduler.on_command_end(_forget_scheduled_by_route)
        # asked for with every schedule: a scheduler told to unregister its
        # subsystems drops the loop-start marker too.
        self._scheduler.on_loop_start(_drop_pending_by_routes)
        _PENDING_BY_ROUTES[id(command)] = command

    @staticmethod
    def _scheduled_by_route_for_testing(command: Any) -> bool:
        """whether ``command`` runs as a hook or recovery a route command like
        this one scheduled."""
        return _scheduled_by_routes(command)

    def _schedule_requested(self) -> None:
        """schedule what this tick requested, hooks and recoveries in the
        order the route fired them."""
        if not self._requested_schedules:
            return
        requested = self._requested_schedules
        hooks = self._requested_hooks
        self._requested_schedules = []
        self._requested_hooks = []
        for command in requested:
            if any(command is h for h in hooks):
                self._scheduled_hooks.append(command)
            self._record_scheduled_by_route(command)
            self._scheduler.schedule(command)

    def _hook_blocker(self, incoming: Any) -> Optional[Any]:
        """the running hook of this route that refuses to give way to
        ``incoming``."""
        found = blocker_among(self._running_hooks, incoming)
        return found if found is not None else blocker_among(self._started_hooks, incoming)

    def _claim_hooks(self, incoming: Any) -> None:
        """interrupt this route's hooks that are ``incoming`` or share a
        subsystem with it."""
        interrupt_among(self._running_hooks, incoming)
        interrupt_among(self._started_hooks, incoming)

    def _advance_blocking(self) -> bool:
        """drop the blocking hook that has ended and start the next one written,
        skipping any a running hook refuses. Returns whether a blocking hook is
        still running or now started."""
        self._active_blocking = [c for c in self._active_blocking if self._hook_running(c)]
        while not self._active_blocking and self._queued_blocking:
            following = self._queued_blocking.pop(0)
            if self._start_hook(following):
                self._active_blocking.append(following)
        return bool(self._active_blocking)

    def _execute_hooks(self) -> None:
        """one loop of every hook started before this tick; finished ones end.
        Hooks started this tick run from the next."""
        index = 0
        while index < len(self._running_hooks):
            hook = self._running_hooks[index]
            try:
                hook.execute()
            except Exception as failure:
                _native_hooks.note_failure(hook, failure)
                raise
            if finished(hook):
                del self._running_hooks[index]
                hook.end(False)
            else:
                index += 1
        # the next blocking hook starts on the loop the one before it ended, as
        # a WPILib sequence starts its next member, and executes from the next
        # loop.
        if self._inline_hooks and self._active_blocking:
            self._advance_blocking()
        self._running_hooks.extend(self._started_hooks)
        self._started_hooks.clear()

    # tolerance resolution

    def _running_config(self) -> Any:
        """the config the running route was built under, the one the core
        holds its tolerances from. Of the live values, only gains reach a
        route once it is built."""
        built = getattr(self._auto, "_built_config", None)
        return built if built is not None else Tempo.config()

    def _resolve_tolerances(self, spec) -> tuple:
        """the leg's arrival tolerances, translation then rotation, for one
        the leg leaves unset the default of the config its route was built
        under, with one config read."""
        translation = spec.translation_tolerance_m
        rotation = spec.rotation_tolerance_rad
        if translation is None or rotation is None:
            config = self._running_config()
            if translation is None:
                translation = config.default_translation_tolerance_m
            if rotation is None:
                rotation = config.default_rotation_tolerance_rad
        return translation, rotation


def _name(command: Any) -> str:
    get = _wpi_compat.resolve_snake(command, "get_name")
    return get() if callable(get) else type(command).__name__


def _subsystem_name(subsystem: Any) -> str:
    get = _wpi_compat.resolve_snake(subsystem, "get_name")
    return get() if callable(get) else str(subsystem)


def _held_line(command: Any, what: str, subsystem: Any) -> str:
    return (f"[Tempo] {what} command '{_name(command)}' requires"
            f" {_subsystem_name(subsystem)}, which its route command holds; skipped")
