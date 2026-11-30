"""an autonomous routine: paths, commands and groups run in the order written,
compiled to a fresh WPILib command tree on every run.

::

    ground_intake = (Setlist.named("Ground Intake")
        .drive(to_reef_ir).run(0, 1, elevator.to_l4())
        .then(scorer.score())
        .drive(to_coral)
            .run(0, 1, intake.run())
            .end_when(intake.has_coral)
        .when(intake.has_coral, score_on_reef_kr)
        .otherwise(try_the_coral_mark))

``drive(path)`` runs a path; the commands written after it belong to that run
alone, and merge with the path's own. ``at(n)`` scopes the commands after it
to the drive to one waypoint of the path. ``then(command)`` runs a command as
the next step, and ``then(setlist)`` another Setlist in place; a step that
drives the drivetrain has it for as long as it runs, and the next path
connects from wherever the robot then is. ``wait(seconds)`` waits. Groups take
paths, commands, plain callables, Setlists and ``Step.drive(path)``.
``wait_until(check, timeout)`` waits for a check. ``when(check, step)``
checks once, when the auto reaches it, and runs one side. There are no loops
or states. ``finally_do(action)`` runs however the Setlist ends.

``Setlist.named(name)`` creates an auto: it registers with ``TempoAutos`` and
appears on ``TempoAutos.chooser()``. One made with ``Setlist()`` is a reusable piece and
never registers. A piece with no drive runs as a hook of a route, in place of
a command::

    SHOT = (Setlist()
        .then(lambda: ss.set_goal(SHOOT))
        .wait_until(ss.is_shooting)
        .wait(1.5)
        .then(lambda: ss.set_goal(IDLE))
        .finally_do(lambda: ss.set_goal(IDLE)))

    Composer.start_at(START).to(HUB).run_after(SHOT).to(NEXT).run(0.8, SHOT)

each run is one auto. Its clock starts on the root's first loop, and every
route's ``Condition.match_time`` counts from it. The first route the auto
starts resets odometry by its own setting. Every later route compares the
robot's live pose with its start as it begins and drives there first when the
robot is outside the arrival tolerance of the route that just ended. Hook
commands run as part of their route, so their subsystems belong to the auto for
its whole run, as a WPILib command group's members' do, and are checked with
every other step's when the Setlist freezes. When the auto's steps finish while
a ``run_on_failure`` recovery still runs, the auto ends and schedules the
recovery on its own, holding only its subsystems.
"""

from __future__ import annotations
from .. import _console

import json
import math
import sys
import weakref
from dataclasses import dataclass, field
from typing import TYPE_CHECKING, Any, Callable, List, Mapping, Optional, Sequence

if TYPE_CHECKING:
    from wpimath.geometry import Pose2d

from .. import _ahead, _auto_registry, _loop_priority, _native_hooks, _wpi_compat
from .._command_base import CANCEL_INCOMING, CANCEL_SELF, Command, finished, interruption
from .._command_base import is_command, name_of, runs_when_disabled
from .._command_base import requirements as command_requirements
from .. import _auto_poses
from ..auto import (Auto, _end_running, _holder, _reset_live_runs_for_testing,
                    _schedules_starts)
from ..composer import (Composer, _Hook, _allocate_authoring_id, _entry_heading_free,
                        _static_exit_heading_rad)
from ..condition import Condition, Kind
from ..alliance import Alliance
from .._native_auto import FlowRequest
from ..junction import Junction
from .._mirroring import Mirroring
from .._value_key import same, value_key
from ..tempo_facade import Tempo
from ._auto_run import AutoRun, _requirements, refused
from ._command_cleanup import cleanup
from . import _warm_selection
from . import _route_log
from ._route_join import compares_heading, needs_connector
from ._run_commands import RunCommands, Scope, condition_words, seconds as _seconds
from ._run_hooks import RunHooks
from ._scheduler_port import NONE as _NO_SCHEDULER, REAL as _REAL_SCHEDULER
from .step import DriveStep, Step
from .tempo_command import TempoCommand
from .._geometry import as_pose
from .warm_progress import NOT_WARMED, WarmProgress

__all__ = ["Setlist", "Step", "DriveStep"]

_STEP_TYPES = ("[Tempo] a Setlist step is a Composer path, a command, an action, a Setlist"
               " or Step.drive(path); got ")


@dataclass(frozen=True)
class _Metadata:
    requirements: frozenset
    identities: frozenset
    route_bearing: bool = False
    runs_disabled: bool = True
    interruption: object = CANCEL_SELF
    # the step or hook inside this subtree that requires each requirement.
    owners: Mapping = field(default_factory=dict)

    def owner(self, requirement) -> str:
        return self.owners.get(requirement, "a step")


_EMPTY = _Metadata(frozenset(), frozenset())


@dataclass(frozen=True)
class _Definition:
    name: str
    root: "_Node"
    metadata: _Metadata
    # ids of the prepared route nodes that may be the first of their run to start.
    first_candidates: frozenset = frozenset()
    # the actions finally_do added, run in written order however it ends.
    finally_actions: tuple = ()


@dataclass(frozen=True)
class _PreparedComposer:
    authoring_id: int
    owner: Composer
    definition: object


@dataclass(frozen=True)
class _PreparedSetlist:
    authoring_id: int
    owner: "Setlist"
    definition: _Definition


class _CompileContext:
    """one run's compile state: the run its steps share, the routes that may
    start first, the alliance frames its routes use, and the route commands
    built."""

    def __init__(self, run: AutoRun, first_candidates: frozenset = frozenset(),
                 direct: bool = False) -> None:
        self.run = run
        self.first_candidates = first_candidates
        # compiling for start(): groups and waits are Tempo's own, never the
        # scheduler's.
        self.direct = direct
        self.alliance_frame = _auto_poses.AuthoredAllianceFrame()
        self.tempo_commands: List[TempoCommand] = []
        self.route_steps: List["_RouteStep"] = []
        # the route step a compiled sequence or nested Setlist starts on, and
        # the one it ends on, by the compiled command's identity: a sequence
        # starts its first member as it starts and ends as its last member
        # ends, so a route before or after it links to that member as to a
        # route beside it
        self._starts_on: dict = {}
        self._ends_on: dict = {}
        self._start_scopes: dict = {}

    def starts_on(self, compiled: Any, step: Optional["_RouteStep"]) -> None:
        if step is not None:
            self._starts_on[id(compiled)] = (compiled, step)

    def ends_on(self, compiled: Any, step: Optional["_RouteStep"]) -> None:
        if step is not None:
            self._ends_on[id(compiled)] = (compiled, step)

    def set_start_scopes(self, compiled: Any, scopes: tuple) -> None:
        if scopes:
            self._start_scopes[id(compiled)] = (compiled, scopes)

    def start_scopes(self, compiled: Any) -> tuple:
        """the finally_do scopes ``compiled``'s first route starts inside,
        outermost first."""
        kept = self._start_scopes.get(id(compiled))
        return kept[1] if kept is not None and kept[0] is compiled else ()

    def first_route(self, compiled: Any) -> Optional["_RouteStep"]:
        """the route step ``compiled`` starts on as it starts, or None."""
        if isinstance(compiled, _RouteStep):
            return compiled
        kept = self._starts_on.get(id(compiled))
        return kept[1] if kept is not None and kept[0] is compiled else None

    def last_route(self, compiled: Any) -> Optional["_RouteStep"]:
        """the route step ``compiled`` ends on as it ends, or None."""
        if isinstance(compiled, _RouteStep):
            return compiled
        kept = self._ends_on.get(id(compiled))
        return kept[1] if kept is not None and kept[0] is compiled else None

    def add_path(self, origin: Optional[Alliance]) -> None:
        self.alliance_frame.add_path(origin)

    def alliance_fallback(self) -> Optional[Alliance]:
        return self.alliance_frame.fallback()


class _Node:
    def prepare(self, transaction: "_FreezeTransaction") -> "_Node":
        return self

    def metadata(self) -> _Metadata:
        return _EMPTY

    def compile(self, context: _CompileContext) -> Command:
        raise NotImplementedError


class _ComposerNode(_Node):
    """a path run. ``run`` holds the run's own commands; once prepared,
    ``definition`` and ``factory`` carry the route with the run's leg commands
    merged in, and ``whole`` the commands that span the whole run."""

    def __init__(self, composer: Composer, run: RunCommands, definition=None,
                 factory=None, whole: Optional[Scope] = None) -> None:
        self.composer = composer
        self.run = run
        self.definition = definition
        self.factory = factory
        self.whole = whole

    def prepare(self, transaction):
        if self.definition is not None:
            return self
        self.run.prepare_at_freeze()
        plain, _ = self.composer._prepare_setlist_occurrence(transaction)
        leg_count = len(plain["segments"])
        for leg in sorted(self.run.legs):
            if leg > leg_count:
                raise ValueError(
                    f"[Tempo] .at({leg}) is not a waypoint of {_route_name(plain)}, which"
                    f" has {leg_count} {'waypoint' if leg_count == 1 else 'waypoints'}")
        definition, factory = self.composer._prepare_setlist_occurrence(
            transaction, self.run.leg_hooks(), self.run.effects())
        whole = self.run.whole.copy()
        _require_hooks_off_the_drivetrain(definition, _whole_hooks(whole))
        _notice_recoveries_after(definition, self.run)
        return _ComposerNode(self.composer, self.run, definition, factory, whole)

    def metadata(self) -> _Metadata:
        definition = self.definition
        drive = _require_bindings()[0]
        requirements, identities = {drive}, {self.composer._authoring_id}
        owners = {drive: _route_name(definition)}
        for hook in tuple(definition["hooks"]) + tuple(_whole_hooks(self.whole)):
            identities.add(id(hook.command))
            for requirement in _requirements(hook.command):
                requirements.add(requirement)
                owners.setdefault(requirement, _hook_name(hook, definition))
        return _Metadata(frozenset(requirements), frozenset(identities), True, False,
                         owners=owners)

    def compile(self, context):
        definition = self.definition
        # a route that may be the first of its run to start is built to reset
        # odometry by its own setting, so warmup can plan it ahead; as its
        # drive starts, the step learns whether it is first.
        policy = "authored" if id(self) in context.first_candidates else "force_no_reset"
        context.add_path(definition["origin_alliance"])
        fallback = context.alliance_fallback
        # a run Tempo.update() drives never asks the scheduler about its routes.
        scheduler = _NO_SCHEDULER if context.direct else None
        command = _new_tempo_command(definition, self.factory, policy, fallback,
                                     scheduler)._in_run(
            context.run, _static_exit_heading(definition), *_exit_tolerances(definition))
        context.tempo_commands.append(command)
        step = _RouteStep(definition, command, self.whole, context.run, fallback,
                          definition.get("finally", ()))
        context.route_steps.append(step)
        return step


class _NativeNode(_Node):
    def __init__(self, command: Any) -> None:
        self.command = command

    def prepare(self, transaction):
        _native_hooks.prepare_at_freeze(self.command)
        return self

    def metadata(self) -> _Metadata:
        command = self.command
        owners = {requirement: f"the command '{name_of(command)}'"
                  for requirement in command_requirements(command)}
        return _Metadata(frozenset(command_requirements(command)), frozenset({id(command)}), False,
                         runs_when_disabled(command), interruption(command), owners)

    def compile(self, context):
        return _CommandLeaf(self.command, context.run,
                            _require_bindings()[0] in command_requirements(self.command))


# tests/fixtures/api/commandWorkflow.json, messages.checkStep
CHECK_STEP = ("[Tempo] a check given as a step would run once and not wait; wait for it"
              " with .wait_until(check)")


class _RefusedCheckNode(_Node):
    """a check written as a step, refused as the Setlist freezes: waiting is
    wait_until. Python tells a check from an action by a ``-> bool`` return
    annotation."""

    def prepare(self, transaction):
        raise ValueError(CHECK_STEP)

    def compile(self, context):
        raise RuntimeError(CHECK_STEP)


class _SetlistNode(_Node):
    """a nested Setlist, compiled into its parent's run."""

    def __init__(self, setlist: "Setlist", nested: Optional[_Definition] = None) -> None:
        self.setlist = setlist
        self.nested = nested

    def prepare(self, transaction):
        if self.nested is not None:
            return self
        return _SetlistNode(self.setlist, transaction.prepare_setlist(self.setlist))

    def metadata(self) -> _Metadata:
        return self.nested.metadata

    def compile(self, context):
        inner = self.nested.root.compile(context)
        compiled = _with_finally(inner, self.nested.finally_actions)
        # the actions run as the nested Setlist ends, so nothing flows out
        # through them
        context.starts_on(compiled, context.first_route(inner))
        # a nested Setlist with no actions of its own compiles to its child,
        # which may be a nested Setlist's scope already counted
        if compiled is not inner:
            context.set_start_scopes(compiled, (compiled,) + context.start_scopes(inner))
        return compiled


class _WaitNode(_Node):
    def __init__(self, seconds: float) -> None:
        self.seconds = seconds

    def compile(self, context):
        if context.direct:
            return _ClockWait(self.seconds)
        return _wpi_compat.commands2_factory("wait_seconds")(self.seconds)


class _SequenceNode(_Node):
    def __init__(self, children: Sequence[_Node]) -> None:
        self.children = tuple(children)

    def prepare(self, transaction):
        return _SequenceNode(tuple(child.prepare(transaction) for child in self.children))

    def metadata(self) -> _Metadata:
        return _union(self.children)

    def compile(self, context):
        if len(self.children) == 1:
            return self.children[0].compile(context)
        compiled = [child.compile(context) for child in self.children]
        _link_route_steps(compiled, context)
        if context.direct:
            sequence = _TempoGroup("sequence", compiled)
        else:
            sequence = _wpi_compat.commands2_factory("sequence")(*compiled)
        context.starts_on(sequence, context.first_route(compiled[0]))
        context.set_start_scopes(sequence, context.start_scopes(compiled[0]))
        context.ends_on(sequence, context.last_route(compiled[-1]))
        return sequence


class _GroupNode(_Node):
    def __init__(self, kind: str, children: Sequence[_Node]) -> None:
        self.kind = kind
        self.children = tuple(children)

    def prepare(self, transaction):
        prepared = tuple(child.prepare(transaction) for child in self.children)
        _validate_concurrent(prepared)
        return _GroupNode(self.kind, prepared)

    def metadata(self) -> _Metadata:
        return _union(self.children)

    def compile(self, context):
        compiled = [child.compile(context) for child in self.children]
        if context.direct:
            return _TempoGroup(self.kind, compiled)
        return _wpi_compat.commands2_factory(
            "parallel" if self.kind == "parallel" else "race")(*compiled)


class _DeadlineNode(_Node):
    def __init__(self, leader: _Node, companions: Sequence[_Node]) -> None:
        self.leader = leader
        self.companions = tuple(companions)

    def prepare(self, transaction):
        leader = self.leader.prepare(transaction)
        companions = tuple(child.prepare(transaction) for child in self.companions)
        _validate_concurrent((leader,) + companions)
        return _DeadlineNode(leader, companions)

    def metadata(self) -> _Metadata:
        return _union((self.leader,) + self.companions)

    def compile(self, context):
        leader = self.leader.compile(context)
        companions = [child.compile(context) for child in self.companions]
        if context.direct:
            return _TempoGroup("deadline", [leader] + companions)
        return _wpi_compat.commands2_factory("deadline")(leader, *companions)


class _Check:
    """what a ``when(...)`` checks: a supplier, or the auto clock reaching
    ``match_time_s`` when ``supplier`` is None."""

    def __init__(self, supplier: Optional[Callable[[], bool]], match_time_s: float = 0.0) -> None:
        self.supplier = supplier
        self.match_time_s = match_time_s

    def test(self, run: AutoRun) -> bool:
        if self.supplier is not None:
            return bool(self.supplier())
        start = run.start_s
        elapsed = 0.0 if math.isnan(start) else Setlist._now() - start
        return elapsed >= self.match_time_s


class _WhenNode(_Node):
    """one branch: ``yes`` when the check holds as the auto reaches it, else
    ``no``, which may be absent. Both sides are prepared and checked, and the
    branch holds the requirements of both."""

    def __init__(self, check: _Check, yes: _Node, no: Optional[_Node] = None) -> None:
        self.check = check
        self.yes = yes
        self.no = no

    def sides(self) -> tuple:
        return (self.yes,) if self.no is None else (self.yes, self.no)

    def prepare(self, transaction):
        return _WhenNode(self.check, self.yes.prepare(transaction),
                         None if self.no is None else self.no.prepare(transaction))

    def metadata(self) -> _Metadata:
        return _union(self.sides())

    def compile(self, context):
        return _Branch(self.check, self.yes.compile(context),
                       None if self.no is None else self.no.compile(context),
                       context.run, self.metadata())


class _CommandLeaf(Command):
    """a native step, run fresh as part of the auto's tree. It takes over from
    a recovery that is the same command or shares a subsystem with it; when
    that recovery does not allow interruption, the step does not run, the way
    the scheduler refuses a command."""

    def __init__(self, delegate: Any, run: Optional[AutoRun] = None,
                 drives: bool = False):
        super().__init__()
        self._delegate = delegate
        self._run = run
        self._drives = drives
        self._refused = False
        self.addRequirements(*command_requirements(delegate))
        self.setName(name_of(delegate))

    def initialize(self):
        self._refused = False
        if self._run is not None:
            blocker = self._run.blocker(self._delegate)
            if blocker is not None:
                self._refused = True
                _console.say(refused(self._delegate, blocker), file=sys.stderr)
                return
            self._run.claim(self._delegate)
            if self._drives:
                self._run.drive_command_started()
        self._delegate.initialize()

    def execute(self):
        if not self._refused:
            self._delegate.execute()

    def isFinished(self): return self._refused or finished(self._delegate)

    def end(self, interrupted):
        if not self._refused:
            self._delegate.end(interrupted)

    def runsWhenDisabled(self): return runs_when_disabled(self._delegate)
    def getInterruptionBehavior(self): return interruption(self._delegate)


class _RouteStep(Command):
    """one path run of an auto. It starts the run's whole-run ``run_before``
    commands and waits for them; then its drive starts. The first route of the
    auto to start resets odometry by its own setting and drives from where it
    was authored to start. Every later one compares the robot's live pose with
    the route's start in the route's runtime frame, and when the robot is
    outside the arrival tolerance of the route that just ended it drives there
    first; then the route runs. The connecting drive is a one-leg route in the
    route's frame and avoid settings at the default speed and control, with no
    hooks, no timeout and no odometry reset; its footprint counts the run's
    whole-run commands. The whole-run ``run`` commands on the match clock or
    a ``when`` condition run while it drives, connecting drive included; one
    at a fraction of the drive measures the route's own path and starts once
    the route drives. ``end_when`` and ``give_up_after`` end the step early.
    Then the whole-run ``run_after`` commands start, and the step waits for
    them.

    a route step followed in its sequence by another route step starts that
    step on the loop it ends. Where nothing is to happen at rest between the
    two (no whole-run ``run_after`` here, no whole-run ``run_before`` there,
    no ``run_before`` on the next route's first leg, and a next route with a
    start pose of its own), the route ends moving into the next drive: the
    next route, or the drive to its start. The core decides the speed and
    ends at rest where the route's last waypoint arrives stopped
    (``TempoAuto.flow_into``). While the route drives its last stretch, the
    next drive plans its first leg from where the route plans to hand over.
    A connecting drive flows into its route the same way."""

    _BEFORE, _DRIVE, _AFTER, _DONE = "before", "drive", "after", "done"

    def __init__(self, definition, route: TempoCommand, whole: Scope, run: AutoRun,
                 fallback_alliance: Callable[[], Optional[Alliance]],
                 route_finally: Sequence[Callable[[], Any]] = ()):
        super().__init__()
        self._definition = definition
        # the route's finally_do actions, run as the step ends however it ends.
        self._route_finally = tuple(route_finally)
        # whether this start has yet to run the route's finally_do actions.
        self._finally_due = False
        # the run's own state triggers and run_while commands, whose starts and
        # ends the core decides on the connecting drive and on the route, and
        # the state triggers that fired this run.
        self._core_once = [trigger.command for trigger in whole.triggers
                           if trigger.condition.kind not in
                           (Kind.MATCH_TIME, Kind.PREDICATE, Kind.PROGRESS)]
        self._core_level = [trigger.command for trigger in whole.whiles]
        self._fired_once: List[Any] = []
        route._step_hooks(self._core_once + self._core_level, self._core_fired)
        self._route = route
        self._whole = whole
        self._run = run
        self._fallback_alliance = fallback_alliance
        # the route step after this one in its sequence, which starts on the
        # loop this one ends; None where something else follows.
        self._next: Optional["_RouteStep"] = None
        # the finally_do scopes of the nested Setlists the step after this one
        # starts inside, outermost first: their actions run if that step
        # fails as this one starts it
        self._next_scopes: tuple = ()
        # this run started the step after it; and this step was started by
        # the one before it, so the initialize its group calls next is spent.
        self._handed_on = False
        self._prestarted = False
        # this step ended as it handed on, so the end its group calls next is
        # spent.
        self._ended_by_hand_on = False
        # this step runs the first loop the step before started it on.
        self._in_prestart = False
        # the connecting drive the step before built ahead from where it
        # planned to hand over; None where it built none.
        self._prebuilt: Optional[TempoCommand] = None
        self._hooks = RunHooks()
        # the whole-run commands, which the connecting drive counts toward its
        # footprint.
        self._effects = whole.effects()
        # the whole-run run_before or run_after command the step waits for now,
        # and those written after it, which start one at a time in written order.
        self._waiting_for: List[Any] = []
        self._queued: List[Any] = []
        self._phase = self._DONE
        self._connector: Optional[TempoCommand] = None
        # the drive has started but the route's start is not known yet: its
        # runtime's build is in flight, and the join is decided on the first
        # loop after it lands.
        self._awaiting_start = False
        self._route_started = False
        # the connecting drive of the latest run, kept after it ends; None when
        # none ran.
        self._last_connector: Optional[TempoCommand] = None
        self._drive_start_s = 0.0
        # which of its auto's routes this step's latest drive is, counting from 0.
        self._step = 0
        self._failed = False
        # the join under way needed a connecting drive that could not be built.
        self._connector_unbuilt = False
        self._trigger_fired: List[bool] = []
        self.addRequirements(*command_requirements(route))
        for command in whole.commands():
            requirements = _requirements(command)
            if requirements:
                self.addRequirements(*requirements)
        self.setName(name_of(route))
        if whole.run_on_failure is not None:
            route._on_leg_failure(self._fail)

    def initialize(self):
        if self._prestarted:
            # the step before started this one on the loop it ended
            self._prestarted = False
            return
        self._phase = self._BEFORE
        self._handed_on = False
        self._ended_by_hand_on = False
        self._route_started = False
        self._awaiting_start = False
        self._connector = None
        self._last_connector = None
        self._failed = False
        self._trigger_fired = [False] * len(self._whole.triggers)
        self._fired_once = []
        self._waiting_for = []
        self._queued = list(self._whole.run_before)
        self._finally_due = True
        # the route's run_while takes the watch over from the connecting drive.
        # The step that starts claims the watch: every root compiled from this
        # Setlist shares it, and only one of them runs at a time.
        self._whole.watching.test = self._hooks.contains
        self._run.step_hooks(self._hooks)
        if self._waited_out():
            self._begin_drive()

    def execute(self):
        """one loop of the step. Anything it runs that raises, such as the
        run's own end_when or a run predicate, ends the step at rest before
        the error leaves it: the route or connecting drive stops the chassis,
        as a route command's own execute does."""
        try:
            self._execute_phase()
            self._hand_on()
        except BaseException:
            try:
                self.end(True)
            except BaseException:
                pass
            # whatever failed, possibly at a join that was to carry speed, the
            # chassis stops
            try:
                self._route._stop_output()
            except BaseException:
                pass
            raise

    def _link_next(self, following: "_RouteStep", scopes: tuple = ()) -> None:
        """``following`` comes after this step in its sequence: it starts on
        the loop this step ends, and where nothing is to happen at rest
        between them, this step's route ends moving into it."""
        self._next = following
        self._next_scopes = tuple(scopes)
        definition = following._definition
        if (self._whole.run_after or following._whole.run_before
                or definition.get("starts_at_live_pose")
                or definition.get("reads_targets_at_start")
                or definition["segments"][0].run_before):
            return
        junction = self._definition.get("exit_junction")
        fraction = (junction.velocity_fraction if isinstance(junction, Junction.Smooth)
                    else 0.0)
        _flow_into(self._route, fraction, self._definition, definition, following._route)

    def _hand_on(self) -> None:
        """the step has ended: the route step after it starts on this loop."""
        following = self._next
        # a step started by the one before it on this loop hands on no
        # further: its sequence advances to the step after it as usual, so a
        # cancel reaches it
        if (following is None or self._phase != self._DONE or self._handed_on
                or self._in_prestart):
            return
        self._handed_on = True
        # this step's own end runs before the next step's first loop, so
        # nothing it ends or runs as it ends overrides that loop's command
        self.end(False)
        self._ended_by_hand_on = True
        # a step that fails as it starts here, ending itself, was never
        # reached by the groups around it: the finally_do actions of the
        # nested Setlists it starts inside run, innermost first, as they would
        # had those Setlists started and ended
        try:
            following._prestart()
        except BaseException as failure:
            # each scope once, a scope two nested Setlists share included
            scopes = list(dict.fromkeys(self._next_scopes))
            try:
                cleanup(*(scope._abandon for scope in reversed(scopes)))
            except BaseException:  # noqa: BLE001  (the step's own failure is the one raised)
                pass
            raise failure

    def _prestart(self) -> None:
        """start this step on the loop the step before it ends, and run its
        first loop there; the initialize its group calls next is spent. A
        start that fails ends the step before the failure leaves it, as a loop
        that fails does."""
        try:
            self.initialize()
        except BaseException:
            try:
                self.end(True)
            except BaseException:  # noqa: BLE001  (the start's own failure is the one raised)
                pass
            raise
        self._prestarted = True
        self._in_prestart = True
        try:
            self.execute()
        finally:
            self._in_prestart = False

    def _expect_next(self) -> None:
        """once the route drives the stretch it hands over from, have the
        next drive plan its first leg from where the route plans to hand the
        robot over."""
        following = self._next
        if following is None or not self._route_started:
            return
        exit = self._route._planned_exit()
        if exit is not None:
            config = self._route._running_config()
            translation, rotation = _exit_tolerances(self._definition)
            following._expect_entry(
                exit, _static_exit_heading(self._definition),
                translation if translation is not None
                else config.default_translation_tolerance_m,
                rotation if rotation is not None else config.default_rotation_tolerance_rad)

    def _expect_entry(self, exit: tuple, previous_static: bool, translation: float,
                      rotation: float) -> bool:
        """plan this step's first drive ahead from ``exit``, where the route
        before it plans to hand the robot over: (x, y, heading, vx, vy, omega)
        in the runtime frame, then the handover distance and whether the core
        flows that route into this one's route. This route's first leg where
        the core flows into it, and otherwise a connecting drive built now
        from there. Where the core flows into the route but the planned
        handoff stands within half the previous route's tolerances
        (``translation``, ``rotation``) of needing a drive to the start, that
        drive is built too, so the join never builds one on the robot loop.
        Asked each loop; the core plans again only when the handoff moves.
        False while a runtime it needs is still being built."""
        start = self._route._upcoming_start_ahead()
        if start is None:
            return False
        handoff = as_pose((exit[0], exit[1], exit[2]))
        if exit[7] == 1.0:
            compare = compares_heading(previous_static,
                                       _entry_heading_free(self._definition["segments"]))
            planned = (exit[3], exit[4], exit[5], exit[6], 1.0)
            if self._prebuilt is None and needs_connector(
                    handoff, start, compare, Tempo.config().is_differential(),
                    translation / 2.0, rotation / 2.0, planned):
                self._prebuilt = self._build_connector(handoff, start, True)
            if self._prebuilt is not None:
                self._prebuilt._expect_entry(exit)
            return self._route._expect_entry(exit)
        if self._prebuilt is None:
            self._prebuilt = self._build_connector(handoff, start, True)
            if self._prebuilt is None:
                return True
        return self._prebuilt._expect_entry(exit)

    def _execute_phase(self) -> None:
        self._hooks.promote()
        if self._phase == self._BEFORE:
            self._hooks.execute()
            if self._waited_out():
                self._begin_drive()
        elif self._phase == self._DRIVE:
            self._drive()
            self._hooks.execute()
        elif self._phase == self._AFTER:
            self._hooks.execute()
            if self._waited_out():
                self._phase = self._DONE

    def _drive(self) -> None:
        whole = self._whole
        if whole.end_when is not None and whole.end_when():
            self._end_drive(True, False)
            return
        if (whole.give_up_after_s is not None
                and Setlist._now() - self._drive_start_s >= whole.give_up_after_s):
            self._fail()
            self._end_drive(True, True)
            return
        if whole.triggers:
            self._fire_due_triggers()
        if self._awaiting_start:
            # the join decided now starts its drive on this loop
            self._join()
            if self._awaiting_start or self._phase != self._DRIVE:
                return
        if not self._route_started:
            connector = self._connector
            connector.execute()
            self._expect_route()
            if not finished(connector):
                return
            left = connector._flow_left
            connector.end(False)
            if connector._run_failed():
                self._fail_join()
                return
            # the route starts on the loop its connecting drive ends
            self._start_route(left)
        self._route.execute()
        if finished(self._route):
            self._route.end(False)
            self._end_drive(False, self._route._run_failed())
            return
        self._expect_next()

    def isFinished(self):
        return self._phase == self._DONE

    def end(self, interrupted):
        if self._ended_by_hand_on:
            self._ended_by_hand_on = False
            return
        operations = []
        if self._phase == self._DRIVE:
            if self._route_started:
                operations.append(lambda: self._route.end(interrupted))
            else:
                running = self._connector
                if running is not None:
                    operations.append(lambda: running.end(interrupted))
                elif self._awaiting_start:
                    operations.append(self._route._stop_output)
                # the route's runtime was built for a start that will not come.
                operations.append(self._route._discard_upcoming)
        operations.append(self._drop_prebuilt)
        operations.append(self._hooks.end_all)
        operations.append(lambda: self._run.release_step_hooks(self._hooks))
        # a step ended twice, once as a loop raises and again as its group ends,
        # runs its finally_do actions once.
        if self._finally_due:
            self._finally_due = False
            operations.extend(self._route_finally)
        self._queued = []
        self._connector = None
        self._awaiting_start = False
        self._phase = self._DONE
        cleanup(*operations)

    def _begin_drive(self) -> None:
        """the whole-run run_before commands are done; the drive starts."""
        self._phase = self._DRIVE
        self._drive_start_s = Setlist._now()
        first = self._run.starts_first_route()
        self._step = self._run.next_step()
        self._route._set_step(self._step)
        self._route._set_reset_policy("authored" if first else "force_no_reset")
        # a route with no start pose starts wherever the robot is, so nothing
        # drives to it
        if first or self._definition.get("starts_at_live_pose"):
            self._start_route()
        else:
            self._join()

    def _join(self) -> None:
        """decide the join from the live pose and the route's start, then
        start the connecting drive or the route. While the route's runtime is
        still being built, its start is not known: the step slows the chassis
        within the limits, from the motion a route that flowed into it left,
        since a drivetrain command before it may have left one standing, and a
        later loop decides from the slowed motion."""
        start = self._route._upcoming_start()
        if start is None and self._route._start_failed():
            # the route's runtime could not be built: starting it fails the drive
            self._awaiting_start = False
            self._start_route()
            return
        if start is None:
            self._awaiting_start = True
            # slow from the motion the route before left; the join decides
            # from the robot's slowed motion, or from rest once it has stopped
            self._run.slow_join_flow(self._route._hold_for_join(self._run.join_flow))
            if self._route._start_failed():
                self._awaiting_start = False
                self._start_route()
            return
        self._awaiting_start = False
        self._connector_unbuilt = False
        self._connector = self._connector_from_live_pose(start)
        self._last_connector = self._connector
        self._drop_prebuilt()
        if self._route._start_failed():
            # the pose callback raised as the join read it: the route fails as
            # it starts
            self._start_route()
            return
        if self._connector_unbuilt:
            self._fail_join()
            return
        flow = self._run.join_flow
        if self._connector is not None:
            self._connector._flow_entry = flow[:3] if flow is not None else None
            self._connector.initialize()
        else:
            self._start_route(flow)

    def _start_route(self, flow: Optional[tuple] = None) -> None:
        """start the route, from the motion ``flow`` names where the drive
        before it ended moving into it."""
        self._connector = None
        self._route_started = True
        self._route._flow_entry = flow[:3] if flow is not None else None
        self._route.initialize()

    def _fail_join(self) -> None:
        """the connecting drive failed: its leg gave up, stalled or had no
        route, a fault stopped it, or it could not be built. The run fails as
        one that gave up does: its run_on_failure starts, its route does not
        drive and its run_after commands are skipped. The chassis is commanded
        to rest, and the next join decides from rest."""
        self._connector = None
        try:
            self._route._stop_output()
        except Exception as failure:  # noqa: BLE001 - the run fails either way
            self._route._say_ending_failed(failure)
        self._run.clear_join_flow()
        self._fail()
        self._end_drive(True, True)

    def _expect_route(self) -> None:
        """have the route plan its first leg from where its connecting drive
        plans to hand the robot over, asked each loop as ``_expect_entry``
        is."""
        exit = self._connector._planned_exit()
        if exit is not None:
            self._route._expect_entry(exit)

    def _drop_prebuilt(self) -> None:
        """release a connecting drive built ahead that the join did not run."""
        prebuilt, self._prebuilt = self._prebuilt, None
        if prebuilt is not None and prebuilt is not self._connector:
            prebuilt._discard_upcoming()

    def _end_drive(self, early: bool, failed: bool) -> None:
        """the drive is over: it arrived, or ``early`` it was ended by
        ``end_when`` or ``give_up_after``, or by its connecting drive failing.
        Its whole-run commands end and the run_after commands start, unless
        the run ``failed``: it gave up, its connecting drive failed, its route
        could not start or faulted, or its last leg failed. Its run_on_failure
        covers that ending."""
        if early:
            if self._route_started:
                self._route._end_early()
            else:
                if self._connector is not None:
                    self._connector._end_early()
                elif self._awaiting_start:
                    self._route._stop_output()
                self._route._discard_upcoming()
        self._connector = None
        self._awaiting_start = False
        during = [trigger.command for trigger in self._whole.triggers]
        during.extend(self._core_level)
        self._hooks.end(during)
        self._phase = self._AFTER
        self._waiting_for = []
        self._queued = [] if failed else list(self._whole.run_after)
        if self._waited_out():
            self._phase = self._DONE

    def _waited_out(self) -> bool:
        """whether the commands the step waits for have all ended. The one
        running is dropped once it ends and the next written starts, skipping
        any a running command refuses."""
        self._waiting_for = [c for c in self._waiting_for
                             if self._hooks.contains(c) or self._route._runs_hook(c)]
        while not self._waiting_for and self._queued:
            following = self._queued.pop(0)
            if self._start_hook(following):
                self._waiting_for.append(following)
        return not self._waiting_for

    def _fire_due_triggers(self) -> None:
        for index, trigger in enumerate(self._whole.triggers):
            if self._trigger_fired[index]:
                continue
            if self._due(trigger.condition):
                self._trigger_fired[index] = True
                self._start_hook(trigger.command)

    def _due(self, condition: Condition) -> bool:
        if condition.kind is Kind.PROGRESS:
            return False
        if condition.kind is Kind.MATCH_TIME:
            start = self._run.start_s
            elapsed = 0.0 if math.isnan(start) else Setlist._now() - start
            return elapsed >= condition.value
        if condition.kind is Kind.PREDICATE:
            return bool(condition.predicate())
        # a fraction or a state: the core fires it on the route's first leg.
        return False

    def _start_hook(self, command: Any) -> bool:
        """start a whole-run command. One already running keeps running. It
        takes over from a hook, recovery or whole-run command that is the same
        command or shares a subsystem with it, unless that one does not allow
        interruption. Returns whether it runs."""
        if self._hooks.contains(command) or self._route._runs_hook(command):
            return True
        blocker = self._hooks.blocker(command)
        if blocker is None:
            blocker = self._route._hook_blocker_for(command)
        if blocker is None:
            blocker = self._run.blocker(command)
        if blocker is not None:
            _console.say(refused(command, blocker), file=sys.stderr)
            return False
        self._hooks.interrupt(command)
        self._route._claim_hooks_for(command)
        self._run.claim(command)
        bind = getattr(command, "_bind_run", None)
        if callable(bind):
            bind(self._run)
        self._hooks.start(command)
        return True

    def _core_fired(self, command: Any, end: bool) -> None:
        """a start or an end the core decided, on the connecting drive or the
        route, for one of the run's own state triggers or run_while commands. A
        state trigger starts once a run; a run_while command starts and ends
        with its state, and one already running when the route takes the watch
        over from the connecting drive keeps running."""
        if self._phase != self._DRIVE:
            return
        if end:
            self._hooks.end([command])
            return
        level = any(command is own for own in self._core_level)
        if not level:
            if any(command is fired for fired in self._fired_once):
                return
            self._fired_once.append(command)
        self._start_hook(command)

    def _fail(self) -> None:
        """a leg failed, a fault stopped the route, the connecting drive failed
        or the run gave up: the whole-run recovery starts, once a run."""
        recovery = self._whole.run_on_failure
        if self._failed or recovery is None:
            return
        self._failed = True
        blocker = self._route._hook_blocker_for(recovery)
        if blocker is None:
            blocker = self._run.blocker(recovery)
        if blocker is not None:
            _console.say(refused(recovery, blocker), file=sys.stderr)
            return
        self._route._claim_hooks_for(recovery)
        self._run.adopt(recovery)

    def _connector_from_live_pose(self, start: Any) -> Optional[TempoCommand]:
        """the connecting drive to ``start``, or None when the robot is at
        it."""
        live = self._route._join_pose()
        if live is None:
            return None
        # inside the arrival tolerance of the route that just ended, or the
        # configured default when no route precedes this one, the robot is at
        # the start.
        config = Tempo.config()
        translation = self._run.join_translation_tolerance_m
        rotation = self._run.join_rotation_tolerance_rad
        if math.isnan(translation):
            translation = config.default_translation_tolerance_m
        if math.isnan(rotation):
            rotation = config.default_rotation_tolerance_rad
        compare = compares_heading(self._run.compare_heading,
                                   _entry_heading_free(self._definition["segments"]))
        # a route the core ended moving into a drive to this start planned its
        # exit for that drive: it runs, wherever the robot reads
        flow = self._run.join_flow
        core_connects = flow is not None and len(flow) > 4 and flow[4] == 0.0
        if not core_connects and not needs_connector(live, start, compare,
                                                     config.is_differential(), translation,
                                                     rotation, flow):
            return None
        drive = self._prebuilt
        if drive is None:
            drive = self._build_connector(live, start, False)
        self._connector_unbuilt = drive is None
        if drive is not None:
            drive._set_step(self._step)
            _route_log.connect(self._step, live, start)
        return drive

    def _build_connector(self, origin: Any, start: Any,
                         ahead: bool) -> Optional[TempoCommand]:
        """the connecting drive from ``origin`` to ``start``, both in the
        runtime frame, flowing into the route where its first leg runs no
        ``run_before``; None where it cannot be built, with a console line
        unless it is built ``ahead`` of the join, which builds it again from
        the live pose."""
        try:
            # the connecting drive is authored in the route's frame, so the
            # pose it leaves from goes there too.
            if self._route._upcoming_flipped():
                pack = Tempo.pack()
                origin = Mirroring.flip_pose(origin, pack._center(), pack.symmetry_code())
            definition, factory = Composer._connector_occurrence(
                self._definition, origin, self._effects)
            drive = _new_tempo_command(definition, factory, "force_no_reset",
                                       self._fallback_alliance,
                                       self._route._scheduler)._in_run(
                self._run, True, *_exit_tolerances(definition))
            drive._set_step(self._step)
            drive._step_hooks(self._core_once + self._core_level, self._core_fired)
            if not self._definition["segments"][0].run_before:
                # a connecting drive arrives through its route's start
                _flow_into(drive, 1.0, definition, self._definition, self._route)
            return drive
        except Exception as failure:
            if not ahead:
                _console.say(f"[Tempo] the drive to the next route's start could not be built"
                      f" ({failure}); the run fails", file=sys.stderr)
            return None


class _Branch(Command):
    """a ``when(...)``: as it starts it makes its check once and runs the side
    it picked, or nothing when the check is false and there is no
    ``otherwise``. It holds the requirements of both sides."""

    def __init__(self, check: _Check, yes: Any, no: Optional[Any], run: AutoRun,
                 metadata: _Metadata):
        super().__init__()
        self._check = check
        self._yes = yes
        self._no = no
        self._run = run
        self._metadata = metadata
        self._chosen: Optional[Any] = None
        requirements = set(command_requirements(yes))
        if no is not None:
            requirements.update(command_requirements(no))
        if requirements:
            self.addRequirements(*requirements)
        self.setName("when")

    def initialize(self):
        self._chosen = self._yes if self._check.test(self._run) else self._no
        if self._chosen is not None:
            self._chosen.initialize()

    def execute(self):
        if self._chosen is not None:
            self._chosen.execute()

    def isFinished(self):
        return self._chosen is None or finished(self._chosen)

    def end(self, interrupted):
        running, self._chosen = self._chosen, None
        if running is not None:
            running.end(interrupted)

    def runsWhenDisabled(self): return self._metadata.runs_disabled
    def getInterruptionBehavior(self): return self._metadata.interruption


# how many loops pass between two asks for the plans of the routes ahead of a
# running auto: 100 ms.
_PLANS_AHEAD_EVERY = 5


class _FreshRoot(Command):
    """the command a Setlist hands out: each initialize compiles a fresh tree
    and a fresh AutoRun, or runs the one a warmup compiled. It starts the auto
    clock on its first loop and executes the run's recoveries after the tree
    each loop. When the tree finishes with recoveries still running, a root the
    scheduler runs directly ends and schedules each as its own RecoveryTail;
    the scheduler takes those up after its loop, before it restores default
    commands. A root inside a larger command, a decorator included, runs them
    to the end. Interrupting the root ends its recoveries. The root carries the
    Setlist's name.

    A ``direct`` root is the one ``start()`` runs, with no scheduler: its
    groups and waits are Tempo's own, and it runs its recoveries to the end
    itself."""

    def __init__(self, definition: _Definition, direct: bool = False,
                 owner: Optional[Auto] = None):
        super().__init__()
        self._definition = definition
        self._direct = direct
        # the auto that keeps this root, whose other root it ends a run on as
        # it starts; None for a command robot code made
        self._owner = owner
        # whether a run of this root commands the drivetrain
        self._drives = definition.metadata.route_bearing
        self._current = None
        self._run: Optional[AutoRun] = None
        self._current_done = False
        # the run ended on a failure; the root reports itself finished until
        # it starts again.
        self._faulted = False
        self._routes: list = []
        self._running = False
        # how many runs have started, for an auto that asks whether the run its
        # start() scheduled has ended.
        self._starts = 0
        # the routes of the run that have yet to start and whose plans the
        # warm-up had not asked for as the run started, and the loops since
        # they were last asked for.
        self._plans_ahead: list = []
        self._plans_ahead_loops = 0
        # whether this root builds its routes' runtimes ahead of every run: a
        # registered auto's root, which lives as long as the registry.
        self._prebuilds = False
        # the root whose warm-up this one takes over as it starts, or None:
        # the root pre-planning warms for the auto a command robot code made
        # runs.
        self._warm_source: Optional[Callable[[], Optional["_FreshRoot"]]] = None
        # the chooser option running this root (``_auto_option``), which the
        # scheduler holds in its place; None otherwise.
        self._through: Optional[Command] = None
        self.addRequirements(*definition.metadata.requirements)
        self.setName(definition.name)
        # the tree is compiled here, so the first initialize never compiles on
        # the loop.
        self._compile_ahead()

    def _warm_from(self, source: Callable[[], Optional["_FreshRoot"]]) -> "_FreshRoot":
        """take over what ``source``'s root warmed when this root starts
        unwarmed."""
        self._warm_source = source
        return self

    def _adopt_warmed(self) -> None:
        """a root robot code made for an auto starts on the tree its auto's
        pre-planning warmed: where this root holds no warm-up of its own and
        the warmed root, of the same kind and not running, holds one, the two
        swap their compiled trees. Both trees come from the same routes and
        hooks, so the warmed one runs here and the other is left to the warmed
        root, which the start then drops as it drops every other warm-up. A
        warmed root of the other kind, the one ``Tempo.update()`` runs under a
        root the scheduler runs, keeps its tree, whose groups are its own, and
        hands each route's runtime and build to the same route of this root's
        tree: both build a route from the same occurrence.
        Mirrors Java ``FreshRootCommand.adoptWarmed``."""
        if self._warm_source is None or self._current is None or self._warms():
            return
        source = self._warm_source()
        if (source is None or source is self
                or source._running or source._scheduled() or source._current is None
                or not source._warms()):
            return
        if source._direct != self._direct:
            # the source is this root's own auto, or the auto of the route a
            # command robot code made drives: the same routes in the same order
            warmed = source._routes
            if len(warmed) != len(self._routes):
                return
            for route, other in zip(self._routes, warmed):
                route._take_warmup(other)
            return
        (self._current, self._run, self._routes,
         source._current, source._run, source._routes) = (
            source._current, source._run, source._routes,
            self._current, self._run, self._routes)

    def _warms(self) -> bool:
        """whether a route of the compiled tree holds a runtime or a build its
        warm-up began."""
        return any(route._holds_warmup() for route in self._routes)

    def _compile_ahead(self) -> None:
        """compile the tree the next initialize adopts, where it can be
        compiled now. A tree that cannot is compiled by the next warm-up or
        initialize, which reports the failure."""
        try:
            self._compile()
        except Exception:  # noqa: BLE001 - the next warm-up or start compiles and reports it
            self._current = None
            self._run = None
            self._routes = []

    def _prebuild(self, one_route: bool = False) -> None:
        """build the runtimes of the next run's routes on the background
        helper, with no plans, and again after every run: a registered auto's
        root, so a start nobody warmed adopts them. With ``one_route``, only
        the first route that needs a build: a robot loop hands over one, since
        each runs milliseconds of Python under the GIL on a roboRIO."""
        self._prebuilds = True
        if self._running or self._scheduled():
            return
        if self._current is None:
            self._compile_ahead()
        for route in self._routes:
            had = route._build
            route._prebuild()
            if one_route and route._build is not had:
                return

    def _refresh_prebuilt(self) -> bool:
        """hand the background helper one build of a route of the next run
        that holds no runtime, or one resolved for an alliance since changed
        (``TempoCommand._refresh_prebuilt``): a registered auto's root, compiled
        and not running. Returns whether a build was handed over."""
        if not self._prebuilds or self._current is None or self._running or self._scheduled():
            return False
        return any(route._refresh_prebuilt() for route in self._routes)

    def warmup(self) -> None:
        """compile the next run now, while the robot is disabled, and build
        every route's runtime; a route that could be the first to start and
        resets odometry also takes its first plan, both sides of a ``when``
        included. The next initialize runs that tree. Called again, it compiles
        nothing and rebuilds only a runtime resolved for an alliance that has
        since changed. The runtimes are built on a background thread: a call
        starts the work or takes in what it finished, and returns. Ignored
        while the root runs. Mirrors Java ``Warmable.warmup()`` on the
        Setlist's command."""
        if self._running or self._scheduled():
            return
        _loop_priority.check_once()
        _warm_selection.warming(self)
        from .. import _live_config
        _live_config.poll(Setlist._now())
        try:
            self._warmup_here()
            _route_log.pre_plan(self.getName(), self)
        finally:
            for route in self._routes:
                route._warm_counts = None

    def _warmup_here(self) -> None:
        """:meth:`warmup` without counting as a command robot code warms."""
        if self._running or self._scheduled():
            return
        if self._current is None:
            self._compile()
        for route in self._routes:
            route._warmup_here()

    def warm_progress(self) -> WarmProgress:
        """how the pre-planning of every route in the compiled run stands,
        summed; ready once the run is compiled and every route's is. Mirrors
        Java ``Warmable.warmProgress()`` on the Setlist's command."""
        if self._running or self._current is None:
            return NOT_WARMED
        progress = WarmProgress(0, 0, True)
        for route in self._routes:
            progress = progress._plus(route.warm_progress())
        return progress

    def _drop_warmup(self) -> None:
        """drop every runtime and plan the warm-up built, unless the root
        runs. The compiled tree has not run, so the next run adopts it and its
        initialize compiles nothing."""
        if self._running or self._scheduled():
            return
        cleanup(*(route._discard_upcoming for route in self._routes))

    def _scheduled(self) -> bool:
        """whether the scheduler runs this root directly, itself or through
        the chooser option running it; never for a direct root, which no
        scheduler runs."""
        return not self._direct and Setlist._scheduler_port.is_scheduled(_holder(self))

    def _compile(self) -> None:
        self._run = AutoRun()
        self._run.auto_name = self._definition.name
        context = _CompileContext(self._run, self._definition.first_candidates, self._direct)
        self._current = self._definition.root.compile(context)
        self._routes = list(context.tempo_commands)

    def initialize(self):
        if self._owner is not None:
            if not self._owner._end_other_run(self):
                if not self._running:
                    self._faulted = True
                return
            self._owner._note_run(self)
        _loop_priority.check_once()
        self._adopt_warmed()
        # the plans other autos make ahead stop as this one starts
        _warm_selection.starting(self)
        if self._current is None:
            self._compile()
        self._running = True
        self._starts += 1
        self._current_done = False
        self._faulted = False
        # the run has started: every build a warm-up left in flight is now one
        # a loop will wait for.
        for route in self._routes:
            route._hurry_build()
        try:
            self._current.initialize()
        except Exception as failure:
            if not self._fault(failure):
                raise
            return
        # hurrying a build stops its plan requests. A route the run has yet to
        # reach asks for its plans again while the routes before it drive.
        self._plans_ahead = [route for route in self._routes if route._plans_due_ahead()]
        self._plans_ahead_loops = 0

    def _plan_ahead(self) -> None:
        """ask for the plans of the routes ahead, every 100 ms, and forget
        those with none left to ask."""
        self._plans_ahead_loops += 1
        if self._plans_ahead_loops < _PLANS_AHEAD_EVERY:
            return
        self._plans_ahead_loops = 0
        self._plans_ahead = [route for route in self._plans_ahead
                             if route._plan_ahead_of_start()]

    def _fault(self, failure: Exception) -> bool:
        """end this run because ``failure`` left its tree: a hook raised, a
        factory made a command the auto does not hold the subsystems for, or
        anything else the tree runs failed. The whole auto ends as
        interrupted, with its routes, steps, recoveries and ``finally_do``
        actions, the drivetrain is sent zero, and one console line says what
        failed. The root then reports itself finished, so whatever runs it,
        the scheduler or ``Tempo.update()``, ends it and releases what it
        requires, and the failure stops here instead of reaching the robot
        loop. Returns False for a throwaway root of the warm-up, whose caller
        takes the failure. Mirrors Java ``FreshRootCommand.fault``;
        ``tests/fixtures/api/runnableAcceptance.json``, ``autoFailure``."""
        if _console.in_private():
            return False
        try:
            self._end_run(True)
        except Exception:  # noqa: BLE001 - the failure that ended the run is the one said
            pass
        stopped = self._stop_drivetrain()
        self._faulted = True
        _console.fatal(_native_hooks.auto_ended_line(self._definition.name, failure, stopped))
        return True

    def _give_up(self) -> None:
        """end this run now because the auto's other root is starting one. A
        cancel made inside a scheduler loop lands as it ends, so until then
        this root reports itself finished, as after a failure."""
        port = Setlist._scheduler_port
        if port.is_scheduled(self):
            port.cancel(self)
        if self._running:
            self._faulted = True
            self.end(True)

    @staticmethod
    def _stop_drivetrain() -> bool:
        """send zero through the bound drivetrain, after a run that ended on a
        failure: whatever failed, a step that drove the drivetrain itself
        included, no speed it commanded stays behind. Returns whether zero
        was sent; False where no drivetrain is bound or the call raised."""
        bound = Setlist._bindings
        if bound is None:
            return False
        try:
            from .._geometry import _Speeds, out_speeds
            bound[3](out_speeds(_Speeds.ZERO))
        except Exception:  # noqa: BLE001 - the failure that ended the run is the one said
            return False
        return True

    def execute(self):
        # held here: a step this loop runs can end the root from inside it.
        current, run = self._current, self._run
        if self._faulted or current is None or run is None:
            return
        try:
            if math.isnan(run.start_s):
                run.mark_start(Setlist._now())
            if not self._current_done:
                current.execute()
            if self._run is run:
                run.execute()
                if self._plans_ahead:
                    self._plan_ahead()
        except Exception as failure:
            if not self._fault(failure):
                raise

    def isFinished(self):
        if self._faulted:
            return True
        current, run = self._current, self._run
        if current is None or run is None:
            return False
        try:
            if not self._current_done and finished(current):
                # the tree is done; recoveries it started may still be running.
                self._current_done = True
                current.end(False)
        except Exception as failure:
            if not self._fault(failure):
                raise
            return True
        return self._current_done and (run.idle() or self._scheduled())

    def end(self, interrupted):
        """end the run. A failure as it ends, such as a ``finally_do`` action
        that raises, is said on the console and stops here: everything else
        the end releases has been released."""
        try:
            self._end_run(interrupted)
        except Exception as failure:
            if _console.in_private():
                raise
            stopped = self._stop_drivetrain()
            _console.fatal(_native_hooks.auto_ended_line(self._definition.name, failure, stopped))

    def _end_run(self, interrupted):
        # a root that is not running ends nothing: its tree is the next run's,
        # and only what its warm-up built is dropped.
        if not self._running:
            cleanup(*(route._discard_upcoming for route in self._routes))
            return
        tree, run, done, routes = self._current, self._run, self._current_done, self._routes
        self._current = None
        self._run = None
        self._current_done = False
        self._plans_ahead = []
        self._routes = []
        self._running = False
        operations = []
        if tree is not None and not done:
            operations.append(lambda: tree.end(interrupted))
        if run is not None and not run.idle():
            if interrupted or self._direct:
                operations.append(run.end)
            else:
                operations.extend(
                    lambda tail=tail: Setlist._scheduler_port.schedule(tail)
                    for tail in run.hand_off())
        operations.extend(self._definition.finally_actions)
        # routes that never ran still hold the runtimes built for them ahead of
        # time.
        operations.extend(route._discard_upcoming for route in routes)
        # the next run's tree is compiled on the next loop, so neither the loop
        # the run ends on, which drives its last route, nor the next
        # initialize compiles it; where no next loop runs that work, now
        prepare = [self._compile_ahead]
        if self._prebuilds and _auto_registry.warms_while_disabled():
            prepare.append(self._prebuild)
        if _auto_registry.runs_next_loop_work(self._direct):
            _auto_registry.on_next_loop(self._prepare_next_run)
        else:
            operations.extend(prepare)
        cleanup(*operations)

    def _prepare_next_run(self) -> None:
        """compile the next run's tree, and for a registered auto build its
        routes' runtimes ahead, on the loop after a run ended, unless a run
        has started since."""
        if self._running or self._scheduled() or self._current is not None:
            return
        self._compile_ahead()
        if self._prebuilds and _auto_registry.warms_while_disabled():
            self._prebuild()

    def runsWhenDisabled(self): return self._definition.metadata.runs_disabled
    def getInterruptionBehavior(self): return self._definition.metadata.interruption


class _TempoGroup(Command):
    """a sequence, parallel group, race or deadline group a direct root
    compiles to in place of commands2's, run as commands2 runs its groups: a
    sequence runs each member to its end in turn, the next starting on the loop
    the one before it ends; a parallel group runs all until every one has
    ended; a race ends all once any finishes, each as interrupted unless it
    finished; a deadline group ends the rest, interrupted, once its first
    member finishes. Mirrors Java ``Setlist.PrivateGroup``."""

    def __init__(self, kind: str, members: Sequence[Any]) -> None:
        super().__init__()
        self._kind = kind
        self._members = list(members)
        self._running = [False] * len(self._members)
        self._index = 0
        self._finished = False
        requirements = set()
        for member in self._members:
            requirements.update(command_requirements(member))
        if requirements:
            self.addRequirements(*requirements)

    def initialize(self):
        self._finished = False
        if self._kind == "sequence":
            self._index = 0
            if self._members:
                self._members[0].initialize()
            return
        for index, member in enumerate(self._members):
            member.initialize()
            self._running[index] = True

    def execute(self):
        if self._kind == "sequence":
            if self._index >= len(self._members):
                return
            current = self._members[self._index]
            current.execute()
            if finished(current):
                current.end(False)
                self._index += 1
                if self._index < len(self._members):
                    self._members[self._index].initialize()
            return
        if self._kind == "race":
            for member in self._members:
                member.execute()
                if finished(member):
                    self._finished = True
            return
        for index, member in enumerate(self._members):
            if not self._running[index]:
                continue
            member.execute()
            if finished(member):
                member.end(False)
                self._running[index] = False
                if self._kind == "deadline" and index == 0:
                    self._finished = True

    def isFinished(self):
        if self._kind == "sequence":
            return self._index >= len(self._members)
        if self._kind == "parallel":
            return not any(self._running)
        return self._finished

    def end(self, interrupted):
        # every member ends, and the first error rises once they all have.
        if self._kind == "sequence":
            operations = []
            if interrupted and 0 <= self._index < len(self._members):
                current = self._members[self._index]
                operations.append(lambda: current.end(True))
            self._index = -1
            cleanup(*operations)
            return
        if self._kind == "race":
            cleanup(*[(lambda member=member: member.end(not finished(member)))
                      for member in self._members])
            return
        operations = []
        for index, member in enumerate(self._members):
            if self._running[index]:
                operations.append(lambda member=member: member.end(True))
            self._running[index] = False
        cleanup(*operations)

    def runsWhenDisabled(self):
        return all(runs_when_disabled(member) for member in self._members)

    def getInterruptionBehavior(self):
        if any(interruption(member) == CANCEL_SELF
               for member in self._members):
            return CANCEL_SELF
        return CANCEL_INCOMING


class _ClockWait(Command):
    """a wait of ``seconds`` on the Setlist clock, for a direct root."""

    def __init__(self, seconds: float) -> None:
        super().__init__()
        self._seconds = seconds
        self._started = 0.0

    def initialize(self):
        self._started = Setlist._now()

    def isFinished(self):
        return Setlist._now() - self._started >= self._seconds

    def runsWhenDisabled(self):
        return True


def _with_finally(inner: Any, actions: Sequence[Callable[[], Any]]) -> Any:
    """``inner``, running ``actions`` as it ends when there are any."""
    return _Finally(inner, actions) if actions else inner


class _Finally(Command):
    """a command that runs ``actions`` in order as it ends, however it ends,
    after the command it wraps: a Setlist's ``finally_do`` actions."""

    def __init__(self, inner: Any, actions: Sequence[Callable[[], Any]]) -> None:
        super().__init__()
        self._inner = inner
        self._actions = tuple(actions)
        requirements = set(command_requirements(inner))
        if requirements:
            self.addRequirements(*requirements)
        self.setName(name_of(inner))

    # whether this start has yet to run its actions: they run once however
    # often it ends.
    _due = False

    def initialize(self):
        self._due = True
        self._inner.initialize()

    def _abandon(self):
        """run the actions for a start the group around this one never made:
        a route linked into this nested Setlist failed as the route before it
        started it."""
        self._due = False
        cleanup(*self._actions)

    def execute(self): self._inner.execute()
    def isFinished(self): return finished(self._inner)

    def end(self, interrupted):
        if not self._due:
            return
        self._due = False
        cleanup(lambda: self._inner.end(interrupted), *self._actions)

    def runsWhenDisabled(self): return runs_when_disabled(self._inner)
    def getInterruptionBehavior(self): return interruption(self._inner)


# tests/fixtures/api/commandWorkflow.json, messages.hookDrives
_HOOK_DRIVES = ("[Tempo] the Setlist given to {hook} drives ({what}); a hook runs while its"
                " route drives and cannot drive itself. Give it a Setlist with no drive, or"
                " make the Setlist its own step with .then(...)")

# the hook names a Setlist hook is refused under, as Java spells its methods.
_JAVA_VERB = {"run_before": "runBefore", "run_after": "runAfter", "run": "run",
              "run_while": "runWhile"}


class _SetlistHook(_native_hooks._NativeHook):
    """a drive-free Setlist run as a hook of a route, in place of a command:
    each time it starts it compiles a fresh tree of the Setlist's steps, with
    Tempo's own groups, and runs it to its end, its ``match_time`` checks
    counting from the start of the auto that runs it; its ``finally_do``
    actions run as it ends. It requires what the Setlist's steps require. It
    freezes the Setlist as its route freezes and refuses one with a drive, or a
    step that requires the drivetrain, since the route drives."""

    def __init__(self, verb: str, setlist: "Setlist") -> None:
        super().__init__(setlist, verb)
        self.name = setlist._name
        self._definition: Optional[_Definition] = None
        self._bound_run: Optional[AutoRun] = None
        self._tree: Any = None

    def prepare_at_freeze(self) -> None:
        # the Setlist's own freeze, which a step ahead of a pick may have
        # dropped since this hook last read it (``_ahead``)
        definition = self.source._freeze()
        if definition is self._definition:
            return
        drive = _require_bindings()[0]
        what = _driving_step(definition.root, drive)
        if what is not None:
            raise ValueError(_HOOK_DRIVES.format(
                hook=_JAVA_VERB.get(self.verb, self.verb), what=what))
        self._definition = definition
        self.requirements = frozenset(definition.metadata.requirements)

    def _bind_run(self, run: AutoRun) -> None:
        self._bound_run = run

    def initialize(self) -> None:
        self.prepare_at_freeze()
        # the hook claimed its subsystems as it started; its steps keep their
        # claims among themselves, and read the clock of the auto that started
        # it.
        run = AutoRun()
        start = math.nan if self._bound_run is None else self._bound_run.start_s
        run.mark_start(Setlist._now() if math.isnan(start) else start)
        context = _CompileContext(run, frozenset(), True)
        self._tree = _with_finally(self._definition.root.compile(context),
                                   self._definition.finally_actions)
        self._tree.initialize()

    def execute(self) -> None:
        if self._tree is not None:
            self._tree.execute()

    def isFinished(self) -> bool:
        return self._tree is None or finished(self._tree)

    def end(self, interrupted: bool) -> None:
        tree, self._tree = self._tree, None
        self._bound_run = None
        if tree is not None:
            tree.end(interrupted)


def _driving_step(node: "_Node", drive: Any) -> Optional[str]:
    """the first step of ``node`` that drives, described for the refusal, or
    None when none does."""
    for leaf in _leaves(node):
        if isinstance(leaf, _ComposerNode):
            return f"a drive of {_route_name(leaf.definition)}"
        if isinstance(leaf, _NativeNode) and drive in command_requirements(leaf.command):
            return f"the step '{_command_name(leaf.command)}' requires the drivetrain"
    return None


def _schedule_with_commands2(command) -> None:
    _wpi_compat.call_snake(_wpi_compat.commands2_scheduler(), "schedule", command)


class Setlist(Auto):
    """an autonomous routine, named for the root command it hands out."""

    _bindings = None
    # the drivetrain's measured robot-relative speeds, None where none are reported
    _robot_relative_speeds = None
    _scheduler: Callable[[Any], None] = staticmethod(_schedule_with_commands2)
    # the robot clock every root and route reads, in seconds; None reads the
    # replayable robot clock (_wpi_compat.robot_timestamp).
    _clock: Optional[Callable[[], float]] = None
    # where recovery tails go, and how an auto learns whether the scheduler runs
    # it directly.
    _scheduler_port = _REAL_SCHEDULER
    # marks a Setlist to the hook builders, which cannot import this module.
    _tempo_setlist = True

    def __init__(self):
        """an unnamed reusable piece, never registered as an auto.
        It runs as a step of another Setlist with :meth:`then`, as a hook
        of a route when it does not drive (``.run_after(piece)``,
        ``.run(0.8, piece)``), or on its own through ``schedule()`` and
        ``start()``. Its root command is named "Setlist"."""
        self._init(_UNNAMED)

    @staticmethod
    def named(name: str) -> "Setlist":
        """an empty routine named ``name``; the name is the root command's
        name. The Setlist registers itself with ``TempoAutos`` under it, so it
        appears on ``TempoAutos.chooser()``. Autos under the same name are
        compared once complete, as ``TempoAutos`` describes.

        :param name: the auto's name on the chooser and its root command's name;
            must not be blank

        :returns: a new, empty Setlist
        """
        setlist = Setlist._unregistered(name)
        _auto_registry.declared(name, setlist)
        return setlist

    @classmethod
    def _unregistered(cls, name: str) -> "Setlist":
        """create a routine without registering it; Composer's ``schedule()``
        and ``start()`` use it for their one-route auto."""
        setlist = cls.__new__(cls)
        setlist._init(name)
        return setlist

    def _init(self, name: str) -> None:
        if name is None:
            raise ValueError("Setlist name must be non-blank")
        if not isinstance(name, str):
            raise TypeError(f"[Tempo] a Setlist name is a string; got {type(name).__name__}")
        if not name.strip():
            raise ValueError("Setlist name must be non-blank")
        self._authoring_id = _allocate_authoring_id()
        self._name = name
        self._children: list = []
        # the actions finally_do added, run in written order however it ends.
        self._finally: list = []
        self._definition: Optional[_Definition] = None
        self._validating = False
        # the commands of the drive just written, which the per-run verbs add
        # to; None once another step follows it.
        self._open_run: Optional[RunCommands] = None
        # whether the step just written is a when(...) that otherwise(...) may
        # complete.
        self._open_when = False
        # the root schedule() schedules, which compiles a fresh tree on every
        # run and keeps what pre-planning warmed.
        self._scheduled_root: Optional[_FreshRoot] = None

    @classmethod
    def configure(cls, drive_subsystem, pose_getter, pose_setter, velocity_runner,
                  robot_relative_speeds=None):
        """bind the drivetrain. ``robot_relative_speeds``, when given, answers
        the drivetrain's measured robot-relative ``ChassisSpeeds``: a route's
        first command, and the first after an arrive_with hand-off, steps from
        that motion within the leg's limits instead of from rest. An answer of
        None, or speeds with a non-finite component, reports nothing.

        :param drive_subsystem: the drivetrain subsystem every route requires
        :param pose_getter: returns the robot's field-frame ``Pose2d``
        :param pose_setter: seeds odometry to a ``Pose2d``
        :param velocity_runner: drives the robot at robot-relative
            ``ChassisSpeeds``, every loop while a route runs
        :param robot_relative_speeds: returns the measured robot-relative
            ``ChassisSpeeds``; None reports none. Defaults to None
        """
        from .._wpilib_version import require as require_wpilib_version
        require_wpilib_version()
        if any(value is None for value in (drive_subsystem, pose_getter, pose_setter, velocity_runner)):
            raise ValueError("Setlist.configure(...) bindings must not be None")
        from ._drive_output import DriveOutput
        cls._bindings = (drive_subsystem, pose_getter, pose_setter, DriveOutput.wrap(velocity_runner))
        cls._robot_relative_speeds = robot_relative_speeds
        _auto_registry.ready_ahead()

    @classmethod
    def is_configured(cls) -> bool:
        """whether the drivetrain has been bound.

        :returns: True once :meth:`configure` has bound the drivetrain
        """
        return cls._bindings is not None

    @classmethod
    def _drive_is_a_subsystem(cls) -> bool:
        """whether the bound drivetrain is a commands2 subsystem, which the
        scheduler hands between commands."""
        from .. import _command_base
        if cls._bindings is None or not _command_base.HAS_COMMANDS2:
            return False
        import commands2  # type: ignore[import]
        return isinstance(cls._bindings[0], commands2.Subsystem)

    def _ensure_authorable(self):
        _auto_poses.changed()
        # a freeze a step ahead of a pick made is undone: robot code never
        # asked for it
        if (self._definition is not None and not _ahead.undo(self)) or self._validating:
            raise RuntimeError("Setlist definition is frozen and cannot be modified")

    def _undo_freeze_ahead(self) -> None:
        """drop the freeze a step ahead of a pick made, with the roots
        compiled from it and the runtimes built for them (``_ahead``)."""
        self._definition = None
        for name in ("_direct_root", "_scheduled_root"):
            root = getattr(self, name, None)
            if root is not None:
                setattr(self, name, None)
                root._drop_warmup()

    def _append(self, node: _Node) -> "Setlist":
        self._ensure_authorable()
        self._children.append(node)
        self._open_run = None
        self._open_when = False
        return self

    def _append_taking(self, node: _Node, steps: Sequence[Any]) -> "Setlist":
        """append ``node``, built from ``steps``; each ``Step.drive`` among
        them takes no more commands once this succeeds."""
        self._append(node)
        _lock_steps(steps)
        return self

    def _run_commands(self) -> RunCommands:
        self._ensure_authorable()
        if self._open_run is None:
            raise RuntimeError(
                "[Tempo] a run's commands follow .drive(path); write .drive(path) first")
        return self._open_run

    def drive(self, path: Composer) -> "Setlist":
        """drive ``path``. The commands written after this, up to the next
        step, belong to this run alone: they merge with the path's own commands
        and never change the path.

        :param path: the path to drive

        :returns: this Setlist, for chaining
        """
        if path is None:
            raise ValueError("[Tempo] a path is required here; got none")
        if not isinstance(path, Composer):
            raise TypeError(f"[Tempo] .drive(...) takes a Composer path; got {type(path).__name__}")
        commands = RunCommands()
        self._append(_ComposerNode(path, commands))
        self._open_run = commands
        return self

    def to(self, target: Any, y: Any = None, heading: Any = None,
           bias: Any = None) -> "Setlist":
        """drive from wherever the robot is to ``target``: one leg, planned from
        the robot's pose as the step starts, as ``drive(Tempo.to(target))``. It
        takes the forms :meth:`Composer.to` takes: a pose, a point, ``to(x, y)``,
        ``to(x, y, heading)``, a trailing :class:`Bias`, or a callable read once
        as the step starts. The step takes the commands ``drive(path)`` takes,
        and ``at(1)`` is its one waypoint. A fixed target is authored for the
        blue alliance and mirrors like a Composer waypoint; a target a callable
        answers is in the field frame and never mirrors. The leg runs under the
        config's defaults; a path with its own limits, arrival or more
        waypoints is a ``Composer``, driven with ``drive(path)``::

            (Setlist.named("Score and park")
                .drive(to_reef)
                .then(superstructure.score_l4())
                .to(2.0, 6.5, 0.0))

        :param target: the pose or point to drive to; a callable answering one,
            in the field frame; or the target's x, in meters, when ``y`` is given
        :param y: the target's y, in meters, with an x for ``target``
        :param heading: the heading to arrive facing, in radians or a
            ``Rotation2d``, with ``y``; None for no heading required
        :param bias: the curve's direction and reach at the target, or None

        :returns: this Setlist, for chaining
        """
        self._ensure_authorable()
        return self.drive(Composer._startless().to(target, y, heading, bias))

    def at(self, n: int) -> "Setlist":
        """scope the commands after this to the drive to waypoint ``n`` of the
        path just driven, until the next ``at`` or the next step. Waypoints
        count from 1 as the path editor numbers them; the start is not one, so
        waypoint n is where the path's n-th drive ends.

        :param n: the waypoint, counted from 1; the start is not one

        :returns: this Setlist, for chaining
        """
        self._run_commands().at(n)
        return self

    def run_before(self, command: Any = _native_hooks._MISSING, *,
                   wait_until: Any = None,
                   requirements: Any = None) -> "Setlist":
        """run ``command`` before the run and its connecting drive, and wait for
        it; after ``at(n)``, before the drive to waypoint n starts. A plain callable runs
        once; ``wait_until=check`` holds the robot still until ``check()``
        returns true.

        :param command: the command, plain callable (run once) or drive-free Setlist to
            run; leave it out with ``wait_until``
        :param wait_until: zero-argument callable returning a bool; the robot holds
            still until it returns true
        :param requirements: the subsystems the command a callable returns requires, as
            an iterable

        :returns: this Setlist, for chaining
        """
        commands = self._run_commands()
        commands.run_before(_native_hooks.waiting_hook(
            "run_before", command, wait_until, requirements))
        return self

    def run(self, at: Any, *command: Any, requirements: Any = None) -> "Setlist":
        """attach a command to the drive above, as ``Composer.run`` takes it:
        ``run(fraction, command)``, ``run(from, to, command)`` (or
        ``run(from, to, on_start, on_end)``) or ``run(condition, command)``.
        Fractions are of the path distance of the run, across all its waypoints and not counting the connecting drive (after ``at(n)``, the drive to waypoint n). Before any ``at(n)`` a
        condition is ``Condition.progress``, ``Condition.match_time``,
        ``Condition.when``, ``Condition.inside``, ``Condition.near`` or a
        combination of them.

        :param at: a fraction of distance along the run's path, 0 to 1; the
            window's start fraction for ``run(from, to, ...)``; or a ``Condition``
        :param command: the command, plain callable (run once) or drive-free
            Setlist to run; for a window, the end fraction (0 to 1) and then the
            command, or ``on_start`` and ``on_end`` callables
        :param requirements: the subsystems the command a callable returns requires, as
            an iterable

        :returns: this Setlist, for chaining
        """
        from ..composer import _run_arguments
        commands = self._run_commands()
        when, hook, end_fraction = _run_arguments(at, command, requirements)
        commands.run(when, hook, end_fraction)
        return self

    def run_after(self, command: Any = _native_hooks._MISSING, *,
                  wait_until: Any = None,
                  requirements: Any = None) -> "Setlist":
        """run ``command`` once the run has arrived, and wait for it; after
        ``at(n)``, once the robot reaches waypoint n. A plain callable runs
        once; ``wait_until=check`` holds the robot still until ``check()``
        returns true.

        :param command: the command, plain callable (run once) or drive-free Setlist to
            run; leave it out with ``wait_until``
        :param wait_until: zero-argument callable returning a bool; the robot holds
            still until it returns true
        :param requirements: the subsystems the command a callable returns requires, as
            an iterable

        :returns: this Setlist, for chaining
        """
        commands = self._run_commands()
        commands.run_after(_native_hooks.waiting_hook(
            "run_after", command, wait_until, requirements))
        return self

    def run_while(self, condition: Any, command: Any, on_end: Any = None) -> "Setlist":
        """run ``command`` while ``condition`` holds, from the start of the
        run's drive until the run ends; after ``at(n)``, from the start of the
        drive to waypoint n until the route ends. It starts each time the
        condition comes to hold and is interrupted each time it stops holding,
        as ``Composer.run_while`` runs it; a plain callable runs as it comes to
        hold and ``on_end`` as it stops. The condition is a state:
        ``Condition.near``, ``inside``, ``match_time``, ``when`` or a
        combination.

        :param condition: the state that runs the command while it holds
        :param command: the command or drive-free Setlist to run, or a plain
            callable run each time the condition comes to hold
        :param on_end: with a callable ``command``, a callable run each time the
            condition stops holding, and when the run ends while it holds

        :returns: this Setlist, for chaining
        """
        self._run_commands().run_while(condition, _native_hooks.while_hook(command, on_end))
        return self

    def end_when(self, check: Callable[[], bool]) -> "Setlist":
        """end the run early once ``check()`` is true; after ``at(n)``, end
        the drive to waypoint n and let the path go on.

        :param check: zero-argument callable returning a bool, read every loop;
            the run ends once it returns true

        :returns: this Setlist, for chaining
        """
        self._run_commands().end_when(check)
        return self

    def give_up_after(self, seconds: float) -> "Setlist":
        """end the run once it has driven for ``seconds``, its connecting drive
        included; after ``at(n)``, give up on waypoint n. Either way it counts
        as a failure.

        :param seconds: how long the run may drive before it gives up, in
            seconds

        :returns: this Setlist, for chaining
        """
        self._run_commands().give_up_after(seconds)
        return self

    def run_on_failure(self, command: Any, *, requirements: Any = None) -> "Setlist":
        """run ``command`` if any leg of the run fails or the run gives up;
        after ``at(n)``, if the drive to waypoint n fails. It outlives the
        run.

        :param command: the command, plain callable (run once) or drive-free Setlist to
            run
        :param requirements: the subsystems the command a callable returns requires, as
            an iterable

        :returns: this Setlist, for chaining
        """
        commands = self._run_commands()
        commands.run_on_failure(_native_hooks.hook(command, "run_on_failure", requirements))
        return self

    def then(self, step: Any, *, requirements: Any = None) -> "Setlist":
        """run the next step: a command, the auto waiting for it, a plain
        callable once (a returned bool is dropped, and a callable annotated
        ``-> bool`` is refused as the Setlist freezes; :meth:`wait_until`
        waits on a check), or another Setlist in place, sharing this auto's clock and
        joins. A callable that returns a command runs that command;
        ``requirements=`` declares the subsystems it requires. A command that
        requires the drivetrain drives it for as long as it runs, and the next
        path starts from the robot's live pose, driving to its start first
        when the robot is not there.

        :param step: a command, a plain callable (run once) or a Setlist
        :param requirements: the subsystems the command a callable returns requires,
            as an iterable

        :returns: this Setlist, for chaining
        """
        if step is None:
            raise ValueError("[Tempo] a command or a Setlist is required here; got none")
        if callable(step) and not is_command(step) and not isinstance(
                step, (Setlist, Composer, DriveStep)):
            if _native_hooks.returns_bool(step):
                return self._append(_RefusedCheckNode())
            held = _native_hooks.declared("then", requirements)
            return self._append(_NativeNode(_native_hooks.Once(step, "then", held)))
        if requirements is not None:
            raise ValueError("[Tempo] .then(..., requirements=...) declares what a callable's"
                             " command requires; a command passed declares its own")
        if isinstance(step, Setlist):
            return self._append(_SetlistNode(step))
        if is_command(step):
            return self._append(_NativeNode(step))
        raise TypeError("[Tempo] .then(...) takes a command or a Setlist; drive a path with"
                        f" .drive(path); got {type(step).__name__}")

    def wait_until(self, check: Any, timeout: Any = None) -> "Setlist":
        """wait until ``check()`` returns true, as the next step; with
        ``timeout`` (seconds), until it returns true or that much time has
        passed, whichever comes first. Running out of time is not a failure:
        the next step runs either way, and a ``.when(check, ...)`` after it can
        branch on what happened. A check that never comes true and no timeout
        holds the auto here.

        :param check: zero-argument callable returning a bool, read every loop;
            the wait ends once it returns true
        :param timeout: the longest the wait lasts, in seconds; None waits for
            the check alone

        :returns: this Setlist, for chaining
        """
        return self._append(_NativeNode(_native_hooks.until(check, timeout)))

    def finally_do(self, action: Callable[[], Any]) -> "Setlist":
        """run ``action`` once as this Setlist ends, however it ends: its steps
        finished, it was interrupted, or the auto holding it ended. Several run
        in the order written. As a hook of a route, it runs as the hook ends,
        which is at the latest when the route ends. Write it last; it belongs
        to the whole Setlist, not to the step above it.

        :param action: zero-argument callable run once as the Setlist ends

        :returns: this Setlist, for chaining
        """
        self._ensure_authorable()
        if action is None:
            raise ValueError("[Tempo] a run's command is required here; got none")
        if not callable(action):
            raise TypeError("[Tempo] .finally_do(...) takes a callable; got "
                            + type(action).__name__)
        self._finally.append(action)
        self._open_run = None
        self._open_when = False
        return self

    def wait(self, seconds: float) -> "Setlist":
        """wait for ``seconds`` as the next step. A ``wpimath.units`` time is
        a float in seconds, so ``wait(units.milliseconds(250))`` style
        conversions pass straight through.

        :param seconds: how long to wait, in seconds; finite and not negative

        :returns: this Setlist, for chaining
        :raises ValueError: if ``seconds`` is negative or not finite
        """
        if seconds is None:
            raise ValueError("[Tempo] a wait time is required here; got none")
        duration = _seconds(seconds, "[Tempo] a wait is a number of seconds; got ")
        if not math.isfinite(duration) or duration < 0:
            raise ValueError("wait duration must be finite and non-negative")
        return self._append(_WaitNode(duration))

    def sequence(self, *steps: Any, requirements: Any = None) -> "Setlist":
        """run the steps one after another. A step is a ``Composer`` path, a
        command, a plain callable (run once), a Setlist, or
        ``Step.drive(path)``. A callable that returns a command runs that
        command; ``requirements=`` declares the subsystems each callable step's
        command requires, and each callable step holds them.

        :param steps: the steps in order, each
            a ``Composer`` path, a command, a plain callable (run once), a Setlist or
            ``Step.drive(path)``
        :param requirements: the subsystems the command each callable step returns
            requires, as an iterable

        :returns: this Setlist, for chaining
        """
        held = _group_declared("sequence", steps, requirements)
        return self._append_taking(
            _SequenceNode(_members("sequence", steps, held)), steps)

    def parallel(self, *steps: Any, requirements: Any = None) -> "Setlist":
        """run the steps at the same time; the group ends when every step has
        ended. ``requirements=`` is as for :meth:`sequence`.

        :param steps: the steps, each
            a ``Composer`` path, a command, a plain callable (run once), a Setlist or
            ``Step.drive(path)``
        :param requirements: the subsystems the command each callable step returns
            requires, as an iterable

        :returns: this Setlist, for chaining
        """
        held = _group_declared("parallel", steps, requirements)
        return self._append_taking(
            _GroupNode("parallel", _members("parallel", steps, held)), steps)

    def race(self, *steps: Any, requirements: Any = None) -> "Setlist":
        """run the steps at the same time; the group ends when the first step
        ends. ``requirements=`` is as for :meth:`sequence`.

        :param steps: the steps, each
            a ``Composer`` path, a command, a plain callable (run once), a Setlist or
            ``Step.drive(path)``
        :param requirements: the subsystems the command each callable step returns
            requires, as an iterable

        :returns: this Setlist, for chaining
        """
        held = _group_declared("race", steps, requirements)
        return self._append_taking(_GroupNode("race", _members("race", steps, held)), steps)

    def deadline(self, leader: Any, *companions: Any, requirements: Any = None) -> "Setlist":
        """run the steps at the same time; the group ends when ``leader`` ends,
        interrupting the others. ``requirements=`` is as for :meth:`sequence`.

        :param leader: the step whose end ends the group:
            a ``Composer`` path, a command, a plain callable (run once), a Setlist or
            ``Step.drive(path)``
        :param companions: one or more steps that run beside the leader until it
            ends
        :param requirements: the subsystems the command each callable step returns
            requires, as an iterable

        :returns: this Setlist, for chaining
        """
        if not companions:
            raise ValueError("[Tempo] .deadline(...) takes a leader and at least one more step")
        held = _group_declared("deadline", (leader,) + companions, requirements)
        leader_node = _member(leader, "deadline", held)
        companion_nodes = tuple(_member(step, "deadline", held) for step in companions)
        return self._append_taking(_DeadlineNode(leader_node, companion_nodes),
                                   (leader,) + companions)

    def when(self, check: Any, step: Any, *, requirements: Any = None) -> "Setlist":
        """run ``step`` if ``check`` holds when the auto reaches it; follow with
        :meth:`otherwise` for what runs when it is false. The check is made
        once. ``check`` is a callable returning a bool (a ``tempo_sensor`` is
        one), ``Condition.match_time(t)`` (the auto clock has reached t),
        or ``Condition.when(predicate)``. Other conditions, combinations among
        them, are tested by a route and are refused; a check written as one
        callable combines what it needs. ``requirements=`` declares the subsystems a
        callable ``step``'s command requires, as for :meth:`sequence`.

        :param check: a callable returning a bool, ``Condition.match_time`` or
            ``Condition.when``, tested once when the auto reaches this step
        :param step: runs when ``check`` holds:
            a ``Composer`` path, a command, a plain callable (run once), a Setlist or
            ``Step.drive(path)``
        :param requirements: the subsystems the command a callable ``step`` returns
            requires, as an iterable

        :returns: this Setlist, for chaining
        :raises ValueError: if ``check`` is any other kind of condition
        """
        held = _group_declared("when", (step,), requirements)
        if check is None:
            raise ValueError("[Tempo] .when(...) needs a check; got none")
        if isinstance(check, Condition):
            if check.kind is Kind.MATCH_TIME:
                test = _Check(None, check.value)
            elif check.kind is Kind.PREDICATE:
                test = _Check(check.predicate)
            else:
                raise ValueError(
                    "[Tempo] .when(...) checks its condition once, off any path, so it takes a"
                    " match time or a when condition; got"
                    f" {condition_words(check.refused_kind)} condition")
        elif callable(check):
            test = _Check(check)
        else:
            raise TypeError("[Tempo] .when(...) takes a callable check or a Condition; got"
                            f" {type(check).__name__}")
        yes = _member(step, "when", held)
        self._append_taking(_WhenNode(test, yes), (step,))
        self._open_when = True
        return self

    def otherwise(self, step: Any, *, requirements: Any = None) -> "Setlist":
        """run ``step`` when the ``when(...)`` just written found its check
        false. ``requirements=`` is as for :meth:`when`.

        :param step: runs when the check was false:
            a ``Composer`` path, a command, a plain callable (run once), a Setlist or
            ``Step.drive(path)``
        :param requirements: the subsystems the command a callable ``step``
            returns requires, as an iterable

        :returns: this Setlist, for chaining
        :raises RuntimeError: if the step written just before is not a
            ``when(...)``
        """
        self._ensure_authorable()
        if not self._open_when:
            raise RuntimeError("[Tempo] .otherwise(...) follows .when(...) directly")
        held = _group_declared("otherwise", (step,), requirements)
        otherwise = _member(step, "otherwise", held)
        when = self._children[-1]
        self._children[-1] = _WhenNode(when.check, when.yes, otherwise)
        self._open_when = False
        _lock_steps((step,))
        return self

    _endpoint_cache = None

    def get_start_pose(self) -> Optional["Pose2d"]:
        """the first route's start in the current alliance's frame, or None unless
        every path reaches a route with the same fixed start."""
        return self._poses().start

    def get_end_pose(self) -> Optional["Pose2d"]:
        """the last route's end in the current alliance's frame, or None unless
        every path finishes a route at the same fixed end."""
        return self._poses().end

    def _poses(self):
        config, pack = Tempo.config(), Tempo.pack()
        alliance = Tempo._live_alliance()
        revision = _auto_poses.revision
        cached = self._endpoint_cache
        if cached is not None and cached.matches(config, pack, alliance, revision):
            return cached
        root = _SequenceNode(self._children)
        routes, preceded = [], set()
        _collect_routes(root, routes, set(), "all", False, preceded)
        current = _authored_alliance(routes, alliance)
        cached = _auto_poses.Cached(config, pack, alliance, revision,
                                   _endpoint(root, current, "first", preceded),
                                   _endpoint(root, current, "last", preceded))
        self._endpoint_cache = cached
        return cached

    def schedule(self) -> None:
        """schedule this auto's root, which compiles a fresh tree as it
        starts. One already scheduled is cancelled and scheduled again.
        ``is_finished()`` reports this run and ``cancel()`` cancels it."""
        root = self._scheduled_root_now()
        if root._running:
            _end_running(root)
        self._scheduled_command = root
        self._scheduled(root)
        self.__class__._scheduler(root)

    def _scheduled_root_now(self) -> "_FreshRoot":
        """the root ``schedule()`` schedules: the one ``start()`` schedules on
        a robot whose drivetrain is a commands2 subsystem."""
        definition = self._freeze()
        if self._scheduled_root is None:
            # where the drivetrain is bound without its subsystem, pre-planning
            # warms the root Tempo.update() runs, and this one takes that over
            # as it starts
            self._scheduled_root = _FreshRoot(definition, owner=self)._warm_from(
                lambda: self._direct_root)
        return self._scheduled_root

    def _warmed_root(self) -> Optional["_FreshRoot"]:
        """the root this Setlist's pre-planning warms, or the scheduled root
        while neither holds a warm-up: what a root robot code made with
        ``command()`` takes over as it starts."""
        scheduled = self._scheduled_root
        if scheduled is not None and scheduled._warms():
            return scheduled
        direct = self._direct_root
        return direct if direct is not None and direct._warms() else scheduled

    def _direct_root_now(self) -> "_FreshRoot":
        definition = self._freeze()
        if self._direct_root is None:
            self._direct_root = _FreshRoot(definition, direct=True, owner=self)
        return self._direct_root

    def _new_root(self, direct: bool) -> "_FreshRoot":
        """the root ``start()`` runs: ``direct`` with no scheduler, else the
        command it schedules."""
        return _FreshRoot(self._freeze(), direct=direct, owner=self)

    def _start_root(self) -> "_FreshRoot":
        """the root the next ``start()`` runs, kept (``Auto._start_root``).
        The Setlist freezes first: a registered auto's first freeze makes that
        root and builds its routes ahead (``_auto_registry.frozen``), so a
        first pre-plan compiles the tree once and warms the routes already
        being built."""
        self._freeze()
        return super()._start_root()

    def _prebuild(self, one_route: bool = False) -> None:
        """build the runtimes of the run ``start()`` will begin on the
        background helper, with no plans, and again after each run: a
        registered auto, so a start nobody warmed adopts them. With
        ``one_route``, only the first route that needs a build."""
        self._start_root()._prebuild(one_route)

    def _refresh_prebuilt(self) -> bool:
        """hand the background helper one build of a route the next
        ``start()`` runs that holds no runtime (``_FreshRoot._refresh_prebuilt``).
        Only a root already made: this freezes nothing and makes no root, so
        it never counts as robot code's use of the Setlist."""
        root = self._scheduled_root if _schedules_starts() else self._direct_root
        return root is not None and root._refresh_prebuilt()

    def _pre_plan(self, from_update: bool) -> bool:
        """warm the root ``start()`` runs, as ``warmup()`` does, and pin it in
        the warm selection so it stays warm without robot code warming it on
        every loop. Only the loop that runs that root warms it, and only that
        loop freezes the Setlist: ``Tempo.update()`` (``from_update``) a root
        run without the scheduler, the scheduler's loop a scheduled one. For a
        drivetrain bound without its subsystem ``schedule()`` schedules a root
        of its own, which starts on what the root ``start()`` runs warmed.
        Returns whether this loop warmed it."""
        if _schedules_starts() == from_update:
            # the scheduler's loop of a drivetrain bound without its subsystem:
            # schedule() runs the scheduled root, which takes over what the
            # other root warmed. On a robot that never calls Tempo.update() an
            # auto can only be scheduled, so that root is made here, once the
            # other is, and the schedule compiles nothing. Beside
            # Tempo.update() it is left to a schedule: making it composes the
            # auto's commands into commands2 groups, which a robot that starts
            # its autos never asked for.
            if (not from_update and self._direct_root is not None
                    and self._scheduled_root is None
                    and _auto_registry.scheduler_stands_in()):
                self._scheduled_root_now()
            return False
        root = self._start_root()
        root.warmup()
        _warm_selection.pin(root)
        return True

    def _root_for_testing(self, direct: bool) -> "_FreshRoot":
        """the root ``start()`` runs (``direct``) or ``schedule()``
        schedules."""
        return self._direct_root_now() if direct else self._scheduled_root_now()

    def command(self) -> Command:
        """an ordinary WPILib command, named after this Setlist, that compiles
        a fresh tree on every initialize; suitable for a SendableChooser
        (``chooser.addOption(name, setlist.command())``). The first call checks
        and freezes the Setlist."""
        return _FreshRoot(self._freeze())._warm_from(self._warmed_root)

    def _freeze(self) -> _Definition:
        _require_bindings()
        # one hold of the freeze lock, so a step's commit never lands between
        # this read and the freeze
        with _FreezeTransaction._lock:
            if self._definition is not None:
                _ahead.reached(self)
                return self._definition
            definition = _FreezeTransaction.freeze_setlist(self)
        # the registry hears of the first freeze only: building a registered
        # auto ahead freezes it again through its root.
        _auto_registry.frozen(self)
        return definition

    def _fingerprint(self) -> str:
        """this Setlist's frozen steps as a string, freezing it: equal strings
        run the same steps."""
        definition = self._freeze()
        return _content(definition.root) + _finally_content(definition.finally_actions)

    def _is_frozen(self) -> bool:
        return self._definition is not None

    @classmethod
    def _now(cls) -> float:
        return (cls._clock or _wpi_compat.robot_timestamp)()

    @classmethod
    def _reset_registry_for_testing(cls):
        from .. import _direct_runs
        _direct_runs._reset_for_testing()
        _reset_live_runs_for_testing()
        _auto_registry.reset_for_testing()
        _warm_selection._reset_for_testing()
        cls._bindings = None
        cls._robot_relative_speeds = None
        cls._scheduler = staticmethod(_schedule_with_commands2)
        cls._clock = None
        cls._scheduler_port = _REAL_SCHEDULER

    @classmethod
    def _set_scheduler_for_testing(cls, scheduler): cls._scheduler = staticmethod(scheduler)

    @classmethod
    def _set_scheduler_port_for_testing(cls, port) -> None:
        """the scheduler recovery tails go to and every auto asks whether it
        runs directly."""
        cls._scheduler_port = port

    @classmethod
    def _set_clock_for_testing(cls, clock) -> None:
        """the robot clock every root and route reads, in seconds."""
        cls._clock = staticmethod(clock)

    def _fresh_command_for_testing(self): return _FreshRoot(self._freeze())

    def _shape_for_testing(self) -> str:
        """the compiled tree, for example ``sequence(route, parallel(route, command))``."""
        return _shape(self._freeze().root)

    def _requirements_for_testing(self) -> frozenset:
        """the requirements the frozen root holds while it runs."""
        return self._freeze().metadata.requirements

    def _compiled_routes_for_testing(self) -> list:
        """one TempoCommand per route, in compile order."""
        definition = self._freeze()
        context = _CompileContext(AutoRun(), definition.first_candidates)
        for leaf in _route_leaves(definition.root):
            leaf.compile(context)
        return list(context.tempo_commands)

    def _composer_reset_policies_for_testing(self) -> list:
        """the reset policy each route is built with, in tree order:
        ``authored`` for a route that may be the first of its run to start,
        ``force_no_reset`` for one that never can be."""
        definition = self._freeze()
        return ["authored" if id(leaf) in definition.first_candidates else "force_no_reset"
                for leaf in _route_leaves(definition.root)]

    def _compiled_steps_for_testing(self):
        """one run's leaves in compile order, sharing its AutoRun: returns
        ``(run, steps, routes)`` where ``steps`` holds every route and native
        step and ``routes`` the route steps alone."""
        definition = self._freeze()
        run = AutoRun()
        run.auto_name = definition.name
        context = _CompileContext(run, definition.first_candidates)
        steps, routes = [], []
        for leaf in _leaves(definition.root):
            compiled = leaf.compile(context)
            steps.append(compiled)
            if isinstance(leaf, _ComposerNode):
                routes.append(compiled)
        return run, steps, routes

    def _compiled_top_steps_for_testing(self):
        """one run's top-level steps, each compiled whole and sharing its
        AutoRun: a branch compiles to one step holding both of its sides.
        Returns ``(run, steps, route_commands)``."""
        definition = self._freeze()
        run = AutoRun()
        run.auto_name = definition.name
        context = _CompileContext(run, definition.first_candidates)
        root = definition.root
        children = root.children if isinstance(root, _SequenceNode) else (root,)
        steps = [child.compile(context) for child in children]
        _link_route_steps(steps, context)
        return run, steps, list(context.tempo_commands)


    def _links_for_testing(self) -> list:
        """the route steps of one run of the whole tree that link to the route
        step after them, as ``(from, to)`` by the order the route steps compile
        in, which is the order the drives are written
        (``tests/fixtures/api/setlistLinks.json``)."""
        definition = self._freeze()
        run = AutoRun()
        run.auto_name = definition.name
        context = _CompileContext(run, definition.first_candidates, direct=True)
        definition.root.compile(context)
        steps = context.route_steps
        return [(i, next(j for j, other in enumerate(steps) if other is step._next))
                for i, step in enumerate(steps) if step._next is not None]


def _connected_for_testing(step) -> bool:
    """whether ``step``, a compiled route step, drove to its start in its latest run."""
    return isinstance(step, _RouteStep) and step._last_connector is not None


def _connecting_for_testing(step) -> bool:
    """whether ``step`` is running its connecting drive right now."""
    return (isinstance(step, _RouteStep) and step._phase == _RouteStep._DRIVE
            and step._last_connector is not None and not step._route_started)


def _connector_for_testing(step) -> Optional[TempoCommand]:
    """the connecting drive a compiled route step is running, or None."""
    if (isinstance(step, _RouteStep) and step._phase == _RouteStep._DRIVE
            and not step._route_started):
        return step._connector
    return None


def _last_connector_for_testing(step) -> Optional[TempoCommand]:
    """the connecting drive of a compiled route step's latest run, or None when
    none ran."""
    return step._last_connector if isinstance(step, _RouteStep) else None


def _prime_composition_sources() -> None:
    """read once what commands2 reads as a Setlist compiles a command group:
    it names the line that made each group by the source of the frame that
    asked, here, which the first time costs a scan of every loaded module and
    a read of this file. On a roboRIO that first read landed in the loop of
    the first auto's pre-plan (2026-10-28); Tempo calls this as it is
    configured instead."""
    import inspect
    try:
        inspect.getframeinfo(sys._getframe())
    except Exception:  # noqa: BLE001 - commands2 reads it again on the loop
        pass


def _root_routes_for_testing(root) -> list:
    """the route commands of the tree a root command compiled for its current run."""
    return root._routes


def _route_reference_for_testing(step):
    """the reference pose a compiled route step's route commands now, or None."""
    if isinstance(step, _RouteStep) and step._route_started:
        return step._route._reference_now()
    return None


def _route_for_testing(step) -> TempoCommand:
    """the route command inside a compiled route step."""
    return step._route if isinstance(step, _RouteStep) else step


def _branch_choice_for_testing(step):
    """the side a compiled branch picked in its latest start, or None."""
    return step._chosen if isinstance(step, _Branch) else None


class _FreezeTransaction:
    """prepare a complete graph, then publish every owner in one commit."""

    # shared with Composer._freeze (which must not import this module):
    # bare-composer freezes and setlist transactions serialize on one lock.
    from .._freeze_lock import lock as _lock
    _VISITING = object()

    def __init__(self):
        self._composer_candidates: dict[int, _PreparedComposer] = {}
        self._setlist_states: dict[int, object] = {}
        self._setlist_candidates: dict[int, _PreparedSetlist] = {}
        self._participants: tuple[tuple[str, object], ...] = ()
        self._sealed = False

    @classmethod
    def freeze_composer(cls, composer: Composer):
        with cls._lock:
            if composer._frozen_definition is not None:
                return composer._frozen_definition
            transaction = cls()
            definition, _ = transaction.prepare_composer(composer)
            transaction.seal()
            transaction.commit()
            return definition

    @classmethod
    def freeze_setlist(cls, setlist: Setlist) -> _Definition:
        with cls._lock:
            if setlist._definition is not None:
                _ahead.reached(setlist)
                return setlist._definition
            transaction = cls()
            definition = transaction.prepare_setlist(setlist)
            transaction.seal()
            transaction.commit()
            return definition

    def prepare_composer(self, composer: Composer):
        _ahead.reached(composer)
        if composer._frozen_definition is not None:
            definition = composer._frozen_definition
        else:
            key = id(composer)
            participant = self._composer_candidates.get(key)
            if participant is None:
                with _ahead.freezing(composer):
                    definition = composer._prepare_definition()
                participant = _PreparedComposer(
                    composer._authoring_id, composer, definition
                )
                self._composer_candidates[key] = participant
            else:
                definition = participant.definition
        return definition, lambda fallback=None, definition=definition, composer=composer: composer._new_runtime(definition, fallback)

    def prepare_setlist(self, setlist: Setlist) -> _Definition:
        _ahead.reached(setlist)
        if setlist._definition is not None:
            return setlist._definition
        key = id(setlist)
        state = self._setlist_states.get(key)
        if state is self._VISITING:
            raise RuntimeError("cyclic Setlist nesting is not allowed")
        if state is not None:
            return state  # type: ignore[return-value]
        self._setlist_states[key] = self._VISITING
        if not setlist._children:
            raise RuntimeError("Setlist requires at least one step")
        with _ahead.freezing(setlist):
            root = _SequenceNode(tuple(node.prepare(self) for node in setlist._children))
        _require_one_frame(root)
        candidates: list = []
        _collect_first_routes(root, candidates)
        definition = _Definition(name=setlist._name, root=root, metadata=root.metadata(),
                                 first_candidates=frozenset(id(node) for node in candidates),
                                 finally_actions=tuple(setlist._finally))
        participant = _PreparedSetlist(
            setlist._authoring_id, setlist, definition
        )
        self._setlist_states[key] = definition
        self._setlist_candidates[key] = participant
        return definition

    def seal(self) -> None:
        if self._sealed:
            raise RuntimeError("freeze transaction is already sealed")
        if any(state is self._VISITING for state in self._setlist_states.values()):
            raise RuntimeError("unfinished Setlist preparation")
        participants = [
            ("composer", participant)
            for participant in self._composer_candidates.values()
        ] + [
            ("setlist", participant)
            for participant in self._setlist_candidates.values()
        ]
        self._participants = tuple(
            sorted(participants, key=lambda item: item[1].authoring_id)
        )
        self._sealed = True

    def commit(self) -> None:
        _ahead.committing([participant.owner for _, participant in self._participants])
        for kind, participant in self._participants:
            if kind == "composer":
                participant.owner._frozen_definition = participant.definition
            else:
                participant.owner._definition = participant.definition


_native_hooks.set_drive_requirement(
    lambda: Setlist._bindings[0] if Setlist._bindings is not None else None)
_native_hooks.set_hook_clock(lambda: Setlist._now())
_native_hooks.set_setlist_hook(lambda verb, setlist: _SetlistHook(verb, setlist))

# the root command name of a Setlist made with no name.
_UNNAMED = "Setlist"


# the refusal of a Setlist run before Setlist.configure(...) bound a drivetrain;
# Java and C++ say the same in their spelling (tests/fixtures/api/setlistMessages.json).
_UNCONFIGURED = "[Tempo] Setlist.configure(...) must be called before use"


def _require_bindings():
    if Setlist._bindings is None: raise RuntimeError(_UNCONFIGURED)
    return Setlist._bindings


def _group_declared(verb: str, steps: Sequence[Any], requirements: Any) -> frozenset:
    """the subsystems a group or branch declares with ``requirements=`` for its
    callable steps, refused when no step is a plain callable: a command, a path
    or a Setlist declares its own."""
    held = _native_hooks.declared(verb, requirements)
    if held and not any(_is_callable_step(step) for step in steps):
        raise ValueError(f"[Tempo] .{verb}(..., requirements=...) declares what a callable"
                         " step's command requires; a command passed declares its own")
    return held


def _is_callable_step(step: Any) -> bool:
    return (callable(step) and not is_command(step)
            and not isinstance(step, (Setlist, Composer, DriveStep)))


def _member(step: Any, verb: str = "run", held: frozenset = frozenset()) -> _Node:
    """a group or branch member, refused at the call when it is not a step. A
    plain callable runs once for ``verb``, holding ``held``."""
    if isinstance(step, Composer):
        return _ComposerNode(step, RunCommands())
    if isinstance(step, DriveStep):
        return _ComposerNode(step._path, step._commands.copy())
    if isinstance(step, Setlist):
        return _SetlistNode(step)
    if is_command(step):
        return _NativeNode(step)
    if callable(step):
        if _native_hooks.returns_bool(step):
            return _RefusedCheckNode()
        return _NativeNode(_native_hooks.Once(step, verb, held))
    raise TypeError(_STEP_TYPES + type(step).__name__)


def _lock_steps(steps: Sequence[Any]) -> None:
    """a Setlist verb that took ``steps`` succeeded: each ``Step.drive`` among
    them takes no more commands."""
    for step in steps:
        if isinstance(step, DriveStep):
            step._lock()


def _members(kind: str, steps: Sequence[Any], held: frozenset = frozenset()) -> tuple:
    if len(steps) < 2:
        raise ValueError(f"[Tempo] .{kind}(...) takes at least two steps; got {len(steps)}")
    return tuple(_member(step, kind, held) for step in steps)


def _union(nodes) -> _Metadata:
    requirements, identities, owners = set(), set(), {}
    route, disabled = False, True
    interruption = CANCEL_SELF
    for node in nodes:
        item = node.metadata(); requirements.update(item.requirements); identities.update(item.identities)
        for requirement, owner in item.owners.items():
            owners.setdefault(requirement, owner)
        route |= item.route_bearing; disabled &= item.runs_disabled
        if item.interruption == CANCEL_INCOMING: interruption = item.interruption
    return _Metadata(frozenset(requirements), frozenset(identities), route, disabled, interruption, owners)


def _validate_concurrent(nodes):
    metadata = [node.metadata() for node in nodes]
    for index, left in enumerate(metadata):
        for right in metadata[index + 1:]:
            shared = [requirement for requirement in left.requirements
                      if requirement in right.requirements]
            if shared:
                # named in one order in every binding, whatever order the sets
                # iterate.
                shared.sort(key=_requirement_name)
                first = shared[0]
                raise ValueError(
                    "concurrent Setlist steps share a requirement: "
                    f"{left.owner(first)} and {right.owner(first)} both require "
                    + ", ".join(_requirement_name(requirement) for requirement in shared))
            if left.identities & right.identities: raise ValueError("concurrent Setlist steps share underlying identity")


def _whole_hooks(whole: Optional[Scope]) -> tuple:
    """the whole-run commands as hooks, leg -1 standing for the whole run."""
    if whole is None:
        return ()
    hooks = [_Hook("run_before", -1, command) for command in whole.run_before]
    hooks.extend(_Hook("run", -1, trigger.command) for trigger in whole.triggers)
    hooks.extend(_Hook("run_after", -1, command) for command in whole.run_after)
    hooks.extend(_Hook("run_while", -1, trigger.command) for trigger in whole.whiles)
    if whole.run_on_failure is not None:
        hooks.append(_Hook("run_on_failure", -1, whole.run_on_failure))
    return tuple(hooks)


def _require_hooks_off_the_drivetrain(definition, whole_hooks=()) -> None:
    """a route hook runs while its route drives, so one that needs the
    drivetrain could only fight the route for it; the whole-run commands of a
    run likewise. An arrive_with command runs once its route has stopped
    driving and takes the drivetrain over from it."""
    drive = _require_bindings()[0]
    for hook in tuple(definition["hooks"]) + tuple(whole_hooks):
        if hook.kind == "arrive_with":
            continue
        if drive in _requirements(hook.command):
            raise ValueError(f"[Tempo] {_hook_name(hook, definition)} requires the"
                             " drivetrain, which its route already drives")


def _notice_recoveries_after(definition, run: RunCommands) -> None:
    """print a console line for each of a run's own scopes (the whole run,
    then each leg) whose run_on_failure recovery shares subsystems with one of
    its run_after commands. A failed leg ends and its run_after starts at
    once, taking over from the recovery; a whole run's run_after starts when
    the drive ends, taking over from a recovery still running then. The
    freeze goes on."""
    route = _route_name(definition)
    scopes = [("the whole drive", "if the recovery is still running when the drive ends,"
               " the after command interrupts it", run.whole)]
    scopes.extend((f"the way to waypoint {leg}", f"if the way to waypoint {leg} fails, the"
                   " after command interrupts the recovery as that part of the drive ends",
                   scope)
                  for leg, scope in sorted(run.legs.items()))
    for where, consequence, scope in scopes:
        recovery = scope.run_on_failure
        if recovery is None:
            continue
        for after in scope.run_after:
            shared = [requirement for requirement in _requirements(recovery)
                      if requirement in _requirements(after)]
            if not shared:
                continue
            names = ", ".join(sorted(_requirement_name(requirement) for requirement in shared))
            _console.say(f"[Tempo] the recovery '{_command_name(recovery)}' and the after command"
                  f" '{_command_name(after)}' on {where} of {route} both require {names};"
                  f" {consequence}", file=sys.stderr)


def _require_one_frame(root: _Node) -> None:
    """mirroring routes and routes that never flip cannot share an auto: which
    of them meet would differ between alliances."""
    from ..alliance import Alliance
    first = None
    for leaf in _route_leaves(root):
        definition = leaf.definition
        if first is None:
            first = definition
        elif first["flip_source_identity"] is not definition["flip_source_identity"]:
            first_fixed = first["origin_alliance"] is Alliance.NEUTRAL
            flipping, fixed = (definition, first) if first_fixed else (first, definition)
            # tests/fixtures/api/setlistMessages.json, freeze.mixedFrames
            raise ValueError(
                f"[Tempo] {_route_name(flipping)} flips with the alliance, and"
                f" {_route_name(fixed)} has a neutral origin alliance and never flips; give"
                " every route of one auto a blue or red origin alliance, or make every one"
                " neutral")


def _collect_first_routes(node: _Node, out: list) -> bool:
    """collect possible first routes, returning whether every path starts one.

    A race member or deadline companion can be cut off before its route starts,
    and a branch starts a route only when both of its sides do.
    """
    return _collect_routes(node, out, set(), "first", False)


def _collect_routes(node, out, visiting, order, cut_off, preceded=None, prior=False):
    """collect candidate first routes (``first``), candidate last routes (``last``),
    or every route (``all``), ignoring non-drive steps. A None candidate in ``last``
    means a race member or deadline companion can be interrupted before its route ends.
    For ``all``, ``preceded`` records route-node IDs that may have an earlier route in
    the same run; ``prior`` carries that possibility into nested nodes. ``first`` and
    ``last`` return whether every path starts a route, while ``all`` returns whether
    any path does. A branch guarantees a route only when both sides do, and a race
    member or deadline companion may be cut off before starting one.
    """
    if isinstance(node, _ComposerNode):
        if preceded is not None and prior:
            preceded.add(id(node))
        out.append(None if order == "last" and cut_off else node)
        return True
    if isinstance(node, _SetlistNode):
        key = id(node.setlist)
        if key in visiting:
            raise RuntimeError("cyclic Setlist nesting is not allowed")
        visiting.add(key)
        try:
            root = (node.nested.root if node.nested is not None
                    else _SequenceNode(node.setlist._children))
            return _collect_routes(root, out, visiting, order, cut_off, preceded, prior)
        finally:
            visiting.remove(key)
    if isinstance(node, _SequenceNode):
        drives = False
        for child in reversed(node.children) if order == "last" else node.children:
            drives |= _collect_routes(child, out, visiting, order, cut_off, preceded, prior or drives)
            if drives and order != "all":
                return True
        return drives
    if isinstance(node, _GroupNode):
        drives = False
        for child in node.children:
            drives |= _collect_routes(child, out, visiting, order, cut_off or node.kind == "race",
                                      preceded, prior)
        return (order == "all" or node.kind == "parallel") and drives
    if isinstance(node, _DeadlineNode):
        drives = _collect_routes(node.leader, out, visiting, order, cut_off, preceded, prior)
        for child in node.companions:
            companion = _collect_routes(child, out, visiting, order, True, preceded, prior)
            if order == "all":
                drives |= companion
        return drives
    if isinstance(node, _WhenNode):
        yes = _collect_routes(node.yes, out, visiting, order, cut_off, preceded, prior)
        no = node.no is not None and _collect_routes(node.no, out, visiting, order, cut_off, preceded, prior)
        return (yes or no) if order == "all" else (yes and no)
    return False


def _authored_alliance(routes, current):
    if current is not None and current != Alliance.NEUTRAL:
        return current
    frame = _auto_poses.AuthoredAllianceFrame()
    for route in routes:
        frame.add_path(route.composer._origin_alliance)
    fallback = frame.fallback()
    return fallback if fallback is not None else current


def _endpoint(root, current, order, preceded):
    from .._geometry import out_pose

    candidates = []
    if not _collect_routes(root, candidates, set(), order, False):
        return None
    result = None
    for node in candidates:
        if node is None:
            return None
        pose = (node.composer._start_pose_at(current) if order == "first"
                else node.composer._end_pose_at(current, id(node) not in preceded))
        if pose is None or (result is not None and result != pose):
            return None
        result = pose
    return out_pose(result)


def _route_name(definition) -> str:
    if definition.get("starts_at_live_pose"):
        # tests/fixtures/api/pointToPoint.json, routeName
        return "the route from the robot's pose"
    start = definition["start_pose"]
    return f"the route from ({start.x_m:.2f}, {start.y_m:.2f})"


def _hook_name(hook, definition) -> str:
    """"run command 'Intake' on the way to waypoint 2 of the route from
    (1.00, 2.00)", as the editor names the stretch; a whole-run command (leg -1)
    is "on the whole drive of" its route."""
    where = "the whole drive" if hook.leg < 0 else f"the way to waypoint {hook.leg + 1}"
    return (f"{hook.kind} command '{_command_name(hook.command)}' on {where}"
            f" of {_route_name(definition)}")


_command_name = name_of


def _requirement_name(requirement) -> str:
    get = _wpi_compat.resolve_snake(requirement, "get_name")
    return get() if callable(get) else str(requirement)


def _static_exit_heading(definition) -> bool:
    """whether the route ends on a heading fixed when it was authored; a
    reactive aim with no baked keyframe leaves it to the match, on its own leg
    and on the holding legs after it. A route's freeze resolved it; a
    definition made without one (a connecting drive) asks the core."""
    if "static_exit_heading_rad" in definition:
        return definition["static_exit_heading_rad"] is not None
    return _static_exit_heading_rad(definition["segments"]) is not None


def _exit_tolerances(definition):
    """the route's last leg's arrive_within tolerances, None where that leg
    keeps the configured default."""
    final = definition["segments"][-1]
    return final.translation_tolerance_m, final.rotation_tolerance_rad


def _link_route_steps(steps: Sequence[Any], context: _CompileContext) -> None:
    """link each member of a sequence that ends on a route step to the route
    step the member after it starts on (``_RouteStep._link_next``), looking
    into nested Setlists and sequences (``_CompileContext.first_route``,
    ``last_route``)."""
    for step, following in zip(steps, steps[1:]):
        last = context.last_route(step)
        first = context.first_route(following)
        if last is not None and first is not None and last is not first:
            last._link_next(first, context.start_scopes(following))


def _flow_into(command: TempoCommand, fraction: float, previous_definition,
               next_definition, next_command: TempoCommand) -> None:
    """have every runtime ``command`` builds end moving into the drive
    ``next_command`` runs, joined at the through ``fraction`` of the arrival
    in force at its last waypoint, the join tested as the Setlist tests it
    when the next route starts, after the route of ``previous_definition``:
    the core reads the request as each runtime is built
    (``TempoAuto.flow_into``). A fraction that is not positive ends it at
    rest, as without a request."""
    if not fraction > 0.0:
        return
    build = command._runtime_factory

    # the request last made, with the key of the config values it was made
    # under (_value_key) and its game pack: the next route resolves from
    # those alone, and a rebuild under the same two (a reselected auto, an
    # alliance change) reuses it. Keyed by the config's values, so a list or
    # dict the config holds and robot code changes in place makes it again;
    # the pack, loaded once and never changed, by identity, held weakly so a
    # replaced pack is not kept alive.
    made: list = [None]

    def request() -> Optional[FlowRequest]:
        if not Tempo.is_ready():
            return None
        config, pack = Tempo.config(), Tempo.pack()
        key = value_key(config)
        last = made[0]
        if last is not None and last[1]() is pack and same(last[0], key):
            return last[2]
        target = next_command._runtime_factory()._flow_target()
        if target is None:
            return None
        handle, route = target
        translation, rotation = _exit_tolerances(previous_definition)
        # a drive to the next start plans at Speed.FULL
        handle.speed(0)
        free = _entry_heading_free(next_definition["segments"])
        made_now = FlowRequest(
            fraction, route, handle, free,
            compares_heading(_static_exit_heading(previous_definition), free),
            (translation if translation is not None
             else config.default_translation_tolerance_m,
             rotation if rotation is not None else config.default_rotation_tolerance_rad))
        # kept only under the values it was made from: read again once made,
        # a key that moved while the route resolved (a value robot code
        # changed on another thread, or what the config derives on first use,
        # its footprint circle) keeps nothing, and the next call makes it
        # again
        if same(key, value_key(config)):
            made[0] = (key, weakref.ref(pack), made_now)
        return made_now

    def runtime_factory():
        runtime = build()
        runtime._flow_request = request
        return runtime
    command._runtime_factory = runtime_factory


def _new_tempo_command(definition, factory, policy: str,
                       fallback_alliance: Callable[[], Optional[Alliance]],
                       scheduler: Any = None) -> TempoCommand:
    """a route command asking ``scheduler`` about itself, Setlist's port when
    None."""
    drive, get_pose, set_pose, run_velocity = _require_bindings()

    def runtime_factory():
        return factory(fallback_alliance())
    command = TempoCommand(drive, get_pose, set_pose, run_velocity, runtime_factory, policy,
                           _clock=Setlist._now,
                           _scheduler=scheduler if scheduler is not None else Setlist._scheduler_port)
    command._alliance_fallback = fallback_alliance
    # a frozen definition: every runtime the factory builds is of one route
    command._fixed_route = True
    command._starts_at_live_pose = bool(definition.get("starts_at_live_pose"))
    command._reads_targets_at_start = bool(definition.get("reads_targets_at_start"))
    command._measured_speeds = Setlist._robot_relative_speeds
    from ..composer import _at_configured_speeds
    control = definition["segments"][0].follow_mode
    command._hold_track_width = lambda: (
        (control.track_m if control.track_m > 0.0 else Tempo.config().track_width_m)
        if control._is_heading_coupled else 0.0)
    command._hold_constraints = lambda: _at_configured_speeds(
        list(definition["segments"][:1]), definition["speed_levels"])[0].constraints
    return command._require_hooks(hook.command for hook in definition["hooks"])


def _leaves(node: _Node):
    """route and native-step leaves in compile order."""
    if isinstance(node, (_ComposerNode, _NativeNode)):
        yield node
    elif isinstance(node, _SetlistNode):
        yield from _leaves(node.nested.root)
    elif isinstance(node, (_SequenceNode, _GroupNode)):
        for child in node.children:
            yield from _leaves(child)
    elif isinstance(node, _DeadlineNode):
        yield from _leaves(node.leader)
        for child in node.companions:
            yield from _leaves(child)
    elif isinstance(node, _WhenNode):
        for side in node.sides():
            yield from _leaves(side)


def _route_leaves(node: _Node):
    """route leaves in compile order."""
    return (leaf for leaf in _leaves(node) if isinstance(leaf, _ComposerNode))


def _content(node: _Node) -> str:
    """a prepared step tree as a string: equal strings run the same steps."""
    from .. import _fingerprint as keys
    if isinstance(node, _ComposerNode):
        return f"drive({keys.route(node.definition)}|whole={_scope_content(node.whole)})"
    if isinstance(node, _NativeNode):
        return f"run({keys.hook_key(node.command)})"
    if isinstance(node, _WaitNode):
        return f"wait({node.seconds!r})"
    if isinstance(node, _SetlistNode):
        return (f"setlist({_content(node.nested.root)}"
                f"{_finally_content(node.nested.finally_actions)})")
    if isinstance(node, _SequenceNode):
        return "sequence(" + ", ".join(_content(child) for child in node.children) + ")"
    if isinstance(node, _GroupNode):
        return node.kind + "(" + ", ".join(_content(child) for child in node.children) + ")"
    if isinstance(node, _WhenNode):
        check = node.check
        test = (f"matchTime({check.match_time_s!r})" if check.supplier is None
                else keys.condition_key(check.supplier))
        return f"when({test}: " + ", ".join(_content(side) for side in node.sides()) + ")"
    if isinstance(node, _DeadlineNode):
        return "deadline(" + ", ".join(
            _content(child) for child in (node.leader,) + node.companions) + ")"
    raise AssertionError(type(node).__name__)


def _finally_content(actions: Sequence[Any]) -> str:
    from .. import _fingerprint as keys
    if not actions:
        return ""
    return " finally(" + ",".join(keys.condition_key(action) for action in actions) + ")"


def _scope_content(scope: Optional[Scope]) -> str:
    """a run's whole-run commands and checks as a string."""
    from .. import _fingerprint as keys
    if scope is None:
        return ""
    parts = [f"before={','.join(keys.hook_key(c) for c in scope.run_before)}",
             f"after={','.join(keys.hook_key(c) for c in scope.run_after)}",
             "at=" + ",".join(f"{keys.condition_key(t.condition)}->{keys.hook_key(t.command)}"
                              f"{t.end_fraction}" for t in scope.triggers),
             "while=" + ",".join(f"{keys.condition_key(t.condition)}->{keys.hook_key(t.command)}"
                                 for t in scope.whiles)]
    if scope.end_when is not None:
        parts.append(f"endWhen={keys.condition_key(scope.end_when)}")
    if scope.give_up_after_s is not None:
        parts.append(f"giveUpAfter={scope.give_up_after_s!r}")
    if scope.run_on_failure is not None:
        parts.append(f"onFailure={keys.hook_key(scope.run_on_failure)}")
    return ";".join(parts)


def _shape(node: _Node) -> str:
    if isinstance(node, _ComposerNode): return "route"
    if isinstance(node, _NativeNode): return "command"
    if isinstance(node, _WaitNode): return "wait"
    if isinstance(node, _SetlistNode): return _shape(node.nested.root)
    if isinstance(node, _SequenceNode):
        return "sequence(" + ", ".join(_shape(child) for child in node.children) + ")"
    if isinstance(node, _GroupNode):
        return node.kind + "(" + ", ".join(_shape(child) for child in node.children) + ")"
    if isinstance(node, _WhenNode):
        return "when(" + ", ".join(_shape(side) for side in node.sides()) + ")"
    if isinstance(node, _DeadlineNode):
        return "deadline(" + ", ".join(
            _shape(child) for child in (node.leader,) + node.companions) + ")"
    raise AssertionError(type(node).__name__)


class _Warmer(_auto_registry.Warmer):
    """pre-plans a Setlist, or the one-route auto behind a Composer, for the
    registry. Any other auto has no root of Tempo's to warm."""

    def warm(self, auto: Any, from_update: bool) -> bool:
        if isinstance(auto, Composer):
            auto = auto._direct_auto()
        if isinstance(auto, Setlist):
            return auto._pre_plan(from_update)
        return False

    def freeze(self, auto: Any) -> None:
        if isinstance(auto, (Composer, Setlist)):
            auto._freeze()

    def pre_planned(self, auto: Any) -> bool:
        if isinstance(auto, Composer):
            auto = auto._direct_auto()
        if isinstance(auto, Setlist):
            return auto._start_root().warm_progress().ready
        return False

    def unpin_all(self) -> None:
        _warm_selection.unpin_all()

    def bound(self) -> bool:
        return Setlist.is_configured()

    def warm_ahead(self, auto: Any) -> None:
        if isinstance(auto, Composer):
            auto = auto._direct_auto()
        if isinstance(auto, Setlist):
            auto._start_root()._warmup_here()

    def prebuild(self, auto: Any, one_route: bool = False) -> None:
        if isinstance(auto, Composer):
            auto = auto._direct_auto()
        if isinstance(auto, Setlist):
            auto._prebuild(one_route)

    def refresh_prebuilt(self, auto: Any) -> bool:
        if isinstance(auto, Composer):
            auto = auto._one_route_auto
        if isinstance(auto, Setlist):
            return auto._refresh_prebuilt()
        return False

    def on_scheduler_loop(self, action: Callable[[], Any]) -> None:
        try:
            Setlist._scheduler_port.on_loop_start(action)
        except ImportError:
            # without commands2 there is no scheduler loop; Tempo.update()
            # pre-plans the autos a robot starts.
            pass


_auto_registry.install_warmer(_Warmer())
