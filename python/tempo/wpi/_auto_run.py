"""what one run of an auto shares across its steps.

the moment the auto started, which ``Condition.match_time`` counts from in
every route; whether a route has started yet, since only the first to start
resets odometry; what the next route's join test uses (whether its start
heading counts, and the arrival tolerance of the route that just ended); and
the ``run_on_failure`` recoveries that outlive the route that started them.
Every run builds a fresh one.

recoveries run inside the auto: its owner executes them each loop after its
own steps and interrupts them when it is interrupted. When the auto's steps
finish while recoveries still run, a directly scheduled owner ends and hands
each one to its own :class:`RecoveryTail`, which holds only that recovery's
subsystems; an owner running inside a larger command keeps running them until
they finish.

inside the auto, a step, hook or recovery that starts takes over from a
recovery, or a whole-run command of the route step running, that is the same
command or shares a subsystem with it, the way WPILib interrupts a command
whose subsystem a new one takes; one that does not allow interruption
(``kCancelIncoming``) refuses the newcomer instead. Mirrors the Java
``AutoRun``.
"""

from __future__ import annotations

import math
from typing import Any, List, Optional

from .._command_base import Command, finished, interruption, name_of, refuses_interruption
from .._command_base import requirements as _requirements
from .._command_base import runs_when_disabled

from ._command_cleanup import cleanup
from .. import _native_hooks


def conflicts(running: Any, incoming: Any) -> bool:
    """whether ``incoming`` would take over from ``running``."""
    return running is incoming or not _requirements(running).isdisjoint(_requirements(incoming))


def blocker_among(commands: List[Any], incoming: Any) -> Optional[Any]:
    """the first of ``commands`` that conflicts with ``incoming`` and refuses
    it."""
    for command in commands:
        if conflicts(command, incoming) and refuses_interruption(command):
            return command
    return None


def interrupt_among(commands: List[Any], incoming: Any) -> None:
    """end every one of ``commands`` that conflicts with ``incoming``."""
    index = 0
    while index < len(commands):
        command = commands[index]
        if conflicts(command, incoming):
            del commands[index]
            command.end(True)
        else:
            index += 1


def refused(incoming: Any, blocker: Any) -> str:
    """the console line for a start refused by ``blocker``."""
    return (f"[Tempo] command '{name_of(incoming)}' did not start: '{name_of(blocker)}'"
            " is running and cannot be interrupted")


class AutoRun:
    """one auto run's clock, join state and recoveries."""

    def __init__(self) -> None:
        self._running: List[Any] = []
        # adopted this loop: their first execute is the next loop, as a
        # scheduled command's is.
        self._starting: List[Any] = []
        self._start_s = float("nan")
        self._compare_heading = True
        # the arrival tolerance of the route that just ended; NaN when no route
        # precedes the next join, which then uses the configured default.
        self._join_translation_tolerance_m = float("nan")
        self._join_rotation_tolerance_rad = float("nan")
        # how the route that just ended flowed into the next drive, (vx, vy,
        # omega, handover distance) in the runtime frame; None where it ended
        # at rest or no route precedes the join.
        self._join_flow: Optional[tuple] = None
        self._route_started = False
        # routes that have started driving this run, and the auto's name, as
        # its logged state carries it; None where none was given.
        self._steps = 0
        self.auto_name: Optional[str] = None
        # the whole-run commands of the route step running now, or None.
        self._step_hooks: Optional[Any] = None

    def next_step(self) -> int:
        """the number the next route to drive in this run takes, counting
        from 0."""
        step = self._steps
        self._steps += 1
        return step

    def starts_first_route(self) -> bool:
        """True for the first route of this run to start driving, False for
        every later one: the first resets odometry by its own setting and
        never connects, whichever route it is."""
        first = not self._route_started
        self._route_started = True
        return first

    def step_hooks(self, hooks: Any) -> None:
        """the whole-run commands of the route step running now."""
        self._step_hooks = hooks

    def release_step_hooks(self, hooks: Any) -> None:
        """the route step running ``hooks`` has ended."""
        if self._step_hooks is hooks:
            self._step_hooks = None

    def runs_step_hook(self, command: Any) -> bool:
        """whether ``command`` runs as a whole-run command of the route step
        running now."""
        return self._step_hooks is not None and self._step_hooks.contains(command)

    @property
    def start_s(self) -> float:
        """the auto clock's origin on the robot clock, or NaN before the
        auto's first loop."""
        return self._start_s

    def mark_start(self, now_s: float) -> None:
        """start the auto clock at ``now_s`` unless it has started."""
        if math.isnan(self._start_s):
            self._start_s = now_s

    @property
    def compare_heading(self) -> bool:
        """whether the next route's start heading is compared with the
        robot's before it runs: False only while the robot last drove a route
        that ends on a dynamic heading."""
        return self._compare_heading

    @property
    def join_translation_tolerance_m(self) -> float:
        """how far from the next route's start the robot may stand, meters:
        the arrival tolerance of the route that just ended, or NaN when no
        route precedes the join."""
        return self._join_translation_tolerance_m

    @property
    def join_rotation_tolerance_rad(self) -> float:
        """the heading counterpart of ``join_translation_tolerance_m``,
        radians."""
        return self._join_rotation_tolerance_rad

    @property
    def join_flow(self) -> Optional[tuple]:
        """how the route that just ended flowed into the next drive: its last
        command's field-frame (vx, vy, omega) and its last leg's moving
        handover distance; None where it ended at rest."""
        return self._join_flow

    def slow_join_flow(self, motion: tuple) -> None:
        """the join slowed the robot to ``motion`` (field vx, vy and turn
        rate) while the next route's runtime was built: the flow the join
        decides from moves with it, and ends once the robot is at rest."""
        if self._join_flow is None:
            return
        if math.hypot(motion[0], motion[1]) <= 1e-3:
            self._join_flow = None
            return
        self._join_flow = (motion[0], motion[1], motion[2]) + tuple(self._join_flow[3:])

    def clear_join_flow(self) -> None:
        """the join stopped the robot while the next route's runtime was
        built: it no longer moves as the route before left it."""
        self._join_flow = None

    def route_ended(self, static_exit_heading: bool, translation_tolerance_m: float,
                    rotation_tolerance_rad: float, flow: Optional[tuple] = None) -> None:
        """a route or connecting drive ended; ``static_exit_heading`` is its
        last leg's, the tolerances are the ones its last leg accepts as
        arriving, and ``flow`` is how it ended moving into the next drive, or
        None where it ended at rest."""
        self._compare_heading = static_exit_heading
        self._join_translation_tolerance_m = translation_tolerance_m
        self._join_rotation_tolerance_rad = rotation_tolerance_rad
        self._join_flow = flow

    def drive_command_started(self) -> None:
        """a command that requires the drivetrain started: the robot is no
        longer where a route left it."""
        self._compare_heading = True
        self._join_translation_tolerance_m = float("nan")
        self._join_rotation_tolerance_rad = float("nan")
        self._join_flow = None

    def blocker(self, incoming: Any) -> Optional[Any]:
        """the running recovery, or whole-run command of the route step running
        now, that refuses to give way to ``incoming``: one that is the same
        command or shares a subsystem with it, and does not allow interruption.
        None when none does."""
        found = blocker_among(self._running, incoming)
        if found is None:
            found = blocker_among(self._starting, incoming)
        if found is None and self._step_hooks is not None:
            found = self._step_hooks.blocker(incoming)
        return found

    def claim(self, incoming: Any) -> bool:
        """make way for ``incoming``: interrupt every recovery, and every
        whole-run command of the route step running now, that is the same
        command or shares a subsystem with it. Returns False, interrupting
        nothing, when one of them does not allow interruption."""
        if self.blocker(incoming) is not None:
            return False
        interrupt_among(self._running, incoming)
        interrupt_among(self._starting, incoming)
        if self._step_hooks is not None:
            self._step_hooks.interrupt(incoming)
        return True

    def adopt(self, recovery: Any) -> bool:
        """start ``recovery``; its first execute is the next loop. A recovery
        already running keeps running. Returns False when a running recovery
        refuses to give way to it."""
        if any(recovery is c for c in self._running) or any(
                recovery is c for c in self._starting):
            return True
        if not self.claim(recovery):
            return False
        try:
            recovery.initialize()
        except Exception as failure:
            _native_hooks.note_failure(recovery, failure)
            raise
        self._starting.append(recovery)
        return True

    def execute(self) -> None:
        """one loop of every running recovery; finished ones end."""
        index = 0
        while index < len(self._running):
            recovery = self._running[index]
            try:
                recovery.execute()
            except Exception as failure:
                _native_hooks.note_failure(recovery, failure)
                raise
            if finished(recovery):
                del self._running[index]
                recovery.end(False)
            else:
                index += 1
        self._running.extend(self._starting)
        self._starting.clear()

    def idle(self) -> bool:
        """True when no recovery is running."""
        return not self._running and not self._starting

    def hand_off(self) -> List["RecoveryTail"]:
        """one :class:`RecoveryTail` per recovery still running, which this
        run no longer runs."""
        tails = [RecoveryTail(recovery) for recovery in self._running + self._starting]
        self._running.clear()
        self._starting.clear()
        return tails

    def end(self) -> None:
        """interrupt every recovery still running."""
        recoveries = self._running + self._starting
        self._running.clear()
        self._starting.clear()
        cleanup(*(lambda c=c: c.end(True) for c in recoveries))


class RecoveryTail(Command):
    """a recovery still running when its auto's steps finished, scheduled on
    its own. It requires only that recovery's subsystems, never the
    drivetrain, so the auto releases the drive the moment its steps finish,
    and it answers for the recovery's name, interruption behavior and whether
    it runs disabled. It does not initialize the recovery again: the recovery
    carries on from where the auto left it, and the tail ends when it does."""

    def __init__(self, recovery: Any) -> None:
        super().__init__()
        self._recovery = recovery
        requirements = _requirements(recovery)
        if requirements:
            self.addRequirements(*requirements)
        self.setName(name_of(recovery))

    def initialize(self) -> None:
        pass

    def execute(self) -> None:
        self._recovery.execute()

    def isFinished(self) -> bool:
        return finished(self._recovery)

    def end(self, interrupted: bool) -> None:
        self._recovery.end(interrupted)

    def runsWhenDisabled(self) -> bool:
        return runs_when_disabled(self._recovery)

    def getInterruptionBehavior(self) -> Any:
        return interruption(self._recovery)
