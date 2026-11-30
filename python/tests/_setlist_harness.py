"""drives Setlist commands the way the WPILib scheduler would, one 20 ms loop
at a time, on the core's point-mass physics.

the robot clock, the pose getter and the velocity runner the Setlist is
configured with all read the harness; an odometry reset places the robot at
the reset pose. A Setlist's steps run one after another in its auto run, as
its sequence would run them, and commands scheduled on their own run in a small
stand-in for the scheduler that follows WPILib's rules: a schedule or cancel
made inside a loop waits until the loop is over, schedules first; what is
scheduled runs after the command under test each loop, taking its subsystems
from the commands that hold them. Mirrors the Java ``SetlistHarness``.
"""

from __future__ import annotations

import ctypes
import math
from typing import NamedTuple, Optional

import commands2  # type: ignore[import]
import pytest
from ._robotpy import (CANCEL_INCOMING, ChassisSpeeds, UserSubsystem, interruption_of, is_done,
                       name_of, requirements_of)

from tempo import Alliance, Setlist, Tempo
from tempo._geometry import _Pose
from tempo.wpi.setlist import (_connecting_for_testing, _connector_for_testing,
                                _route_reference_for_testing)
from tempo._geometry import as_pose, out_pose

from .conftest import _MINIMAL_PACK_TOML, _native_available

DT = 0.02


class Tick(NamedTuple):
    """one loop of a run: which step ran, whether it was connecting, the pose
    the step read, the speeds commanded that loop, and the reference pose the
    connecting drive, or else the route, commanded, if any."""
    t: float
    step: int
    connecting: bool
    pose: _Pose
    speeds: object = None
    reference: Optional[_Pose] = None


class Drive(UserSubsystem):
    """the drivetrain subsystem, named so console lines read naturally."""


def _requires(command, subsystem) -> bool:
    return any(r is subsystem for r in requirements_of(command))


class Scheduler:
    """the scheduler stand-in, on WPILib's rules: ``direct`` is the command the
    harness is running as if the scheduler ran it directly. Outside a loop a
    schedule starts at once and a cancel ends a running command at once.
    Inside a loop both wait until it is over, the schedules first, so a command
    scheduled and cancelled on one loop starts and then ends. A schedule
    interrupts the commands holding its subsystems unless one of them refuses
    (``kCancelIncoming``), and then it is dropped; ``refused`` lists those. A
    schedule that would interrupt the command under test fails the test."""

    def __init__(self) -> None:
        self.direct = None
        self.scheduled: list = []
        self.refused: list = []
        self.active: list = []
        self.defaults: dict = {}
        self._in_loop = False
        self._to_schedule: list = []
        self._to_cancel: list = []
        self._end_actions: list = []
        self._init_actions: list = []
        self._loop_start_actions: list = []

    def is_scheduled(self, command) -> bool:
        return command is self.direct or any(c is command for c in self.active)

    def schedule(self, command) -> None:
        if self._in_loop:
            self._to_schedule.append(command)
            return
        if self.is_scheduled(command):
            return
        holders: list = []
        for requirement in requirements_of(command):
            holder = self.requiring(requirement)
            if holder is not None and not any(h is holder for h in holders):
                holders.append(holder)
        for holder in holders:
            if (interruption_of(holder)
                    == CANCEL_INCOMING):
                self.refused.append(command)
                return
        for holder in holders:
            if holder is self.direct:
                raise AssertionError(
                    f"scheduling '{name_of(command)}' interrupts the command under test")
            self.cancel(holder)
        self.scheduled.append(command)
        self.active.append(command)
        command.initialize()
        for action in self._init_actions:
            action(command)

    def requiring(self, subsystem):
        if self.direct is not None and _requires(self.direct, subsystem):
            return self.direct
        for command in self.active:
            if _requires(command, subsystem):
                return command
        return None

    def default_command(self, subsystem):
        return self.defaults.get(subsystem)

    def identity(self):
        return self

    def on_command_end(self, action) -> None:
        self._end_actions.append(action)

    def on_command_initialize(self, action) -> None:
        self._init_actions.append(action)

    def on_loop_start(self, action) -> None:
        if not any(a is action for a in self._loop_start_actions):
            self._loop_start_actions.append(action)

    def unregister_all_subsystems(self) -> None:
        """drop every loop-start action, as unregistering every subsystem drops
        its marker."""
        self._loop_start_actions.clear()

    def _ended(self, command) -> None:
        for action in self._end_actions:
            action(command)

    def start_default(self, command) -> None:
        """start ``command`` as the default command of each of its
        subsystems."""
        for requirement in requirements_of(command):
            self.defaults[requirement] = command
        self.active.append(command)
        command.initialize()

    def cancel(self, command) -> None:
        if self._in_loop:
            self._to_cancel.append(command)
            return
        if any(c is command for c in self.active):
            self.active = [c for c in self.active if c is not command]
            command.end(True)
            self._ended(command)

    def begin_loop(self) -> None:
        """a loop begins: its start actions run, then the command under test
        runs first."""
        for action in self._loop_start_actions:
            action()
        self._in_loop = True

    def loop(self) -> None:
        """after the command under test: run what is active, then what the
        loop scheduled, then what it cancelled."""
        self._in_loop = True
        index = 0
        while index < len(self.active):
            command = self.active[index]
            command.execute()
            if is_done(command):
                del self.active[index]
                command.end(False)
                self._ended(command)
            else:
                index += 1
        self._in_loop = False
        starting, self._to_schedule = self._to_schedule, []
        ending, self._to_cancel = self._to_cancel, []
        for command in starting:
            self.schedule(command)
        for command in ending:
            self.cancel(command)


class SetlistHarness:
    def __init__(self) -> None:
        self.drive = Drive()
        self.resets: list = []
        self.ticks: list = []
        self.scheduler = Scheduler()
        self.t = 100.0
        self._pose = _Pose(0.0, 0.0, 0.0)
        self._speeds = ChassisSpeeds()
        self._sim = None
        Setlist._reset_registry_for_testing()
        # every write to the drivetrain, in order: (clock, who wrote, speeds),
        # "route" for the velocity runner the Setlist is configured with and
        # "command" for any other command driving the robot.
        self.writes: list = []
        self.report_speeds(None)
        Setlist._set_clock_for_testing(lambda: self.t)
        Setlist._set_scheduler_port_for_testing(self.scheduler)
        # the robot is enabled for every loop the harness runs, unless a test
        # says otherwise.
        self.disabled = False
        from tempo import _direct_runs
        _direct_runs._set_disabled_source_for_testing(lambda: self.disabled)

    def report_speeds(self, measured) -> None:
        """bind this harness's drivetrain with ``measured`` as its measured
        robot-relative speeds; None reports none."""
        Setlist.configure(self.drive, lambda: out_pose(self._pose),
                          self._reset, self._route_command, measured)

    def _reset(self, pose) -> None:
        at = as_pose(pose)
        self.resets.append(at)
        self.place(at)

    def _command(self, speeds) -> None:
        """the speeds the next loop's physics runs under, from a command
        other than the route."""
        self._speeds = speeds
        self.writes.append((self.t, "command", speeds))

    def _route_command(self, speeds) -> None:
        self._speeds = speeds
        self.writes.append((self.t, "route", speeds))

    def place(self, at: _Pose) -> None:
        """put the robot at ``at``, at rest."""
        from tempo._native import _lib
        self._pose = at
        self._free_sim()
        self._sim = _lib.tempo_sim_physics_new(
            at.x_m, at.y_m, at.heading_rad, DT, 0.0, 0.0, 0.0, 0.0, 0.0, 0)

    def pose(self) -> _Pose:
        return self._pose

    def advance(self) -> None:
        """the physics for one loop under the speeds commanded last, then the
        clock advances."""
        from tempo._native import _lib
        if self._sim is None:
            self.place(self._pose)
        out = (ctypes.c_double * 8)()
        assert _lib.tempo_sim_physics_step(
            self._sim, self._speeds.vx, self._speeds.vy, self._speeds.omega, out) != 0
        self._pose = _Pose(out[3], out[4], out[5])
        self.t += DT

    def run(self, command, step: int = 0, max_s: float = 20.0, every_loop=None,
            direct: bool = True) -> bool:
        """run ``command`` from initialize to its end, a loop at a time, as the
        scheduler would run it directly: execute, then isFinished, then end,
        then whatever it scheduled. ``direct`` False runs it as a command inside
        a larger one. Returns whether it finished within ``max_s``; one that
        did not is interrupted."""
        self.scheduler.direct = command if direct else None
        try:
            command.initialize()
            until = self.t + max_s
            while self.t < until:
                self.scheduler.begin_loop()
                command.execute()
                if every_loop is not None:
                    every_loop()
                connector = _connector_for_testing(command)
                reference = (_route_reference_for_testing(command) if connector is None
                             else connector._reference_now())
                done = is_done(command)
                if done:
                    # the scheduler has let go of a command by the time what
                    # its end scheduled starts.
                    self.scheduler.direct = None
                    command.end(False)
                self.ticks.append(Tick(self.t, step, _connecting_for_testing(command),
                                       self._pose, self._speeds, reference))
                self.scheduler.loop()
                self.advance()
                if done:
                    return True
            command.end(True)
            return False
        finally:
            self.scheduler.direct = None

    def parallel(self, first, second, max_s: float = 20.0) -> bool:
        """run ``first`` and ``second`` side by side, as a parallel group
        would, in that order each loop, until ``first`` finishes; ``second``
        is then interrupted. Returns whether ``first`` finished within
        ``max_s``."""
        first.initialize()
        second.initialize()
        until = self.t + max_s
        while self.t < until:
            self.scheduler.begin_loop()
            first.execute()
            second.execute()
            done = is_done(first)
            if done:
                first.end(False)
                second.end(True)
            self.ticks.append(Tick(self.t, 0, False, self._pose, self._speeds, None))
            self.scheduler.loop()
            self.advance()
            if done:
                return True
        first.end(True)
        second.end(True)
        return False

    def race(self, command, other, max_s: float = 20.0) -> bool:
        """run ``command`` directly as a race with a command that finishes once
        ``other()`` holds: on that loop, after ``command`` executes, the race
        interrupts it. Returns whether the race ended within ``max_s``."""
        command.initialize()
        until = self.t + max_s
        while self.t < until:
            self.scheduler.begin_loop()
            command.execute()
            done = is_done(command)
            raced = not done and other()
            if done or raced:
                command.end(raced)
            self.ticks.append(Tick(self.t, 0, False, self._pose, self._speeds, None))
            self.scheduler.loop()
            self.advance()
            if done or raced:
                return True
        command.end(True)
        return False

    def run_scheduled(self, max_s: float) -> None:
        """loops of the scheduler stand-in alone, until nothing it runs is left
        or ``max_s`` passes."""
        until = self.t + max_s
        while self.t < until and self.scheduler.active:
            self.scheduler.begin_loop()
            self.scheduler.loop()
            self.advance()

    def run_step(self, compiled, index: int, max_s: float = 20.0) -> bool:
        """run step ``index`` of ``compiled`` in its auto run."""
        run, steps, _ = compiled
        return self.run(steps[index], index, max_s, run.execute, direct=False)

    def run_steps(self, setlist, max_s: float = 20.0):
        """run a Setlist's steps in order, as its sequence would, sharing one
        auto run whose clock starts now. Tick step indices are positions in
        the compiled steps."""
        compiled = setlist._compiled_steps_for_testing()
        compiled[0].mark_start(self.t)
        for index in range(len(compiled[1])):
            assert self.run_step(compiled, index, max_s), f"step {index} did not finish"
        return compiled

    def run_top_steps(self, setlist, max_s: float = 20.0):
        """run a Setlist's top-level steps in order, as its sequence would,
        sharing one auto run whose clock starts now: a branch runs as one step.
        Tick step indices are positions in the compiled steps."""
        compiled = setlist._compiled_top_steps_for_testing()
        compiled[0].mark_start(self.t)
        for index in range(len(compiled[1])):
            assert self.run_step(compiled, index, max_s), f"step {index} did not finish"
        return compiled

    def route_start(self, step: int) -> int:
        """the index of the first tick of ``step``'s route after its connecting
        drive, or -1."""
        for index, tick in enumerate(self.ticks):
            if tick.step == step and not tick.connecting:
                return index
        return -1

    def last_pose(self, step: int) -> Optional[_Pose]:
        last = None
        for tick in self.ticks:
            if tick.step == step:
                last = tick.pose
        return last

    def _free_sim(self) -> None:
        if self._sim is not None:
            from tempo._native import _lib
            _lib.tempo_sim_physics_free(self._sim)
            self._sim = None

    def close(self) -> None:
        self._free_sim()
        Setlist._reset_registry_for_testing()


def _field_config():
    from tempo.config import _ResolvedConfig
    from tempo.types import FollowerGains, ReplanSettings, TrajectoryConstraints
    return _ResolvedConfig(
        ReplanSettings.defaults(),
        TrajectoryConstraints(5.0, 6.0, 7.0),
        FollowerGains.defaults(),
        0.2,
    )


@pytest.fixture
def harness(monkeypatch):
    """a real 20 x 20 m pack with centerRotate about (10, 10), a blue robot,
    and a harness driving it."""
    from tempo import GamePack

    if not _native_available():
        pytest.skip("libtempo_core not built; run: cd rust && cargo build --release")
    config = _field_config()
    monkeypatch.setattr(Tempo, "config", classmethod(lambda cls: config))
    monkeypatch.setattr(Tempo, "_alliance_source", lambda: Alliance.BLUE)
    with GamePack.from_toml(_MINIMAL_PACK_TOML) as pack:
        monkeypatch.setattr(Tempo, "pack", classmethod(lambda cls: pack))
        monkeypatch.setattr(Tempo, "_active_pack", pack)
        monkeypatch.setattr(Tempo, "_active_config", config)
        running = SetlistHarness()
        try:
            yield running
        finally:
            running.close()


def distance(pose: _Pose, x: float, y: float) -> float:
    return math.hypot(pose.x - x, pose.y - y)
