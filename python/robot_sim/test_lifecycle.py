"""the match lifecycle: the chooser picks an auto, disabled pre-plans it,
autonomous runs it, and disable or teleop ends it, as many times as a
practice session repeats it."""

from __future__ import annotations

import math
import os

import pytest

from _year import (Pose2d, Rotation2d, call, cmd, current_command, name_of, rotation_deg,
                   scheduler)
from harness import distance, heading_error
from swerve import SwerveRobot, select
from test_alliance import red

from tempo import Alliance, Arrival, Composer, Setlist, TempoAutos

LEFT_START = Pose2d(2.0, 6.0, Rotation2d(0.0))
LEFT_END = Pose2d(3.4, 7.3, rotation_deg(45.0))
RIGHT_START = Pose2d(2.0, 2.0, Rotation2d(0.0))
RIGHT_END = Pose2d(6.8, 2.3, rotation_deg(-90.0))


class LedgerRobot(SwerveRobot):
    """counts every command the scheduler starts and ends."""

    def robotInit(self) -> None:
        self.started: list = []
        self.ended: list = []
        commands = scheduler()
        call(commands, "onCommandInitialize", lambda c: self.started.append(name_of(c)))
        call(commands, "onCommandFinish", lambda c: self.ended.append(name_of(c)))
        call(commands, "onCommandInterrupt", lambda c, *cause: self.ended.append(name_of(c)))
        super().robotInit()

    def running(self) -> list:
        """the names of commands started and not yet ended."""
        open_ = list(self.started)
        for name in self.ended:
            open_.remove(name)
        return open_

    def build_autos(self) -> None:
        left = (Composer.start_at(LEFT_START).origin_alliance(Alliance.BLUE)
                .reset_odometry(True).arrival(Arrival.STOP).to(LEFT_END))
        right = (Composer.start_at(RIGHT_START).origin_alliance(Alliance.BLUE)
                 .reset_odometry(True).arrival(Arrival.STOP)
                 .to(4.0, 2.4).to(RIGHT_END))
        self.left = Setlist.named("Left").drive(left)
        self.right = Setlist.named("Right").drive(right)
        Setlist.named("Do Nothing").then(cmd("none")())

    def default_auto(self):
        return self.left


def ends_at(sim, end: Pose2d, station: str) -> None:
    pose = sim.robot.drive.get_pose()
    target = red(end) if station.startswith("Red") else end
    assert distance(pose, target) < 0.06, f"ended at {pose}, expected {target}"
    assert heading_error(pose, target) < math.radians(4.0)


def run_selected(sim, timeout_s: float = 15.0) -> float:
    sim.autonomous()
    assert not sim.robot.auto_done(), "the auto took the drivetrain"
    return sim.run_until(sim.robot.auto_done, timeout_s, "the auto finishing")


@pytest.mark.background_planning
@pytest.mark.parametrize("station", ["Red2", "Blue2"])
def test_the_chooser_lists_every_named_setlist_and_runs_the_pick(sim_factory, station):
    sim = sim_factory(LedgerRobot, station=station).start()
    robot = sim.robot
    assert sorted(TempoAutos.names()) == ["Do Nothing", "Left", "Right"]
    sim.select_autonomous_disabled(0.1)
    assert call(robot.autos, "getSelected") is robot.left
    select(robot, "Right")
    sim.select_autonomous_disabled(0.1)
    assert call(robot.autos, "getSelected") is robot.right
    assert TempoAutos.selected() is robot.right
    run_selected(sim)
    ends_at(sim, RIGHT_END, station)
    assert robot.auto is robot.right


@pytest.mark.background_planning
def test_disabled_pre_plans_the_pick_and_replans_a_new_pick(sim_factory):
    """the robot's own planning mode: workers pre-plan beside the disabled loop."""
    sim = sim_factory(LedgerRobot, station="Blue1").start()
    robot = sim.robot
    sim.select_autonomous_disabled(0.1)
    sim.settle_disabled(lambda: any(p.ready and p.auto == "Left" for p in robot.recorder.pre_plans))
    select(robot, "Right")
    sim.settle_disabled(lambda: any(p.ready and p.auto == "Right" for p in robot.recorder.pre_plans))
    ready = [p for p in robot.recorder.pre_plans if p.ready and p.auto == "Right"][-1]
    assert ready.plans_total >= 1 and ready.plans_ready == ready.plans_total
    run_selected(sim)
    # the warmed plan was the one the first leg drove: it never waited for one.
    # (the second leg starts at a waypoint with no heading, so it plans as it starts.)
    assert not any("leg 1 waited" in w.message for w in robot.recorder.warnings), \
        robot.recorder.warnings
    ends_at(sim, RIGHT_END, "Blue1")


def test_disable_mid_auto_then_rerun_the_same_auto_twice(sim_factory):
    sim = sim_factory(LedgerRobot, station="Red1").start()
    robot = sim.robot
    select(robot, "Right")
    sim.select_autonomous_disabled(0.2)
    sim.autonomous(1.0)
    moving = robot.drive.get_pose()
    assert distance(moving, red(RIGHT_START)) > 0.3, "the auto drove for a second"
    sim.disabled(0.04)
    assert robot.auto_done() or current_command(robot.drive) is None
    sim.disabled(0.5)
    parked = robot.drive.get_pose()
    sim.disabled(0.5)
    assert distance(parked, robot.drive.get_pose()) < 1e-9, "nothing drives while disabled"

    durations = []
    for _ in range(2):
        durations.append(run_selected(sim))
        ends_at(sim, RIGHT_END, "Red1")
        assert distance(robot.drive.resets[-1], red(RIGHT_START)) < 1e-9
        sim.disabled(0.5)
    assert len(robot.drive.resets) == 3, "each run reset odometry at its start"
    assert abs(durations[0] - durations[1]) < 0.25, durations
    assert robot.running() == [], robot.running()


def test_teleop_interrupts_the_auto_cleanly(sim_factory):
    sim = sim_factory(LedgerRobot, station="Blue3").start()
    robot = sim.robot
    select(robot, "Right")
    sim.select_autonomous_disabled(0.2)
    sim.autonomous(1.2)
    assert robot.drive_command_name() not in ("", "Idle")
    sim.teleop()
    assert robot.auto_done(), robot.drive_command_name()
    sim.teleop(0.5)
    resting = robot.drive.get_pose()
    sim.teleop(1.0)
    assert distance(resting, robot.drive.get_pose()) < 1e-3, "the auto stopped commanding"
    assert robot.teleop_loops >= 70
    assert robot.running() == ["Idle"], robot.running()


def _threads() -> list:
    """the names of this process's threads."""
    names = []
    for task in os.listdir("/proc/self/task"):
        try:
            with open(f"/proc/self/task/{task}/comm", encoding="utf-8") as comm:
                names.append(comm.read().strip())
        except OSError:
            pass
    return sorted(names)


@pytest.mark.skipif(not os.path.isdir("/proc/self/task"), reason="counts threads through /proc")
def test_repeated_runs_leak_no_threads_or_commands(sim_factory):
    sim = sim_factory(LedgerRobot, station="Blue2").start()
    robot = sim.robot
    select(robot, "Right")
    sim.select_autonomous_disabled(0.5)
    run_selected(sim)
    sim.teleop(0.2)
    sim.disabled(0.5)
    baseline = _threads()
    for _ in range(4):
        run_selected(sim)
        sim.teleop(0.2)
        sim.disabled(0.5)
    after = _threads()
    assert len(after) <= len(baseline), f"threads after 4 more runs {after}, before {baseline}"
    assert robot.running() == [], robot.running()


class ManualRobot(SwerveRobot):
    """the scheduling page's robot without the command scheduler: start() in
    autonomousInit, Tempo.update() every loop, Tempo.stop() on disable."""

    def robotInit(self) -> None:
        from swerve import SwerveDrive
        from tempo import Tempo
        from recorder import Recorder

        self.drive = SwerveDrive(configure=False)
        from swerve import robot_config
        Tempo.configure(
            self.drive.get_pose, self.drive.reset_pose,
            self.drive.get_robot_relative_speeds, self.drive.run_velocity,
            robot_config())
        self.recorder = Recorder()
        self.recorder.apply()
        route = (Composer.start_at(RIGHT_START).origin_alliance(Alliance.BLUE)
                 .reset_odometry(True).arrival(Arrival.STOP).to(4.0, 2.4).to(RIGHT_END))
        self.auto = Setlist.named("Right").drive(route)
        self.teleop_loops = 0

    def robotPeriodic(self) -> None:
        from tempo import Tempo
        Tempo.update()
        self.drive.periodic()

    def disabledPeriodic(self) -> None:
        self.auto.warmup()

    def autonomousInit(self) -> None:
        self.auto.start()

    def teleopInit(self) -> None:
        self.auto.cancel()

    def disabledInit(self) -> None:
        from tempo import Tempo
        Tempo.stop()

    def auto_done(self) -> bool:
        return self.auto.is_finished()


@pytest.mark.parametrize("station", ["Red3", "Blue1"])
def test_an_auto_started_without_the_scheduler_runs_from_tempo_update(sim_factory, station):
    sim = sim_factory(ManualRobot, station=station).start()
    robot = sim.robot
    sim.select_autonomous_disabled(0.5)
    sim.autonomous()
    sim.run_until(robot.auto_done, 15.0, "the started auto finishing")
    ends_at(sim, RIGHT_END, station)
    # disable mid-run ends it; a new start runs it again from its start.
    sim.disabled(0.2)
    sim.autonomous(0.6)
    assert not robot.auto.is_finished()
    sim.disabled(0.04)
    assert robot.auto.is_finished()
    sim.autonomous()
    sim.run_until(robot.auto_done, 15.0, "the restarted auto finishing")
    ends_at(sim, RIGHT_END, station)
