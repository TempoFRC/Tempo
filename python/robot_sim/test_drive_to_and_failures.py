"""point-to-point drives bound to controller buttons in teleop, and the
failure handling of the failure-handling and arrive-with pages: give up
after a time, run a recovery, end early on a sensor, skip a leg that cannot
be planned, and hand the arrival to the robot's own drivetrain command.
"""

from __future__ import annotations

import math

import pytest

from _year import (CommandXboxController, Pose2d, Rotation2d, Translation2d, UserCommand,
                   XboxControllerSim, call, press, rotation_deg)
from harness import distance, heading_error
from mechanisms import Mechanism, Timeline
from swerve import SwerveRobot
from test_alliance import red

from tempo import Alliance, Arrival, Composer, Setlist, Tempo

TELEOP_START = Pose2d(6.0, 2.0, Rotation2d(0.0))
BUTTON_TARGET = Pose2d(9.0, 5.0, rotation_deg(90.0))
#: a field point a function returns, which Tempo never mirrors.
LIVE_TARGET = Translation2d(7.0, 5.5)


def on(station: str, pose: Pose2d) -> Pose2d:
    return red(pose) if station.startswith("Red") else pose


class ButtonRobot(SwerveRobot):
    def robotInit(self) -> None:
        super().robotInit()
        self.controller = CommandXboxController(0)
        call(self.controller.a(), "whileTrue", Tempo.to(BUTTON_TARGET).command())
        call(self.controller.b(), "whileTrue", Tempo.to(lambda: LIVE_TARGET).command())
        call(self.controller.x(), "whileTrue",
             Tempo.to(8.0, 2.0).to(9.0, 3.0).arrive_within(0.03, math.radians(2))
             .give_up_after(4.0).command())


def teleop_at_start(sim) -> XboxControllerSim:
    sim.robot.drive.reset_pose(TELEOP_START)
    sim.teleop(0.2)
    return XboxControllerSim(0)


def hold(sim, controller: XboxControllerSim, button: str, seconds: float) -> None:
    press(controller, button, True)
    sim.teleop(seconds)


def release(sim, controller: XboxControllerSim, button: str) -> None:
    press(controller, button, False)
    sim.teleop()


@pytest.mark.parametrize("station", ["Red1", "Blue1"])
def test_a_held_button_drives_to_a_fixed_target_mirrored_on_red(sim_factory, station):
    sim = sim_factory(ButtonRobot, station=station).start()
    controller = teleop_at_start(sim)
    hold(sim, controller, "A", 5.0)
    pose = sim.robot.drive.get_pose()
    target = on(station, BUTTON_TARGET)
    assert distance(pose, target) < 0.06, pose
    assert heading_error(pose, target) < math.radians(4)
    release(sim, controller, "A")
    assert sim.robot.auto_done()


@pytest.mark.parametrize("station", ["Red2", "Blue2"])
def test_a_target_function_is_used_as_is_in_the_field_frame(sim_factory, station):
    sim = sim_factory(ButtonRobot, station=station).start()
    controller = teleop_at_start(sim)
    hold(sim, controller, "B", 5.0)
    assert distance(sim.robot.drive.get_pose(), LIVE_TARGET) < 0.06


def test_releasing_the_button_stops_the_drive(sim_factory):
    sim = sim_factory(ButtonRobot, station="Blue3").start()
    controller = teleop_at_start(sim)
    hold(sim, controller, "A", 0.6)
    assert sim.robot.drive_command_name() not in ("", "Idle")
    release(sim, controller, "A")
    assert sim.robot.auto_done()
    # the drivetrain coasts down from the speed it had.
    sim.teleop(1.0)
    stopped = sim.robot.drive.get_pose()
    sim.teleop(0.5)
    assert distance(stopped, sim.robot.drive.get_pose()) < 1e-3
    assert distance(stopped, BUTTON_TARGET) > 0.5, "the drive ended short of its target"
    # the next press drives again from where the robot stopped.
    hold(sim, controller, "A", 5.0)
    assert distance(sim.robot.drive.get_pose(), BUTTON_TARGET) < 0.06


def test_a_two_leg_drive_to_with_leg_options(sim_factory):
    sim = sim_factory(ButtonRobot, station="Blue1").start()
    controller = teleop_at_start(sim)
    hold(sim, controller, "X", 6.0)
    assert distance(sim.robot.drive.get_pose(), Translation2d(9.0, 3.0)) < 0.03


class FailureRobot(SwerveRobot):
    def robotInit(self) -> None:
        self.timeline = Timeline(lambda: self.drive.get_pose())
        self.arm = Mechanism("Arm", self.timeline)
        self.intake = Mechanism("Intake", self.timeline)
        super().robotInit()

    def default_auto(self):
        return self.routine

    def route(self) -> Composer:
        return (Composer.start_at(TELEOP_START).origin_alliance(Alliance.BLUE)
                .reset_odometry(True))


def run(sim, timeout_s: float = 20.0) -> None:
    sim.select_autonomous_disabled(0.2)
    sim.autonomous()
    sim.run_until(sim.robot.auto_done, timeout_s, "the auto finishing")


class GiveUp(FailureRobot):
    def build_autos(self) -> None:
        arm = self.arm
        self.routine = Setlist.named("Give up").drive(
            self.route().arrival(Arrival.STOP)
            .to(10.5, 2.0).give_up_after(0.6)
            .run_after(arm.timed("skipped", 0.1))
            .run_on_failure(arm.timed("recover", 0.3))
            .to(9.0, 5.0)
            .run_after(arm.action("second leg")))


def test_give_up_after_skips_run_after_and_runs_the_recovery(sim_factory):
    sim = sim_factory(GiveUp, station="Blue1").start()
    run(sim)
    robot = sim.robot
    assert [g.cause.value for g in robot.recorder.give_ups] == ["timeout"]
    assert robot.recorder.give_ups[0].leg == 0
    labels = robot.timeline.labels()
    assert "skipped:start" not in labels
    assert labels[:1] == ["recover:start"], labels
    assert "second leg:action" in labels
    assert distance(robot.drive.get_pose(), Translation2d(9.0, 5.0)) < 0.06
    recover = robot.timeline.first("recover", "start")
    assert distance(recover.pose, Translation2d(10.5, 2.0)) > 1.0, "gave up short of the target"


class EndWhen(FailureRobot):
    def build_autos(self) -> None:
        intake = self.intake
        self.routine = Setlist.named("End when").drive(
            self.route().to(10.5, 2.0).end_when(intake.has_piece)
            .run_after(intake.action("after")))


def test_end_when_ends_the_leg_on_a_sensor_and_runs_run_after(sim_factory):
    sim = sim_factory(EndWhen, station="Red2").start()
    robot = sim.robot
    sim.select_autonomous_disabled(0.2)
    sim.autonomous(0.8)
    robot.intake.piece = True
    sim.run_until(robot.auto_done, 5.0, "the auto finishing")
    after = robot.timeline.first("after", "action")
    assert distance(after.pose, red(Pose2d(10.5, 2.0, Rotation2d()))) > 1.0
    assert not robot.recorder.give_ups


class NoRoute(FailureRobot):
    def build_autos(self) -> None:
        arm = self.arm
        # the first target is inside the hub: the leg cannot be planned.
        self.routine = Setlist.named("No route").drive(
            self.route().to(4.6, 4.0).run_on_failure(arm.action("recover"))
            .to(8.0, 3.0))


@pytest.mark.parametrize("station", ["Red3", "Blue3"])
def test_a_leg_into_an_obstacle_is_skipped_and_the_route_moves_on(sim_factory, station):
    sim = sim_factory(NoRoute, station=station).start()
    run(sim)
    robot = sim.robot
    assert [g.cause.value for g in robot.recorder.give_ups] == ["noRoute"]
    assert robot.timeline.labels() == ["recover:action"]
    assert distance(robot.drive.get_pose(), on(station, Pose2d(8.0, 3.0, Rotation2d()))) < 0.06


class Align(UserCommand):
    """a drivetrain command that drives straight at a target at 1 m/s."""

    def __init__(self, robot, target: Translation2d) -> None:
        super().__init__()
        self._robot = robot
        self._target = target
        call(self, "addRequirements", robot.drive)
        call(self, "setName", "Align")

    def initialize(self) -> None:
        self._robot.timeline.note("align", "start")

    def execute(self) -> None:
        pose = self._robot.drive.get_pose()
        dx, dy = self._target.x - pose.x, self._target.y - pose.y
        norm = math.hypot(dx, dy)
        scale = 0.0 if norm < 1e-9 else min(1.0, 3.0 * norm) / norm
        self._robot.drive.drive_field_relative(dx * scale, dy * scale, 0.0)

    def isFinished(self) -> bool:
        pose = self._robot.drive.get_pose()
        return math.hypot(self._target.x - pose.x, self._target.y - pose.y) < 0.02

    def end(self, interrupted: bool) -> None:
        self._robot.timeline.note("align", "interrupted" if interrupted else "end")


class ArriveWith(FailureRobot):
    def build_autos(self) -> None:
        # the align's target is in the field frame; this robot runs on blue.
        self.align_target = Translation2d(9.0, 2.0)
        self.routine = Setlist.named("Arrive with").drive(
            self.route().to(9.0, 2.0)
            .arrive_with(0.7, Align(self, self.align_target))
            .run_after(self.arm.action("after align")))


def test_arrive_with_hands_the_end_of_the_leg_to_a_drive_command(sim_factory):
    sim = sim_factory(ArriveWith, station="Blue2").start()
    run(sim)
    timeline = sim.robot.timeline
    assert timeline.labels() == ["align:start", "align:end", "after align:action"]
    handover = timeline.first("align", "start").pose
    assert abs(handover.x - (6.0 + 0.7 * 3.0)) < 0.2, handover
    assert distance(sim.robot.drive.get_pose(), Translation2d(9.0, 2.0)) < 0.03
