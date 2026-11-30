"""autos on a robot laid out as many Python teams lay one out (see
``robots/team_style.py``): Tempo configured while a module is imported,
before the robot exists; a ``RobotContainer`` that swallows loop errors; a
vendor-style drivetrain whose pose reset shows a loop late and whose pose
jumps as vision corrects odometry drift."""

from __future__ import annotations

import math

import pytest

from _year import Pose2d, Rotation2d, Translation2d, rotation_deg
from harness import distance, heading_error
from mechanisms import Mechanism, Timeline
from test_alliance import red

import team_style
from team_style import Drive, RobotContainer

from tempo import Alliance, Arrival, Composer, Condition, Setlist, Tempo

START = Pose2d(6.0, 1.5, Rotation2d(math.pi))
END = Pose2d(9.5, 5.5, rotation_deg(90.0))


def on(station: str, pose: Pose2d) -> Pose2d:
    return red(pose) if station.startswith("Red") else pose


class Robot(RobotContainer):
    def __init__(self) -> None:
        super().__init__()

    def build_autos(self) -> None:
        from recorder import Recorder
        self.recorder = Recorder()
        self.recorder.apply()
        self.timeline = Timeline(lambda: Drive.instance.drivetrain.true_pose)
        self.shooter = Mechanism("Shooter", self.timeline)
        route = (Composer.start_at(START).origin_alliance(Alliance.BLUE).reset_odometry(True)
                 .to(8.0, 2.5).run(0.5, self.shooter.timed("spin up", 0.4))
                 .to(END).arrival(Arrival.STOP)
                 .run(Condition.match_time(1.5), self.shooter.action("matchTime"))
                 .run_after(self.shooter.timed("shoot", 0.3)))
        self.match = Setlist.named("Two Stop").drive(route)

    def default_auto(self):
        return self.match


def test_tempo_was_configured_while_the_drive_module_was_imported():
    assert team_style.Drive.instance is not None
    assert Tempo.is_ready()


@pytest.mark.parametrize("station", ["Red2", "Blue1"])
def test_the_auto_ends_on_target_by_the_true_pose(sim_factory, station):
    sim = sim_factory(Robot, station=station).start()
    robot = sim.robot
    sim.select_autonomous_disabled(0.3)
    sim.autonomous()
    sim.run_until(robot.auto_done, 20.0, "the auto finishing")
    assert robot.loop_errors == []
    drive = Drive.instance
    assert drive.vision_jumps and max(drive.vision_jumps) > 0.01, "vision moved the pose"
    target = on(station, END)
    true_pose = drive.drivetrain.true_pose
    # the route closes on the estimate within its 5 cm tolerance, and a vision
    # correction that lands once the route has ended moves the estimate by at
    # most that correction; the estimate is within the drift of one vision
    # period of the truth.
    assert distance(drive.get_pose(), target) < 0.05 + drive.vision_jumps[-1] + 1e-3
    assert distance(true_pose, target) < 0.15, true_pose
    assert heading_error(true_pose, target) < math.radians(4)
    labels = robot.timeline.labels()
    assert labels.index("spin up:start") < labels.index("shoot:start")
    assert "matchTime:action" in labels


def test_a_pose_reset_that_shows_a_loop_late_starts_the_route_cleanly(sim_factory):
    sim = sim_factory(Robot, station="Blue2").start()
    robot = sim.robot
    drive = Drive.instance
    drive.vision_period_loops = 0
    sim.select_autonomous_disabled(0.3)
    sim.autonomous(0.1)
    # the route reset odometry, and the snapshot showed it one loop later.
    assert drive.resets and distance(drive.resets[0], START) < 1e-9
    assert distance(drive.get_pose(), START) < 0.1, drive.get_pose()
    sim.run_until(robot.auto_done, 20.0, "the auto finishing")
    assert distance(drive.get_pose(), END) < 0.06
    assert robot.loop_errors == []


class RaisingHook(Robot):
    def build_autos(self) -> None:
        super().build_autos()

        def broken() -> None:
            raise RuntimeError("sensor unplugged")

        route = (Composer.start_at(START).origin_alliance(Alliance.BLUE).reset_odometry(True)
                 .to(8.0, 2.5).run(0.3, broken).to(9.0, 4.0))
        self.match = Setlist.named("Raising").drive(route)


def test_a_hook_that_raises_is_reported_and_the_robot_keeps_running(sim_factory, capfd):
    sim = sim_factory(RaisingHook, station="Blue1").start()
    robot = sim.robot
    sim.select_autonomous_disabled(0.3)
    sim.autonomous(4.0)
    # the auto ended inside the scheduler's loop and said why, once.
    assert robot.loop_errors == []
    printed = capfd.readouterr().err
    assert printed.count('[Tempo] the auto "Raising" ended: its hook \'runOnce\' threw'
                         ' RuntimeError: sensor unplugged.') == 1, printed
    # the robot program is alive; the auto ended and the drivetrain is back on
    # its default command.
    sim.teleop(0.5)
    assert robot.auto_done()


def test_a_progress_hook_waits_for_its_fraction_after_a_delayed_reset(sim_factory):
    sim = sim_factory(Robot, station="Blue2").start()
    robot = sim.robot
    Drive.instance.vision_period_loops = 0
    Drive.instance.drivetrain.reset_delay_updates = 2
    sim.select_autonomous_disabled(0.3)
    sim.autonomous()
    sim.run_until(robot.auto_done, 20.0, "the auto finishing")
    first_plan = next(path for path in robot.recorder.paths if path)
    spin_up = robot.timeline.first("spin up", "start").pose
    assert distance(first_plan[0], START) < 0.05, first_plan[0]
    # halfway along the 2.24 m first leg from (6.0, 1.5) to (8.0, 2.5).
    assert distance(spin_up, Translation2d(7.0, 2.0)) < 0.3, spin_up


class TwoRoutes(Robot):
    def build_autos(self) -> None:
        super().build_autos()
        first = (Composer.start_at(START).origin_alliance(Alliance.BLUE).reset_odometry(True)
                 .to(8.0, 2.5).arrival(Arrival.STOP))
        second = (Composer.start_at(Pose2d(8.0, 2.5, Rotation2d(math.pi)))
                  .origin_alliance(Alliance.BLUE).to(END))
        self.match = Setlist.named("Two Routes").drive(first).drive(second)


def test_a_delayed_reset_starts_no_connecting_drive_before_the_next_route(sim_factory):
    sim = sim_factory(TwoRoutes, station="Blue2").start()
    robot = sim.robot
    Drive.instance.vision_period_loops = 0
    Drive.instance.drivetrain.reset_delay_updates = 2
    sim.select_autonomous_disabled(0.3)
    sim.autonomous()
    sim.run_until(robot.auto_done, 20.0, "the auto finishing")
    assert robot.recorder.connects == []
    assert "poseReset" not in robot.recorder.warning_codes()
    assert distance(Drive.instance.get_pose(), END) < 0.06


def test_a_reset_the_getter_never_shows_is_reported_and_the_route_drives_on(sim_factory):
    sim = sim_factory(Robot, station="Blue2").start()
    robot = sim.robot
    Drive.instance.vision_period_loops = 0
    Drive.instance.drivetrain.reset_delay_updates = 10**9
    sim.select_autonomous_disabled(0.3)
    sim.autonomous()
    sim.run_until(robot.auto_done, 20.0, "the auto finishing")
    assert robot.recorder.warning_codes().count("poseReset") == 1, robot.recorder.warnings
    assert robot.loop_errors == []
