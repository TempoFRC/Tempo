"""hooks on a route, as the hooks and conditions pages describe them, run
by the robot's own scheduler: blocking hooks hold the robot at the waypoint,
``run`` fractions start along the path, windows end at arrival,
``wait_until`` times out, ``finally_do`` runs once, and conditions start
commands on match time, zones, distance and sensors.
"""

from __future__ import annotations

import math

import pytest

from _year import Pose2d, Rotation2d, call, cmd, now
from harness import distance
from mechanisms import Mechanism, Timeline
from swerve import SwerveRobot
from test_alliance import red

from tempo import Alliance, Arrival, Composer, Condition, Setlist

START = Pose2d(2.0, 0.65, Rotation2d(0.0))
P1 = Pose2d(5.0, 0.65, Rotation2d(0.0))
P2 = Pose2d(7.5, 0.65, Rotation2d(0.0))
NEUTRAL_ZONE_MIN_X = 5.2291


def on(station: str, pose: Pose2d) -> Pose2d:
    return red(pose) if station.startswith("Red") else pose


class HookRobot(SwerveRobot):
    def robotInit(self) -> None:
        self.timeline = Timeline(lambda: self.drive.get_pose())
        self.arm = Mechanism("Arm", self.timeline)
        self.intake = Mechanism("Intake", self.timeline)
        self.auto_started_at = None
        super().robotInit()

    def autonomousInit(self) -> None:
        self.auto_started_at = now()
        super().autonomousInit()

    def default_auto(self):
        return self.routine

    def route(self) -> Composer:
        return (Composer.start_at(START).origin_alliance(Alliance.BLUE)
                .reset_odometry(True))


def run(sim, timeout_s: float = 20.0) -> None:
    sim.select_autonomous_disabled(0.2)
    sim.autonomous()
    sim.run_until(sim.robot.auto_done, timeout_s, "the auto finishing")


class BlockingHooks(HookRobot):
    def build_autos(self) -> None:
        arm, intake = self.arm, self.intake
        route = (self.route()
                 .to(P1)
                 .run(0.5, arm.timed("raise", 0.3))
                 .run_after(arm.timed("score", 0.5))
                 .to(P2)
                 .run_before(intake.timed("deploy", 0.2))
                 .run(0, 1, intake.until_interrupted("intake"))
                 .wait_until(intake.has_piece, 1.0)
                 .finally_do(arm.action("finally")))
        self.routine = Setlist.named("Blocking").drive(route)


@pytest.mark.parametrize("station", ["Red1", "Blue1"])
def test_blocking_hooks_hold_the_robot_and_run_in_order(sim_factory, station):
    sim = sim_factory(BlockingHooks, station=station).start()
    run(sim)
    timeline = sim.robot.timeline
    assert timeline.labels() == [
        "raise:start", "raise:end", "score:start", "score:end", "deploy:start",
        "deploy:end", "intake:start", "intake:interrupted", "finally:action"], timeline.labels()

    raise_start = timeline.first("raise", "start")
    halfway = on(station, Pose2d(3.5, 0.65, Rotation2d()))
    assert distance(raise_start.pose, halfway) < 0.25, raise_start

    score_start, score_end = timeline.first("score", "start"), timeline.first("score", "end")
    assert distance(score_start.pose, on(station, P1)) < 0.1
    # from the loop after the one the hook started on, to the one it ended on.
    held = sim.robot.drive.commanded_between(score_start.t + 0.01, score_end.t)
    assert held and all(abs(s.vx) + abs(s.vy) + abs(s.omega) == 0.0 for s in held), \
        "Tempo sends zero drive output while a blocking hook runs"
    deploy_start = timeline.first("deploy", "start")
    # the next leg begins on the loop after its predecessor ends, and its runBefore with it.
    assert deploy_start.t - score_end.t <= 0.041
    assert distance(deploy_start.pose, on(station, P1)) < 0.1

    intake_start = timeline.first("intake", "start")
    intake_end = timeline.first("intake", "interrupted")
    assert intake_start.t >= timeline.first("deploy", "end").t
    assert distance(intake_end.pose, on(station, P2)) < 0.1, "the window ends at arrival"

    finally_ = timeline.first("finally", "action")
    assert finally_.t - intake_end.t >= 1.0 - 0.021, "wait_until held for its timeout"
    assert finally_.t - intake_end.t <= 1.0 + 0.1
    assert distance(finally_.pose, on(station, P2)) < 0.1


class Conditions(HookRobot):
    def build_autos(self) -> None:
        arm, intake = self.arm, self.intake
        route = (self.route()
                 .arrival(Arrival.STOP)
                 .to(P2)
                 .run(Condition.match_time(1.0), arm.action("matchTime"))
                 .run(Condition.entered("neutralZone"), arm.action("entered"))
                 .run(Condition.remaining(1.0), arm.action("remaining"))
                 .run(Condition.progress(0.25), arm.action("progress"))
                 .run_while(Condition.inside("neutralZone") & Condition.when(intake.has_piece),
                            lambda: arm.set_goal("SCORE"), lambda: arm.set_goal("STOW"))
                 .run_while(Condition.near(P2, 1.0), intake.until_interrupted("near")))
        self.routine = Setlist.named("Conditions").drive(route)


@pytest.mark.parametrize("station", ["Red2", "Blue2"])
def test_conditions_fire_on_time_zone_distance_and_sensors(sim_factory, station):
    sim = sim_factory(Conditions, station=station).start()
    robot = sim.robot
    sim.select_autonomous_disabled(0.2)
    sim.autonomous()
    # a sensor reports a piece once the robot is well inside the neutral zone.
    deep = on(station, Pose2d(6.4, 0.65, Rotation2d()))
    sim.run_until(lambda: distance(robot.drive.get_pose(), deep) < 0.2, 10.0, "reaching x = 6.4")
    robot.intake.piece = True
    sim.run_until(robot.auto_done, 15.0, "the auto finishing")
    timeline = robot.timeline

    match_time = timeline.first("matchTime", "action")
    assert abs(match_time.t - robot.auto_started_at - 1.0) <= 0.041, \
        "matchTime counts from the auto's start"

    entered = timeline.first("entered", "action").pose
    zone_edge = NEUTRAL_ZONE_MIN_X if station.startswith("Blue") else 16.541 - NEUTRAL_ZONE_MIN_X
    assert abs(entered.x - zone_edge) < 0.15, entered

    remaining = timeline.first("remaining", "action").pose
    assert abs(distance(remaining, on(station, P2)) - 1.0) < 0.15, remaining
    progress = timeline.first("progress", "action").pose
    assert abs(distance(progress, on(station, START)) - 0.25 * 5.5) < 0.2, progress

    goals = [e.label for e in timeline.entries if e.label.startswith("Arm.goal")]
    assert goals == ["Arm.goal=SCORE", "Arm.goal=STOW"], goals
    assert distance(timeline.first("Arm.goal=SCORE", "action").pose, deep) < 0.3

    near_start = timeline.first("near", "start")
    assert abs(distance(near_start.pose, on(station, P2)) - 1.0) < 0.1
    assert timeline.first("near", "interrupted").t >= near_start.t


class Joins(HookRobot):
    """three routes in one Setlist: the second starts where the first ends;
    a drivetrain command between the second and third moves the robot."""

    def build_autos(self) -> None:
        first = (self.route().arrival(Arrival.STOP).to(4.0, 0.65, 0.0))
        second = (Composer.start_at(Pose2d(4.0, 0.65, Rotation2d())).origin_alliance(Alliance.BLUE)
                  .arrival(Arrival.STOP).to(6.0, 0.65, 0.0).arrive_within(0.3, math.radians(10)))
        # starts 0.2 m from where the second ends: within its 0.3 m arrival tolerance.
        third = (Composer.start_at(Pose2d(6.2, 0.65, Rotation2d())).origin_alliance(Alliance.BLUE)
                 .arrival(Arrival.STOP).to(7.0, 0.65, 0.0))
        # starts where the third ends, but a drivetrain command moves the robot first.
        fourth = (Composer.start_at(Pose2d(7.0, 0.65, Rotation2d())).origin_alliance(Alliance.BLUE)
                  .arrival(Arrival.STOP).to(8.0, 0.65, 0.0))
        drive = self.drive
        sidestep = call(cmd("run")(lambda: drive.drive_field_relative(0.0, 0.5, 0.0), drive),
                        "withTimeout", 1.0)
        self.routine = (Setlist.named("Joins").drive(first).drive(second).drive(third)
                        .then(sidestep).drive(fourth))


@pytest.mark.parametrize("station", ["Red3", "Blue3"])
def test_connecting_drives_follow_the_route_join_rules(sim_factory, station):
    sim = sim_factory(Joins, station=station).start()
    robot = sim.robot
    run(sim, timeout_s=30.0)
    connects = robot.recorder.connects
    # only the route after the drivetrain command connects.
    assert [c.step for c in connects] == [3], connects
    assert distance(connects[0].to_pose, on(station, Pose2d(7.0, 0.65, Rotation2d()))) < 1e-6
    assert distance(connects[0].from_pose, on(station, Pose2d(7.0, 0.65, Rotation2d()))) > 0.3
    assert distance(robot.drive.get_pose(), on(station, Pose2d(8.0, 0.65, Rotation2d()))) < 0.06
