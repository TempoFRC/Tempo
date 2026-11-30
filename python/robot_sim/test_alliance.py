"""the alliance a robot reads from the Driver Station decides where a route
runs.

RobotPy reports the station through ``DriverStation.getAlliance()`` on 2026
and ``MatchState`` on 2027, an optional alliance that is red or blue.
A blue-authored route runs as written on Blue1-3 and rotated about the field
center on Red1-3; with no alliance (no Driver Station, or the Unknown
station) every route runs as blue. The alliance is read as the route is
pre-planned and again as it starts, and a route keeps the alliance it
started with.
"""

from __future__ import annotations

import math

import pytest

from _year import Pose2d, Rotation2d, Translation2d, rotation_deg
from harness import distance, heading_error
from swerve import SwerveRobot

from tempo import Alliance, Arrival, Composer, Setlist

FIELD_LENGTH_M = 16.541
FIELD_WIDTH_M = 8.0693

START = Pose2d(2.0, 1.0, Rotation2d(0.0))
VIA = Translation2d(3.0, 2.4)
END = Pose2d(6.5, 2.4, rotation_deg(90.0))


def red(pose: Pose2d) -> Pose2d:
    """``pose`` rotated about the bundled field's center."""
    return Pose2d(FIELD_LENGTH_M - pose.x, FIELD_WIDTH_M - pose.y,
                  pose.rotation() + Rotation2d(math.pi))


def taxi(origin: Alliance = Alliance.BLUE) -> Composer:
    start, end = START, END
    via = VIA
    if origin is Alliance.RED:
        start, end = red(START), red(END)
        via = red(Pose2d(VIA, Rotation2d())).translation()
    return (Composer.start_at(start)
            .origin_alliance(origin)
            .reset_odometry(True)
            .arrival(Arrival.STOP)
            .to(via)
            .to(end))


class TaxiRobot(SwerveRobot):
    origin = Alliance.BLUE

    def build_autos(self) -> None:
        self.taxi = Setlist.named("Taxi").drive(taxi(self.origin))

    def default_auto(self):
        return self.taxi


def run_taxi(sim) -> None:
    robot = sim.robot
    sim.select_autonomous_disabled(0.5)
    sim.autonomous()
    sim.run_until(robot.auto_done, 15.0, "the Taxi auto finishing")


def expected_side(station: str) -> Alliance:
    return Alliance.RED if station.startswith("Red") else Alliance.BLUE


@pytest.mark.parametrize("station", ["Red1", "Red2", "Red3", "Blue1", "Blue2", "Blue3"])
def test_each_station_runs_the_route_on_its_alliance(sim_factory, station):
    sim = sim_factory(TaxiRobot, station=station).start()
    assert Alliance.from_driver_station() is expected_side(station)
    run_taxi(sim)
    robot = sim.robot
    flip = expected_side(station) is Alliance.RED
    start, end = (red(START), red(END)) if flip else (START, END)
    assert robot.drive.resets, "the first route resets odometry to its start"
    assert distance(robot.drive.resets[0], start) < 1e-6
    assert heading_error(robot.drive.resets[0], start) < 1e-6
    final = robot.drive.get_pose()
    assert distance(final, end) < 0.06, f"ended at {final}, expected {end}"
    assert heading_error(final, end) < math.radians(4.0)
    paths = [path for path in robot.recorder.paths if path]
    assert distance(paths[0][0], start) < 0.05
    assert distance(paths[-1][-1], end) < 0.05
    on_red_half = [p.x > FIELD_LENGTH_M / 2 for path in paths for p in path]
    assert all(on_red_half) if flip else not any(on_red_half)


@pytest.mark.parametrize("attached", [True, False], ids=["unknown-station", "no-driver-station"])
def test_no_alliance_runs_as_blue(sim_factory, attached):
    sim = sim_factory(TaxiRobot, station="Unknown", ds_attached=attached).start()
    assert Alliance.from_driver_station() is Alliance.BLUE
    run_taxi(sim)
    assert distance(sim.robot.drive.resets[0], START) < 1e-6
    assert distance(sim.robot.drive.get_pose(), END) < 0.06


class RedAuthoredRobot(TaxiRobot):
    origin = Alliance.RED


@pytest.mark.parametrize("station", ["Red2", "Blue2"])
def test_a_red_authored_route_flips_on_blue(sim_factory, station):
    sim = sim_factory(RedAuthoredRobot, station=station).start()
    run_taxi(sim)
    blue = station.startswith("Blue")
    end = END if blue else red(END)
    assert distance(sim.robot.drive.get_pose(), end) < 0.06


class NeutralRobot(SwerveRobot):
    def build_autos(self) -> None:
        route = (Composer.start_at(START).origin_alliance(Alliance.NEUTRAL)
                 .reset_odometry(True).to(END))
        self.taxi = Setlist.named("Neutral").drive(route)

    def default_auto(self):
        return self.taxi


@pytest.mark.parametrize("station", ["Red1", "Blue3"])
def test_a_neutral_route_never_flips(sim_factory, station):
    sim = sim_factory(NeutralRobot, station=station).start()
    run_taxi(sim)
    assert distance(sim.robot.drive.resets[0], START) < 1e-6
    assert distance(sim.robot.drive.get_pose(), END) < 0.06


@pytest.mark.parametrize("before,after", [("Blue1", "Red3"), ("Red1", "Blue2")])
def test_an_alliance_change_while_disabled_is_honored_at_enable(sim_factory, before, after):
    """pre-planning while disabled reads one alliance; the Driver Station
    then reports the other before the match starts."""
    sim = sim_factory(TaxiRobot, station=before).start()
    robot = sim.robot
    sim.select_autonomous_disabled(0.2)
    sim.settle_disabled(lambda: any(p.ready for p in robot.recorder.pre_plans))
    sim.disabled(0.5)
    sim.station(after)
    sim.disabled(0.1)
    sim.autonomous()
    sim.run_until(robot.auto_done, 15.0, "the Taxi auto finishing")
    flip = expected_side(after) is Alliance.RED
    start, end = (red(START), red(END)) if flip else (START, END)
    assert distance(robot.drive.resets[0], start) < 1e-6
    assert distance(robot.drive.get_pose(), end) < 0.06


def test_a_route_keeps_the_alliance_it_started_with(sim_factory):
    sim = sim_factory(TaxiRobot, station="Red1").start()
    robot = sim.robot
    sim.select_autonomous_disabled(0.5)
    sim.autonomous(0.6)
    sim.station("Blue1")
    sim.run_until(robot.auto_done, 15.0, "the Taxi auto finishing")
    assert distance(robot.drive.get_pose(), red(END)) < 0.06
