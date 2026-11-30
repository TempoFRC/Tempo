"""headings along a route, as the Rotation page describes them: rotation
targets, aims at a fixed and a live point, approach biases, facing the
travel, and Rotation Locks, each on both alliances. The routes run in the
bundled field's neutral zone, which has no obstacles.
"""

from __future__ import annotations

import math

import pytest

from _year import Pose2d, Rotation2d, Translation2d
from harness import distance
from swerve import SwerveRobot
from test_alliance import FIELD_LENGTH_M, red

from tempo import Alliance, Bias, Composer, Setlist
from tempo.angles import deg

START = Pose2d(6.0, 2.0, Rotation2d(0.0))


def is_red(station: str) -> bool:
    return station.startswith("Red")


def field_x(station: str, blue_x: float) -> float:
    return FIELD_LENGTH_M - blue_x if is_red(station) else blue_x


def field_heading(station: str, blue_rad: float) -> float:
    return blue_rad + math.pi if is_red(station) else blue_rad


def angle_error(a: float, b: float) -> float:
    return abs(math.remainder(a - b, math.tau))


def blue_frame(station: str, pose: Pose2d) -> Pose2d:
    """``pose`` in the frame its route was written in."""
    return red(pose) if is_red(station) else pose


class HeadingRobot(SwerveRobot):
    def default_auto(self):
        return self.routine

    def route(self) -> Composer:
        return Composer.start_at(START).origin_alliance(Alliance.BLUE).reset_odometry(True)

    def blue_history(self, station: str) -> list:
        """(t, pose) for every loop, in the blue frame the route is written in."""
        return [(t, blue_frame(station, p)) for t, p in self.drive.history]


def run(sim) -> list:
    sim.select_autonomous_disabled(0.2)
    sim.autonomous()
    begin = len(sim.robot.drive.history)
    sim.run_until(sim.robot.auto_done, 20.0, "the auto finishing")
    return sim.robot.drive.history[begin:]


class RotationTarget(HeadingRobot):
    def build_autos(self) -> None:
        self.routine = Setlist.named("Turn").drive(
            self.route().to(10.0, 2.0, 0.0).rotation_target(0.5, deg(90)))


@pytest.mark.parametrize("station", ["Red1", "Blue1"])
def test_a_rotation_target_is_reached_by_its_fraction(sim_factory, station):
    sim = sim_factory(RotationTarget, station=station).start()
    run(sim)
    history = sim.robot.blue_history(station)
    halfway = next(p for _, p in history if p.x >= 8.0)
    assert angle_error(halfway.rotation().radians(), math.radians(90)) < math.radians(8), halfway
    final = sim.robot.drive.get_pose()
    assert angle_error(final.rotation().radians(), field_heading(station, 0.0)) < math.radians(4)


AIM_POINT = Translation2d(8.0, 6.0)
#: a field point clear of the route on either alliance, far from its own mirror.
LIVE_POINT = Translation2d(7.0, 4.5)


class Aim(HeadingRobot):
    def build_autos(self) -> None:
        self.routine = Setlist.named("Aim").drive(self.route().to(10.0, 2.0).aim_target(AIM_POINT))


class LiveAim(HeadingRobot):
    def build_autos(self) -> None:
        self.routine = Setlist.named("Live aim").drive(
            self.route().to(10.0, 2.0).aim_target(lambda: LIVE_POINT))


def aim_errors(history, target: Translation2d, x_from: float, x_to: float) -> list:
    errors = []
    for _, pose in history:
        if x_from <= pose.x <= x_to:
            bearing = math.atan2(target.y - pose.y, target.x - pose.x)
            errors.append(angle_error(pose.rotation().radians(), bearing))
    return errors


@pytest.mark.parametrize("station", ["Red2", "Blue2"])
def test_a_fixed_aim_point_is_mirrored_with_the_route(sim_factory, station):
    sim = sim_factory(Aim, station=station).start()
    run(sim)
    errors = aim_errors(sim.robot.blue_history(station), AIM_POINT, 7.3, 9.8)
    assert errors and max(errors) < math.radians(6), [round(math.degrees(e), 1) for e in errors]


@pytest.mark.parametrize("station", ["Red2", "Blue2"])
def test_a_live_aim_point_is_never_mirrored(sim_factory, station):
    sim = sim_factory(LiveAim, station=station).start()
    run(sim)
    # the supplier's point is in the field frame on both alliances.
    history = [(t, p) for t, p in sim.robot.drive.history]
    lo, hi = sorted((field_x(station, 7.3), field_x(station, 9.8)))
    errors = aim_errors(history, LIVE_POINT, lo, hi)
    assert errors and max(errors) < math.radians(8), [round(math.degrees(e), 1) for e in errors]


class Biased(HeadingRobot):
    def build_autos(self) -> None:
        self.routine = Setlist.named("Bias").drive(
            self.route().to(8.0, 4.0, Bias.toward(deg(90), 1.0)).to(10.0, 4.5))


@pytest.mark.parametrize("station", ["Red3", "Blue3"])
def test_a_bias_sets_the_direction_through_its_waypoint(sim_factory, station):
    sim = sim_factory(Biased, station=station).start()
    run(sim)
    paths = [[blue_frame(station, p) for p in path] for path in sim.robot.recorder.paths if path]
    waypoint = Translation2d(8.0, 4.0)
    into, out_of = paths[0], paths[1]
    assert distance(into[-1], waypoint) < 0.01 and distance(out_of[0], waypoint) < 0.01
    # the planned curve's direction through the waypoint, from samples either side of it.
    before, after = into[-3], out_of[2]
    travel = math.atan2(after.y - before.y, after.x - before.x)
    assert angle_error(travel, math.radians(90)) < math.radians(15), math.degrees(travel)
    assert distance(sim.robot.drive.get_pose(), blue_frame(station, Pose2d(10.0, 4.5, 0.0))) \
        < 0.06


class FacingTravel(HeadingRobot):
    def build_autos(self) -> None:
        self.routine = Setlist.named("Nose first").drive(
            self.route().to(9.0, 5.0).facing_travel().to(10.0, 5.0, 0.0))


@pytest.mark.parametrize("station", ["Red1", "Blue1"])
def test_facing_travel_points_the_nose_along_the_path(sim_factory, station):
    sim = sim_factory(FacingTravel, station=station).start()
    run(sim)
    history = sim.robot.blue_history(station)
    leg = [p for _, p in history if 7.0 <= p.x <= 8.3 and p.y < 4.5]
    assert len(leg) > 5
    for before, after in zip(leg, leg[2:]):
        travel = math.atan2(after.y - before.y, after.x - before.x)
        assert angle_error(before.rotation().radians(), travel) < math.radians(10), before


class Locked(HeadingRobot):
    def build_autos(self) -> None:
        self.routine = Setlist.named("Locked").drive(
            self.route().to(8.0, 2.0).rotation_lock(0.3)
            .to(10.0, 2.0, deg(90)).rotation_key(0.5))


@pytest.mark.parametrize("station", ["Red3", "Blue3"])
def test_a_rotation_lock_holds_the_heading_until_its_key(sim_factory, station):
    sim = sim_factory(Locked, station=station).start()
    run(sim)
    history = sim.robot.blue_history(station)
    locked = [p.rotation().radians() for _, p in history if 6.7 <= p.x <= 8.9]
    assert locked and max(angle_error(h, locked[0]) for h in locked) < math.radians(2)
    final = sim.robot.drive.get_pose()
    assert angle_error(final.rotation().radians(), field_heading(station, math.pi / 2)) \
        < math.radians(4)


class SpreadTurnAfterReplan(HeadingRobot):
    """the first leg has no heading of its own, so the turn to the second
    waypoint's 90 deg is spread over it; the leg routes around the hub and
    the bump, and the drivetrain's lag makes it replan on the way."""

    def build_autos(self) -> None:
        route = (Composer.start_at(Pose2d(3.0, 2.0, Rotation2d(0.0)))
                 .origin_alliance(Alliance.BLUE).reset_odometry(True)
                 .to(6.5, 7.0).to(10.0, 7.0, deg(90)))
        self.routine = Setlist.named("Spread turn").drive(route)


def test_a_replanned_leg_still_reaches_its_spread_turn_heading(sim_factory):
    sim = sim_factory(SpreadTurnAfterReplan, station="Blue1").start()
    sim.select_autonomous_disabled(0.2)
    sim.autonomous()
    sim.run_until(sim.robot.auto_done, 15.0, "the auto finishing")
    final = sim.robot.drive.get_pose()
    assert distance(final, Pose2d(10.0, 7.0, Rotation2d())) < 0.06
