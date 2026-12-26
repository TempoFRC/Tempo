"""a differential drive runs the same autos: it faces along its path, gets
no sideways speed, flips on red, and refuses rotation features that a tank
cannot follow as the route freezes."""

from __future__ import annotations

import math

import pytest

from field import facing, on, point, pose, xy
from harness import distance
from tank import TankRobot

from tempo import Alliance, Arrival, Bias, Composer, Setlist

START = pose(6.0, 2.0)
END = pose(10.0, 5.0, 90.0)


class TankAuto(TankRobot):
    def build_autos(self) -> None:
        route = (Composer.start_at(START).origin_alliance(Alliance.BLUE).reset_odometry(True)
                 .to(point(8.5, 2.5))
                 .to(*xy(10.0, 5.0), Bias.toward(facing(90), 1.0)).arrival(Arrival.STOP))
        self.routine = Setlist.named("Tank").drive(route)

    def default_auto(self):
        return self.routine


@pytest.mark.parametrize("station", ["Red1", "Blue1"])
def test_a_tank_drives_its_route_facing_along_the_path(sim_factory, station):
    sim = sim_factory(TankAuto, station=station).start()
    sim.select_autonomous_disabled(0.2)
    sim.autonomous()
    sim.run_until(sim.robot.auto_done, 20.0, "the tank auto finishing")
    drive = sim.robot.drive
    assert all(speeds.vy == 0.0 for _, speeds in drive.commanded), "a tank gets vy = 0"
    final = drive.get_pose()
    end = on(station, END)
    assert distance(final, end) < 0.08, final
    # the approach bias is the arrival heading on a tank.
    assert abs(math.remainder(final.rotation().radians() - end.rotation().radians(),
                              math.tau)) < math.radians(8)


def frozen_error(build) -> str:
    """the error authoring and freezing ``build()`` raises."""
    with pytest.raises((ValueError, RuntimeError)) as raised:
        Setlist().drive(build()).command()
    return str(raised.value)


class RefusedRotation(TankRobot):
    def build_autos(self) -> None:
        self.refusals = {
            "rotation_target": frozen_error(lambda:
                Composer.start_at(START).to(point(8.0, 2.0)).rotation_target(0.5, facing(90))
                .to(point(9.0, 2.0))),
            "aim_target": frozen_error(lambda:
                Composer.start_at(START).to(point(8.0, 2.0)).aim_target(xy(9.0, 6.0)).to(point(9.0, 2.0))),
            "through_heading": frozen_error(lambda:
                Composer.start_at(START).to(pose(8.0, 2.0, 45.0)).to(point(9.0, 3.0))),
        }


def test_rotation_features_a_tank_cannot_follow_fail_the_freeze(sim_factory):
    sim = sim_factory(RefusedRotation, station="Blue1").start()
    for name, message in sim.robot.refusals.items():
        assert message.startswith("[Tempo] leg "), (name, message)
