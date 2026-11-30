"""a differential-drive robot configured as Tempo's differential-drive page
shows: two Kraken X60s per side at 8.45:1, 6 in wheels, a 0.6 m track.

``TankDrive`` converts Tempo's chassis speeds to wheel speeds with
``DifferentialDriveKinematics``, as the page's ``run_velocity`` does, and
integrates the wheels; a sideways component cannot move it.
"""

from __future__ import annotations

import math

import _year
from _year import (ChassisSpeeds, DifferentialDriveKinematics, Pose2d, Twist2d, UserSubsystem,
                   call, cmd, now, with_name)

from tempo import Tempo
from tempo.config import BumperConfigs, TankConfigs, TankSideConfigs, TempoConfig

from swerve import SwerveRobot

LOOP_S = 0.02
TRACK_M = 0.6


class TankDrive(UserSubsystem):
    def __init__(self) -> None:
        super().__init__()
        call(self, "setName", "TankDrive")
        self._pose = Pose2d()
        self._kinematics = DifferentialDriveKinematics(TRACK_M)
        self._left = 0.0
        self._right = 0.0
        self.resets: list = []
        self.history: list = []
        self.commanded: list = []
        side = (TankSideConfigs().motor(_year.kraken_x60_foc(1)).motor_count(2).ratio(8.45)
                .wheel_radius(0.0762).stator_current_limit(60.0))
        config = (TempoConfig()
                  .with_tank(TankConfigs().left(side).right(side).top_speed(5.2)
                             .track_width(TRACK_M))
                  .with_mass(54.0)
                  .with_frame(0.71, 0.71)
                  .with_bumpers(BumperConfigs().thickness(0.089)))
        Tempo.configure(
            self.get_pose, self.reset_pose, self.get_robot_relative_speeds,
            self.run_velocity, config, self)

    def get_pose(self) -> Pose2d:
        return self._pose

    def reset_pose(self, pose: Pose2d) -> None:
        self.resets.append(pose)
        self.history = []
        self._pose = pose

    def run_velocity(self, speeds: ChassisSpeeds) -> None:
        self.commanded.append((now(), speeds))
        wheels = _year.wheel_speeds(self._kinematics, speeds)
        self._left, self._right = wheels.left, wheels.right

    def get_robot_relative_speeds(self) -> ChassisSpeeds:
        return ChassisSpeeds(
            0.5 * (self._left + self._right), 0.0, (self._right - self._left) / TRACK_M)

    def periodic(self) -> None:
        forward = 0.5 * (self._left + self._right)
        omega = (self._right - self._left) / TRACK_M
        self._pose = _year.integrate(self._pose, Twist2d(forward * LOOP_S, 0.0, omega * LOOP_S))
        self.history.append((now(), self._pose))

    def stop(self) -> None:
        self.run_velocity(ChassisSpeeds())


class TankRobot(SwerveRobot):
    def robotInit(self) -> None:
        from recorder import Recorder
        from tempo import TempoAutos
        self.auto = None
        self.drive = TankDrive()
        self.recorder = Recorder()
        self.recorder.apply()
        self.teleop_loops = 0
        self.build_autos()
        self.autos = TempoAutos.chooser(self.default_auto())
        _year.publish_chooser("Auto", self.autos)
        call(self.drive, "setDefaultCommand", with_name(cmd("run")(self.drive.stop, self.drive),
                                                        "Idle"))


def heading_of_travel(before: Pose2d, after: Pose2d) -> float:
    return math.atan2(after.y - before.y, after.x - before.x)
