"""a command-based swerve robot as a team writes one from Tempo's docs.

``SwerveDrive`` is a kinematic drivetrain: ``run_velocity`` stores a
robot-relative ``ChassisSpeeds``, and each loop the delivered speeds follow
the command through a first-order lag and an acceleration limit before the
pose integrates the twist. Odometry reads the true pose. The robot wires Tempo
through ``Tempo.configure`` and publishes ``TempoAutos.chooser()``; tests subclass
``SwerveRobot`` and override :meth:`SwerveRobot.build_autos`.
"""

from __future__ import annotations

import math
from typing import Optional

import wpilib

import _year
from _year import (ChassisSpeeds, Pose2d, TimedRobot, Twist2d, UserSubsystem, call, cmd,
                   current_command, name_of, now, with_name)

from tempo import BumperConfigs, SwerveModules, Tempo, TempoAutos, TempoConfig

from recorder import Recorder

LOOP_S = 0.02
HALF_TRACK_M = 0.3


def swerve_config() -> TempoConfig:
    return (TempoConfig()
            .with_module(SwerveModules.SDS.MK4i(SwerveModules.SdsMk4iGear.L2,
                                                _year.kraken_x60_foc(1), 60.0))
            .with_mass(55.0)
            .with_module_offsets((HALF_TRACK_M, HALF_TRACK_M), (HALF_TRACK_M, -HALF_TRACK_M),
                                 (-HALF_TRACK_M, HALF_TRACK_M), (-HALF_TRACK_M, -HALF_TRACK_M)))


def robot_config() -> TempoConfig:
    return swerve_config().with_frame(0.71, 0.71).with_bumpers(BumperConfigs().thickness(0.09))


class SwerveDrive(UserSubsystem):
    """kinematic swerve with motor lag; Tempo drives it through four hooks."""

    def __init__(self, *, lag_s: float = 0.04, accel_mps2: float = 9.0,
                 configure: bool = True) -> None:
        super().__init__()
        call(self, "setName", "SwerveDrive")
        self._pose = Pose2d()
        self._commanded = ChassisSpeeds()
        self._delivered = ChassisSpeeds()
        self._lag_s = lag_s
        self._accel_mps2 = accel_mps2
        self.resets: list = []
        #: the pose after each loop since the latest odometry reset, as
        #: (robot clock, Pose2d).
        self.history: list = []
        #: every command, as (robot clock, robot-relative ChassisSpeeds).
        self.commanded: list = []
        self.commands_this_loop = 0
        self.field = wpilib.Field2d()
        if configure:
            self.configure_tempo()

    def configure_tempo(self) -> None:
        Tempo.configure(
            self.get_pose, self.reset_pose, self.get_robot_relative_speeds,
            self.run_velocity, robot_config(), self)

    # the hooks Tempo drives through

    def get_pose(self) -> Pose2d:
        return self._pose

    def reset_pose(self, pose: Pose2d) -> None:
        self.resets.append(pose)
        self.history = []
        self._pose = pose

    def run_velocity(self, speeds: ChassisSpeeds) -> None:
        for value in (speeds.vx, speeds.vy, speeds.omega):
            if not math.isfinite(value):
                raise AssertionError(f"Tempo commanded non-finite speeds {speeds}")
        self._commanded = speeds
        self.commanded.append((now(), speeds))
        self.commands_this_loop += 1

    def commanded_between(self, start_s: float, end_s: float) -> list:
        return [speeds for t, speeds in self.commanded if start_s <= t <= end_s]

    def robot_relative_speeds(self) -> ChassisSpeeds:
        return self._delivered

    get_robot_relative_speeds = robot_relative_speeds

    # the plant

    def periodic(self) -> None:
        alpha = 1.0 if self._lag_s <= 0 else min(1.0, LOOP_S / self._lag_s)
        target = self._commanded
        was = self._delivered
        vx = was.vx + alpha * (target.vx - was.vx)
        vy = was.vy + alpha * (target.vy - was.vy)
        omega = was.omega + alpha * (target.omega - was.omega)
        dvx, dvy = vx - was.vx, vy - was.vy
        step = math.hypot(dvx, dvy)
        limit = self._accel_mps2 * LOOP_S
        if step > limit:
            vx = was.vx + dvx * limit / step
            vy = was.vy + dvy * limit / step
        self._delivered = ChassisSpeeds(vx, vy, omega)
        self._pose = _year.integrate(self._pose,
                                     Twist2d(vx * LOOP_S, vy * LOOP_S, omega * LOOP_S))
        self.history.append((now(), self._pose))
        call(self.field, "setRobotPose", self._pose)
        _year.log_field("Field", self.field)
        self.commands_this_loop = 0

    # teleop

    def drive_field_relative(self, vx: float, vy: float, omega: float) -> None:
        self.run_velocity(_year.from_field_relative(vx, vy, omega, self._pose.rotation()))

    def stop(self) -> None:
        self.run_velocity(ChassisSpeeds())


class SwerveRobot(TimedRobot):
    """a robot program with a chooser of Tempo autos, scheduled in
    autonomousInit and cancelled in teleopInit."""

    #: logged items, kept per robot.
    recorder: Recorder

    def robotInit(self) -> None:
        self.auto = None
        self.drive = SwerveDrive()
        self.recorder = Recorder()
        self.recorder.apply()
        self.teleop_loops = 0
        self.build_autos()
        self.autos = TempoAutos.chooser(self.default_auto())
        _year.publish_chooser("Auto", self.autos)
        call(self.drive, "setDefaultCommand", with_name(cmd("run")(self.drive.stop, self.drive),
                                                        "Idle"))

    def build_autos(self) -> None:
        """author the routes and Setlists; tests override this."""

    def default_auto(self) -> Optional[object]:
        return None

    def robotPeriodic(self) -> None:
        _year.scheduler().run()

    def autonomousInit(self) -> None:
        self.auto = call(self.autos, "getSelected")
        if self.auto is not None:
            self.auto.schedule()

    def teleopInit(self) -> None:
        if self.auto is not None:
            self.auto.cancel()

    def teleopPeriodic(self) -> None:
        self.teleop_loops += 1

    def drive_command_name(self) -> str:
        command = current_command(self.drive)
        return "" if command is None else name_of(command)

    def auto_done(self) -> bool:
        """whether the drivetrain is back on its default command."""
        return self.drive_command_name() == "Idle"


def select(robot: SwerveRobot, name: str) -> None:
    """pick ``name`` on the robot's published auto chooser, as a dashboard does."""
    _year.select(robot.autos, "Auto", name)
