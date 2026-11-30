"""a robot laid out the way many Python teams lay one out, around a
vendor-style swerve drivetrain.

- Subsystems are module-level singletons built when their module is
  imported, so the drive calls ``Tempo.configure`` before the robot object
  exists.
- The robot class extends a ``RobotContainer(TimedRobot)`` that takes a loop
  period in ``__init__``, runs the command scheduler from ``robotPeriodic``
  inside a ``try`` that reports what a loop raises with ``reportError``
  instead of crashing, and publishes ``TempoAutos.chooser()``.
- The drivetrain behaves like a vendor swerve library: the pose comes from a
  state snapshot read once per loop in ``periodic``, a pose reset is applied
  by the odometry on a later update (by default the next, so the snapshot
  shows it a loop later), the drive takes a robot-relative speeds request object, and vision
  measurements pull the estimate toward the true pose, so the pose the robot
  reports jumps while a route runs.
"""

from __future__ import annotations

import math
import traceback
from dataclasses import dataclass, field
from typing import List, Optional

import commands2

import _year
from _year import (ChassisSpeeds, Pose2d, Rotation2d, TimedRobot, Transform2d, Twist2d,
                   UserSubsystem, call, cmd, current_command, name_of, with_name)

from tempo import Tempo, TempoAutos

from swerve import robot_config

LOOP_S = 0.02


@dataclass
class ApplyRobotSpeeds:
    """a robot-relative speeds request, as a vendor library takes one."""
    speeds: ChassisSpeeds = field(default_factory=ChassisSpeeds)

    def with_speeds(self, speeds: ChassisSpeeds) -> "ApplyRobotSpeeds":
        self.speeds = speeds
        return self


@dataclass
class DriveState:
    pose: Pose2d
    speeds: ChassisSpeeds


class VendorSwerve:
    """the vendor drivetrain: true pose, an odometry estimate that drifts a
    little each loop, and a pending reset applied on the next update."""

    def __init__(self) -> None:
        self.true_pose = Pose2d()
        self._estimate = Pose2d()
        self._speeds = ChassisSpeeds()
        self._control = ApplyRobotSpeeds()
        self._pending_reset: Optional[Pose2d] = None
        #: odometry updates before a reset shows in the state.
        self.reset_delay_updates = 1
        self._reset_countdown = 0
        self.drift_per_loop = Transform2d(0.0015, -0.001, Rotation2d(0.0))

    def set_control(self, request: ApplyRobotSpeeds) -> None:
        self._control = request

    def reset_pose(self, pose: Pose2d) -> None:
        self._pending_reset = pose
        self._reset_countdown = self.reset_delay_updates

    def add_vision_measurement(self, pose: Pose2d, weight: float) -> None:
        """pull the estimate ``weight`` of the way to a measured pose."""
        e = self._estimate
        x = e.x + weight * (pose.x - e.x)
        y = e.y + weight * (pose.y - e.y)
        self._estimate = Pose2d(x, y, e.rotation())

    def update(self) -> DriveState:
        if self._pending_reset is not None:
            self._reset_countdown -= 1
        if self._pending_reset is not None and self._reset_countdown <= 0:
            self.true_pose = self._pending_reset
            self._estimate = self._pending_reset
            self._pending_reset = None
        s = self._control.speeds
        self._speeds = ChassisSpeeds(s.vx, s.vy, s.omega)
        twist = Twist2d(s.vx * LOOP_S, s.vy * LOOP_S, s.omega * LOOP_S)
        self.true_pose = _year.integrate(self.true_pose, twist)
        moving = math.hypot(s.vx, s.vy) > 0.05
        self._estimate = _year.integrate(self._estimate, twist)
        if moving:
            self._estimate = self._estimate + self.drift_per_loop
        return DriveState(self._estimate, self._speeds)


class Drive(UserSubsystem):
    instance: "Drive"

    def __init__(self) -> None:
        super().__init__()
        call(self, "setName", "Drive")
        self.drivetrain = VendorSwerve()
        self.state = DriveState(Pose2d(), ChassisSpeeds())
        self._request = ApplyRobotSpeeds()
        self.vision_period_loops = 25
        self._loops = 0
        self.vision_jumps: List[float] = []
        self.resets: List[Pose2d] = []
        Tempo.configure(
            self.get_pose, self.reset_pose, lambda: self.state.speeds,
            self.run_robot_speeds,
            robot_config(), self)

    def get_pose(self) -> Pose2d:
        return self.state.pose

    def reset_pose(self, pose: Pose2d) -> None:
        self.resets.append(pose)
        self.drivetrain.reset_pose(pose)

    def run_robot_speeds(self, speeds: ChassisSpeeds) -> None:
        self.drivetrain.set_control(self._request.with_speeds(speeds))

    def periodic(self) -> None:
        self.state = self.drivetrain.update()
        self._loops += 1
        if self.vision_period_loops and self._loops % self.vision_period_loops == 0:
            before = self.drivetrain._estimate
            self.drivetrain.add_vision_measurement(self.drivetrain.true_pose, 0.8)
            after = self.drivetrain._estimate
            self.vision_jumps.append(math.hypot(after.x - before.x, after.y - before.y))

    def stop_command(self) -> commands2.Command:
        return with_name(cmd("run")(lambda: self.run_robot_speeds(ChassisSpeeds()), self),
                         "Brake")


Drive.instance = Drive()


class RobotContainer(TimedRobot):
    def __init__(self, period: float = LOOP_S) -> None:
        super().__init__(period)

    def robotInit(self) -> None:
        self.autonomous_command: Optional[commands2.Command] = None
        self.loop_errors: List[str] = []
        call(Drive.instance, "setDefaultCommand", Drive.instance.stop_command())
        self.build_autos()
        self.autos = TempoAutos.chooser(self.default_auto())
        _year.publish_chooser("Auto", self.autos)

    def build_autos(self) -> None:
        """the season's autos; tests override this."""

    def default_auto(self):
        return None

    def robotPeriodic(self) -> None:
        try:
            _year.scheduler().run()
        except Exception as exception:  # noqa: BLE001 - a loop error must not stop the robot
            self.loop_errors.append(repr(exception))
            _year.report_error(f"Robot loop error: {exception!r}\n{traceback.format_exc()}")

    def autonomousInit(self) -> None:
        self.autonomous_command = call(self.autos, "getSelected")
        if self.autonomous_command is not None:
            self.autonomous_command.schedule()

    def teleopInit(self) -> None:
        if self.autonomous_command is not None:
            self.autonomous_command.cancel()
            self.autonomous_command = None

    # the harness's view of the robot

    @property
    def drive(self) -> Drive:
        return Drive.instance

    def auto_done(self) -> bool:
        command = current_command(Drive.instance)
        return command is not None and name_of(command) == "Brake"
