"""the RobotPy names the robot programs, the harness and the tests use, under
whichever RobotPy is installed.

The simulation runs on RobotPy 2026.2.2, 2027.0.0a6.post1, 2027.0.0a7, 2027.0.0a8
and 2027.1.0b1 (a8 has a7's names, and b1 all but its robot hooks, so "a7" below
covers both):

- wpimath is split into submodules on 2026 and flat on 2027, where
  ``ChassisSpeeds`` is ``ChassisVelocities``, ``Pose2d.exp(twist)`` is
  ``pose + twist.exp()`` and a field-relative request converts with
  ``toRobotRelative``.
- wpilib, commands2, ``DriverStationSim`` and the simulated clock are
  camelCase on 2026 and a6.post1 and snake_case on a7.
- ``TimedRobot`` has ``robotInit`` on 2026 only; on 2027 a robot sets itself
  up in ``__init__``. 2027 sets the robot mode with ``setRobotMode`` instead
  of ``setAutonomous`` and has no test mode.
- b1 ends the ``TimedRobot`` hooks that open and close a mode in ``_start`` and
  ``_end``, where every earlier RobotPy has ``Init`` and ``Exit``.
- the alliance stations are ``kRed1`` on 2026 and ``RED_1`` on 2027.
- a7 ships no ``SmartDashboard``: Tempo's chooser is a ``tunables.Selectable``
  published with ``tunables.publish``, and telemetry goes through
  ``telemetry.log``.
- a6.post1 names the Xbox controller ``NiDsXboxController``.

Each name resolves here once, without Tempo's own resolution in
``tempo._wpi_compat``, so a test checks Tempo against RobotPy rather than
against itself.

The robot classes stand for team code written for the installed year.
:class:`TimedRobot` gives each lifecycle hook a robot class defines the name
that year's ``TimedRobot`` calls, and on 2027 runs the robot's ``robotInit``
at the end of construction. :class:`UserCommand` and :class:`UserSubsystem`
keep each method a class overrides under the one spelling the installed
commands2 calls, so a Tempo read under the wrong spelling fails a test.
"""

from __future__ import annotations

import importlib
import math
from typing import Any

import commands2
import commands2.button
import hal
import ntcore
import wpilib
import wpilib.simulation
import wpimath

#: whether RobotPy spells its methods in snake_case (2027.0.0a7).
SNAKE = hasattr(wpilib.TimedRobot, "robot_periodic")
#: whether wpimath is flat (RobotPy 2027).
FLAT_WPIMATH = hasattr(wpimath, "Pose2d")
#: the WPILib year of the installed RobotPy.
YEAR = 2027 if FLAT_WPIMATH else 2026
#: whether ``TimedRobot`` calls ``robotInit`` (RobotPy 2026).
HAS_ROBOT_INIT = hasattr(wpilib.TimedRobot, "robotInit")
#: whether ``TimedRobot`` calls ``autonomous_start`` (RobotPy 2027.1.0b1).
STARTS_AND_ENDS = hasattr(wpilib.TimedRobot, "autonomous_start")


def _wpimath(flat: str, module: str, nested: str) -> Any:
    if FLAT_WPIMATH:
        return getattr(wpimath, flat)
    return getattr(importlib.import_module(module), nested)


Pose2d = _wpimath("Pose2d", "wpimath.geometry", "Pose2d")
Rotation2d = _wpimath("Rotation2d", "wpimath.geometry", "Rotation2d")
Translation2d = _wpimath("Translation2d", "wpimath.geometry", "Translation2d")
Transform2d = _wpimath("Transform2d", "wpimath.geometry", "Transform2d")
Twist2d = _wpimath("Twist2d", "wpimath.geometry", "Twist2d")
ChassisSpeeds = _wpimath("ChassisVelocities", "wpimath.kinematics", "ChassisSpeeds")
DifferentialDriveKinematics = _wpimath(
    "DifferentialDriveKinematics", "wpimath.kinematics", "DifferentialDriveKinematics")
DCMotor = _wpimath("DCMotor", "wpimath.system.plant", "DCMotor")


def native(camel: str) -> str:
    """``camel``, a 2026 RobotPy name, as the installed RobotPy spells it:
    ``isFinished`` -> ``is_finished``, ``setAButton`` -> ``set_a_button`` and
    ``krakenX60FOC`` -> ``kraken_x60_foc`` on a7."""
    if not SNAKE:
        return camel
    out = []
    for i, ch in enumerate(camel):
        starts_word = i and (not camel[i - 1].isupper()
                             or (i + 1 < len(camel) and camel[i + 1].islower()))
        if ch.isupper() and starts_word:
            out.append("_")
        out.append(ch.lower())
    return "".join(out)


def call(owner: Any, camel: str, *args: Any) -> Any:
    """call ``owner``'s method ``camel`` names, under the installed spelling."""
    return getattr(owner, native(camel))(*args)


# wpimath

def rotation_deg(degrees: float) -> Any:
    return Rotation2d(math.radians(degrees))


def integrate(pose: Any, twist: Any) -> Any:
    """``pose`` moved along ``twist``, a robot-relative arc."""
    if hasattr(pose, "exp"):
        return pose.exp(twist)
    return pose + twist.exp()


def from_field_relative(vx: float, vy: float, omega: float, heading: Any) -> Any:
    """the robot-relative chassis speeds of a field-relative request."""
    if hasattr(ChassisSpeeds, "fromFieldRelativeSpeeds"):
        return ChassisSpeeds.fromFieldRelativeSpeeds(vx, vy, omega, heading)
    return call(ChassisSpeeds(vx, vy, omega), "toRobotRelative", heading)


def wheel_speeds(kinematics: Any, speeds: Any) -> Any:
    """``DifferentialDriveKinematics``' wheel speeds for chassis ``speeds``."""
    if hasattr(kinematics, "toWheelSpeeds"):
        return kinematics.toWheelSpeeds(speeds)
    return call(kinematics, "toWheelVelocities", speeds)


def kraken_x60_foc(count: int) -> Any:
    return call(DCMotor, "krakenX60FOC", count)


# wpilib

def now() -> float:
    """the robot clock, seconds."""
    return call(wpilib.Timer, "getTimestamp")


def report_error(message: str) -> None:
    """report ``message`` to the Driver Station without a stack trace."""
    call(wpilib, "reportError", message, False)


def publish_chooser(name: str, chooser: Any) -> None:
    """publish Tempo's auto chooser as a dashboard reads it: on SmartDashboard
    where RobotPy has one, else as a tunable."""
    if hasattr(wpilib, "SmartDashboard"):
        wpilib.SmartDashboard.putData(name, chooser)
    else:
        import tunables
        tunables.publish(name, chooser)


def log_field(name: str, field: Any) -> None:
    """publish a ``Field2d``: on SmartDashboard where RobotPy has one, else
    through telemetry."""
    if hasattr(wpilib, "SmartDashboard"):
        wpilib.SmartDashboard.putData(name, field)
    else:
        import telemetry
        telemetry.log(name, field)


def select(chooser: Any, table: str, name: str) -> None:
    """pick ``name`` on ``chooser``, published under ``table``, as a dashboard
    does: the chooser's ``selected`` entry on SmartDashboard, or the
    ``Selectable``'s ``selected`` tunable."""
    if hasattr(wpilib, "SmartDashboard"):
        entries = call(ntcore.NetworkTableInstance, "getDefault")
        entry = call(call(entries, "getTable", f"SmartDashboard/{table}"), "getEntry", "selected")
        call(entry, "setString", name)
        return
    # "selected" is a robust tunable: the robot echoes it on .../selected/value
    # and takes a dashboard's write on .../selected/tune.
    entries = call(ntcore.NetworkTableInstance, "getDefault")
    topic = f"/Tunables/{table}/selected/tune"
    publisher = _tune_publishers.get(topic)
    if publisher is None:
        publisher = _tune_publishers[topic] = entries.get_string_topic(topic).publish()
    publisher.set(name)


# a publisher that is collected unpublishes its topic, so each one is kept.
_tune_publishers: dict = {}


XboxControllerSim = (getattr(wpilib.simulation, "XboxControllerSim", None)
                     or wpilib.simulation.NiDsXboxControllerSim)
CommandXboxController = (getattr(commands2.button, "CommandXboxController", None)
                         or commands2.button.CommandNiDsXboxController)


def press(controller: Any, button: str, pressed: bool) -> None:
    """set ``button`` (``A``, ``B``, ``X``, ``Y``) on a simulated controller."""
    call(controller, f"set{button}Button", pressed)


# the simulated Driver Station and clock

DriverStationSim = wpilib.simulation.DriverStationSim


def _station(camel: str, upper: str) -> Any:
    stations = hal.AllianceStationID
    return getattr(stations, upper) if hasattr(stations, upper) else getattr(stations, camel)


#: the stations a Driver Station can report, by the names the match schedule uses.
STATIONS = {
    "Red1": _station("kRed1", "RED_1"),
    "Red2": _station("kRed2", "RED_2"),
    "Red3": _station("kRed3", "RED_3"),
    "Blue1": _station("kBlue1", "BLUE_1"),
    "Blue2": _station("kBlue2", "BLUE_2"),
    "Blue3": _station("kBlue3", "BLUE_3"),
    "Unknown": _station("kUnknown", "UNKNOWN"),
}


def ds(camel: str, *args: Any) -> Any:
    """call ``DriverStationSim``'s ``camel`` under the installed spelling."""
    return call(DriverStationSim, camel, *args)


def set_autonomous(autonomous: bool) -> None:
    """report autonomous or teleoperated: ``setAutonomous`` and ``setTest``
    on 2026, the robot mode on 2027."""
    if hasattr(DriverStationSim, "setAutonomous"):
        DriverStationSim.setAutonomous(autonomous)
        DriverStationSim.setTest(False)
        return
    # 2027.0.0a6.post1 takes the HAL's private _RobotMode here, a7 hal.RobotMode.
    modes = hal.RobotMode
    if not SNAKE:
        modes = getattr(getattr(hal, "_wpiHal", None), "_RobotMode", modes)
    ds("setRobotMode", modes.AUTONOMOUS if autonomous else modes.TELEOPERATED)


def silence_joystick_warnings() -> None:
    """silence the missing-joystick warnings, on a RobotPy that prints them."""
    silence = getattr(wpilib.DriverStation, "silenceJoystickConnectionWarning", None)
    if silence is not None:
        silence(True)


def start_local_networktables() -> None:
    call(call(ntcore.NetworkTableInstance, "getDefault"), "startLocal")


pause_timing = getattr(wpilib.simulation, native("pauseTiming"))
restart_timing = getattr(wpilib.simulation, native("restartTiming"))
step_timing = getattr(wpilib.simulation, native("stepTiming"))
step_timing_async = getattr(wpilib.simulation, native("stepTimingAsync"))


# commands2

def scheduler() -> Any:
    return call(commands2.CommandScheduler, "getInstance")


def cmd(camel: str) -> Any:
    """the ``commands2.cmd`` factory ``camel`` names (``run``, ``none``)."""
    return getattr(commands2.cmd, native(camel))


def with_name(command: Any, name: str) -> Any:
    return call(command, "withName", name)


def name_of(value: Any) -> str:
    return call(value, "getName")


def current_command(subsystem: Any) -> Any:
    return call(subsystem, "getCurrentCommand")


#: the commands2 methods a robot's command or subsystem overrides, under
#: their 2026 spelling.
_OVERRIDES = ("isFinished", "getRequirements", "getName", "runsWhenDisabled",
              "getInterruptionBehavior", "simulationPeriodic")


def _keep_native_spelling(cls: type, camels: tuple, keep_camel: bool = False,
                          spell: Any = native) -> None:
    for camel in camels:
        spelled = spell(camel)
        if spelled != camel and camel in cls.__dict__:
            setattr(cls, spelled, cls.__dict__[camel])
            if not keep_camel:
                delattr(cls, camel)


class UserCommand(commands2.Command):
    """a robot's own command under the installed RobotPy's spelling."""

    def __init_subclass__(cls, **kwargs: Any) -> None:
        super().__init_subclass__(**kwargs)
        _keep_native_spelling(cls, _OVERRIDES)


class UserSubsystem(commands2.Subsystem):
    """a robot's own subsystem under the installed RobotPy's spelling."""

    def __init_subclass__(cls, **kwargs: Any) -> None:
        super().__init_subclass__(**kwargs)
        _keep_native_spelling(cls, _OVERRIDES)


# the robot

#: the ``TimedRobot`` hooks a robot class overrides, under their 2026 spelling.
#: RobotPy 2027 has no test mode.
LIFECYCLE = ("robotPeriodic", "simulationInit", "simulationPeriodic", "disabledInit",
             "disabledPeriodic", "disabledExit", "autonomousInit", "autonomousPeriodic",
             "autonomousExit", "teleopInit", "teleopPeriodic", "teleopExit")


def hook(camel: str) -> str:
    """the ``TimedRobot`` hook ``camel``, a 2026 name, as the installed RobotPy calls it."""
    if STARTS_AND_ENDS:
        for old, new in (("Init", "Start"), ("Exit", "End")):
            if camel.endswith(old):
                camel = camel[:-len(old)] + new
    return native(camel)


class TimedRobot(wpilib.TimedRobot):
    """``wpilib.TimedRobot`` for a robot class written once for every year.

    A subclass names its hooks as RobotPy 2026 does; each is also kept under
    the name the installed ``TimedRobot`` calls. The 2026 name stays so that a
    hook's ``super().autonomousInit()`` reaches the parent robot class's hook;
    Tempo never calls a robot's lifecycle hooks, so the second name hides no
    misspelled read. ``robotInit`` is the robot's set-up: 2026's ``TimedRobot``
    calls it from ``startCompetition``, and on 2027 it runs at the end of
    ``__init__``, where a 2027 robot sets itself up."""

    def __init_subclass__(cls, **kwargs: Any) -> None:
        super().__init_subclass__(**kwargs)
        _keep_native_spelling(cls, LIFECYCLE, keep_camel=True, spell=hook)

    if not HAS_ROBOT_INIT:
        def __init__(self, *args: Any) -> None:
            super().__init__(*args)
            self.robotInit()

        def robotInit(self) -> None:
            """the robot's set-up."""
