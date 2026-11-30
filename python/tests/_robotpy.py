"""the RobotPy names the tests use, under whichever RobotPy is installed.

The suite runs on RobotPy 2026.2.2, 2027.0.0a6.post1, 2027.0.0a7 and
2027.0.0a8. wpimath is split into submodules on 2026 and flat on 2027, where
``ChassisSpeeds`` is ``ChassisVelocities``; commands2, ``DriverStationSim`` and
the alliance stations are camelCase on 2026 and a6.post1 and snake_case on a7
and later. This module resolves
each name once, without going through Tempo's own resolution in
``tempo._wpi_compat``, so a test checks Tempo against RobotPy rather than
against itself.

A command or subsystem a test writes stands for robot code: :class:`UserCommand`
and :class:`UserSubsystem` keep each method a test class overrides under the one
spelling the installed commands2 calls, as a team writing for that year would,
so a Tempo read under the wrong spelling fails the test. Import this module
only from tests that already skip without RobotPy.
"""

from __future__ import annotations

import importlib
import math
from typing import Any

import wpimath  # type: ignore[import]

from ._spelling import keep_native_spelling, snake_case

try:
    import commands2  # type: ignore[import]
except ImportError:
    # a wpimath-only test still reads the geometry names.
    commands2 = None

#: whether RobotPy spells its methods in snake_case (2027.0.0a7 and later).
SNAKE = hasattr(getattr(wpimath, "Rotation2d", None), "from_degrees")
#: whether wpimath is flat (RobotPy 2027).
FLAT_WPIMATH = hasattr(wpimath, "Pose2d")


def _wpimath(flat: str, module: str, nested: str) -> Any:
    if FLAT_WPIMATH:
        return getattr(wpimath, flat)
    return getattr(importlib.import_module(module), nested)


Pose2d = _wpimath("Pose2d", "wpimath.geometry", "Pose2d")
Rotation2d = _wpimath("Rotation2d", "wpimath.geometry", "Rotation2d")
Translation2d = _wpimath("Translation2d", "wpimath.geometry", "Translation2d")
Transform2d = _wpimath("Transform2d", "wpimath.geometry", "Transform2d")
ChassisSpeeds = _wpimath("ChassisVelocities", "wpimath.kinematics", "ChassisSpeeds")
DCMotor = _wpimath("DCMotor", "wpimath.system.plant", "DCMotor")


def kraken_x60(motors: int) -> Any:
    """a Kraken X60 with the constants RobotPy 2026.2.2, 2027.0.0a6 and a7 ship, so the
    limit tests and the fixture tables they share with Java and C++ read the same
    motor on every RobotPy. 2027.0.0a8 changed them (7.157 N m, 374.4 A, 635.1
    rad/s); Java's ``PinnedMotors`` holds the same values."""
    return DCMotor(12.0, 7.09, 366.0, 2.0, 6000 * math.pi / 30, motors)


def kraken_x60_foc(motors: int) -> Any:
    """a Kraken X60 FOC with the RobotPy 2026.2.2, 2027.0.0a6 and a7 constants;
    2027.0.0a8 changed them to 9.362 N m, 476.1 A and 605.8 rad/s."""
    return DCMotor(12.0, 9.37, 483.0, 2.0, 5800 * math.pi / 30, motors)


def native(camel: str) -> str:
    """``camel``, a 2026 RobotPy name, as the installed RobotPy spells it:
    ``isFinished`` -> ``is_finished`` on a7 and later."""
    return snake_case(camel) if SNAKE else camel


def call(owner: Any, camel: str, *args: Any) -> Any:
    """call ``owner``'s method ``camel`` names, under the installed spelling."""
    return getattr(owner, native(camel))(*args)


def scheduler() -> Any:
    """commands2's scheduler instance."""
    return call(commands2.CommandScheduler, "getInstance")


def cmd(camel: str) -> Any:
    """the ``commands2.cmd`` factory ``camel`` names (``runOnce``, ``none``)."""
    return getattr(commands2.cmd, native(camel))


if commands2 is not None:
    def _behavior(snake: str, k: str) -> Any:
        behaviors = commands2.Command.InterruptionBehavior
        return getattr(behaviors, snake if SNAKE else k)

    CANCEL_SELF = _behavior("CANCEL_SELF", "kCancelSelf")
    CANCEL_INCOMING = _behavior("CANCEL_INCOMING", "kCancelIncoming")

    # the methods test bodies call on themselves, which Tempo never calls on a
    # command it did not make, so carrying them in both spellings hides nothing.
    _SELF_CALLS = ("addRequirements", "setName")

    class UserCommand(commands2.Command):
        """a robot's own command under the installed RobotPy's spelling."""

        def __init_subclass__(cls, **kwargs: Any) -> None:
            super().__init_subclass__(**kwargs)
            keep_native_spelling(cls)

    class UserSubsystem(commands2.Subsystem):
        """a robot's own subsystem under the installed RobotPy's spelling."""

        def __init_subclass__(cls, **kwargs: Any) -> None:
            super().__init_subclass__(**kwargs)
            keep_native_spelling(cls)

    if SNAKE:
        for _camel in _SELF_CALLS:
            setattr(UserCommand, _camel, getattr(commands2.Command, native(_camel)))
        UserSubsystem.setName = commands2.Subsystem.set_name


def is_done(command: Any) -> bool:
    return bool(call(command, "isFinished"))


def requirements_of(command: Any) -> set:
    return set(call(command, "getRequirements"))


def name_of(value: Any) -> str:
    return call(value, "getName")


def runs_disabled(command: Any) -> bool:
    return bool(call(command, "runsWhenDisabled"))


def interruption_of(command: Any) -> Any:
    return call(command, "getInterruptionBehavior")


def xy(value: Any) -> tuple:
    """(x, y) of a wpimath pose or translation; every RobotPy year has the
    ``x`` and ``y`` properties."""
    return value.x, value.y


def _ds_sim() -> Any:
    from wpilib.simulation import DriverStationSim  # type: ignore[import]
    return DriverStationSim


def set_enabled(enabled: bool) -> None:
    """enable or disable the simulated Driver Station and publish it."""
    ds = _ds_sim()
    call(ds, "setEnabled", enabled)
    call(ds, "notifyNewData")


def set_autonomous() -> None:
    """put the simulated Driver Station in autonomous: ``setAutonomous`` on
    2026, the autonomous robot mode on 2027."""
    ds = _ds_sim()
    if hasattr(ds, "setAutonomous"):
        ds.setAutonomous(True)
    else:
        import hal  # type: ignore[import]
        # 2027.0.0a6.post1 takes the private _RobotMode here.
        modes = getattr(hal._wpiHal, "_RobotMode", None) if not SNAKE else None
        call(ds, "setRobotMode", (modes or hal.RobotMode).AUTONOMOUS)
    call(ds, "notifyNewData")


def set_station(station: str) -> None:
    """put the simulated Driver Station at ``station`` (``RED_1``, ``BLUE_2``)
    and publish it."""
    import hal  # type: ignore[import]
    stations = hal.AllianceStationID
    member = getattr(stations, station, None)
    if member is None:
        color, number = station.split("_")
        member = getattr(stations, f"k{color.capitalize()}{number}")
    ds = _ds_sim()
    call(ds, "setAllianceStationId", member)
    call(ds, "notifyNewData")
