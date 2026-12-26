"""one Python wrapper for robotpy 2026 and robotpy 2027.

Every robotpy name Tempo reads goes through this module, and each lookup lists
the spellings Tempo accepts and asks the installed robotpy which one it has.
Checked against the installed wheels of robotpy 2026.2.2, 2027.0.0a6.post1,
2027.0.0a7, 2027.0.0a8 and 2027.1.0b1 (a8 and b1 have a7's layout, which "a7"
below covers):

- wpimath: 2026 splits it into ``wpimath.geometry``, ``wpimath.kinematics``
  and ``wpimath.system.plant``. Every 2027 release exports every class from the
  top of ``wpimath`` and renames ``ChassisSpeeds`` to ``ChassisVelocities``.
  a7 also drops the ``X()``/``Y()`` methods of ``Pose2d`` and
  ``Translation2d``, keeping the ``x``/``y`` properties every year has.
- wpilib: 2027 moves the alliance to ``MatchState`` and the robot state
  to ``RobotState``. a7 spells every function in snake_case
  (``get_deploy_directory``, ``Timer.get_timestamp``, ``RobotBase.is_real``),
  and a6.post1 keeps camelCase.
- commands2: a7 spells every method in snake_case (``is_finished``,
  ``CommandScheduler.get_instance``, ``cmd.wait_seconds``) and names the
  interruption behaviors ``CANCEL_SELF`` and ``CANCEL_INCOMING``. 2026 and
  a6.post1 keep ``isFinished`` and ``kCancelSelf``. The two method spellings
  map mechanically, so a commands2 lookup names the snake_case spelling and
  :func:`resolve_snake` reads it under the installed commands2's spelling
  only.
- the chooser: 2026 and a6.post1 ship ``wpilib.SendableChooser``; a7 ships
  ``tunables.Selectable`` in its place, and no ``SmartDashboard``. b1's
  ``on_change`` listener takes the selected name and value, where every earlier
  chooser's takes the value alone.

nothing here imports robotpy at module scope, and the lookups that have a
sensible stand-in report absence instead of raising, so callers keep their
no-robotpy fallbacks.
"""

from __future__ import annotations
from . import _console
from . import _wpilib_version

import os
import sys
from typing import Any, Dict, Optional, Tuple

# getattr's default argument cannot tell "no such attribute" from "attribute
# whose value is None", and a robotpy binding is free to be either.
_MISSING = object()

# candidate spellings, 2027 first, so a robotpy that ships both during a
# transition resolves to the one it intends to keep.
_ALLIANCE = ("get_alliance", "getAlliance")
_DEPLOY_DIRECTORY = ("get_deploy_directory", "getDeployDirectory")
_OPERATING_DIRECTORY = ("get_operating_directory", "getOperatingDirectory")
_REPORT_ERROR = ("report_error", "reportError")
_IS_DISABLED = ("is_disabled", "isDisabled")
_IS_REAL = ("is_real", "isReal")
# robotpy 2027.0.0a6.post1 and 2027.0.0a7 move the alliance to
# wpilib.MatchState and the robot state to wpilib.RobotState, and leave neither
# on DriverStation; robotpy 2026 has them on DriverStation only.
_ALLIANCE_OWNERS = ("MatchState", "DriverStation")
_ROBOT_STATE_OWNERS = ("RobotState", "DriverStation")
# robotpy 2026 exports the chooser from the top of wpilib. robotpy
# 2027.0.0a7 ships no SendableChooser; its chooser is tunables.Selectable
# (wheel robotpy-tunables), published with tunables.publish(name, chooser).
_SENDABLE_CHOOSER = ("SendableChooser",)
_SELECTABLE = ("Selectable",)
# a chooser's operations: SendableChooser's spelling first, then Selectable's.
_ADD_OPTION = ("addOption", "add")
_SET_DEFAULT_OPTION = ("setDefaultOption", "add_default")
_GET_SELECTED = ("getSelected", "get_selected")
_ON_CHANGE = ("onChange", "on_change")

# the robot clock. getTimestamp reads RobotController's time source, which an
# AdvantageKit-style replay replaces with its log's timestamps, so a replay
# times every route as the logged run did; getFPGATimestamp reads the hardware
# clock no replay controls. robotpy 2026 ships both names, robotpy
# 2027.0.0a6.post1 only getTimestamp and 2027.0.0a7 spells it get_timestamp.
# The FPGA spellings serve a Timer that has no getTimestamp. Java
# (Timer::getTimestamp) and C++ (WpiCompat.h timestamp_seconds) read the same
# clock.
_ROBOT_TIMESTAMP = (
    "getTimestamp", "get_timestamp", "get_fpga_timestamp", "get_fpgatimestamp",
    "getFPGATimestamp")

_WITH_REDUCTION = ("with_reduction", "withReduction")

#: free speed in rad/s on a duck-typed ``DCMotor``. The last two are the Java
#: model's name for the same quantity.
MOTOR_FREE_SPEED = (
    "free_speed", "freeSpeed", "free_speed_rad_per_sec", "freeSpeedRadPerSec")

#: stall torque in Nm on a duck-typed ``DCMotor``.
MOTOR_STALL_TORQUE = ("stall_torque", "stallTorque")

#: Nominal-voltage stall current in amps on a duck-typed ``DCMotor``.
MOTOR_STALL_CURRENT = ("stall_current", "stallCurrent", "stall_current_amps", "stallCurrentAmps")


def resolve(owner: Any, *names: str) -> Optional[Any]:
    """the first of ``names`` that ``owner`` carries, or None for none of them.
    this is the whole compatibility mechanism; everything else in this module is
    a named use of it."""
    for name in names:
        found = getattr(owner, name, _MISSING)
        if found is not _MISSING:
            return found
    return None


def resolve_on(module: Any, owners: Tuple[str, ...], names: Tuple[str, ...]) -> Optional[Any]:
    """the first of ``names`` on the first of the classes ``owners`` names in
    ``module`` that carries one, or None for none of them."""
    for owner_name in owners:
        owner = getattr(module, owner_name, None)
        if owner is not None:
            found = resolve(owner, *names)
            if found is not None:
                return found
    return None


#: (snake_case, camelCase) spellings of every commands2 method Tempo's command
#: and subsystem classes define or call on themselves; :class:`DualSpelling`
#: gives those classes both.
COMMAND_METHODS: Tuple[Tuple[str, str], ...] = (
    ("is_finished", "isFinished"),
    ("get_requirements", "getRequirements"),
    ("add_requirements", "addRequirements"),
    ("has_requirement", "hasRequirement"),
    ("get_name", "getName"),
    ("set_name", "setName"),
    ("runs_when_disabled", "runsWhenDisabled"),
    ("get_interruption_behavior", "getInterruptionBehavior"),
    ("is_scheduled", "isScheduled"),
    ("simulation_periodic", "simulationPeriodic"),
)

_camel_cache: Dict[str, str] = {}


def camel_case(snake: str) -> str:
    """``snake``'s camelCase twin: ``get_requirements`` -> ``getRequirements``."""
    camel = _camel_cache.get(snake)
    if camel is None:
        head, *rest = snake.split("_")
        camel = _camel_cache[snake] = head + "".join(part[:1].upper() + part[1:] for part in rest)
    return camel


# the commands2 spelling of each snake_case name, decided once from the
# installed commands2.
_spelled: Dict[str, str] = {}
_snake_commands: Optional[bool] = None


def _commands2_snake() -> bool:
    """whether the installed commands2 spells its methods in snake_case
    (robotpy 2027.0.0a7). Without commands2, Tempo's commands use the camelCase
    spelling its plain stand-ins define."""
    global _snake_commands
    if _snake_commands is None:
        try:
            import commands2  # type: ignore[import]
        except ImportError:
            _snake_commands = False
        else:
            _snake_commands = hasattr(commands2.Command, "is_finished")
    return _snake_commands


def spelled(snake: str) -> str:
    """``snake`` as the installed commands2 spells it: itself on robotpy
    2027.0.0a7, its camelCase twin on robotpy 2026 and 2027.0.0a6.post1. One
    spelling per year, so an unrelated attribute of a team's command named in
    the other spelling (a ``runs_when_disabled`` field on 2026) is never read
    in place of the method the scheduler calls."""
    name = _spelled.get(snake)
    if name is None:
        name = _spelled[snake] = snake if _commands2_snake() else camel_case(snake)
    return name


def resolve_snake(owner: Any, snake: str) -> Optional[Any]:
    """``owner``'s commands2 method ``snake`` under the installed commands2's
    spelling (:func:`spelled`), or None when it has none."""
    name = _spelled.get(snake)
    return getattr(owner, name if name is not None else spelled(snake), None)


def call_snake(owner: Any, snake: str, *args: Any) -> Any:
    """call ``owner``'s ``snake`` method under whichever spelling it has.
    Raises AttributeError naming both spellings when it has neither."""
    method = resolve_snake(owner, snake)
    if method is None:
        raise AttributeError(_no_spelling(type(owner).__name__, (spelled(snake),)))
    return method(*args)


def alias_spellings(cls: type, base_too: bool) -> None:
    """give ``cls`` the missing spelling of every command method it defines
    one spelling of. With ``base_too``, a spelling ``cls`` only inherits
    counts as defined, which bridges a base class written in one spelling."""
    for snake, camel in COMMAND_METHODS:
        if base_too:
            has_snake, has_camel = hasattr(cls, snake), hasattr(cls, camel)
        else:
            has_snake, has_camel = snake in cls.__dict__, camel in cls.__dict__
        if has_snake and not has_camel:
            setattr(cls, camel, getattr(cls, snake) if base_too else cls.__dict__[snake])
        elif has_camel and not has_snake:
            setattr(cls, snake, getattr(cls, camel) if base_too else cls.__dict__[camel])


class DualSpelling:
    """a class whose subclasses carry both spellings of each command method
    they define. The alias is the same function, so a ``super()`` call from
    either spelling reaches the base class's own method."""

    def __init_subclass__(cls, **kwargs: Any) -> None:
        super().__init_subclass__(**kwargs)
        alias_spellings(cls, base_too=False)


def finished(command: Any) -> bool:
    """whether ``command`` reports itself finished. :func:`resolve_snake`
    written out, since every loop asks it of several commands."""
    name = _spelled.get("is_finished")
    if name is None:
        name = spelled("is_finished")
    return bool(getattr(command, name, None)())


def requirements(command: Any) -> set:
    """the subsystems ``command`` requires; an object that is not a command
    requires none."""
    get = resolve_snake(command, "get_requirements")
    return set(get()) if callable(get) else set()


def name_of(value: Any) -> str:
    """the name a command or subsystem gives itself, else its class name."""
    get = resolve_snake(value, "get_name")
    if not callable(get):
        # a plain hook object names itself in either spelling
        get = getattr(value, "get_name", None) or getattr(value, "getName", None)
    return get() if callable(get) else type(value).__name__


def runs_when_disabled(command: Any) -> bool:
    """whether ``command`` keeps running while the robot is disabled."""
    get = resolve_snake(command, "runs_when_disabled")
    return bool(get()) if callable(get) else False


_CANCEL_SELF = ("CANCEL_SELF", "kCancelSelf")
_CANCEL_INCOMING = ("CANCEL_INCOMING", "kCancelIncoming")


def cancel_self(behavior_enum: Any) -> Any:
    """the member of ``behavior_enum`` for a command that gives way."""
    return resolve(behavior_enum, *_CANCEL_SELF)


def cancel_incoming(behavior_enum: Any) -> Any:
    """the member of ``behavior_enum`` for a command that refuses an incoming
    one."""
    return resolve(behavior_enum, *_CANCEL_INCOMING)


def is_cancel_incoming(behavior: Any) -> bool:
    """whether ``behavior`` is a refusing interruption behavior, by member
    name, so a stand-in enum compares the same as commands2's."""
    return getattr(behavior, "name", None) in _CANCEL_INCOMING


def commands2_scheduler() -> Any:
    """commands2's scheduler instance. Raises ImportError without commands2."""
    import commands2  # type: ignore[import]
    return call_snake(commands2.CommandScheduler, "get_instance")


def commands2_factory(snake: str) -> Any:
    """the ``commands2.cmd`` factory ``snake`` names (``wait_seconds``,
    ``run_once``), under this year's spelling."""
    import commands2  # type: ignore[import]
    factory = resolve_snake(commands2.cmd, snake)
    if factory is None:
        raise AttributeError(_no_spelling("commands2.cmd", (spelled(snake),)))
    return factory


# where each wpimath class lives, the flat 2027 layout first.
_WPIMATH_TYPES: Dict[str, Tuple[Tuple[str, str], ...]] = {
    "Pose2d": (("wpimath", "Pose2d"), ("wpimath.geometry", "Pose2d")),
    "Rotation2d": (("wpimath", "Rotation2d"), ("wpimath.geometry", "Rotation2d")),
    "Translation2d": (("wpimath", "Translation2d"), ("wpimath.geometry", "Translation2d")),
    "Transform2d": (("wpimath", "Transform2d"), ("wpimath.geometry", "Transform2d")),
    "ChassisSpeeds": (("wpimath", "ChassisVelocities"), ("wpimath", "ChassisSpeeds"),
                      ("wpimath.kinematics", "ChassisSpeeds"),
                      ("wpimath.kinematics", "ChassisVelocities")),
    "DCMotor": (("wpimath", "DCMotor"), ("wpimath.system.plant", "DCMotor")),
}

_wpimath_found: Dict[str, Any] = {}


def wpimath_type(name: str) -> Any:
    """the wpimath class Tempo calls ``name`` (``ChassisSpeeds`` is 2027's
    ``ChassisVelocities``), from whichever module this robotpy keeps it in.
    Raises ImportError without wpimath, and the WPILib version check's refusal
    on a RobotPy this install was not built for."""
    found = _wpimath_found.get(name)
    if found is not None:
        return found
    from . import _wpilib_version
    _wpilib_version.require()
    import importlib
    for module_name, attribute in _WPIMATH_TYPES[name]:
        try:
            module = importlib.import_module(module_name)
        except ImportError:
            continue
        found = getattr(module, attribute, None)
        if found is not None:
            _wpimath_found[name] = found
            return found
    raise ImportError(f"wpimath has no {name} in any layout Tempo knows about")


def _no_spelling(owner_label: str, names: Tuple[str, ...]) -> str:
    return (
        f"{owner_label} exposes none of {', '.join(names)}. This robotpy uses "
        f"neither the 2026 nor the 2027 naming that Tempo knows about; report "
        f"the robotpy version so the spelling can be added.")


def _wpilib() -> Optional[Any]:
    """the wpilib module, or None on a desk install without robotpy. Raises the
    WPILib version check's refusal on a RobotPy this install was not built for.
    Once the check has let Tempo run and wpilib is imported, a call is two
    reads: the robot loop asks several times a loop."""
    wpi = sys.modules.get("wpilib")
    # _wpilib_version.passed() written out: the loop asks this several times
    if wpi is not None and _wpilib_version._checked and _wpilib_version._refusal is None:
        return wpi
    _wpilib_version.require()
    try:
        import wpilib  # type: ignore[import]
    except ImportError:
        return None
    return wpilib


# the alliance read the first call resolved: the module reader and version
# check it went through, the wpilib module, the owner and method it found, and
# the namespaces of the module and of the owner's classes with the spellings
# ahead of them.
# Pre-planning reads the alliance on every disabled loop, and on a roboRIO the
# version check and the spelling probes cost more than the read itself. A call
# reuses the read while robotpy is that same module carrying that same owner,
# neither namespace has gained a spelling Tempo prefers, and the version check
# has passed; anything else resolves it again.
_alliance_read: Optional[Tuple[Any, ...]] = None


def _reused_alliance_read() -> Any:
    """the alliance through the read a call resolved before, or ``_MISSING``
    when it no longer stands."""
    read = _alliance_read
    if read is None:
        return _MISSING
    reader, guard, module, owner_name, owner, name, module_names, owner_names = read
    if (reader is not _wpilib or not guard.passed() or sys.modules.get("wpilib") is not module
            or getattr(module, owner_name, None) is not owner):
        return _MISSING
    module_dict, ahead_owners = module_names
    mro, owner_dicts, ahead_names = owner_names
    if (getattr(owner, "__mro__", None) is not mro or any(n in module_dict for n in ahead_owners)
            or any(n in d for d in owner_dicts for n in ahead_names)):
        return _MISSING
    getter = getattr(owner, name, None)
    if getter is None:
        return _MISSING
    return getter()


def alliance() -> Optional[Any]:
    """the driver station's alliance as robotpy reports it, or None when robotpy
    is absent or the station has not published one. Raises when robotpy is
    installed with no alliance read Tempo knows. The enum member's ``.name``
    and ``.value`` are Python's own, so they survive the 2027 rename."""
    global _alliance_read
    reused = _reused_alliance_read()
    if reused is not _MISSING:
        return reused
    _alliance_read = None
    wpi = _wpilib()
    if wpi is None:
        return None
    # resolve_on's order, keeping where the read was found
    for i, owner_name in enumerate(_ALLIANCE_OWNERS):
        owner = getattr(wpi, owner_name, None)
        if owner is None:
            continue
        found = next((j for j, n in enumerate(_ALLIANCE)
                      if getattr(owner, n, _MISSING) is not _MISSING), None)
        if found is None:
            continue
        name = _ALLIANCE[found]
        getter = getattr(owner, name)
        if getter is None:
            continue
        module_dict = getattr(wpi, "__dict__", None)
        # a spelling the owner gains through a base class counts as its own
        mro = getattr(owner, "__mro__", None)
        if module_dict is not None and isinstance(mro, tuple):
            from . import _wpilib_version
            _alliance_read = (_wpilib, _wpilib_version, wpi, owner_name, owner, name,
                              (module_dict, _ALLIANCE_OWNERS[:i]),
                              (mro, tuple(vars(c) for c in mro), _ALLIANCE[:found]))
        return getter()
    # a robotpy whose alliance read Tempo cannot find must fail loudly;
    # reading it as no alliance would drive a red robot on blue paths.
    raise AttributeError(_no_spelling("wpilib.MatchState or wpilib.DriverStation", _ALLIANCE))


def deploy_directory() -> str:
    """the robot's deploy directory. Raises when robotpy is absent, since the
    path has no stand-in off a robot."""
    wpi = _wpilib()
    if wpi is None:
        raise ImportError(
            "robotpy is required to read the deploy directory")
    getter = resolve(wpi, *_DEPLOY_DIRECTORY)
    if getter is None:
        raise AttributeError(_no_spelling("wpilib", _DEPLOY_DIRECTORY))
    return getter()


def operating_directory_or_none() -> Optional[str]:
    """the robot program's operating directory, the folder that holds
    ``robot.py``: ``/home/lvuser/py`` on a roboRIO, which ``robotpy deploy``
    replaces; None without robotpy."""
    wpi = _wpilib()
    if wpi is None:
        return None
    getter = resolve(wpi, *_OPERATING_DIRECTORY)
    return None if getter is None else getter()


def robot_data_directory_or_none() -> Optional[str]:
    """the directory robot-side files that outlast a deploy are kept in, the
    operating directory of a Java or C++ robot program: on a robot the parent
    of the deployed ``py`` folder (``/home/lvuser`` on a roboRIO,
    ``/home/systemcore`` on a SystemCore), in simulation the folder that holds
    ``robot.py``; None without robotpy."""
    directory = operating_directory_or_none()
    if directory is None:
        return None
    path = os.path.normpath(os.fspath(directory))
    if os.path.basename(path) == "py" and is_real():
        return os.path.dirname(path)
    return path


def deploy_directory_or_none() -> Optional[str]:
    """:func:`deploy_directory` for the callers that have a real fallback of their
    own, such as the pose registry's project-relative ``deploy/`` folder."""
    try:
        return deploy_directory()
    except (ImportError, AttributeError):
        return None


# the Timer the robot clock was last resolved on, and the read resolved there.
# the robot loop reads this clock twice a tick, and walking the spellings costs
# several times the read itself; keyed on the Timer, so another robotpy (or a
# test's stand-in) resolves afresh.
_clock_resolved: Tuple[Any, Any] = (None, None)


def robot_timestamp() -> float:
    """the robot clock in seconds: ``Timer.getTimestamp``, which a replay controls."""
    global _clock_resolved
    timer, getter = _clock_resolved
    wpi = sys.modules.get("wpilib")
    # the loop's case, :func:`_wpilib` written out: the check has passed and
    # the Timer is the one resolved
    if (wpi is not None and _wpilib_version._checked and _wpilib_version._refusal is None
            and wpi.Timer is timer):
        return float(getter())
    wpi = _wpilib()
    if wpi is None:
        raise ImportError(
            "robotpy is required for the robot clock; in tests, pass an explicit "
            "clock callable instead")
    timer, getter = _clock_resolved
    if timer is not wpi.Timer:
        timer = wpi.Timer
        getter = resolve(timer, *_ROBOT_TIMESTAMP)
        if getter is None:
            raise AttributeError(_no_spelling("wpilib.Timer", _ROBOT_TIMESTAMP))
        _clock_resolved = (timer, getter)
    return float(getter())


def report_error(message: str) -> bool:
    """Put ``message`` on the driver station's error tab. Returns whether it
    landed, so a caller off a robot can tell that its stderr copy was the only
    channel the message got."""
    wpi = _wpilib()
    if wpi is None:
        return False
    reporter = resolve(wpi, *_REPORT_ERROR)
    if reporter is None:
        return False
    reporter(message, False)  # False: report the message without a stack trace
    return True


# the wpilib module the disabled read was last resolved on, and that read.
# Every robot loop asks it, so a call costs a module lookup and the read; keyed
# on the module, so another robotpy (or a test's stand-in) resolves afresh.
_disabled_resolved: Tuple[Any, Any] = (None, None)


def robot_disabled(without_robotpy: bool = True) -> bool:
    """whether the driver station reports the robot disabled. Without robotpy
    it answers ``without_robotpy``: a desk install has no robot to enable, so
    by default it counts as disabled."""
    global _disabled_resolved
    import sys
    wpi = sys.modules.get("wpilib")
    owner, getter = _disabled_resolved
    if wpi is None or wpi is not owner:
        wpi = _wpilib()
        if wpi is None:
            return without_robotpy
        getter = resolve_on(wpi, _ROBOT_STATE_OWNERS, _IS_DISABLED)
        if getter is None:
            raise AttributeError(
                _no_spelling("wpilib.RobotState or wpilib.DriverStation", _IS_DISABLED))
        _disabled_resolved = (wpi, getter)
    return bool(getter())


def is_real() -> bool:
    """whether this process runs on robot hardware; False without robotpy."""
    wpi = _wpilib()
    if wpi is None:
        return False
    getter = resolve(wpi.RobotBase, *_IS_REAL)
    if getter is None:
        raise AttributeError(_no_spelling("wpilib.RobotBase", _IS_REAL))
    return bool(getter())


def sendable_chooser() -> Any:
    """a new, empty stock chooser: ``wpilib.SendableChooser`` where robotpy
    has it, else 2027's ``tunables.Selectable``. Raises when neither is
    installed, since a chooser has no stand-in off a robot."""
    wpi = _wpilib()
    chooser_type = None if wpi is None else resolve(wpi, *_SENDABLE_CHOOSER)
    if chooser_type is None:
        try:
            import tunables  # type: ignore[import]
        except ImportError:
            tunables = None
        if tunables is not None:
            chooser_type = resolve(tunables, *_SELECTABLE)
    if chooser_type is None:
        if wpi is None:
            raise ImportError("robotpy is required to build a chooser")
        raise AttributeError(_no_spelling("wpilib and tunables", _SENDABLE_CHOOSER + _SELECTABLE))
    return chooser_type()


class ChooserOps:
    """one chooser's operations under one set of names, whichever year's
    chooser it is: ``SendableChooser``'s ``addOption`` or ``Selectable``'s
    ``add``, and so on."""

    def __init__(self, chooser: Any) -> None:
        self.add_option = _chooser_method(chooser, _ADD_OPTION)
        self.set_default_option = _chooser_method(chooser, _SET_DEFAULT_OPTION)
        self.get_selected = _chooser_method(chooser, _GET_SELECTED)
        self.on_change = _chooser_method(chooser, _ON_CHANGE)


def _chooser_method(chooser: Any, names: Tuple[str, ...]) -> Any:
    method = resolve(chooser, *names)
    if method is None:
        raise AttributeError(_no_spelling(type(chooser).__name__, names))
    return method


def chooser_ops(chooser: Any) -> ChooserOps:
    """``chooser``'s operations under one set of names."""
    return ChooserOps(chooser)


def motor_with_reduction(motor: Any, ratio: float) -> Any:
    """apply a gear reduction to a duck-typed ``DCMotor``. Duck-typed so that a
    team's own motor model works too, in whichever year's spelling it follows."""
    method = resolve(motor, *_WITH_REDUCTION)
    if method is None:
        raise TypeError(
            "drive motor must expose withReduction (robotpy 2026) or "
            "with_reduction (robotpy 2027); pass a wpimath DCMotor")
    return method(ratio)


def motor_wheel_torque(motor: Any, current_per_motor_a: float, motor_count: int) -> float:
    """Current-limited torque of geared motors, bounded by nominal stall current.

    Torque-only custom models supply their own saturation behavior when no
    stall-current rating is exposed.
    """
    stall_current = resolve(motor, *MOTOR_STALL_CURRENT)
    current = current_per_motor_a if stall_current is None else min(current_per_motor_a, stall_current)
    return motor.torque(current) * motor_count


def net_motor_wheel_torque(
    motor: Any, current_per_motor_a: float, motor_count: int,
    max_drive_speed_mps: float, wheel_radius_m: float, current_fraction: float = 1.0,
) -> float:
    """wheel torque from rest after the static share of the loss calibrated at the
    physical 12 V speed.

    the original current limit bounds calibration; preset current fractions change
    available torque without changing drivetrain loss. Torque-only custom models
    without a current-at-speed function retain the zero-loss estimate.
    """
    model = _drive_model("", motor, current_per_motor_a, motor_count,
                         max_drive_speed_mps, wheel_radius_m, current_fraction)
    if model is None:
        return max(0.0, motor_wheel_torque(motor, current_per_motor_a * current_fraction, 1)) * motor_count
    return model["netTorque"]


def _drive_model(group, motor, current, count, speed, radius, fraction):
    from ._authoring import query

    nominal = resolve(motor, "nominal_voltage", "nominalVoltage", "nominalVoltageVolts")
    stall = resolve(motor, *MOTOR_STALL_CURRENT)
    torque = resolve(motor, *MOTOR_STALL_TORQUE)
    free_current = resolve(motor, "free_current", "freeCurrent", "freeCurrentAmps")
    free_speed = resolve(motor, *MOTOR_FREE_SPEED)
    request = {"op": "drive", "group": group, "current": current, "count": count,
               "speed": speed, "radius": radius, "fraction": fraction}
    if any(value is None for value in (nominal, stall, torque, free_current, free_speed)):
        sample = resolve(motor, "current", "get_current", "getCurrent")
        if not callable(sample):
            return None
        request.update(stallSample=sample(0.0, 12.0), speedSample=sample(speed / radius, 12.0))
        nominal, stall, torque, free_current = 12.0, 1.0, motor.torque(1.0), 0.0
        free_speed = free_speed if free_speed is not None else 1e100
    request["motor"] = {"nominalVoltage": nominal, "stallCurrent": stall,
                        "stallTorque": torque, "freeCurrent": free_current, "freeSpeed": free_speed}
    return query(request)


def drive_calibration_warning(
    group: str, motor: Any, current_per_motor_a: float,
    max_drive_speed_mps: float, wheel_radius_m: float,
) -> Optional[str]:
    """The core's warning for the physical 12 V calibration, if the motor exposes one."""
    model = _drive_model(group, motor, current_per_motor_a, 1,
                         max_drive_speed_mps, wheel_radius_m, 1.0)
    return model["warning"] if model is not None else None


def report_drive_calibration(
    group: str, motor: Any, current_per_motor_a: float,
    max_drive_speed_mps: float, wheel_radius_m: float,
) -> None:
    """Report :func:`drive_calibration_warning` on stderr. Warning severity, not a
    raise: a slow drivetrain remains a buildable configuration, and the constraints
    derive either way. The hard failure stays with a loss that takes the whole current
    budget, where no acceleration is left to derive."""
    message = drive_calibration_warning(
        group, motor, current_per_motor_a, max_drive_speed_mps, wheel_radius_m)
    if message is not None:
        from . import _live_config
        _live_config.say_calibration(message)
