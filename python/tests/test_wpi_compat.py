"""tests for the robotpy 2026/2027 name shim.

Tempo resolves each robotpy name at call time so one wheel serves both years.
Fake ``wpilib`` modules expose one year's spelling and return distinct values
to detect incorrect name resolution. A third fake exposes neither spelling
to test behavior without robotpy.

the "2027" fakes from ``_fake_wpilib`` keep snake_case names on
``DriverStation``, a layout no RobotPy release ships; they cover the shim's
fallback ordering. ``_released_2027_wpilib`` lays a fake out as
2027.0.0a6.post1 and 2027.0.0a7 ship it. The whole suite also runs on the real
RobotPy 2026 and 2027 wheels (docs/contributing/testing.md), which is what checks
the layouts themselves.

The tests exercise name lookup without importing robotpy.
"""

from __future__ import annotations

import sys
import types

import pytest

from tempo import _wpi_compat


# distinct per year so an assertion pins down which name was resolved.
_ALLIANCE_2026 = object()
_ALLIANCE_2027 = object()
_DEPLOY_2026 = "/robot/2026/deploy"
_DEPLOY_2027 = "/robot/2027/deploy"
_CLOCK_2026 = 26.5
_CLOCK_2027 = 27.5


def _fake_wpilib(year: str) -> types.ModuleType:
    """a ``wpilib`` carrying only ``year``'s spelling of every name Tempo calls.

    ``year`` is "2026" (camelCase), "2027" (snake_case), or "neither", which
    stands for a robotpy release that renames the API again."""
    module = types.ModuleType("wpilib")
    module.reported = []

    class DriverStation:
        pass

    class Timer:
        pass

    if year == "2026":
        DriverStation.getAlliance = staticmethod(lambda: _ALLIANCE_2026)
        Timer.getFPGATimestamp = staticmethod(lambda: _CLOCK_2026)
        module.getDeployDirectory = lambda: _DEPLOY_2026
        module.reportError = lambda text, trace: module.reported.append((text, trace))
    elif year == "2027":
        DriverStation.get_alliance = staticmethod(lambda: _ALLIANCE_2027)
        Timer.get_fpga_timestamp = staticmethod(lambda: _CLOCK_2027)
        module.get_deploy_directory = lambda: _DEPLOY_2027
        module.report_error = lambda text, trace: module.reported.append((text, trace))

    module.DriverStation = DriverStation
    module.Timer = Timer
    return module


@pytest.fixture
def wpilib_year(monkeypatch):
    """install a fake ``wpilib`` for a year, or remove robotpy entirely."""

    def install(year: str) -> types.ModuleType:
        if year == "absent":
            # None in sys.modules is what CPython uses to mark an import as
            # blocked, so `import wpilib` raises ImportError as it does on
            # a desk install without robotpy.
            monkeypatch.setitem(sys.modules, "wpilib", None)
            return None
        module = _fake_wpilib(year)
        monkeypatch.setitem(sys.modules, "wpilib", module)
        return module

    return install


# the primitive

def test_resolve_takes_the_first_name_that_exists():
    owner = types.SimpleNamespace(getAlliance="camel")
    assert _wpi_compat.resolve(owner, "get_alliance", "getAlliance") == "camel"

    owner = types.SimpleNamespace(get_alliance="snake")
    assert _wpi_compat.resolve(owner, "get_alliance", "getAlliance") == "snake"


def test_resolve_prefers_the_2027_spelling_when_both_are_present():
    # a robotpy shipping both spellings through a transition must land on the
    # one it intends to keep, not the one it is retiring.
    owner = types.SimpleNamespace(get_alliance="snake", getAlliance="camel")
    assert _wpi_compat.resolve(owner, "get_alliance", "getAlliance") == "snake"


def test_resolve_reports_none_when_no_candidate_exists():
    owner = types.SimpleNamespace(somethingElse=1)
    assert _wpi_compat.resolve(owner, "get_alliance", "getAlliance") is None


def test_resolve_distinguishes_absent_from_present_and_none():
    # getattr's default argument would conflate these two and fall through to
    # the retired spelling; the sentinel is why this shim does not.
    owner = types.SimpleNamespace(get_alliance=None, getAlliance="camel")
    assert _wpi_compat.resolve(owner, "get_alliance", "getAlliance") is None


# alliance

def test_alliance_resolves_camelcase_on_2026(wpilib_year):
    wpilib_year("2026")
    assert _wpi_compat.alliance() is _ALLIANCE_2026


def test_alliance_resolves_snake_case_on_2027(wpilib_year):
    wpilib_year("2027")
    assert _wpi_compat.alliance() is _ALLIANCE_2027


def test_alliance_is_none_without_robotpy(wpilib_year):
    wpilib_year("absent")
    assert _wpi_compat.alliance() is None


def test_alliance_raises_when_robotpy_has_no_read_tempo_knows(wpilib_year):
    """a robotpy whose alliance read moved again fails loudly: answering BLUE
    would drive a red robot on blue paths."""
    from tempo.alliance import Alliance

    wpilib_year("neither")
    with pytest.raises(AttributeError, match="getAlliance"):
        _wpi_compat.alliance()
    with pytest.raises(AttributeError, match="getAlliance"):
        Alliance.from_driver_station()


# deploy directory

def test_deploy_directory_resolves_camelcase_on_2026(wpilib_year):
    wpilib_year("2026")
    assert _wpi_compat.deploy_directory() == _DEPLOY_2026


def test_deploy_directory_resolves_snake_case_on_2027(wpilib_year):
    wpilib_year("2027")
    assert _wpi_compat.deploy_directory() == _DEPLOY_2027


def test_deploy_directory_raises_without_robotpy(wpilib_year):
    wpilib_year("absent")
    with pytest.raises(ImportError, match="robotpy is required"):
        _wpi_compat.deploy_directory()


def test_deploy_directory_names_both_spellings_when_neither_exists(wpilib_year):
    wpilib_year("neither")
    with pytest.raises(AttributeError) as caught:
        _wpi_compat.deploy_directory()
    # the failure has to be actionable: a third naming convention should say so.
    assert "getDeployDirectory" in str(caught.value)
    assert "get_deploy_directory" in str(caught.value)


def test_deploy_directory_or_none_swallows_both_failures(wpilib_year):
    wpilib_year("absent")
    assert _wpi_compat.deploy_directory_or_none() is None
    wpilib_year("neither")
    assert _wpi_compat.deploy_directory_or_none() is None
    wpilib_year("2027")
    assert _wpi_compat.deploy_directory_or_none() == _DEPLOY_2027


# robot clock

def test_robot_timestamp_resolves_camelcase_on_2026(wpilib_year):
    wpilib_year("2026")
    assert _wpi_compat.robot_timestamp() == _CLOCK_2026


def test_robot_timestamp_resolves_snake_case_on_2027(wpilib_year):
    wpilib_year("2027")
    assert _wpi_compat.robot_timestamp() == _CLOCK_2027


def test_robot_timestamp_accepts_the_other_acronym_spelling(monkeypatch):
    # FPGA is an acronym, so a mechanical camel-to-snake rule leaves two
    # plausible 2027 spellings. Both must resolve; the shim carries both.
    module = types.ModuleType("wpilib")

    class Timer:
        get_fpgatimestamp = staticmethod(lambda: 99.0)

    module.Timer = Timer
    monkeypatch.setitem(sys.modules, "wpilib", module)
    assert _wpi_compat.robot_timestamp() == 99.0


def test_robot_timestamp_resolves_the_real_2027_timer(monkeypatch):
    # verified against robotpy 2027.0.0a6.post1: Timer drops getFPGATimestamp
    # and keeps only getTimestamp. Java maps the same pair in
    # java/wpilib2027Imports.tsv and C++ in WpiCompat.h::timestamp_seconds.
    module = types.ModuleType("wpilib")

    class Timer:
        getTimestamp = staticmethod(lambda: 27.0)

    module.Timer = Timer
    monkeypatch.setitem(sys.modules, "wpilib", module)
    assert _wpi_compat.robot_timestamp() == 27.0


def test_robot_timestamp_prefers_the_replayable_clock_when_both_exist(monkeypatch):
    # robotpy 2026 ships both names. getTimestamp reads RobotController's time
    # source, which an AdvantageKit-style replay replaces with its log's
    # timestamps; getFPGATimestamp reads the hardware clock. Java and C++ read
    # getTimestamp, so Python does too.
    module = types.ModuleType("wpilib")

    class Timer:
        getFPGATimestamp = staticmethod(lambda: 26.0)
        getTimestamp = staticmethod(lambda: 99.0)

    module.Timer = Timer
    monkeypatch.setitem(sys.modules, "wpilib", module)
    assert _wpi_compat.robot_timestamp() == 99.0


def test_robot_timestamp_reads_the_resolved_timer_again_and_another_afresh(monkeypatch):
    """a second read of the same Timer reads the getter resolved on the
    first; a wpilib with another Timer resolves that one."""
    first, second = types.ModuleType("wpilib"), types.ModuleType("wpilib")
    clock = [1.0]

    class FirstTimer:
        getTimestamp = staticmethod(lambda: clock[0])

    class SecondTimer:
        getTimestamp = staticmethod(lambda: 50.0)

    first.Timer, second.Timer = FirstTimer, SecondTimer
    monkeypatch.setitem(sys.modules, "wpilib", first)
    assert _wpi_compat.robot_timestamp() == 1.0
    clock[0] = 2.0
    assert _wpi_compat.robot_timestamp() == 2.0
    monkeypatch.setitem(sys.modules, "wpilib", second)
    assert _wpi_compat.robot_timestamp() == 50.0


def test_robot_timestamp_raises_without_robotpy(wpilib_year):
    wpilib_year("absent")
    with pytest.raises(ImportError, match="clock callable"):
        _wpi_compat.robot_timestamp()


# driver station error report

def test_report_error_resolves_camelcase_on_2026(wpilib_year):
    module = wpilib_year("2026")
    assert _wpi_compat.report_error("boom") is True
    assert module.reported == [("boom", False)]


def test_report_error_resolves_snake_case_on_2027(wpilib_year):
    module = wpilib_year("2027")
    assert _wpi_compat.report_error("boom") is True
    assert module.reported == [("boom", False)]


def test_report_error_reports_failure_without_robotpy(wpilib_year):
    wpilib_year("absent")
    # False rather than a raise: the caller has already printed to stderr, so
    # a missing second channel leaves the robot program running.
    assert _wpi_compat.report_error("boom") is False


def test_report_error_reports_failure_when_neither_spelling_exists(wpilib_year):
    wpilib_year("neither")
    assert _wpi_compat.report_error("boom") is False


# duck-typed DCMotor

class _CamelMotor:
    """a robotpy 2026 DCMotor as far as Tempo is concerned."""

    def withReduction(self, ratio):  # noqa: N802 - the 2026 spelling under test
        return ("camel", ratio)

    freeSpeed = 260.0
    stallTorque = 7.09


class _SnakeMotor:
    """the same motor under robotpy 2027 naming."""

    def with_reduction(self, ratio):
        return ("snake", ratio)

    free_speed = 270.0
    stall_torque = 8.09


def test_motor_with_reduction_resolves_camelcase_on_2026():
    assert _wpi_compat.motor_with_reduction(_CamelMotor(), 6.75) == ("camel", 6.75)


def test_motor_with_reduction_resolves_snake_case_on_2027():
    assert _wpi_compat.motor_with_reduction(_SnakeMotor(), 6.75) == ("snake", 6.75)


def test_motor_with_reduction_names_both_spellings_when_neither_exists():
    with pytest.raises(TypeError) as caught:
        _wpi_compat.motor_with_reduction(object(), 6.75)
    assert "withReduction" in str(caught.value)
    assert "with_reduction" in str(caught.value)


def test_motor_free_speed_and_stall_torque_resolve_in_both_years():
    assert _wpi_compat.resolve(_CamelMotor(), *_wpi_compat.MOTOR_FREE_SPEED) == 260.0
    assert _wpi_compat.resolve(_SnakeMotor(), *_wpi_compat.MOTOR_FREE_SPEED) == 270.0
    assert _wpi_compat.resolve(_CamelMotor(), *_wpi_compat.MOTOR_STALL_TORQUE) == 7.09
    assert _wpi_compat.resolve(_SnakeMotor(), *_wpi_compat.MOTOR_STALL_TORQUE) == 8.09


@pytest.mark.parametrize("current_name", ["current", "get_current", "getCurrent"])
@pytest.mark.parametrize("stall_name", ["stallCurrent", "stall_current"])
def test_net_motor_torque_resolves_current_names_and_holds_calibrated_loss(current_name, stall_name):
    motor = types.SimpleNamespace(torque=lambda current: current * 0.2)
    setattr(motor, stall_name, 100)
    queried = []

    def current_at_speed(speed, voltage):
        queried.append((speed, voltage))
        return 100 if speed == 0 else 20

    setattr(motor, current_name, current_at_speed)
    # 20 A of loss at the 12 V speed; a launch from rest pays its 15% static share
    assert _wpi_compat.net_motor_wheel_torque(motor, 150, 2, 5, 0.05) == pytest.approx(38.8)
    assert _wpi_compat.net_motor_wheel_torque(motor, 150, 2, 5, 0.05, 0.5) == pytest.approx(28.8)
    assert queried == [(0, 12), (100, 12), (0, 12), (100, 12)]


@pytest.mark.parametrize("loss_current,expected", [(-10, 16), (20, 15.4), (200, 0)])
def test_net_motor_torque_bounds_loss_and_nonnegative_available_torque(loss_current, expected):
    motor = types.SimpleNamespace(torque=lambda current: current * 0.2,
                                  current=lambda speed, voltage: 100 if speed == 0 else loss_current, stallCurrent=100)
    assert _wpi_compat.net_motor_wheel_torque(motor, 80, 1, 5, 0.05) == pytest.approx(expected)


def test_torque_only_custom_model_retains_zero_loss_estimate():
    motor = types.SimpleNamespace(torque=lambda current: current * 0.2)
    assert _wpi_compat.net_motor_wheel_torque(motor, 80, 2, 5, 0.05, 0.5) == pytest.approx(16)


def test_custom_24_volt_motor_bounds_net_torque_by_available_12_volt_current():
    motor = types.SimpleNamespace(
        torque=lambda current: current * 0.2, stallCurrent=200,
        current=lambda speed, voltage: 200 * voltage / 24 - speed * 0.8)
    assert _wpi_compat.motor_wheel_torque(motor, 150, 2) == pytest.approx(60)
    assert _wpi_compat.net_motor_wheel_torque(motor, 150, 2, 5, 0.05) == pytest.approx(38.8)
    assert _wpi_compat.net_motor_wheel_torque(motor, 150, 2, 5, 0.05, 0.5) == pytest.approx(28.8)


def test_motor_free_speed_still_accepts_the_java_model_name():
    # freeSpeedRadPerSec is the Java model's name for the same attribute.
    java_style = types.SimpleNamespace(freeSpeedRadPerSec=250.0)
    assert _wpi_compat.resolve(java_style, *_wpi_compat.MOTOR_FREE_SPEED) == 250.0


# the call sites, end to end

def test_alliance_from_driver_station_reads_both_years(wpilib_year, monkeypatch):
    from tempo.alliance import Alliance

    class _Red:
        name = "Red"
        value = 1

    for year, attribute in (("2026", "getAlliance"), ("2027", "get_alliance")):
        module = wpilib_year(year)
        setattr(module.DriverStation, attribute, staticmethod(lambda: _Red()))
        assert Alliance.from_driver_station() is Alliance.RED


def test_alliance_from_driver_station_reads_robotpy_member_names(wpilib_year):
    # RobotPy names the members kRed and kBlue.
    from tempo.alliance import Alliance

    for name, expected in (("kRed", Alliance.RED), ("kBlue", Alliance.BLUE), ("RED", Alliance.RED)):
        member = types.SimpleNamespace(name=name, value=0)
        module = wpilib_year("2026")
        module.DriverStation.getAlliance = staticmethod(lambda member=member: member)
        assert Alliance.from_driver_station() is expected, name


def test_alliance_from_driver_station_reads_the_simulated_red_station():
    """the installed RobotPy's HAL, not a stand-in: on 2027 the alliance lives
    on MatchState, and on a7 under snake_case names."""
    pytest.importorskip("wpilib")
    pytest.importorskip("hal")
    from tempo.alliance import Alliance
    from ._robotpy import set_station

    set_station("RED_1")
    try:
        assert Alliance.from_driver_station() is Alliance.RED
        set_station("BLUE_2")
        assert Alliance.from_driver_station() is Alliance.BLUE
        set_station("RED_3")
        assert Alliance.from_driver_station() is Alliance.RED
    finally:
        set_station("BLUE_1")


def test_alliance_from_driver_station_falls_back_to_blue_without_robotpy(wpilib_year):
    from tempo.alliance import Alliance

    wpilib_year("absent")
    assert Alliance.from_driver_station() is Alliance.BLUE


def test_swerve_module_factory_accepts_both_motor_spellings():
    from tempo.swerve_modules import SwerveModules

    class _Camel(_CamelMotor):
        def withReduction(self, ratio):  # noqa: N802 - the 2026 spelling under test
            geared = _CamelMotor()
            geared.freeSpeed = self.freeSpeed / ratio
            return geared

    class _Snake(_SnakeMotor):
        def with_reduction(self, ratio):
            geared = _SnakeMotor()
            geared.free_speed = self.free_speed / ratio
            return geared

    camel = SwerveModules.SDS.MK4i(SwerveModules.SdsMk4iGear.L2, _Camel(), 60.0)
    snake = SwerveModules.SDS.MK4i(SwerveModules.SdsMk4iGear.L2, _Snake(), 60.0)
    assert camel.max_drive_speed_mps == pytest.approx((260.0 / 6.75) * 0.0508)
    assert snake.max_drive_speed_mps == pytest.approx((270.0 / 6.75) * 0.0508)


def test_module_config_from_gearing_accepts_both_motor_spellings():
    from tempo.config import ModuleConfigs

    for motor in (_CamelMotor(), _SnakeMotor()):
        config = (ModuleConfigs().wheel_radius(0.0508).top_speed(5.5).cof(1.1)
                  .motor(motor).ratio(6.75).stator_current_limit(60.0))
        assert config.drive_motor[0] in ("camel", "snake")


def test_feedforward_latency_reads_stall_torque_in_both_years():
    from tempo.config import _ModuleSpec

    for motor in (_CamelMotor(), _SnakeMotor()):
        config = _ModuleSpec(
            wheel_radius_m=0.0508, max_drive_speed_mps=5.5, wheel_cof=1.1,
            drive_motor=motor, drive_current_limit_a=60.0)
        # a motor whose stall torque the shim failed to find returns 0.0, so a
        # positive lead is the assertion that the 2027 name resolved.
        assert config.derive_feedforward_latency(robot_mass_kg=55.0) > 0.0


def test_differential_feedforward_latency_reads_stall_torque_in_both_years():
    from tempo.config import _DifferentialSide, _DifferentialSpec

    for motor in (_CamelMotor(), _SnakeMotor()):
        side = _DifferentialSide(
            drive_motor=motor, motor_count=2, wheel_radius_m=0.0762,
            drive_current_limit_a=60.0)
        config = _DifferentialSpec(
            left=side, right=side, max_drive_speed_mps=4.5, track_width_m=0.6)
        assert config.derive_feedforward_latency(robot_mass_kg=55.0) > 0.0


# commands2 overrides

def test_tempo_command_overrides_still_exist_on_the_base_class():
    """every public method a Tempo Command subclass defines exists on
    ``commands2.Command`` under the spelling the installed robotpy calls.
    Overrides must match the WPILib virtual method names; getattr-style
    resolution cannot adapt them. A method in ``COMMAND_METHODS`` counts under
    either spelling, since ``DualSpelling`` gives the class the other one as the
    same function, and that function must be the one the scheduler finds.
    """
    commands2 = pytest.importorskip("commands2")
    import tempo.wpi.setlist as setlist
    import tempo.wpi.tempo_command as tempo_command

    twins = {}
    for snake, camel in _wpi_compat.COMMAND_METHODS:
        twins[snake], twins[camel] = camel, snake
    # Tempo's own public command API, called by robot code rather than by the
    # scheduler (the Java side declares the first two on the Warmable
    # interface, and planSource on TempoCommand).
    tempo_own = {"warmup", "warm_progress", "plan_source"}
    checked = 0
    for module in (setlist, tempo_command):
        for cls in vars(module).values():
            if not isinstance(cls, type) or cls is commands2.Command:
                continue
            if not issubclass(cls, commands2.Command):
                continue
            if cls.__module__ != module.__name__:
                continue
            for name, value in vars(cls).items():
                # Private helpers are Tempo's own, not overrides of anything.
                if name.startswith("_") or not callable(value) or name in tempo_own:
                    continue
                native = name if hasattr(commands2.Command, name) else twins.get(name)
                assert native is not None and hasattr(commands2.Command, native), (
                    f"{cls.__module__}.{cls.__qualname__} defines {name!r}, which "
                    f"commands2.Command no longer has. This robotpy renamed the "
                    f"virtual, so the override silently stopped overriding.")
                assert getattr(cls, native) is value, (
                    f"{cls.__qualname__}.{native} is not its {name!r}")
                checked += 1
    assert checked, "found no Command subclasses to check; the walk is broken"


def test_robot_clock_is_read_only_through_the_shim():
    """every robot-side clock read goes through ``robot_timestamp()``: a direct
    ``Timer.getFPGATimestamp`` call raises on 2027 and reads a clock no replay
    controls, and a direct ``Timer.getTimestamp`` skips the 2027 spellings."""
    import pathlib

    package = pathlib.Path(_wpi_compat.__file__).parent
    offenders = []
    for source in package.rglob("*.py"):
        if source.name == "_wpi_compat.py":
            continue
        for number, line in enumerate(
                source.read_text(encoding="utf-8").splitlines(), 1):
            if any(name in line for name in (
                    "getFPGATimestamp", "get_fpga_timestamp", "Timer.getTimestamp",
                    "Timer.get_timestamp")):
                offenders.append(f"{source.relative_to(package)}:{number}: {line.strip()}")
    assert not offenders, "\n".join(offenders)


# robotpy 2027 alphas as released

def _released_2027_wpilib(alpha: str, red: bool = True, disabled: bool = True) -> types.ModuleType:
    """a ``wpilib`` laid out as robotpy ``alpha`` ships it: 2027.0.0a6.post1
    keeps camelCase but moves the alliance to ``MatchState`` and the robot state
    to ``RobotState``; 2027.0.0a7 does the same in snake_case and renames the
    clock to ``Timer.get_timestamp``. Neither leaves an alliance or a disabled
    read on ``DriverStation``."""
    module = types.ModuleType("wpilib")
    member = types.SimpleNamespace(name="RED" if red else "BLUE", value=0 if red else 1)

    class DriverStation:
        pass

    class MatchState:
        pass

    class RobotState:
        pass

    class RobotBase:
        pass

    class Timer:
        pass

    if alpha == "a6.post1":
        DriverStation.getGamepad = staticmethod(lambda port: None)
        MatchState.getAlliance = staticmethod(lambda: member)
        RobotState.isDisabled = staticmethod(lambda: disabled)
        RobotBase.isReal = staticmethod(lambda: True)
        Timer.getTimestamp = staticmethod(lambda: _CLOCK_2027)
        module.getDeployDirectory = lambda: _DEPLOY_2027
    else:
        DriverStation.get_gamepad = staticmethod(lambda port: None)
        MatchState.get_alliance = staticmethod(lambda: member)
        RobotState.is_disabled = staticmethod(lambda: disabled)
        RobotBase.is_real = staticmethod(lambda: True)
        Timer.get_timestamp = staticmethod(lambda: _CLOCK_2027)
        module.get_deploy_directory = lambda: _DEPLOY_2027
    for name, value in (("DriverStation", DriverStation), ("MatchState", MatchState),
                        ("RobotState", RobotState), ("RobotBase", RobotBase), ("Timer", Timer)):
        setattr(module, name, value)
    return module


@pytest.mark.parametrize("alpha", ["a6.post1", "a7"])
def test_released_2027_alphas_read_the_red_alliance(monkeypatch, alpha):
    from tempo.alliance import Alliance

    monkeypatch.setitem(sys.modules, "wpilib", _released_2027_wpilib(alpha, red=True))
    assert Alliance.from_driver_station() is Alliance.RED
    monkeypatch.setitem(sys.modules, "wpilib", _released_2027_wpilib(alpha, red=False))
    assert Alliance.from_driver_station() is Alliance.BLUE


@pytest.mark.parametrize("alpha", ["a6.post1", "a7"])
def test_released_2027_alphas_read_the_robot_state(monkeypatch, alpha):
    from tempo import _direct_runs, _planning_mode

    for disabled in (True, False):
        monkeypatch.setitem(sys.modules, "wpilib", _released_2027_wpilib(alpha, disabled=disabled))
        assert _wpi_compat.robot_disabled() is disabled
        assert _direct_runs._robot_disabled() is disabled
    assert _wpi_compat.is_real() is True
    monkeypatch.setattr(_planning_mode, "_real", None)
    assert _planning_mode.on_real_robot() is True


@pytest.mark.parametrize("alpha", ["a6.post1", "a7"])
def test_released_2027_alphas_read_the_clock_and_deploy_directory(monkeypatch, alpha):
    from pathlib import Path

    from tempo import _pack_selection

    monkeypatch.setitem(sys.modules, "wpilib", _released_2027_wpilib(alpha))
    monkeypatch.setattr(_wpi_compat, "_clock_resolved", (None, None))
    assert _wpi_compat.robot_timestamp() == _CLOCK_2027
    assert _pack_selection.deploy_directory() == Path(_DEPLOY_2027)


def test_robot_state_reads_go_through_the_shim():
    """robotpy 2027 moved ``isDisabled`` and ``getAlliance`` off
    ``DriverStation`` and renamed ``getDeployDirectory`` and ``isReal``; a
    direct call outside the shim reads nothing, or raises, on a 2027 robot."""
    import pathlib

    package = pathlib.Path(_wpi_compat.__file__).parent
    offenders = []
    for source in package.rglob("*.py"):
        if source.name == "_wpi_compat.py":
            continue
        for number, line in enumerate(
                source.read_text(encoding="utf-8").splitlines(), 1):
            code = line.split("#", 1)[0]
            for name in ("isDisabled(", "getAlliance(", "getDeployDirectory(", "isReal("):
                if name in code:
                    offenders.append(f"{source.relative_to(package)}:{number}: {line.strip()}")
    assert not offenders, "\n".join(offenders)


def test_a_team_command_attribute_in_the_other_spelling_is_never_read():
    """only the installed commands2's spelling is read, so a team command's own
    attribute that happens to carry the other year's name (a
    ``runs_when_disabled`` field on 2026, a ``runsWhenDisabled`` one on
    2027.0.0a7) never stands in for the method the scheduler calls."""
    pytest.importorskip("commands2")
    from ._robotpy import SNAKE, UserCommand

    other = (lambda snake: _wpi_compat.camel_case(snake)) if SNAKE else (lambda snake: snake)

    class Team(UserCommand):
        def isFinished(self):  # noqa: N802 - kept under the installed spelling
            return False

        def runsWhenDisabled(self):  # noqa: N802
            return False

        def getName(self):  # noqa: N802
            return "team"

    command = Team()
    setattr(command, other("is_finished"), True)
    setattr(command, other("runs_when_disabled"), True)
    setattr(command, other("get_name"), "a field")
    assert _wpi_compat.finished(command) is False
    assert _wpi_compat.runs_when_disabled(command) is False
    assert _wpi_compat.name_of(command) == "team"


def test_alliance_reuses_its_read_without_the_version_check_or_the_probes(wpilib_year, monkeypatch):
    """pre-planning reads the alliance on every disabled loop; a read resolved
    once is reused while robotpy and the version check stand."""
    from tempo import _wpilib_version
    module = wpilib_year("2026")
    assert _wpi_compat.alliance() is _ALLIANCE_2026
    if not _wpilib_version.passed():
        pytest.skip("the version check refuses this robotpy")
    probes = []
    monkeypatch.setattr(_wpi_compat, "resolve_on", lambda *a: probes.append(a))
    monkeypatch.setattr(_wpilib_version, "require", lambda: probes.append("check"))
    assert _wpi_compat.alliance() is _ALLIANCE_2026
    assert probes == []
    # a method robot code or a test puts in place is what the next read calls
    monkeypatch.setattr(module.DriverStation, "getAlliance", staticmethod(lambda: "patched"))
    assert _wpi_compat.alliance() == "patched"


def test_alliance_resolves_again_for_another_robotpy_or_owner(wpilib_year, monkeypatch):
    module = wpilib_year("2026")
    assert _wpi_compat.alliance() is _ALLIANCE_2026
    wpilib_year("2027")
    assert _wpi_compat.alliance() is _ALLIANCE_2027

    class Moved:
        getAlliance = staticmethod(lambda: "moved")

    monkeypatch.setitem(sys.modules, "wpilib", module)
    monkeypatch.setattr(module, "DriverStation", Moved)
    assert _wpi_compat.alliance() == "moved"
    wpilib_year("absent")
    assert _wpi_compat.alliance() is None


def test_alliance_takes_a_preferred_spelling_added_after_its_read(wpilib_year, monkeypatch):
    module = wpilib_year("2026")
    assert _wpi_compat.alliance() is _ALLIANCE_2026
    monkeypatch.setattr(module.DriverStation, "get_alliance",
                        staticmethod(lambda: _ALLIANCE_2027), raising=False)
    assert _wpi_compat.alliance() is _ALLIANCE_2027
    # with the preferred spelling gone again the next one in line answers
    monkeypatch.delattr(module.DriverStation, "get_alliance")
    assert _wpi_compat.alliance() is _ALLIANCE_2026
    monkeypatch.setattr(module, "MatchState", type("MatchState", (), {
        "get_alliance": staticmethod(lambda: "match state")}), raising=False)
    assert _wpi_compat.alliance() == "match state"


def test_alliance_takes_a_preferred_spelling_its_owner_inherits_after_its_read(wpilib_year):
    module = wpilib_year("2026")

    class Base:
        pass

    class DriverStation(Base):
        getAlliance = staticmethod(lambda: _ALLIANCE_2026)

    module.DriverStation = DriverStation
    assert _wpi_compat.alliance() is _ALLIANCE_2026
    Base.get_alliance = staticmethod(lambda: _ALLIANCE_2027)
    assert _wpi_compat.alliance() is _ALLIANCE_2027


def test_alliance_resolves_again_once_its_owner_takes_other_bases(wpilib_year):
    module = wpilib_year("2026")

    class Old:
        pass

    class New:
        get_alliance = staticmethod(lambda: _ALLIANCE_2027)

    class DriverStation(Old):
        getAlliance = staticmethod(lambda: _ALLIANCE_2026)

    module.DriverStation = DriverStation
    assert _wpi_compat.alliance() is _ALLIANCE_2026
    DriverStation.__bases__ = (New,)
    assert _wpi_compat.alliance() is _ALLIANCE_2027
