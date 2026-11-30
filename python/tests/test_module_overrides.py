"""Changing a module preset, including its gearing and speed semantics."""

from dataclasses import dataclass
import enum
import itertools
import json
import math
from pathlib import Path
import typing

import pytest

from tempo import ModuleConfigs, RobotFootprint, SwerveModules, TempoConfig, WheelTread

from .conftest import config_refusal


@dataclass(frozen=True)
class Motor:
    free_speed: float = 600.0
    stall_torque: float = 9.0
    stall_current: float = 450.0

    def with_reduction(self, ratio):
        return Motor(self.free_speed / ratio, self.stall_torque * ratio, self.stall_current)

    def torque(self, current):
        return self.stall_torque / self.stall_current * current


def preset():
    return SwerveModules.SDS.MK4i(SwerveModules.SdsMk4iGear.L2, Motor(), 60.0)


@pytest.mark.parametrize("factory", (SwerveModules.SDS.MK5i, SwerveModules.SDS.MK5n))
@pytest.mark.parametrize("gear", tuple(SwerveModules.SdsMk5Gear))
def test_mk5_defaults_to_spike_grip_and_keeps_hardware_overrides(factory, gear):
    module = factory(gear, Motor(), 60)
    assert module.wheel_cof == WheelTread.SPIKE_GRIP.cof() == 1.6
    assert module.derive_constraints(55).max_centripetal_mps2 == pytest.approx(1.6 * 9.81)
    assert module.wheel_radius_m == .0508
    assert module.max_drive_speed_mps == pytest.approx(600 / gear.value * .0508)
    assert factory(gear, Motor(), 60).ratio(5).drive_motor == Motor().with_reduction(5)
    assert factory(gear, Motor(), 60).cof(1.5).wheel_cof == 1.5
    assert factory(gear, Motor(), 60).tread(WheelTread.VEX_GRIP_V2).wheel_cof == 1.916


def test_mk4_family_defaults_to_the_colson_grip():
    modules = (
        SwerveModules.SDS.MK4(SwerveModules.SdsMk4Gear.L2, Motor(), 60),
        SwerveModules.SDS.MK4i(SwerveModules.SdsMk4iGear.L2, Motor(), 60),
        SwerveModules.SDS.MK4c(SwerveModules.SdsMk4cGear.L2_PLUS, Motor(), 60),
        SwerveModules.SDS.MK4n(SwerveModules.SdsMk4nGear.L2_PLUS, Motor(), 60),
    )
    assert [module.wheel_cof for module in modules] == [WheelTread.COLSON.cof()] * 4 == [0.899] * 4


_TABLE = json.loads((Path(__file__).parent.parent.parent / "tests" / "fixtures" / "api"
                     / "swerveModules.json").read_text(encoding="utf-8"))


def test_every_factory_and_gear_matches_the_shared_table():
    """the table Java, C++ and the editor check too; found by introspection, so a preset
    missing from the table fails as surely as one missing from the class."""
    built = {}
    for vendor_name, vendor in vars(SwerveModules).items():
        if vendor_name.startswith("_") or issubclass(vendor, enum.Enum):
            continue
        for factory_name, factory in vars(vendor).items():
            if factory_name.startswith("_"):
                continue
            gear_enum = getattr(SwerveModules, typing.get_type_hints(
                factory, localns={"SwerveModules": SwerveModules})["gear"].__name__)
            gears = {}
            for gear in gear_enum:
                module = factory.__func__(gear, Motor(), 60)
                assert module.max_drive_speed_mps == pytest.approx(
                    600 / gear.value * module.wheel_radius_m)
                gears[gear.name] = (gear.value, module.wheel_radius_m, module.wheel_cof)
            built[(vendor_name, factory_name, gear_enum.__name__)] = gears
    expected = {
        (module["vendor"], module["factory"], module["gearEnum"]): {
            gear["java"]: (gear["ratio"], module["wheelRadiusM"], module["defaultCof"])
            for gear in module["gears"]}
        for module in _TABLE["modules"]}
    assert built == expected
    for key, gears in expected.items():
        assert list(built[key]) == list(gears), key


def test_every_tread_matches_the_shared_table():
    assert [(tread.name, tread.cof()) for tread in WheelTread] == [
        (tread["java"], tread["cof"]) for tread in _TABLE["treads"]]
    for module in _TABLE["modules"]:
        tread = module["defaultTread"]
        assert module["defaultCof"] == (1.0 if tread is None else WheelTread[tread].cof())


@pytest.mark.parametrize("tread, expected", [
    (WheelTread.SPIKE_GRIP, 1.6),
    (WheelTread.VEX_GRIP_V2, 1.916),
    (WheelTread.BLACK_NITRILE, 1.542),
    (WheelTread.SLICK_NEOPRENE, 0.978),
    (WheelTread.COLSON, 0.899),
])
def test_tread_values_and_last_cof_assignment_win(tread, expected):
    assert tread.value == expected
    assert tread.cof() == expected
    assert preset().tread(tread).wheel_cof == expected
    assert preset().tread(tread).cof(1.8).wheel_cof == 1.8
    assert preset().cof(1.8).tread(tread).wheel_cof == expected
    assert preset().wheel_cof == 0.899


def test_every_call_changes_the_module_and_returns_it():
    module = preset()
    for call_on in (lambda m: m.wheel_radius(.05), lambda m: m.cof(1.2),
                    lambda m: m.tread(WheelTread.COLSON), lambda m: m.top_speed(4.0),
                    lambda m: m.motor(Motor()), lambda m: m.motor_count(1),
                    lambda m: m.ratio(6.0), lambda m: m.stator_current_limit(60),
                    lambda m: m.supply_current_limit(40)):
        assert call_on(module) is module


def test_a_change_keeps_the_unrelated_fields():
    base_motor = preset().drive_motor
    updated = (preset().tread(WheelTread.SPIKE_GRIP).wheel_radius(.047)
               .stator_current_limit(80).motor_count(2))
    assert updated.wheel_radius_m == .047
    assert updated.drive_current_limit_a == 80
    assert updated.drive_motor_count == 2
    assert updated.drive_motor == base_motor
    assert updated.max_drive_speed_mps == pytest.approx(600 / 6.75 * .047)


def test_repeated_ratio_replaces_reduction_and_preserves_base_motor():
    updated = preset().ratio(8).ratio(5)
    assert updated.drive_motor == Motor().with_reduction(5)
    assert updated.max_drive_speed_mps == pytest.approx(600 / 5 * .0508)
    module = preset()
    assert module.drive_motor == Motor().with_reduction(6.75)
    assert module.max_drive_speed_mps == pytest.approx(600 / 6.75 * .0508)


@pytest.mark.parametrize("order", tuple(itertools.permutations(("ratio", "wheel_radius", "motor"))))
def test_estimated_speed_hardware_overrides_commute(order):
    replacement = Motor(720, 6, 300)
    values = {"ratio": 5.0, "wheel_radius": .047, "motor": replacement}
    module = preset()
    for name in order:
        module = getattr(module, name)(values[name])
    assert module.drive_motor == replacement.with_reduction(5)
    assert module.max_drive_speed_mps == pytest.approx(720 / 5 * .047)
    assert module.ratio(4).drive_motor == replacement.with_reduction(4)


@pytest.mark.parametrize("explicit_first", (True, False))
def test_explicit_speed_is_independent_of_hardware_override_order(explicit_first):
    module = preset().top_speed(4.2) if explicit_first else preset()
    module = (module.ratio(5).wheel_radius(.045).motor(Motor(720)).stator_current_limit(90)
              .motor_count(2))
    if not explicit_first:
        module = module.top_speed(4.2)
    assert module.max_drive_speed_mps == 4.2
    assert module.ratio(4).wheel_radius(.04).motor(Motor(800)).max_drive_speed_mps == 4.2


def test_a_module_from_nothing_tracks_ratio_but_preserves_explicit_speed():
    module = (ModuleConfigs().wheel_radius(.05).top_speed(4.3).cof(1.1).motor(Motor()).ratio(6)
              .stator_current_limit(60).motor_count(2))
    updated = module.ratio(7).ratio(5).wheel_radius(.04).motor(Motor(720))
    assert updated.max_drive_speed_mps == 4.3
    assert updated.drive_motor == Motor(720).with_reduction(5)
    assert updated.drive_motor_count == 2


def test_a_module_from_nothing_estimates_speed_and_takes_the_unmeasured_grip():
    module = (ModuleConfigs().wheel_radius(.05).motor(Motor()).ratio(6)
              .stator_current_limit(60))
    assert module.max_drive_speed_mps == pytest.approx(600 / 6 * .05)
    assert module.wheel_cof == 1.0
    assert module.drive_motor_count == 1
    assert module.supply_current_limit_a is None


@pytest.mark.parametrize("missing, words", [
    ("wheel_radius", "wheel_radius"), ("motor", "motor"), ("ratio", "ratio"),
    ("stator_current_limit", "stator_current_limit"),
])
def test_a_module_reports_what_it_is_missing_when_resolved(missing, words):
    module = ModuleConfigs()
    for name, value in (("wheel_radius", .05), ("motor", Motor()), ("ratio", 6),
                        ("stator_current_limit", 60)):
        if name != missing:
            getattr(module, name)(value)
    config = (TempoConfig().with_module(module).with_mass(55)
              .with_module_offsets((.3, .3), (.3, -.3), (-.3, .3), (-.3, -.3))
              .with_footprint(RobotFootprint.square(.8)))
    with pytest.raises(ValueError) as refused:
        config._resolved()
    assert str(refused.value) == config_refusal("moduleIncomplete", missing=words)
    with pytest.raises(ValueError) as refused:
        ModuleConfigs().derive_constraints(55)
    assert str(refused.value) == config_refusal(
        "moduleIncomplete", missing="wheel_radius, motor, ratio, stator_current_limit")


def test_motor_and_ratio_validate_on_their_own_call():
    with pytest.raises(ValueError, match="driveRatio"):
        preset().ratio(0)
    with pytest.raises(TypeError, match="base_motor"):
        preset().motor(None)


@pytest.mark.parametrize("factory, gear", [
    (SwerveModules.SDS.MK5n, SwerveModules.SdsMk5Gear.R2),
    (SwerveModules.SDS.MK4i, SwerveModules.SdsMk4iGear.L3),
    (SwerveModules.WCP.SwerveX, SwerveModules.WcpSwerveXGear.X2_11T),
    (SwerveModules.REV.MaxSwerve, next(iter(SwerveModules.RevMaxSwerveGear))),
    (SwerveModules.TTB.ThriftySwerve, SwerveModules.ThriftySwerveGear.T13_16),
])
def test_a_presets_fourth_argument_is_the_supply_limit(factory, gear):
    assert factory(gear, Motor(), 80).supply_current_limit_a is None
    fourth = factory(gear, Motor(), 80, 60)
    called = factory(gear, Motor(), 80).supply_current_limit(60)
    assert fourth.supply_current_limit_a == called.supply_current_limit_a == 60
    assert fourth._spec() == called._spec()
    assert factory(gear, Motor(), 80, supply_limit=55).supply_current_limit_a == 55
    with pytest.raises(ValueError, match="supply_current_limit_a"):
        factory(gear, Motor(), 80, -1)


@pytest.mark.parametrize("name", ("cof", "ratio", "wheel_radius", "top_speed",
                                  "stator_current_limit", "supply_current_limit"))
@pytest.mark.parametrize("value", (0, -1, math.nan, math.inf, -math.inf))
def test_scalar_overrides_require_finite_positive_values(name, value):
    with pytest.raises(ValueError):
        getattr(preset(), name)(value)


@pytest.mark.parametrize("value", (0, -1, 1.5, math.nan))
def test_motor_count_requires_positive_integer(value):
    with pytest.raises(ValueError, match="drive_motor_count"):
        preset().motor_count(value)


@pytest.mark.parametrize("value", (0, -1, math.nan, math.inf, -math.inf))
def test_ratio_is_validated(value):
    with pytest.raises(ValueError, match="driveRatio"):
        ModuleConfigs().ratio(value)


def test_invalid_tread_and_motor_fail_clearly():
    with pytest.raises(TypeError, match="WheelTread"):
        preset().tread(1.6)
    with pytest.raises(TypeError, match="base_motor"):
        preset().motor(None)


def test_overrides_reach_derived_limits_and_built_config():
    module = preset().tread(WheelTread.SPIKE_GRIP).stator_current_limit(150).motor_count(2)
    limits = module.derive_constraints(55)
    assert limits.max_acceleration_mps2 == pytest.approx(1.6 * 9.81)
    assert limits.max_centripetal_mps2 == pytest.approx(1.6 * 9.81)
    config = (TempoConfig().with_module(module).with_mass(55)
              .with_module_offsets((.3, .3), (.3, -.3), (-.3, .3), (-.3, -.3))
              .with_footprint(RobotFootprint.square(.8)))._resolved()
    assert config.module_config == module._spec()
    assert config.constraints == limits
    torque_limited = module.stator_current_limit(10).derive_constraints(55)
    assert torque_limited.max_acceleration_mps2 < limits.max_acceleration_mps2
    assert torque_limited.max_centripetal_mps2 == limits.max_centripetal_mps2


def test_robotpy_motor_override_uses_compatible_reduction_and_speed():
    pytest.importorskip("wpimath")
    from ._robotpy import DCMotor, call
    from tempo._wpi_compat import MOTOR_FREE_SPEED, resolve

    base = call(DCMotor, "krakenX60FOC", 1)
    module = SwerveModules.SDS.MK4i(SwerveModules.SdsMk4iGear.L2, base, 60)
    replacement = call(DCMotor, "NEO", 1)
    updated = module.ratio(5).motor(replacement).wheel_radius(.04)
    assert updated.max_drive_speed_mps == pytest.approx(float(resolve(replacement, *MOTOR_FREE_SPEED)) / 5 * .04)
    assert updated.drive_wheel_torque_nm() == pytest.approx(replacement.torque(60) * 5)
