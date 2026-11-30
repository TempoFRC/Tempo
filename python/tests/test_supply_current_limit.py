"""a supply current limit reaches the core's drive model and moves no limit from
rest, against ``supplyCurrentLimit.json``, which Java, C++ and the core replay too."""

import json
import math
from pathlib import Path

import pytest

from .conftest import requires_native

_FIXTURE = (Path(__file__).parent.parent.parent / "tests" / "fixtures" / "api"
            / "supplyCurrentLimit.json")


def _table() -> dict:
    return json.loads(_FIXTURE.read_text(encoding="utf-8"))


def _module(drive: dict):
    from tempo import ModuleConfigs
    from ._robotpy import DCMotor
    motor = getattr(DCMotor, "krakenX60FOC", None) or getattr(DCMotor, "kraken_x60_foc")
    return (ModuleConfigs().wheel_radius(drive["wheelRadiusM"])
            .top_speed(drive["speedAt12VMps"]).cof(drive["wheelCof"]).motor(motor(1))
            .ratio(drive["gearReduction"]).stator_current_limit(drive["currentLimitA"])
            .motor_count(drive["motorCount"]))


def _robot(drive: dict, module):
    from tempo import TempoConfig
    return (TempoConfig().with_module(module).with_mass(drive["massKg"])
            .with_module_offsets(*[tuple(o) for o in drive["moduleOffsets"]]))._resolved()


def _full(config) -> tuple:
    from tempo.speed import Speed
    full = Speed.FULL.of(config)
    return (full.max_velocity_mps, full.max_acceleration_mps2, full.max_centripetal_mps2,
            full.max_angular_velocity_rad_s, full.max_angular_acceleration_rad_s2)


@requires_native
def test_a_supply_limit_reaches_the_drive_model_and_moves_no_limit_from_rest():
    pytest.importorskip("wpimath")
    from tempo._route_config import config_blob
    table = _table()
    drive = table["drivetrain"]
    plain = _full(_robot(drive, _module(drive)))
    for case in table["cases"]:
        name = case["name"]
        module = _module(drive)
        if "supplyCurrentLimitA" in case:
            module = module.supply_current_limit(case["supplyCurrentLimitA"])
            assert module.supply_current_limit_a == case["supplyCurrentLimitA"], name
        else:
            assert module.supply_current_limit_a is None, name
        config = _robot(drive, module)
        blob, _ = config_blob(config)
        group = json.loads(blob)["physics"]["groups"][0]
        expected = case["expected"]["supplyCurrent"]
        if expected is None:
            assert "supplyCurrent" not in group, name
        else:
            assert group["supplyCurrent"] == expected, name
        assert _full(config) == plain, name


@requires_native
def test_a_supply_limit_survives_every_other_override_and_refuses_a_non_positive_value():
    pytest.importorskip("wpimath")
    table = _table()
    module = _module(table["drivetrain"]).supply_current_limit(50.0)
    changed = (module.stator_current_limit(80).cof(1.2).wheel_radius(0.05).top_speed(4.0)
               .motor_count(2))
    assert changed.supply_current_limit_a == 50.0
    for rejected in table["rejected"]:
        amps = float(rejected)
        assert not (math.isfinite(amps) and amps > 0)
        with pytest.raises(ValueError):
            module.supply_current_limit(amps)
