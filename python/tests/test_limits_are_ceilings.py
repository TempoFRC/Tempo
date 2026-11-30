"""a stated limit rises to the drivetrain's ceiling and no further, against
``limitsAreCeilings.json``, which Java, C++ and the core replay too."""

import json
import math
from pathlib import Path

import pytest

from .conftest import requires_native

_FIXTURE = (Path(__file__).parent.parent.parent / "tests" / "fixtures" / "api"
            / "limitsAreCeilings.json")


def _table() -> dict:
    return json.loads(_FIXTURE.read_text(encoding="utf-8"))


def _config(table: dict, case: dict):
    from tempo import (BumperConfigs, TempoConfig, MeasuredConfigs, MecanumConfigs,
                       ModuleConfigs, LimitsConfigs, TrajectoryConstraints)
    from ._robotpy import kraken_x60_foc
    motor = kraken_x60_foc
    drive = dict(table["drivetrain"], **case.get("drive", {}))
    width, length = drive["frameWidthLength"]
    config = (TempoConfig().with_frame(width, length)
              .with_bumpers(BumperConfigs().thickness(drive["bumpersM"])))
    limits = LimitsConfigs()
    if case["drivetrain"] == "swerve":
        module = (ModuleConfigs().wheel_radius(drive["wheelRadiusM"])
                  .top_speed(drive["speedAt12VMps"]).cof(drive["wheelCof"]).motor(motor(1))
                  .ratio(drive["gearReduction"]).stator_current_limit(drive["currentLimitA"])
                  .motor_count(drive["motorCount"]))
        config.with_module(module).with_mass(drive["massKg"]).with_module_offsets(
            *[tuple(o) for o in drive["moduleOffsets"]])
        velocity, acceleration = case.get("angular", [0.0, 0.0])
        if velocity:
            limits.max_angular_velocity(velocity)
        if acceleration:
            limits.max_angular_acceleration(acceleration)
    else:
        config.with_mecanum(MecanumConfigs())
    stated = case.get("trajectory")
    if stated and "angularVelocity" in stated:
        # turn limits inside a whole constraint set stay in that set on any drivetrain
        limits = LimitsConfigs.of(TrajectoryConstraints(
            stated["velocity"], stated["acceleration"],
            stated.get("centripetal", stated["acceleration"]), 0.0, 0.0, 0.0,
            stated["angularVelocity"], stated["angularAcceleration"]))
    elif stated:
        limits.max_velocity(stated["velocity"])
        for key, setter in (("acceleration", "max_acceleration"),
                            ("centripetal", "max_centripetal")):
            if key in stated:
                getattr(limits, setter)(stated[key])
    if "trajectoryOf" in case:
        limits = LimitsConfigs.of(TrajectoryConstraints(*case["trajectoryOf"]))
    config.with_limits(limits)
    measured = case.get("measured")
    if measured:
        floor = MeasuredConfigs()
        if "maxVelocityMps" in measured:
            floor.max_velocity(measured["maxVelocityMps"])
        if "maxAccelerationMps2" in measured:
            floor.max_acceleration(measured["maxAccelerationMps2"])
        config.with_measured(floor)
    return config._resolved()


@requires_native
def test_stated_limits_rise_to_the_drivetrains_ceilings_and_no_further():
    pytest.importorskip("wpimath")
    from tempo import _angular_defaults
    from tempo._route_config import config_handle, within_drivetrain
    from tempo.speed import Speed
    table = _table()
    for case in table["cases"]:
        config = _config(table, case)
        full = Speed.FULL.of(config)
        actual = (full.max_velocity_mps, full.max_acceleration_mps2, full.max_centripetal_mps2,
                  full.max_angular_velocity_rad_s, full.max_angular_acceleration_rad_s2)
        expected = case["expected"]
        for which, want in enumerate(expected["full"]):
            assert actual[which] == pytest.approx(want, rel=1e-12, abs=0.0), \
                (case["name"], which)
        angular = (_angular_defaults.velocity_radps(config),
                   _angular_defaults.acceleration_radps2(config))
        ceilings = config_handle(config).angular_ceilings()
        for which in range(2):
            assert angular[which] == pytest.approx(expected["angular"][which], rel=1e-12,
                                                   abs=0.0), (case["name"], which)
            want = expected["angularCeilings"][which]
            assert ceilings[which] == (math.inf if want is None else
                                       pytest.approx(want, rel=1e-12, abs=0.0)), \
                (case["name"], which)
        command = config_handle(config).command_ceilings()
        if expected["commandCeilings"] is None:
            assert command is None, case["name"]
        else:
            assert command == pytest.approx(expected["commandCeilings"], rel=1e-12,
                                            abs=0.0), case["name"]
        # a standalone replanner takes the same limits a route plans with
        within, robot = within_drivetrain(config)
        assert (within.max_velocity_mps, within.max_acceleration_mps2,
                within.max_centripetal_mps2) == pytest.approx(actual[:3], rel=1e-12,
                                                              abs=0.0), case["name"]
        for which, stated in enumerate((config.max_angular_velocity_radps,
                                        config.max_angular_acceleration_radps2)):
            if stated > 0.0:
                assert robot[which] == pytest.approx(expected["angular"][which], rel=1e-12,
                                                     abs=0.0), (case["name"], which)
