"""the freeze-time line for limits above ``Speed.FULL`` and the default angular
limits, against the tables Java and C++ replay too: ``limitsAboveFull.json``
and ``defaultAngularLimits.json``. Mirrors the Java ``LimitsFixtureTest``."""

import json
import math
from pathlib import Path

import pytest

from tempo import _angular_defaults, _limits_check

_FIXTURES = Path(__file__).parent.parent.parent / "tests" / "fixtures" / "api"


def _table(name: str) -> dict:
    return json.loads((_FIXTURES / name).read_text(encoding="utf-8"))


def _number(value) -> float:
    return math.inf if value == "inf" else float(value)


def _points(value):
    return None if value is None else [(float(x), float(y)) for x, y in value]


def test_the_line_for_limits_above_full_matches_the_table():
    for case in _table("limitsAboveFull.json")["cases"]:
        assert _limits_check.line(case["route"], case["full"], case["legs"]) == case["expected"], \
            case["name"]


def test_the_drive_radius_matches_the_table():
    for case in _table("defaultAngularLimits.json")["radius"]:
        robot = case["robotRadius"]
        if case["kind"] == "differential":
            radius = 0.0
        elif case["kind"] == "mecanum":
            radius = _angular_defaults.mecanum_radius_m(
                case["mecanumTurnRadius"], _points(case["vertices"]), robot)
        else:
            radius = _angular_defaults.swerve_radius_m(_points(case["moduleOffsets"]), robot)
        assert radius == pytest.approx(case["expected"], rel=1e-12, abs=0.0), case["name"]


def test_the_default_angular_acceleration_matches_the_table():
    for case in _table("defaultAngularLimits.json")["acceleration"]:
        actual = _angular_defaults.default_acceleration_radps2(
            case["kind"], _points(case["moduleOffsets"]), _points(case["vertices"]),
            None if case["frame"] is None else list(case["frame"]) + list(case["bumpers"] or []),
            case["mecanumTurnRadius"], case["robotRadius"], case["acceleration"])
        assert actual == pytest.approx(case["expected"], rel=1e-12, abs=0.0), case["name"]


def test_the_default_angular_limits_match_the_table():
    for case in _table("defaultAngularLimits.json")["limits"]:
        derived = (_angular_defaults.caps(case["radius"], case["velocity"], 0.0)[0],
                   case["derivedAcceleration"])
        for which in range(2):
            actual = _angular_defaults.effective(_number(case["stated"][which]), derived[which])
            assert actual == pytest.approx(case["expected"][which], rel=1e-12, abs=0.0), \
                (case["name"], which)


def test_a_robot_config_runs_under_the_table_s_angular_limits():
    pytest.importorskip("wpimath")
    from tempo import BumperConfigs, SwerveModules, TempoConfig
    from ._robotpy import kraken_x60_foc
    motor = kraken_x60_foc
    for case in _table("defaultAngularLimits.json")["configs"]:
        width, length = case["frameWidthLength"]
        config = (TempoConfig()
                  .with_module(SwerveModules.SDS.MK4i(SwerveModules.SdsMk4iGear.L2, motor(1),
                                                      case["currentLimitA"]))
                  .with_mass(case["massKg"])
                  .with_module_offsets(*[tuple(o) for o in case["moduleOffsets"]])
                  .with_frame(width, length)
                  .with_bumpers(BumperConfigs().thickness(case["bumpersM"])))._resolved()
        actual = (_angular_defaults.velocity_radps(config),
                  _angular_defaults.acceleration_radps2(config))
        for which in range(2):
            assert actual[which] == pytest.approx(case["expected"][which], rel=1e-12, abs=0.0), \
                (case["name"], which)
