"""the installed RobotPy's wpimath DCMotor against the line of
``tests/fixtures/api/motorPresets.json`` for its WPILib release, the table Java's
DCMotor and C++'s presets check too. Mirrors the Java ``MotorPresetsFixtureTest``."""

import json
from importlib.metadata import version
from pathlib import Path

import pytest

pytest.importorskip("wpimath")

from tempo import _wpilib_version  # noqa: E402

from ._robotpy import DCMotor  # noqa: E402

_TABLE = Path(__file__).parent.parent.parent / "tests" / "fixtures" / "api" / "motorPresets.json"

# the table's names, with RobotPy 2026's spelling of each factory.
_FACTORIES = {
    "kraken_x60": "krakenX60", "kraken_x60_foc": "krakenX60FOC", "falcon500": "falcon500",
    "falcon500_foc": "falcon500FOC", "neo": "NEO", "neo_vortex": "neoVortex", "cim": "CIM",
    "mini_cim": "miniCIM",
}

# RobotPy numbers its betas apart from the WPILib release each one wraps.
_WRAPPED_RELEASES = {"2027.1.0-beta-1": "2027.1-1.0-beta"}


def _field(motor, camel: str, snake: str) -> float:
    return float(getattr(motor, snake) if hasattr(motor, snake) else getattr(motor, camel))


def test_dcmotor_matches_the_table_for_this_robotpy():
    running = _wpilib_version.parse(version("wpilib"))
    assert running is not None
    key = "2026" if running.year == 2026 else running.release()
    key = _WRAPPED_RELEASES.get(key, key)
    lines = json.loads(_TABLE.read_text(encoding="utf-8"))["lines"]
    if key not in lines:
        pytest.skip(f"motorPresets.json has no line for WPILib {key}")
    line = lines[key]
    assert set(line) == set(_FACTORIES)
    for name, camel in _FACTORIES.items():
        factory = getattr(DCMotor, name, None) or getattr(DCMotor, camel)
        motor = factory(1)
        got = [_field(motor, "nominalVoltage", "nominal_voltage"), _field(motor, "stallTorque", "stall_torque"),
               _field(motor, "stallCurrent", "stall_current"), _field(motor, "freeCurrent", "free_current"),
               _field(motor, "freeSpeed", "free_speed")]
        assert got == pytest.approx(line[name], rel=1e-12), name
