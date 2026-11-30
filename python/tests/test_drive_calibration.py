"""Drivetrain-loss calibration warnings for a supplied 12 V wheel speed.

The expected sentences are the ones the Java, C++ and editor surfaces produce for
the same hardware, so a divergence in any of the four shows up here.

requires robotpy (wpimath DCMotor); skipped if not installed.
"""

from __future__ import annotations

import pytest

pytest.importorskip("wpimath")
from ._robotpy import DCMotor, kraken_x60  # noqa: E402

from tempo._wpi_compat import (  # noqa: E402
    MOTOR_FREE_SPEED, drive_calibration_warning, motor_with_reduction, resolve,
)
from tempo.config import (  # noqa: E402
    _DifferentialSide, _DifferentialSpec, _ModuleSpec,
)
from tempo.swerve_modules import SwerveModules  # noqa: E402


# Kraken X60 behind the SDS MK4i L2 reduction on a 2.25-inch wheel: a 5.31976 m/s model
# free speed, so 4.5 m/s is a 15.4% deficit that no gearbox efficiency explains.
_MK4I_RADIUS_M = 0.05715


def _mk4i_l2():
    return motor_with_reduction(kraken_x60(1), 6.75)


CEILING_WARNING = (
    "[Tempo] WARNING: drive module: the supplied 12 V drive speed 4.500 m/s infers 58.09 A of"
    " drivetrain loss from the 80.00 A drive current budget, 72.6% of it, and leaves 21.91 A to"
    " accelerate with near that speed. A measured 12 V speed leaves the loss below 70% of the"
    " budget; a larger"
    " share is an operating speed cap supplied where a measurement belongs. Measure the wheel"
    " surface speed at 12 V, and cap path speed with the trajectory velocity limit instead.")

FREE_SPEED_WARNING = (
    "[Tempo] WARNING: drive module: the supplied 12 V drive speed 5.500 m/s is at or above the"
    " motor model's free speed 5.320 m/s, so the calibrated drivetrain loss falls to 0.00 A and"
    " the derived acceleration is optimistic. Check the motor type, gearing and wheel radius.")


def test_an_operating_ceiling_supplied_as_a_measurement_names_speed_budget_and_loss(capsys):
    assert drive_calibration_warning(
        "drive module", _mk4i_l2(), 80, 4.5, _MK4I_RADIUS_M) == CEILING_WARNING
    module = _ModuleSpec(_MK4I_RADIUS_M, 4.5, 1.1, _mk4i_l2(), 80, 1)
    # warning severity: the arithmetic is unchanged and the constraints still derive.
    assert module.derive_constraints(56.7, 4).max_acceleration_mps2 > 0
    assert CEILING_WARNING in capsys.readouterr().err


def test_a_measured_speed_leaves_the_loss_under_seventy_percent_of_the_budget(capsys):
    motor = motor_with_reduction(kraken_x60(1), 5.143)
    # 5.45 m/s is 7.1% under this gearbox's 5.86414 m/s free speed: 27.71 A of loss,
    # 69.3% of a 40 A budget and 23.1% of a 120 A budget.
    assert drive_calibration_warning("drive module", motor, 40, 5.45, 0.048) is None
    assert drive_calibration_warning("drive module", motor, 120, 5.45, 0.048) is None
    _ModuleSpec(0.048, 5.45, 1.2, motor, 120, 1).derive_constraints(75, 4)
    assert capsys.readouterr().err == ""


def test_a_speed_above_the_model_free_speed_warns_without_raising():
    assert drive_calibration_warning(
        "drive module", _mk4i_l2(), 80, 5.5, _MK4I_RADIUS_M) == FREE_SPEED_WARNING
    # the free speed itself is the model's own estimate, and generated source carries it
    # rounded, so it is not a claim about a drivetrain. A speed genuinely above it is.
    free_speed_mps = resolve(_mk4i_l2(), *MOTOR_FREE_SPEED) * _MK4I_RADIUS_M
    assert drive_calibration_warning(
        "drive module", _mk4i_l2(), 80, free_speed_mps, _MK4I_RADIUS_M) is None
    assert drive_calibration_warning(
        "drive module", _mk4i_l2(), 80, free_speed_mps * 1.001, _MK4I_RADIUS_M) is not None
    module = _ModuleSpec(_MK4I_RADIUS_M, 5.5, 1.1, _mk4i_l2(), 80, 1)
    assert module.derive_constraints(56.7, 4).max_velocity_mps == 5.5


def test_a_preset_speed_estimate_carries_no_supplied_claim_to_report(capsys):
    preset = SwerveModules.SDS.MK4i(SwerveModules.SdsMk4iGear.L2, kraken_x60(1), 80.0)
    assert preset.max_drive_speed_mps == pytest.approx(
        resolve(preset.drive_motor, *MOTOR_FREE_SPEED) * preset.wheel_radius_m)
    preset.derive_constraints(56.7, 4)
    assert capsys.readouterr().err == ""
    assert drive_calibration_warning(
        "drive module", preset.drive_motor, preset.drive_current_limit_a,
        preset.max_drive_speed_mps, preset.wheel_radius_m) is None


def test_a_loss_taking_the_whole_budget_warns_and_still_raises():
    motor = motor_with_reduction(kraken_x60(1), 5.143)
    assert drive_calibration_warning("drive module", motor, 10, 5.45, 0.048) is not None
    with pytest.raises(ValueError):
        _ModuleSpec(0.048, 5.45, 1.2, motor, 10, 1).derive_constraints(75, 4)


def test_each_differential_gearbox_reports_under_its_own_name(capsys):
    side = _DifferentialSide(_mk4i_l2(), 1, _MK4I_RADIUS_M, 80)
    _DifferentialSpec(side, side, 4.5, 0.6, 1.1).derive_constraints(56.7)
    reported = capsys.readouterr().err
    assert CEILING_WARNING.replace("drive module", "left gearbox") in reported
    assert CEILING_WARNING.replace("drive module", "right gearbox") in reported


def test_a_torque_only_motor_model_carries_no_loss_to_judge():
    class TorqueOnly:
        def torque(self, current_a: float) -> float:
            return current_a * 0.02

    assert drive_calibration_warning("drive module", TorqueOnly(), 80, 4.5, _MK4I_RADIUS_M) is None


def test_shared_drive_model_fixture():
    import json
    from pathlib import Path
    from tempo._wpi_compat import net_motor_wheel_torque

    fixture = json.loads((Path(__file__).parents[2] / "tests/fixtures/api/driveModel.json").read_text())
    m = fixture["motor"]
    motor = DCMotor(m["nominalVoltage"], m["stallTorque"], m["stallCurrent"],
                    m["freeCurrent"], m["freeSpeed"], 1)
    for case in fixture["cases"]:
        assert net_motor_wheel_torque(motor, case["current"], case["count"], case["speed"],
                                     case["radius"], case["fraction"]) == pytest.approx(case["netTorque"], abs=1e-12)
        warning = drive_calibration_warning("drive", motor, case["current"], case["speed"], case["radius"])
        code = 0 if warning is None else 1 if "at or above" in warning else 2
        assert code == case["warningCode"], case
