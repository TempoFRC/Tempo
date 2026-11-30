"""measured limits take the drive model's place in the configuration the core
reads: in the speed levels, the angular caps and the follower latency, with a
stated limit kept as a ceiling. Mirrors the Java ``MeasuredConfigsTest``."""

from __future__ import annotations

import json
from pathlib import Path
import math

import pytest

from tempo import _route_config
from tempo.config import (LimitsConfigs, MeasuredConfigs, ModuleConfigs, RobotFootprint,
                          TempoConfig)

from .conftest import requires_native


class _Motor:
    """duck-typed DCMotor: wheel-side torque = stall torque * reduction."""

    def __init__(self, stall_torque_nm: float = 7.09, reduction: float = 1.0):
        self._stall = stall_torque_nm
        self._reduction = reduction

    def withReduction(self, ratio: float) -> "_Motor":
        return _Motor(self._stall, self._reduction * ratio)

    def torque(self, _current_a: float) -> float:
        return self._stall * self._reduction


@pytest.fixture(autouse=True)
def _fresh_handles():
    _route_config.forget_for_testing()
    yield
    _route_config.forget_for_testing()


def _robot(latency_s=None) -> TempoConfig:
    module = (ModuleConfigs().wheel_radius(0.0508).top_speed(4.5).cof(1.1).motor(_Motor())
              .ratio(6.75).stator_current_limit(60.0))
    config = (TempoConfig().with_module(module).with_mass(55.0)
              .with_module_offsets((0.3, 0.3), (0.3, -0.3), (-0.3, 0.3), (-0.3, -0.3))
              .with_footprint(RobotFootprint.circle(0.45)))
    return config if latency_s is None else config.with_lag(latency_s)


def _measured(velocity: float, acceleration: float) -> MeasuredConfigs:
    return (MeasuredConfigs()
            .max_velocity(velocity).max_acceleration(acceleration)
            .max_deceleration(acceleration + 1)
            .max_angular_velocity(9.0).max_angular_acceleration(21.0)
            .lag(0.045).steering_lag(0.031)
            .turning_at(0.8, 7.0, 20.0).turning_at(1.7, 4.5, 15.0))


def test_the_saved_json_reads_back():
    limits = MeasuredConfigs.from_json(json.dumps(
        {**_measured(3.4, 6.6).to_json(), "wheelRadiusM": 0.0495}))
    assert limits.wheel_radius_m == 0.0495
    assert limits.to_json()["wheelRadiusM"] == 0.0495
    assert not hasattr(MeasuredConfigs, "wheel_radius")
    result = json.dumps({"schema": "tempo.calibration/v1", "measured": limits.to_json()})
    read = MeasuredConfigs.from_json(result)
    assert read.to_json() == limits.to_json()
    assert read == limits
    assert read.turning_points[1] == (1.7, 4.5, 15.0)
    assert read.planning_acceleration_mps2 == 6.6
    assert read.lag_s == 0.045
    assert read.steering_lag_s == 0.031
    assert math.isnan(MeasuredConfigs().steering_lag_s)
    assert not MeasuredConfigs().steering_lag(0.0).is_empty()
    # a steering lag of zero is a value: written, and read back as zero
    at_once = MeasuredConfigs().lag(0.045).steering_lag(0.0)
    assert at_once.to_json()["steeringLagS"] == 0.0
    read_at_once = MeasuredConfigs.from_json(
        json.dumps({"schema": "tempo.calibration/v1", "measured": at_once.to_json()}))
    assert read_at_once.steering_lag_s == 0.0
    assert read_at_once.lag_s == 0.045
    assert MeasuredConfigs().is_empty()
    assert math.isnan(MeasuredConfigs().max_velocity_mps)
    assert MeasuredConfigs.from_json(json.dumps(limits.to_json())) == limits


def test_the_acceleration_curve_reads_back_and_gives_the_acceleration_from_rest():
    curve = (MeasuredConfigs()
             .acceleration_at(2.0, 5.5).acceleration_at(0.8, 7.0).acceleration_at(3.4, 0.0))
    assert curve.acceleration_points[1] == (0.8, 7.0)
    assert curve.planning_acceleration_mps2 == 7.0
    assert curve.max_deceleration(6.0).planning_acceleration_mps2 == 6.0
    read = MeasuredConfigs.from_json(json.dumps(curve.to_json()))
    assert read == curve
    assert not read.is_empty()
    with pytest.raises(ValueError, match="an acceleration point needs"):
        MeasuredConfigs().acceleration_at(1.0, -2.0)


def test_a_config_refuses_a_curve_whose_slowest_point_has_no_acceleration():
    curve = MeasuredConfigs().acceleration_at(1.0, 2.0).acceleration_at(0.0, 0.0)
    with pytest.raises(ValueError, match="measured.acceleration: the slowest point needs a "
                                         "positive acceleration"):
        _robot().with_measured(curve)
    with pytest.raises(ValueError):
        MeasuredConfigs.from_json(json.dumps(curve.to_json()))


def test_a_value_that_is_not_a_limit_raises():
    with pytest.raises(ValueError, match="a measured top speed must be finite and positive"):
        MeasuredConfigs().max_velocity(-1)
    with pytest.raises(ValueError):
        MeasuredConfigs().max_angular_acceleration(math.nan)
    with pytest.raises(ValueError, match="a measured lag must be finite and not negative"):
        MeasuredConfigs().lag(-0.01)
    with pytest.raises(ValueError,
                       match="a measured steering lag must be finite and not negative"):
        MeasuredConfigs().steering_lag(-0.01)
    with pytest.raises(ValueError):
        MeasuredConfigs().turning_at(1.0, 2.0, 0.0)


def test_saved_reads_the_saved_file_and_says_when_there_is_none(tmp_path, capsys):
    file = tmp_path / "calibration.json"
    MeasuredConfigs.saved_file_for_testing(file)
    try:
        assert MeasuredConfigs.saved_file() == file
        assert MeasuredConfigs.saved().is_empty()
        assert "no saved calibration in" in capsys.readouterr().err
        file.write_text(json.dumps({"measured": _measured(3.4, 6.6).to_json()}))
        assert MeasuredConfigs.saved() == _measured(3.4, 6.6)
    finally:
        MeasuredConfigs.saved_file_for_testing(None)
    assert MeasuredConfigs.saved_file().parts[-2:] == ("tempo", "calibration.json")


_WHOLE = json.dumps({"schema": "tempo.calibration/v1",
                     "measured": {"maxVelocityMps": 4.1, "maxAccelerationMps2": 6.0}})
_DAMAGED = ["", _WHOLE[:len(_WHOLE) // 2], "\x00\x00\x00\x00",
            '{"measured":{"maxVelocityMps":0.0}}', "[]", '{"measured":5}']


@pytest.mark.parametrize("damaged", _DAMAGED)
def test_a_damaged_saved_file_is_ignored_with_one_warning(tmp_path, capsys, damaged):
    file = tmp_path / "calibration.json"
    file.write_text(damaged)
    MeasuredConfigs.saved_file_for_testing(file)
    try:
        assert MeasuredConfigs.saved().is_empty()
        printed = capsys.readouterr().err
        assert printed.startswith(
            f"[Tempo] ignored the saved calibration in {file}: it cannot be read ("), printed
        assert "Run the calibration again" in printed
        assert len(printed.splitlines()) == 1, printed
        file.write_text(_WHOLE)
        assert MeasuredConfigs.saved().max_velocity_mps == 4.1
        assert capsys.readouterr().err == ""
    finally:
        MeasuredConfigs.saved_file_for_testing(None)


_SAVED_CASES = json.loads((Path(__file__).resolve().parents[2]
                           / "tests/fixtures/api/savedCalibration.json").read_text())["cases"]


@pytest.mark.parametrize("case", _SAVED_CASES, ids=lambda case: case["name"])
def test_the_shared_saved_calibration_cases_are_decided_as_recorded(tmp_path, capsys, case):
    """what loads, and what saved() skips on the robot with a warning."""
    if case["valid"]:
        MeasuredConfigs.from_json(case["text"])
    else:
        with pytest.raises(Exception):
            MeasuredConfigs.from_json(case["text"])
    file = tmp_path / "calibration.json"
    file.write_text(case["text"])
    MeasuredConfigs.saved_file_for_testing(file)
    try:
        limits = MeasuredConfigs.saved()
    finally:
        MeasuredConfigs.saved_file_for_testing(None)
    printed = capsys.readouterr().err
    assert len(printed.splitlines()) == (0 if case["valid"] else 1), printed
    if not case["valid"]:
        assert limits.is_empty()
        assert printed.startswith(f"[Tempo] ignored the saved calibration in {file}"), printed


def _robot_directories(monkeypatch, tmp_path):
    """the operating and deploy directories under ``tmp_path``; the saved file
    and the deploy copy."""
    from tempo import _pack_selection, _wpi_compat
    monkeypatch.setattr(_wpi_compat, "operating_directory_or_none", lambda: tmp_path / "home")
    monkeypatch.setattr(_pack_selection, "deploy_directory", lambda: tmp_path / "deploy")
    for directory in ("home", "deploy"):
        (tmp_path / directory / "tempo").mkdir(parents=True)
    return (tmp_path / "home" / "tempo" / "calibration.json",
            tmp_path / "deploy" / "tempo" / "calibration.json")


@pytest.mark.parametrize("deployed_to, saved_under", [
    ("/home/lvuser/py", "/home/lvuser"),
    ("/home/systemcore/py", "/home/systemcore"),
])
def test_on_a_robot_the_saved_file_is_outside_the_deployed_folder(
        monkeypatch, deployed_to, saved_under):
    # `robotpy deploy` replaces the `py` folder; Java and C++ save beside it
    from pathlib import Path
    from tempo import _wpi_compat
    monkeypatch.setattr(_wpi_compat, "operating_directory_or_none", lambda: deployed_to)
    monkeypatch.setattr(_wpi_compat, "is_real", lambda: True)
    assert MeasuredConfigs.saved_file() == Path(saved_under, "tempo", "calibration.json")


def test_in_simulation_the_saved_file_is_beside_robot_py(monkeypatch, tmp_path):
    from tempo import _wpi_compat
    project = tmp_path / "py"
    monkeypatch.setattr(_wpi_compat, "operating_directory_or_none", lambda: str(project))
    monkeypatch.setattr(_wpi_compat, "is_real", lambda: False)
    assert MeasuredConfigs.saved_file() == project / "tempo" / "calibration.json"


def test_a_damaged_saved_file_falls_back_to_the_deploy_copy(tmp_path, capsys, monkeypatch):
    saved, deployed = _robot_directories(monkeypatch, tmp_path)
    assert MeasuredConfigs.saved_file() == saved
    saved.write_text("")
    deployed.write_text(_WHOLE)
    assert MeasuredConfigs.saved().max_velocity_mps == 4.1
    assert f"ignored the saved calibration in {saved}" in capsys.readouterr().err


def test_a_curve_that_starts_at_no_acceleration_falls_back_to_the_deploy_copy(
        tmp_path, capsys, monkeypatch):
    """a file the core would refuse in a config never reaches one."""
    saved, deployed = _robot_directories(monkeypatch, tmp_path)
    saved.write_text('{"measured":{"acceleration":[[0,0],[1,2]]}}')
    deployed.write_text(_WHOLE)
    limits = MeasuredConfigs.saved()
    assert (limits.max_velocity_mps, limits.planning_acceleration_mps2) == (4.1, 6.0)
    assert "the slowest point needs a positive acceleration" in capsys.readouterr().err


def test_a_robot_directory_that_cannot_be_searched_falls_back_to_the_deploy_copy(
        tmp_path, capsys, monkeypatch):
    """before Python 3.14 Path.is_file() raises PermissionError where a
    directory above the file cannot be searched."""
    saved, deployed = _robot_directories(monkeypatch, tmp_path)
    deployed.write_text(_WHOLE)
    is_file = Path.is_file

    def refused(self, *args, **kwargs):
        if self == saved:
            raise PermissionError(13, "Permission denied", str(self))
        return is_file(self, *args, **kwargs)

    monkeypatch.setattr(Path, "is_file", refused)
    assert MeasuredConfigs.saved().max_velocity_mps == 4.1
    printed = capsys.readouterr().err
    assert printed.startswith(f"[Tempo] ignored the saved calibration in {saved}"), printed
    assert "Permission denied" in printed
    assert len(printed.splitlines()) == 1


@pytest.mark.parametrize("damaged", _DAMAGED[:2])
def test_a_damaged_deploy_copy_is_an_error_that_names_the_file(tmp_path, monkeypatch, damaged):
    _, deployed = _robot_directories(monkeypatch, tmp_path)
    deployed.write_text(damaged)
    with pytest.raises(ValueError) as error:
        MeasuredConfigs.saved()
    assert str(error.value).startswith(f"[Tempo] cannot read {deployed}: ")


@requires_native
def test_measured_limits_replace_the_derived_ones_in_either_direction():
    derived = _route_config.config_handle(_robot()._resolved()).speed(0)
    for share in (0.75, 1.1):
        velocity = derived.max_velocity_mps * share
        acceleration = derived.max_acceleration_mps2 * share
        config = _robot().with_measured(_measured(velocity, acceleration))._resolved()
        handle = _route_config.config_handle(config)
        full = handle.speed(0)
        assert full.max_velocity_mps == pytest.approx(velocity, abs=1e-12)
        assert full.max_acceleration_mps2 == pytest.approx(acceleration, abs=1e-12)
        assert handle.angular() == pytest.approx((9.0, 21.0), abs=1e-12)
        assert config.follower_latency_s == 0.045
        assert "measured" in json.loads(handle.blob)
        assert "measured" not in json.loads(_route_config.unmeasured_blob(config)[0])
        # a further call on the config keeps the measured limits
        assert (_robot().with_measured(_measured(velocity, acceleration))
                .with_tolerance(0.04, 0.05).measured_limits) == config.measured_limits


@requires_native
def test_a_stated_limit_stays_a_ceiling_and_a_stated_latency_wins():
    config = (_robot(latency_s=0.02).with_limits(LimitsConfigs().max_velocity(3.0))
              .with_measured(_measured(3.4, 6.6)))._resolved()
    full = _route_config.config_handle(config).speed(0)
    assert full.max_velocity_mps == pytest.approx(3.0, abs=1e-12)
    assert full.max_acceleration_mps2 == pytest.approx(6.6, abs=1e-12)
    assert config.follower_latency_s == pytest.approx(0.02, abs=1e-12)
