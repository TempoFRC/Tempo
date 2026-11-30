"""ReplanSettings.mode as tests/fixtures/api/replanMode.json gives it for every
binding: the default, each mode's native code and route JSON spelling, and the
mode carried through every copy and through a leg's own replanning config. The
Python mirror of Java's ReplanModeTest."""

from __future__ import annotations

import contextlib
import json
from pathlib import Path

import pytest

from tempo import Alliance, ReplanMode, ReplanSettings, Tempo
from tempo._geometry import _Point, _Pose
from tempo._route_serializer import _replan_obj
from tempo._structs import CReplanSettings
from tempo.config import (
    ModuleConfigs, RobotFootprint, Sensitivity, TempoConfig, ReplanningConfigs,
)

_FIXTURE = json.loads(
    (Path(__file__).resolve().parents[2] / "tests/fixtures/api/replanMode.json").read_text())

_PACK = (
    '[meta]\nname="P"\nyear=2026\nversion=1\n\n'
    '[field]\nlengthM=20.0\nwidthM=20.0\norigin="alwaysBlue"\nsymmetry="none"\n'
)

_ROBOT_RADIUS_M = 0.9


class _FakeMotor:
    def __init__(self, stall_torque_nm: float = 7.09, reduction: float = 1.0):
        self._stall = stall_torque_nm
        self._reduction = reduction

    def withReduction(self, ratio: float) -> "_FakeMotor":
        return _FakeMotor(self._stall, self._reduction * ratio)

    def torque(self, _current_a: float) -> float:
        return self._stall * self._reduction


def _config(replanning: ReplanningConfigs) -> TempoConfig:
    module = (ModuleConfigs().wheel_radius(0.0508).top_speed(4.5).cof(1.1).motor(_FakeMotor())
              .ratio(6.75).stator_current_limit(60.0))
    return (TempoConfig().with_module(module).with_mass(55.0)
            .with_module_offsets((0.3, 0.3), (0.3, -0.3), (-0.3, 0.3), (-0.3, -0.3))
            .with_footprint(RobotFootprint.circle(_ROBOT_RADIUS_M))
            .with_replanning(replanning))._resolved()


@contextlib.contextmanager
def _facade(replanning: ReplanningConfigs):
    import tempo.tempo_facade as facade
    from tempo.game_pack import GamePack

    prev_cfg = facade.Tempo._active_config
    prev_pack = facade.Tempo._active_pack
    pack = GamePack.from_toml(_PACK)
    facade.Tempo._active_config = _config(replanning)
    facade.Tempo._active_pack = pack
    try:
        yield
    finally:
        facade.Tempo._active_config = prev_cfg
        facade.Tempo._active_pack = prev_pack
        pack.close()


def test_the_default_mode_matches_the_fixture():
    expected = ReplanMode[_FIXTURE["default"]]
    assert ReplanSettings.defaults().mode is expected
    assert ReplanningConfigs().mode() is expected
    assert ReplanningConfigs.off().mode() is expected
    assert _config(ReplanningConfigs()).replan_settings.mode is expected
    assert CReplanSettings().mode == expected.code


def test_each_mode_has_the_fixtures_code_and_spelling():
    assert len(_FIXTURE["modes"]) == len(ReplanMode)
    for entry in _FIXTURE["modes"]:
        mode = ReplanMode[entry["python"]]
        assert mode.code == entry["code"]
        replan = _replan_obj(ReplanSettings.defaults().with_mode(mode))
        if entry["json"] is None:
            assert "mode" not in replan, replan
        else:
            assert replan["mode"] == entry["json"]


def test_every_copy_keeps_the_mode():
    fresh = ReplanSettings.defaults().with_mode(ReplanMode.NEW_PATH)
    assert fresh.with_async_replan(True).mode is ReplanMode.NEW_PATH
    assert fresh.disabled().mode is ReplanMode.NEW_PATH
    config = (ReplanningConfigs()
              .mode(ReplanMode.NEW_PATH)
              .drift(0.4)
              .drift(Sensitivity.HIGH)
              .rate(8.0)
              .blend(0.3)
              .opening_first(True))
    assert config.mode() is ReplanMode.NEW_PATH
    assert config.settings().mode is ReplanMode.NEW_PATH
    with pytest.raises(TypeError):
        fresh.with_mode("NEW_PATH")
    with pytest.raises(TypeError):
        ReplanningConfigs().mode(None)


def test_the_robots_mode_keeps_its_derived_threshold():
    fresh = _config(ReplanningConfigs().mode(ReplanMode.NEW_PATH))
    plain = _config(ReplanningConfigs())
    assert fresh.replan_settings.mode is ReplanMode.NEW_PATH
    assert fresh.replan_settings.tracking_error_threshold_m == pytest.approx(
        plain.replan_settings.tracking_error_threshold_m, abs=1e-12)


def test_a_legs_mode_crosses_to_the_core_and_an_unnamed_one_is_the_robots():
    with _facade(ReplanningConfigs().mode(ReplanMode.NEW_PATH)):
        route = (Tempo.composer(_Pose(2.0, 10.0, 0.0))
                 .origin_alliance(Alliance.NEUTRAL)
                 .to(_Point(8.0, 10.0)).replanning(ReplanningConfigs())
                 .to(_Point(16.0, 10.0)).replanning(
                     ReplanningConfigs().mode(ReplanMode.REJOIN_PATH)))
        segments = route._freeze()["segments"]
        first = _replan_obj(segments[0].replan_settings)
        second = _replan_obj(segments[1].replan_settings)
        assert first["mode"] == "NEW_PATH"
        assert "mode" not in second, second
