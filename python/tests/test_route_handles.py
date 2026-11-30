"""runtimes are built from the core's reading of the config and of the route
as authored (``_route_config``): a frozen route writes its authored route once
for each drivetrain kind and shares it with every later runtime, while a route
a run made its own is read again; each build resolves the legs' Speed levels
under the config it reads; and a runtime built ahead is compared with what a
start would build by those readings, refusing what that build would refuse."""

from __future__ import annotations

import dataclasses
import json

import pytest

from tempo import (Alliance, Composer, Control, RobotExtension, Speed, Tempo,
                   TerrainConfigs)
from tempo._geometry import _Point, _Pose
from tempo.tempo_auto import TempoAuto

from .conftest import _setup_facade


def _route():
    return (Composer.start_at(_Pose(2, 2, 0)).origin_alliance(Alliance.BLUE)
            .speed(Speed.HALF).to(_Point(6.0, 2.0)).to(_Point(6.0, 6.0)))


def _built(definition) -> TempoAuto:
    auto = Composer._new_runtime(definition)
    auto._runtime_start_pose()
    return auto


def _use(config, pack):
    _setup_facade(config, pack)


def test_runtimes_of_one_route_share_its_authored_route(minimal_pack):
    definition = _route()._freeze()
    first, again = _built(definition), _built(definition)
    try:
        assert again._built_route is first._built_route
    finally:
        first.close()
        again.close()


def test_a_route_a_run_made_its_own_is_read_again(minimal_pack):
    definition = _route()._freeze()
    shared = _built(definition)
    extended = Composer._new_runtime(definition).with_extension(RobotExtension.front(0.2))
    try:
        extended._runtime_start_pose()
        assert extended._built_route is not shared._built_route
        assert json.loads(extended._built_route.blob)["segments"][0]["extension"] == [
            0.2, 0.0, 0.0, 0.0]
    finally:
        shared.close()
        extended.close()


def test_a_frozen_route_runs_the_drivetrain_configured_at_each_build(minimal_pack):
    definition = _route()._freeze()
    swerve = Tempo.config()

    def base():
        auto = _built(definition)
        try:
            return json.loads(auto._built_route_json())["segments"][0]["followBase"]
        finally:
            auto.close()

    assert base() == "TRAJECTORY"
    _use(dataclasses.replace(swerve, drivetrain_type="differential", track_width_m=0.6),
         minimal_pack)
    assert base() == "DIFFERENTIAL"
    _use(swerve, minimal_pack)
    assert base() == "TRAJECTORY"


def test_each_build_reads_the_speed_level_under_its_config(minimal_pack):
    definition = _route()._freeze()
    slow = dataclasses.replace(Tempo.config(), constraints=dataclasses.replace(
        Tempo.config().constraints, max_velocity_mps=2.0))
    _use(slow, minimal_pack)
    auto = _built(definition)
    try:
        route = json.loads(auto._built_route_json())
        assert route["segments"][0]["constraints"][0] == pytest.approx(1.0)
        assert auto._segments_view()[0].constraints == Speed.HALF.of(slow)
    finally:
        auto.close()


def test_a_start_adopts_a_runtime_built_under_values_the_route_never_reads(minimal_pack):
    definition = _route()._freeze()
    warmed = _built(definition)
    try:
        capped = dataclasses.replace(Tempo.config(), terrain=TerrainConfigs()
                                     .cap("a terrain this route never crosses", 1.0))
        _use(capped, minimal_pack)
        fresh = Composer._new_runtime(definition)
        assert fresh._builds_as(warmed)
        wider = dataclasses.replace(capped, robot_radius_m=capped.robot_radius_m + 0.1)
        _use(wider, minimal_pack)
        assert not Composer._new_runtime(definition)._builds_as(warmed)
    finally:
        warmed.close()


def test_a_start_refuses_what_its_build_would_refuse(minimal_pack, monkeypatch):
    definition = (Composer.start_at(_Pose(2, 2, 0)).origin_alliance(Alliance.BLUE)
                  .to(_Point(6.0, 2.0)))._freeze()
    warmed = _built(definition)
    try:
        fresh = Composer._new_runtime(definition)
        from tempo import _route_config
        refusing = _route_config.config_handle(Tempo.config())
        monkeypatch.setattr(type(refusing), "angular", lambda self: (_ for _ in ()).throw(
            ValueError("Drive current budget cannot overcome calibrated drivetrain losses"
                       " at 12 V")))
        with pytest.raises(ValueError, match="Drive current budget"):
            fresh._builds_as(warmed)
        with pytest.raises(ValueError, match="Drive current budget"):
            fresh._runtime_start_pose()
    finally:
        warmed.close()


def test_a_differential_leg_without_a_track_width_refuses_as_before(minimal_pack):
    definition = _route()._freeze()
    tank = dataclasses.replace(Tempo.config(), drivetrain_type="differential",
                               track_width_m=0.0)
    _use(tank, minimal_pack)
    assert Control.standard()._is_heading_coupled
    with pytest.raises(ValueError, match=r"Control.standard\(\) needs a differential drivetrain"
                       r" configured with TempoConfig.with_tank"):
        _built(definition)


def test_an_authored_route_goes_with_its_definition(minimal_pack):
    import gc
    import weakref
    definition = _route()._freeze()
    auto = _built(definition)
    route = weakref.ref(auto._built_route)
    auto.close()
    del auto, definition
    gc.collect()
    assert route() is None


def test_a_track_width_that_is_not_a_number_is_never_the_configured_one(minimal_pack):
    tank = dataclasses.replace(Tempo.config(), drivetrain_type="differential",
                               track_width_m=0.6)
    _use(tank, minimal_pack)
    definition = (Composer.start_at(_Pose(2, 2, 0)).origin_alliance(Alliance.BLUE)
                  .control(Control(Control.Base.DIFFERENTIAL, track_m=float("nan")))
                  .to(_Point(6.0, 2.0)))._freeze()
    from tempo.types import TempoException
    with pytest.raises(TempoException, match="the Tempo core rejected this route"):
        _built(definition)
