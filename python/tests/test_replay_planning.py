"""a route leaves its planning mode to the core, which runs a robot's mode
unless ``TEMPO_PLANNING_MODE`` says otherwise; a replay runtime, which
``SimRun`` builds, names the replay mode (``config.planningMode``), so a
simulation repeats tick for tick however fast it ticks."""

from __future__ import annotations

import json

import pytest

from tempo import Composer
from tempo._geometry import _Point, _Pose


def _route():
    return Composer.start_at(_Pose(2.0, 10.0, 0.0)).to(_Point(10.0, 10.0))


def _config(auto) -> dict:
    from tempo._route_serializer import serialize
    text = serialize(
        auto._start_pose, auto._origin_alliance, auto._segments,
        auto._avoid_zone_mask, auto._custom_avoid_zones, auto._preplan_ahead,
        auto._replays_planning)
    return json.loads(text)["config"]


@pytest.mark.parametrize("margin", [0.0, 0.10, 0.12])
def test_obstacle_margin_reaches_native_route_config(minimal_pack, margin):
    from dataclasses import replace
    from tempo import Tempo
    Tempo.use_game_pack_for_testing(minimal_pack)
    Tempo.configure(replace(Tempo.config(), obstacle_margin_m=margin))
    route = _route()
    auto = route._new_runtime(route._freeze())
    assert _config(auto)["obstacleMarginM"] == margin


def test_only_a_replay_runtime_names_its_planning_mode(minimal_pack):
    route = _route()
    robot = route._new_runtime(route._freeze())
    assert "planningMode" not in _config(robot)
    replay = route._new_runtime(route._freeze())
    replay._replay_planning()
    assert _config(replay)["planningMode"] == "replay"


def test_the_planning_mode_is_set_before_the_runtime_is_built(minimal_pack):
    route = _route()
    auto = route._new_runtime(route._freeze())
    auto._ensure_native()
    with pytest.raises(RuntimeError, match="already built"):
        auto._replay_planning()
    auto.close()
