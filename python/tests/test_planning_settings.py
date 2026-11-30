"""the robot-wide planning settings, as tests/fixtures/api/planningSettings.json
pins them in every binding: where the core's planning mode comes from and
whether a robot loop waits for its plans and builds, whether a disabled robot
builds and warms its autos, and how many planning units a route keeps ready
ahead. Mirrors the Java ``PlanningSettingsTest``.

The suite runs with ``TEMPO_PLANNING_MODE=replay`` (conftest), so a config
that leaves background planning unstated replays here, and one that states it
decides for itself."""

from __future__ import annotations

import dataclasses
import gc
import json
import math
import threading
import time
from pathlib import Path

import pytest

pytest.importorskip("commands2")

import commands2  # type: ignore[import]  # noqa: E402

from tempo import Alliance, Arrival, Composer, GamePack, Setlist, Tempo, TempoAutos
from tempo._geometry import _Point, _Pose
from tempo import _auto_registry, _background, _planning_mode  # noqa: E402
from tempo.tempo_facade import _Drivetrain  # noqa: E402
from tempo.config import (  # noqa: E402
    RobotFootprint, TempoConfig, _ResolvedConfig, MecanumConfigs,
    PlanningConfigs, LimitsConfigs)
from tempo.types import ReplanSettings  # noqa: E402
from tempo.wpi import _route_build, _warm_selection  # noqa: E402
from tempo._geometry import as_pose, out_pose  # noqa: E402

from .conftest import _MINIMAL_PACK_TOML, _make_test_config, _native_available  # noqa: E402
from ._setlist_harness import harness  # noqa: F401,E402  (fixture)
from .test_tempo_autos_chooser import pick  # noqa: E402
from ._robotpy import UserSubsystem  # noqa: E402

FIXTURE = json.loads(
    (Path(__file__).resolve().parents[2] / "tests" / "fixtures" / "api" / "planningSettings.json")
    .read_text(encoding="utf-8"))

_MESSAGES = {
    "backgroundOff": _planning_mode.BACKGROUND_OFF,
    "replayActive": _planning_mode.REPLAY_ACTIVE,
    "environmentIgnored": _planning_mode.ENVIRONMENT_IGNORED,
}


def _await(condition, what: str) -> None:
    deadline = time.monotonic() + 10.0
    while not condition() and time.monotonic() < deadline:
        time.sleep(0.001)
    assert condition(), what


def _built(*planning) -> _ResolvedConfig:
    config = (TempoConfig().with_mecanum(MecanumConfigs())
              .with_limits(LimitsConfigs().max_velocity(4.0).max_acceleration(3.0))
              .with_footprint(RobotFootprint.circle(0.4)))
    for part in planning:
        config.with_planning(part)
    return config._resolved()


def _use(monkeypatch, harness_config: _ResolvedConfig, **changes) -> _ResolvedConfig:
    """make the harness's active config ``harness_config`` with ``changes``."""
    config = dataclasses.replace(harness_config, **changes)
    monkeypatch.setattr(Tempo, "config", classmethod(lambda cls: config))
    monkeypatch.setattr(Tempo, "_active_config", config)
    return config


def _single_leg():
    return (Composer.start_at(_Pose(2, 2, 0)).origin_alliance(Alliance.BLUE)
            .reset_odometry(True).to(_Point(6.0, 2.0)))


# the decision every binding makes


def test_every_planning_mode_row_decides_as_the_fixture_gives():
    assert _MESSAGES == {name: FIXTURE["messages"][name] for name in _MESSAGES}
    rows = FIXTURE["planningMode"]
    assert len(rows) == 12
    for row in rows:
        decision = _planning_mode.decide(
            row["inBackground"], row["environmentReplays"], row["realRobot"])
        expected = row["message"]
        assert decision.stamp == row["stamp"], row
        assert decision.loop_waits == row["loopWaits"], row
        assert decision.message == (None if expected is None else _MESSAGES[expected]), row


def test_a_config_without_the_part_plans_as_the_standard_part_does():
    defaults = FIXTURE["defaults"]
    for config in (_built(), _built(PlanningConfigs())):
        assert config.background_planning is None
        assert (config.background_planning is not False) == defaults["inBackground"]
        assert config.warm_while_disabled == defaults["warmWhileDisabled"]
        assert config.preplan_ahead == defaults["preplanAhead"]
    stated = _built(PlanningConfigs().in_background(False)
                    .warm_while_disabled(False).preplan_ahead(5))
    assert stated.background_planning is False
    assert not stated.warm_while_disabled
    assert stated.preplan_ahead == 5
    assert _built(PlanningConfigs().in_background(True)).background_planning is True


def test_a_negative_preplan_ahead_raises_and_the_last_planning_call_wins():
    from tempo import config as config_module
    words = FIXTURE["messages"]["negativePreplanAhead"]
    assert config_module._NEGATIVE_PREPLAN_AHEAD == words
    with pytest.raises(ValueError) as refused:
        PlanningConfigs().preplan_ahead(-1)
    assert str(refused.value) == words.replace("{units}", "-1")
    assert _built(PlanningConfigs().preplan_ahead(1),
                  PlanningConfigs().preplan_ahead(4)).preplan_ahead == 4


def test_the_config_has_no_preplan_ahead_setter_of_its_own():
    # preplan_ahead is set through PlanningConfigs; the config only reads it.
    assert _built().preplan_ahead == 2


# in_background


def test_the_environment_replays_only_where_the_config_states_nothing(harness, monkeypatch):
    unstated = _use(monkeypatch, Tempo._active_config)
    assert _planning_mode.route_config(False, None) == {}
    assert _background.loop_waits()
    _use(monkeypatch, unstated, background_planning=True)
    assert _planning_mode.route_config(False, None) == {"planningMode": "robot"}
    assert not _background.loop_waits()
    _use(monkeypatch, unstated, background_planning=False)
    assert _planning_mode.route_config(False, None) == {"planningMode": "replay"}
    assert _background.loop_waits()
    # a seam on one route precedes the config
    assert _planning_mode.route_config(True, None) == {"planningMode": "replay"}
    assert _planning_mode.route_config(False, 0.0) == {"planningMode": "robot", "planWaitS": 0.0}


def test_background_off_says_so_once(harness, monkeypatch, capfd):
    _planning_mode._said.discard(_planning_mode.BACKGROUND_OFF)
    _use(monkeypatch, Tempo._active_config, background_planning=False)
    _planning_mode.route_config(False, None)
    _planning_mode.route_config(False, None)
    assert capfd.readouterr().err.count(FIXTURE["messages"]["backgroundOff"]) == 1


def _command(harness, factory):
    from tempo.wpi.tempo_command import TempoCommand
    return TempoCommand(
        harness.drive, lambda: out_pose(harness.pose()),
        lambda pose: harness.place(as_pose(pose)), harness._command,
        factory, "authored", _clock=lambda: harness.t, _scheduler=harness.scheduler)


def test_background_off_builds_a_start_on_the_loop(harness, monkeypatch):
    _use(monkeypatch, Tempo._active_config, background_planning=False)
    route = _single_leg()
    builders = []

    def factory():
        builders.append(threading.current_thread())
        return route._new_runtime_for_testing()

    command = _command(harness, factory)
    harness.place(_Pose(2, 2, 0))
    command.initialize()
    try:
        assert not command._start_pending, "the loop did not wait for the start's build"
        assert command._auto is not None
        assert builders == [threading.current_thread()], "the build ran off the loop"
        assert json.loads(command._auto._built_route_json())["config"]["planningMode"] == "replay"
    finally:
        command.end(True)


def test_background_on_leaves_a_start_pending_behind_its_build(harness, monkeypatch):
    _use(monkeypatch, Tempo._active_config, background_planning=True)
    route = _single_leg()
    gate = threading.Event()

    def factory():
        gate.wait(10)
        return route._new_runtime_for_testing()

    command = _command(harness, factory)
    harness.place(_Pose(2, 2, 0))
    try:
        command.initialize()
        assert command._start_pending, "the loop waited for the start's build"
        assert command._auto is None
        gate.set()
        _await(lambda: (command.execute(), not command._start_pending)[1],
               "the run never started after its build landed")
        assert json.loads(command._auto._built_route_json())["config"]["planningMode"] == "robot"
    finally:
        gate.set()
        command.end(True)


def _driven(harness, monkeypatch, background: bool) -> list:
    """the speeds a single-leg route commands while driving, warmed first, with
    replanning off and the robot on its reference."""
    _use(monkeypatch, Tempo._active_config, background_planning=background,
         replan_settings=ReplanSettings.defaults().disabled())
    auto = _single_leg()._new_runtime_for_testing()
    auto.warm()
    _await(lambda: (auto._warm_step(), auto._warm_later_step(),
                    auto._warm_progress() is not None
                    and auto._warm_progress()[0] == auto._warm_progress()[1])[-1],
           "the warm-up never landed")
    pose = _Pose(2.0, 2.0, 0.0)
    t, dt = 0.0, 0.02
    speeds = []
    try:
        while t <= 20.0 and not auto.is_complete(t):
            cmd = auto.tick(pose, t)
            if auto.phase is auto.Phase.DRIVING:
                speeds.append((cmd.vx, cmd.vy, cmd.omega))
            cos, sin = math.cos(pose.rotation().radians()), math.sin(pose.rotation().radians())
            pose = _Pose(pose.x + (cmd.vx * cos - cmd.vy * sin) * dt,
                          pose.y + (cmd.vx * sin + cmd.vy * cos) * dt,
                          pose.rotation().radians() + cmd.omega * dt)
            t += dt
    finally:
        auto.cancel()
    return speeds


def test_background_off_drives_the_plan_background_planning_drives(harness, monkeypatch):
    on = _driven(harness, monkeypatch, True)
    off = _driven(harness, monkeypatch, False)
    assert len(on) > 50
    assert on == off


# warm_while_disabled


class _Drive(UserSubsystem):
    """the drivetrain the prebuild tests bind."""


@pytest.fixture
def robot(monkeypatch):
    """Tempo unconfigured, the build counted, and a Setlist drivetrain bound."""
    if not _native_available():
        pytest.skip("libtempo_core not available")
    Tempo.reset_for_testing()
    Setlist._reset_registry_for_testing()
    counts = {"unplanned": 0}
    original = _route_build.RouteBuild.unplanned

    def unplanned(*args, **kwargs):
        counts["unplanned"] += 1
        return original(*args, **kwargs)

    monkeypatch.setattr(_route_build.RouteBuild, "unplanned", staticmethod(unplanned))
    Setlist.configure(_Drive(), lambda: out_pose(_Pose(2, 2, 0)),
                      lambda reset: None, lambda speeds: None)
    Tempo._alliance_source_for_testing(lambda: Alliance.BLUE)
    yield counts
    for submit in (_background.submit_urgent, _background.submit):
        after = submit(lambda: True)
        _await(after.done, "a helper never drained")
    Setlist._reset_registry_for_testing()
    Tempo.reset_for_testing()
    gc.collect()


def _configure(warm: bool) -> None:
    Tempo.configure(dataclasses.replace(
        _make_test_config(), selected_game_pack=GamePack.from_toml(_MINIMAL_PACK_TOML),
        background_planning=True, warm_while_disabled=warm))


@pytest.mark.parametrize("row", FIXTURE["warmWhileDisabled"])
def test_configure_builds_registered_autos_only_where_warming_is_on(robot, row):
    _configure(row["warmWhileDisabled"])
    setlist = Setlist.named("Registered").drive(_single_leg())
    setlist._fingerprint()
    _configure(row["warmWhileDisabled"])
    assert (robot["unplanned"] > 0) == row["configureBuilds"]


@pytest.mark.parametrize("row", FIXTURE["warmWhileDisabled"])
def test_a_disabled_loop_warms_the_pick_only_where_warming_is_on(harness, monkeypatch, row):
    _use(monkeypatch, Tempo._active_config, warm_while_disabled=row["warmWhileDisabled"])
    _auto_registry.set_disabled_for_testing(lambda: True)
    Setlist.configure(_Drivetrain(), lambda: out_pose(harness.pose()), harness._reset,
                      harness._command)
    left = Setlist.named("Left").drive(
        Composer.start_at(_Pose(2, 2, 0)).origin_alliance(Alliance.BLUE)
        .reset_odometry(True).arrival(Arrival.STOP).to(_Point(6.0, 2.0)).to(_Point(6.0, 5.0)))
    chooser = TempoAutos.chooser()
    pick(chooser, "Left")
    root = left._root_for_testing(True)
    for _ in range(200):
        Tempo.update()
        if root.warm_progress().ready:
            break
        time.sleep(0.002)
    warmed = root.warm_progress().plans_asked > 0
    assert warmed == row["disabledLoopWarms"]
    assert (_auto_registry.pinned_for_testing() is left) == row["disabledLoopWarms"]
    assert _warm_selection.pinned_for_testing(root) == row["disabledLoopWarms"]
    # robot code that warms its auto itself still warms it
    for _ in range(500):
        root.warmup()
        if root.warm_progress().ready:
            break
        time.sleep(0.002)
    assert root.warm_progress().ready
    assert root.warm_progress().plans_asked > 0


@pytest.mark.parametrize("row", FIXTURE["warmWhileDisabled"])
def test_a_pre_plan_supplier_warms_its_pick_whatever_the_setting(harness, monkeypatch, row):
    _use(monkeypatch, Tempo._active_config, warm_while_disabled=row["warmWhileDisabled"])
    _auto_registry.set_disabled_for_testing(lambda: True)
    Setlist.configure(_Drivetrain(), lambda: out_pose(harness.pose()), harness._reset,
                      harness._command)
    picked = Setlist.named("Picked").drive(
        Composer.start_at(_Pose(2, 2, 0)).origin_alliance(Alliance.BLUE)
        .reset_odometry(True).arrival(Arrival.STOP).to(_Point(6.0, 2.0)).to(_Point(6.0, 5.0)))
    TempoAutos.pre_plan(lambda: picked)
    root = picked._root_for_testing(True)
    for _ in range(500):
        Tempo.update()
        if root.warm_progress().ready:
            break
        time.sleep(0.002)
    warmed = root.warm_progress().ready and root.warm_progress().plans_asked > 0
    assert warmed == row["prePlanWarms"]
    assert (_auto_registry.pinned_for_testing() is picked) == row["prePlanWarms"]
    assert _warm_selection.pinned_for_testing(root) == row["prePlanWarms"]
    # a chooser picking the same auto makes its pick the one Tempo follows,
    # under the setting
    pick(TempoAutos.chooser(), "Picked")
    Tempo.update()
    assert (_auto_registry.pinned_for_testing() is picked) == row["disabledLoopWarms"]


# a warm-up where the loop waits


def test_a_warm_up_builds_and_plans_on_the_loop_where_background_planning_is_off(
        harness, monkeypatch):
    _use(monkeypatch, Tempo._active_config, background_planning=False)
    Setlist.configure(_Drivetrain(), lambda: out_pose(harness.pose()), harness._reset,
                      harness._command)
    route = _single_leg()
    command = _command(harness, route._new_runtime_for_testing)
    command.warmup()
    assert command._build is None, "the warm-up left its build in flight"
    assert command.warm_progress().ready
    assert command.warm_progress().plans_asked > 0
    setlist = Setlist.named("Waits").drive(_single_leg())
    root = setlist._root_for_testing(True)
    root.warmup()
    assert root.warm_progress().ready
    assert root.warm_progress().plans_asked > 0


def test_a_warm_up_leaves_its_build_to_a_helper_where_background_planning_is_on(
        harness, monkeypatch):
    _use(monkeypatch, Tempo._active_config, background_planning=True)
    route = _single_leg()
    gate = threading.Event()

    def factory():
        gate.wait(10)
        return route._new_runtime_for_testing()

    command = _command(harness, factory)
    try:
        command.warmup()
        assert command._build is not None and not command._build.landed()
        assert not command.warm_progress().ready
    finally:
        gate.set()
    _await(lambda: (command.warmup(), command.warm_progress().ready)[1],
           "the warm-up never landed")


# adoption


def test_every_adoption_row_adopts_as_the_fixture_gives():
    rows = FIXTURE["adoption"]
    assert len(rows) == 8
    for row in rows:
        assert _planning_mode.adopts(row["builtUnder"], row["startsUnder"]) == row["adopts"], row


@pytest.fixture
def real_robot():
    before = _planning_mode._real
    _planning_mode._real = True
    yield
    _planning_mode._real = before


def test_a_real_robot_does_not_adopt_a_runtime_built_under_another_stated_setting(
        robot, real_robot):
    pack = GamePack.from_toml(_MINIMAL_PACK_TOML)
    unstated = dataclasses.replace(
        _make_test_config(), selected_game_pack=pack, background_planning=None)
    Tempo.configure(unstated)
    setlist = Setlist.named("Adopts").drive(_single_leg())
    setlist._fingerprint()
    from tempo.wpi.setlist import _root_routes_for_testing
    route = _root_routes_for_testing(setlist._start_root())[0]
    _await(lambda: route._build is None or route._build.landed(), "the prebuild never landed")
    assert robot["unplanned"] == 1
    Tempo.configure(dataclasses.replace(unstated, background_planning=True))
    route.initialize()
    try:
        _await(lambda: (route.execute(), not route._start_pending)[1],
               "the run never started")
        assert not route._adopted_warm, "the start adopted a runtime of another stated setting"
    finally:
        route.end(True)


# preplan_ahead


def _four_legs(composer_preplan):
    route = (Composer.start_at(_Pose(1.0, 4.0, 0.0)).origin_alliance(Alliance.BLUE)
             .reset_odometry(True).arrival(Arrival.STOP)
             .to(_Point(4.0, 4.0)).to(_Point(7.0, 4.0)).to(_Point(10.0, 4.0)))
    if composer_preplan is not None:
        route = route.preplan_ahead(composer_preplan)
    return route._new_runtime_for_testing()


@pytest.mark.parametrize("row", FIXTURE["preplanAhead"])
def test_a_route_is_serialized_with_the_preplan_ahead_it_resolves(harness, monkeypatch, row):
    part = PlanningConfigs()
    if row["stated"] is not None:
        part = part.preplan_ahead(row["stated"])
    stated = _built(part).preplan_ahead
    _use(monkeypatch, Tempo._active_config, preplan_ahead=stated)
    auto = _four_legs(row["composer"])
    assert json.loads(auto._serialized_route())["config"]["preplanAhead"] == row["routePreplanAhead"]


@pytest.mark.parametrize("units, later", [(0, False), (2, True)])
def test_preplan_ahead_decides_whether_later_legs_are_planned_ahead(harness, monkeypatch,
                                                                    units, later):
    _use(monkeypatch, Tempo._active_config, preplan_ahead=units, background_planning=True)
    auto = _four_legs(None)
    auto.warm()
    try:
        _await(lambda: (auto._warm_step(), auto._warm_later_step(),
                        auto._warm_progress() is not None and auto._warm_progress()[1] > 0
                        and auto._warm_progress()[0] == auto._warm_progress()[1])[-1],
               "the warm-up never landed")
        time.sleep(0.05)
        auto._warm_later_step()
        asked = auto._warm_progress()[1]
        assert (asked > 1) == later, f"preplan_ahead {units} asked for {asked} plans"
    finally:
        auto.cancel()


def test_a_runtime_built_under_an_estimated_latency_is_not_one_built_under_a_stated_one():
    # a route leads by the lag it measures only where the latency is an
    # estimate, so a runtime warmed under one is not reused once the same
    # number is stated
    from tempo import _live_config
    base = _make_test_config()
    estimated = dataclasses.replace(base, follower_latency_s=0.02, follower_latency_estimated=True)
    stated = dataclasses.replace(base, follower_latency_s=0.02, follower_latency_estimated=False)
    assert not _live_config.same_route_inputs(estimated, stated)
    assert _live_config.same_route_inputs(
        estimated, dataclasses.replace(base, follower_latency_s=0.02,
                                       follower_latency_estimated=True))


def test_a_runtime_built_under_another_stated_background_setting_plans_differently():
    from tempo import _live_config
    base = _make_test_config()
    for stated in (True, False):
        changed = dataclasses.replace(base, background_planning=stated)
        assert not _live_config.same_planning(base, changed)
        assert not _live_config.same_route_inputs(base, changed)
        assert _live_config.same_planning(changed, dataclasses.replace(base, background_planning=stated))
