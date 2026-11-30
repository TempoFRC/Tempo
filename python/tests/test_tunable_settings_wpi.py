"""a tunable setting on a route command: a gain reaches the running route at
once, every other value is built into the next route, a warmed route is built
again once a new value has held, and no callable is read on every tick."""

from __future__ import annotations

import pytest

pytest.importorskip("commands2")

import commands2  # type: ignore[import]

from tempo import Setlist, Terrain, _live_config, _route_config
from tempo.alliance import Alliance
from tempo.composer import Composer
from tempo.config import ReplanningConfigs
from tempo.tempo_facade import Tempo
from tempo._geometry import _Point, _Pose
from tempo.wpi import _warm_selection
from tempo.wpi.setlist import _route_for_testing
from tempo.wpi.tempo_command import TempoCommand

from ._setlist_harness import harness  # noqa: F401  (fixture)
from ._tunable_settings import (
    KINDS, PLANNING, TUNABLES, Entry, Parts, live_parts, plain_parts, state_everything,
)
from .conftest import requires_native
from .test_live_tuning_wpi import _Robot, _start, _tick, _warm

pytestmark = requires_native

GAINS = tuple(tunable for tunable in TUNABLES if tunable.follower_gain)
START = _Pose(2.0, 10.0, 0.0)
OVER_TERRAIN_START = _Pose(1.0, 5.5, 0.0)


@pytest.fixture(autouse=True)
def _reset():
    Tempo._alliance_source_for_testing(lambda: Alliance.BLUE)
    _warm_selection._reset_for_testing()
    yield
    _live_config._reset_for_testing()


def _blob(config) -> str:
    blob, physics_error = _route_config.config_blob(config)
    assert physics_error is None
    return blob


def _command(robot, over_terrain: bool = False):
    if over_terrain:
        robot.x, robot.y, robot.heading = (OVER_TERRAIN_START.x_m, OVER_TERRAIN_START.y_m, 0.0)
        route = (Composer.start_at(OVER_TERRAIN_START).origin_alliance(Alliance.NEUTRAL)
                 .to(_Point(9.0, 5.5)).cross(Terrain.named("bumpLeft")))
    else:
        route = (Composer.start_at(START).origin_alliance(Alliance.NEUTRAL)
                 .to(_Point(18.0, 10.0)))
    return TempoCommand(commands2.Subsystem(), robot.pose, robot.reset, robot.drive,
                        route._new_runtime_for_testing, "force_reset",
                        _clock=lambda: robot.t)


def _pack_for(tunable, request) -> None:
    request.getfixturevalue("terrain_pack" if tunable.crosses_terrain else "minimal_pack")


@pytest.mark.parametrize("kind", KINDS)
@pytest.mark.parametrize("tunable", GAINS, ids=repr)
def test_a_gain_reaches_the_running_route_within_200_milliseconds(tunable, kind, request):
    _pack_for(tunable, request)
    entry = Entry(tunable.answer(tunable.value))
    Tempo._active_config = live_parts(tunable, entry, kind).config()._resolved()
    robot = _Robot()
    command = _command(robot)
    _start(command, robot)
    try:
        for _ in range(23):
            _tick(command, robot)
        entry.value = tunable.answer(tunable.changed)
        changed_at = robot.t
        expected = tunable.read(plain_parts(tunable, tunable.changed).config()._resolved())
        applied_at = None
        for _ in range(30):
            now = robot.t
            _tick(command, robot)
            applied = command._auto._live_gains
            if applied is not None and tunable.read(_Gains(applied)) == expected:
                applied_at = now
                break
        assert applied_at is not None
        assert applied_at - changed_at <= 0.2 + 1e-9
    finally:
        command.end(True)


class _Gains:
    """what ``Tunable.read`` reads of a config, for gains a runtime holds."""

    def __init__(self, gains) -> None:
        self.gains = gains


@pytest.mark.parametrize("tunable", GAINS, ids=repr)
def test_a_gain_changed_while_disabled_reaches_the_run(tunable, request):
    _pack_for(tunable, request)
    entry = Entry(tunable.answer(tunable.value))
    Tempo._active_config = live_parts(tunable, entry).config()._resolved()
    robot = _Robot()
    command = _command(robot)
    warmed = _warm(command)
    assert warmed is not None
    entry.value = tunable.answer(tunable.changed)
    robot.t += 0.25
    command.warmup()
    assert command._warmed_auto is warmed, "a new value holds before anything is built again"
    expected = tunable.read(plain_parts(tunable, tunable.changed).config()._resolved())
    _start(command, robot)
    try:
        _tick(command, robot)
        assert tunable.read(_Gains(command._auto._live_gains or
                                   command._auto._built_config.gains)) == expected
    finally:
        command.end(True)


@pytest.mark.parametrize("tunable", PLANNING, ids=repr)
def test_a_changed_value_builds_the_warmed_route_again_once_it_holds(tunable, request):
    _pack_for(tunable, request)
    entry = Entry(tunable.answer(tunable.value))
    Tempo._active_config = live_parts(tunable, entry).config()._resolved()
    robot = _Robot()
    command = _command(robot, tunable.crosses_terrain)
    warmed = _warm(command)
    assert warmed is not None
    expected = _blob(plain_parts(tunable, tunable.changed).config()._resolved())
    assert warmed._built_config_handle.blob != expected

    entry.value = tunable.answer(tunable.changed)
    for poll in ("first", "second"):
        robot.t += 0.25
        command.warmup()
        assert command._warmed_auto is warmed, f"{poll} poll of the new value"
    robot.t += 0.25
    rebuilt = _warm(command)
    assert rebuilt is not None and rebuilt is not warmed
    assert rebuilt._built_config_handle.blob == expected
    command._drop_warmup()


@pytest.mark.parametrize("tunable", PLANNING, ids=repr)
def test_a_value_that_keeps_moving_keeps_the_warmed_route_until_it_holds(tunable, request):
    _pack_for(tunable, request)
    entry = Entry(tunable.answer(tunable.value))
    Tempo._active_config = live_parts(tunable, entry).config()._resolved()
    robot = _Robot()
    command = _command(robot, tunable.crosses_terrain)
    warmed = _warm(command)
    between = (tunable.value + tunable.changed) / 2.0
    for poll in range(10):
        entry.value = tunable.answer((tunable.changed, between)[poll % 2])
        robot.t += 0.25
        command.warmup()
        assert command._warmed_auto is warmed, f"moving poll {poll}"
    entry.value = tunable.answer(tunable.changed)
    for _ in range(2):
        robot.t += 0.25
        command.warmup()
    robot.t += 0.25
    rebuilt = _warm(command)
    assert rebuilt is not warmed
    assert rebuilt._built_config_handle.blob == _blob(
        plain_parts(tunable, tunable.changed).config()._resolved())
    command._drop_warmup()


@pytest.mark.parametrize("tunable", PLANNING, ids=repr)
def test_a_changed_value_waits_for_the_next_route_while_one_runs(tunable, request):
    _pack_for(tunable, request)
    entry = Entry(tunable.answer(tunable.value))
    Tempo._active_config = live_parts(tunable, entry).config()._resolved()
    robot = _Robot()
    running = _command(robot, tunable.crosses_terrain)
    _start(running, robot)
    auto = running._auto
    built = auto._built_config_handle.blob
    expected = _blob(plain_parts(tunable, tunable.changed).config()._resolved())
    try:
        entry.value = tunable.answer(tunable.changed)
        for _ in range(20):
            _tick(running, robot)
        assert _blob(Tempo.config()) == expected
        assert running._auto is auto
        assert auto._built_config_handle.blob == built
    finally:
        running.end(True)
    following = _command(robot, tunable.crosses_terrain)
    _start(following, robot)
    try:
        assert following._auto._built_config_handle.blob == expected
    finally:
        following.end(True)


def _with_live_robot_rate():
    rate = Entry(8.0)
    parts = Parts()
    parts.replanning = ReplanningConfigs().rate(rate.get)
    Tempo._active_config = parts.config()._resolved()
    return rate


def test_a_warmed_route_is_built_again_when_a_value_its_leg_leaves_out_moves(minimal_pack):
    rate = _with_live_robot_rate()
    robot = _Robot()
    route = (Composer.start_at(START).origin_alliance(Alliance.NEUTRAL)
             .replanning(ReplanningConfigs().blend(0.4)).to(_Point(18.0, 10.0)))
    command = TempoCommand(commands2.Subsystem(), robot.pose, robot.reset, robot.drive,
                           route._new_runtime_for_testing, "force_reset", _clock=lambda: robot.t)
    warmed = _warm(command)
    assert warmed._segments[0].replan_settings.min_interval_s == 1.0 / 8.0

    rate.value = 4.0
    for poll in ("first", "second"):
        robot.t += 0.25
        command.warmup()
        assert command._warmed_auto is warmed, f"{poll} poll of the new value"
    robot.t += 0.25
    rebuilt = _warm(command)
    assert rebuilt is not warmed
    settings = rebuilt._segments[0].replan_settings
    assert (settings.min_interval_s, settings.blend_duration_s) == (1.0 / 4.0, 0.4)
    command._drop_warmup()


def test_a_setlist_run_with_its_own_commands_follows_the_robot(harness, monkeypatch):
    monkeypatch.setattr(Tempo, "config", classmethod(lambda cls: cls._active_config))
    rate = Entry(8.0)
    parts = Parts()
    parts.replanning = ReplanningConfigs().rate(rate.get)
    monkeypatch.setattr(Tempo, "_active_config", parts.config()._resolved())
    harness.place(_Pose(2.0, 2.0, 0.0))
    path = (Composer.start_at(_Pose(2.0, 2.0, 0.0)).origin_alliance(Alliance.BLUE)
            .replanning(ReplanningConfigs().blend(0.4)).to(_Point(6.0, 2.0)))
    compiled = (Setlist.named("own commands").drive(path).at(1)
                .give_up_after(5.0)._compiled_steps_for_testing())
    factory = _route_for_testing(compiled[1][0])._runtime_factory

    first = factory()
    first._ensure_native()
    rate.value = 4.0
    assert _live_config.poll_now()
    following = factory()
    following._ensure_native()
    try:
        assert first._segments[0].replan_settings.min_interval_s == 1.0 / 8.0
        settings = following._segments[0].replan_settings
        assert (settings.min_interval_s, settings.blend_duration_s) == (1.0 / 4.0, 0.4)
    finally:
        first.close()
        following.close()


def test_no_callable_is_read_on_every_tick(minimal_pack):
    parts, entries = Parts(), []

    def given(number):
        entries.append(Entry(number))
        return entries[-1].get

    state_everything(parts, given)
    Tempo._active_config = parts.config()._resolved()
    robot = _Robot()
    command = _command(robot)
    _start(command, robot)
    try:
        for entry in entries:
            entry.reads = 0
        for _ in range(100):
            _tick(command, robot)
        # two seconds of 20 ms ticks: ten samples at 5 Hz.
        assert all(9 <= entry.reads <= 11 for entry in entries), [e.reads for e in entries]
    finally:
        command.end(True)
