"""every tunable setting takes a plain SI callable, which resolves exactly as the
number it answers, re-derives what depends on it, and leaves the active config
in place when it fails."""

from __future__ import annotations

import json

import pytest

from tempo import _console, _fingerprint, _live_config, _route_config
from tempo.alliance import Alliance
from tempo.composer import Composer
from tempo.config import (
    LimitsConfigs, ModuleConfigs, ReplanningConfigs, RobotFootprint, Sensitivity, TankConfigs,
    TankSideConfigs, TempoConfig, TerrainConfigs,
)
from tempo.swerve_modules import SwerveModules
from tempo.tempo_facade import Tempo
from tempo._geometry import _Point, _Pose

from ._tunable_settings import (
    KINDS, PLANNING, TUNABLES, Entry, Motor, Parts, live_parts, plain_parts, state_everything,
)
from .conftest import requires_native

pytestmark = requires_native

LINEAR_LIMITS = (("max_velocity", "max_velocity_mps"),
                 ("max_acceleration", "max_acceleration_mps2"),
                 ("max_centripetal", "max_centripetal_mps2"))
UNPLANNABLE = (0.0, -1.0, float("nan"), float("inf"))
MODULE_SETTINGS = tuple(tunable for tunable in TUNABLES if tunable.name in (
    "cof", "top_speed", "stator_current_limit", "supply_current_limit"))


@pytest.fixture(autouse=True)
def _reset():
    yield
    _live_config._reset_for_testing()
    Tempo._active_config = None


def _blob(config) -> str:
    """everything the core is told about ``config``."""
    blob, physics_error = _route_config.config_blob(config)
    assert physics_error is None
    return blob


def _ignored_lines(capsys) -> int:
    _console.flush()
    return capsys.readouterr().err.count("[Tempo] live config value ignored")


@pytest.mark.parametrize("kind", KINDS)
@pytest.mark.parametrize("tunable", TUNABLES, ids=repr)
def test_a_callable_resolves_as_the_number_it_answers(tunable, kind):
    entry = Entry(tunable.answer(tunable.value))
    live = live_parts(tunable, entry, kind).config()._resolved()
    plain = plain_parts(tunable).config()._resolved()
    assert _live_config.is_live(live)
    assert not _live_config.is_live(plain)
    assert entry.reads > 0
    assert tunable.read(live) == tunable.read(plain)
    assert _blob(live) == _blob(plain)


def test_every_setting_live_at_once_resolves_as_the_numbers():
    live, plain = Parts(), Parts()
    state_everything(live, lambda number: Entry(number).get)
    state_everything(plain, lambda number: number)
    resolved = live.config()._resolved()
    assert _live_config.is_live(resolved)
    assert _blob(resolved) == _blob(plain.config()._resolved())


@pytest.mark.parametrize("tunable", MODULE_SETTINGS, ids=repr)
def test_a_module_value_re_derives_the_limits_as_the_number_would(tunable):
    entry = Entry(tunable.value)
    before = live_parts(tunable, entry).config()._resolved()
    Tempo._active_config = before
    stated = plain_parts(tunable, tunable.changed).config()._resolved()
    assert stated.constraints != before.constraints or _blob(stated) != _blob(before)

    entry.value = tunable.changed
    assert _live_config.poll_now()
    rebuilt = Tempo._active_config
    assert rebuilt.constraints == stated.constraints
    assert rebuilt.follower_latency_s == stated.follower_latency_s
    assert _blob(rebuilt) == _blob(stated)
    assert not _live_config.same_planning(before, rebuilt)


@pytest.mark.parametrize("tunable", TUNABLES, ids=repr)
def test_a_changed_answer_rebuilds_as_the_new_number(tunable):
    entry = Entry(tunable.answer(tunable.value))
    before = Tempo._active_config = live_parts(tunable, entry).config()._resolved()
    assert not _live_config.poll_now(), "an unchanged answer rebuilds nothing"
    assert Tempo._active_config is before

    entry.value = tunable.answer(tunable.changed)
    assert _live_config.poll_now()
    rebuilt = Tempo._active_config
    assert _live_config.is_live(rebuilt)
    assert _blob(rebuilt) == _blob(plain_parts(tunable, tunable.changed).config()._resolved())
    assert _live_config.same_planning(before, rebuilt) == tunable.follower_gain


@pytest.mark.parametrize("tunable", PLANNING, ids=repr)
def test_a_changed_value_reaches_the_next_route(tunable, minimal_pack):
    entry = Entry(tunable.value)
    Tempo._active_config = live_parts(tunable, entry).config()._resolved()
    route = Composer.start_at(_Pose(2.0, 2.0, 0.0)).origin_alliance(Alliance.BLUE).to(
        _Point(6.0, 2.0))
    first = route._new_runtime_for_testing()
    first._ensure_native()
    entry.value = tunable.changed
    assert _live_config.poll_now()
    following = route._new_runtime_for_testing()
    following._ensure_native()
    try:
        expected = plain_parts(tunable, tunable.changed).config()._resolved()
        assert following._built_config_handle.blob == _blob(expected)
        assert first._built_config_handle.blob != following._built_config_handle.blob, (
            "the route already built keeps what it was built with")
    finally:
        first.close()
        following.close()


@pytest.mark.parametrize("tunable", TUNABLES, ids=repr)
def test_a_raising_callable_keeps_the_active_config_and_prints_one_line(tunable, capsys):
    entry = Entry(tunable.answer(tunable.value))
    before = Tempo._active_config = live_parts(tunable, entry).config()._resolved()
    capsys.readouterr()
    entry.raising = True
    for _ in range(4):
        assert not _live_config.poll_now()
        assert Tempo._active_config is before
    assert _ignored_lines(capsys) == 1

    entry.raising = False
    entry.value = tunable.answer(tunable.changed)
    assert _live_config.poll_now()
    assert tunable.read(Tempo._active_config) == tunable.read(
        plain_parts(tunable, tunable.changed).config()._resolved())


@pytest.mark.parametrize("tunable", TUNABLES, ids=repr)
def test_an_invalid_answer_keeps_the_active_config_and_prints_one_line(tunable, capsys):
    entry = Entry(tunable.answer(tunable.value))
    before = Tempo._active_config = live_parts(tunable, entry).config()._resolved()
    capsys.readouterr()
    entry.value = tunable.invalid
    for _ in range(4):
        assert not _live_config.poll_now()
        assert Tempo._active_config is before
    assert _ignored_lines(capsys) == 1

    entry.value = tunable.answer(tunable.changed)
    assert _live_config.poll_now()
    assert _blob(Tempo._active_config) == _blob(
        plain_parts(tunable, tunable.changed).config()._resolved())


@pytest.mark.parametrize("tunable", TUNABLES, ids=repr)
def test_a_later_plain_number_drops_the_callable(tunable):
    entry = Entry(tunable.answer(tunable.value))
    parts = live_parts(tunable, entry)
    tunable.plain(parts, tunable.changed)
    entry.reads = 0
    config = parts.config()._resolved()
    assert not _live_config.is_live(config)
    assert entry.reads == 0, "the dropped callable is never read"
    assert _blob(config) == _blob(plain_parts(tunable, tunable.changed).config()._resolved())


@pytest.mark.parametrize("tunable", TUNABLES, ids=repr)
def test_a_later_callable_replaces_a_plain_number(tunable):
    parts = plain_parts(tunable, tunable.changed)
    entry = Entry(tunable.answer(tunable.value))
    tunable.live(parts, entry.get)
    config = parts.config()._resolved()
    assert _live_config.is_live(config)
    assert _blob(config) == _blob(plain_parts(tunable).config()._resolved())


def test_a_named_sensitivity_drops_a_drift_callable():
    entry = Entry(0.3)
    replanning = ReplanningConfigs().drift(entry.get).drift(Sensitivity.HIGH)
    parts = Parts()
    parts.replanning = replanning
    entry.reads = 0
    config = parts.config()._resolved()
    assert not _live_config.is_live(config)
    assert entry.reads == 0
    stated = Parts()
    stated.replanning = ReplanningConfigs().drift(Sensitivity.HIGH)
    assert _blob(config) == _blob(stated.config()._resolved())


def test_a_drift_callable_is_an_exact_threshold_even_at_the_default():
    parts = Parts()
    parts.replanning = ReplanningConfigs().drift(lambda: 0.25)
    config = parts.config()._resolved()
    assert config.replan_settings.tracking_error_threshold_m == 0.25


def test_a_group_changed_after_it_was_given_leaves_the_config_as_stated():
    entry = Entry(1.2)
    module = (ModuleConfigs().wheel_radius(0.0508).motor(Motor()).ratio(6.75)
              .cof(entry.get).top_speed(4.3).stator_current_limit(60.0))
    terrain = TerrainConfigs().default_cap(lambda: 2.0)
    replanning = ReplanningConfigs().rate(lambda: 8.0)
    parts = Parts()
    parts.module, parts.terrain, parts.replanning = module, terrain, replanning
    config = parts.config()
    module.cof(0.5)
    terrain.default_cap(9.0)
    replanning.rate(1.0)
    resolved = config._resolved()
    assert resolved.module_config.wheel_cof == 1.2
    assert resolved.terrain.default_cap_mps == 2.0
    assert resolved.replan_settings.min_interval_s == 1.0 / 8.0


def test_a_configured_robot_reads_its_caps_as_numbers():
    parts = Parts()
    parts.terrain = TerrainConfigs().default_cap(lambda: 2.0).cap("bumpLeft", lambda: 1.5)
    terrain = parts.config()._resolved().terrain
    assert terrain.default_cap_mps == 2.0
    assert terrain.per_id_caps == {"bumpLeft": 1.5}
    assert terrain.cap_for("bumpLeft") == 1.5
    assert terrain.cap_for("other") == 2.0


def test_a_terrain_group_with_a_callable_answers_its_cap():
    terrain = TerrainConfigs().default_cap(lambda: 2.0).cap("bumpLeft", lambda: 1.5)
    assert terrain.cap_for("bumpLeft") == 1.5
    assert terrain.cap_for("other") == 2.0


def test_configure_copies_a_live_constant_used_twice(minimal_pack):
    entries = {}
    parts = Parts()
    for tunable in PLANNING:
        entries[tunable.name] = Entry(tunable.value)
        tunable.live(parts, entries[tunable.name].get)
    constant = parts.config()
    pack = Tempo.pack()
    for _ in range(2):
        constant.with_game_pack(pack)
        Tempo.configure(constant)
        assert _live_config.is_live(Tempo.config())
    constant.with_lag(0.2)
    entries["cof"].value = 0.9
    assert _live_config.poll_now()
    assert Tempo.config().module_config.wheel_cof == 0.9
    assert Tempo.config().follower_latency_s == 0.03, "a change after configure is not installed"


TERRAIN_CAPS = (
    ("default", lambda terrain, value: terrain.default_cap(value),
     lambda config: config.terrain.default_cap_mps),
    ("bumpLeft", lambda terrain, value: terrain.cap("bumpLeft", value),
     lambda config: config.terrain.per_id_caps["bumpLeft"]),
)


@pytest.mark.parametrize("cap, give, read", TERRAIN_CAPS, ids=("default_cap", "cap"))
def test_a_terrain_cap_answering_nan_keeps_the_cap_and_prints_one_line(cap, give, read, capsys):
    answer = [1.5]
    parts = Parts()
    give(parts.terrain, lambda: answer[0])
    before = Tempo._active_config = parts.config()._resolved()
    capsys.readouterr()
    answer[0] = float("nan")
    for _ in range(4):
        assert not _live_config.poll_now()
        assert Tempo._active_config is before
        assert read(Tempo._active_config) == 1.5
    _console.flush()
    err = capsys.readouterr().err
    assert err.count("[Tempo] live config value ignored") == 1
    assert f"terrain cap {cap} must be a number; got NaN" in err

    answer[0] = 0.9
    assert _live_config.poll_now()
    assert read(Tempo._active_config) == 0.9


@pytest.mark.parametrize("cap, give, read", TERRAIN_CAPS, ids=("default_cap", "cap"))
def test_a_terrain_cap_answering_nan_at_configure_is_refused(cap, give, read):
    parts = Parts()
    give(parts.terrain, lambda: float("nan"))
    with pytest.raises(ValueError, match=f"terrain cap {cap} must be a number; got NaN"):
        parts.config()._resolved()


@pytest.mark.parametrize("value", (float("inf"), float("-inf"), 0.0, -1.0), ids=str)
@pytest.mark.parametrize("cap, give, read", TERRAIN_CAPS, ids=("default_cap", "cap"))
def test_a_terrain_cap_answer_that_is_a_number_resolves_as_that_number(cap, give, read, value):
    live, plain = Parts(), Parts()
    give(live.terrain, lambda: value)
    give(plain.terrain, value)
    assert _blob(live.config()._resolved()) == _blob(plain.config()._resolved())


def test_reading_a_group_refuses_a_nan_answer_from_either_cap():
    with pytest.raises(ValueError, match="terrain cap default must be a number"):
        TerrainConfigs().default_cap(lambda: float("nan")).cap("bump", 1.0).cap_for("bump")
    with pytest.raises(ValueError, match="terrain cap bump must be a number"):
        TerrainConfigs().default_cap(2.0).cap("bump", lambda: float("nan")).cap_for("other")


def test_a_preset_takes_its_current_limits_as_numbers():
    gear = SwerveModules.SdsMk4iGear.L3
    with pytest.raises(TypeError, match="stator_current_limit"):
        SwerveModules.SDS.MK4i(gear, Motor(), lambda: 60.0)
    with pytest.raises(TypeError, match="supply_current_limit"):
        SwerveModules.SDS.MK4i(gear, Motor(), 60.0, lambda: 50.0)
    live = SwerveModules.SDS.MK4i(gear, Motor(), 60.0).stator_current_limit(lambda: 55.0)
    assert live.drive_current_limit_a == 55.0


@pytest.mark.parametrize("value", UNPLANNABLE, ids=str)
@pytest.mark.parametrize("setter, label", LINEAR_LIMITS)
def test_a_linear_limit_refuses_a_value_that_cannot_plan_on_its_call(setter, label, value):
    with pytest.raises(ValueError) as refused:
        getattr(LimitsConfigs(), setter)(value)
    assert str(refused.value) == f"{label} must be positive; got {value}"


@pytest.mark.parametrize("value", UNPLANNABLE, ids=str)
@pytest.mark.parametrize("setter, label", LINEAR_LIMITS)
def test_a_linear_limit_answer_that_cannot_plan_keeps_the_active_config(
        setter, label, value, capsys):
    answer = [3.0]
    parts = Parts()
    getattr(parts.limits, setter)(lambda: answer[0])
    before = Tempo._active_config = parts.config()._resolved()
    capsys.readouterr()
    answer[0] = value
    for _ in range(3):
        assert not _live_config.poll_now()
        assert Tempo._active_config is before
    _console.flush()
    err = capsys.readouterr().err
    assert err.count("[Tempo] live config value ignored") == 1
    assert f"{label} must be positive; got {value}" in err


@pytest.mark.parametrize("setter", ("max_angular_velocity", "max_angular_acceleration"))
def test_an_angular_limit_takes_infinity_and_refuses_a_negative_or_nan(setter):
    infinity = float("inf")
    for bad in (-1.0, float("nan")):
        with pytest.raises(ValueError):
            getattr(LimitsConfigs(), setter)(bad)
    answer = [3.0]
    parts = Parts()
    getattr(parts.limits, setter)(lambda: answer[0])
    before = Tempo._active_config = parts.config()._resolved()
    for bad in (-1.0, float("nan")):
        answer[0] = bad
        assert not _live_config.poll_now()
        assert Tempo._active_config is before
    answer[0] = infinity
    assert _live_config.poll_now()
    stated = Parts()
    getattr(stated.limits, setter)(infinity)
    assert _blob(Tempo._active_config) == _blob(stated.config()._resolved())


def test_a_live_config_prints_each_calibration_warning_once_off_the_loop(monkeypatch):
    """a rebuild runs on the robot loop, where a write to the console can hold it."""
    speed = [4.3]
    parts = Parts()
    parts.module.top_speed(lambda: speed[0])
    Tempo._active_config = parts.config()._resolved()
    written = []
    monkeypatch.setattr(_console, "say_here", lambda *a, **k: pytest.fail("wrote on the loop"))
    monkeypatch.setattr(_console, "say", lambda *a, **k: written.append(a[0]))
    for _ in range(3):
        speed[0] = 4.15
        assert _live_config.poll_now()
        speed[0] = 4.3
        assert _live_config.poll_now()
    assert len(written) == 1, "a speed that leaves most of the current to losses warns once"
    speed[0] = 4.14
    assert _live_config.poll_now()
    assert len(written) == 2, "a new value's warning is a new line"


def test_a_warning_at_the_first_resolve_is_not_repeated_by_a_rebuild(monkeypatch):
    written = []
    monkeypatch.setattr(_console, "say", lambda *a, **k: written.append(a[0]))
    speed, margin = [4.1], [0.1]
    parts = Parts()
    parts.module.top_speed(lambda: speed[0])
    parts.top.with_obstacle_margin(lambda: margin[0])
    Tempo._active_config = parts.config()._resolved()
    assert len(written) == 1
    margin[0] = 0.2
    assert _live_config.poll_now()
    assert len(written) == 1


def _tank_config(stated_margin):
    side = (TankSideConfigs().motor(Motor()).ratio(6.75).motor_count(2).wheel_radius(0.0508)
            .stator_current_limit(35.0))
    return (TempoConfig()
            .with_tank(TankConfigs().left(side).right(side).top_speed(4.3).track_width(0.6))
            .with_mass(54.0).with_footprint(RobotFootprint.circle(0.4))
            .with_obstacle_margin(stated_margin))


def _record_console(monkeypatch):
    here, thread = [], []
    monkeypatch.setattr(_console, "say_here", lambda *a, **k: here.append(a[0]))
    monkeypatch.setattr(_console, "say", lambda *a, **k: thread.append(a[0]))
    return here, thread


def test_reading_a_live_tank_config_prints_each_warning_once(monkeypatch):
    here, thread = _record_console(monkeypatch)
    margin = [0.1]
    config = _tank_config(lambda: margin[0])
    for _ in range(5):
        assert config.constraints.max_velocity_mps == 4.3
    Tempo._active_config = config._resolved()
    for value in (0.2, 0.3):
        margin[0] = value
        assert _live_config.poll_now()
    assert not here, "a live config's warnings go to the console thread"
    assert len(thread) == 2
    assert sum("left gearbox" in line for line in thread) == 1
    assert sum("right gearbox" in line for line in thread) == 1


def test_a_plain_tank_config_prints_its_warnings_where_it_is_configured(monkeypatch):
    here, thread = _record_console(monkeypatch)
    config = _tank_config(0.1)
    for _ in range(5):
        assert config.constraints.max_velocity_mps == 4.3
    assert len(here) == 2
    assert not thread


def test_reading_a_live_swerve_config_prints_each_warning_once(monkeypatch):
    here, thread = _record_console(monkeypatch)
    parts = Parts()
    parts.module.top_speed(lambda: 4.1)
    config = parts.config()
    for _ in range(5):
        assert config.constraints.max_velocity_mps == 4.1
    assert not here
    assert len(thread) == 1


def test_a_refused_combination_is_not_built_again_until_an_answer_changes(capsys):
    entry = Entry(0.3)
    parts = Parts()
    parts.replanning.drift(entry.get)
    before = Tempo._active_config = parts.config()._resolved()
    recipe = _live_config.recipe_of(before)
    rebuild, calls = recipe._rebuild, []

    def refuses_the_first(answers):
        calls.append(1)
        if len(calls) == 1:
            raise RuntimeError("the build failed")
        return rebuild(answers)

    recipe._rebuild = refuses_the_first
    capsys.readouterr()
    entry.value = 0.45
    for _ in range(3):
        assert not _live_config.poll_now()
    assert Tempo._active_config is before
    assert len(calls) == 1, "the same answers would fail the same way"
    assert _ignored_lines(capsys) == 1
    entry.value = 0.5
    assert _live_config.poll_now(), "a new answer is built"
    assert Tempo._active_config.replan_settings.tracking_error_threshold_m == 0.5
    assert not _live_config.poll_now(), "an installed answer is not built again"
    assert len(calls) == 2


NOT_FINITE = (float("nan"), float("inf"), float("-inf"))
BAD_REPLANNING = tuple(
    (setting, start, value, message.format(value))
    for setting, start, values, message in (
        ("drift", 0.3, NOT_FINITE + (0.0, -1.0), "drift threshold must be positive; got {}"),
        ("rate", 8.0, NOT_FINITE + (0.0, -1.0), "replan rate must be positive; got {} Hz"),
        ("blend", 0.2, NOT_FINITE + (-1.0,), "blend duration must be >= 0; got {}"),
    )
    for value in values)
BAD_REPLANNING_IDS = tuple(f"{case[0]}={case[2]}" for case in BAD_REPLANNING)


@pytest.mark.parametrize("setting, start, value, message", BAD_REPLANNING, ids=BAD_REPLANNING_IDS)
def test_a_bad_plain_replanning_value_is_refused_on_its_call(setting, start, value, message):
    with pytest.raises(ValueError) as refused:
        getattr(ReplanningConfigs(), setting)(value)
    assert str(refused.value) == message


@pytest.mark.parametrize("setting, start, value, message", BAD_REPLANNING, ids=BAD_REPLANNING_IDS)
def test_a_bad_replanning_answer_keeps_the_active_config_and_prints_one_line(
        setting, start, value, message, capsys):
    entry = Entry(start)
    parts = Parts()
    getattr(parts.replanning, setting)(entry.get)
    before = Tempo._active_config = parts.config()._resolved()
    capsys.readouterr()
    entry.value = value
    for _ in range(3):
        assert not _live_config.poll_now()
        assert Tempo._active_config is before
    _console.flush()
    err = capsys.readouterr().err
    assert err.count("[Tempo] live config value ignored") == 1
    assert message in err


def test_a_blend_of_zero_means_no_blend_as_a_number_and_as_an_answer(minimal_pack):
    answer = [0.2]
    live, plain = Parts(), Parts()
    live.replanning.blend(lambda: answer[0])
    plain.replanning.blend(0.0)
    Tempo._active_config = live.config()._resolved()
    answer[0] = 0.0
    assert _live_config.poll_now()
    assert Tempo.config().replan_settings.blend_duration_s == 0.0
    assert _blob(Tempo.config()) == _blob(plain.config()._resolved())
    assert _route_config.config_handle(Tempo.config()).core_refusal is None


@pytest.mark.parametrize("setting, value", (
    ("drift", float("nan")), ("drift", float("inf")),
    ("blend", float("nan")), ("blend", float("inf")),
    ("rate", float("nan")), ("rate", float("inf")),
))
def test_a_legs_answer_refused_by_its_rule_takes_the_robots_value(
        setting, value, minimal_pack, capsys):
    robot = Parts()
    robot.replanning = ReplanningConfigs().drift(0.3).rate(8.0).blend(0.2)
    Tempo._active_config = robot.config()._resolved()
    replanning = getattr(ReplanningConfigs(), setting)(lambda: value)
    capsys.readouterr()
    settings = _leg_settings(_route_with(replanning))
    assert settings == Tempo.config().replan_settings
    assert _ignored_lines(capsys) == 1


def test_a_leg_with_several_failing_callables_prints_one_line(minimal_pack, capsys):
    Tempo._active_config = Parts().config()._resolved()
    replanning = (ReplanningConfigs().drift(lambda: float("nan")).rate(lambda: float("nan"))
                  .blend(lambda: float("nan")))
    capsys.readouterr()
    _leg_settings(_route_with(replanning))
    assert _ignored_lines(capsys) == 1


@pytest.mark.parametrize("value", (float("nan"), float("inf"), 0.0, -1.0), ids=str)
@pytest.mark.parametrize("cap, give, read", TERRAIN_CAPS, ids=("default_cap", "cap"))
def test_a_plain_terrain_cap_stays_as_the_shared_fixture_states(cap, give, read, value):
    parts = Parts()
    give(parts.terrain, value)
    assert not _live_config.is_live(parts.config()._resolved())
    assert parts.terrain.cap_for("bumpLeft") == float("inf")


def _route_with(replanning, legs: int = 1):
    route = (Composer.start_at(_Pose(2.0, 2.0, 0.0)).origin_alliance(Alliance.BLUE)
             .replanning(replanning))
    for leg in range(legs):
        route = route.to(_Point(4.0 + 2.0 * leg, 2.0))
    return route


def _leg_settings(route, leg: int = 0):
    auto = route._new_runtime_for_testing()
    try:
        return auto._segments[leg].replan_settings
    finally:
        auto.close()


@pytest.mark.parametrize("kind", KINDS)
def test_a_legs_callables_are_read_when_the_route_is_built(kind, minimal_pack):
    Tempo._active_config = Parts().config()._resolved()
    drift, rate, blend = Entry(0.4), Entry(5.0), Entry(0.15)
    make = KINDS[kind]
    route = _route_with(ReplanningConfigs().drift(make(drift)).rate(make(rate))
                        .blend(make(blend)))
    assert (drift.reads, rate.reads, blend.reads) == (0, 0, 0), "nothing is read while authoring"

    settings = _leg_settings(route)
    assert settings.tracking_error_threshold_m == 0.4
    assert settings.min_interval_s == 1.0 / 5.0
    assert settings.blend_duration_s == 0.15
    assert (drift.reads, rate.reads, blend.reads) == (1, 1, 1)

    drift.value, rate.value, blend.value = 0.6, 2.0, 0.35
    kept = _leg_settings(route)
    assert kept == settings, "the built route keeps the values it read"
    assert (drift.reads, rate.reads, blend.reads) == (1, 1, 1)

    next_route = _route_with(ReplanningConfigs().drift(make(drift)).rate(make(rate))
                             .blend(make(blend)))
    fresh = _leg_settings(next_route)
    assert fresh.tracking_error_threshold_m == 0.6
    assert fresh.min_interval_s == 1.0 / 2.0
    assert fresh.blend_duration_s == 0.35


def test_a_legs_answer_resolves_as_the_number_it_answers(minimal_pack):
    Tempo._active_config = Parts().config()._resolved()
    live = _leg_settings(_route_with(
        ReplanningConfigs().drift(lambda: 0.25).rate(lambda: 8.0).blend(lambda: 0.3)))
    plain = _leg_settings(_route_with(ReplanningConfigs().drift(0.25).rate(8.0).blend(0.3)))
    assert live == plain


def test_legs_under_one_call_read_each_callable_once(minimal_pack):
    Tempo._active_config = Parts().config()._resolved()
    drift = Entry(0.4)
    route = _route_with(ReplanningConfigs().drift(drift.get), legs=3)
    auto = route._new_runtime_for_testing()
    try:
        assert {leg.replan_settings.tracking_error_threshold_m for leg in auto._segments} == {0.4}
    finally:
        auto.close()
    assert drift.reads == 1


@pytest.mark.parametrize("failure", ("raises", "invalid"))
@pytest.mark.parametrize("setting, field", (
    ("drift", "tracking_error_threshold_m"),
    ("rate", "min_interval_s"),
    ("blend", "blend_duration_s"),
))
def test_a_legs_failing_callable_takes_the_robots_value_and_prints_one_line(
        setting, field, failure, minimal_pack, capsys):
    robot_parts = Parts()
    robot_parts.replanning = ReplanningConfigs().drift(0.3).rate(8.0).blend(0.2)
    Tempo._active_config = robot_parts.config()._resolved()
    robot = Tempo.config().replan_settings
    entry = Entry(-1.0)
    entry.raising = failure == "raises"
    # the other settings stay this leg's own
    replanning = ReplanningConfigs().drift(0.5).rate(4.0).blend(0.1)
    getattr(replanning, setting)(entry.get)
    capsys.readouterr()

    settings = _leg_settings(_route_with(replanning, legs=2))
    assert getattr(settings, field) == getattr(robot, field)
    for name, own in (("tracking_error_threshold_m", 0.5), ("min_interval_s", 1.0 / 4.0),
                      ("blend_duration_s", 0.1)):
        if name != field:
            assert getattr(settings, name) == own
    assert _ignored_lines(capsys) == 1


def test_a_legs_callable_reaches_the_core(minimal_pack):
    Tempo._active_config = Parts().config()._resolved()
    route = _route_with(ReplanningConfigs().drift(lambda: 0.37))
    auto = route._new_runtime_for_testing()
    try:
        auto._ensure_native()
        document = json.loads(auto._built_route_json())
        assert document["segments"][0]["replan"]["trackingErrorThresholdM"] == 0.37
    finally:
        auto.close()


def _robot_with_live_replanning():
    """an installed robot config whose drift, rate and blend answer from entries."""
    drift, rate, blend = Entry(0.3), Entry(8.0), Entry(0.2)
    parts = Parts()
    parts.replanning = ReplanningConfigs().drift(drift.get).rate(rate.get).blend(blend.get)
    Tempo._active_config = parts.config()._resolved()
    return drift, rate, blend


def _built(route):
    auto = route._new_runtime_for_testing()
    auto._ensure_native()
    return auto


def _core_replan(auto, leg: int = 0) -> tuple:
    """the leg's replanning as the core was handed it."""
    block = json.loads(auto._built_route_json())["segments"][leg]["replan"]
    return block["trackingErrorThresholdM"], block["minIntervalS"], block["blendDurationS"]


@pytest.mark.parametrize("stated", ("drift", "rate", "blend"))
def test_a_leg_follows_the_robots_live_values_for_what_it_leaves_out(stated, minimal_pack):
    drift, rate, blend = _robot_with_live_replanning()
    own = {"drift": 0.5, "rate": 4.0, "blend": 0.1}
    route = _route_with(getattr(ReplanningConfigs(), stated)(own[stated]))

    def expected(robot_drift, robot_rate, robot_blend):
        return (own["drift"] if stated == "drift" else robot_drift,
                1.0 / (own["rate"] if stated == "rate" else robot_rate),
                own["blend"] if stated == "blend" else robot_blend)

    first = _built(route)
    assert _core_replan(first) == expected(0.3, 8.0, 0.2)
    drift.value, rate.value, blend.value = 0.6, 2.0, 0.35
    assert _live_config.poll_now()
    following = _built(route)
    try:
        assert _core_replan(following) == expected(0.6, 2.0, 0.35)
        settings = following._segments[0].replan_settings
        assert (settings.tracking_error_threshold_m, settings.min_interval_s,
                settings.blend_duration_s) == expected(0.6, 2.0, 0.35)
        assert _core_replan(first) == expected(0.3, 8.0, 0.2), "a built route keeps its values"
    finally:
        first.close()
        following.close()


def test_a_legs_sensitivity_scales_the_robots_live_derived_threshold(minimal_pack):
    tolerance = Entry(0.1)
    parts = Parts()
    parts.top.with_tolerance(tolerance.get, 0.05)
    Tempo._active_config = parts.config()._resolved()
    route = _route_with(ReplanningConfigs().drift(Sensitivity.HIGH))
    first = _built(route)
    assert _core_replan(first)[0] == pytest.approx(0.15)
    tolerance.value = 0.2
    assert _live_config.poll_now()
    following = _built(route)
    try:
        assert _core_replan(following)[0] == pytest.approx(0.3)
    finally:
        first.close()
        following.close()


def test_a_legs_stated_callable_keeps_its_value_while_the_rest_follow(minimal_pack):
    _, rate, _ = _robot_with_live_replanning()
    blend = Entry(0.15)
    route = _route_with(ReplanningConfigs().blend(blend.get))
    first = _built(route)
    blend.value = 0.45
    rate.value = 2.0
    assert _live_config.poll_now()
    following = _built(route)
    try:
        assert _core_replan(following)[1:] == (1.0 / 2.0, 0.15)
        assert blend.reads == 1, "a leg's callable is read once, as its route is built"
    finally:
        first.close()
        following.close()


def test_a_legs_failed_callable_follows_the_robots_live_value(minimal_pack):
    _, _, robot_blend = _robot_with_live_replanning()
    failing = Entry(0.15)
    failing.raising = True
    route = _route_with(ReplanningConfigs().blend(failing.get))
    first = _built(route)
    assert _core_replan(first)[2] == 0.2
    robot_blend.value = 0.35
    assert _live_config.poll_now()
    following = _built(route)
    try:
        assert _core_replan(following)[2] == 0.35
    finally:
        first.close()
        following.close()


def test_a_leg_stating_every_setting_ignores_the_robots_live_values(minimal_pack):
    drift, rate, blend = _robot_with_live_replanning()
    route = _route_with(ReplanningConfigs().drift(0.5).rate(4.0).blend(0.1))
    first = _built(route)
    drift.value, rate.value, blend.value = 0.6, 2.0, 0.35
    assert _live_config.poll_now()
    following = _built(route)
    try:
        assert _core_replan(following) == _core_replan(first) == (0.5, 1.0 / 4.0, 0.1)
        assert following._built_route is first._built_route, "the same route is read once"
    finally:
        first.close()
        following.close()


def test_a_route_holds_one_reading_however_many_robot_values_it_passed(minimal_pack):
    _, rate, _ = _robot_with_live_replanning()
    route = _route_with(ReplanningConfigs().blend(0.4))
    autos = []
    try:
        for value in (8.0, 6.0, 5.0, 4.0, 3.0):
            rate.value = value
            _live_config.poll_now()
            autos.append(_built(route))
        autos.append(_built(route))
        assert autos[-1]._built_route is autos[-2]._built_route
        assert len(route._freeze()["route_slot"]._routes) == 1
    finally:
        for auto in autos:
            auto.close()


def test_routes_frozen_across_a_live_change_compare_by_what_they_state(minimal_pack):
    _, rate, _ = _robot_with_live_replanning()
    before = _route_with(ReplanningConfigs().blend(0.4))
    before._freeze()
    rate.value = 2.0
    assert _live_config.poll_now()
    after = _route_with(ReplanningConfigs().blend(0.4))
    assert _fingerprint.of(before) == _fingerprint.of(after)
    assert _fingerprint.of(before) != _fingerprint.of(
        _route_with(ReplanningConfigs().blend(0.5)))
