"""a tunable change never rebuilds the config on the robot loop: the loop reads
the callables and hands their answers to a helper, a later tick installs the
finished config with one swap, and each setting is checked on its own."""

from __future__ import annotations

import threading
import time

import pytest

pytest.importorskip("wpimath")

from tempo import _background, _console, _live_config  # noqa: E402
from tempo.config import LimitsConfigs, ReplanningConfigs  # noqa: E402
from tempo.tempo_facade import Tempo  # noqa: E402
from tempo.types import PIDConstants  # noqa: E402

from ._robotpy import kraken_x60_foc  # noqa: E402
from ._tunable_settings import (  # noqa: E402
    TUNABLES, Entry, Motor, Parts, live_parts, plain_parts, state_everything,
)
from .conftest import requires_native  # noqa: E402

pytestmark = requires_native


@pytest.fixture(autouse=True)
def _reset():
    yield
    _settle()
    _live_config._reset_for_testing()
    Tempo._active_config = None


@pytest.fixture
def off_the_loop(monkeypatch):
    """the robot's planning mode, where the loop never waits for a helper."""
    monkeypatch.setattr(_background, "loop_waits", lambda: False)


def _settle() -> None:
    task = _live_config._rebuilding
    if task is not None:
        task._finished.wait(10.0)


def _landed() -> bool:
    """wait for the rebuild in flight and install it, as a later tick does."""
    _settle()
    return _live_config.land()


def _ignored(capsys) -> list:
    _console.flush()
    return [line for line in capsys.readouterr().err.splitlines()
            if "[Tempo] live config value ignored" in line]


class _Gate:
    """holds each rebuild until the test opens it, and records what it built."""

    def __init__(self, recipe, entry_reader) -> None:
        self.open = threading.Event()
        self.started = threading.Event()
        self.threads = []
        self.built = []
        rebuild = recipe._rebuild

        def held(answers):
            self.threads.append(threading.current_thread())
            self.built.append(answers[entry_reader])
            self.started.set()
            assert self.open.wait(10.0)
            return rebuild(answers)

        recipe._rebuild = held


def _reader_of(recipe, setting: str):
    return dict(recipe._live.items())[setting]


def _wpilib_parts() -> Parts:
    return Parts(kraken_x60_foc(1))


def _speed_config(entry, kp=None):
    parts = _wpilib_parts()
    parts.limits = LimitsConfigs().max_velocity(entry.get)
    if kp is not None:
        parts.top.with_pid(kp.get, 4.0)
    return parts.config()._resolved()


def test_a_new_answer_is_built_on_a_helper_and_a_later_tick_installs_it(off_the_loop):
    entry = Entry(3.0)
    before = Tempo._active_config = _speed_config(entry)
    recipe = _live_config.recipe_of(before)
    gate = _Gate(recipe, _reader_of(recipe, "limits.max_velocity"))
    entry.value = 2.5

    assert not _live_config.poll_now(), "the loop hands the answers over and returns"
    assert gate.started.wait(5.0)
    assert gate.threads[0] is not threading.current_thread()
    assert Tempo._active_config is before, "nothing changes until the build has finished"
    assert not _live_config.land(), "a build still running is left to run"

    gate.open.set()
    assert _landed()
    assert Tempo._active_config.constraints.max_velocity_mps == 2.5
    assert _live_config.is_live(Tempo._active_config)
    assert not _live_config.poll_now(), "the installed answers are not built again"
    assert _live_config._rebuilding is None


def test_a_helper_runs_no_team_code(off_the_loop):
    loop = threading.current_thread()
    seen = set()

    class Recording(Entry):
        def get(self):
            seen.add(threading.current_thread())
            return super().get()

    entries = []

    def given(number):
        entries.append(Recording(number))
        return entries[-1].get

    parts = _wpilib_parts()
    state_everything(parts, given)
    Tempo._active_config = parts.config()._resolved()
    for entry in entries:
        entry.value = entry.value * 0.97
    _live_config.poll_now()
    assert _landed()
    assert seen == {loop}
    assert Tempo._active_config.constraints.max_velocity_mps == pytest.approx(3.5 * 0.97)


@pytest.mark.parametrize("tunable", TUNABLES, ids=repr)
def test_a_value_built_on_the_helper_resolves_as_the_number(tunable, off_the_loop):
    from tempo import _route_config
    entry = Entry(tunable.answer(tunable.value))
    motor = kraken_x60_foc(1)
    Tempo._active_config = live_parts(tunable, entry, motor=motor).config()._resolved()
    entry.value = tunable.answer(tunable.changed)
    moved = _live_config.poll_now()
    assert moved or _landed()
    expected = plain_parts(tunable, tunable.changed, motor=motor).config()._resolved()
    assert _route_config.config_blob(Tempo._active_config)[0] == (
        _route_config.config_blob(expected)[0])


def test_one_rebuild_runs_at_a_time_and_the_newest_answers_win(off_the_loop):
    entry = Entry(3.0)
    Tempo._active_config = _speed_config(entry)
    recipe = _live_config.recipe_of(Tempo._active_config)
    gate = _Gate(recipe, _reader_of(recipe, "limits.max_velocity"))
    entry.value = 2.9
    _live_config.poll_now()
    assert gate.started.wait(5.0)
    for value in (2.8, 2.7, 2.6):
        entry.value = value
        _live_config.poll_now()
        assert len(gate.built) == 1, "a second rebuild waits for the first"
    gate.open.set()
    assert _landed()
    assert Tempo._active_config.constraints.max_velocity_mps == 2.9
    assert _landed(), "the newest answers go next, without waiting for a poll"
    assert Tempo._active_config.constraints.max_velocity_mps == 2.6
    assert gate.built == [2.9, 2.6]
    assert not _live_config.poll_now()
    assert _live_config._rebuilding is None


def test_answers_that_return_while_a_build_runs_end_on_the_newest(off_the_loop):
    entry = Entry(3.0)
    Tempo._active_config = _speed_config(entry)
    recipe = _live_config.recipe_of(Tempo._active_config)
    gate = _Gate(recipe, _reader_of(recipe, "limits.max_velocity"))
    entry.value = 2.9
    _live_config.poll_now()
    assert gate.started.wait(5.0)
    entry.value = 3.0
    _live_config.poll_now()
    gate.open.set()
    _landed()
    _landed()
    _live_config.poll_now()
    _landed()
    assert Tempo._active_config.constraints.max_velocity_mps == 3.0


def test_gains_reach_the_config_on_the_loop_while_a_rebuild_runs(off_the_loop):
    speed, kp = Entry(3.0), Entry(5.0)
    before = Tempo._active_config = _speed_config(speed, kp)
    recipe = _live_config.recipe_of(before)
    gate = _Gate(recipe, _reader_of(recipe, "limits.max_velocity"))
    speed.value, kp.value = 2.5, 7.0

    assert _live_config.poll_now(), "gains apply on the tick that reads them"
    applied = Tempo._active_config
    assert applied.gains.kp_xy == 7.0
    assert applied.constraints.max_velocity_mps == 3.0, "the limit waits for its rebuild"
    assert gate.started.wait(5.0)

    kp.value = 9.0
    assert _live_config.poll_now()
    assert Tempo._active_config.gains.kp_xy == 9.0
    gate.open.set()
    assert _landed()
    installed = Tempo._active_config
    assert installed.constraints.max_velocity_mps == 2.5
    assert installed.gains.kp_xy == 9.0, "a build from older answers keeps the newest gains"
    assert not _live_config.poll_now()


def test_gains_alone_never_start_a_rebuild(off_the_loop):
    speed, kp = Entry(3.0), Entry(5.0)
    Tempo._active_config = _speed_config(speed, kp)
    kp.value = 7.0
    assert _live_config.poll_now()
    assert Tempo._active_config.gains.kp_xy == 7.0
    assert _live_config._rebuilding is None


def test_a_build_for_a_config_replaced_meanwhile_is_dropped(off_the_loop):
    entry = Entry(3.0)
    Tempo._active_config = _speed_config(entry)
    recipe = _live_config.recipe_of(Tempo._active_config)
    gate = _Gate(recipe, _reader_of(recipe, "limits.max_velocity"))
    entry.value = 2.5
    _live_config.poll_now()
    assert gate.started.wait(5.0)
    other = Tempo._active_config = _speed_config(Entry(1.5))
    gate.open.set()
    assert not _landed()
    assert Tempo._active_config is other


def test_every_config_a_route_can_read_is_whole(off_the_loop):
    """two settings moved together are never seen half applied."""
    answer = Entry(3.0)
    parts = _wpilib_parts()
    parts.limits = LimitsConfigs().max_velocity(answer.get)
    parts.replanning = ReplanningConfigs().blend(lambda: answer.value / 10.0)
    Tempo._active_config = parts.config()._resolved()
    stop = threading.Event()
    torn = []

    def read() -> None:
        while not stop.is_set():
            config = Tempo._active_config
            speed = config.constraints.max_velocity_mps
            blend = config.replan_settings.blend_duration_s
            if blend != pytest.approx(speed / 10.0):
                torn.append((speed, blend))

    reader = threading.Thread(target=read, daemon=True)
    reader.start()
    try:
        for step in range(40):
            answer.value = 2.0 + 0.02 * step
            _live_config.poll_now()
            _landed()
    finally:
        stop.set()
        reader.join(5.0)
    assert not torn
    assert Tempo._active_config.constraints.max_velocity_mps == pytest.approx(2.78)


def test_a_refused_combination_keeps_the_config_and_waits_for_a_new_answer(
        off_the_loop, capsys):
    entry = Entry(3.0)
    before = Tempo._active_config = _speed_config(entry)
    recipe = _live_config.recipe_of(before)
    rebuild, failures, calls = recipe._rebuild, ["no combination", "another reason"], []

    def refuses(answers):
        calls.append(1)
        if failures:
            raise ValueError(failures.pop(0))
        return rebuild(answers)

    recipe._rebuild = refuses
    capsys.readouterr()
    entry.value = 2.5
    for _ in range(3):
        _live_config.poll_now()
        assert not _landed()
        assert Tempo._active_config is before
    assert len(calls) == 1, "the same answers would fail the same way"
    lines = _ignored(capsys)
    assert len(lines) == 1 and "no combination" in lines[0]

    entry.value = 2.4
    _live_config.poll_now()
    assert not _landed()
    lines = _ignored(capsys)
    assert len(lines) == 1 and "another reason" in lines[0], "a different reason is a new line"

    entry.value = 2.3
    _live_config.poll_now()
    assert _landed()
    assert Tempo._active_config.constraints.max_velocity_mps == 2.3
    assert len(calls) == 3


def test_a_gain_moved_beside_a_refused_combination_builds_nothing(off_the_loop):
    speed, kp = Entry(3.0), Entry(5.0)
    before = Tempo._active_config = _speed_config(speed, kp)
    recipe = _live_config.recipe_of(before)
    calls = []

    def refuses(answers):
        calls.append(1)
        raise ValueError("no combination")

    recipe._rebuild = refuses
    speed.value = 2.5
    _live_config.poll_now()
    assert not _landed()
    kp.value = 7.0
    assert _live_config.poll_now(), "the gain still applies"
    assert Tempo._active_config.gains.kp_xy == 7.0
    _landed()
    assert len(calls) == 1


def test_a_start_does_not_wait_for_a_rebuild_in_flight(off_the_loop):
    entry = Entry(3.0)
    before = Tempo._active_config = _speed_config(entry)
    recipe = _live_config.recipe_of(before)
    gate = _Gate(recipe, _reader_of(recipe, "limits.max_velocity"))
    entry.value = 2.5
    _live_config.poll_now()
    assert gate.started.wait(5.0)
    assert not _live_config.land(), "a rebuild in flight is left to run"
    assert Tempo._active_config is before
    gate.open.set()
    assert _landed()


def test_configuring_drops_a_rebuild_under_way(off_the_loop):
    entry = Entry(3.0)
    saved = Tempo._active_config = _speed_config(entry)
    recipe = _live_config.recipe_of(saved)
    gate = _Gate(recipe, _reader_of(recipe, "limits.max_velocity"))
    entry.value = 2.5
    _live_config.poll_now()
    assert gate.started.wait(5.0)
    _live_config.configured()
    gate.open.set()
    assert not _landed()
    assert Tempo._active_config is saved


def test_configuring_restarts_each_settings_last_good_value(capsys):
    entry = Entry(3.0)
    saved = Tempo._active_config = _speed_config(entry)
    entry.value = 2.5
    assert _live_config.poll_now()
    Tempo._active_config = saved
    _live_config.configured()
    entry.value = float("nan")
    assert not _live_config.poll_now(), "a bad answer keeps this config's own value"
    assert Tempo._active_config is saved
    assert len(_ignored(capsys)) == 1


@pytest.mark.parametrize("on_the_helper", (False, True), ids=("loop waits", "helper"))
def test_a_combination_the_drive_cannot_run_keeps_the_active_config(
        on_the_helper, monkeypatch, capsys):
    if on_the_helper:
        monkeypatch.setattr(_background, "loop_waits", lambda: False)
    speed = Entry(4.3)
    parts = _wpilib_parts()
    parts.module.top_speed(speed.get)
    before = Tempo._active_config = parts.config()._resolved()
    capsys.readouterr()
    speed.value = 3.0
    _live_config.poll_now()
    _landed()
    assert Tempo._active_config is before
    lines = _ignored(capsys)
    assert len(lines) == 1 and "cannot overcome" in lines[0]


@pytest.mark.parametrize("on_the_helper", (False, True), ids=("loop waits", "helper"))
def test_one_bad_value_leaves_the_others_to_apply(on_the_helper, monkeypatch, capsys):
    if on_the_helper:
        monkeypatch.setattr(_background, "loop_waits", lambda: False)
    speed, margin, kp = Entry(3.0), Entry(0.1), Entry(5.0)
    parts = _wpilib_parts()
    parts.limits = LimitsConfigs().max_velocity(speed.get)
    parts.top.with_obstacle_margin(margin.get).with_pid(kp.get, 4.0)
    Tempo._active_config = parts.config()._resolved()
    capsys.readouterr()

    speed.value, margin.value, kp.value = float("nan"), 0.2, 7.0
    _live_config.poll_now()
    _landed()
    config = Tempo._active_config
    assert config.constraints.max_velocity_mps == 3.0, "the bad setting keeps its last good value"
    assert config.obstacle_margin_m == 0.2
    assert config.gains.kp_xy == 7.0
    lines = _ignored(capsys)
    assert len(lines) == 1
    assert "limits.max_velocity:" in lines[0] and "got nan" in lines[0]


def test_each_bad_setting_says_so_once_and_a_new_cause_gets_its_own_line(capsys):
    speed, cof = Entry(3.0), Entry(1.2)
    parts = Parts()
    parts.limits = LimitsConfigs().max_velocity(speed.get)
    parts.module.cof(cof.get)
    before = Tempo._active_config = parts.config()._resolved()
    capsys.readouterr()

    speed.value, cof.value = 0.0, -1.0
    for _ in range(3):
        _live_config.poll_now()
    assert Tempo._active_config is before
    lines = _ignored(capsys)
    assert len(lines) == 2
    assert any("limits.max_velocity:" in line for line in lines)
    assert any("module.cof:" in line for line in lines)

    speed.value = -2.0
    for _ in range(3):
        _live_config.poll_now()
    assert not _ignored(capsys), "another bad number refused for the same cause"

    cof.raising = True
    _live_config.poll_now()
    lines = _ignored(capsys)
    assert len(lines) == 1 and "module.cof: dashboard offline" in lines[0]


def test_a_failure_that_clears_prints_again_when_it_returns(capsys):
    speed = Entry(3.0)
    Tempo._active_config = _speed_config(speed)
    capsys.readouterr()
    speed.value = 0.0
    _live_config.poll_now()
    speed.value = 3.0
    _live_config.poll_now()
    speed.value = 0.0
    _live_config.poll_now()
    assert len(_ignored(capsys)) == 2


def test_a_raising_callable_leaves_the_others_to_apply():
    speed, margin = Entry(3.0), Entry(0.1)
    parts = Parts()
    parts.limits = LimitsConfigs().max_velocity(speed.get)
    parts.top.with_obstacle_margin(margin.get)
    Tempo._active_config = parts.config()._resolved()
    speed.raising = True
    margin.value = 0.3
    assert _live_config.poll_now()
    assert Tempo._active_config.obstacle_margin_m == 0.3
    assert Tempo._active_config.constraints.max_velocity_mps == 3.0
    speed.raising = False
    speed.value = 2.0
    assert _live_config.poll_now()
    assert Tempo._active_config.constraints.max_velocity_mps == 2.0


def test_a_bad_gain_keeps_its_last_good_value_beside_a_good_one():
    translation, rotation = Entry(PIDConstants(5.0)), Entry(PIDConstants(4.0))
    parts = Parts()
    parts.top.with_tunable_pid(translation.get, rotation.get)
    Tempo._active_config = parts.config()._resolved()
    translation.value, rotation.value = PIDConstants(float("nan")), PIDConstants(6.0)
    assert _live_config.poll_now()
    assert Tempo._active_config.gains.kp_xy == 5.0
    assert Tempo._active_config.gains.kp_theta == 6.0


def test_a_poll_that_changes_nothing_starts_no_build(off_the_loop):
    entry = Entry(3.0)
    before = Tempo._active_config = _speed_config(entry)
    for _ in range(5):
        assert not _live_config.poll_now()
    assert _live_config._rebuilding is None
    assert Tempo._active_config is before


def test_a_rate_limited_poll_still_installs_a_finished_build(off_the_loop):
    entry = Entry(3.0)
    Tempo._active_config = _speed_config(entry)
    assert not _live_config.poll(10.0)
    entry.value = 2.5
    assert not _live_config.poll(10.2)
    _settle()
    deadline = time.monotonic() + 5.0
    while not _live_config.poll(10.21) and time.monotonic() < deadline:
        time.sleep(0.001)
    assert Tempo._active_config.constraints.max_velocity_mps == 2.5
    assert _live_config.polls() == 2, "installing is not a sample"


def test_a_teams_own_motor_model_is_only_run_on_the_loop(off_the_loop):
    loop = threading.current_thread()
    seen = set()

    class TeamMotor(Motor):
        def withReduction(self, ratio):
            seen.add(threading.current_thread())
            geared = TeamMotor(self.freeSpeed / ratio, self.stallTorque * ratio,
                               self.stallCurrent, self.freeCurrent)
            return geared

        def torque(self, current):
            seen.add(threading.current_thread())
            return super().torque(current)

    speed = Entry(4.3)
    parts = Parts(TeamMotor())
    parts.module.top_speed(speed.get)
    Tempo._active_config = parts.config()._resolved()
    speed.value = 4.25
    assert _live_config.poll_now(), "with a team's motor the loop builds the config itself"
    assert Tempo._active_config.module_config.max_drive_speed_mps == 4.25
    assert _live_config._rebuilding is None
    assert seen == {loop}


def test_a_config_built_on_the_helper_keeps_its_core_reading(off_the_loop):
    from tempo import _route_config
    entry = Entry(3.0)
    Tempo._active_config = _speed_config(entry)
    entry.value = 2.5
    _live_config.poll_now()
    assert _landed()
    config = Tempo._active_config
    held = config.__dict__["_core_handle"]
    assert _route_config.config_handle(config) is held
    moved = config._with_live_gains(config.gains)
    assert "_core_handle" not in moved.__dict__, "other gains are another reading"


def test_a_poll_that_changes_nothing_checks_no_answer_again(off_the_loop):
    entry = Entry(3.0)
    config = Tempo._active_config = _speed_config(entry)
    recipe = _live_config.recipe_of(config)
    reader = _reader_of(recipe, "limits.max_velocity")
    assert not _live_config.poll_now()
    parses = []
    parse = reader.parse
    reader.parse = lambda answer: parses.append(answer) or parse(answer)
    try:
        answers = recipe.sample()[0]
        for _ in range(3):
            assert not _live_config.poll_now()
        assert recipe.sample()[0] is answers
        assert not parses
    finally:
        reader.parse = parse


@pytest.mark.parametrize("on_the_helper", (False, True), ids=("loop waits", "helper"))
def test_a_value_that_breaks_any_speed_level_is_refused_whole(on_the_helper, monkeypatch, capsys):
    from tempo import _route_config
    from tempo.speed import Speed
    if on_the_helper:
        monkeypatch.setattr(_background, "loop_waits", lambda: False)
    speed = Entry(4.3)
    parts = _wpilib_parts()
    parts.module.top_speed(speed.get)
    before = Tempo._active_config = parts.config()._resolved()
    capsys.readouterr()

    speed.value = 4.1
    stated = _wpilib_parts()
    stated.module.top_speed(4.1)
    handle = _route_config.config_handle(stated.config()._resolved())
    handle.speed(0)
    with pytest.raises(ValueError):
        handle.speed(list(Speed).index(Speed.CAREFUL))

    _live_config.poll_now()
    _landed()
    assert Tempo._active_config is before, "Speed.FULL alone would have let this in"
    assert len(_ignored(capsys)) == 1
    speed.value = 4.25
    moved = _live_config.poll_now()
    assert moved or _landed()
    assert Tempo._active_config.module_config.max_drive_speed_mps == 4.25


def test_a_level_the_active_config_cannot_give_holds_back_no_other_setting(off_the_loop, capsys):
    speed, margin = Entry(4.1), Entry(0.1)
    parts = _wpilib_parts()
    parts.module.top_speed(speed.get)
    parts.top.with_obstacle_margin(margin.get)
    Tempo._active_config = parts.config()._resolved()
    capsys.readouterr()
    margin.value = 0.2
    _live_config.poll_now()
    assert _landed(), "no route could use that level before this change either"
    assert Tempo._active_config.obstacle_margin_m == 0.2
    assert not _ignored(capsys)


@pytest.mark.parametrize("on_the_helper", (False, True), ids=("loop waits", "helper"))
def test_an_answer_refused_as_a_combination_never_becomes_last_good(
        on_the_helper, monkeypatch, capsys):
    if on_the_helper:
        monkeypatch.setattr(_background, "loop_waits", lambda: False)
    speed, margin = Entry(4.3), Entry(0.1)
    parts = _wpilib_parts()
    parts.module.top_speed(speed.get)
    parts.top.with_obstacle_margin(margin.get)
    before = Tempo._active_config = parts.config()._resolved()
    capsys.readouterr()

    speed.value = 3.0
    _live_config.poll_now()
    _landed()
    assert Tempo._active_config is before
    assert len(_ignored(capsys)) == 1

    speed.raising = True
    _live_config.poll_now()
    _landed()
    lines = _ignored(capsys)
    assert len(lines) == 1 and "module.top_speed: dashboard offline" in lines[0]

    margin.value = 0.3
    moved = _live_config.poll_now()
    assert moved or _landed(), "the failed setting falls back to the installed value"
    config = Tempo._active_config
    assert config.obstacle_margin_m == 0.3
    assert config.module_config.max_drive_speed_mps == 4.3


def test_a_refused_setting_follows_the_installed_value_as_it_moves(off_the_loop):
    speed = Entry(3.0)
    Tempo._active_config = _speed_config(speed)
    recipe = _live_config.recipe_of(Tempo._active_config)
    gate = _Gate(recipe, _reader_of(recipe, "limits.max_velocity"))
    speed.value = 2.5
    _live_config.poll_now()
    assert gate.started.wait(5.0)
    speed.value = float("nan")
    _live_config.poll_now()
    gate.open.set()
    assert _landed()
    assert Tempo._active_config.constraints.max_velocity_mps == 2.5
    installed = Tempo._active_config
    assert not _live_config.poll_now()
    assert not _landed()
    assert Tempo._active_config is installed, "the value the helper built is the last good one"
