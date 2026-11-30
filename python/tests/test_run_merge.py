"""the legs one occurrence of a route drives when a Setlist run adds commands
to them: each run's commands join the path's own on their leg, for that
occurrence alone. Mirrors the Java ``RunMergeTest``."""

import pytest

from tempo import Composer, Condition, RobotExtension, Tempo
from tempo._geometry import _Point, _Pose
from tempo.command_effect import CommandEffect
from tempo._run_merge import LegHooks, NO_EFFECTS, Recoveries, RunEffects, RunTrigger
from tempo.composer import TimedTrigger

from .conftest import _MINIMAL_PACK_TOML, _native_available


class _Command:
    """a stand-in command: the merge only carries commands, it never runs them."""

    def __init__(self, name):
        self._name = name

    def getName(self):
        return self._name


class _Transaction:
    """the freeze transaction's one call the Composer makes: its definition."""

    def prepare_composer(self, composer):
        definition = composer._prepare_definition()
        return definition, lambda fallback=None: composer._new_runtime(definition, fallback)


@pytest.fixture
def configured(monkeypatch):
    from tempo import GamePack
    from tempo.config import _ResolvedConfig
    from tempo.types import FollowerGains, ReplanSettings, TrajectoryConstraints

    if not _native_available():
        pytest.skip("libtempo_core not built; run: cd rust && cargo build --release")
    config = _ResolvedConfig(ReplanSettings.defaults(), TrajectoryConstraints(5.0, 6.0, 7.0),
                         FollowerGains(3.0, 0.0, 0.1, 4.0, 0.0, 0.1), 0.2)
    monkeypatch.setattr(Tempo, "config", classmethod(lambda cls: config))
    with GamePack.from_toml(_MINIMAL_PACK_TOML) as pack:
        monkeypatch.setattr(Tempo, "pack", classmethod(lambda cls: pack))
        monkeypatch.setattr(Tempo, "_active_pack", pack)
        monkeypatch.setattr(Tempo, "_active_config", config)
        yield


def _occurrence(path, legs=(), effects=NO_EFFECTS):
    definition, factory = path._prepare_setlist_occurrence(_Transaction(), legs, effects)
    runtime = factory()
    try:
        return list(runtime._segments_view())
    finally:
        runtime.close()


def test_frozen_layout_is_shared_but_tick_answers_are_private(configured, monkeypatch):
    from dataclasses import FrozenInstanceError
    from tempo._tree_slots import TreeSlotLayout

    answer, reads = True, 0

    def check():
        nonlocal reads
        reads += 1
        return answer

    path = (Composer.start_at(_Pose(1, 2, 0)).to(3, 2)
            .run_while(Condition.when(check), lambda: None)
            .run(Condition.when(check), lambda: None)
            .aim_target(Condition.when(check), _Point(4, 3))
            .end_when(check).to(5, 2))
    definition = path._freeze()
    layout = definition["tree_layout"]
    with pytest.raises(FrozenInstanceError):
        layout.answer_count = 0

    def unexpected_build(*args):
        pytest.fail("a frozen route rebuilt its condition layout")

    monkeypatch.setattr(TreeSlotLayout, "build", unexpected_build)
    first = path._new_runtime_for_testing()
    second = path._new_runtime_for_testing()
    extended = first.with_extension(RobotExtension.front(0.1))
    try:
        assert first._tree_layout is second._tree_layout is extended._tree_layout is layout
        first.warm()
        second.warm()
        a, b = first._native_rt._slots(), second._native_rt._slots()
        assert a.layout is b.layout is layout
        assert reads == 0
        a.ask(0)
        assert reads == 1
        assert a.when_bits() == (1 << 63) | 2
        assert a.aim_bits() == 1
        assert a.until()
        assert b.when_bits() == 0
        assert not b.until()
        answer = False
        b.ask(0)
        assert reads == 2
        assert b.when_bits() == 0
        assert a.when_bits() == (1 << 63) | 2
        assert a.until()
        answer = True
        b.ask(1)
        assert b.when_bits() == 1 << 63
        assert b.aim_bits() == 0
        assert not b.until()
    finally:
        first.close()
        second.close()
        extended.close()


def test_merged_occurrences_keep_their_layout_for_every_run(configured, monkeypatch):
    from tempo._tree_slots import TreeSlotLayout, TreeSlots

    path = Composer.start_at(_Pose(1, 2, 0)).to(3, 2)
    own = path._freeze()["tree_layout"]
    definition, factory = path._prepare_setlist_occurrence(
        _Transaction(), (LegHooks(0, end_when=lambda: True),))
    layout = definition["tree_layout"]
    assert layout is not own

    def unexpected_build(*args):
        pytest.fail("a merged occurrence rebuilt its condition layout")

    monkeypatch.setattr(TreeSlotLayout, "build", unexpected_build)
    first, second = factory(), factory()
    try:
        assert first._tree_layout is second._tree_layout is layout
        slots = TreeSlots(layout)
        slots.ask(0)
        assert slots.until()
    finally:
        first.close()
        second.close()


def test_a_runs_leg_commands_follow_the_paths_own_on_their_leg_alone(configured):
    path_before, path_trigger = _Command("path before"), _Command("path trigger")
    run_before, run_window = _Command("run before"), _Command("run window")
    run_after, run_trigger = _Command("run after"), _Command("run trigger")
    path = (Composer.start_at(_Pose(1, 2, 0))
            .to(_Point(3, 2))
            .to(_Point(5, 2)).run_before(path_before)
            .run(Condition.progress(0.2), path_trigger)
            .to(_Point(5, 4)))

    merged = _occurrence(path, (LegHooks(
        1, (run_before,), (run_after,),
        (RunTrigger(Condition.progress(0.0), run_window, 1.0),
         RunTrigger(Condition.progress(0.75), run_trigger, None))),))

    second = merged[1]
    assert second.run_before == [path_before, run_before]
    assert second.run_during == []
    assert second.run_after == [run_after]
    assert len(second.timed_triggers) == 3
    window = second.timed_triggers[1]
    assert window.command is run_window
    assert window.declaration_id == 2, "numbered after the path's own trigger"
    assert window.end_fraction == 1.0
    added = second.timed_triggers[2]
    assert added.command is run_trigger
    assert added.mode is TimedTrigger.TimingMode.PATH_PROGRESS
    assert added.declaration_id == 3, "numbered in declaration order"
    assert added.end_fraction is None
    assert added.value == 0.75
    assert merged[0].run_before == []
    assert merged[2].run_after == []

    own = path._frozen_definition if path.is_frozen() else path._prepare_definition()
    assert own["segments"][1].run_before == [path_before], "the path itself changed"
    assert len(own["segments"][1].timed_triggers) == 1


def test_end_when_either_ends_the_leg_and_the_shorter_give_up_wins(configured):
    checks = {"path": False, "run": False}
    path = (Composer.start_at(_Pose(1, 2, 0)).to(_Point(5, 2))
            .end_when(lambda: checks["path"]).give_up_after(4))
    leg = _occurrence(path, (LegHooks(0, end_when=lambda: checks["run"],
                                      give_up_after_s=2.0),))[0]
    assert leg.timeout_s == 2.0
    assert not leg.until()
    checks["run"] = True
    assert leg.until()
    checks["run"], checks["path"] = False, True
    assert leg.until()


def test_a_runs_recovery_joins_the_paths_or_stands_alone_with_the_legs_deadline(configured):
    path_recovery, run_recovery = _Command("path recovery"), _Command("run recovery")
    alone = Composer.start_at(_Pose(1, 2, 0)).to(_Point(5, 2)).give_up_after(3)
    single = _occurrence(alone, (LegHooks(0, run_on_failure=run_recovery),))[0]
    assert single.fail_case_fallback is run_recovery
    assert single.fail_case_timeout_s == 3.0

    both = Composer.start_at(_Pose(1, 2, 0)).to(_Point(5, 2)).run_on_failure(path_recovery)
    paired = _occurrence(both, (LegHooks(0, run_on_failure=run_recovery),))[0]
    assert isinstance(paired.fail_case_fallback, Recoveries)
    assert paired.fail_case_fallback.members == (path_recovery, run_recovery)


def test_a_runs_commands_count_toward_the_footprint_it_plans_with(configured, monkeypatch):
    from tempo.command_registry import CommandRegistry, ExtensionRegistry

    extensions = ExtensionRegistry()
    extensions.define("Front", RobotExtension.front(0.3))
    registry = CommandRegistry(extensions)
    monkeypatch.setattr(Tempo, "commands", classmethod(lambda cls: registry))
    deploy, spin = _Command("deploy"), _Command("spin")
    registry.bind("deploy", deploy, CommandEffect.while_running("Front"))
    registry.bind("spin", spin, CommandEffect.while_running("Front"))
    path = Composer.start_at(_Pose(1, 2, 0)).to(_Point(3, 2)).to(_Point(5, 2))
    plain = _occurrence(path)
    assert plain[0].extension.is_none

    leg_two = _occurrence(path, (LegHooks(
        1, triggers=(RunTrigger(Condition.progress(0.0), deploy, 1.0),)),))
    assert leg_two[0].extension.is_none
    assert leg_two[1].extension == RobotExtension.front(0.3)

    whole = _occurrence(path, (), RunEffects(during=(spin,)))
    assert whole[0].extension == RobotExtension.front(0.3)
    assert whole[1].extension == RobotExtension.front(0.3)
    assert path._prepare_definition()["segments"][1].extension.is_none, "the path itself changed"
