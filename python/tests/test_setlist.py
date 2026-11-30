import pytest

# the robotpy stack is optional; CI installs pytest only. These tests import it at
# module scope, so collection must skip rather than error when it is absent.
pytest.importorskip("commands2")

import commands2
import pytest

from tempo import Composer, Setlist, Tempo, TempoAutos
from tempo._geometry import _Point, _Pose
from tempo.wpi.step import Step
from tempo.wpi.tempo_command import TempoCommand
from tempo.wpi.setlist import _route_for_testing
from ._robotpy import UserCommand  # noqa: E402


class RecordingCommand(UserCommand):
    def __init__(self, *requirements):
        super().__init__(); self.events = []; self.addRequirements(*requirements)
    def initialize(self): self.events.append("initialize")
    def execute(self): self.events.append("execute")
    def isFinished(self): return False
    def end(self, interrupted): self.events.append(("end", interrupted))


@pytest.fixture(autouse=True)
def bindings(monkeypatch):
    class Pack:
        @staticmethod
        def _default_avoid_mask_value(): return 0
    from tempo.config import _ResolvedConfig
    from tempo.types import ReplanSettings, TrajectoryConstraints, FollowerGains
    _config = _ResolvedConfig(
        ReplanSettings.defaults(),
        TrajectoryConstraints(5.0, 6.0, 7.0),
        FollowerGains(3.0, 0.0, 0.1, 4.0, 0.0, 0.1),
        0.4,
    )
    monkeypatch.setattr(Tempo, "pack", classmethod(lambda cls: Pack()))
    # Committing a leg resolves Speed.FULL against the active config.
    monkeypatch.setattr(Tempo, "config", classmethod(lambda cls: _config))
    Setlist._reset_registry_for_testing()
    drive = commands2.Subsystem()
    Setlist.configure(drive, lambda: None, lambda pose: None, lambda speeds: None)
    # these tests make several Setlists under one name; none is meant as a chooser entry.
    TempoAutos.auto_register(False)
    yield drive
    Setlist._reset_registry_for_testing()


_STEP_TYPES = ("[Tempo] a Setlist step is a Composer path, a command, an action, a Setlist or"
               " Step.drive(path); got ")


def test_steps_take_paths_setlists_and_commands_and_refuse_other_values_at_the_call(bindings):
    composer = Composer.start_at(_Pose(0, 0, 0)).to(_Point(1, 0))
    nested = Setlist.named("nested").then(commands2.cmd.none())
    setlist = Setlist.named("mixed").drive(composer).then(nested).then(commands2.cmd.none()).wait(0)
    assert setlist._fresh_command_for_testing() is not setlist._fresh_command_for_testing()
    with pytest.raises(TypeError, match=r"takes a command or a Setlist"):
        Setlist.named("bad").then(object())
    with pytest.raises(TypeError, match=r"takes a Composer path"):
        Setlist.named("bad").drive(commands2.cmd.none())
    with pytest.raises(TypeError) as refused:
        Setlist.named("bad").parallel(composer, object())
    assert str(refused.value) == _STEP_TYPES + "object"


def test_concurrent_requirement_and_identity_conflicts_fail_before_compile(bindings):
    first = RecordingCommand(bindings)
    with pytest.raises(ValueError, match="share a requirement"):
        Setlist.named("requirements").parallel(first, RecordingCommand(bindings))._fresh_command_for_testing()
    same = RecordingCommand()
    with pytest.raises(ValueError, match="share underlying identity"):
        Setlist.named("identity").race(same, same)._fresh_command_for_testing()


def test_sequential_identity_reuse_and_interruption_delegate(bindings):
    command = RecordingCommand()
    root = Setlist.named("reuse").then(command).then(command)._fresh_command_for_testing()
    root.initialize(); root.execute(); root.end(True)
    assert command.events[0] == "initialize"
    assert command.events[-1] == ("end", True)


def test_freeze_rejects_later_mutation_and_failed_freeze_recovers(bindings):
    empty = Setlist.named("empty")
    with pytest.raises(RuntimeError, match="at least one step"): empty._fresh_command_for_testing()
    empty.then(commands2.cmd.none())
    empty._fresh_command_for_testing()
    with pytest.raises(RuntimeError, match="frozen"): empty.wait(1)


def test_a_setlist_of_commands_freezes_before_tempo_is_configured(bindings, monkeypatch):
    """a Setlist with no route reads no config, so it freezes before
    Tempo.configure."""

    def unconfigured(cls):
        raise RuntimeError("[Tempo] no config is applied yet; call Tempo.configure(...) first")

    monkeypatch.setattr(Tempo, "config", classmethod(unconfigured))
    auto = Setlist.named("commands").then(commands2.cmd.none()).wait(0.5)
    assert auto._shape_for_testing() == "sequence(command, wait)"


def test_a_refused_step_leaves_the_setlist_and_its_path_authorable(bindings):
    composer = Composer.start_at(_Pose(0, 0, 0)).to(_Point(1, 0))
    setlist = Setlist.named("late unsupported").drive(composer)

    with pytest.raises(TypeError):
        setlist.sequence(composer, object())

    assert not composer.is_frozen()
    composer.to(_Point(2, 0))
    setlist.then(commands2.cmd.none())


def test_nested_failure_cycle_and_shared_success_are_transactional(bindings):
    child_composer = Composer.start_at(_Pose(0, 0, 0)).to(_Point(0, 0), 0)
    one_leg = Composer.start_at(_Pose(0, 0, 0)).to(_Point(1, 0))
    nested = Setlist.named("nested transaction").drive(child_composer)
    outer = (Setlist.named("outer transaction").then(nested)
             .drive(one_leg).at(2).run(0, 1, commands2.cmd.none()))

    with pytest.raises(ValueError, match=r"\.at\(2\) is not a waypoint"):
        outer._freeze()
    assert not child_composer.is_frozen()
    assert not one_leg.is_frozen()
    assert nested._definition is None
    assert outer._definition is None
    child_composer.to(_Point(0, 0), 0)
    nested.wait(0)
    outer.wait(0)

    cycle_a = Setlist.named("cycle a")
    cycle_b = Setlist.named("cycle b").then(cycle_a)
    cycle_a.then(cycle_b)
    with pytest.raises(RuntimeError, match="cyclic Setlist nesting"):
        cycle_a._freeze()
    assert cycle_a._definition is cycle_b._definition is None

    shared_composer = Composer.start_at(_Pose(0, 0, 0)).to(_Point(0, 0), 0)
    shared = Setlist.named("shared transaction").drive(shared_composer)
    parent = Setlist.named("shared parent").then(shared).then(shared)
    first_root = parent._fresh_command_for_testing()
    second_root = parent._fresh_command_for_testing()
    assert first_root is not second_root
    assert parent._definition is not None
    assert shared._definition is not None
    assert shared_composer.is_frozen()
    assert (
        shared_composer._new_runtime_for_testing()
        is not shared_composer._new_runtime_for_testing()
    )


def test_direct_and_setlist_composer_share_tempo_command_policy(bindings):
    captured = []
    Setlist._set_scheduler_for_testing(captured.append)
    composer = Composer.start_at(_Pose(0, 0, 0)).to(_Point(1, 0))

    composer.schedule()
    # a route schedules as a one-route auto, through the root its pre-planning warms.
    assert captured.pop() is composer._direct_auto()._root_for_testing(False)
    direct = composer._direct_auto()._compiled_routes_for_testing()[0]

    setlist = Setlist.named("watchdog parity").drive(composer)
    compiled = setlist._compiled_routes_for_testing()[0]
    step = setlist._compiled_steps_for_testing()[1][0]

    assert type(direct) is type(compiled) is type(_route_for_testing(step)) is TempoCommand
    # same route, two entry points, same localization: the setlist's
    # first composer honours the authored reset flag exactly like
    # Composer.schedule(), so an authored reset_odometry(False) keeps its
    # vision-fused pose instead of being stomped by a "force_reset".
    assert direct._reset_policy == "authored"
    assert compiled._reset_policy == "authored"


def test_the_one_branch_is_all_the_reactive_grammar_setlist_has(bindings):
    names = {name for name in dir(Setlist) if not name.startswith("_")}
    assert {"when", "otherwise"} <= names
    assert names.isdisjoint({"condition", "transition", "loop", "repeat", "repeatedly",
                             "until", "state", "states"})
    # sequence(...) is a group of steps on an instance, not a factory.
    import inspect
    assert not isinstance(inspect.getattr_static(Setlist, "sequence"),
                          (classmethod, staticmethod))


def test_steps_are_then_wait_and_at_and_the_old_spellings_are_gone(bindings):
    names = {name for name in dir(Setlist) if not name.startswith("_")}
    assert {"then", "wait", "at"} <= names
    assert names.isdisjoint({"run_at", "run_during", "required", "wait_seconds", "leg"})
    step_names = {name for name in dir(Step.drive(
        Composer.start_at(_Pose(0, 0, 0)).to(_Point(1, 0)))) if not name.startswith("_")}
    assert "at" in step_names and step_names.isdisjoint({"leg", "run_at", "run_during", "required"})
    # run attaches a command to the drive above; a step is then(...).
    path = Composer.start_at(_Pose(0, 0, 0)).to(_Point(1, 0))
    with pytest.raises(TypeError):
        Setlist.named("one argument").drive(path).run(commands2.cmd.none())


def test_a_wait_takes_seconds_as_an_int_or_a_float(bindings):
    assert Setlist.named("whole").wait(1)._shape_for_testing() == "sequence(wait)"
    assert Setlist.named("fraction").wait(0.25)._shape_for_testing() == "sequence(wait)"


def test_then_takes_a_command_a_setlist_and_a_callable(bindings):
    nested = Setlist.named("nested").then(commands2.cmd.none())
    calls = []
    auto = (Setlist.named("steps").then(commands2.cmd.none()).then(nested)
            .then(lambda: calls.append("once")))
    assert auto._shape_for_testing() == "sequence(command, sequence(command), command)"
