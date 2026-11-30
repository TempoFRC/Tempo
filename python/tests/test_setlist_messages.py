"""the refusals a Setlist's authoring verbs and its freeze give, read from the
table the Java and C++ bindings are tested against as well, so all three say
the same thing with the same kind of error. The ``callTime.python`` section
holds the refusals only Python makes, for values its type system lets
through. Mirrors the Java ``SetlistMessagesTest``."""

import builtins
import json
from pathlib import Path

import pytest

# the robotpy stack is optional; CI installs pytest only. These tests import it at
# module scope, so collection must skip rather than error when it is absent.
pytest.importorskip("commands2")

import commands2

from tempo import Composer, Condition, Setlist, Step, Tempo, TempoAutos
from tempo._geometry import _Point, _Pose
from ._robotpy import UserCommand, UserSubsystem  # noqa: E402

_TABLE = json.loads((Path(__file__).resolve().parents[2]
                     / "tests" / "fixtures" / "api" / "setlistMessages.json")
                    .read_text(encoding="utf-8"))
_CALL = _TABLE["callTime"]
_PYTHON = _CALL["python"]
_FREEZE = _TABLE["freeze"]
_ERRORS = {kind: getattr(builtins, classes["python"])
           for kind, classes in _TABLE["errorKinds"].items()}


@pytest.fixture(autouse=True)
def bindings(monkeypatch):
    class Pack:
        @staticmethod
        def _default_avoid_mask_value(): return 0

        @staticmethod
        def element_kind(_id): return None
    from tempo.config import _ResolvedConfig
    from tempo.types import ReplanSettings, TrajectoryConstraints, FollowerGains
    config = _ResolvedConfig(
        ReplanSettings.defaults(),
        TrajectoryConstraints(5.0, 6.0, 7.0),
        FollowerGains(3.0, 0.0, 0.1, 4.0, 0.0, 0.1),
        0.2,
    )
    monkeypatch.setattr(Tempo, "pack", classmethod(lambda cls: Pack()))
    monkeypatch.setattr(Tempo, "config", classmethod(lambda cls: config))
    Setlist._reset_registry_for_testing()
    Setlist.configure(commands2.Subsystem(), lambda: None, lambda pose: None, lambda speeds: None)
    # these tests make several Setlists under one name; none is meant as a chooser entry.
    TempoAutos.auto_register(False)
    yield
    Setlist._reset_registry_for_testing()


def _refuses(entry, call, host_type=""):
    """``call`` raises exactly the error class ``entry`` names, with its
    message; ``host_type`` completes a message that ends before a type name."""
    with pytest.raises(Exception) as error:
        call()
    assert type(error.value) is _ERRORS[entry["error"]]
    assert str(error.value) == entry["message"] + host_type


def _route():
    return Composer.start_at(_Pose(1, 2, 0)).to(_Point(3, 2))


def _composer(start, targets):
    path = Composer.start_at(_Pose(start[0], start[1], 0))
    for x, y in targets:
        path.to(_Point(x, y))
    return path


def test_a_runs_commands_follow_a_drive():
    command = commands2.cmd.none()
    entry = _CALL["noDrive"]
    _refuses(entry, lambda: Setlist.named("no drive").run(0, 1, command))
    _refuses(entry, lambda: Setlist.named("no drive").at(1))
    _refuses(entry, lambda: Setlist.named("after run").then(command).run_after(command))
    _refuses(entry, lambda: Setlist.named("after wait").wait(1).run(0.5, command))


def test_a_runs_command_with_no_drive_names_the_drive_first():
    """a verb's missing argument is named only once its Setlist has a drive to
    add it to."""
    entry = _CALL["noDrive"]
    _refuses(entry, lambda: Setlist.named("no drive").give_up_after(None))
    _refuses(entry, lambda: Setlist.named("no drive").run(0, 1, None))
    _refuses(entry, lambda: Setlist.named("no drive").end_when(None))


def test_a_run_before_configure_names_the_missing_call():
    """a Setlist or a one-route auto run before Setlist.configure(...) bound a
    drivetrain names the missing call in this binding's spelling."""
    entry = _TABLE["use"]["unconfigured"]
    refusal = {"message": entry["message"]["python"], "error": entry["error"]}
    Setlist._reset_registry_for_testing()
    TempoAutos.auto_register(False)
    _refuses(refusal, lambda: Setlist.named("Unbound").drive(_route()).command())
    _refuses(refusal, lambda: _route().schedule())


def test_a_frozen_setlist_takes_no_more_steps():
    command = commands2.cmd.none()
    frozen = Setlist.named("frozen").then(command)
    frozen.command()
    entry = _CALL["frozen"]
    _refuses(entry, lambda: frozen.then(command))
    _refuses(entry, lambda: frozen.drive(_route()))
    _refuses(entry, lambda: frozen.wait(1))
    _refuses(entry, lambda: frozen.parallel(command, commands2.cmd.none()))


def test_a_wait_is_finite_and_not_negative():
    entry = _CALL["waitDuration"]
    _refuses(entry, lambda: Setlist.named("w").wait(-0.01))
    _refuses(entry, lambda: Setlist.named("w").wait(float("nan")))
    _refuses(entry, lambda: Setlist.named("w").wait(float("inf")))
    _refuses(_CALL["waitMissing"], lambda: Setlist.named("w").wait(None))


def test_waypoints_count_from_one():
    _refuses(_CALL["atFromOne"], lambda: Setlist.named("at").drive(_route()).at(0))
    _refuses(_CALL["atFromOne"], lambda: Step.drive(_route()).at(0))


def test_a_condition_on_one_leg_needs_a_leg():
    command = commands2.cmd.none()
    conditions = {
        "remaining": Condition.remaining(1.0),
        "passed": Condition.passed("x"),
        "entered": Condition.entered("x"),
        "exited": Condition.exited("x"),
    }
    assert set(conditions) == set(_CALL["legOnlyCondition"])
    for kind, entry in _CALL["legOnlyCondition"].items():
        condition = conditions[kind]
        _refuses(entry, lambda: Setlist.named("whole").drive(_route()).run(condition, command))
        _refuses(entry, lambda: Step.drive(_route()).run(condition, command))
    _refuses(_CALL["always"],
             lambda: Setlist.named("always").drive(_route()).run(Condition.always(), command))
    _refuses(_CALL["always"],
             lambda: Setlist.named("always leg").drive(_route()).at(1)
             .run(Condition.always(), command))
    # progress on the whole run is a fraction of the whole drive's path distance.
    Setlist.named("whole").drive(_route()).run(Condition.progress(0.5), command)
    Step.drive(_route()).run(Condition.progress(0.5), command)




def test_otherwise_follows_when():
    command = commands2.cmd.none()
    entry = _CALL["otherwiseAfterWhen"]
    _refuses(entry, lambda: Setlist.named("o").otherwise(command))
    _refuses(entry,
             lambda: Setlist.named("o").when(lambda: True, command).then(command).otherwise(command))
    _refuses(entry,
             lambda: Setlist.named("o").when(lambda: True, command).otherwise(command)
             .otherwise(command))


def test_when_takes_a_match_time_or_a_when_condition():
    command = commands2.cmd.none()
    conditions = {
        "progress": Condition.progress(0.5),
        "remaining": Condition.remaining(1.0),
        "passed": Condition.passed("x"),
        "entered": Condition.entered("x"),
        "exited": Condition.exited("x"),
        "inside": Condition.inside("x"),
        "near": Condition.near((1.0, 1.0), 2.0).and_(lambda: True),
        "always": Condition.always(),
    }
    assert set(conditions) == set(_CALL["whenCondition"])
    for kind, entry in _CALL["whenCondition"].items():
        condition = conditions[kind]
        _refuses(entry, lambda: Setlist.named("w").when(condition, command))


def test_a_check_and_a_predicate_are_required():
    command = commands2.cmd.none()
    _refuses(_CALL["whenMissingCheck"], lambda: Setlist.named("w").when(None, command))
    _refuses(_CALL["conditionMissingPredicate"], lambda: Condition.when(None))


def test_a_step_is_a_path_a_command_a_setlist_or_a_step_drive():
    command = commands2.cmd.none()
    _refuses(_CALL["stepTypePrefix"], lambda: Setlist.named("t").parallel(_route(), 3), "int")
    _refuses(_CALL["stepTypePrefix"], lambda: Setlist.named("t").race(_route(), None), "NoneType")
    _refuses(_CALL["stepTypePrefix"], lambda: Setlist.named("t").when(lambda: True, None), "NoneType")
    _refuses(_CALL["stepTypePrefix"],
             lambda: Setlist.named("t").when(lambda: True, command).otherwise(None), "NoneType")


def test_a_missing_argument_is_named_the_same_way_in_every_binding():
    command = commands2.cmd.none()
    for name in (None, "", "  "):
        _refuses(_CALL["blankName"], lambda: Setlist.named(name))
    _refuses(_CALL["pathMissing"], lambda: Setlist.named("p").drive(None))
    _refuses(_CALL["pathMissing"], lambda: Step.drive(None))
    for verb in ("run_before", "run_after", "run_on_failure"):
        _refuses(_CALL["commandMissing"],
                 lambda: getattr(Setlist.named("c").drive(_route()), verb)(None))
        _refuses(_CALL["commandMissing"],
                 lambda: getattr(Step.drive(_route()).at(1), verb)(None))
    _refuses(_CALL["commandMissing"],
             lambda: Setlist.named("c").drive(_route()).run(Condition.match_time(1), None))
    _refuses(_CALL["commandMissing"], lambda: Setlist.named("c").drive(_route()).run(0.5, None))
    _refuses(_CALL["commandMissing"], lambda: Step.drive(_route()).at(1).run(0, 1, None))
    _refuses(_CALL["conditionMissing"], lambda: Setlist.named("a").drive(_route()).run(None, None))
    _refuses(_CALL["conditionMissing"], lambda: Step.drive(_route()).run(None, command))
    _refuses(_CALL["checkMissing"], lambda: Setlist.named("e").drive(_route()).end_when(None))
    _refuses(_CALL["checkMissing"], lambda: Step.drive(_route()).end_when(None))
    _refuses(_CALL["giveUpMissing"], lambda: Setlist.named("g").drive(_route()).give_up_after(None))
    _refuses(_CALL["giveUpMissing"], lambda: Step.drive(_route()).give_up_after(None))
    _refuses(_CALL["runMissing"], lambda: Setlist.named("r").then(None))


def test_a_give_up_time_is_positive():
    _refuses(_CALL["giveUp"], lambda: Setlist.named("g").drive(_route()).give_up_after(0))
    _refuses(_CALL["giveUp"], lambda: Step.drive(_route()).at(1).give_up_after(float("nan")))


def test_a_step_passed_to_a_setlist_takes_no_more_commands():
    step = Step.drive(_route())
    Setlist.named("taken").parallel(step, commands2.cmd.none())
    _refuses(_CALL["stepLocked"], lambda: step.run(0, 1, commands2.cmd.none()))


def test_python_refuses_values_its_type_system_lets_through():
    command = commands2.cmd.none()
    _refuses(_PYTHON["nameNotAString"], lambda: Setlist.named(123), "int")
    _refuses(_PYTHON["driveNotAPath"], lambda: Setlist.named("d").drive(command), "InstantCommand")
    _refuses(_PYTHON["stepDriveNotAPath"], lambda: Step.drive("path"), "str")
    _refuses(_PYTHON["thenNotACommandOrSetlist"], lambda: Setlist.named("r").then(_route()), "Composer")
    _refuses(_PYTHON["whenCheckNotCallable"], lambda: Setlist.named("w").when(True, command), "bool")
    _refuses(_PYTHON["atNotAnInt"], lambda: Setlist.named("l").drive(_route()).at("2"), "str")
    _refuses(_PYTHON["atNotAnInt"], lambda: Step.drive(_route()).at(True), "bool")
    _refuses(_PYTHON["runNotACondition"],
             lambda: Setlist.named("a").drive(_route()).run("half", command), "str")
    _refuses(_PYTHON["endWhenNotCallable"],
             lambda: Setlist.named("e").drive(_route()).end_when(True), "bool")
    _refuses(_PYTHON["giveUpNotANumber"],
             lambda: Setlist.named("g").drive(_route()).give_up_after("2"), "str")
    _refuses(_PYTHON["giveUpNotANumber"],
             lambda: Step.drive(_route()).give_up_after(True), "bool")
    _refuses(_PYTHON["waitNotANumber"], lambda: Setlist.named("w").wait("1"), "str")
    _refuses(_PYTHON["groupOfOne"], lambda: Setlist.named("p").parallel(command))
    _refuses(_PYTHON["deadlineWithoutCompanion"], lambda: Setlist.named("d").deadline(command))
    _refuses(_PYTHON["predicateNotCallable"], lambda: Condition.when(3), "int")


def test_a_waypoint_the_path_does_not_have_fails_the_freeze_naming_the_path_and_its_waypoints():
    for item in _FREEZE["atOutOfRange"]:
        path = _composer(item["start"], item["targets"])
        leg = item["at"]
        auto = Setlist.named("legs").drive(path).at(leg).run(0, 1, commands2.cmd.none())
        _refuses(item, auto._freeze)
        assert not path.is_frozen(), "a refused freeze froze the path"
        grouped = Setlist.named("grouped").parallel(
            Step.drive(path).at(leg).run_after(commands2.cmd.none()), commands2.cmd.none())
        _refuses(item, grouped._freeze)


class _Named(UserSubsystem):
    def __init__(self, name):
        super().__init__()
        self._name = name

    def getName(self):
        return self._name


class _Command(UserCommand):
    def __init__(self, name, requirements):
        super().__init__()
        self.setName(name)
        if requirements:
            self.addRequirements(*requirements)


def test_a_recovery_and_an_after_command_on_shared_subsystems_print_a_notice_at_freeze(capsys):
    for item in _TABLE["freezeNotices"]["recoveryAfterShared"]:
        subsystems = [_Named(name) for name in item["subsystems"]]
        recovery = _Command(item["recovery"], subsystems)
        after = _Command(item["after"], subsystems)
        auto = Setlist.named("notice").drive(_composer(item["start"], item["targets"]))
        if item["scope"] == "leg":
            auto.at(item["leg"])
        auto.run_on_failure(recovery).run_after(after)
        capsys.readouterr()
        auto._freeze()
        assert capsys.readouterr().err.splitlines() == [item["message"]]
