"""the serialized legs of a route occurrence that carries a Setlist run's own
commands, and the footprint of the drive that connects to it, against
``tests/fixtures/planning/mergedOccurrences.json``, which the Java and C++
bindings check too.

each case authors a path with its own hooks, adds the run's leg and whole-run
commands through the same preparation a Setlist uses, and serializes the
occurrence with the serializer the runtime hands the core."""

import json
from pathlib import Path

import pytest

from tempo import Composer, Condition, RobotExtension, Tempo
from tempo._geometry import _Point, _Pose
from tempo._route_serializer import serialize
from tempo.command_effect import CommandEffect
from tempo.command_registry import CommandRegistry, ExtensionRegistry

from .conftest import _native_available

_FIXTURE = json.loads((Path(__file__).resolve().parents[2]
                       / "tests" / "fixtures" / "planning" / "mergedOccurrences.json")
                      .read_text(encoding="utf-8"))


class _Command:
    """a named stand-in: preparation and serialization only carry commands."""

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
def commands(monkeypatch):
    from tempo import GamePack
    from tempo.config import _ResolvedConfig
    from tempo.types import FollowerGains, ReplanSettings, TrajectoryConstraints

    if not _native_available():
        pytest.skip("libtempo_core not built; run: cd rust && cargo build --release")
    config = _ResolvedConfig(ReplanSettings.defaults(), TrajectoryConstraints(5.0, 6.0, 7.0),
                         FollowerGains(3.0, 0.0, 0.1, 4.0, 0.0, 0.1),
                         _FIXTURE["robotRadiusM"])
    extensions = ExtensionRegistry()
    for name, sides in _FIXTURE["extensions"].items():
        extensions.define(name, RobotExtension.rect(*sides))
    registry = CommandRegistry(extensions)
    named = {}
    for name, effect in _FIXTURE["commands"].items():
        named[name] = _Command(name)
        if effect == "none":
            registry.bind(name, named[name], CommandEffect.none())
        elif "whileRunning" in effect:
            registry.bind(name, named[name], CommandEffect.while_running(effect["whileRunning"]))
        else:
            registry.bind(name, named[name], CommandEffect.set(effect["set"]))
    monkeypatch.setattr(Tempo, "config", classmethod(lambda cls: config))
    monkeypatch.setattr(Tempo, "commands", classmethod(lambda cls: registry))
    with GamePack.from_toml(_FIXTURE["packToml"]) as pack:
        monkeypatch.setattr(Tempo, "pack", classmethod(lambda cls: pack))
        monkeypatch.setattr(Tempo, "_active_pack", pack)
        monkeypatch.setattr(Tempo, "_active_config", config)
        yield named


def _condition(trigger):
    if "from" in trigger:
        return Condition.progress(trigger["from"])
    if "progress" in trigger:
        return Condition.progress(trigger["progress"])
    return Condition.match_time(trigger["matchTime"])


def _path(case, named):
    """the case's path, each leg's hooks applied in the fixture's order."""
    path = Composer.start_at(_Pose(*case["start"]))
    for leg in case["legs"]:
        path.to(_Point(*leg["target"]))
        for hook in _FIXTURE["pathHookOrder"]:
            if hook not in leg:
                continue
            value = leg[hook]
            if hook == "runBefore":
                for name in value:
                    path.run_before(named[name])
            elif hook == "runAfter":
                for name in value:
                    path.run_after(named[name])
            elif hook == "run":
                for trigger in value:
                    if "to" in trigger:
                        path.run(trigger["from"], trigger["to"], named[trigger["command"]])
                    else:
                        path.run(_condition(trigger), named[trigger["command"]])
            elif hook == "endWhen":
                path.end_when(lambda: False)
            elif hook == "giveUpAfterS":
                path.give_up_after(value)
            elif hook == "runOnFailure":
                path.run_on_failure(named[value])
    return path


def _add(commands, scope, named):
    """a scope of the run's commands (the whole run, or one leg after
    ``leg(n)``), written with the verbs a Setlist offers."""
    for name in scope.get("runBefore", ()):
        commands.run_before(named[name])
    for trigger in scope.get("run", ()):
        commands.run(_condition(trigger), named[trigger["command"]], trigger.get("to"))
    for name in scope.get("runAfter", ()):
        commands.run_after(named[name])
    if scope.get("endWhen"):
        commands.end_when(lambda: False)
    if "giveUpAfterS" in scope:
        commands.give_up_after(scope["giveUpAfterS"])
    if "runOnFailure" in scope:
        commands.run_on_failure(named[scope["runOnFailure"]])


def _run(case, named):
    from tempo.wpi._run_commands import RunCommands

    commands = RunCommands()
    _add(commands, case["run"].get("whole", {}), named)
    for leg, scope in sorted(case["run"].get("legs", {}).items(), key=lambda item: int(item[0])):
        commands.at(int(leg))
        _add(commands, scope, named)
    return commands


def _segments(definition):
    route = serialize(definition["start_pose"], definition["origin_alliance"],
                      list(definition["segments"]), definition["avoid_mask"],
                      list(definition["custom_avoid_zones"]), definition["preplan_ahead"])
    assert route is not None
    return json.loads(route)["segments"]


def _fields(segment):
    return {
        "target": segment["target"],
        "runBefore": len(segment["runBefore"]),
        "runDuring": len(segment["runDuring"]),
        "runAfter": len(segment["runAfter"]),
        "triggers": [{key: trigger[key] for key in ("value", "mode", "declarationId", "endFraction")
                      if key in trigger}
                     for trigger in segment["triggers"]],
        "hasUntil": segment["hasUntil"],
        "timeoutS": segment.get("timeoutS"),
        "failCaseTimeoutS": segment.get("failCaseTimeoutS"),
        "failCase": "failCaseLabel" in segment,
        "extension": segment.get("extension"),
    }


@pytest.mark.parametrize("case", _FIXTURE["cases"], ids=lambda case: case["name"])
def test_a_merged_occurrence_serializes_as_pinned(commands, case):
    pytest.importorskip("commands2")
    run = _run(case, commands)
    definition, _ = _path(case, commands)._prepare_setlist_occurrence(
        _Transaction(), run.leg_hooks(), run.effects())
    assert [_fields(segment) for segment in _segments(definition)] == (
        case["expected"]["segments"])

    connector, _ = Composer._connector_occurrence(
        definition, _Pose(*_FIXTURE["connectorFrom"]), run.effects())
    (leg,) = _segments(connector)
    assert leg.get("extension") == case["expected"]["connectorExtension"]
