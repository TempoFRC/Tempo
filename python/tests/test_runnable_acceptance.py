"""every method tests/fixtures/api/runnableAcceptance.json lists takes the
command, plain callable, ``wait_until=`` and window forms it lists, and the
Python surface covers exactly that list."""

from __future__ import annotations

import json
from pathlib import Path

import pytest

from tempo import Auto, Composer, Condition
from tempo._geometry import _Pose
from tempo._native_hooks import Once, Until, Window
from ._spelling import protocol_command  # noqa: E402

_FIXTURE = json.loads((Path(__file__).parent.parent.parent / "tests" / "fixtures" / "api"
                       / "runnableAcceptance.json").read_text())


class _Pack:
    def _default_avoid_mask_value(self): return 0
    def _avoid_zone_mask(self, name): return 0
    def _element_bounds(self, name): return None


@pytest.fixture(autouse=True)
def fake_pack(monkeypatch):
    from tempo import Tempo
    from .conftest import _make_test_config
    monkeypatch.setattr(Tempo, "pack", classmethod(lambda cls: _Pack()))
    monkeypatch.setattr(Tempo, "_active_config", _make_test_config())


@protocol_command
class _Command:
    """a command by protocol, with no requirements."""

    def initialize(self): pass
    def execute(self): pass
    def isFinished(self): return True
    def end(self, interrupted): pass
    def getRequirements(self): return set()
    def getName(self): return "fake"


@protocol_command
class _Intake:
    """a subsystem a factory's command requires."""

    def getName(self): return "Intake"


_INTAKE = _Intake()


def _composer() -> Composer:
    return Composer.start_at(_Pose(1.0, 1.0, 0.0)).to(3.0, 1.0)


def _owner(name: str):
    if name == "Composer":
        return _composer()
    pytest.importorskip("wpimath")
    from tempo.wpi.setlist import Setlist
    from tempo.wpi.step import Step
    if name == "Setlist":
        return Setlist.named("acceptance").drive(_composer())
    return Step.drive(_composer())


def _stored(owner) -> list:
    """every hook or step the owner holds."""
    if isinstance(owner, Composer):
        draft = owner._open_leg
        hooks = list(draft.run_before) + list(draft.run_during) + list(draft.run_after)
        hooks.extend(trigger.command for trigger in draft.timed_triggers)
        if draft.fail_case_fallback is not None:
            hooks.append(draft.fail_case_fallback)
        if draft.arrive_with is not None:
            hooks.append(draft.arrive_with)
        hooks.extend(owner._finally)
        return hooks
    from tempo.wpi.step import DriveStep
    if isinstance(owner, DriveStep):
        return owner._commands.whole.commands()
    hooks = [] if owner._open_run is None else owner._open_run.whole.commands()
    for node in owner._children:
        hooks.extend(_node_steps(node))
    hooks.extend(owner._finally)
    return hooks


def _node_steps(node) -> list:
    from tempo.wpi import setlist as module
    if isinstance(node, module._NativeNode):
        return [node.command]
    if isinstance(node, module._SetlistNode):
        return [node.setlist]
    if isinstance(node, module._WhenNode):
        return [step for side in node.sides() for step in _node_steps(side)]
    if hasattr(node, "children"):
        return [step for child in node.children for step in _node_steps(child)]
    if isinstance(node, module._DeadlineNode):
        return [step for child in (node.leader,) + node.companions
                for step in _node_steps(child)]
    return []


def _call(owner, entry, form):
    method = getattr(owner, entry["python"])
    leads = {"fraction": (0.5,), "window": (0.2, 0.8)}
    lead = (Condition.match_time(1.0),) if entry["condition"] else leads.get(entry.get("lead"), ())
    if entry["python"] == "otherwise":
        owner.when(lambda: True, _Command())
    if form == "command":
        value = _Command()
    elif form == "runnable":
        value = lambda: None  # noqa: E731
    elif form == "declaredFactory":
        if entry.get("member"):
            raise AssertionError("a group member declares no requirements")
        method(*lead, lambda: _Command(), requirements=[_INTAKE])
        return Once
    elif form == "booleanSupplier":
        method(*lead, wait_until=lambda: True)
        return Until
    elif form == "setlist":
        pytest.importorskip("wpimath")
        from tempo.wpi.setlist import Setlist
        piece = Setlist().then(lambda: None)
        method(*lead, piece)
        if entry["python"] == "then":
            return piece
        from tempo.wpi.setlist import _SetlistHook
        return _SetlistHook
    else:
        method(*lead, lambda: None, lambda: None)
        return Window
    if entry.get("member"):
        if entry["python"] == "when":
            method(lambda: True, value)
        elif entry["python"] == "otherwise":
            method(value)
        else:
            method(value, _Command())
    else:
        method(*lead, value)
    if entry["python"] == "finally_do":
        return value
    if entry["python"] == "run_while" and form == "runnable":
        # a run_while action runs each time its state comes to hold, as the
        # start of a window with no end.
        return Window
    return value if form == "command" else Once


# a form Java alone has, such as a command factory, is not a Python form.
_CASES = [(entry, form) for entry in _FIXTURE["methods"] for form in entry["accepts"]
          if form not in _FIXTURE.get("javaOnlyForms", [])]


@pytest.mark.parametrize("entry,form", _CASES,
                         ids=[f"{e['owner']}.{e['python']}"
                              f"{'@' + e['lead'] if 'lead' in e else ''}"
                              f"{'@condition' if e['condition'] else ''}-{f}"
                              for e, f in _CASES])
def test_every_listed_method_takes_every_listed_form(entry, form):
    owner = _owner(entry["owner"])
    expected = _call(owner, entry, form)
    stored = _stored(owner)
    if isinstance(expected, type):
        assert any(type(hook) is expected for hook in stored), stored
        hook = next(h for h in stored if type(h) is expected)
        if form == "declaredFactory":
            # a Python factory is a plain callable, named as one until it runs:
            # whether it makes a command shows only then.
            assert hook.getRequirements() == {_INTAKE}
            assert hook.getName() == _FIXTURE["hookNames"]["runnable"]
            hook.initialize()
            assert hook.getName() == _FIXTURE["hookNames"]["declaredFactory"]
        else:
            assert hook.getRequirements() == set()
            name = "window" if hook_is_window(hook) else form
            assert hook.getName() == _FIXTURE["hookNames"][name]
    else:
        assert any(hook is expected for hook in stored)


def hook_is_window(hook) -> bool:
    return isinstance(hook, Window)


# the parameter names a command, an action or a step goes in.
_HOOK_PARAMETERS = {"command", "fallback", "step", "steps", "leader", "companions",
                    "action"}


def test_every_public_method_that_takes_a_command_is_listed():
    """read each class's own signatures, so a method that takes a command and
    is missing from the table fails here."""
    import inspect
    pytest.importorskip("wpimath")
    from tempo.wpi.setlist import Setlist
    from tempo.wpi.step import DriveStep
    owners = {"Composer": Composer, "Setlist": Setlist, "DriveStep": DriveStep}
    taking = set()
    for owner, cls in owners.items():
        for name, member in inspect.getmembers(cls, inspect.isfunction):
            if name.startswith("_"):
                continue
            parameters = set(inspect.signature(member).parameters)
            if parameters & _HOOK_PARAMETERS:
                taking.add((owner, name))
    listed = {(entry["owner"], entry["python"]) for entry in _FIXTURE["methods"]}
    assert taking == listed


@pytest.mark.parametrize("owner", ["Composer", "Setlist"])
def test_composer_and_setlist_are_autos(owner):
    made = _owner(owner)
    assert isinstance(made, Auto)
    for name in _FIXTURE["autoMethods"]["python"]:
        assert callable(getattr(made, name))


def test_wait_until_is_only_for_run_before_and_run_after():
    with pytest.raises(TypeError):
        _composer().run(0, 1, wait_until=lambda: True)  # type: ignore[call-arg]
    with pytest.raises(TypeError):
        _composer().run(Condition.match_time(1.0), wait_until=lambda: True)  # type: ignore[call-arg]


def test_a_command_and_wait_until_together_are_refused():
    with pytest.raises(ValueError, match="not both"):
        _composer().run_before(_Command(), wait_until=lambda: True)
    with pytest.raises(ValueError, match="got none"):
        _composer().run_after()
    with pytest.raises(TypeError, match="wait_until= takes a callable"):
        _composer().run_after(wait_until=_Command())


def test_a_window_takes_two_plain_callables():
    with pytest.raises(TypeError, match="two callables"):
        _composer().run(0, 1, _Command(), lambda: None)


def test_a_bound_effect_follows_the_callable_into_its_hook():
    from tempo import Tempo
    from tempo.command_effect import CommandEffect

    class Arm:
        def deploy(self): pass

    arm = Arm()
    registry = Tempo.commands()
    try:
        registry.bind("deploy", arm.deploy, CommandEffect.set("arm"))
        hook = _composer().run_before(arm.deploy)._open_leg.run_before[-1]
        assert isinstance(hook, Once)
        resolved = registry.effect_for(hook)
        assert resolved is not None and resolved.kind is CommandEffect.Kind.SET
    finally:
        registry.clear()


def test_a_plain_callable_that_makes_nothing_keeps_the_do_once_name():
    hook = Once(lambda: None)
    hook.initialize()
    assert hook.getName() == _FIXTURE["hookNames"]["runnable"]


def test_a_plain_callable_that_makes_a_command_is_named_as_a_command_factory():
    hook = Once(lambda: _Command())
    assert hook.getName() == _FIXTURE["hookNames"]["runnable"]
    hook.initialize()
    assert hook.getName() == _FIXTURE["hookNames"]["commandSupplier"]
