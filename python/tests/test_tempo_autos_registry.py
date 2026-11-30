"""the auto registry's scenarios and refusals, read from the table the Java and
C++ bindings replay as well, so all three register, refuse and list the same
autos. The registry needs neither commands2 nor wpilib; only the scenarios that
build a chooser need wpilib."""

from __future__ import annotations

import builtins
import functools
import importlib.util
import json
from pathlib import Path

import pytest

from tempo import Composer, NamedBuilder, Tempo, TempoAutos
from tempo._geometry import _Point, _Pose
from tempo import _auto_registry

_FIXTURES = Path(__file__).resolve().parents[2] / "tests" / "fixtures" / "api"
_TABLE = json.loads((_FIXTURES / "autoRegistry.json").read_text(encoding="utf-8"))
_KINDS = {kind: getattr(builtins, classes["python"])
          for kind, classes in json.loads(
              (_FIXTURES / "setlistMessages.json").read_text(encoding="utf-8")
          )["errorKinds"].items()
          if classes["python"].isidentifier()}
_HAS_WPILIB = importlib.util.find_spec("wpilib") is not None
# a Setlist needs wpimath; a Composer and the registry need neither.
_HAS_WPIMATH = importlib.util.find_spec("wpimath") is not None
needs_wpimath = pytest.mark.skipif(not _HAS_WPIMATH, reason="a Setlist needs wpimath")


def _named_setlist(name):
    from tempo import Setlist as made
    return made.named(name)


@pytest.fixture(autouse=True)
def _robot(minimal_pack):
    """a configured robot: comparing two autos serializes their routes."""
    if _HAS_WPIMATH:
        from tempo.wpi.setlist import Setlist as made
        made._reset_registry_for_testing()
        made.configure(object(), lambda: None, lambda pose: None, lambda speeds: None)
        yield
        made._reset_registry_for_testing()
    else:
        yield


def test_messages_match_the_shared_table():
    python = {
        "duplicateName": _auto_registry.DUPLICATE_NAME.format(name="{name}"),
        "duplicateNameKept": _auto_registry.DUPLICATE_NAME_KEPT.format(name="{name}"),
        "unnamed": _auto_registry.UNNAMED,
        "blankName": _auto_registry.BLANK_NAME,
        "defaultNotRegistered": _auto_registry.DEFAULT_NOT_REGISTERED,
        "autoRegisterAfterChooser": _auto_registry.AUTO_REGISTER_AFTER_CHOOSER,
        "prePlanFailed": _auto_registry.PRE_PLAN_FAILED.format(name="{name}", reason="{reason}"),
        "renamedAfterChooser": _auto_registry.RENAMED_AFTER_CHOOSER.format(name="{name}"),
    }
    messages = _TABLE["messages"]
    assert set(messages) == set(python)
    for key, text in python.items():
        assert messages[key]["message"] == text, key


def _route(key="a", name=None):
    """the table's route ``key``: from (0, 0) facing 0, one leg to its point,
    named first as the editor writes it."""
    starter = Composer if name is None else Composer.named(name)
    route = starter.start_at(_Pose(0, 0, 0))
    return route.to(_Point(*_TABLE["routes"][key]))


def _apply(step, autos, choosers):
    op = step["op"]
    if op == "setlist":
        made = _named_setlist(step["name"])
        autos[step["id"]] = made if step.get("empty") else made.drive(_route(step.get("route", "a")))
    elif op == "composer":
        autos[step["id"]] = _route(step.get("route", "a"), step.get("name"))
    elif op == "register":
        auto = autos[step["id"]]
        if "as" in step:
            TempoAutos.register(step["as"], auto)
        else:
            TempoAutos.register(auto)
    elif op == "autoRegister":
        TempoAutos.auto_register(step["enabled"])
    elif op == "names":
        assert TempoAutos.names() == step["expect"]
    elif op == "get":
        found = TempoAutos.get(step["name"])
        if step["expect"] is None:
            assert found is None
        else:
            assert found is autos[step["expect"]]
    elif op == "chooser":
        wanted = step.get("filter")
        if wanted is not None:
            def only(f):
                if wanted.get("setlists"):
                    f = f.setlists()
                if wanted.get("composers"):
                    f = f.composers()
                if "named" in wanted:
                    f = f.named(wanted["named"])
                return f
            choosers[step["id"]] = TempoAutos.chooser(only)
        elif "default" in step:
            choosers[step["id"]] = TempoAutos.chooser(autos[step["default"]])
        else:
            choosers[step["id"]] = TempoAutos.chooser()
    elif op == "options":
        assert _auto_registry.options_for_testing(choosers[step["id"]]) == step["expect"]
    elif op == "robot":
        enabled = step["enabled"]
        _auto_registry.set_disabled_for_testing(lambda: not enabled)
    else:
        raise AssertionError(f"unknown op {op}")


@pytest.mark.parametrize("scenario", _TABLE["scenarios"], ids=lambda s: s["name"])
def test_scenario(scenario):
    ops = {step["op"] for step in scenario["steps"]}
    if not _HAS_WPILIB and "chooser" in ops:
        pytest.skip("a chooser needs wpilib")
    if not _HAS_WPIMATH and "setlist" in ops:
        pytest.skip("a Setlist needs wpimath")
    autos, choosers = {}, {}
    for step in scenario["steps"]:
        if "error" not in step:
            _apply(step, autos, choosers)
            continue
        expected = _TABLE["messages"][step["error"]]
        name = step.get("errorName", step.get("as", step.get("name", "")))
        with pytest.raises(_KINDS[expected["error"]]) as raised:
            _apply(step, autos, choosers)
        assert str(raised.value) == expected["message"].replace("{name}", name), step


def test_registering_a_named_composer_under_another_name_drops_its_old_entry():
    route = _route(name="First")
    TempoAutos.register("Second", route)
    assert TempoAutos.names() == ["Second"]
    assert TempoAutos.get("Second") is route


def test_a_frozen_route_refuses_more_legs():
    route = _route()
    route._freeze()
    with pytest.raises(RuntimeError, match="frozen"):
        route.to(2, 0)
    assert TempoAutos.names() == []


@needs_wpimath
def test_all_lists_autos_in_registration_order():
    first = _named_setlist("First")
    second = _route(name="Second")
    assert TempoAutos.all() == [first, second]


def test_a_blank_name_never_registers():
    for name in ("", "   ", "\t", "\n"):
        if _HAS_WPIMATH:
            with pytest.raises(ValueError, match="non-blank"):
                _named_setlist(name)
        with pytest.raises(ValueError) as raised:
            Composer.named(name)
        assert str(raised.value) == _TABLE["messages"]["blankName"]["message"]
    assert TempoAutos.names() == []


def test_a_custom_auto_registers_by_hand_and_filters_leave_it_out():
    from tempo import Auto

    class Wrapped(Auto):
        def schedule(self):
            pass

    custom = Wrapped()
    with pytest.raises(ValueError) as raised:
        TempoAutos.register(custom)
    assert str(raised.value) == _TABLE["messages"]["unnamed"]["message"]
    TempoAutos.register("Wrapped", custom)
    assert TempoAutos.get("Wrapped") is custom
    accepts = _auto_registry.Filter(setlists=True, composers=True)
    assert not accepts.accepts("Wrapped", custom)
    assert _auto_registry.ALL.accepts("Wrapped", custom)


def test_tempo_autos_is_not_instantiated():
    with pytest.raises(TypeError):
        TempoAutos()


def test_two_frozen_autos_named_alike_are_compared_as_the_second_freezes(capsys):
    first = _route("a", "Taxi")
    same = _route("a", "Taxi")
    other = _route("b", "Taxi")
    assert _auto_registry.pending_for_testing() == ["Taxi", "Taxi"]
    first._freeze()
    assert not same.is_frozen() and not other.is_frozen(), (
        "a freeze never freezes an auto still being authored")
    assert _auto_registry.pending_for_testing() == ["Taxi", "Taxi"]
    same._freeze()
    assert _auto_registry.pending_for_testing() == ["Taxi"]
    capsys.readouterr()
    other._freeze()
    other._freeze()
    first._freeze()
    message = _TABLE["messages"]["duplicateName"]["message"].replace("{name}", "Taxi")
    kept = _TABLE["messages"]["duplicateNameKept"]["message"].replace("{name}", "Taxi")
    assert capsys.readouterr().err.splitlines() == [kept], "a freeze reports a clash once"
    assert _auto_registry.pending_for_testing() == ["Taxi"]
    with pytest.raises(RuntimeError) as raised:
        TempoAutos.names()
    assert str(raised.value) == message
    assert _auto_registry.pending_for_testing() == []
    assert TempoAutos.all() == [first]


def test_all_compares_pending_autos():
    first = _route("a", "Taxi")
    _route("b", "Taxi")
    with pytest.raises(RuntimeError, match="two different autos"):
        TempoAutos.all()
    assert TempoAutos.all() == [first]


def test_a_pending_auto_registered_by_hand_keeps_the_entry_when_it_matches():
    first = _route("a", "Taxi")
    again = _route("a")
    TempoAutos.register("Taxi", again)
    assert TempoAutos.names() == ["Taxi"]
    TempoAutos.auto_register(False)
    assert TempoAutos.names() == ["Taxi"]
    assert TempoAutos.get("Taxi") is first


def test_a_custom_auto_under_a_held_name_is_refused():
    from tempo import Auto

    class Wrapped(Auto):
        def schedule(self):
            pass

    _route("a", "Taxi")
    TempoAutos.register("Taxi", Wrapped())
    with pytest.raises(RuntimeError, match="two different autos"):
        TempoAutos.names()


def _two_routes_with(first_hook, second_hook):
    _route("a", "Taxi").run(0, 1, first_hook)
    _route("a", "Taxi").run(0, 1, second_hook)


def _plain_hook():
    pass


def _captures(value):
    return lambda: value


class _Arm:
    def raise_arm(self):
        pass


def test_the_same_plain_function_or_lambda_compares_equal():
    _two_routes_with(_plain_hook, _plain_hook)
    assert TempoAutos.names() == ["Taxi"]
    TempoAutos.reset_for_testing()
    hooks = [lambda: None for _ in range(2)]
    _two_routes_with(hooks[0], hooks[1])
    assert TempoAutos.names() == ["Taxi"]


@pytest.mark.parametrize("hooks", [
    lambda: (_captures(1), _captures(2)),
    lambda: (_captures(1), _captures(1)),
    lambda: (functools.partial(print, 1), functools.partial(print, 2)),
    lambda: (_Arm().raise_arm, _Arm().raise_arm),
], ids=["captured value", "capturing closure", "partial", "bound method"])
def test_autos_that_differ_only_in_what_a_hook_holds_are_refused(hooks):
    _two_routes_with(*hooks())
    with pytest.raises(RuntimeError, match="two different autos"):
        TempoAutos.names()


def test_autos_that_differ_only_in_a_command_object_are_refused():
    commands2 = pytest.importorskip("commands2")
    _two_routes_with(commands2.cmd.none(), commands2.cmd.none())
    with pytest.raises(RuntimeError, match="two different autos"):
        TempoAutos.names()


def test_autos_that_differ_only_in_an_end_check_are_refused():
    checks = [lambda: True for _ in range(2)]
    _route("a", "Taxi").end_when(checks[0])
    _route("a", "Taxi").end_when(checks[1])
    with pytest.raises(RuntimeError, match="two different autos"):
        TempoAutos.names()


def test_a_name_waits_for_a_valid_start_and_builds_independent_routes():
    builder = Composer.named("Taxi")
    assert isinstance(builder, NamedBuilder)
    assert TempoAutos.names() == []
    with pytest.raises(ValueError):
        builder.start_at(None)
    assert TempoAutos.names() == []
    first = builder.start_at(0, 0, 0).to(1, 0)
    second = builder.start_at(_Pose(0.0, 0.0, 0.0)).to(1, 0)
    assert first is not second
    assert TempoAutos.names() == ["Taxi"]
    assert TempoAutos.get("Taxi") is first
    assert isinstance(Composer.__dict__["named"], classmethod)


def test_a_none_name_is_refused_before_a_route_exists():
    with pytest.raises(ValueError) as raised:
        Composer.named(None)
    assert str(raised.value) == _TABLE["messages"]["blankName"]["message"]
    assert TempoAutos.names() == []


@pytest.mark.parametrize("missing", ["_active_config", "_active_pack"])
def test_named_point_to_point_requires_the_same_ready_state_as_tempo_to(monkeypatch, missing):
    monkeypatch.setattr(Tempo, missing, None)
    builder = Composer.named("Taxi")
    assert not Tempo.is_ready()
    with pytest.raises(RuntimeError) as unnamed:
        Tempo.to(1, 1)
    with pytest.raises(RuntimeError) as named:
        builder.to(1, 1)
    assert str(named.value) == str(unnamed.value)
    assert TempoAutos.names() == []


def test_every_named_point_to_point_form_keeps_the_live_start():
    from tempo import Bias
    pose, point, bias = _Pose(1, 1, 0.4), _Point(1, 1), Bias.toward(0.0, 0.5)
    forms = [(pose,), (point,), (1, 1), (1, 1, 0.4), (pose, bias),
             (point, bias), (1, 1, bias), (1, 1, 0.4, bias),
             (lambda: pose,), (lambda: point,)]
    for i, args in enumerate(forms):
        name = f"Live {i}"
        route = Composer.named(name).to(*args)
        assert TempoAutos.get(name) is route
        assert route._starts_at_live_pose
        route.reset_odometry(True)
        with pytest.raises(RuntimeError, match="no start pose"):
            route._freeze()


def test_an_enabled_robot_unpins_its_pick_once_and_later_loops_touch_nothing(monkeypatch):
    """the first enabled loop unpins the pick the disabled loops warmed; the
    loops after it find nothing to unpin, and a pick warmed again while
    disabled is unpinned again on the next enable."""

    class _Warmer(_auto_registry.Warmer):
        def __init__(self):
            self.warmed = 0
            self.unpinned = 0

        def warm(self, auto, from_update):
            self.warmed += 1
            return False

        def unpin_all(self):
            self.unpinned += 1

        def on_scheduler_loop(self, action):
            pass

    warmer = _Warmer()
    monkeypatch.setattr(_auto_registry, "_warmer", warmer)
    pick = object()
    disabled = [True]
    _auto_registry.set_disabled_for_testing(lambda: disabled[0])
    _auto_registry.pre_plan(lambda: pick)
    try:
        _auto_registry.tick(from_update=True)
        assert warmer.warmed == 1 and _auto_registry.pinned_for_testing() is pick
        disabled[0] = False
        for _ in range(4):
            _auto_registry.tick(from_update=True)
        assert warmer.unpinned == 1 and _auto_registry.pinned_for_testing() is None
        disabled[0] = True
        _auto_registry.tick(from_update=True)
        disabled[0] = False
        _auto_registry.tick(from_update=True)
        _auto_registry.tick(from_update=True)
        assert (warmer.warmed, warmer.unpinned) == (2, 2)
    finally:
        _auto_registry.reset_for_testing()


def test_populate_refuses_without_a_command_framework(monkeypatch):
    from tempo import _command_base
    monkeypatch.setattr(_command_base, "HAS_COMMANDS2", False)
    with pytest.raises(ImportError) as refused:
        TempoAutos.populate(object())
    assert str(refused.value) == ("[Tempo] no command framework is installed;"
                                  " use TempoAutos.chooser()")
