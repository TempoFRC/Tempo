"""``arrive_with`` authoring against the shared table ``arriveWith.json``: the
refusals and their text, and the route JSON each leg carries to the core.
Mirrors the Java ``ArriveWithAuthoringTest``."""

from __future__ import annotations

import json
from pathlib import Path

import pytest

from tempo import Composer
from tempo._geometry import _Pose

from .conftest import _resolved_segments

_TABLE = json.loads((Path(__file__).parent.parent.parent / "tests" / "fixtures" / "api"
                     / "arriveWith.json").read_text())
_ERRORS = {"argument": ValueError, "state": RuntimeError}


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


class _Command:
    def initialize(self): pass
    def execute(self): pass
    def isFinished(self): return True
    def end(self, interrupted): pass
    def getRequirements(self): return set()
    def getName(self): return "align"


def _leg() -> Composer:
    return Composer.start_at(_Pose(2.0, 2.0, 0.0)).to(6.0, 2.0)


@pytest.mark.parametrize("refusal", _TABLE["refusals"], ids=lambda r: r["name"])
def test_every_refusal_raises_the_shared_text(refusal):
    expected = _TABLE["messages"][refusal["message"]]
    if "fraction" in refusal:
        expected = expected.replace("{value}", repr(float(refusal["fraction"])))
    kind = _ERRORS[refusal["error"]]
    if refusal.get("twice"):
        route = _leg().arrive_with(_Command())
        with pytest.raises(kind) as error:
            route.arrive_with(_Command())
    else:
        with pytest.raises(kind) as error:
            _leg().arrive_with(refusal["fraction"], _Command())
    assert str(error.value) == expected


def test_a_missing_command_and_a_leg_not_yet_written_are_refused():
    with pytest.raises(ValueError) as error:
        _leg().arrive_with(None)
    assert str(error.value) == _TABLE["messages"]["commandMissing"]
    with pytest.raises(ValueError):
        _leg().arrive_with(0.5, None)
    with pytest.raises(RuntimeError):
        Composer.start_at(_Pose(2.0, 2.0, 0.0)).arrive_with(_Command())
    with pytest.raises(TypeError):
        _leg().arrive_with("half", _Command())


@pytest.mark.parametrize("entry", _TABLE["serialized"], ids=lambda e: e["name"])
def test_each_leg_serializes_its_handover_point(entry):
    from tempo import Tempo
    command = _Command()
    route = _leg()
    if entry["call"]:
        route = (route.arrive_with(command) if entry["fraction"] is None
                 else route.arrive_with(entry["fraction"], command))
    route.to(6.0, 5.0)
    segments = route._freeze()["segments"]
    encoded = _resolved_segments(route)
    if entry["arriveWith"] is None:
        assert "arriveWith" not in encoded[0]
        assert segments[0].arrive_with is None
    else:
        assert encoded[0]["arriveWith"] == entry["arriveWith"]
        assert segments[0].arrive_with is command
    assert "arriveWith" not in encoded[1]


def test_the_handover_is_a_hook_of_its_leg():
    align = _Command()
    route = _leg().arrive_with(0.85, align).to(6.0, 5.0)
    hooks = route._freeze()["hooks"]
    assert [(h.kind, h.leg) for h in hooks] == [("arrive_with", 0)]
    assert hooks[0].command is align


@pytest.mark.parametrize("made", [None, 0], ids=["none", "an action's return"])
def test_a_callable_that_makes_no_command_is_refused_as_it_runs(made):
    """a plain callable is a factory here: an action alone cannot arrive."""
    from tempo._native_hooks import FACTORY_MADE_NOTHING
    route = _leg().arrive_with(lambda: made).to(6.0, 5.0)
    hook = route._freeze()["hooks"][0].command
    with pytest.raises(RuntimeError) as raised:
        hook.initialize()
    assert str(raised.value) == FACTORY_MADE_NOTHING
