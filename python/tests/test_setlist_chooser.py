import pytest

# The robotpy stack is optional; CI installs pytest only. These tests import it at
# module scope, so collection must skip rather than error when it is absent.
pytest.importorskip("commands2")

import commands2
import pytest

from tempo import Composer, Setlist, Tempo, TempoAutos
from tempo._geometry import _Point, _Pose
from tempo import _auto_registry
from ._robotpy import cmd  # noqa: E402
from .test_tempo_autos_chooser import selected_of  # noqa: E402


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
    # Committing a leg resolves Speed.FAST against the active config.
    monkeypatch.setattr(Tempo, "config", classmethod(lambda cls: _config))
    Setlist._reset_registry_for_testing()
    Setlist.configure(commands2.Subsystem(), lambda: None, lambda pose: None, lambda speeds: None)
    yield
    Setlist._reset_registry_for_testing()


def test_chooser_preserves_declaration_order_without_a_none_option():
    Setlist.named("First").then(commands2.cmd.none())
    Setlist.named("Second").then(commands2.cmd.none())
    chooser = TempoAutos.chooser()
    assert _auto_registry.options_for_testing(chooser) == ["First", "Second"]
    assert selected_of(chooser) is None


def test_explicit_default_is_selected_and_leaves_the_setlist_authorable():
    selected = Setlist.named("Selected").then(commands2.cmd.none())
    chooser = TempoAutos.chooser(selected)
    assert _auto_registry.options_for_testing(chooser) == ["Selected"]
    assert selected_of(chooser) is selected
    selected.then(commands2.cmd.none())


def test_duplicate_names_and_undeclared_defaults_are_atomic():
    first = Setlist.named("Duplicate").then(commands2.cmd.none())
    # a second auto under the name waits until the registry is read, then is
    # compared with the first by what it runs.
    Setlist.named("Duplicate").then(cmd("waitSeconds")(1))
    with pytest.raises(RuntimeError, match="two different autos"):
        TempoAutos.names()
    assert TempoAutos.names() == ["Duplicate"]
    assert TempoAutos.get("Duplicate") is first

    # a Setlist that survived a registry reset is a default that was never
    # registered here.
    stale = Setlist.named("Stale").then(commands2.cmd.none())
    TempoAutos.reset_for_testing()
    existing = TempoAutos.chooser()
    with pytest.raises(ValueError, match="registered auto"):
        TempoAutos.chooser(stale)
    Setlist.named("Fresh")
    assert _auto_registry.options_for_testing(existing) == ["Fresh"]


def test_blank_name_matrix_never_registers():
    for name in ("", "   ", "\t", "\n"):
        with pytest.raises(ValueError, match="non-blank"):
            Setlist.named(name)
    assert TempoAutos.names() == []
    chooser = TempoAutos.chooser()
    assert selected_of(chooser) is None
    assert _auto_registry.options_for_testing(chooser) == []


def test_scheduled_root_is_reused_and_command_roots_are_fresh():
    seen = []
    Setlist._set_scheduler_for_testing(seen.append)
    declared = Setlist.named("Direct").then(commands2.cmd.none())
    declared.schedule(); declared.schedule()
    # one root, which compiles a fresh tree on every run and keeps what pre-planning warmed.
    assert len(seen) == 2 and seen[0] is seen[1]
    assert declared._fresh_command_for_testing() is not declared._fresh_command_for_testing()


def test_a_chooser_freezes_nothing():
    first_composer = Composer.start_at(_Pose(0, 0, 0)).to(_Point(1, 0))
    first = Setlist.named("valid declaration").drive(first_composer)
    TempoAutos.chooser()
    assert not first_composer.is_frozen()
    assert first._definition is None
    first_composer.to(_Point(2, 0))
    first.wait(0)
