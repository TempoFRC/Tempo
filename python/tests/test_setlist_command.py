import pytest

# the robotpy stack is optional; CI installs pytest only. These tests import it at
# module scope, so collection must skip rather than error when it is absent.
pytest.importorskip("commands2")

import commands2
import pytest

from tempo import Composer, Setlist, Tempo
from tempo._geometry import _Point, _Pose
from ._robotpy import name_of  # noqa: E402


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
    Setlist.configure(commands2.Subsystem(), lambda: None, lambda pose: None, lambda speeds: None)
    yield
    Setlist._reset_registry_for_testing()


def test_blank_names_are_rejected():
    for name in ("", "   ", "\t", "\n"):
        with pytest.raises(ValueError, match="non-blank"):
            Setlist.named(name)


def test_command_and_schedule_roots_are_fresh():
    seen = []
    Setlist._set_scheduler_for_testing(seen.append)
    declared = Setlist.named("Direct").then(commands2.cmd.none())
    declared.schedule(); declared.schedule()
    # one root, which compiles a fresh tree on every run and keeps what pre-planning warmed.
    assert len(seen) == 2 and seen[0] is seen[1]
    assert declared.command() is not declared.command()
    assert name_of(declared.command()) == "Direct"


def test_command_feeds_a_plain_sendable_chooser():
    """a Setlist's command goes into the year's stock chooser: wpilib's
    SendableChooser, or tunables.Selectable on RobotPy 2027.0.0a7, which has no
    SendableChooser."""
    import wpilib
    scored = Setlist.named("Score Two").then(commands2.cmd.none())
    if hasattr(wpilib, "SendableChooser"):
        chooser = wpilib.SendableChooser()
        chooser.setDefaultOption("Score Two", scored.command())
        assert chooser.getSelected() is not None
    else:
        tunables = pytest.importorskip("tunables")
        chooser = tunables.Selectable()
        chooser.add_default("Score Two", scored.command())
        assert chooser.get_selected() is not None


def test_failed_freeze_leaves_graphs_authorable():
    first_composer = Composer.start_at(_Pose(0, 0, 0)).to(_Point(1, 0))
    first = Setlist.named("valid declaration").drive(first_composer)
    invalid = Setlist.named("invalid declaration")

    with pytest.raises(RuntimeError, match="at least one step"):
        invalid.command()

    assert invalid._definition is None
    invalid.then(commands2.cmd.none())
    assert first._definition is None
    first_composer.to(_Point(2, 0))
    first.wait(0)
