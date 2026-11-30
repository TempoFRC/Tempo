"""a route command starts a ``run(Condition.passed(id))`` hook whose element
lies past the leg's end on the loop the leg arrives, the loop the recorded
traces and ``SimRun`` fire it on, and one loop before the leg's ``run_after``.
Mirrors the C++ ``PassedOnArrivalRoute`` case and the Java sim scenario."""

import pytest

# the robotpy stack is optional; CI installs pytest only. These tests import it at
# module scope, so collection must skip rather than error when it is absent.
pytest.importorskip("commands2")

import commands2

from tempo import Composer, Condition, GamePack, Setlist, Tempo
from tempo._geometry import _Point, _Pose

from ._setlist_harness import DT, harness  # noqa: F401  (fixture)
from .conftest import _MINIMAL_PACK_TOML
from ._robotpy import UserCommand, UserSubsystem  # noqa: E402

# centered at (8, 2): past the end of the leg from (2, 2) to (4, 2), where its
# center projects to 3.00 along it.
_BEYOND = """
[[field.zones]]
id = "beyond"
type = "rectangle"
minM = [7.5, 1.5]
maxM = [8.5, 2.5]
"""


class _Started(UserCommand):
    """a command that records the harness time of every start and finishes on
    its first execute."""

    def __init__(self, harness):
        super().__init__()
        self._harness = harness
        self.started_at = []

    def initialize(self):
        self.started_at.append(self._harness.t)

    def isFinished(self):
        return True


def test_the_hook_starts_on_the_loop_the_leg_arrives(harness, monkeypatch):
    with GamePack.from_toml(_MINIMAL_PACK_TOML + _BEYOND) as pack:
        monkeypatch.setattr(Tempo, "pack", classmethod(lambda cls: pack))
        monkeypatch.setattr(Tempo, "_active_pack", pack)
        at_hub = _Started(harness)
        after = _Started(harness)
        path = (Composer.start_at(_Pose(2, 2, 0)).reset_odometry(True)
                .to(_Point(4, 2))
                .run(Condition.passed("beyond"), at_hub)
                .run_after(after))
        assert harness.run(Setlist.named("passed").drive(path).command())

    assert len(at_hub.started_at) == 1, at_hub.started_at
    assert len(after.started_at) == 1, after.started_at
    assert at_hub.started_at[0] == pytest.approx(after.started_at[0] - DT, abs=1e-9)


class _Intake(UserSubsystem):
    pass


class _Spinning(UserCommand):
    """a command that never finishes and records how it starts and ends."""

    def __init__(self, harness, *requirements):
        super().__init__()
        self._harness = harness
        self.started_at = []
        self.events = []
        self.addRequirements(*requirements)

    def initialize(self):
        self.started_at.append(self._harness.t)
        self.events.append("initialize")

    def end(self, interrupted):
        self.events.append("interrupted" if interrupted else "finished")


def test_the_hooks_start_on_the_loop_the_leg_arrives_in_a_run_with_its_own_commands(
        harness, monkeypatch):
    """the path's own hook and the run's leg hook on the same element start
    together on the arrival loop, a loop before the run's leg run_after, beside
    a whole-run run window. Mirrors the Java and C++ run cases."""
    with GamePack.from_toml(_MINIMAL_PACK_TOML + _BEYOND) as pack:
        monkeypatch.setattr(Tempo, "pack", classmethod(lambda cls: pack))
        monkeypatch.setattr(Tempo, "_active_pack", pack)
        spin = _Spinning(harness, _Intake())
        path_hook = _Started(harness)
        run_hook = _Started(harness)
        after = _Started(harness)
        path = (Composer.start_at(_Pose(2, 2, 0)).reset_odometry(True)
                .to(_Point(4, 2))
                .run(Condition.passed("beyond"), path_hook))
        auto = (Setlist.named("passed").drive(path)
                .run(0, 1, spin)
                .at(1)
                    .run(Condition.passed("beyond"), run_hook)
                    .run_after(after)
                .command())
        assert harness.run(auto)

    assert len(path_hook.started_at) == 1, path_hook.started_at
    assert len(run_hook.started_at) == 1, run_hook.started_at
    assert len(after.started_at) == 1, after.started_at
    arrival = after.started_at[0] - DT
    assert path_hook.started_at[0] == pytest.approx(arrival, abs=1e-9)
    assert run_hook.started_at[0] == pytest.approx(arrival, abs=1e-9)
    assert len(spin.started_at) == 1 and spin.started_at[0] < arrival
    assert spin.events == ["initialize", "interrupted"]
