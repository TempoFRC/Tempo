"""the throwaway route robot init runs before the first auto
(``tempo._route_warmup``) drives its own stand-in to the end of its route,
reaches nothing of the robot's and leaves the autos robot code warms alone.
Mirrors the route part of Java ``RouteWarmupTest``."""

from __future__ import annotations

import pytest

pytest.importorskip("commands2")

from tempo import Setlist, TempoAutos, TempoLogging, _route_warmup  # noqa: E402
from tempo.tempo_facade import _Drivetrain  # noqa: E402
from tempo.wpi import tempo_command  # noqa: E402
from tempo._geometry import out_pose  # noqa: E402

from ._setlist_harness import harness  # noqa: F401,E402  (fixture)
from .test_tempo_autos_chooser import _two_legs, robot  # noqa: F401,E402  (fixtures)


@pytest.fixture
def fresh(monkeypatch):
    monkeypatch.setattr(_route_warmup, "_done", False)


def test_the_throwaway_route_runs_to_its_end(robot, harness, fresh, monkeypatch):
    ends = []
    real_end = tempo_command.TempoCommand.end

    def end(self, interrupted):
        if self._private:
            ends.append((interrupted, self._auto is not None and self._auto.is_complete(1e9)))
        real_end(self, interrupted)
    monkeypatch.setattr(tempo_command.TempoCommand, "end", end)
    _route_warmup.run_once()
    assert ends == [(False, True)], "it ran to the end of its route and ended there"
    _route_warmup.run_once()
    assert len(ends) == 1, "once per process"


def test_the_throwaway_route_reaches_nothing_of_the_robots(robot, harness, fresh, capfd):
    written = []
    TempoLogging.everything("Robot", lambda key, value: written.append(key)).apply()
    try:
        from tempo import Tempo
        Setlist.configure(_Drivetrain(), lambda: out_pose(harness.pose()), harness._reset,
                          harness._command)
        left = Setlist.named("Left").drive(_two_legs(2))
        TempoAutos.pre_plan(lambda: left)
        Tempo.update()
        root = left._direct_root
        warmed = root.warm_progress().plans_asked
        resets, writes = list(harness.resets), list(harness.writes)
        written.clear()
        _route_warmup.run_once()
        assert written == [], "logged to its own sink alone"
        assert harness.resets == resets and harness.writes == writes, "drove its own stand-in"
        assert root.warm_progress().plans_asked == warmed, "the pick keeps what it warmed"
        assert "[Tempo]" not in capfd.readouterr().err
    finally:
        TempoLogging.off()
