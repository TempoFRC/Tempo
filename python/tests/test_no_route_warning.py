"""A route's warm-up says, while the robot is disabled, which of its plans
found no route: one line a planning group, once however long the warm-up goes
on, in the words and cases of ``tests/fixtures/api/noRouteWarning.json``, which
Java and C++ read too."""

from __future__ import annotations

import json
import time
from pathlib import Path

import pytest

try:
    import commands2  # noqa: F401
except ImportError:  # the robotpy stack is optional; CI installs pytest only
    commands2 = None
else:
    from ._setlist_harness import harness  # noqa: F401  (fixture)

FIXTURE = json.loads((Path(__file__).resolve().parents[2]
                      / "tests/fixtures/api/noRouteWarning.json").read_text())


def _reported(console: str) -> list:
    """the lines of ``console`` that report a plan with no route, in print order."""
    return [line for line in console.splitlines() if "no path was found" in line]


def _warm_for(command, seconds: float, capsys) -> list:
    """warm ``command`` on the loop for ``seconds``; the lines it reported."""
    until = time.monotonic() + seconds
    while time.monotonic() < until:
        command.warmup()
        time.sleep(0.005)
    return _reported(capsys.readouterr().err)


def _warm_until(command, want: int, name: str, capsys) -> list:
    """warm ``command`` until it has reported ``want`` lines, or is ready where
    it is to report none; the lines."""
    lines: list = []
    deadline = time.monotonic() + 60
    while len(lines) < want or (want == 0 and not command.warm_progress().ready):
        assert time.monotonic() < deadline, f"{name}: the warm-up lands"
        lines += _warm_for(command, 0.05, capsys)
    return lines


def test_the_lines_are_the_fixture_s_words():
    """the two forms hold the words every case's lines are written in."""
    forms = FIXTURE["lines"]
    route = "the route from (2.00, 10.00)"
    for case in FIXTURE["cases"]:
        for line in case["lines"]:
            legs = case["legs"]
            single = "to waypoint" in line
            first = int(line.split("waypoint ")[1].split(" ")[0]) if single else 1
            last = first if single else len(legs)
            x, y = legs[first - 1]["to"]
            last_x, last_y = legs[last - 1]["to"]
            assert line == forms["waypoint" if single else "waypoints"].format(
                auto=FIXTURE["auto"], route=route, first=first, last=last,
                x=f"{x:.2f}", y=f"{y:.2f}", lastX=f"{last_x:.2f}", lastY=f"{last_y:.2f}",
            ), case["name"]


def _command(case, harness):
    """the fixture's route with the legs of ``case``, as a standalone command."""
    from tempo import Alliance, Arrival, Composer, Region
    from tempo._geometry import _Point, _Pose, out_pose
    from tempo.wpi.tempo_command import TempoCommand

    route = FIXTURE["route"]
    sx, sy, sh = route["start"]
    composer = (Composer.start_at(_Pose(sx, sy, sh))
                .origin_alliance(Alliance.NEUTRAL)
                .avoid(Region.rectangle(*route["avoid"])))
    for leg in case["legs"]:
        composer.to(_Point(*leg["to"]))
        composer.arrival(Arrival.STOP if leg["stop"] else Arrival.THROUGH)

    def robot_runtime():
        runtime = composer._new_runtime_for_testing()
        runtime._robot_planning(0.0015)
        return runtime

    harness.place(_Pose(sx, sy, sh))
    command = TempoCommand(
        harness.drive, lambda: out_pose(harness.pose()),
        lambda pose: None, harness._command,
        robot_runtime, "authored", _clock=lambda: harness.t,
        _scheduler=harness.scheduler)
    command.setName(FIXTURE["auto"])
    return command


@pytest.fixture
def reads(harness, monkeypatch):  # noqa: F811
    """the fixture's config in force, and one entry for each read of the
    core's no-route groups."""
    from tempo._native_auto import NativeAutoRuntime
    from tempo.config import _ResolvedConfig
    from tempo.tempo_facade import Tempo
    from tempo.types import FollowerGains, ReplanSettings, TrajectoryConstraints
    from tempo.wpi import _warm_selection

    config = _ResolvedConfig(ReplanSettings.defaults(), TrajectoryConstraints(5.0, 6.0, 7.0),
                         FollowerGains.defaults(), FIXTURE["route"]["footprintCircleM"])
    monkeypatch.setattr(Tempo, "config", classmethod(lambda cls: config))
    monkeypatch.setattr(Tempo, "_active_config", config)
    _warm_selection._reset_for_testing()
    made = []
    read = NativeAutoRuntime.warm_no_route
    monkeypatch.setattr(NativeAutoRuntime, "warm_no_route",
                        lambda self, legs: (made.append(1), read(self, legs))[1])
    return made


@pytest.mark.skipif(commands2 is None, reason="needs the robotpy stack")
def test_the_warm_up_says_once_which_plans_found_no_route(harness, reads, capsys):  # noqa: F811
    for case in FIXTURE["cases"]:
        name = case["name"]
        command = _command(case, harness)
        capsys.readouterr()
        want = sorted(case["lines"])
        del reads[:]
        assert sorted(_warm_until(command, len(want), name, capsys)) == want, name
        # long enough for the warm-up to ask for a failed first plan again
        assert _warm_for(command, 1.3, capsys) == [], f"{name}: a line was printed again"
        # the core is asked as plans land, never on every loop: once for a
        # route whose plans all land, and about once a second while a first
        # plan with no route keeps the runtime unplanned
        if not want:
            assert len(reads) == 1, f"{name}: {len(reads)} reads"
        assert len(reads) <= 8, f"{name}: {len(reads)} reads over some 270 warm-ups"
        # a runtime built afresh says it again, once
        command._drop_warmup()
        assert sorted(_warm_until(command, len(want), name, capsys)) == want, (
            f"{name}: built afresh")


@pytest.mark.skipif(commands2 is None, reason="needs the robotpy stack")
def test_a_run_asking_ahead_of_the_route_s_start_reads_and_prints_nothing(
        harness, reads, capsys):  # noqa: F811
    case = next(c for c in FIXTURE["cases"] if c["name"] == FIXTURE["enabledCase"])
    command = _command(case, harness)
    capsys.readouterr()
    # a running Setlist asks ahead for a later route on its enabled loops
    command._waits_for_builds = False
    asked = 0
    until = time.monotonic() + 2.5
    while time.monotonic() < until:
        asked += command._plan_ahead_of_start()
        time.sleep(0.005)
    assert asked and command._holds_warmup(), "the run asked ahead for the route"
    assert reads == [], "the core was asked on an enabled loop"
    assert _reported(capsys.readouterr().err) == [], "printed on an enabled loop"
    want = sorted(case["lines"])
    assert want
    assert sorted(_warm_until(command, len(want), case["name"], capsys)) == want
