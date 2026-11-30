"""``TempoCommand.plan_source()`` reports what the core's first leg drove: the
warm-up's plan where the robot stands within the arrival tolerance of the
start, and a live plan naming why otherwise, in the words and cases of
``tests/fixtures/api/firstPlanSource.json``, which Java and C++ read too."""

from __future__ import annotations

import json
import time
from pathlib import Path

import pytest

from tempo import _first_plan

try:
    import commands2  # noqa: F401
except ImportError:  # the robotpy stack is optional; CI installs pytest only
    commands2 = None
else:
    from ._setlist_harness import harness  # noqa: F401  (fixture)

FIXTURE = json.loads((Path(__file__).resolve().parents[2]
                      / "tests/fixtures/api/firstPlanSource.json").read_text())


def test_the_labels_are_the_fixture_s_words():
    labels = FIXTURE["labels"]
    assert _first_plan.label(0) is None
    for code, words in labels.items():
        assert _first_plan.label(int(code)) == words, code
    assert _first_plan.label(len(labels) + 1) is None


@pytest.mark.skipif(commands2 is None, reason="needs the robotpy stack")
def test_the_command_reports_what_the_core_drove(harness, monkeypatch, capsys):  # noqa: F811
    from tempo import Alliance, Composer, Region, _console
    from tempo._geometry import _Point, _Pose, out_pose
    from tempo.config import _ResolvedConfig
    from tempo.tempo_facade import Tempo
    from tempo.types import FollowerGains, ReplanSettings, TrajectoryConstraints
    from tempo.wpi import _warm_selection
    from tempo.wpi.tempo_command import TempoCommand

    route = FIXTURE["route"]
    config = _ResolvedConfig(ReplanSettings.defaults(), TrajectoryConstraints(5.0, 6.0, 7.0),
                         FollowerGains.defaults(), route["footprintCircleM"])
    monkeypatch.setattr(Tempo, "config", classmethod(lambda cls: config))
    monkeypatch.setattr(Tempo, "_active_config", config)
    _warm_selection._reset_for_testing()
    sx, sy, sh = route["start"]
    tx, ty = route["to"]
    for case in FIXTURE["cases"]:
        name = case["name"]
        dx, dy, dh = case["offset"]
        composer = Composer.start_at(_Pose(sx, sy, sh)).origin_alliance(Alliance.NEUTRAL)
        for rect in case.get("avoid", []):
            composer.avoid(Region.rectangle(*rect))
        composer.to(_Point(tx, ty))

        def robot_runtime(composer=composer):
            runtime = composer._new_runtime_for_testing()
            runtime._robot_planning(0.0015)
            return runtime

        harness.place(_Pose(sx + dx, sy + dy, sh + dh))
        command = TempoCommand(
            harness.drive, lambda: out_pose(harness.pose()),
            lambda pose: None, harness._command,
            robot_runtime, "authored", _clock=lambda: harness.t,
            _scheduler=harness.scheduler)
        if not case.get("authoredRoute", True):
            # as on a robot: the loop never waits for the helper's plans
            command._waits_for_builds = False
            ox, oy, oh = case["disabled"][0]["offset"]
            harness.place(_Pose(sx + ox, sy + oy, sh + oh))
            capsys.readouterr()
            deadline = time.monotonic() + 60
            while True:
                assert time.monotonic() < deadline, f"{name}: the pose is planned from"
                command.warmup()
                harness.t += FIXTURE["loopS"]
                time.sleep(0.001)
                # a helper asking again for the authored plan holds the runtime meanwhile
                warmed = command._ready_auto
                if warmed is None or warmed._live_plans_asked < case["livePlans"]:
                    continue
                assert warmed._live_plans_asked == case["livePlans"], name
                progress = command.warm_progress()
                if progress.plans_asked > 0 and progress.plans_landed == progress.plans_asked:
                    assert not progress.ready, f"{name}: no plan from the authored start"
                    break
            _console.flush()
            said = [line for line in capsys.readouterr().err.splitlines()
                    if "no path was found" in line]
            assert len(said) == case["noRouteLines"], f"{name}: {said}"
            harness.place(_Pose(sx + dx, sy + dy, sh + dh))
            _starts_on(command, harness, case["source"], name)
            continue
        if case["warm"]:
            deadline = time.monotonic() + 60
            command.warmup()
            command._settle_warmup_for_testing()
            while not command.warm_progress().ready:
                assert time.monotonic() < deadline, f"{name}: the warm-up lands"
                command.warmup()
                time.sleep(0.005)
        live_plans = 0
        if "disabled" in case:
            for step in case["disabled"]:
                ox, oy, oh = step["offset"]
                harness.place(_Pose(sx + ox, sy + oy, sh + oh))
                until = harness.t + step["s"] - 1e-9
                while harness.t < until:
                    command.warmup()
                    while not command.warm_progress().ready:
                        assert time.monotonic() < deadline, f"{name}: the plans land"
                        time.sleep(0.001)
                        command.warmup()
                    harness.t += FIXTURE["loopS"]
            live_plans = case["livePlans"]
            harness.place(_Pose(sx + dx, sy + dy, sh + dh))
        if command._ready_auto is not None:
            assert command._ready_auto._live_plans_asked == live_plans, name
        _starts_on(command, harness, case["source"], name)


def _starts_on(command, harness, source, name):  # noqa: F811
    """start ``command`` and drive until its first leg does: it reports the
    words of ``source``."""
    command.initialize()
    deadline = time.monotonic() + 60
    while command.plan_source() is None:
        assert time.monotonic() < deadline, f"{name}: the first leg starts"
        command.execute()
        harness.t += 0.02
        time.sleep(0.002)
    assert command.plan_source() == FIXTURE["labels"][str(source)], name
    command.end(True)
    assert command.plan_source() == FIXTURE["labels"][str(source)], (
        f"{name}: still reported after the run")


def _warmed_route(harness, monkeypatch, pose_getter):  # noqa: F811
    """the fixture's route, warmed until its plans have landed, as a standalone
    command that reads the robot's pose from ``pose_getter``."""
    from tempo import Alliance, Composer
    from tempo._geometry import _Point, _Pose
    from tempo.config import _ResolvedConfig
    from tempo.tempo_facade import Tempo
    from tempo.types import FollowerGains, ReplanSettings, TrajectoryConstraints
    from tempo.wpi import _warm_selection
    from tempo.wpi.tempo_command import TempoCommand

    route = FIXTURE["route"]
    config = _ResolvedConfig(ReplanSettings.defaults(), TrajectoryConstraints(5.0, 6.0, 7.0),
                         FollowerGains.defaults(), route["footprintCircleM"])
    monkeypatch.setattr(Tempo, "config", classmethod(lambda cls: config))
    monkeypatch.setattr(Tempo, "_active_config", config)
    _warm_selection._reset_for_testing()
    sx, sy, sh = route["start"]
    composer = (Composer.start_at(_Pose(sx, sy, sh))
                .origin_alliance(Alliance.NEUTRAL).to(_Point(*route["to"])))

    def robot_runtime():
        runtime = composer._new_runtime_for_testing()
        runtime._robot_planning(0.0015)
        return runtime

    harness.place(_Pose(sx, sy, sh))
    command = TempoCommand(
        harness.drive, pose_getter, lambda pose: None, harness._command,
        robot_runtime, "authored", _clock=lambda: harness.t, _scheduler=harness.scheduler)
    deadline = time.monotonic() + 60
    command.warmup()
    command._settle_warmup_for_testing()
    while not command.warm_progress().ready:
        assert time.monotonic() < deadline, "the warm-up lands"
        command.warmup()
        time.sleep(0.005)
    return command


@pytest.mark.skipif(commands2 is None, reason="needs the robotpy stack")
def test_a_pose_that_is_not_finite_plans_nothing_and_raises_nothing(
        harness, monkeypatch):  # noqa: F811
    """a drivetrain that reports a pose that is not finite, as one may before
    it knows where it is, has nothing planned from it and nothing raised, and
    a robot then standing at the start drives the warmed plan."""
    from tempo._geometry import out_pose

    sx, sy, sh = FIXTURE["route"]["start"]
    assert len(FIXTURE["notFinitePoses"]) == 10
    for bad in FIXTURE["notFinitePoses"]:
        reported = tuple(value if named is None else float(named)
                         for named, value in zip(bad, (sx, sy, sh)))
        given = {"pose": None}
        # a drivetrain may hand Tempo a wpimath pose or an (x, y, heading) triple
        command = _warmed_route(
            harness, monkeypatch,
            lambda: given["pose"] if given["pose"] is not None else out_pose(harness.pose()))
        given["pose"] = reported
        until = harness.t + FIXTURE["notFiniteS"]
        while harness.t < until:
            command.warmup()
            harness.t += FIXTURE["loopS"]
        assert command._ready_auto._live_plans_asked == 0, bad
        assert command._ready_auto._live_poses_reported > 0, f"{bad}: passed to the core"
        given["pose"] = None
        _starts_on(command, harness, 1, str(bad))


@pytest.mark.skipif(commands2 is None, reason="needs the robotpy stack")
def test_a_settled_pose_is_not_reported_again_until_it_moves(
        harness, monkeypatch):  # noqa: F811
    """once the core says a pose is settled the warm-up passes it on once in
    ``everyLoops`` loops, and again on the loop it moves."""
    from tempo import tempo_auto
    from tempo._geometry import _Pose, out_pose

    settled = FIXTURE["settled"]
    assert tempo_auto.SETTLED_WITHIN_M == settled["withinM"]
    assert tempo_auto.SETTLED_WITHIN_RAD == settled["withinRad"]
    assert tempo_auto.SETTLED_EVERY_LOOPS == settled["everyLoops"]
    assert tempo_auto.SETTLED_READ_EVERY_LOOPS == settled["readEveryLoops"]
    sx, sy, sh = FIXTURE["route"]["start"]
    command = _warmed_route(harness, monkeypatch, lambda: out_pose(harness.pose()))
    harness.place(_Pose(sx, sy + 0.30, sh))
    warmed = command._ready_auto
    deadline = time.monotonic() + 60
    # until the plan from the pose has landed and the core has called the pose settled
    before = -1
    while (before != warmed._live_poses_reported or not command.warm_progress().ready
           or warmed._live_plans_asked == 0):
        assert time.monotonic() < deadline, "the pose settles"
        before = warmed._live_poses_reported
        command.warmup()
        harness.t += FIXTURE["loopS"]
        time.sleep(0.001)
    loops, every = settled["loops"], settled["everyLoops"]
    for _ in range(loops):
        command.warmup()
        harness.t += FIXTURE["loopS"]
    reported = warmed._live_poses_reported - before
    assert loops // every - 1 <= reported <= loops // every + 1, reported
    assert warmed._live_plans_asked == 1
    harness.place(_Pose(sx + 2.0 * settled["withinM"], sy + 0.30, sh))
    before = warmed._live_poses_reported
    for _ in range(settled["readEveryLoops"]):
        command.warmup()
        harness.t += FIXTURE["loopS"]
    assert warmed._live_poses_reported == before + 1, "a moved pose is reported"
    command.end(True)


@pytest.mark.skipif(commands2 is None, reason="needs the robotpy stack")
def test_a_route_that_resets_or_cannot_be_first_plans_from_its_start_alone(
        harness, monkeypatch):  # noqa: F811
    """only a route that may start its run and keeps the robot's own pose is
    planned from where the robot rests: one that resets odometry, and one a
    Setlist reaches after another route, plan from the authored start alone,
    however long the robot rests off it."""
    from tempo import Alliance, Composer
    from tempo._geometry import _Point, _Pose, out_pose
    from tempo.config import _ResolvedConfig
    from tempo.tempo_facade import Tempo
    from tempo.types import FollowerGains, ReplanSettings, TrajectoryConstraints
    from tempo.wpi import _warm_selection
    from tempo.wpi.tempo_command import TempoCommand

    route = FIXTURE["route"]
    config = _ResolvedConfig(ReplanSettings.defaults(), TrajectoryConstraints(5.0, 6.0, 7.0),
                         FollowerGains.defaults(), route["footprintCircleM"])
    monkeypatch.setattr(Tempo, "config", classmethod(lambda cls: config))
    monkeypatch.setattr(Tempo, "_active_config", config)
    _warm_selection._reset_for_testing()
    sx, sy, sh = route["start"]
    tx, ty = route["to"]
    for resets in (True, False):
        composer = (Composer.start_at(_Pose(sx, sy, sh))
                    .origin_alliance(Alliance.NEUTRAL).reset_odometry(resets)
                    .to(_Point(tx, ty)))

        def robot_runtime(composer=composer):
            runtime = composer._new_runtime_for_testing()
            runtime._robot_planning(0.0015)
            return runtime

        harness.place(_Pose(sx, sy + 0.30, sh))
        command = TempoCommand(
            harness.drive, lambda: out_pose(harness.pose()),
            lambda pose: None, harness._command,
            robot_runtime, "authored" if resets else "force_no_reset",
            _clock=lambda: harness.t, _scheduler=harness.scheduler)
        deadline = time.monotonic() + 60
        command.warmup()
        command._settle_warmup_for_testing()
        while not command.warm_progress().ready:
            assert time.monotonic() < deadline, "the warm-up lands"
            command.warmup()
            time.sleep(0.005)
        for _ in range(150):
            command.warmup()
            harness.t += 0.02
        assert command._ready_auto._live_plans_asked == 0, (
            "resets odometry" if resets else "cannot be first")
        assert command.warm_progress().plans_asked == 1
        command.end(True)
