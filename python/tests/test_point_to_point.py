"""point-to-point: a Composer with no start pose starts wherever the robot is,
``Tempo.to(...)`` starts one, in a Setlist and from a teleop binding. Fixed
targets are authored blue and mirror once on red; a target a supplier answers
is read once as the run starts, in the field frame, and never mirrors. A
supplier with no target, or one that raises, fails the drive without raising on
the loop. The cases,
the field and the messages are tests/fixtures/api/pointToPoint.json, which the
Java and C++ suites read too. Mirrors Java ``PointToPointTest``."""

from __future__ import annotations

import json
import math
from pathlib import Path

import pytest

pytest.importorskip("commands2")

from tempo import Alliance, Composer, Setlist, Tempo  # noqa: E402
from tempo._geometry import _Pose

from ._setlist_harness import distance, harness  # noqa: E402,F401  (fixture)
from .conftest import _MINIMAL_PACK_TOML  # noqa: E402
from ._robotpy import UserCommand  # noqa: E402

FIXTURE = json.loads(
    (Path(__file__).resolve().parents[2] / "tests/fixtures/api/pointToPoint.json").read_text())
TOLERANCE_M = 0.06


def _message(key: str) -> str:
    return FIXTURE["messages"][key]["message"]


def _first_reference(harness):
    for tick in harness.ticks:
        if tick.reference is not None:
            return tick.reference
    return None


def test_the_fixture_field_is_the_harness_field():
    # the harness pack and the fixture's rotational pack describe one field
    fixture_pack = "\n".join(FIXTURE["packs"]["rotational"])
    for line in ("lengthM = 20.0", "widthM = 20.0", 'strategy = "centerRotate"',
                 "fieldCenterM = [10.0, 10.0]"):
        assert line in fixture_pack and line in _MINIMAL_PACK_TOML


@pytest.mark.parametrize("case", FIXTURE["starts"], ids=lambda case: case["name"])
def test_every_start_case_drives_from_the_live_pose_to_its_target(harness, monkeypatch, case):
    from tempo import GamePack

    alliance = Alliance[case["alliance"]]
    monkeypatch.setattr(Tempo, "_alliance_source", lambda: alliance)
    pack = GamePack.from_toml("\n".join(FIXTURE["packs"][case["pack"]]) + "\n")
    monkeypatch.setattr(Tempo, "pack", classmethod(lambda cls: pack))
    monkeypatch.setattr(Tempo, "_active_pack", pack)
    live = _Pose(*case["livePose"])
    harness.place(live)
    if "fixedTarget" in case:
        path = Tempo.to(*case["fixedTarget"])
    else:
        x, y, heading = case["suppliedTarget"]
        reads = []

        def supplier():
            reads.append(1)
            return _Pose(x, y, heading)
        path = Tempo.to(supplier)
    expected = tuple(case["expected"])
    harness.run_steps(Setlist._unregistered(case["name"]).drive(path))
    assert case["start"] == "livePose"
    first = _first_reference(harness)
    assert first is not None
    assert distance(first, live.x, live.y) < 0.05, "the first plan begins at the robot"
    assert harness.resets == [], "nothing resets odometry"
    assert distance(harness.pose(), *expected) <= TOLERANCE_M
    if "suppliedTarget" in case:
        assert len(reads) == case["reads"], "the supplier is read once"
        error = harness.pose().rotation().radians() - case["expectedHeading"]
        assert math.atan2(math.sin(error), math.cos(error)) == pytest.approx(0.0, abs=0.05)


def test_a_route_that_names_no_heading_keeps_the_heading_the_robot_starts_with(harness):
    harness.place(_Pose(3.0, 3.0, 1.2))
    assert harness.run(Tempo.to(6.0, 3.0).command(), max_s=20.0)
    assert harness.pose().rotation().radians() == pytest.approx(1.2, abs=0.05)


def test_a_pose_target_arrives_at_its_heading(harness):
    from ._robotpy import Pose2d as WpiPose2d, Rotation2d

    harness.place(_Pose(3.0, 3.0, 0.0))
    path = Tempo.to(lambda: WpiPose2d(6.0, 4.0, Rotation2d(1.0)))
    assert harness.run(path.command(), max_s=20.0)
    assert distance(harness.pose(), 6.0, 4.0) <= TOLERANCE_M
    assert harness.pose().rotation().radians() == pytest.approx(1.0, abs=0.05)


def test_resetting_odometry_with_no_start_fails_the_freeze(harness):
    path = Tempo.to(6.0, 3.0).reset_odometry(True)
    assert FIXTURE["messages"]["resetWithoutStart"]["error"] == "state"
    with pytest.raises(RuntimeError) as raised:
        Setlist.named("reset").drive(path).command()
    assert str(raised.value) == _message("resetWithoutStart")


def test_a_supplied_target_needs_a_supplier():
    assert FIXTURE["messages"]["supplierMissing"]["error"] == "missing"
    with pytest.raises(ValueError) as raised:
        Composer().to(None)
    assert str(raised.value) == _message("supplierMissing")


@pytest.mark.parametrize("failure", FIXTURE["failures"], ids=lambda case: case["name"])
def test_a_supplier_with_no_target_or_that_raises_fails_the_drive_without_raising(
        harness, capsys, failure):
    import commands2

    harness.place(_Pose(3.0, 3.0, 0.0))
    starts = []

    class Recovery(UserCommand):
        def initialize(self):
            starts.append(1)

        def isFinished(self):
            return True

    def supplier():
        if failure["answer"] == "throws":
            raise RuntimeError("no tag in view")
        return None
    command = Tempo.to(supplier).run_on_failure(Recovery()).command()
    assert harness.run(command, max_s=1.0), "finishes without raising"
    assert len(starts) == (1 if failure["recovers"] else 0), "runs run_on_failure"
    moved = any(tick.speeds.vx != 0.0 or tick.speeds.vy != 0.0 for tick in harness.ticks)
    assert moved == failure["drives"]
    assert harness.pose().x == pytest.approx(3.0, abs=1e-9)
    line = _message(failure["message"]).replace("{waypoint}", str(failure["waypoint"]))
    before, _, after = line.partition("{error}")
    printed = [text for text in capsys.readouterr().err.splitlines() if text.startswith("[Tempo] the target")]
    assert len(printed) == 1, printed
    assert printed[0].startswith(before) and printed[0].endswith(after), printed[0]


def test_a_warmed_route_is_taken_within_the_arrival_tolerance_and_built_off_the_loop_otherwise(
        harness):
    import threading
    import time
    from tempo import _background
    from tempo.wpi.tempo_command import TempoCommand
    from tempo._geometry import out_pose

    pose = [3.0, 3.0, 0.0]
    path = Tempo.to(6.0, 3.0, 0.0).to(6.0, 7.0)
    for moved in (0.001, 0.5):
        pose[0] = 3.0
        command = TempoCommand(
            harness.drive, lambda: out_pose(_Pose(*pose)), lambda _: None,
            lambda _: None, lambda: path._new_runtime(path._freeze()),
            _clock=lambda: harness.t, _scheduler=harness.scheduler)
        command._starts_at_live_pose = True
        command._waits_for_builds = False
        command.warmup()
        command._settle_warmup_for_testing()
        warmed = command._ready_auto
        assert warmed is not None, "the warm-up built a runtime"
        pose[0] += moved
        if moved < 0.01:
            command.initialize()
            assert not command._start_pending, "a warmed start within tolerance runs"
            assert command._auto is warmed, "the warmed runtime is taken"
            command.end(True)
            continue
        # the urgent helper is held across the start, so the start's own build
        # cannot land on the loop that asked for it
        release = threading.Event()
        running = threading.Event()
        _background.submit_urgent(lambda: (running.set(), release.wait(10)))
        assert running.wait(10), "the urgent helper never took the latch"
        try:
            command.initialize()
            assert command._start_pending, "a robot that moved holds while its runtime builds"
            assert command._auto is not warmed
            build = command._build
            assert build is not None and not build.landed()
            release.set()
            deadline = time.monotonic() + 10.0
            while command._start_pending and time.monotonic() < deadline:
                command.execute()
                time.sleep(0.001)
            assert not command._start_pending, "the run never started after its build landed"
            assert command._auto is not None and command._auto is not warmed
            assert build.ran_on_for_testing().name == "TempoUrgent"
        finally:
            release.set()
            command.end(True)


def test_a_supplier_is_read_again_as_each_run_starts(harness):
    harness.place(_Pose(3.0, 3.0, 0.0))
    target = [7.0, 3.0]
    reads = []

    def supplier():
        reads.append(1)
        return (target[0], target[1])
    command = Tempo.to(supplier).command()
    assert harness.run(command, max_s=20.0)
    assert distance(harness.pose(), 7.0, 3.0) <= TOLERANCE_M
    target[1] = 6.0
    assert harness.run(command, max_s=20.0)
    assert distance(harness.pose(), 7.0, 6.0) <= TOLERANCE_M
    assert len(reads) == 2, "once a run"


def test_a_teleop_binding_runs_while_held_and_starts_again_from_where_the_robot_is(harness):
    # whileTrue: the command starts as the button is pressed and is cancelled
    # as it is released; a press again starts a fresh run from the robot's pose
    harness.place(_Pose(3.0, 3.0, 0.0))
    assist = Tempo.to(9.0, 3.0).command()
    release_at = harness.t + 0.8
    assert harness.race(assist, lambda: harness.t >= release_at, max_s=5.0)
    released = harness.pose()
    assert 3.2 < released.x < 8.5, "the release ended the drive short of the target"
    for _ in range(25):
        harness.advance()
    pressed_again = harness.pose()
    harness.ticks.clear()
    assert harness.run(assist, max_s=20.0)
    assert distance(harness.ticks[0].pose, pressed_again.x, pressed_again.y) < 1e-9
    assert harness.resets == []
    assert distance(harness.pose(), 9.0, 3.0) <= TOLERANCE_M


@pytest.mark.parametrize("join", FIXTURE["joins"], ids=lambda join: join["name"])
def test_a_setlist_never_drives_to_a_startless_route(harness, join):
    gap = join["gapM"]
    first = Composer.start_at(_Pose(2.0, 2.0, 0.0)).reset_odometry(True).to(5.0, 2.0)
    then = Tempo.to(5.0 + gap, 6.0)
    harness.run_steps(Setlist.named(f"join {gap}").drive(first).drive(then))
    assert any(tick.connecting for tick in harness.ticks) == join["connects"]
    assert distance(harness.pose(), 5.0 + gap, 6.0) <= TOLERANCE_M


def test_a_startless_route_is_named_by_where_the_robot_is_in_setlist_messages(harness):
    path = Tempo.to(5.0, 2.0)
    with pytest.raises(ValueError) as raised:
        Setlist.named("at").drive(path).at(2).run_after(lambda: None).command()
    assert FIXTURE["routeName"] in str(raised.value)


def test_a_simulation_starts_a_startless_route_where_it_is_told(harness):
    from tempo import SimRun

    run = SimRun.of(Tempo.to(6.0, 3.0)).starting_at(
        _Pose(3.0, 4.0, 0.0)).go()
    assert distance(run.final_pose, 6.0, 3.0) <= TOLERANCE_M
    with pytest.raises(RuntimeError):
        SimRun.of(Tempo.to(6.0, 3.0)).go()


def test_the_route_has_no_start_until_it_runs(harness):
    path = Tempo.to(5.0, 2.0)
    path._close_open_leg()
    assert math.isnan(path._segments[0].rotation.start_heading_rad)


def test_a_warm_up_plans_the_later_legs_and_a_robot_that_moved_starts_where_it_is(harness):
    import time

    harness.place(_Pose(3.0, 3.0, 0.0))
    path = Tempo.to(6.0, 3.0, 0.0).to(6.0, 7.0)
    command = path.command()
    progress = None
    for _ in range(200):
        command.warmup()
        progress = command.warm_progress()
        if progress.ready:
            break
        time.sleep(0.01)
    assert progress is not None and progress.ready, progress
    assert progress.plans_asked == 1, "the later leg alone is planned ahead"
    # the robot is pushed before the auto starts
    harness.place(_Pose(4.0, 2.0, 0.0))
    assert harness.run(command, max_s=20.0)
    assert distance(harness.ticks[0].pose, 4.0, 2.0) < 1e-9
    assert harness.resets == []
    assert distance(harness.pose(), 6.0, 7.0) <= TOLERANCE_M


def test_a_route_is_compared_by_content_without_reading_its_supplier(harness):
    from tempo import _fingerprint

    reads = []

    def one():
        reads.append(1)
        return (5.0, 2.0)

    def other():
        reads.append(1)
        return (5.0, 2.0)
    first = _fingerprint.of(Tempo.to(one))
    assert first == _fingerprint.of(Tempo.to(one))
    assert first != _fingerprint.of(Tempo.to(other))
    assert reads == [], "comparing reads no supplier"
