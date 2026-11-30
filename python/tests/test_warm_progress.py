"""a warm-up plans every leg of a route whose start the route fixes while the
robot is disabled, and says how far that has got (``warm_progress``). A command
robot code stops warming drops what its warm-up built once other commands have
been warmed on 50 more disabled loops, and builds it again when it is warmed
again; commands warmed together keep theirs, and an auto that starts drops the
others' warm-ups. Mirrors the Java ``WarmProgressTest``."""

from __future__ import annotations

import pytest

# the robotpy stack is optional; CI installs pytest only. These tests import it
# at module scope, so collection must skip rather than error when it is absent.
pytest.importorskip("commands2")

from tempo import Alliance, Arrival, Composer, Setlist
from tempo._geometry import _Point, _Pose
from tempo.wpi import WarmProgress
from tempo.wpi import _warm_selection
from tempo.wpi.setlist import _root_routes_for_testing
from tempo.wpi.warm_progress import NOT_WARMED

from ._setlist_harness import harness  # noqa: F401  (fixture)


def _three_legs():
    """three legs, each stopping at its end, from the route's authored start:
    three planning units, where legs driven through would share one plan."""
    return (Composer.start_at(_Pose(2, 2, 0)).origin_alliance(Alliance.BLUE)
            .reset_odometry(True).arrival(Arrival.STOP)
            .to(_Point(6.0, 2.0)).to(_Point(6.0, 6.0)).to(_Point(2.0, 6.0)))


def _command(harness, route, policy: str):
    from tempo.wpi.tempo_command import TempoCommand
    from tempo._geometry import as_pose, out_pose

    return TempoCommand(
        harness.drive, lambda: out_pose(harness.pose()),
        lambda pose: harness.place(as_pose(pose)), harness._command,
        route._new_runtime_for_testing, policy, _clock=lambda: harness.t,
        _scheduler=harness.scheduler)


def _warm(command) -> None:
    """warm ``command`` as robot code does and let the build land."""
    command.warmup()
    command._settle_warmup_for_testing()
    command.warmup()


@pytest.fixture
def clock(harness):
    """a registry of warmed commands with none in it"""
    _warm_selection._reset_for_testing()


def test_a_route_from_its_authored_start_plans_every_leg_while_disabled(harness, clock):
    command = _command(harness, _three_legs(), "authored")
    assert command.warm_progress() == NOT_WARMED
    _warm(command)
    assert command.warm_progress() == WarmProgress(3, 3, True), (
        "the first leg and the two after it")


def test_the_warm_up_alone_plans_every_later_leg_by_enable(harness, clock):
    """a later leg whose plan starts where the leg before it ends is asked for
    once that plan lands: the warm-up robot code runs each disabled loop asks
    for it, so the route is ready by enable with nothing else reading its
    progress."""
    import time

    route = _three_legs()

    def robot_runtime():
        # plans made by the workers, as on a robot, rather than in place
        runtime = route._new_runtime_for_testing()
        runtime._robot_planning(0.0015)
        return runtime

    from tempo.wpi.tempo_command import TempoCommand
    from tempo._geometry import as_pose, out_pose

    command = TempoCommand(
        harness.drive, lambda: out_pose(harness.pose()),
        lambda pose: harness.place(as_pose(pose)), harness._command,
        robot_runtime, "authored", _clock=lambda: harness.t,
        _scheduler=harness.scheduler)
    _warm(command)
    for _ in range(150):
        command.warmup()
        time.sleep(0.02)
    assert command.warm_progress() == WarmProgress(3, 3, True)


def test_a_route_a_run_reaches_after_another_plans_its_first_leg_too(harness, clock):
    # the core plans that leg from the route's start pose, as for a first route
    command = _command(harness, _three_legs(), "force_no_reset")
    _warm(command)
    assert command.warm_progress() == WarmProgress(3, 3, True)


def test_a_setlist_sums_its_routes_and_plans_the_later_route_s_legs(harness, clock):
    first = _three_legs()
    second = (Composer.start_at(_Pose(2, 6, 0)).origin_alliance(Alliance.BLUE)
              .arrival(Arrival.STOP).to(_Point(2.0, 9.0)).to(_Point(6.0, 9.0)))
    root = Setlist.named("Two").drive(first).drive(second).command()
    root.warmup()
    for route in _root_routes_for_testing(root):
        route._settle_warmup_for_testing()
    root.warmup()
    # the first route's three legs, and the later route's two
    assert root.warm_progress() == WarmProgress(5, 5, True)


def test_an_auto_robot_code_stops_warming_drops_its_warm_up_and_builds_it_again(
        harness, clock):
    selected = _command(harness, _three_legs(), "authored")
    other = _command(harness, _three_legs(), "authored")
    _warm(selected)
    assert selected.warm_progress().ready
    # warmed together on each loop, however long the loops take, both keep
    # what they built
    for _ in range(200):
        selected.warmup()
        other.warmup()
        other._settle_warmup_for_testing()
    assert selected.warm_progress().ready
    assert other.warm_progress().ready
    # the chooser moves to the other auto: the first keeps its warm-up for 50
    # loops, and drops it as the 51st begins
    for _ in range(_warm_selection.STALE_EPOCHS):
        other.warmup()
    assert selected.warm_progress().ready, "50 loops unwarmed keep it"
    other.warmup()
    assert selected.warm_progress() == NOT_WARMED
    assert other.warm_progress().ready
    # and back: the first builds everything again
    _warm(selected)
    assert selected.warm_progress() == WarmProgress(3, 3, True)


def test_a_command_warmed_once_in_a_loop_is_dropped_only_as_a_loop_ends(harness, clock):
    first = _command(harness, _three_legs(), "authored")
    second = _command(harness, _three_legs(), "authored")
    third = _command(harness, _three_legs(), "authored")
    _warm(third)
    # a loop warms the first and the second; the third, warmed before, is
    # unwarmed since
    for loop in range(_warm_selection.STALE_EPOCHS + 1):
        first.warmup()
        assert third.warm_progress().ready, f"loop {loop} began with it kept"
        second.warmup()
    first.warmup()
    assert third.warm_progress() == NOT_WARMED, "dropped as a loop began"


def test_an_auto_starting_drops_the_warm_up_of_one_robot_code_stopped_warming(harness, clock):
    starting = _command(harness, _three_legs(), "authored")
    other = _command(harness, _three_legs(), "authored")
    _warm(other)
    assert other.warm_progress().ready
    # the chooser moved to the starting auto a few loops before the start
    _warm(starting)
    for _ in range(3):
        starting.warmup()
    assert other.warm_progress().ready, "not stale yet"
    starting.initialize()
    try:
        assert starting._auto is not None
        assert other.warm_progress() == NOT_WARMED, "its plans ahead stop"
    finally:
        starting.end(True)


def test_a_command_starting_keeps_the_warm_ups_of_those_warmed_beside_it(harness, clock):
    """the route commands of a command group robot code built, each warmed on
    every loop."""
    first = _command(harness, _three_legs(), "authored")
    second = _command(harness, _three_legs(), "authored")
    third = _command(harness, _three_legs(), "authored")
    _warm(first)
    for _ in range(3):
        first.warmup()
        second.warmup()
        second._settle_warmup_for_testing()
        third.warmup()
        third._settle_warmup_for_testing()
    assert second.warm_progress().ready
    assert third.warm_progress().ready
    warmed_second = second._ready_auto
    first.initialize()
    try:
        assert first._auto is not None
        assert second.warm_progress().ready, "warmed beside the one that started"
        assert third.warm_progress().ready
    finally:
        first.end(True)
    second.initialize()
    try:
        assert second._auto is warmed_second, "the second starts on its own warm-up"
        assert third.warm_progress().ready
    finally:
        second.end(True)


def test_commands_made_warmed_and_run_once_leave_the_record(harness, clock):
    """a robot that builds a command per run, as for a button press, warms it
    once and runs it."""
    import gc
    import weakref
    kept = []
    for cycle in range(100):
        fresh = _command(harness, _three_legs(), "authored")
        _warm(fresh)
        fresh.initialize()
        fresh.end(True)
        assert _warm_selection.size_for_testing() <= 1, f"cycle {cycle}"
        # robot code may keep the command; the record still lets it go
        kept.append(fresh)
    assert _warm_selection.size_for_testing() == 0
    # one warmed and let go of without a run leaves as it is collected
    released = _command(harness, _three_legs(), "authored")
    _warm(released)
    released._discard_upcoming()
    gone = weakref.ref(released)
    del released
    gc.collect()
    assert gone() is None, "the record kept a released command alive"
    assert _warm_selection.size_for_testing() == 0


def test_a_running_auto_keeps_its_runtime_when_another_is_warmed(harness, clock):
    running = _command(harness, _three_legs(), "authored")
    other = _command(harness, _three_legs(), "authored")
    _warm(running)
    running.initialize()
    try:
        assert running._auto is not None
        for _ in range(2 * _warm_selection.STALE_EPOCHS + 1):
            other.warmup()
        assert running._auto is not None, "a running command keeps its runtime"
        assert not running.warm_progress().ready, "a running command reports no warm-up"
    finally:
        running.end(True)
