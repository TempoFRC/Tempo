"""a team callback that raises as a route starts fails that drive and no more:
the console names the callback, run_after is skipped, the run's run_on_failure
starts once, the auto goes on to its next step, and nothing reaches the robot
loop."""

from __future__ import annotations

import time

import pytest

pytest.importorskip("commands2")

from tempo import Composer, Setlist, Tempo, TempoAutos  # noqa: E402
from tempo import _console  # noqa: E402
from tempo._geometry import _Point, _Pose, as_pose, out_pose  # noqa: E402
from tempo.wpi.setlist import _route_for_testing  # noqa: E402
from tempo.wpi.tempo_command import TempoCommand  # noqa: E402

from ._robotpy import UserCommand, is_done  # noqa: E402
from ._setlist_harness import harness  # noqa: E402,F401  (fixture)

CALLBACKS = {"pose": "pose callback", "reset": "pose reset callback",
             "alliance": "alliance callback", "measured": "measured speeds callback",
             "drive": "drive output callback"}
ALL_STARTS = ((_Pose(2.0, 2.0, 0.0), _Point(3.0, 2.0)), (_Pose(3.0, 2.0, 0.0), _Point(4.0, 2.0)),
              (_Pose(4.0, 2.0, 0.0), _Point(5.0, 2.0)))


@pytest.fixture(autouse=True)
def _unregistered(harness):
    TempoAutos.auto_register(False)


class _Probe(UserCommand):
    def __init__(self) -> None:
        super().__init__()
        self.starts = 0

    def initialize(self):
        self.starts += 1

    def isFinished(self):
        return True


class _BrokenOutput:
    """a drive callback that raises."""

    last = None

    def __init__(self, raising) -> None:
        self._raising = raising

    def __call__(self, *_args):
        self._raising()

    def send(self, *_args):
        self._raising()


def _raises(error):
    def raising(*_args):
        raise error
    return raising


def _break(route, callback, error):
    """``route`` starts cold, held at rest, with ``callback`` raising. Returns
    what mends a callback the whole auto shares."""
    route._discard_upcoming()
    route._waits_for_builds = False
    raising = _raises(error)
    if callback == "pose":
        route._pose_getter = raising
    elif callback == "reset":
        route._pose_setter = raising
    elif callback == "alliance":
        source = Tempo._alliance_source
        Tempo._alliance_source = raising

        def mend() -> None:
            Tempo._alliance_source = source
        return mend
    elif callback == "measured":
        route._velocity_runner.last = None
        route._measured_speeds = raising
    else:
        route._velocity_runner = _BrokenOutput(raising)
    return lambda: None


def _run_step(harness, compiled, index: int) -> None:
    run, steps, _ = compiled
    def every_loop():
        run.execute()
        time.sleep(0.0005)
    assert harness.run(steps[index], index, 20.0, every_loop, direct=False), "never ended"
    for _ in range(5):
        run.execute()


def _auto(harness):
    harness.place(ALL_STARTS[0][0])
    afters = [_Probe() for _ in ALL_STARTS]
    recovers = [_Probe() for _ in ALL_STARTS]
    setlist = Setlist.named("callbacks")
    for (start, target), after, recover in zip(ALL_STARTS, afters, recovers):
        path = Composer.start_at(start).reset_odometry(True).to(target)
        setlist = setlist.drive(path).run_on_failure(recover).run_after(after)
    compiled = setlist._compiled_steps_for_testing()
    compiled[0].mark_start(harness.t)
    return compiled, afters, recovers


def _said(capfd) -> str:
    _console.flush()
    return capfd.readouterr().err


@pytest.mark.parametrize("callback", CALLBACKS)
def test_a_first_routes_callback_fails_that_drive_and_the_auto_goes_on(
        callback, harness, capfd):
    compiled, afters, recovers = _auto(harness)
    mend = _break(_route_for_testing(compiled[1][0]), callback, RuntimeError("boom"))
    try:
        _run_step(harness, compiled, 0)
    finally:
        mend()
    err = _said(capfd)
    line = f"[Tempo] the route's start failed: the {CALLBACKS[callback]} threw (boom); the drive fails"
    assert err.count(line) == 1, err
    assert (afters[0].starts, recovers[0].starts) == (0, 1)
    _run_step(harness, compiled, 1)
    assert (afters[1].starts, recovers[1].starts) == (1, 0), "the next step runs"


@pytest.mark.parametrize("callback", tuple(c for c in CALLBACKS if c != "reset"))
def test_a_later_routes_callback_fails_that_drive_and_the_auto_goes_on(
        callback, harness, capfd):
    compiled, afters, recovers = _auto(harness)
    _run_step(harness, compiled, 0)
    assert afters[0].starts == 1
    mend = _break(_route_for_testing(compiled[1][1]), callback, RuntimeError("boom"))
    try:
        _run_step(harness, compiled, 1)
    finally:
        mend()
    err = _said(capfd)
    line = f"[Tempo] the route's start failed: the {CALLBACKS[callback]} threw (boom); the drive fails"
    assert err.count(line) == 1, err
    assert (afters[1].starts, recovers[1].starts) == (0, 1)
    _run_step(harness, compiled, 2)
    assert (afters[2].starts, recovers[2].starts) == (1, 0), "the next step runs"


def test_a_later_route_never_calls_the_reset_callback(harness, capfd):
    """only an auto's first route resets odometry."""
    compiled, afters, recovers = _auto(harness)
    _run_step(harness, compiled, 0)
    _break(_route_for_testing(compiled[1][1]), "reset", RuntimeError("boom"))
    _run_step(harness, compiled, 1)
    assert "route's start failed" not in _said(capfd)
    assert (afters[1].starts, recovers[1].starts) == (1, 0)


def test_a_callback_that_says_nothing_reads_unknown_failure(harness, capfd):
    compiled, afters, recovers = _auto(harness)
    _break(_route_for_testing(compiled[1][0]), "reset", RuntimeError())
    _run_step(harness, compiled, 0)
    assert _said(capfd).count("the pose reset callback threw (unknown failure)") == 1
    assert (afters[0].starts, recovers[0].starts) == (0, 1)


def test_a_failed_drive_whose_cleanup_raises_too_stays_off_the_loop(harness, capfd):
    """the drive callback is broken, so stopping the chassis raises as well."""
    compiled, afters, recovers = _auto(harness)
    _break(_route_for_testing(compiled[1][0]), "drive", RuntimeError("CAN bus off"))
    _run_step(harness, compiled, 0)
    err = _said(capfd)
    assert err.count("the drive output callback threw (CAN bus off)") == 1, err
    assert err.count("[Tempo] ending the failed route start also failed (CAN bus off)") == 1, err
    assert (afters[0].starts, recovers[0].starts) == (0, 1)


@pytest.mark.parametrize("callback", ("pose", "drive"))
def test_a_route_commands_held_start_raises_nothing(callback, harness, capfd):
    route = Composer.start_at(ALL_STARTS[0][0]).reset_odometry(True).to(ALL_STARTS[0][1])
    getter, output = (lambda: out_pose(harness.pose())), harness._command
    if callback == "pose":
        getter = _raises(RuntimeError("boom"))
    else:
        output = _raises(RuntimeError("boom"))
    command = TempoCommand(
        harness.drive, getter, lambda pose: harness.place(as_pose(pose)), output,
        route._new_runtime_for_testing, "authored",
        _clock=lambda: harness.t, _scheduler=harness.scheduler)
    command._waits_for_builds = False
    command.initialize()
    for _ in range(5):
        if is_done(command):
            break
        command.execute()
    assert is_done(command)
    command.end(False)
    assert _said(capfd).count(f"the {CALLBACKS[callback]} threw (boom)") == 1
