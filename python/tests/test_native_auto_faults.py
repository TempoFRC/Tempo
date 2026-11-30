"""the core-sequencer shell's fault paths.

a tick the core refuses is a fault, never a command; a re-entry loop that does
not terminate is a fault, never a hang; and a route the core rejects names the
core's reason. Each is forced from the wrapper side, since none is reachable
through a healthy core.
"""

from __future__ import annotations

import pytest

from tempo import _native as native_module
from tempo import _route_serializer
from tempo.alliance import Alliance
from tempo.composer import Composer
from tempo.types import TempoException
from tempo._geometry import _Point, _Pose

from .conftest import requires_native

START = _Pose(5.0, 10.0, 0.0)


def _runtime():
    route = (Composer.start_at(START).origin_alliance(Alliance.NEUTRAL)
             .to(_Point(10.0, 10.0)))
    return route._new_runtime(route._freeze())


@requires_native
def test_a_failed_tick_raises_and_zeroes_the_shared_output(minimal_pack):
    auto = _runtime()
    try:
        moving = auto.tick(START, 0.0)
        for i in range(1, 10):
            moving = auto.tick(START, 0.02 * i)
        assert (moving.vx, moving.vy) != (0.0, 0.0), "the leg must be driving"

        rt = auto._native_rt
        live = rt._ptr
        rt._ptr = 0
        try:
            with pytest.raises(TempoException, match="tempo_auto_tick_status failed"):
                auto.tick(START, 0.2)
            # the output buffer is shared across ticks; the failed tick must
            # not leave the previous command in it.
            assert list(rt._speeds3) == [0.0, 0.0, 0.0]
        finally:
            rt._ptr = live
    finally:
        auto.close()


@requires_native
def test_an_endless_reentry_loop_is_cut_with_diagnostics(minimal_pack, monkeypatch):
    auto = _runtime()
    try:
        auto.tick(START, 0.0)
        monkeypatch.setattr(
            native_module._lib_bare, "tempo_auto_tick_status", lambda *args: -2)
        # one segment: 4 * 1 + 16.
        with pytest.raises(TempoException, match="re-entry loop exceeded 20 iterations"):
            auto.tick(START, 0.02)
    finally:
        auto.close()


@requires_native
def test_a_rejected_route_names_the_core_reason(minimal_pack, monkeypatch):
    auto = _runtime()
    monkeypatch.setattr(_route_serializer, "authored", lambda *args, **kwargs: "{")
    with pytest.raises(TempoException, match="rejected this route: authored route json"):
        auto.tick(START, 0.0)


@requires_native
def test_a_refused_read_never_answers_from_the_shared_buffer(minimal_pack):
    """the start-pose, progress and expected-pose reads share one output
    buffer. A read the core refuses (a null handle here, a caught panic on a
    robot) answers from what the wrapper knows, never with the previous
    read's values: a stale expected pose seeding odometry would shift the
    whole auto."""
    auto = _runtime()
    try:
        auto.tick(START, 0.0)
        rt = auto._native_rt
        expected = rt.expected_pose(0.5)
        assert expected is not None and expected != START, "the buffer holds a reference pose"
        live = rt._ptr
        rt._ptr = 0
        try:
            assert rt.runtime_start_pose() is None
            assert rt.progress_raw(0.5) is None
            assert auto._runtime_start_pose() == START
            assert auto.progress(0.5) == auto.Progress(-1, 1, 0.5)
        finally:
            rt._ptr = live
    finally:
        auto.close()


@requires_native
def test_a_raising_end_when_cancels_the_core_run_before_it_reaches_the_caller(minimal_pack):
    """an end_when predicate that raises while the auto is ticked directly
    cancels the core run before the exception reaches the caller, as Java's and
    C++'s TempoAuto.tick do. It is not a tick fault. The run reads CANCELLED
    and complete, and the next tick commands zero."""
    broken = RuntimeError("beam break read failed")
    raise_next = [False]

    def end_when():
        if raise_next[0]:
            raise_next[0] = False
            raise broken
        return False

    route = (Composer.start_at(START).origin_alliance(Alliance.NEUTRAL)
             .to(_Point(10.0, 10.0)).end_when(end_when))
    auto = route._new_runtime(route._freeze())
    try:
        moving = False
        t = 0.0
        for _ in range(25):
            command = auto.tick(START, t)
            t += 0.02
            if (command.vx, command.vy) != (0.0, 0.0):
                moving = True
                break
        assert moving, "the route must be driving before the predicate raises"

        raise_next[0] = True
        with pytest.raises(RuntimeError) as raised:
            auto.tick(START, t)
        assert raised.value is broken
        t += 0.02

        assert auto.phase is auto.Phase.CANCELLED, (
            "the core run is cancelled before the exception leaves the tick")
        assert auto.is_complete(t)
        assert not auto._is_tick_fault(broken), "a robot-code exception is not a tick fault"
        after = auto.tick(START, t)
        assert (after.vx, after.vy, after.omega) == (0.0, 0.0, 0.0)
        assert auto.phase is auto.Phase.CANCELLED
    finally:
        auto.close()
