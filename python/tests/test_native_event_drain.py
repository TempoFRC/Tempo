"""the core's fired-hook queue, drained through the public binding.

a successful tick drains the queue itself, so the wrapper skips the native
drain until something may have refilled it: a notification, a cancel, or a
tick that failed, was rejected or asked for re-entry. These pin that no hook
is lost or repeated across each of those seams. Mirrors the Java
``NativeEventDrainTest``.
"""

from __future__ import annotations

import math

import pytest

from tempo import _native_auto
from tempo.alliance import Alliance
from tempo.arrival import Arrival
from tempo.composer import Composer
from tempo.control_law import Control
from tempo.types import TempoException
from tempo._geometry import _Point, _Pose

from .conftest import requires_native

START = _Pose(2.0, 10.0, 0.0)


def _blocked_route(during):
    """one leg that waits on a run_before, then fires ``during``."""
    return (Composer.start_at(START).origin_alliance(Alliance.NEUTRAL)
            .to(_Point(16.0, 10.0)).run_before(object()).run(0, 1, during))


@requires_native
def test_successful_ticks_drain_each_hook_exactly_once(minimal_pack):
    during = object()
    with (Composer.start_at(START).origin_alliance(Alliance.NEUTRAL)
          .to(_Point(16.0, 10.0)).run(0, 1, during)._new_runtime_for_testing()) as auto:
        auto.tick(START, 0.0)
        assert auto._drain_pending_schedule_commands() == [during]
        assert auto._drain_pending_schedule_commands() == []
        for _ in range(100):
            auto.tick(START, 0.0)
            assert auto._drain_pending_schedule_commands() == []


def _seventy_hooks(composer):
    """seventy leg-entry hooks, more than the 64 triggers a leg may carry: the
    core's fired kind 0, which recorded traces carry and no public verb
    authors, planted on the open leg."""
    hooks = [object() for _ in range(70)]
    composer._direct_draft().run_during.extend(hooks)
    return composer, hooks


@requires_native
def test_seventy_hooks_fired_by_a_tick_all_drain_on_that_loop(minimal_pack):
    """the tick's buffer holds 64 firings and reports all 70. The six that
    did not fit stay queued in the core, and the drain after the tick takes
    them on the same loop, as C++ does, so none starts a loop late or is lost
    when the route finishes."""
    route, hooks = _seventy_hooks(
        Composer.start_at(START).origin_alliance(Alliance.NEUTRAL).to(_Point(16.0, 10.0)))
    with route._new_runtime_for_testing() as auto:
        auto.tick(START, 0.0)
        assert auto._drain_pending_schedule_commands() == hooks
        assert auto._drain_pending_schedule_commands() == []


@requires_native
def test_seventy_hooks_fired_by_a_notification_all_drain_at_once(minimal_pack):
    """a drain writes at most 64 firings. A full buffer may leave more
    queued, so the drain goes on until one comes back short."""
    route, hooks = _seventy_hooks(
        Composer.start_at(START).origin_alliance(Alliance.NEUTRAL)
        .to(_Point(16.0, 10.0)).run_before(object()))
    with route._new_runtime_for_testing() as auto:
        auto.tick(START, 0.0)
        assert auto._drain_pending_schedule_commands() == []
        auto._notify_blocking_done(0.02)
        assert auto._drain_pending_schedule_commands() == hooks
        assert auto._drain_pending_schedule_commands() == []


@requires_native
def test_a_failure_notification_rereads_the_phase_and_the_queue(minimal_pack, monkeypatch):
    """notify_failed moves the leg out of DRIVING, so the cached phase from
    the last tick is stale; and like every notification it may queue
    firings, so the next drain asks the core for them."""
    during = object()
    with (Composer.start_at(START).origin_alliance(Alliance.NEUTRAL)
          .to(_Point(16.0, 10.0)).run(0, 1, during)._new_runtime_for_testing()) as auto:
        auto.tick(START, 0.0)
        assert auto._drain_pending_schedule_commands() == [during]
        assert auto.phase is auto.Phase.DRIVING

        drains = []
        native_drain = _native_auto._fast.tempo_auto_drain_fired

        def counting_drain(*args):
            drains.append(args)
            return native_drain(*args)

        monkeypatch.setattr(_native_auto._fast, "tempo_auto_drain_fired", counting_drain)
        assert auto._drain_pending_schedule_commands() == []
        assert drains == [], "the tick left the queue known to be empty"

        auto._notify_segment_failed(0.02)
        # the failed leg moves past its run_after at once, and it was the route's last.
        assert auto.phase is auto.Phase.DONE
        assert auto._drain_pending_schedule_commands() == []
        assert len(drains) == 1, "the drain after a notification asks the core"


@requires_native
def test_notification_fires_are_drained_without_another_tick(minimal_pack):
    during = object()
    with _blocked_route(during)._new_runtime_for_testing() as auto:
        auto.tick(START, 0.0)
        assert auto._drain_pending_schedule_commands() == []
        auto._notify_blocking_done(0.02)
        assert auto._drain_pending_schedule_commands() == [during]
        assert auto._drain_pending_schedule_commands() == []
        auto._notify_segment_arrived_by_tolerance(0.04)
        auto._notify_blocking_done(0.04)
        assert auto._drain_pending_schedule_commands() == []


@requires_native
@pytest.mark.parametrize("fault", [False, True])
def test_rejected_and_failed_ticks_keep_undrained_notifications(minimal_pack, monkeypatch, fault):
    during = object()
    with _blocked_route(during)._new_runtime_for_testing() as auto:
        auto.tick(START, 0.0)
        runtime = auto._native_rt
        auto._notify_blocking_done(0.02)
        if fault:
            monkeypatch.setattr(_native_auto._lib_bare, "tempo_auto_tick_status", lambda *args: -1)
            with pytest.raises(TempoException, match="tempo_auto_tick_status failed"):
                runtime.tick(START, 0.04)
            monkeypatch.undo()
        else:
            # the core rejects a non-finite pose without draining.
            runtime.tick(_Pose(math.nan, 10.0, 0.0), 0.04)
        assert runtime.drain_fired() == [(during, False)]
        assert runtime.drain_fired() == []


@requires_native
def test_reentrant_follower_notifications_keep_local_then_native_order(minimal_pack):
    first, second = object(), object()
    owner = []
    notify = [True]

    def follower(ctx):
        if notify[0]:
            notify[0] = False
            owner[0]._notify_segment_arrived_by_tolerance(0.0)
            owner[0]._notify_blocking_done(0.0)
            owner[0]._notify_blocking_done(0.0)
        return ctx.suggested

    route = (Composer.start_at(START).origin_alliance(Alliance.NEUTRAL)
             .to(_Point(8.0, 10.0)).arrival(Arrival.STOP).run(0, 1, first)
             .control(Control.custom(follower))
             .to(_Point(16.0, 10.0)).control(Control.standard())
             .run_before(object()).run(0, 1, second))
    with route._new_runtime_for_testing() as auto:
        owner.append(auto)
        auto.tick(START, 0.0)
        assert not notify[0], "the custom follower ran"
        assert auto._current_segment == 1
        assert auto.phase is auto.Phase.DRIVING
        assert auto._drain_pending_schedule_commands() == [first, second]
        assert auto._drain_pending_schedule_commands() == []


@requires_native
def test_fresh_input_reentry_keeps_every_fired_hook(minimal_pack):
    first, second = object(), object()
    reads = [0, 0]

    def ends_first():
        reads[0] += 1
        return True

    def holds_second():
        reads[1] += 1
        return False

    route = (Composer.start_at(START).origin_alliance(Alliance.NEUTRAL)
             .to(_Point(8.0, 10.0)).arrival(Arrival.STOP).run(0, 1, first)
             .end_when(ends_first)
             .to(_Point(16.0, 10.0)).run(0, 1, second).end_when(holds_second))
    with route._new_runtime_for_testing() as auto:
        auto.tick(START, 0.0)
        assert reads[0] > 0
        assert reads[1] > 0, "the new segment got fresh host inputs"
        assert auto._current_segment == 1
        assert auto._drain_pending_schedule_commands() == [first, second]
        assert auto._drain_pending_schedule_commands() == []


def _raising():
    raise RuntimeError("supplier failed")


@requires_native
def test_a_raising_predicate_after_reentry_leaves_hooks_drainable(minimal_pack):
    first, second = object(), object()
    advance = [False]
    route = (Composer.start_at(START).origin_alliance(Alliance.NEUTRAL)
             .to(_Point(8.0, 10.0)).arrival(Arrival.STOP).run(0, 1, first)
             .end_when(lambda: advance[0])
             .to(_Point(16.0, 10.0)).run(0, 1, second).end_when(_raising))
    with route._new_runtime_for_testing() as auto:
        auto.tick(START, 0.0)
        assert auto._drain_pending_schedule_commands() == [first]
        advance[0] = True
        with pytest.raises(RuntimeError, match="supplier failed"):
            auto.tick(START, 0.02)
        assert auto._drain_pending_schedule_commands() == [second]
        assert auto._drain_pending_schedule_commands() == []


@requires_native
@pytest.mark.parametrize("tick_before_cancel", [False, True])
def test_cancellation_keeps_hooks_a_notification_queued(minimal_pack, tick_before_cancel):
    during = object()
    with _blocked_route(during)._new_runtime_for_testing() as auto:
        auto.tick(START, 0.0)
        assert auto._drain_pending_schedule_commands() == []
        auto._notify_blocking_done(0.02)
        if tick_before_cancel:
            auto.tick(START, 0.04)
        auto.cancel()
        assert auto.phase is auto.Phase.CANCELLED
        assert auto._drain_pending_schedule_commands() == [during]
        assert auto._drain_pending_schedule_commands() == []


@requires_native
def test_a_drain_inside_a_predicate_cannot_hide_the_next_ticks_hooks(minimal_pack):
    owner = []
    reads = [0]
    first, second = object(), object()
    advance = [False]

    def draining():
        reads[0] += 1
        assert owner[0]._drain_pending_schedule_commands() == []
        return advance[0]

    route = (Composer.start_at(START).origin_alliance(Alliance.NEUTRAL)
             .to(_Point(8.0, 10.0)).arrival(Arrival.STOP).run(0, 1, first)
             .end_when(draining)
             .to(_Point(16.0, 10.0)).run(0, 1, second).end_when(_raising))
    with route._new_runtime_for_testing() as auto:
        owner.append(auto)
        auto.tick(START, 0.0)
        assert auto._drain_pending_schedule_commands() == [first]
        advance[0] = True
        with pytest.raises(RuntimeError, match="supplier failed"):
            auto.tick(START, 0.02)
        assert reads[0] >= 2
        assert auto._drain_pending_schedule_commands() == [second]
        assert auto._drain_pending_schedule_commands() == []
