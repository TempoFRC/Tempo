"""a leg with no plannable route is dropped so the auto cannot hang, and the
drop is reported: ``skipped_segments()`` counts it, ``skipped_segment_indices()``
names it, the count survives ``close()``, and the leg's ``run_on_failure``
command fires even though a dropped leg never enters DRIVING.

the route authors an unreachable target (2 m outside a keep-in box the robot
cannot leave) with ``give_up_after(3.0)`` and ``run_on_failure``, then a
reachable one. It completes having driven only the second leg, so the counter
is the only signal that the first leg was dropped. The same fixture as the Java
``SkippedLegTest``.
"""

from __future__ import annotations

from tempo.alliance import Alliance
from tempo.composer import Composer
from tempo.region import Region
from tempo.tempo_auto import TempoAuto
from tempo._geometry import _Point, _Pose

TICK_S = 0.02
START = _Pose(6.00, 4.03, 0.0)


def _pump(auto, ticks):
    """the wrapper's drain loop, headless: tick, collect, advance blocking phases."""
    scheduled = []
    t = 0.0
    for _ in range(ticks):
        if auto.is_complete(t):
            break
        auto.tick(START, t)
        scheduled.extend(auto._drain_pending_schedule_commands())
        if auto.phase in (TempoAuto.Phase.PRE_BLOCKING, TempoAuto.Phase.POST_BLOCKING):
            auto._drain_pending_blocking_commands()
            auto._notify_blocking_done(t)
        t += TICK_S
    return scheduled


def doomed_route(recover):
    route = Composer.start_at(START).origin_alliance(Alliance.BLUE)
    (route.to(_Point(10.00, 4.03))
         .stay_within(Region.rectangle(5.50, 3.00, 8.00, 5.00))
         .give_up_after(3.0)
         .run_on_failure(recover))
    route.to(_Point(7.00, 4.03))
    return route


def test_an_unplannable_leg_is_reported_and_fires_its_run_on_failure(tempo_pack):
    recover = object()
    auto = doomed_route(recover)._new_runtime_for_testing()

    scheduled = _pump(auto, 25)

    assert auto.skipped_segments() == 1, "the doomed leg must be reported as skipped"
    assert auto.skipped_segment_indices() == [0], "leg 0 is the one with no route"
    assert sum(1 for c in scheduled if c is recover) == 1, \
        "run_on_failure must fire once for a leg that never got to drive"
    # the skip stays a skip: the route moves on to the reachable leg instead
    # of waiting out the 3 s deadline or hanging.
    assert auto._current_segment == 1, "the following plannable leg must still run"
    assert auto.missed_segments() == 0
    auto.close()
    # snapshotted at close: a finished run still answers.
    assert auto.skipped_segments() == 1
    assert auto.skipped_segment_indices() == [0]
    assert auto.missed_segment_indices() == []


def test_a_healthy_route_reports_no_skips(tempo_pack):
    route = Composer.start_at(START).origin_alliance(Alliance.BLUE)
    route.to(_Point(7.00, 4.03))
    auto = route._new_runtime_for_testing()

    _pump(auto, 25)

    assert auto.skipped_segments() == 0
    assert auto.skipped_segment_indices() == []
    auto.close()
