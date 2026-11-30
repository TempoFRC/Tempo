"""``run(Condition.passed(id))`` on a leg whose element lies at or past the
leg's end fires when the leg arrives, and the core names the trigger once when
the route's runtime is built.

The scene is shared with the Java ``PassedOnArrivalTest`` and the C++ suite,
which pin the same console line: the leg from (1.5, 6.5) to (2.5, 5.0) heads
toward the blue hub, whose center projects to 2.10 along it.
"""

from __future__ import annotations

import ctypes
import math

import pytest

from tempo.alliance import Alliance
from tempo.composer import Composer
from tempo.condition import Condition
from tempo.tempo_facade import Tempo
from tempo._geometry import _Pose

START = _Pose(1.5, 6.5, 0.0)
LINE = ("[Tempo] passed(hubBlue) on the way to waypoint 1 fires on arrival: hubBlue"
        " projects to 2.10 of the way there, which ends at 1.00")
TICK_S = 0.02


def route(at_hub, next_leg) -> Composer:
    return (Composer.start_at(START)
            .origin_alliance(Alliance.BLUE)
            .to(2.5, 5.0).run(Condition.passed("hubBlue"), at_hub)
            .to(2.5, 2.5).run(0, 1, next_leg))


@pytest.mark.parametrize("alliance", [Alliance.BLUE, Alliance.RED])
def test_building_the_runtime_prints_the_core_line_once(tempo_pack, capsys, alliance):
    Tempo._alliance_source_for_testing(lambda: alliance)
    auto = route(object(), object())._new_runtime_for_testing()
    auto.tick(auto._runtime_start_pose(), 0.0)

    console = capsys.readouterr().err
    assert console.splitlines().count(LINE) == 1, console
    auto.close()


def test_an_element_along_the_leg_prints_nothing(tempo_pack, capsys):
    start = _Pose(2.0, 7.5, 0.0)
    auto = (Composer.start_at(start)
            .origin_alliance(Alliance.BLUE)
            .to(12.0, 7.5).run(Condition.passed("hubBlue"), object())
            ._new_runtime_for_testing())
    auto.tick(start, 0.0)

    assert "[Tempo] passed(" not in capsys.readouterr().err
    auto.close()


def test_the_trigger_fires_once_as_the_leg_arrives(tempo_pack):
    from tempo._native import _lib

    at_hub, next_leg = object(), object()
    auto = route(at_hub, next_leg)._new_runtime_for_testing()
    tolerance_m = Tempo.config().default_translation_tolerance_m
    start = auto._runtime_start_pose()
    sim = _lib.tempo_sim_physics_new(
        start.x, start.y, start.rotation().radians(), TICK_S, 0.0, 0.0, 0.0, 0.0, 0.0, 42)
    step = (ctypes.c_double * 8)()
    fired = []
    reported = start
    t = 0.0
    try:
        while t <= 20.0 and not auto.is_complete(t):
            cmd = auto.tick(reported, t)
            phase = auto.phase
            if phase in (auto.Phase.PRE_BLOCKING, auto.Phase.POST_BLOCKING):
                auto._drain_pending_blocking_commands()
                auto._notify_blocking_done(t)
            elif phase == auto.Phase.DRIVING:
                target = auto._current_segment_target()
                if math.hypot(reported.x - target.x,
                              reported.y - target.y) <= tolerance_m:
                    auto._notify_segment_arrived_by_tolerance(t)
            fired += [(t, command) for command in auto._drain_pending_schedule_commands()]
            _lib.tempo_sim_physics_step(sim, cmd.vx, cmd.vy, cmd.omega, step)
            reported = _Pose(step[3], step[4], step[5])
            t = step[6]
    finally:
        _lib.tempo_sim_physics_free(sim)
        auto.close()

    hub = [at for at, command in fired if command is at_hub]
    after = [at for at, command in fired if command is next_leg]
    assert len(hub) == 1 and len(after) == 1, fired
    # the two legs flow through waypoint 1 on one plan: passing it is leg 0's
    # arrival, which fires the hub trigger before leg 1's window starts, on the
    # same tick.
    assert hub[0] == pytest.approx(after[0], abs=1e-9)
    order = [command for _, command in fired]
    assert order.index(at_hub) < order.index(next_leg), fired
