"""empty blocking phases do not exist: a phase with no commands to await
advances inside the same tick. A hookless segment boundary therefore spends no
20 ms loop cycles commanding zero speeds, and a flow-through junction carries
straight through instead of stopping mid-carry."""

from __future__ import annotations

from tempo.alliance import Alliance
from tempo.composer import Composer
from tempo import Speed
from tempo.tempo_auto import TempoAuto
from tempo._geometry import _Point, _Pose


def _runtime(route):
    return route._new_runtime(route._freeze())


def test_hookless_route_enters_driving_on_the_first_tick(tempo_pack):
    route = (Composer.start_at(_Pose(1.5, 6.5, 0))
             .origin_alliance(Alliance.BLUE)
             .to(_Point(2.5, 4.0)))
    auto = _runtime(route)
    try:
        auto.tick(_Pose(1.5, 6.5, 0), 0.0)
        assert auto.phase is TempoAuto.Phase.DRIVING, \
            "an empty PRE_BLOCKING phase must not survive the tick"
    finally:
        auto.close()


def test_a_run_before_still_holds_the_leg_for_the_wrapper(tempo_pack):
    route = (Composer.start_at(_Pose(1.5, 6.5, 0))
             .origin_alliance(Alliance.BLUE))
    route.to(_Point(2.5, 4.0)).run_before(object())
    auto = _runtime(route)
    try:
        auto.tick(_Pose(1.5, 6.5, 0), 0.0)
        assert auto.phase is TempoAuto.Phase.PRE_BLOCKING, \
            "a phase with real commands still waits on the wrapper seam"
    finally:
        auto.close()


def test_flow_through_boundary_never_commands_a_zero_tick(tempo_pack):
    from tempo.sim import SimRun

    route = (Composer.start_at(_Pose(1.5, 6.5, 0))
             .origin_alliance(Alliance.BLUE)
             .speed(Speed.FULL).to(_Point(2.5, 4.0))
             .speed(Speed.CAREFUL).to(_Point(2.5, 1.5)))
    frames = SimRun.of(route).go().frames
    zero_frames = sum(
        1 for f in frames
        if abs(f.command.vx) + abs(f.command.vy)
        + abs(f.command.omega) == 0.0)
    assert zero_frames <= 2, \
        f"expected at most rest-start and completion zeros, saw {zero_frames}"
