"""the core auto sequencer drives every route, with no host-side fallback path.
these tests pin that it engages and that the host-side seams it exposes (a
custom follower hook, arrive_within) work through it."""

from __future__ import annotations

import math
import ctypes
import json
from dataclasses import replace
from pathlib import Path

import pytest

from .conftest import requires_native

from tempo.alliance import Alliance
from tempo.composer import Composer
from tempo.condition import Condition
from tempo.control_law import Control
from tempo._geometry import _Speeds, _Point, _Pose, as_speeds, out_speeds


@requires_native
@pytest.mark.parametrize("name,filtered", [("hooked", False), ("hooked", True), ("endWhen", False)])
def test_controller_and_end_when_replay_the_frozen_traces(tempo_pack, name, filtered,
                                                          monkeypatch):
    from tempo import _route_config
    from tempo._native import _lib, last_error
    from tempo.tempo_auto import TempoAuto
    from tempo.tempo_facade import Tempo
    from tempo.types import TrajectoryConstraints
    from .conftest import _setup_facade

    config = replace(Tempo.config(), obstacle_margin_m=0.0,
                     constraints=TrajectoryConstraints(5.0, 6.0, 8.1, 0.0, 0.0))
    _setup_facade(config, tempo_pack)
    expected = json.loads((Path(__file__).parents[2] / "tests/fixtures/sequencing"
                           / f"{name}.trace.json").read_text())

    def on_stock_curves(pack, config, route, alliance, planning):
        """the runtime the route's text builds with ``config.fastestCurves``
        off: the traces were recorded on the stock curves."""
        document = json.loads(route.text(config, pack))
        document["config"].update(planningMode="replay", fastestCurves=False)
        data = json.dumps(document).encode("utf-8")
        runtime = _lib.tempo_auto_new(pack.handle(), data, len(data), alliance)
        assert runtime, last_error()
        return runtime

    monkeypatch.setattr(_route_config, "new_runtime", on_stock_curves)
    route = Composer.start_at(_Pose(1.5, 6.5, 0.0)).origin_alliance(Alliance.BLUE)
    count = 0
    if name == "hooked":
        def scale(suggested):
            s = as_speeds(suggested)
            return out_speeds(_Speeds(0.85 * s.vx_mps, 0.85 * s.vy_mps, 0.85 * s.omega_rad_ps))
        control = (Control.standard().then_filter(scale) if filtered
                   else Control.custom(lambda ctx: scale(ctx.suggested)))
        route.to(_Point(2.5, 4.0)).control(control)
    else:
        route.to(_Point(2.5, 1.5)).end_when(lambda: count >= 30).to(_Point(2.5, 6.0))
    auto = route._new_runtime_for_testing()
    sim = _lib.tempo_sim_physics_new(1.5, 6.5, 0.0, 0.02, 0, 0, 0, 0, 0, 42)
    assert sim
    phases, legs = [], []
    pose, now = _Pose(1.5, 6.5, 0.0), 0.0
    step = (ctypes.c_double * 8)()
    try:
        for i, expected_time in enumerate(expected["ticks"]["t"]):
            assert not auto.is_complete(now)
            cmd = auto._tick(pose, now)
            count += 1
            phase = auto.phase
            if phase == TempoAuto.Phase.DRIVING:
                target = auto._current_segment_target()
                if target and math.hypot(pose.x_m - target.x_m, pose.y_m - target.y_m) <= 0.05:
                    auto._notify_segment_arrived_by_tolerance(now)
            if not phases or phases[-1][1] != phase.name:
                phases.append([now, phase.name])
            if not legs or legs[-1][1] != auto._current_segment:
                legs.append([now, auto._current_segment])
            assert not auto._drain_pending_schedule_commands()
            assert now == pytest.approx(expected_time, abs=1e-9, rel=0)
            for key, actual in zip(("vx", "vy", "omega"),
                                   (cmd.vx_mps, cmd.vy_mps, cmd.omega_rad_ps)):
                assert actual == pytest.approx(expected["ticks"][key][i], abs=1e-9, rel=0), (i, key)
            assert _lib.tempo_sim_physics_step(sim, cmd.vx_mps, cmd.vy_mps, cmd.omega_rad_ps, step) == 1
            pose, now = _Pose(*step[3:6]), step[6]
        assert auto.is_complete(now)
        assert now == pytest.approx(expected["durationS"], abs=1e-9, rel=0)
        assert [pose.x_m, pose.y_m, pose.heading_rad] == pytest.approx(expected["finalPose"], abs=1e-9, rel=0)
        assert phases == expected["phaseChanges"]
        assert legs == expected["legChanges"]
    finally:
        _lib.tempo_sim_physics_free(sim)
        auto.close()


def _route(tick_count_holder):
    c = Composer.start_at(_Pose(1.5, 6.5, 0)).origin_alliance(Alliance.BLUE)
    c.to(_Point(2.5, 5.0)).run(
        Condition.progress(0.5), object())
    c.to(_Point(2.5, 2.5)).end_when(lambda: tick_count_holder[0] >= 120)
    c.to(_Point(1.8, 1.5))
    return c


@requires_native
def test_every_route_runs_on_the_core_sequencer(tempo_pack):
    ticks = [0]
    auto = _route(ticks)._new_runtime_for_testing()
    try:
        auto.tick(_Pose(1.5, 6.5, 0), 0.0)
        assert auto._native_rt is not None
    finally:
        auto.close()


def _followed_omegas(auto, start, ticks):
    """the commands of a route the robot follows exactly, heading integrated from
    each command: with nothing for feedback to correct, they are the plan's own turn"""
    omegas = []
    heading = start.rotation().radians()
    for i in range(ticks + 1):
        omega = auto.tick(_Pose(start.x, start.y, heading), i * 0.02).omega
        omegas.append(omega)
        heading += omega * 0.02
    return omegas


@requires_native
def test_composer_forwards_angular_acceleration(tempo_pack):
    from dataclasses import replace
    from tempo.tempo_facade import Tempo
    from tempo.angles import deg
    from .conftest import _setup_facade

    config = Tempo.config()
    config = replace(config, replan_settings=replace(config.replan_settings, enabled=False),
                     max_angular_velocity_radps=2.0, max_angular_acceleration_radps2=0.5)
    _setup_facade(config, tempo_pack)
    start = _Pose(1.5, 6.5, 0.0)
    route = (Composer.start_at(start).origin_alliance(Alliance.NEUTRAL)
             .to(_Point(1.6, 6.5), deg(90)))
    auto = route._new_runtime_for_testing()
    try:
        omegas = _followed_omegas(auto, start, 100)
        for previous, omega in zip(omegas, omegas[1:]):
            assert abs(omega - previous) <= 0.5 * 0.02 + 1e-6
        assert omegas[-1] > 0.1
    finally:
        auto.close()


@requires_native
@pytest.mark.parametrize("robot_alpha", [0.0, 0.5])
def test_leg_angular_limits_reach_native_runtime(tempo_pack, robot_alpha):
    from dataclasses import replace
    from tempo.tempo_facade import Tempo
    from tempo.angles import deg
    from .conftest import _setup_facade

    config = Tempo.config()
    _setup_facade(replace(config, replan_settings=replace(config.replan_settings, enabled=False),
                         max_angular_velocity_radps=2.0, max_angular_acceleration_radps2=robot_alpha), tempo_pack)
    start = _Pose(1.5, 6.5, 0.0)
    route = (Composer.start_at(start).origin_alliance(Alliance.NEUTRAL)
             .limits(4, 3, 4, 0.1, 0.2).to(_Point(1.6, 6.5), deg(90)))
    auto = route._new_runtime_for_testing()
    try:
        omegas = _followed_omegas(auto, start, 100)
        for previous, omega in zip(omegas, omegas[1:]):
            assert abs(omega) <= 0.1 + 1e-6
            assert abs(omega - previous) <= 0.2 * 0.02 + 1e-6
        assert omegas[-1] > 0.01
    finally:
        auto.close()


@requires_native
@pytest.mark.parametrize("invalid_time", [False, True])
def test_invalid_inputs_slow_the_robot_without_callbacks(tempo_pack, invalid_time):
    from dataclasses import replace
    from tempo.tempo_facade import Tempo
    from tempo.angles import deg
    from .conftest import _setup_facade

    config = Tempo.config()
    config = replace(config, replan_settings=replace(config.replan_settings, enabled=False),
                     max_angular_velocity_radps=2.0, max_angular_acceleration_radps2=0.5)
    _setup_facade(config, tempo_pack)
    calls = []

    def until():
        calls.append(True)
        return False

    start = _Pose(1.5, 6.5, 0.0)
    route = (Composer.start_at(start).origin_alliance(Alliance.NEUTRAL)
             .to(_Point(1.6, 6.5), deg(90)).end_when(until))
    auto = route._new_runtime_for_testing()
    try:
        for i in range(101):
            omega = auto.tick(start, i * 0.02).omega
        assert omega > 0.1
        before = len(calls)
        pose = start if invalid_time else _Pose(math.nan, 6.5, 0.0)
        rejected = as_speeds(auto.tick(pose, math.nan if invalid_time else 2.02))
        if invalid_time:
            # no clock to slow the command over
            assert rejected == _Speeds.ZERO
        else:
            # a loop without a pose slows the turn at the angular acceleration limit
            assert omega - 0.5 * 0.02 - 1e-9 <= rejected.omega_rad_ps < omega, (omega, rejected)
        assert len(calls) == before
        assert auto.tick(start, 2.04).omega > 0.0
    finally:
        auto.close()


@requires_native
def test_hooked_control_serializes_and_hook_runs_host_side(tempo_pack):
    suggestions = []

    def halve(ctx):
        suggestions.append(ctx.suggested)
        return _Speeds(0.5 * ctx.suggested.vx, 0.5 * ctx.suggested.vy,
                       0.5 * ctx.suggested.omega)

    route = Composer.start_at(_Pose(1.5, 6.5, 0)).origin_alliance(Alliance.BLUE)
    route.to(_Point(2.5, 5.5)).control(Control.custom(halve))
    hooked = route._new_runtime_for_testing()
    try:
        moved = False
        for i in range(25):
            pose, t = _Pose(1.5, 6.5, 0), i * 0.02
            h = hooked.tick(pose, t)
            assert len(suggestions) == i + 1
            p = suggestions[-1]
            assert h.vx == pytest.approx(0.5 * p.vx, abs=1e-12)
            assert h.vy == pytest.approx(0.5 * p.vy, abs=1e-12)
            assert h.omega == pytest.approx(0.5 * p.omega, abs=1e-12)
            moved |= math.hypot(p.vx, p.vy) > 0.1
        assert hooked._native_rt is not None
        assert moved, "the probe must actually command motion"
    finally:
        hooked.close()


@requires_native
def test_arrive_within_reaches_the_simulation(tempo_pack):
    """the SimRun harness honors a segment's arrive_within override: the
    loose-tolerance run never ends later than the tight one. A leg that ends at
    rest arrives once its reference has slowed to rest, wherever the tolerance
    lets the robot stand. All three bindings pin this."""
    from tempo.sim.sim_run import SimRun

    def duration(tol_m: float) -> float:
        c = Composer.start_at(_Pose(1.5, 6.5, 0)).origin_alliance(Alliance.BLUE)
        c.to(_Point(2.5, 2.5)).arrive_within(tol_m, math.radians(10))
        return SimRun.of(c).go().duration_s

    assert duration(0.6) <= duration(0.03), "loose tolerance arrived later"


class _AlignCommand:
    """a drivetrain command stand-in for arrive_with; a simulation never runs it."""

    def initialize(self): pass
    def execute(self): pass
    def isFinished(self): return True
    def end(self, interrupted): pass
    def getRequirements(self): return set()
    def getName(self): return "align"


@requires_native
def test_an_arrive_with_leg_ends_at_the_waypoint_in_the_simulation(tempo_pack):
    """a simulated arrive_with command reaches its waypoint
    (robot-code/arrive-with.mdx): SimRun places the robot at the waypoint at rest,
    at the leg's end heading, and the next leg drives from there to the route's
    end. All three bindings pin this."""
    from tempo.sim.sim_run import SimRun

    c = Composer.start_at(_Pose(1.5, 6.5, 0)).origin_alliance(Alliance.BLUE)
    c.to(_Pose(4.0, 6.5, math.radians(30))).arrive_with(0.75, _AlignCommand())
    c.to(_Point(4.0, 3.5))
    run = SimRun.of(c).go()

    at_waypoint = [f._pose for f in run._frames
                   if math.hypot(f._pose.x_m - 4.0, f._pose.y_m - 6.5) < 0.05]
    assert at_waypoint, "the robot never stood at the arrive_with waypoint"
    assert abs(math.degrees(at_waypoint[0].heading_rad) - 30.0) < 3.0
    end = run._final_pose
    assert math.hypot(end.x_m - 4.0, end.y_m - 3.5) < 0.1, end


@requires_native
@pytest.mark.parametrize("last", [False, True])
def test_the_arrive_with_placement_is_not_tracking_error_and_time_goes_on(tempo_pack, last):
    """placing the robot at an arrive_with waypoint moves it without the
    follower: the frame of the placement measures its error from where the
    robot handed over, and the run's clock goes on from the handover, whether
    a leg follows or the route ends there. All three bindings pin this."""
    from tempo.sim.sim_run import SimRun

    c = Composer.start_at(_Pose(1.5, 6.5, 0)).origin_alliance(Alliance.BLUE)
    c.to(_Pose(4.0, 6.5, math.radians(30))).arrive_with(0.75, _AlignCommand())
    if not last:
        c.to(_Point(4.0, 3.5))
    run = SimRun.of(c).go()

    handover = next(f.time_s for f in run._fired if f.name == "align")
    times = [f.time_s for f in run._frames]
    assert all(b > a for a, b in zip(times, times[1:])), "frame times must increase"
    assert run._duration_s > handover
    # the handover sits a quarter of the 2.5 m leg (0.625 m) short of the
    # waypoint.
    assert run._max_error_m < 0.1, run._max_error_m


@requires_native
def test_a_supplier_that_stops_answering_sends_no_heading(tempo_pack):
    """a supplier returning None means "nothing this tick", which reaches the
    core as NaN. No tick may send the value a previous tick supplied."""
    import tempo._native_auto as native_auto

    answers = [0.75, None, 1.25, None, None, 0.5]
    returned = []

    def supplier():
        value = answers[len(returned)] if len(returned) < len(answers) else None
        returned.append(value)
        return value

    route = (Composer.start_at(_Pose(1.5, 6.5, 0)).origin_alliance(Alliance.BLUE)
             .to(_Point(2.5, 5.0)).aim_target(supplier))
    auto = route._new_runtime_for_testing()
    auto._ensure_native()
    runtime = auto._native_rt

    sent = []
    original = native_auto._lib_bare.tempo_auto_tick_status

    def recording(ptr, x, y, h, now, until, when_bits, aim_bits, supplied, n, *rest):
        sent.append(supplied[0])
        return original(ptr, x, y, h, now, until, when_bits, aim_bits,
                        supplied, n, *rest)

    native_auto._lib_bare.tempo_auto_tick_status = recording
    try:
        for i in range(len(answers)):
            runtime.tick(_Pose(1.5, 6.5, 0), 0.02 * i)
    finally:
        native_auto._lib_bare.tempo_auto_tick_status = original

    assert len(sent) == len(returned)
    for supplied_value, answer in zip(sent, returned):
        if answer is None:
            assert math.isnan(supplied_value)
        else:
            assert supplied_value == pytest.approx(answer)


@requires_native
def test_a_supplied_aim_writes_its_slots_by_the_type_it_returns(tempo_pack):
    """an aim_target callable may return a heading, a point or nothing: a
    heading fills [h, NaN], a point [x, y], and None or a point with a
    non-finite coordinate [NaN, NaN]."""
    import tempo._native_auto as native_auto

    class Rotation:
        def radians(self):
            return -0.25

    answers = [0.75, _Point(3.0, 4.0), None, Rotation(), _Point(math.nan, 1.0),
               _Pose(5.0, 6.0, 1.0)]
    expected = [(0.75, None), (3.0, 4.0), (None, None), (-0.25, None), (None, None),
                (5.0, 6.0)]
    returned = []

    def supplier():
        value = answers[len(returned)] if len(returned) < len(answers) else None
        returned.append(value)
        return value

    route = (Composer.start_at(_Pose(1.5, 6.5, 0)).origin_alliance(Alliance.BLUE)
             .to(_Point(2.5, 5.0)).aim_target(0.0, _Point(9.0, 9.0))
             .aim_target(supplier))
    auto = route._new_runtime_for_testing()
    auto._ensure_native()
    runtime = auto._native_rt

    sent = []
    original = native_auto._lib_bare.tempo_auto_tick_status

    def recording(ptr, x, y, h, now, until, when_bits, aim_bits, supplied, n, *rest):
        sent.append((n, supplied[0], supplied[1], supplied[2], supplied[3]))
        return original(ptr, x, y, h, now, until, when_bits, aim_bits,
                        supplied, n, *rest)

    native_auto._lib_bare.tempo_auto_tick_status = recording
    try:
        for i in range(len(answers)):
            runtime.tick(_Pose(1.5, 6.5, 0), 0.02 * i)
    finally:
        native_auto._lib_bare.tempo_auto_tick_status = original

    assert len(sent) == len(answers)
    for (n, fixed_x, fixed_y, first, second), (want_first, want_second) in zip(sent, expected):
        # two slots per aim; the fixed point's slots are never written.
        assert n == 4 and math.isnan(fixed_x) and math.isnan(fixed_y)
        for got, want in ((first, want_first), (second, want_second)):
            if want is None:
                assert math.isnan(got)
            else:
                assert got == pytest.approx(want)


class _Named:
    """a hook that gives itself a name, as a command does."""

    def __init__(self, name: str) -> None:
        self._name = name

    def getName(self) -> str:
        return self._name


@requires_native
def test_sim_run_records_which_hooks_fired_and_in_what_order(tempo_pack):
    """SimRun records the hooks a route schedules (run_before, run_during, run
    on a progress and a match_time condition, and run_after), each with the
    phase it fired in and in the order they fired, and SimAssert checks them
    by name. Mirrors Java SimRunTest and the C++ test_sim_fired.cpp."""
    from tempo.sim import SimAssert, SimRun
    from tempo.tempo_auto import TempoAuto

    route = (Composer.start_at(_Pose(1.5, 6.5, 0)).origin_alliance(Alliance.BLUE)
             .to(_Point(2.5, 2.5))
             .run_before(_Named("deploy"))
             .run(0, 1, _Named("intake"))
             .run(Condition.progress(0.75), _Named("aim"))
             .run(Condition.match_time(0.5), _Named("spinUp"))
             .run_after(_Named("shoot")))

    run = SimRun.of(route).go()
    for name in ("deploy", "intake", "aim", "spinUp", "shoot"):
        assert run.fired_any(name), name
    assert not run.fired_any("neverAuthored")
    assert math.isnan(run.first_fired_at("neverAuthored"))
    phase = {f.name: f.phase for f in run.fired}
    assert phase["deploy"] == TempoAuto.Phase.PRE_BLOCKING
    assert phase["shoot"] == TempoAuto.Phase.POST_BLOCKING
    assert all(f.segment_index == 0 for f in run.fired)

    (SimAssert.that(route)
        .fires_in_order("deploy", "intake", "aim", "shoot")
        .never_fires("neverAuthored")
        .check())
    with pytest.raises(AssertionError, match="never fired"):
        SimAssert.that(route).fires("neverAuthored").check()
    with pytest.raises(AssertionError, match="out of order"):
        SimAssert.that(route).fires_in_order("shoot", "deploy").check()
    with pytest.raises(AssertionError, match='hook "deploy" fired at'):
        SimAssert.that(route).never_fires("deploy").check()
