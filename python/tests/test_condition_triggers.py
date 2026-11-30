"""Condition-fired command triggers: run(Condition.entered/exited/passed/when)
fires on field events with the same semantics the rotation gate has."""

from __future__ import annotations

import math

from tempo import Alliance, Tempo
from tempo._geometry import _Point, _Pose
from tempo.composer import Composer
from tempo.condition import Condition
from tempo.game_pack import GamePack
from tempo.tempo_auto import TempoAuto
from .conftest import _make_test_config, requires_native

_PACK = """
[meta]
name = "CondTrig"
year = 2026
schemaVersion = 1
tempoVersion = "^1.0"

[field]
lengthM = 20.0
widthM = 20.0
origin = "alwaysBlue"

[[field.zones]]
id = "midZone"
type = "rectangle"
minM = [4.0, 0.0]
maxM = [6.0, 8.0]

# A real element from a bucket that is NOT a region, so a wrong-bucket id can be
# told apart from an unknown one.
[[field.obstacles]]
id = "pillar"
type = "rectangle"
minM = [12.0, 12.0]
maxM = [13.0, 13.0]

[mirroring.alliance]
strategy = "centerRotate"
fieldCenterM = [10.0, 10.0]

[mirroring.naming]
allianceSwaps = []
symmetrySwaps = []
"""


def _drive(route, start, ticks=400, tick_s=0.02):
    """Drive a route along its own expected pose so the run is deterministic, and
    return the tick index at which each fire-and-forget command was scheduled."""
    auto = route._new_runtime(route._freeze())
    fired: list[tuple[int, object]] = []
    pose = start
    t = 0.0
    try:
        for i in range(ticks):
            if auto.is_complete(t):
                break
            auto.tick(pose, t)
            for command in auto._drain_pending_schedule_commands():
                fired.append((i, command))
            if auto.phase in (TempoAuto.Phase.PRE_BLOCKING,
                              TempoAuto.Phase.POST_BLOCKING):
                auto._drain_pending_blocking_commands()
                auto._notify_blocking_done(t)
            expected = auto.expected_pose(t)
            if expected is not None:
                pose = expected
            t += tick_s
    finally:
        auto.close()
    return fired


@requires_native
def test_condition_triggers_fire_on_field_events_and_predicates():
    """entered/exited/passed/when, each fired by the core against real geometry.

    the route crosses midZone (x in [4, 6]) left to right, so it enters, passes
    the zone's projection on the leg axis, and leaves, in that order.
    """
    Tempo.reset_for_testing()
    Tempo.use_game_pack_for_testing(GamePack.from_toml(_PACK))
    Tempo.configure(_make_test_config())
    try:
        on_enter, on_exit, on_passed, on_when = object(), object(), object(), object()
        flag = [False]
        route = (Composer.start_at(_Pose(1.0, 1.0, 0.0))
                 .origin_alliance(Alliance.NEUTRAL)
                 .to(_Point(9.0, 1.0))
                 .run(Condition.entered("midZone"), on_enter)
                 .run(Condition.exited("midZone"), on_exit)
                 .run(Condition.passed("midZone"), on_passed)
                 .run(Condition.when(lambda: flag[0]), on_when))
        fired = _drive(route, _Pose(1.0, 1.0, 0.0))
        order = [command for _tick, command in fired]

        assert order.count(on_enter) == 1, "entered() must fire exactly once"
        assert order.count(on_exit) == 1, "exited() must fire exactly once"
        assert order.count(on_passed) == 1, "passed() must fire exactly once"
        assert order.index(on_enter) < order.index(on_exit), \
            "the leg enters the zone before it leaves it"
        assert on_when not in order, "a predicate that never went true must not fire"

        # the same route with the predicate held true fires it, once, on tick 0.
        flag[0] = True
        fired = _drive(route, _Pose(1.0, 1.0, 0.0))
        when_ticks = [tick for tick, command in fired if command is on_when]
        assert when_ticks == [0], f"when() must fire once, on tick 0; got {when_ticks}"
    finally:
        Tempo.reset_for_testing()


@requires_native
def test_a_trigger_naming_an_id_that_is_not_in_the_pack_is_rejected_at_authoring():
    """the Python mirror of the Java authoring refusal.

    an id naming no element in the loaded pack is refused where it is authored:
    the runtime's lookup reports "not there yet" and "no such element" as the
    same False, so such a trigger would sit silent for the whole match. A real
    id still authors, and a robot-side predicate names no element at all.
    """
    import pytest

    Tempo.reset_for_testing()
    Tempo.use_game_pack_for_testing(GamePack.from_toml(_PACK))
    Tempo.configure(_make_test_config())
    try:
        def route():
            return Composer.start_at(_Pose(1, 1, 0)).origin_alliance(
                Alliance.NEUTRAL).to(_Point(7, 1))

        with pytest.raises(RuntimeError, match="centerLine"):
            route().run(Condition.passed("centerLine"), object())
        with pytest.raises(RuntimeError, match="can never fire"):
            route().run(Condition.entered("nope"), object())
        with pytest.raises(RuntimeError, match="can never fire"):
            route().run(Condition.exited("nope"), object())

        # a real id still authors, and a robot-side predicate names nothing at all.
        route().run(Condition.entered("midZone"), object())
        route().run(Condition.passed("midZone"), object())
        route().run(Condition.when(lambda: True), object())
    finally:
        Tempo.reset_for_testing()


@requires_native
def test_a_wrong_bucket_zone_trigger_is_rejected_and_names_the_bucket():
    """entered/exited/inside only ever see ``[[regions]]``, so a real
    ``[[obstacles]]`` id would author cleanly and never fire. Same policy as
    ``cross()``: refuse it, and name the bucket the id was found in."""
    import pytest

    from tempo.game_pack import ElementKind

    Tempo.reset_for_testing()
    Tempo.use_game_pack_for_testing(GamePack.from_toml(_PACK))
    Tempo.configure(_make_test_config())
    try:
        def route():
            return Composer.start_at(_Pose(1, 1, 0)).origin_alliance(
                Alliance.NEUTRAL).to(_Point(7, 1))

        with pytest.raises(RuntimeError, match=r"\[\[obstacles\]\] entry"):
            route().run(Condition.entered("pillar"), object())
        with pytest.raises(RuntimeError, match=r"\[\[obstacles\]\] entry"):
            route().run(Condition.inside("pillar"), object())

        # a real region authors on all three leaves; passed() takes any bucket.
        route().run(Condition.entered("midZone"), object())
        route().run(Condition.inside("midZone"), object())
        route().run(Condition.passed("pillar"), object())

        pack = Tempo.pack()
        assert pack.element_kind("pillar") is ElementKind.OBSTACLE
        assert pack.element_kind("midZone") is ElementKind.REGION
        assert pack.element_kind("centerLine") is None
        assert pack.has_element("midZone")
        assert not pack.has_element("centerLine")
    finally:
        Tempo.reset_for_testing()


@requires_native
def test_an_avoid_zone_is_named_as_the_pack_declares_it():
    """the public format has no avoid-zone table: an avoid zone is a
    ``[[regions]]`` entry with ``effect = "avoid"``, and the refusal says so."""
    import pytest

    Tempo.reset_for_testing()
    Tempo.use_game_pack_for_testing(GamePack.from_toml(
        '[meta]\nname = "Avoid"\nyear = 2026\nversion = 1\n'
        '[field]\nlengthM = 20.0\nwidthM = 20.0\norigin = "alwaysBlue"\nsymmetry = "none"\n'
        '[[regions]]\nid = "keepOut"\nshape = "rectangle"\nminM = [14.0, 14.0]\n'
        'maxM = [15.0, 15.0]\nalliance = "neutral"\neffect = "avoid"\n'))
    Tempo.configure(_make_test_config())
    try:
        with pytest.raises(RuntimeError) as refused:
            Composer.start_at(_Pose(1, 1, 0)).origin_alliance(Alliance.NEUTRAL).to(
                _Point(7, 1)).run(Condition.inside("keepOut"), object())
        assert 'as a [[regions]] entry with effect = "avoid",' in str(refused.value)
        assert "avoidZones" not in str(refused.value)
    finally:
        Tempo.reset_for_testing()


@requires_native
def test_entered_is_a_crossing_and_inside_is_a_state():
    """entered() is a crossing and inside() is a state.

    A leg that begins inside the zone crosses no boundary, so entered() stays
    silent: the crossing latch is seeded from the leg's start pose rather than
    from "outside". inside() is true on tick 0 for the same leg, and leaving
    the zone mid-leg still fires exited().
    """
    Tempo.reset_for_testing()
    Tempo.use_game_pack_for_testing(GamePack.from_toml(_PACK))
    Tempo.configure(_make_test_config())
    try:
        started_inside = _Pose(5.0, 1.0, 0.0)

        def route(condition, command, target_x):
            return (Composer.start_at(started_inside)
                    .origin_alliance(Alliance.NEUTRAL)
                    .to(_Point(target_x, 1.0))
                    .run(condition, command))

        # a leg that stays inside the zone crosses nothing, so entered() is silent.
        on_enter = object()
        fired = _drive(route(Condition.entered("midZone"), on_enter, 5.5), started_inside)
        assert [c for _t, c in fired] == [], (
            "entered() is a crossing: a leg that begins inside the zone entered nothing")

        # inside() is the state test, and it is true on the first tick.
        on_inside = object()
        fired = _drive(route(Condition.inside("midZone"), on_inside, 5.5), started_inside)
        assert [t for t, c in fired if c is on_inside] == [0], (
            "inside() is a state test: true on the first tick, fired once")

        # leaving still fires exited, from a leg that started inside, and mid-leg.
        on_exit = object()
        fired = _drive(route(Condition.exited("midZone"), on_exit, 9.0), started_inside)
        exit_ticks = [t for t, c in fired if c is on_exit]
        assert len(exit_ticks) == 1, f"exited() must fire once, got {exit_ticks}"
        assert exit_ticks[0] > 0, f"the crossing is mid-leg, not tick 0: {exit_ticks}"
    finally:
        Tempo.reset_for_testing()




_SYMMETRIC_PACK = """
[meta]
name = "CondCopies"
year = 2026
version = 1

[field]
lengthM = 16.0
widthM = 8.0
origin = "alwaysBlue"
symmetry = "rotational"
fieldCenterM = [8.0, 4.0]

[[regions]]
id = "zone"
shape = "rectangle"
minM = [1.0, 3.0]
maxM = [3.0, 5.0]
"""


@requires_native
def test_every_form_of_inside_holds_in_both_copies_of_a_region():
    """a blue region on a symmetric pack has a derived red copy under the same
    id. A plain inside, one under and, or and not, and the state run_while
    holds on all start on the first tick in either copy."""
    Tempo.reset_for_testing()
    Tempo.use_game_pack_for_testing(GamePack.from_toml(_SYMMETRIC_PACK))
    Tempo.configure(_make_test_config())
    try:
        inside = Condition.inside("zone")
        forms = {
            "plain": lambda route, command: route.run(inside, command),
            "and": lambda route, command: route.run(
                inside.and_(Condition.match_time(0.0)), command),
            "or": lambda route, command: route.run(
                inside.or_(Condition.when(lambda: False)), command),
            "not not": lambda route, command: route.run(inside.not_().not_(), command),
            "while": lambda route, command: route.run_while(inside, command),
        }
        for copy, x, toward in (("authored", 2.0, 0.5), ("derived", 14.0, -0.5)):
            start = _Pose(x, 4.0, 0.0)
            assert Tempo.pack().point_in_zone(_Point(x, 4.0), "zone"), copy
            for name, attach in forms.items():
                command = object()
                route = attach(Composer.start_at(start).origin_alliance(Alliance.NEUTRAL)
                               .to(_Point(x + toward, 4.0)), command)
                fired = _drive(route, start)
                assert [t for t, c in fired if c is command] == [0], (
                    f"{name} in the {copy} copy fired {fired}")
            # the robot never leaves the copy it starts in
            command = object()
            route = (Composer.start_at(start).origin_alliance(Alliance.NEUTRAL)
                     .to(_Point(x + toward, 4.0)).run(inside.not_(), command))
            assert _drive(route, start) == [], f"not in the {copy} copy"
    finally:
        Tempo.reset_for_testing()


@requires_native
def test_remaining_fires_once_a_meter_from_the_target():
    """remaining(1.0) fires on the first tick the robot is within a meter of the
    leg's target, and only once. Mirrors Java TriggerArmingTest."""
    Tempo.reset_for_testing()
    Tempo.use_game_pack_for_testing(GamePack.from_toml(_PACK))
    Tempo.configure(_make_test_config())
    try:
        near = object()
        start = _Pose(1.0, 10.0, 0.0)
        target = _Point(9.0, 10.0)
        route = (Composer.start_at(start)
                 .origin_alliance(Alliance.NEUTRAL)
                 .to(target)
                 .run(Condition.remaining(1.0), near))
        auto = route._new_runtime(route._freeze())
        fired_at_m = []
        pose = start
        t = 0.0
        try:
            while t <= 12.0 and not auto.is_complete(t):
                auto.tick(pose, t)
                for command in auto._drain_pending_schedule_commands():
                    if command is near:
                        fired_at_m.append(math.hypot(target.x - pose.x,
                                                     target.y - pose.y))
                if auto.phase in (TempoAuto.Phase.PRE_BLOCKING,
                                  TempoAuto.Phase.POST_BLOCKING):
                    auto._drain_pending_blocking_commands()
                    auto._notify_blocking_done(t)
                expected = auto.expected_pose(t)
                if expected is not None:
                    pose = expected
                t += 0.02
        finally:
            auto.close()
        assert len(fired_at_m) == 1, fired_at_m
        assert 0.8 < fired_at_m[0] <= 1.0, fired_at_m
    finally:
        Tempo.reset_for_testing()
