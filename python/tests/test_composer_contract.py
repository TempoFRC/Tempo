"""Capability and lifecycle contract for the Python Composer authoring surface."""

import math

import pytest

from tempo import (
    Alliance,
    Arrival,
    Composer,
    CurveStyle,
    Control,
    FollowerGains,
    Region,
    ReplanMode,
    ReplanSettings,
    RobotExtension,
    Speed,
    Terrain,
    TimedTrigger,
    TrajectoryConstraints,
    Zone,
)
from tempo._geometry import _Point, _Pose, as_pose
from tempo.condition import Condition
from tempo.junction import Junction
from tempo.tempo_facade import Tempo
from tempo.arrival import Arrival


class _Pack:
    _native_pack = None

    def handle(self):
        from tempo.game_pack import GamePack
        from .conftest import _MINIMAL_PACK_TOML
        if self._native_pack is None:
            self._native_pack = GamePack.from_toml(_MINIMAL_PACK_TOML)
        return self._native_pack.handle()

    def _default_avoid_mask_value(self): return 0b11
    def _avoid_zone_mask(self, name): return {"one": 0b01, "two": 0b10}.get(name, 0)
    def _element_bounds(self, name):
        return (0.0, 0.0, 10.0, 10.0) if name == "field" else None


@pytest.fixture(autouse=True)
def fake_pack(monkeypatch):
    from .conftest import _make_test_config
    monkeypatch.setattr(Tempo, "pack", classmethod(lambda cls: _Pack()))
    # Speed levels are fractions of the configured limits, so a route needs a config.
    monkeypatch.setattr(Tempo, "_active_config", _make_test_config())


@pytest.mark.parametrize("arrival", [Arrival.through(0.7), Arrival.through(0.4),
                                    Arrival.STOP, Arrival.pause(0.5)])
def test_through_is_the_default_and_explicit_arrivals_stay_sticky(arrival):
    composer = (Composer.start_at(_Pose(0, 5, 0)).to(2, 5).to(4, 5).arrival(arrival)
                .to(6, 5).to(8, 5).arrival(Arrival.THROUGH).to(10, 5))
    auto = composer._new_runtime_for_testing()
    try:
        segments = auto._segments_view()
        assert [segment.junction_from_previous for segment in segments] == [
            None, Junction.smooth(1.0), arrival._junction, arrival._junction,
            Junction.smooth(1.0),
        ]
        assert segments[-1].constraints.end_velocity_mps == 0.0
    finally:
        auto.close()


def test_only_the_named_starter_has_a_builder():
    # The naming builder chooses the start; leg options and sticky defaults
    # belong to the Composer.
    import tempo.composer as composer_module
    assert [name for name in dir(composer_module) if name.endswith("Builder")] == ["NamedBuilder"]


def test_finalized_spec_covers_every_field_and_routine_option():
    before, during, after = object(), object(), object()
    at_progress, at_match_time = object(), object()
    fallback = object()
    until = lambda: False
    constraints = TrajectoryConstraints(2.4, 2.1, 1.8, 0.1, 0.2)
    gains = FollowerGains(3, 0, 0.1, 4, 0, 0.2)
    replanning = ReplanSettings(True, 0.4, 0.1, 0.2, False, ReplanMode.REJOIN_PATH)
    extension = RobotExtension.front(0.25)
    keep_a = Region.rectangle(0, 0, 8, 8)
    keep_b = Region.circle(4, 4, 3)
    avoid = Region.circle(9, 9, 0.5)

    # sticky route options are stated once, up front; no every_leg()/done() pair.
    composer = (
        Composer.start_at(_Pose(1, 2, 0.25)).origin_alliance(Alliance.RED)
        .reset_odometry(True).preplan_ahead(3)
        .avoid(avoid).ignore(Zone.named("one")).allow(Zone.named("two"))
        .limits(constraints)
        .control(Control.standard()).gains(gains)
        .replanning(replanning).curve(CurveStyle.STRAIGHT).extension(extension)
    )
    composer.speed(Speed.HALF).to(6, 2, math.pi) \
        .control(Control.custom(lambda ctx: ctx.suggested)).gains(FollowerGains(5, 0, .3, 6, 0, .4)) \
        .no_replanning().curve(CurveStyle.SMOOTH).extension(RobotExtension.back(.2)) \
        .rotation_target(.5, math.pi / 2) \
        .rotation_target(.5, math.pi / 4, 2) \
        .aim_target(Condition.passed("marker"), _Point(9, 2)) \
        .stay_within(keep_a).stay_within(keep_b) \
        .cross(Terrain.named("first").crossing_depth(.05)) \
        .cross(Terrain.named("second").crossing_depth(.1)) \
        .give_up_after(4).end_when(until).run_on_failure(fallback).arrive_within(.08, .09) \
        .run_before(before).run(0, 1, during).run_after(after) \
        .run(Condition.progress(.4), at_progress).run(Condition.match_time(3), at_match_time) \
        .arrival(Arrival.STOP)
    composer.to(_Point(7, 2))

    auto = composer._new_runtime_for_testing()
    assert as_pose(auto.start_pose) == _Pose(1, 2, .25)
    assert auto.alliance == Alliance.RED
    assert auto.reset_odometry and auto.preplan_ahead() == 3
    first, second = auto._segments_view()
    assert first.constraints == Speed.HALF.constraints()
    assert first.junction_from_previous is None
    assert first.follow_mode.base == Control.Base.TRAJECTORY
    assert first.follow_mode._has_hook
    assert first.follower_gains.kp_xy == 5
    assert not first.replan_settings.enabled
    assert first.curve_style == CurveStyle.SMOOTH
    assert first.extension == RobotExtension.back(.2)
    # run_on_failure reuses the deadline give_up_after already stated, so the
    # timeout and the fallback cannot carry two different numbers.
    assert (first.timeout_s, first.until, first.fail_case_timeout_s) == (4, until, 4)
    assert first.fail_case_fallback is fallback
    assert (first.translation_tolerance_m, first.rotation_tolerance_rad) == (.08, .09)
    assert first.run_before == [before] and first.run_after == [after]
    assert first.keep_in == [keep_a.as_keep_in(), keep_b.as_keep_in()]
    assert first.crossings == [("first", .1), ("second", .2)]
    assert [trigger.command for trigger in first.timed_triggers] == [
        during, at_progress, at_match_time]
    assert [trigger.mode for trigger in first.timed_triggers] == [
        TimedTrigger.TimingMode.PATH_PROGRESS,
        TimedTrigger.TimingMode.PATH_PROGRESS,
        TimedTrigger.TimingMode.AUTO_SECONDS,
    ]
    assert [(trigger.value, trigger.end_fraction) for trigger in first.timed_triggers[:2]] == [
        (0.0, 1.0), (.4, None)]
    assert [key.at_fraction for key in first.rotation.keyframes] == [.5, .5, 1.0]
    assert [key.angle_rad for key in first.rotation.keyframes[:2]] == [math.pi / 2, math.pi / 4]
    assert len(first.aims) == 1
    # the leg overrides are STICKY: they carry to the next leg.
    assert second.constraints == Speed.HALF.constraints()
    # arrival(Arrival.STOP) on the previous leg is this leg's entry junction.
    assert isinstance(second.junction_from_previous, Junction.Stop)
    assert second.follow_mode.base == Control.Base.TRAJECTORY
    assert second.follow_mode.hook is first.follow_mode.hook
    assert second.follower_gains == FollowerGains(5, 0, .3, 6, 0, .4)
    assert not second.replan_settings.enabled
    assert second.curve_style == CurveStyle.SMOOTH
    assert second.extension == RobotExtension.back(.2)
    # the one-shots do not leak.
    assert second.timeout_s is None and second.until is None
    assert second.run_before == [] and second.run_during == [] and second.run_after == []
    assert second.timed_triggers == []
    assert second.keep_in == [] and second.crossings == []
    assert second.aims == []
    assert second.rotation.start_heading_rad == pytest.approx(math.pi)


def test_five_segment_sticky_inheritance_override_and_global_reset():
    gains = FollowerGains(2, 0, 0, 3, 0, 0)
    custom = ReplanSettings(True, .5, .1, .2, False, ReplanMode.REJOIN_PATH)
    composer = Composer.start_at(_Pose(0, 0, 0))
    composer.to(_Point(1, 0))
    composer.to(_Point(2, 0)).gains(gains).replanning(ReplanSettings.defaults().disabled())
    composer.to(_Point(3, 0))
    composer.to(_Point(4, 0)).replanning(custom).gains(None)
    composer.to(_Point(5, 0)).gains(None).replanning(None)

    segments = composer._new_runtime_for_testing()._segments_view()
    assert segments[0].follower_gains is None
    assert segments[1].follower_gains == gains
    assert segments[2].follower_gains == gains
    assert segments[3].follower_gains is None
    assert segments[4].follower_gains is None
    assert segments[0].replan_settings is None
    assert not segments[1].replan_settings.enabled
    assert not segments[2].replan_settings.enabled
    assert segments[3].replan_settings == custom
    assert segments[4].replan_settings is None


def test_sticky_options_snapshot_when_the_leg_opens_and_routes_author_in_loops():
    composer = Composer.start_at(_Pose(0, 0, 0))
    composer.speed(Speed.CRAWL)
    composer.to(_Point(1, 0))
    for x in range(2, 5):
        # to(...) returns the Composer, so a route stays assignable mid-chain.
        composer = composer.to(_Point(x, 0))
        if x == 2:
            composer.speed(Speed.FULL)
    segments = composer._new_runtime_for_testing()._segments_view()
    assert segments[0].constraints == Speed.CRAWL.constraints()
    assert segments[1].constraints == Speed.CRAWL.constraints()
    assert segments[2].constraints == Speed.FULL.constraints()
    assert segments[3].constraints == Speed.FULL.constraints()
    assert len(segments) == 4


def test_compact_limits_apply_to_next_leg_and_persist_without_changing_open_leg():
    route = (Composer.start_at(_Pose(0, 0, 0))
             .limits(3.5, 4.0, 6.0).to(1, 0).to(2, 0)
             .limits(1.5, 2.0, 3.0).to(3, 0).to(4, 0)
             .limits(8.0, 9.0, 10.0))
    first = TrajectoryConstraints(3.5, 4.0, 6.0)
    second = TrajectoryConstraints(1.5, 2.0, 3.0)
    assert [leg.constraints for leg in route._new_runtime_for_testing()._segments_view()] == [
        first, first, second, second]
    with pytest.raises(RuntimeError):
        route.limits(1, 2, 3)
    with pytest.raises(RuntimeError):
        route.limits(first)


def test_full_limits_preserve_boundary_and_steering_fields_until_replaced():
    full = TrajectoryConstraints(3.5, 4, 6, 0.2, 0.4, 2.5)
    route = (Composer.start_at(_Pose(0, 0, 0)).to(1, 0)
             .limits(constraints=full).to(2, 0).to(3, 0)
             .limits(1.5, 2, 3).to(4, 0))
    assert [leg.constraints for leg in route._new_runtime_for_testing()._segments_view()] == [
        Speed.FULL.constraints(), full, full, TrajectoryConstraints(1.5, 2, 3)]


def test_invalid_limits_reject_every_field_without_changing_defaults():
    route = Composer.start_at(_Pose(0, 0, 0)).limits(3.5, 4, 6).to(1, 0)
    names = ("max_velocity_mps", "max_acceleration_mps2", "max_centripetal_mps2")
    for field, name in enumerate(names):
        for value in (0, -1, math.nan, math.inf, -math.inf):
            caps = [3.5, 4, 6]
            caps[field] = value
            with pytest.raises(ValueError, match=name):
                route.limits(*caps)
            with pytest.raises(ValueError, match=name):
                route.limits(TrajectoryConstraints(*caps))
    for field, name in enumerate(("start_velocity_mps", "end_velocity_mps", "max_steer_rate_radps")):
        for value in (-1, math.nan, math.inf, -math.inf):
            boundary = [0, 0, 0]
            boundary[field] = value
            with pytest.raises(ValueError, match=name):
                route.limits(TrajectoryConstraints(3.5, 4, 6, *boundary))
    route.to(2, 0)
    assert [leg.constraints for leg in route._new_runtime_for_testing()._segments_view()] == [
        TrajectoryConstraints(3.5, 4, 6)] * 2


def test_limits_rejects_incomplete_or_mixed_forms():
    route = Composer.start_at(_Pose(0, 0, 0))
    for args in ((3.5,), (3.5, 4), (TrajectoryConstraints(3.5, 4, 6), 4, 6)):
        with pytest.raises(TypeError):
            route.limits(*args)


def test_leg_options_before_any_target_and_invalid_values_fail():
    # sticky options are legal before the first leg (they set route state)...
    no_leg = Composer.start_at(_Pose(0, 0, 0))
    no_leg.speed(Speed.FULL)
    no_leg.arrival(Arrival.STOP)  # arrival is sticky too, legal as route state
    # ...but per-leg one-shots still need a leg to bind to, and say so.
    with pytest.raises(RuntimeError, match=r"\.to\(target\)"):
        no_leg.give_up_after(2)

    with pytest.raises(TypeError):
        Composer.start_at(_Pose(0, 0, 0)).to(_Point(1, 0)).stay_within(float("nan"))
    with pytest.raises(ValueError):
        Composer.start_at(_Pose(0, 0, 0)).to(_Point(1, 0)).arrive_within(-1, 0)
    with pytest.raises(ValueError):
        Composer.start_at(_Pose(0, 0, 0)).to(_Point(1, 0)).give_up_after(0)

    # without a deadline, run_on_failure arms on a stall alone.
    fallback = object()
    no_deadline = Composer.start_at(_Pose(0, 0, 0))
    no_deadline.to(_Point(1, 0)).run_on_failure(fallback)
    no_deadline._close_open_leg()
    assert no_deadline._segments[0].fail_case_fallback is fallback
    assert no_deadline._segments[0].fail_case_timeout_s is None


def test_whole_segment_end_replacement_is_exclusive_and_controls_chain():
    first_reactive = _Point(8, 1)
    latest_reactive = _Point(9, 2)

    static_to_reactive = Composer.start_at(_Pose(0, 0, 0))
    static_to_reactive.to(1, 0, math.pi / 2) \
        .aim_target(first_reactive)
    static_to_reactive.to(_Point(2, 0))
    static_segments = static_to_reactive._new_runtime_for_testing()._segments_view()
    assert static_segments[0].rotation.keyframes == []
    assert len(static_segments[0].aims) == 1
    assert static_segments[0].aims[0].point == _Point(8, 1)
    assert static_segments[1].rotation.start_heading_rad == pytest.approx(0.0)

    # a rotation target is a keyframe: it stacks with the whole-drive aim
    # rather than replacing it, and still sets the heading the next leg starts at.
    reactive_to_static = Composer.start_at(_Pose(0, 0, 0))
    reactive_to_static.to(_Point(1, 0)).aim_target(first_reactive) \
        .rotation_target(1.0, math.pi * .75)
    reactive_to_static.to(_Point(2, 0))
    reactive_segments = reactive_to_static._new_runtime_for_testing()._segments_view()
    assert len(reactive_segments[0].aims) == 1
    assert [key.at_fraction for key in reactive_segments[0].rotation.keyframes] == [1.0]
    assert reactive_segments[1].rotation.start_heading_rad == pytest.approx(math.pi * .75)

    reactive_to_reactive = Composer.start_at(_Pose(0, 0, 0))
    reactive_to_reactive.to(_Point(1, 0)).aim_target(first_reactive) \
        .aim_target(latest_reactive)
    replaced = reactive_to_reactive._new_runtime_for_testing()._segments_view()[0]
    assert replaced.rotation.keyframes == []
    assert len(replaced.aims) == 1
    assert replaced.aims[0].point == _Point(9, 2)


def test_reactive_end_replacement_keeps_latest_declaration_position():
    composer = Composer.start_at(_Pose(0, 0, 0))
    composer.to(_Point(1, 0)) \
        .aim_target(0.0, _Point(10, 1)) \
        .aim_target(_Point(10, 2)) \
        .aim_target(0.0, _Point(10, 3)) \
        .aim_target(_Point(10, 4)) \
        .aim_target(0.0, _Point(10, 5))

    aims = composer._new_runtime_for_testing()._segments_view()[0].aims
    assert [aim.point for aim in aims] == [
        _Point(10, 1),
        _Point(10, 3),
        _Point(10, 4),
        _Point(10, 5),
    ]


def test_target_with_aim_uses_latest_declaration_ordering():
    composer = Composer.start_at(_Pose(0, 0, 0))
    composer.to(_Point(1, 0)).aim_target(_Point(11, 1)) \
        .aim_target(0.0, _Point(11, 2)) \
        .aim_target(_Point(11, 3)) \
        .aim_target(0.0, _Point(11, 4))

    aims = composer._new_runtime_for_testing()._segments_view()[0].aims
    assert [aim.point for aim in aims] == [
        _Point(11, 2),
        _Point(11, 3),
        _Point(11, 4),
    ]


def test_invalid_second_argument_does_not_open_a_leg():
    # the arguments are validated before the leg opens, so a rejected one cannot leave a
    # half-authored leg for the next to(...) to commit.
    composer = Composer.start_at(_Pose(0, 0, 0))
    with pytest.raises(TypeError):
        composer.to(_Point(1, 0), object())

    composer.to(_Point(2, 0))
    assert len(composer._new_runtime_for_testing()._segments_view()) == 1


def test_unknown_avoid_zone_reports_error_but_still_noops(monkeypatch, capsys):
    # an unknown zone id is a no-op; the report is error-severity and names the
    # declared zone ids. Mirrors the Java test.
    class _RichPack(_Pack):
        # a ready Tempo bounds-checks route coordinates against the pack.
        def field_length_m(self):
            return 20.0

        def field_width_m(self):
            return 20.0

        def is_rotationally_symmetric(self):
            return False

        def avoid_zone_count(self):
            return 2

        def avoid_zone_id(self, index):
            return ["keepOut", "loadingLane"][index]

        @property
        def source_path(self):
            return None

    monkeypatch.setattr(Tempo, "pack", classmethod(lambda cls: _RichPack()))
    monkeypatch.setattr(Tempo, "is_ready", classmethod(lambda cls: True))

    Composer.start_at(_Pose(1, 2, 0)).ignore(Zone.named("nope"))
    err = capsys.readouterr().err
    assert '[Tempo] ignore(Zone.named("nope")) does nothing' in err
    assert "Declared avoid zones: keepOut, loadingLane." in err

    Composer.start_at(_Pose(1, 2, 0)).allow(Zone.named("one"))
    assert capsys.readouterr().err == ""
