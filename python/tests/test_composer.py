"""focused unit tests for the Composer authoring contract."""

import math

import pytest

from tempo.alliance import Alliance
from tempo.composer import Composer, TimedTrigger
from tempo.junction import Junction
from tempo.condition import Condition
from tempo.speed import Speed
from tempo.types import ReplanMode, ReplanSettings
from tempo._geometry import _Point, _Pose
from tempo.arrival import Arrival

from .conftest import _resolved_segments


@pytest.fixture(autouse=True)
def _configured():
    """Speed.FULL is a fraction of the configured limits, so a route needs a
    config even when it never touches the pack."""
    import tempo.tempo_facade as facade
    from .conftest import _make_test_config
    previous = facade.Tempo._active_config
    facade.Tempo._active_config = _make_test_config()
    yield
    facade.Tempo._active_config = previous


def _composer() -> Composer:
    composer = Composer.start_at(_Pose(0.0, 0.0, 0.5))
    composer._origin_alliance = Alliance.NEUTRAL
    composer._runtime_alliance_supplier = None
    return composer


def test_rotation_chain_and_pose_target():
    composer = _composer()
    composer.to(_Point(5, 0)).rotation_target(1.0, 1.5)
    composer.to(_Pose(10, 0, 1.2))
    composer.to(_Point(15, 0))
    composer._close_open_leg()
    assert composer._segments[0].rotation.start_heading_rad == pytest.approx(0.5)
    assert composer._segments[1].rotation.start_heading_rad == pytest.approx(1.5)
    assert composer._segments[1].rotation.keyframes[-1].angle_rad == pytest.approx(1.2)
    assert composer._segments[2].rotation.start_heading_rad == pytest.approx(1.2)


def test_angular_limits_stick_and_clear_with_linear_limits():
    from tempo.types import TrajectoryConstraints
    from tempo.config import LimitsConfigs

    composer = (_composer().limits(4, 3, 2, 1.2, 2.4).to(_Point(1, 1))
                .to(_Point(2, 1)).limits(4, 3, 2).to(_Point(3, 1)))
    composer._close_open_leg()
    assert [s.constraints.max_angular_acceleration_rad_s2 for s in composer._segments] == [2.4, 2.4, 0]
    limits = TrajectoryConstraints(4, 3, 2, 0, 0, 0, 1.2, 2.4)
    for speed in (Speed.FULL, Speed.CAREFUL):
        assert speed.of(limits).max_angular_velocity_rad_s == 1.2
        assert speed.of(limits).max_angular_acceleration_rad_s2 == 2.4
    assert Speed.HALF.of(limits).max_angular_velocity_rad_s == pytest.approx(0.6)
    assert Speed.HALF.of(limits).max_angular_acceleration_rad_s2 == pytest.approx(1.2)
    assert Speed.CRAWL.of(limits).max_angular_velocity_rad_s == pytest.approx(0.3)
    assert Speed.CRAWL.of(limits).max_angular_acceleration_rad_s2 == pytest.approx(0.6)
    resolved = LimitsConfigs.of(limits).max_angular_acceleration(0.7)._resolve_against(None)
    assert resolved.max_angular_velocity_rad_s == 1.2
    assert resolved.max_angular_acceleration_rad_s2 == 0.7
    for invalid in [-1, math.nan, math.inf]:
        with pytest.raises(ValueError):
            _composer().limits(4, 3, 2, invalid, 1)
        with pytest.raises(ValueError):
            _composer().limits(4, 3, 2, 1, invalid)


def test_angular_limits_reject_empty_nonnumeric_values():
    for invalid in ["", [], {}]:
        with pytest.raises(TypeError):
            _composer().limits(4, 3, 2, invalid, 1)
        with pytest.raises(TypeError):
            _composer().limits(4, 3, 2, 1, invalid)


def test_rotation_target_duck_types_wpilib_values():
    class Rotation:
        def __init__(self, radians): self._radians = radians
        def radians(self): return self._radians

    class Pose:
        def getX(self): return 4.0
        def getY(self): return 2.0
        def getRotation(self): return Rotation(0.75)

    composer = _composer()
    composer.to(_Point(3, 0)).rotation_target(0.5, Rotation(0.75))
    composer.to(Pose())
    composer._close_open_leg()
    assert composer._segments[0].rotation.keyframes[0].angle_rad == pytest.approx(0.75)
    assert composer._segments[1].target == _Point(4.0, 2.0)


def test_numeric_to_overloads_mirror_java():
    composer = _composer()
    composer.to(4.6, 4.0)
    composer.to(2.0, 1.0, 1.2)
    composer.to(_Point(5, 0)).aim_target(_Point(8, 4))
    composer.to(2.0, 1.0, _Rotation(0.4))
    composer._close_open_leg()
    assert composer._segments[0].target == _Point(4.6, 4.0)
    assert composer._segments[0].aims == []
    assert composer._segments[1].target == _Point(2.0, 1.0)
    assert composer._segments[1].rotation.keyframes[-1].angle_rad == pytest.approx(1.2)
    assert composer._segments[2].aims[0].at_fraction == pytest.approx(0.0)
    assert composer._segments[3].rotation.keyframes[-1].angle_rad == pytest.approx(0.4)
    with pytest.raises(TypeError):
        _composer().to(4.6)
    with pytest.raises(TypeError):
        _composer().to(_Point(1, 0), None, 1.2)
    with pytest.raises(TypeError, match="aim_target"):
        _composer().to(_Point(1, 0), _Point(8, 4))
    with pytest.raises(TypeError):
        _composer().to(1.0, 0.0, lambda: 0.5)


def test_reactive_end_is_active_from_segment_start():
    composer = _composer()
    composer.to(_Point(5, 0)).aim_target(_Point(8, 4))
    composer._close_open_leg()
    aim = composer._segments[0].aims[0]
    assert aim.at_fraction == pytest.approx(0.0)
    assert composer._segments[0].rotation.keyframes == []


def test_defaults_are_sticky_and_motion_override_is_one_segment():
    custom = ReplanSettings(True, 0.5, 0.1, 0.25, False, ReplanMode.REJOIN_PATH)
    composer = _composer()
    composer.to(_Point(1, 0))
    composer.speed(Speed.HALF).arrival(Arrival.STOP).no_replanning()
    composer.to(_Point(2, 0))
    composer.to(_Point(3, 0)).replanning(custom)
    composer.to(_Point(4, 0)).replanning(None)
    composer._close_open_leg()
    segments = composer._segments
    assert segments[0].junction_from_previous is None
    assert segments[1].junction_from_previous == Junction.STOP
    assert not segments[1].replan_settings.enabled
    assert segments[2].replan_settings == custom
    assert segments[3].replan_settings is None


def test_commands_completion_order_and_reset():
    
    composer = _composer()
    composer.to(_Point(5, 0)).give_up_after(3) \
        .run_before("one").run_before("two") \
        .run(Condition.progress(0.5), "spatial") \
        .run(Condition.match_time(1.0), "auto")
    composer.to(_Point(10, 0))
    composer._close_open_leg()
    first, second = composer._segments
    assert first.run_before == ["one", "two"]
    assert [trigger.mode for trigger in first.timed_triggers] == [
        TimedTrigger.TimingMode.PATH_PROGRESS,
        TimedTrigger.TimingMode.AUTO_SECONDS,
    ]
    assert first.timeout_s == 3
    assert second.run_before == [] and second.timeout_s is None


def test_lifecycle_and_validation_fail_eagerly():
    # sticky options are legal before the first leg (route state)...
    _composer().speed(Speed.FULL)
    # ...but per-leg one-shots still need a leg to bind to.
    with pytest.raises(RuntimeError, match=r"\.to\(target\)"):
        _composer().give_up_after(1.0)

    with pytest.raises(ValueError):
        Composer().to(_Point(1, 0)).give_up_after(float("nan"))
    with pytest.raises(ValueError):
        Composer().to(_Point(1, 0)).rotation_target(1.1, 0.0)


def test_build_requires_start_and_completed_segment(monkeypatch):
    with pytest.raises(ValueError, match="start_at"):
        Composer().to(_Point(1, 0))._new_runtime_for_testing()
    with pytest.raises(ValueError, match="completed segment"):
        Composer.start_at(_Pose(0, 0, 0))._new_runtime_for_testing()


def test_condition_gated_aim_is_reactive_not_baked():
    composer = _composer()
    composer.to(_Point(5, 0)).aim_target(
        Condition.passed("event"), _Point(8, 4))
    composer._close_open_leg()
    spec = composer._segments[0]
    assert spec.rotation.keyframes == []
    assert len(spec.aims) == 1
    assert spec.aims[0].condition is not None


def test_conditions_that_cannot_arm_a_route_rotation_are_rejected():
    composer = _composer().to(_Point(5, 0))
    with pytest.raises(ValueError, match="cannot start an aim"):
        composer.aim_target(Condition.progress(0.5), _Point(8, 4))
    with pytest.raises(ValueError, match="cannot start an aim"):
        composer.aim_target(Condition.match_time(3.0), _Point(8, 4))
    with pytest.raises(ValueError, match="cannot start an aim"):
        composer.aim_target(Condition.remaining(1.0), _Point(8, 4))


def test_run_rejects_a_condition_that_only_arms_a_rotation():
    composer = _composer().to(_Point(5, 0))
    with pytest.raises(ValueError, match="ALWAYS cannot fire a command mid-leg"):
        composer.run(Condition.always(), object())
    with pytest.raises(TypeError, match="a fraction of the path distance or a Condition"):
        composer.run("half", object())


def test_a_plain_leg_holds_and_facing_travel_couples_to_the_path():
    composer = _composer()
    composer.to(_Point(5, 0))
    composer._close_open_leg()
    spec = composer._segments[0]
    assert spec.rotation.keyframes == []
    assert spec.aims == []
    assert spec.rotation.face_travel is False

    travel = _composer()
    travel.to(_Point(5, 0)).facing_travel()
    travel._close_open_leg()
    assert travel._segments[0].rotation.face_travel is True


def test_a_turn_rate_caps_the_end_keyframe_turn_rate():
    composer = _composer()
    composer.to(_Point(5, 0)).rotation_target(1.0, 1.5, 2.0)
    composer._close_open_leg()
    keyframe = composer._segments[0].rotation.keyframes[-1]
    assert keyframe.max_turn_rate_rad_s == pytest.approx(2.0)


# options bind to the leg they follow (mirrors Java LegOrderTest)


def test_arrival_stop_stops_at_the_leg_it_follows():
    # "stop at A" is recorded on the wire as "B was entered through a stop",
    # because that is the segment whose entry speed it constrains. The authoring
    # surface must not leak that inversion.
    from tempo.junction import Junction

    composer = _composer()
    composer.to(_Point(3, 0)).arrival(Arrival.STOP).to(_Point(5, 0))
    composer._close_open_leg()
    segments = composer._segments

    assert segments[0].junction_from_previous is None
    assert segments[1].junction_from_previous == Junction.STOP


def test_an_exit_junction_on_the_last_leg_affects_nothing():
    composer = _composer()
    composer.to(_Point(3, 0)).to(_Point(5, 0)).arrival(Arrival.STOP)
    composer._close_open_leg()
    segments = composer._segments
    assert len(segments) == 2
    assert segments[0].junction_from_previous is None


def test_hooks_and_completion_bind_to_the_leg_they_follow():
    before, during, arrive, fallback = (object() for _ in range(4))
    trigger = lambda: True

    composer = _composer()
    composer.to(_Point(3, 0)) \
        .run_before(before).run(0, 1, during).run_after(arrive) \
        .give_up_after(2.5).run_on_failure(fallback).end_when(trigger) \
        .arrive_within(0.0254, 0.035) \
        .to(_Point(5, 0))
    composer._close_open_leg()
    segments = composer._segments

    assert segments[0].run_before == [before]
    assert [trigger.command for trigger in segments[0].timed_triggers] == [during]
    assert segments[0].run_after == [arrive]
    assert segments[0].fail_case_timeout_s == pytest.approx(2.5)
    assert segments[0].fail_case_fallback is fallback
    assert segments[0].until is trigger

    assert segments[1].run_before == []
    assert segments[1].timed_triggers == []
    assert segments[1].fail_case_fallback is None
    assert segments[1].until is None


def test_an_option_before_any_leg_says_what_to_do():
    # arrival is sticky, legal as route state before the first leg.
    _composer().arrival(Arrival.STOP)
    with pytest.raises(RuntimeError, match=r"\.to\(target\) first"):
        _composer().run(0, 1, object())


def test_on_failure_without_a_deadline_arms_on_a_stall_alone():
    fallback = object()
    composer = _composer()
    composer.to(_Point(3, 0)).run_on_failure(fallback)
    composer._close_open_leg()
    spec = composer._segments[0]
    assert spec.fail_case_fallback is fallback
    assert spec.fail_case_timeout_s is None, "only a stall can fire it"


# two typed whens, Speed as a fraction, one Region


def test_progress_and_match_time_land_on_the_modes_they_name():
    
    at_progress, at_clock = object(), object()
    composer = _composer()
    composer.to(_Point(3, 0)) \
        .run(Condition.progress(0.75), at_progress) \
        .run(Condition.match_time(5.0), at_clock)
    composer._close_open_leg()
    triggers = composer._segments[0].timed_triggers

    assert triggers[0].command is at_progress
    assert triggers[0].mode is TimedTrigger.TimingMode.PATH_PROGRESS
    assert triggers[0].value == pytest.approx(0.75)
    assert triggers[1].command is at_clock
    assert triggers[1].mode is TimedTrigger.TimingMode.AUTO_SECONDS


def test_remaining_is_a_leg_trigger_carrying_its_distance():
    from tempo.condition import Kind

    near = object()
    composer = _composer()
    composer.to(_Point(4, 0)).run(Condition.remaining(1.25), near)
    composer._close_open_leg()
    trigger = composer._segments[0].timed_triggers[0]
    assert trigger.command is near
    assert trigger.mode is TimedTrigger.TimingMode.CONDITION
    assert trigger.value == pytest.approx(1.25)
    assert trigger.condition.kind is Kind.REMAINING

    for bad in (0.0, -1.0, float("nan"), float("inf")):
        with pytest.raises(ValueError):
            Condition.remaining(bad)
    with pytest.raises(ValueError):
        _composer().to(_Point(4, 0)).aim_target(Condition.remaining(1.0), _Point(8, 4))




def test_speed_scales_with_the_ceiling_rather_than_hardcoding_numbers():
    from tempo.speed import Speed
    from tempo.types import TrajectoryConstraints

    # a tank robot's ceiling: FULL resolves to the configured 4 m/s, and
    # HALF keeps its fixed ratio to FULL.
    tank = TrajectoryConstraints(4.0, 3.0, 5.0, 0.0, 0.0)
    assert Speed.FULL.of(tank).max_velocity_mps == pytest.approx(4.0)
    assert Speed.HALF.of(tank).max_velocity_mps == pytest.approx(2.0)
    assert Speed.HALF.of(tank).max_acceleration_mps2 == pytest.approx(1.5)
    assert Speed.CRAWL.of(tank).max_centripetal_mps2 == pytest.approx(1.25)
    # Entry/exit velocity comes from the junction, so a Speed preset leaves it at 0.
    assert Speed.CRAWL.of(tank).start_velocity_mps == pytest.approx(0.0)


def test_speed_levels_run_full_careful_half_crawl():
    from tempo.speed import Speed

    assert [level.name for level in Speed] == ["FULL", "CAREFUL", "HALF", "CRAWL"]


def test_one_region_shape_serves_both_stay_within_and_avoid():
    from tempo.avoid_zone import AvoidZone
    from tempo.keep_in import KeepIn
    from tempo.region import Region

    circle = Region.circle(_Point(5, 5), 0.6096)
    assert isinstance(circle.as_keep_in(), KeepIn.Circle)
    assert isinstance(circle.as_avoid_zone(), AvoidZone.Circle)

    square = Region.square(4, 4, 2)
    assert square.as_keep_in() == KeepIn.rectangle(3, 3, 5, 5)
    assert square.as_avoid_zone() == AvoidZone.square(4, 4, 2)


def test_region_rejects_shapes_with_no_area():
    from tempo.region import Region

    with pytest.raises(ValueError):
        Region.rectangle(5, 5, 5, 6)
    with pytest.raises(ValueError):
        Region.circle(0, 0, 0)
    with pytest.raises(ValueError):
        Region.square(0, 0, -1)


def _bias_fixture() -> dict:
    import json
    from pathlib import Path

    return json.loads((Path(__file__).resolve().parents[2]
                       / "tests/fixtures/api/bias.json").read_text())


def _fixture_float(value) -> float:
    # the fixture spells the non-finite values as "NaN", "Infinity" and "-Infinity".
    return float(value)


class _Rotation:
    """the part of a WPILib Rotation2d the binding reads."""

    def __init__(self, rad: float) -> None:
        self._rad = rad

    def radians(self) -> float:
        return self._rad


class _Translation:
    def __init__(self, x: float, y: float) -> None:
        self._x, self._y = x, y

    def X(self) -> float:
        return self._x

    def Y(self) -> float:
        return self._y


def _encoded_segments(route: Composer) -> list:
    """the route's legs as the core resolves them under the active config
    (``tempo_route_json_v1``)."""
    return _resolved_segments(route)


def _assert_bias(expected, encoded: dict) -> None:
    assert "bias" in encoded, encoded
    assert len(encoded["bias"]) == 2
    assert encoded["bias"][0] == pytest.approx(expected[0], abs=1e-12)
    assert encoded["bias"][1] == pytest.approx(expected[1], abs=1e-12)


def test_bias_serializes_its_vector_in_every_unit_form():
    from tempo import Angles, Bias, Distances

    for case in _bias_fixture()["cases"]:
        direction, reach = case["directionRad"], case["reachM"]
        forms = [
            Bias.toward(direction, reach),
            Bias.toward(_Rotation(direction), reach),
            Bias.toward(Angles.deg(math.degrees(direction)), reach),
            Bias.toward(direction, Distances.meters(reach)),
        ]
        for bias in forms:
            _assert_bias(case["bias"], _encoded_segments(_composer().to(5, 3, bias))[0])
            _assert_bias(case["bias"], _encoded_segments(
                _composer().to(_Translation(5, 3), bias))[0])
            _assert_bias(case["bias"], _encoded_segments(
                _composer().to(_Pose(5, 3, 0.5), bias))[0])
            _assert_bias(case["bias"], _encoded_segments(
                _composer().to(_Point(5, 3), bias))[0])
        assert Bias.toward(direction, Distances.meters(reach)) == Bias.toward(direction, reach)
        assert Bias.toward(direction, Distances.inches(reach / 0.0254)).reach_m == pytest.approx(
            reach, abs=1e-12)


_START_BIAS_PACK = """
[meta]
name = "StartBias"
year = 2026
schemaVersion = 1
tempoVersion = "^1.0"
[field]
lengthM = 20.0
widthM = 20.0
origin = "alwaysBlue"
[mirroring.alliance]
strategy = "centerRotate"
fieldCenterM = [10.0, 10.0]
[mirroring.naming]
allianceSwaps = []
symmetrySwaps = []
"""


@pytest.fixture
def _ready():
    """a configured Tempo with a pack, so a route serializes."""
    from tempo import Tempo
    from tempo.game_pack import GamePack
    from .conftest import _make_test_config

    Tempo.use_game_pack_for_testing(GamePack.from_toml(_START_BIAS_PACK))
    Tempo.configure(_make_test_config())
    try:
        yield
    finally:
        Tempo.reset_for_testing()


def _route_object(route: Composer) -> dict:
    import json

    return json.loads(route._new_runtime_for_testing()._serialized_route())


def _assert_start_bias(expected, route: dict) -> None:
    assert "startBias" in route, route
    assert len(route["startBias"]) == 2
    assert route["startBias"][0] == pytest.approx(expected[0], abs=1e-12)
    assert route["startBias"][1] == pytest.approx(expected[1], abs=1e-12)


def test_start_bias_serializes_its_vector_in_every_form(_ready):
    from tempo import Angles, Bias, Distances

    named = 0
    for case in _bias_fixture()["cases"]:
        direction, reach = case["directionRad"], case["reachM"]
        forms = [
            Bias.toward(direction, reach),
            Bias.toward(_Rotation(direction), reach),
            Bias.toward(Angles.deg(math.degrees(direction)), reach),
            Bias.toward(direction, Distances.meters(reach)),
        ]
        for bias in forms:
            routes = [
                Composer.start_at(_Pose(2, 2, 0), bias),
                Composer.start_at(_Pose(2, 2, 0), bias=bias),
                Composer.start_at(2, 2, 0.0, bias),
                Composer.start_at(2, 2, 0.0, bias=bias),
                Composer.named(f"StartBiasPose{named}").start_at(_Pose(2, 2, 0), bias),
                Composer.named(f"StartBiasXY{named}").start_at(2, 2, 0.0, bias),
            ]
            named += 1
            for route in routes:
                _assert_start_bias(case["bias"], _route_object(route.to(5, 3)))
    plain = _route_object(Composer.start_at(_Pose(2, 2, 0)).to(5, 3))
    assert "startPose" in plain
    assert "startBias" not in plain
    assert "startBias" not in _route_object(
        Composer.start_at(_Pose(2, 2, 0)).to(5, 3, Bias.toward(0.5, 1.0)))
    with pytest.raises(TypeError):
        Composer.start_at(_Pose(2, 2, 0), Bias.toward(0.0, 1.0), bias=Bias.toward(0.0, 1.0))
    with pytest.raises(TypeError):
        Composer.start_at(2, 2, Bias.toward(0.0, 1.0))
    with pytest.raises(TypeError):
        Composer.start_at(2, 2, 0.0, "not a bias")


def test_a_differential_start_bias_must_point_along_the_start_heading(_ready):
    import json
    from pathlib import Path
    from tempo import Bias
    from tempo.control_law import Control

    refusals = json.loads((Path(__file__).resolve().parents[2]
                           / "tests/fixtures/api/authoringRefusals.json").read_text())
    message = next(case["messages"]["python"] for case in refusals["cases"]
                   if case["name"] == "differential start bias off its heading")
    tank = Control._of_base(Control.Base.DIFFERENTIAL, 0.0, 0.6)

    with pytest.raises(RuntimeError) as raised:
        Composer.start_at(_Pose(1, 1, 0), Bias.toward(math.pi / 2, 0.8)).control(tank) \
            .to(4, 2)._freeze()
    assert str(raised.value) == message
    with pytest.raises(RuntimeError) as raised:
        Composer.start_at(1, 1, math.pi / 2, Bias.toward(0.0, 0.8)).control(tank) \
            .to(4, 2)._freeze()
    assert str(raised.value) == message
    Composer.start_at(_Pose(1, 1, 0), Bias.toward(0.0, 0.8)).control(tank).to(4, 2)._freeze()
    Composer.start_at(_Pose(1, 1, 0), Bias.toward(math.pi, 0.8)).control(tank).to(4, 2)._freeze()
    Composer.start_at(1, 1, math.pi / 2, Bias.toward(-math.pi / 2, 0.8)).control(tank) \
        .to(4, 2)._freeze()


def test_bias_rejects_the_fixture_invalid_entries_with_its_messages():
    from tempo import Bias

    fixture = _bias_fixture()
    for entry in fixture["invalid"]:
        message = fixture["errors"][entry["error"]]
        with pytest.raises(ValueError) as raised:
            Bias.toward(_fixture_float(entry["directionRad"]), _fixture_float(entry["reachM"]))
        assert str(raised.value) == message


def test_bias_route_serializes_per_leg_and_keeps_the_heading():
    from tempo import Bias

    block = _bias_fixture()["route"]
    route = Composer.start_at(_Pose(*block["startAt"]))
    for leg in block["legs"]:
        x, y = leg["target"]
        bias = (Bias.toward(leg["bias"]["directionRad"], leg["bias"]["reachM"])
                if "bias" in leg else None)
        if "headingRad" in leg:
            route.to(x, y, _Rotation(leg["headingRad"]), bias)
        elif bias is not None:
            route.to(x, y, bias)
        else:
            route.to(x, y)
    encoded = _encoded_segments(route)
    for leg, expected, segment in zip(block["legs"], block["expectedBias"], encoded):
        if expected is None:
            assert "bias" not in segment
        else:
            _assert_bias(expected, segment)
        if "headingRad" in leg:
            keyframes = segment["rotation"]["keyframes"]
            assert len(keyframes) == 1
            assert keyframes[0][0] == 1.0
            assert keyframes[0][1] == pytest.approx(leg["headingRad"], abs=1e-12)
    with pytest.raises(TypeError):
        _composer().to(5, 3, Bias.toward(0.0, 1.0), Bias.toward(0.0, 1.0))
    with pytest.raises(TypeError):
        _composer().to(5, 3, 0.0, "not a bias")
