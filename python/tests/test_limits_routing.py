"""which legs a route's limits reach: the leg a ``Tempo.to`` starter opens takes
the ``speed(...)`` or ``limits(...)`` written before the route's next
``to(...)``, every other open leg keeps its own; and the line a route prints as
it freezes when a leg asks for more than the robot's ``Speed.FULL``. Mirrors the
Java ``LimitsRoutingTest``."""

import math
from pathlib import Path

import pytest

pytest.importorskip("wpimath")
from ._robotpy import call, kraken_x60_foc  # noqa: E402

from tempo import Composer, Speed, Tempo, TrajectoryConstraints  # noqa: E402
from tempo._geometry import _Pose  # noqa: E402
from tempo.config import (  # noqa: E402
    BumperConfigs, ModuleConfigs, TempoConfig,
)
from tempo.game_pack import GamePack  # noqa: E402

from .conftest import _native_available  # noqa: E402

_PACK = Path(__file__).parent.parent.parent / "assets" / "fields" / "rebuilt-2026.toml"
_INCH = 0.0254
_OFFSET_M = 10.625 * _INCH
_ROUTE_LIMITS = TrajectoryConstraints(2, 6, 8, 0, 0)


@pytest.fixture(autouse=True)
def competition_swerve():
    if not _native_available():
        pytest.skip("libtempo_core not available")
    module = (ModuleConfigs().wheel_radius(2 * _INCH).top_speed(4.81584).cof(2.0)
              .motor(kraken_x60_foc(1)).ratio(6.03).stator_current_limit(100.0))
    config = (TempoConfig().with_module(module).with_mass(60.6226203)
              .with_module_offsets((_OFFSET_M, _OFFSET_M), (_OFFSET_M, -_OFFSET_M),
                                   (-_OFFSET_M, _OFFSET_M), (-_OFFSET_M, -_OFFSET_M))
              .with_lag(0.020)
              .with_frame(27.5 * _INCH, 27.0 * _INCH)
              .with_bumpers(BumperConfigs()
                            .front_thickness(3.5 * _INCH).back_thickness(3.0 * _INCH)
                            .left_thickness(3.5 * _INCH).right_thickness(3.5 * _INCH)))
    Tempo.use_game_pack_for_testing(GamePack.load(_PACK))
    Tempo.configure(config)
    yield
    Tempo.reset_for_testing()


def _limits(route: Composer, leg: int) -> TrajectoryConstraints:
    route._freeze()
    return route._segments[leg].constraints


def _assert_limits(expected: TrajectoryConstraints, actual: TrajectoryConstraints, what: str):
    assert (actual.max_velocity_mps, actual.max_acceleration_mps2, actual.max_centripetal_mps2) \
        == (expected.max_velocity_mps, expected.max_acceleration_mps2,
            expected.max_centripetal_mps2), what


def test_the_leg_a_tempo_to_starter_opens_takes_the_limits_after_it():
    limited = Tempo.to(2.0, 7.0, math.pi / 2).limits(2, 6, 8)
    _assert_limits(_ROUTE_LIMITS, _limits(limited, 0), "limits")
    half = Tempo.to(2.0, 7.0, math.pi / 2).speed(Speed.HALF)
    _assert_limits(Speed.HALF.constraints(), _limits(half, 0), "speed")


def test_the_limits_also_reach_the_legs_after_the_starters_leg():
    route = Tempo.to(2.0, 7.0).limits(2, 6, 8).to(3.0, 7.0)
    _assert_limits(_ROUTE_LIMITS, _limits(route, 0), "the starter's leg")
    _assert_limits(_ROUTE_LIMITS, _limits(route, 1), "the next leg")


def test_only_the_starters_own_leg_takes_limits_written_after_it():
    route = Tempo.to(2.0, 7.0).to(3.0, 7.0).limits(2, 6, 8).to(4.0, 7.0)
    _assert_limits(Speed.FULL.constraints(), _limits(route, 0), "the starter's leg")
    _assert_limits(Speed.FULL.constraints(), _limits(route, 1), "the open leg")
    _assert_limits(_ROUTE_LIMITS, _limits(route, 2), "the next leg")


def test_a_supplied_starter_leg_takes_the_limits_after_it():
    route = Tempo.to(lambda: _Pose(2.0, 7.0, 0.0)).limits(2, 6, 8)
    _assert_limits(_ROUTE_LIMITS, _limits(route, 0), "the supplied starter's leg")


def test_a_route_with_a_start_keeps_the_open_legs_limits():
    route = (Composer.start_at(_Pose(2.0, 1.0, 0.0)).to(2.0, 4.0)
             .limits(2, 6, 8).to(2.0, 7.0))
    _assert_limits(Speed.FULL.constraints(), _limits(route, 0), "the open leg")
    _assert_limits(_ROUTE_LIMITS, _limits(route, 1), "the next leg")


def test_a_route_asking_for_more_than_full_says_so_once_as_it_freezes(capsys):
    route = (Composer.start_at(_Pose(2.0, 1.0, 0.0)).to(2.0, 4.0)
             .limits(4.5, 17.522, 22.122).to(2.0, 7.0, math.pi / 2))
    capsys.readouterr()
    route._freeze()
    route._prepare_definition()
    console = capsys.readouterr().err
    line = ("[Tempo] leg 2 asks for more than this drivetrain's Speed.FULL:"
            " acceleration 17.52 m/s^2 against 14.50 m/s^2, centripetal acceleration"
            " 22.12 m/s^2 against 19.62 m/s^2. Tempo lowers them to Speed.FULL.")
    assert console.count(line) == 1, console
    within = Composer.start_at(_Pose(2.0, 1.0, 0.0)).limits(2, 6, 8).to(2.0, 7.0)
    within._freeze()
    console = capsys.readouterr().err
    assert "Speed.FULL" not in console, console
    assert "asks for more" not in console, console


def test_a_leg_asking_for_more_than_full_drives_as_one_at_full():
    from tempo.sim import SimRun

    full = Speed.FULL.constraints()

    def run(limits):
        route = Composer.start_at(_Pose(2.0, 1.0, 0.0)).limits(*limits).to(2.0, 4.0)
        return SimRun.of(route).go()

    at_full = run((full.max_velocity_mps, full.max_acceleration_mps2, full.max_centripetal_mps2))
    above = run((10 * full.max_velocity_mps, 100.0, 100.0))
    assert above.duration_s == at_full.duration_s
    assert [(f.command.vx, f.command.vy, f.command.omega) for f in above.frames] \
        == [(f.command.vx, f.command.vy, f.command.omega) for f in at_full.frames]
