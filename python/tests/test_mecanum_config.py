"""``MecanumConfigs`` against the shared table ``mecanumConfig.json``: the
refusals and their text, and the ``config.mecanum`` object a mecanum robot's
route carries. Mirrors the Java ``MecanumConfigTest``."""

from __future__ import annotations

import json
from pathlib import Path

import pytest

from tempo import Alliance, Composer, Tempo
from tempo._geometry import _Pose
from tempo._route_serializer import serialize
from tempo.config import (
    ModuleConfigs, RobotFootprint, TankConfigs, TankSideConfigs, TempoConfig,
    MecanumConfigs, LimitsConfigs,
)
from tempo.game_pack import GamePack
from tempo.types import TrajectoryConstraints
from tempo.config import _ResolvedConfig

from .conftest import requires_native

_TABLE = json.loads((Path(__file__).parent.parent.parent / "tests" / "fixtures" / "api"
                     / "mecanumConfig.json").read_text())
_MESSAGES = _TABLE["messages"]
_SQUARE = next(case["wheelOffsets"] for case in _TABLE["cases"] if "wheelOffsets" in case)
_PACK = '''
[meta]
name = "Mecanum"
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
'''


def _number(value) -> float:
    # the table spells the non-finite values as "NaN", "Infinity" and "-Infinity".
    return float(value)


def _offsets(rows):
    return [(_number(x), _number(y)) for x, y in rows]


class _Translation2d:
    """the part of a wpimath Translation2d the binding reads."""

    def __init__(self, x: float, y: float) -> None:
        self._x, self._y = x, y

    def X(self) -> float:  # noqa: N802
        return self._x

    def Y(self) -> float:  # noqa: N802
        return self._y


class _FakeMotor:
    def withReduction(self, ratio: float) -> "_FakeMotor":  # noqa: N802
        return self

    def torque(self, _current_a: float) -> float:
        return 7.09


@pytest.fixture
def configure():
    pack = GamePack.from_toml(_PACK)

    def route_config(drivetrain) -> dict:
        Tempo.use_game_pack_for_testing(pack)
        config = (drivetrain if isinstance(drivetrain, TempoConfig)
                  else TempoConfig().with_mecanum(drivetrain))
        Tempo.configure(config.with_footprint(RobotFootprint.circle(0.3))
                        .with_limits(LimitsConfigs.of(
                            TrajectoryConstraints(4.0, 3.0, 5.0, 0.0, 0.0))))
        segments = Composer.start_at(_Pose(2.0, 2.0, 0.0)).to(6.0, 2.0)._freeze()["segments"]
        plain = json.loads(serialize(_Pose(2.0, 2.0, 0.0), Alliance.BLUE, segments, 0, [], 2))
        replaying = json.loads(serialize(_Pose(2.0, 2.0, 0.0), Alliance.BLUE, segments, 0, [],
                                         2, replay=True))
        assert replaying["config"]["planningMode"] == "replay"
        assert replaying["config"].get("mecanum") == plain["config"].get("mecanum")
        return plain["config"]

    try:
        yield route_config
    finally:
        Tempo.reset_for_testing()


@pytest.mark.parametrize("refusal", _TABLE["efficiencyRefusals"], ids=lambda r: r["name"])
def test_every_efficiency_refusal_raises_the_shared_text(refusal):
    efficiency = _number(refusal["strafeEfficiency"])
    with pytest.raises(ValueError) as error:
        MecanumConfigs().strafe_efficiency(efficiency)
    template = _MESSAGES["strafeEfficiency"]
    if "value" in refusal:
        assert str(error.value) == template.replace("{value}", refusal["value"])
    else:
        assert str(error.value).startswith(template[:template.index("{value}")])
    with pytest.raises(ValueError):
        _ResolvedConfig.Mecanum(efficiency)


@pytest.mark.parametrize("refusal", _TABLE["offsetRefusals"], ids=lambda r: r["name"])
def test_every_offset_refusal_raises_the_shared_text(refusal):
    with pytest.raises(ValueError) as error:
        MecanumConfigs().wheel_offsets(*_offsets(refusal["wheelOffsets"]))
    assert str(error.value) == _MESSAGES["wheelOffsetFinite"].replace("{wheel}", refusal["wheel"])


@pytest.mark.parametrize("refusal", _TABLE["missingRefusals"], ids=lambda r: r["name"])
def test_every_missing_offset_raises_the_shared_text(refusal):
    given = _offsets(_SQUARE)
    given[refusal["missing"]] = None
    assert _TABLE["wheels"][refusal["missing"]] == refusal["wheel"]
    with pytest.raises(ValueError) as error:
        MecanumConfigs().wheel_offsets(*given)
    assert str(error.value) == _MESSAGES["wheelOffsetMissing"].replace("{wheel}", refusal["wheel"])


@pytest.mark.parametrize("refusal", _TABLE["countRefusals"], ids=lambda r: r["name"])
def test_every_count_refusal_raises_the_shared_text(refusal):
    count = refusal["count"]
    given = [_offsets(_SQUARE)[i % 4] for i in range(count)]
    expected = _MESSAGES["wheelOffsetCount"].replace("{count}", str(count))
    with pytest.raises(ValueError) as error:
        MecanumConfigs().wheel_offsets(*given)
    assert str(error.value) == expected
    with pytest.raises(ValueError) as error:
        _ResolvedConfig.Mecanum(0.8, tuple(given))
    assert str(error.value) == expected


def test_an_offset_that_is_not_a_point_is_refused():
    given = [*_offsets(_SQUARE)[:3], "corner"]
    with pytest.raises(TypeError) as error:
        MecanumConfigs().wheel_offsets(*given)
    assert str(error.value) == _TABLE["pythonOnly"]["wheelOffsetType"].replace("{type}", "str")


def test_the_default_efficiency_is_the_tables():
    assert MecanumConfigs.DEFAULT_STRAFE_EFFICIENCY == _TABLE["defaultStrafeEfficiency"]
    assert _ResolvedConfig.Mecanum().strafe_efficiency == _TABLE["defaultStrafeEfficiency"]


@requires_native
@pytest.mark.parametrize("case", _TABLE["cases"], ids=lambda c: c["name"])
@pytest.mark.parametrize("points", [False, True], ids=["pairs", "Translation2d"])
def test_a_mecanum_route_carries_its_settings(configure, case, points):
    mecanum = MecanumConfigs()
    if "mecanumMargin" in case:
        mecanum.margin(case["mecanumMargin"])
    if "strafeEfficiency" in case:
        mecanum.strafe_efficiency(case["strafeEfficiency"])
    given = _offsets(case["wheelOffsets"]) if "wheelOffsets" in case else None
    if given is not None:
        mecanum.wheel_offsets(*([_Translation2d(x, y) for x, y in given] if points else given))
    actual = configure(mecanum)["mecanum"]
    expected = case["mecanum"]
    assert set(actual) == set(expected)
    for key, value in expected.items():
        assert actual[key] == pytest.approx(value, abs=1e-12), key

    settings = Tempo.config().mecanum
    assert Tempo.config().drivetrain_type == "mecanum"
    assert settings.strafe_efficiency == expected["strafeEfficiency"]
    if given is None:
        assert settings.wheel_offsets is None
        assert settings.turn_radius_m() is None
    else:
        assert settings.wheel_offsets == tuple(given)
        assert settings.turn_radius_m() == pytest.approx(expected["turnRadiusM"], abs=1e-12)


@requires_native
def test_swerve_and_tank_routes_carry_no_mecanum_key(configure):
    module = (ModuleConfigs().wheel_radius(0.0508).top_speed(4.5).cof(1.1).motor(_FakeMotor())
              .ratio(1.0).stator_current_limit(60.0))
    swerve = (TempoConfig().with_module(module).with_mass(55.0)
              .with_module_offsets((0.3, 0.3), (0.3, -0.3), (-0.3, 0.3), (-0.3, -0.3)))
    assert "mecanum" not in configure(swerve)
    assert Tempo.config().mecanum is None

    side = (TankSideConfigs().motor(_FakeMotor()).ratio(8.0).motor_count(2)
            .wheel_radius(0.0762).stator_current_limit(60.0))
    tank = (TempoConfig().with_tank(TankConfigs().left(side).right(side).top_speed(4.3)
                                    .track_width(0.6)).with_mass(54.0))
    assert "mecanum" not in configure(tank)
    assert Tempo.config().mecanum is None


@pytest.mark.parametrize("value", _TABLE["marginRefusals"])
def test_margin_refusals_share_the_message(value):
    with pytest.raises(ValueError) as error:
        MecanumConfigs().margin(float(value))
    assert str(error.value) == _MESSAGES["mecanumMargin"]
