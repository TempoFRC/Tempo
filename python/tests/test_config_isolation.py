"""a resolved config keeps its values to itself: a read-back is a copy, a nested
input is read as it is given, and a config installed again follows its callables."""

from __future__ import annotations

import array
import copy
import dataclasses
import pickle

import pytest

from tempo import _live_config, _route_config
from tempo.alliance import Alliance
from tempo.composer import Composer
from tempo.config import (
    LimitsConfigs, MeasuredConfigs, MecanumConfigs, RobotFootprint, TempoConfig, TerrainConfigs,
)
from tempo.speed import Speed
from tempo.tempo_facade import Tempo
from tempo.types import FollowerGains, PIDConstants
from tempo._geometry import _Point, _Pose

from ._tunable_settings import OFFSETS, Parts
from .conftest import requires_native

pytestmark = requires_native


@pytest.fixture(autouse=True)
def _reset():
    yield
    _live_config._reset_for_testing()


def _base() -> TempoConfig:
    return TempoConfig().with_module(Parts().module).with_mass(54.0).with_frame(0.66, 0.66)


def _full(pack=None) -> TempoConfig:
    config = (_base().with_module_offsets(*OFFSETS)
              .with_terrain(TerrainConfigs().default_cap(2.0).cap("bump", 1.5))
              .with_measured(MeasuredConfigs().max_velocity(4.0).max_acceleration(6.0)
                             .acceleration_at(1.0, 5.0)))
    return config if pack is None else config.with_game_pack(pack)


def _blob(config) -> str:
    blob, physics_error = _route_config.config_blob(config)
    assert physics_error is None
    return blob


READ_FROM = {"the constant": lambda constant: constant, "Tempo.config()": lambda _: Tempo.config()}
CHANGES = {
    "default_cap": lambda c: c.terrain.default_cap(0.5),
    "cap": lambda c: c.terrain.cap("bump", 0.5),
    "a new cap": lambda c: c.terrain.cap("other", 0.5),
    "the caps dict": lambda c: c.terrain.per_id_caps.clear(),
    "measured speed": lambda c: c.measured_limits.max_velocity(1.0),
    "measured curve": lambda c: c.measured_limits.acceleration_at(2.0, 1.0),
}


@pytest.mark.parametrize("change", CHANGES)
@pytest.mark.parametrize("read_from", READ_FROM)
def test_a_changed_read_back_never_reaches_the_installed_config(read_from, change, minimal_pack):
    constant = _full(minimal_pack)
    Tempo.configure(constant)
    installed = Tempo.config()
    before = _blob(installed)
    full = Speed.FULL.of(installed)

    CHANGES[change](READ_FROM[read_from](constant))

    assert Tempo.config() is installed
    assert _blob(installed) == before, "a build holding this config reads what it was given"
    assert _route_config.config_handle(Tempo.config()).blob == before
    assert Speed.FULL.of(Tempo.config()) == full
    assert _blob(constant._resolved()) == before
    route = (Composer.start_at(_Pose(2.0, 2.0, 0.0)).origin_alliance(Alliance.BLUE)
             .to(_Point(6.0, 2.0)))
    auto = route._new_runtime_for_testing()
    try:
        auto._ensure_native()
        assert auto._built_config_handle.blob == before
    finally:
        auto.close()


def test_each_read_back_is_a_new_equal_copy_its_caller_can_change():
    config = _full()._resolved()
    assert config.terrain is not config.terrain
    assert config.terrain == config.terrain
    assert config.measured_limits is not config.measured_limits
    assert config.measured_limits == config.measured_limits

    terrain = config.terrain.cap("other", 0.5)
    assert terrain.cap_for("other") == 0.5
    assert config.terrain.cap_for("other") == 2.0
    measured = config.measured_limits.max_velocity(1.0)
    assert measured.max_velocity_mps == 1.0
    assert config.measured_limits.max_velocity_mps == 4.0


def test_a_config_with_no_measured_limits_reads_none_and_empty_caps():
    config = _base().with_module_offsets(*OFFSETS)._resolved()
    assert config.measured_limits is None
    assert config.terrain.per_id_caps == {}


def test_a_live_configs_read_back_is_a_copy_of_numbers():
    answer = [2.0]
    config = _base().with_module_offsets(*OFFSETS).with_terrain(
        TerrainConfigs().default_cap(lambda: answer[0]))._resolved()
    terrain = config.terrain
    assert terrain.default_cap_mps == 2.0
    terrain.default_cap(0.5)
    answer[0] = 1.0
    assert config.terrain.default_cap_mps == 2.0


def test_a_copied_config_keeps_its_values():
    config = _full()._resolved()
    again = dataclasses.replace(config, default_translation_tolerance_m=0.1)
    assert again.terrain == config.terrain
    assert again.measured_limits == config.measured_limits
    again.terrain.default_cap(0.5)
    assert config.terrain.default_cap_mps == 2.0


def test_installed_gains_refuse_a_change():
    config = _full().with_pid(PIDConstants(9.0), PIDConstants(7.0))._resolved()
    with pytest.raises(dataclasses.FrozenInstanceError):
        config.gains.translation = PIDConstants(1.0)
    with pytest.raises(dataclasses.FrozenInstanceError):
        del config.gains.rotation
    assert config.gains.kp_xy == 9.0


@pytest.mark.parametrize("duplicate", (copy.copy, copy.deepcopy,
                                       lambda gains: pickle.loads(pickle.dumps(gains))))
def test_frozen_gains_still_copy(duplicate):
    gains = FollowerGains(9.0, 0.1, 0.2, 7.0, 0.3, 0.4)
    assert duplicate(gains) == gains


class _MutablePoint:
    def __init__(self, x: float, y: float) -> None:
        self.x_m, self.y_m = x, y


OFFSET_FORMS = {
    "inner lists": (list, lambda offset: offset.__setitem__(0, 2.0)),
    "arrays": (lambda p: array.array("d", p), lambda offset: offset.__setitem__(0, 2.0)),
    "objects": (lambda p: _MutablePoint(*p), lambda offset: setattr(offset, "x_m", 2.0)),
}


@pytest.mark.parametrize("one_sequence", (False, True), ids=("four arguments", "one sequence"))
@pytest.mark.parametrize("form", OFFSET_FORMS)
def test_module_offsets_are_read_as_they_are_given(form, one_sequence, minimal_pack):
    make, change = OFFSET_FORMS[form]
    offsets = [make(point) for point in OFFSETS]
    config = _base().with_game_pack(minimal_pack)
    config = config.with_module_offsets(offsets) if one_sequence \
        else config.with_module_offsets(*offsets)
    stated = _blob(_base().with_module_offsets(*OFFSETS)._resolved())
    assert _blob(config._resolved()) == stated

    Tempo.configure(config)
    angular = _route_config.config_handle(Tempo.config()).angular()
    for offset in offsets:
        change(offset)
    offsets.clear()
    assert _route_config.config_handle(Tempo.config()).angular() == angular
    assert _blob(Tempo.config()) == stated
    assert _blob(config._resolved()) == stated


def test_a_wpilib_translation_stays_itself():
    pytest.importorskip("wpimath")
    from ._robotpy import Translation2d
    points = [Translation2d(x, y) for x, y in OFFSETS]
    config = _base().with_module_offsets(*points)._resolved()
    assert all(held is point for held, point in zip(config.module_offsets_m, points))
    assert _blob(config) == _blob(_base().with_module_offsets(*OFFSETS)._resolved())


def test_mecanum_wheel_offsets_are_read_as_they_are_given():
    wheels = [list(point) for point in OFFSETS]
    config = (TempoConfig().with_mecanum(MecanumConfigs().wheel_offsets(*wheels))
              .with_footprint(RobotFootprint.circle(0.4))
              .with_limits(LimitsConfigs().max_velocity(3.0).max_acceleration(4.0)))
    before = _blob(config._resolved())
    for wheel in wheels:
        wheel[0] = 2.0
    assert _blob(config._resolved()) == before
    assert config.mecanum.wheel_offsets == OFFSETS


def test_footprint_vertices_are_read_as_they_are_given():
    vertices = [(0.4, 0.4), (-0.4, 0.4), (-0.4, -0.4), (0.4, -0.4)]
    config = (TempoConfig().with_module(Parts().module).with_mass(54.0)
              .with_module_offsets(*OFFSETS).with_footprint(RobotFootprint.polygon(vertices)))
    before = _blob(config._resolved())
    vertices[0] = (3.0, 3.0)
    vertices.clear()
    assert _blob(config._resolved()) == before


def _live_speed(pack, speed) -> TempoConfig:
    return (_base().with_module_offsets(*OFFSETS).with_game_pack(pack)
            .with_limits(LimitsConfigs().max_velocity(lambda: speed[0])))


def test_a_saved_config_installed_again_follows_its_callable(minimal_pack):
    speed = [3.0]
    Tempo.configure(_live_speed(minimal_pack, speed))
    saved = Tempo.config()
    speed[0] = 2.0
    assert _live_config.poll_now()
    assert Tempo.config().constraints.max_velocity_mps == 2.0

    Tempo.configure(saved)
    assert Tempo.config() is saved
    assert saved.constraints.max_velocity_mps == 3.0
    assert _live_config.poll_now(), "the callable has moved on from this config's value"
    assert Tempo.config().constraints.max_velocity_mps == 2.0
    assert saved.constraints.max_velocity_mps == 3.0
    assert not _live_config.poll_now()

    speed[0] = 1.5
    assert _live_config.poll_now()
    assert Tempo.config().constraints.max_velocity_mps == 1.5


def test_a_saved_config_whose_value_came_back_stays_installed(minimal_pack):
    speed = [3.0]
    Tempo.configure(_live_speed(minimal_pack, speed))
    saved = Tempo.config()
    speed[0] = 2.0
    assert _live_config.poll_now()
    speed[0] = 3.0
    Tempo.configure(saved)
    assert not _live_config.poll_now()
    assert Tempo.config() is saved


def test_each_rebuilt_config_has_its_own_recipe():
    speed = [3.0]
    first = Tempo._active_config = (_base().with_module_offsets(*OFFSETS).with_limits(
        LimitsConfigs().max_velocity(lambda: speed[0])))._resolved()
    speed[0] = 2.0
    assert _live_config.poll_now()
    second = Tempo._active_config
    assert _live_config.recipe_of(first) is not _live_config.recipe_of(second)
    Tempo._active_config = None
