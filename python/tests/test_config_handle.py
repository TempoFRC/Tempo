"""the core reads a config once per set of its values (``_route_config``): the
same values, in the same or another config object, share one reading; values
that differ, a list the config holds changed in place included, are read
again; and a build reads one set of values however robot code changes a list
meanwhile. A level the drive cannot give refuses wherever it is read."""

from __future__ import annotations

import dataclasses
import json

import pytest

from tempo import Speed, _angular_defaults, _build_inputs, _route_config
from tempo.types import TrajectoryConstraints

from .conftest import _make_test_config, requires_native


@pytest.fixture(autouse=True)
def _fresh_handles():
    _route_config.forget_for_testing()
    yield
    _route_config.forget_for_testing()


@pytest.fixture
def reads(monkeypatch):
    """the configs the core is asked to read."""
    counted = []
    real = _route_config.config_blob

    def counting(config):
        counted.append(config)
        return real(config)

    monkeypatch.setattr(_route_config, "config_blob", counting)
    return counted


def _square(offsets):
    return dataclasses.replace(_make_test_config(), module_offsets_m=offsets)


@requires_native
def test_one_set_of_values_is_read_once(reads):
    config = _make_test_config()
    handle = _route_config.config_handle(config)
    assert _route_config.config_handle(config) is handle
    assert _route_config.config_handle(dataclasses.replace(config)) is handle
    assert len(reads) == 1


@requires_native
def test_a_list_changed_in_place_is_read_again(reads):
    offsets = ([0.3, 0.3], [0.3, -0.3], [-0.3, 0.3], [-0.3, -0.3])
    config = _square(offsets)
    near = _angular_defaults.velocity_radps(config)
    assert near > 0.0
    for offset in offsets:
        offset[0] *= 2.0
        offset[1] *= 2.0
    # the drive radius doubled, so the turn rate the wheels allow halves
    assert _angular_defaults.velocity_radps(config) == pytest.approx(near / 2.0)
    assert len(reads) == 2


@requires_native
def test_a_config_stating_other_caps_gets_its_own():
    config = _make_test_config()
    derived = _angular_defaults.velocity_radps(config)
    stated = dataclasses.replace(config, max_angular_velocity_radps=derived / 2.0,
                                 max_angular_acceleration_radps2=3.5)
    assert _angular_defaults.velocity_radps(stated) == pytest.approx(derived / 2.0)
    assert _angular_defaults.acceleration_radps2(stated) == pytest.approx(3.5)
    assert _angular_defaults.velocity_radps(config) == derived


@requires_native
def test_values_changed_while_read_are_never_filed_under_the_other_values(monkeypatch):
    offsets = [[0.3, 0.3], [0.3, -0.3], [-0.3, 0.3], [-0.3, -0.3]]
    config = _square(offsets)
    real = _route_config.config_blob
    changed = []

    def changing_as_read(copy):
        # robot code moves the modules out while the core reads the config
        blob = real(copy)
        if not changed:
            changed.append(True)
            for offset in offsets:
                offset[:] = [2 * v for v in offset]
        return blob

    monkeypatch.setattr(_route_config, "config_blob", changing_as_read)
    near = _route_config.config_handle(config).angular()[0]
    far = _route_config.config_handle(config).angular()[0]
    assert far == pytest.approx(near / 2.0), "the moved modules were read again"
    for offset in offsets:
        offset[:] = [v / 2 for v in offset]
    assert _route_config.config_handle(config).angular()[0] == near


@requires_native
def test_a_build_reads_one_set_of_values():
    offsets = [[0.3, 0.3], [0.3, -0.3], [-0.3, 0.3], [-0.3, -0.3]]
    config = _square(offsets)
    inputs = _build_inputs.BuildInputs(config, None)

    def build():
        first = _route_config.config_handle(config)
        offsets.append([0.0, 0.9])
        return first, _route_config.config_handle(config)

    first, second = inputs.run(build)
    assert first is second
    assert _route_config.config_handle(config) is not first


@requires_native
def test_a_level_the_drive_cannot_give_refuses_wherever_it_is_read():
    pytest.importorskip("wpimath")
    from tempo.config import ModuleConfigs, TempoConfig
    from ._robotpy import DCMotor, call
    module = (ModuleConfigs().wheel_radius(0.048).top_speed(5.45).cof(1.2)
              .motor(call(DCMotor, "krakenX60", 1)).ratio(5.143).stator_current_limit(120))
    built = (TempoConfig().with_module(module).with_mass(75)
             .with_module_offsets((0.3, 0.3), (0.3, -0.3), (-0.3, 0.3), (-0.3, -0.3))
             )._resolved()
    # a current limit too low to overcome the drive's losses at its 12 V speed
    config = dataclasses.replace(built, module_config=dataclasses.replace(
        module._spec(), drive_current_limit_a=2.0))
    with pytest.raises(ValueError) as now:
        Speed.FULL.of(config)
    assert "Drive current budget cannot overcome" in str(now.value)
    with pytest.raises(ValueError) as caps:
        _angular_defaults.velocity_radps(config)
    assert str(caps.value) == str(now.value)


@requires_native
def test_scalar_constraints_scale_as_before():
    ceiling = TrajectoryConstraints(4.0, 3.0, 2.0)
    assert Speed.CAREFUL.of(TrajectoryConstraints(2.0, 3.0, 2.0)) != Speed.CAREFUL.of(ceiling)


def _changing_while_read(monkeypatch, change, restore):
    """``config_blob`` that applies ``change`` after the copy is keyed and
    ``restore`` after the blob is written, once."""
    real = _route_config.config_blob
    done = []

    def changing(copy):
        if done:
            return real(copy)
        done.append(True)
        change()
        try:
            return real(copy)
        finally:
            restore()

    monkeypatch.setattr(_route_config, "config_blob", changing)


@requires_native
def test_gains_refuse_a_change_so_the_blob_keeps_them():
    config = _make_test_config()
    gains = config.gains
    before = gains.kp_xy
    with pytest.raises(dataclasses.FrozenInstanceError):
        gains.translation = type(gains.translation)(before * 3)
    blob = json.loads(_route_config.config_handle(config).blob)
    assert blob["route"]["gains"][0] == before
    assert json.loads(_route_config.config_handle(config).blob)["route"]["gains"][0] == before


@requires_native
def test_a_dict_subclass_changed_while_read_is_never_kept(monkeypatch):
    import collections
    from tempo import TerrainConfigs
    caps = collections.defaultdict(float, {"bump": 1.0})
    config = dataclasses.replace(_make_test_config(),
                                 terrain=TerrainConfigs(per_id_caps=caps))
    _changing_while_read(monkeypatch, lambda: caps.__setitem__("bump", 2.0),
                         lambda: caps.__setitem__("bump", 1.0))
    _route_config.config_handle(config)
    assert _route_config._handles == []
    assert json.loads(_route_config.config_handle(config).blob)["terrainCaps"] == {"bump": 1.0}


@requires_native
def test_a_reading_that_shares_a_team_object_is_never_kept(monkeypatch):
    class Offsets:
        def __init__(self):
            self.points = ((0.3, 0.3), (0.3, -0.3), (-0.3, 0.3), (-0.3, -0.3))

        def __iter__(self):
            return iter(self.points)

        def __len__(self):
            return len(self.points)

    offsets = Offsets()
    config = dataclasses.replace(_make_test_config(), module_offsets_m=offsets)
    near = offsets.points
    far = tuple((2 * x, 2 * y) for x, y in near)
    # moved out while the blob is written, and back before it is filed
    _changing_while_read(monkeypatch, lambda: setattr(offsets, "points", far),
                         lambda: setattr(offsets, "points", near))
    moved = _route_config.config_handle(config).angular()[0]
    assert _route_config._handles == []
    assert _route_config.config_handle(config).angular()[0] == pytest.approx(2 * moved)


@requires_native
def test_an_offset_of_a_teams_tuple_type_reads_through_its_own_interface():
    class Inches(tuple):
        @property
        def x_m(self):
            return self[0] * 0.0254

        @property
        def y_m(self):
            return self[1] * 0.0254

    offsets = tuple(Inches((x, y)) for x, y in ((12, 12), (12, -12), (-12, 12), (-12, -12)))
    config = dataclasses.replace(_make_test_config(), module_offsets_m=offsets)
    assert json.loads(_route_config.config_handle(config).blob)["wheelOffsets"][0] == [
        pytest.approx(0.3048), pytest.approx(0.3048)]

    class Centimeters(Inches):
        @property
        def x_m(self):
            return self[0] * 0.01

        @property
        def y_m(self):
            return self[1] * 0.01

    other = dataclasses.replace(config, module_offsets_m=tuple(
        Centimeters(offset) for offset in offsets))
    # the same items under another interface key alike, so neither is kept
    assert json.loads(_route_config.config_handle(other).blob)["wheelOffsets"][0] == [
        pytest.approx(0.12), pytest.approx(0.12)]


@requires_native
def test_a_config_naming_a_game_pack_never_copies_it(minimal_pack):
    config = dataclasses.replace(_make_test_config(), selected_game_pack=minimal_pack)
    shared: list = []
    copied = _route_config._snapshot(config, shared)
    assert copied is not config
    # a copy of the pack would release its native handle a second time
    assert copied.selected_game_pack is minimal_pack
    # and no route reads it, so the reading is kept
    assert shared == []


@requires_native
def test_a_reading_that_shares_a_motor_with_a_close_method_is_never_kept():
    class Motor:
        def torque(self, current):
            return 0.1 * current

        def close(self):
            pass

    shared: list = []
    motor = Motor()
    _route_config._snapshot({"motor": motor}, shared)
    assert shared == [motor]


@requires_native
def test_a_callable_motor_is_keyed_by_what_it_holds():
    class Motor:
        def __init__(self):
            self.scale = 0.1

        def __call__(self):
            return self

        def torque(self, current):
            return self.scale * current

    shared: list = []
    motor = Motor()
    _route_config._snapshot({"motor": motor}, shared)
    assert shared == [motor]
    from tempo._value_key import value_key
    before = value_key(motor)
    motor.scale = 0.2
    assert value_key(motor) != before


class _Feet(tuple):
    @property
    def x_m(self):
        return self[0] * 0.3048

    @property
    def y_m(self):
        return self[1] * 0.3048


class _FeetList(list):
    x_m = _Feet.x_m
    y_m = _Feet.y_m


@requires_native
@pytest.mark.parametrize("kind", [_Feet, _FeetList])
def test_offsets_of_a_teams_container_type_never_meet_plain_ones(kind):
    plain = ((0.3, 0.3), (0.3, -0.3), (-0.3, 0.3), (-0.3, -0.3))
    meters = _square(plain)
    assert json.loads(_route_config.config_handle(meters).blob)["wheelOffsets"][0] == [0.3, 0.3]
    feet = dataclasses.replace(meters, module_offsets_m=tuple(kind(p) for p in plain))
    assert json.loads(_route_config.config_handle(feet).blob)["wheelOffsets"][0] == [
        pytest.approx(0.09144), pytest.approx(0.09144)]


@requires_native
def test_a_mutable_native_sequence_is_never_kept():
    import array
    offsets = tuple(array.array("d", p) for p in ((0.3, 0.3), (0.3, -0.3), (-0.3, 0.3),
                                                   (-0.3, -0.3)))
    config = _square(offsets)
    near = _route_config.config_handle(config).angular()[0]
    assert _route_config._handles == []
    for offset in offsets:
        offset[0] *= 2.0
        offset[1] *= 2.0
    assert _route_config.config_handle(config).angular()[0] == pytest.approx(near / 2.0)


def test_two_callable_objects_never_key_alike():
    from tempo._value_key import value_key

    class Motor:
        __slots__ = ("__scale", "__weakref__")

        def __init__(self, scale):
            self.__scale = scale

        def __call__(self):
            return self.__scale

    assert value_key(Motor(0.1)) != value_key(Motor(0.2))


@requires_native
def test_a_frozenset_is_never_taken_for_a_value_nothing_can_change():
    shared: list = []
    held = frozenset({1.0})
    _route_config._snapshot({"held": held}, shared)
    assert shared == [held]
