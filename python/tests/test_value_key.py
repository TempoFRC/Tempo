"""a config's value key: equal values give equal keys, and a list, dict or
slotted object changed in place gives a different one."""

from __future__ import annotations

import dataclasses

import pytest

from tempo._value_key import same, value_key

from .conftest import _make_test_config, requires_native


class _Slotted:
    __slots__ = ("a", "b")

    def __init__(self, a, b):
        self.a = a
        self.b = b


def test_equal_configs_key_equal_and_nan_fields_compare_equal():
    config = _make_test_config()
    copy = dataclasses.replace(config)
    assert same(value_key(config), value_key(copy))
    assert same(value_key(float("nan")), value_key(float("nan")))


def test_a_value_changed_in_place_changes_the_key():
    offsets = ([0.3, 0.3], [0.3, -0.3])
    caps = {"bumpLeft": 2.0}
    held = (offsets, caps, _Slotted(1.0, [2.0]))
    before = value_key(held)
    offsets[0][0] = 0.6
    assert not same(before, value_key(held))
    before = value_key(held)
    caps["bumpLeft"] = 0.5
    assert not same(before, value_key(held))
    before = value_key(held)
    held[2].b.append(3.0)
    assert not same(before, value_key(held))


def test_a_callable_keys_as_itself():
    def first():
        return 1

    def second():
        return 1

    assert same(value_key([first]), value_key([first]))
    assert not same(value_key([first]), value_key([second]))


class _Raises:
    """an object any attribute read of raises."""

    def __getattribute__(self, name):
        raise RuntimeError(f"read {name}")


class _Tunable:
    """a tunable number that holds a reference to the robot."""

    def __init__(self, value):
        self.value = value
        self.robot = [_Raises() for _ in range(1000)]

    def __call__(self):
        return self.value

    def get(self):
        return self.value


class _Sealed:
    """a callable whose attributes, its ``__dict__`` included, all raise. Only
    ``__class__`` answers, which ``isinstance`` reads."""

    def __init__(self, value):
        object.__setattr__(self, "held", value)

    def __getattribute__(self, name):
        if name in ("held", "__class__"):
            return object.__getattribute__(self, name)
        raise RuntimeError(f"read {name}")

    def __call__(self):
        return self.held


_SUPPLIERS = {"callable object": _Tunable, "bound method": lambda value: _Tunable(value).get,
              "object that raises on every read": _Sealed}


def _resolved(given):
    from ._tunable_settings import Parts, state_everything

    parts = Parts()
    state_everything(parts, given)
    return parts.config()._settings()._build()


@requires_native
@pytest.mark.parametrize("kind", _SUPPLIERS)
def test_a_suppliers_object_graph_is_never_walked(kind):
    from tempo import _build_inputs, _route_config

    config = _resolved(_SUPPLIERS[kind])
    assert same(value_key(config), value_key(config))
    assert same(_build_inputs._config_value_key(config), _build_inputs._config_value_key(config))
    _route_config._snapshot(config, [])


@requires_native
@pytest.mark.parametrize("kind", _SUPPLIERS)
def test_a_supplier_keys_the_config_by_identity(kind):
    from tempo import _build_inputs

    made = []

    def given(value):
        made.append(_SUPPLIERS[kind](value))
        return made[-1]

    config = _resolved(given)
    before = value_key(config)
    if kind == "callable object":
        for supplier in made:
            supplier.robot = None
    assert same(before, value_key(config)), "what a supplier holds is no value of the config"
    assert not same(before, value_key(_resolved(_SUPPLIERS[kind]))), "another supplier"
    assert same(_build_inputs._config_value_key(config),
                _build_inputs._config_value_key(_resolved(lambda value: value)))
