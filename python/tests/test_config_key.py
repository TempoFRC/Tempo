"""a config's value key is taken once per route build on the build's thread
and once per keying span (one loop's pre-planning) on the loop's, and on every
call elsewhere; a config whose fields change gets another key, and what a
config caches on itself as it is read leaves its key alone."""

from __future__ import annotations

import dataclasses

import pytest

from tempo import _angular_defaults, _build_inputs

from .conftest import _make_test_config, requires_native


@pytest.fixture
def keyed(monkeypatch):
    counted = []
    real = _build_inputs._config_value_key

    def counting(config):
        counted.append(config)
        return real(config)

    monkeypatch.setattr(_build_inputs, "_config_value_key", counting)
    return counted


def test_a_keying_span_keys_each_config_once(keyed):
    config = _make_test_config()
    other = dataclasses.replace(config, robot_radius_m=config.robot_radius_m + 0.1)
    with _build_inputs.keying():
        first = _build_inputs.config_key(config)
        assert _build_inputs.config_key(config) is first
        assert _build_inputs.config_key(other) != first
    assert keyed == [config, other]
    _build_inputs.config_key(config)
    _build_inputs.config_key(config)
    assert len(keyed) == 4, "outside a span every call keys"


@requires_native
def test_a_config_keys_the_same_before_and_after_it_caches_its_footprint():
    config = _make_test_config()
    before = _build_inputs.config_key(config)
    _angular_defaults.velocity_radps(config)
    assert _build_inputs.config_key(config) == before
