"""
tests for the auto-regression harness (tempo.sim.assert_path). Requires native.
"""

from __future__ import annotations

import pytest

from tempo import Alliance
from tempo._geometry import _Pose, _Point
from tempo.sim._regression import assert_path
from .conftest import requires_native

START = _Pose(2.0, 5.0, 0.0)
END = _Point(10.0, 5.0)


@requires_native
def test_passes_within_generous_budget(tempo_pack):
    sim = assert_path(START, END, Alliance.BLUE,
                      max_duration_s=30.0, max_tracking_error_m=1.0, end_within_m=0.5)
    assert sim.duration_s() > 0.0


@requires_native
def test_fails_on_tight_duration(tempo_pack):
    with pytest.raises(AssertionError, match="budget was 0.10 s"):
        assert_path(START, END, Alliance.BLUE, max_duration_s=0.10)


@requires_native
def test_fails_on_tight_end_tolerance(tempo_pack):
    with pytest.raises(AssertionError, match="ended .* from target"):
        assert_path(START, END, Alliance.BLUE, end_within_m=0.0001)


@requires_native
def test_no_path_fails_to_complete(tempo_pack):
    # a target inside an obstacle (the hub) has no route -> clean AssertionError.
    with pytest.raises(AssertionError, match="did not complete"):
        assert_path(_Pose(2.0, 4.0, 0.0), _Point(5.0, 4.0), Alliance.BLUE)
