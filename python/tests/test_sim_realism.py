"""Realism mode: seeded and deterministic, with Realism.none() matching a plain sim."""

from __future__ import annotations

import math

import pytest

from tempo._geometry import _Pose, _Point
from tempo.alliance import Alliance
from tempo.sim import Realism
from tempo.sim._engine import TempoSimulator
from .conftest import requires_native


def _sim() -> TempoSimulator:
    # the canonical replanner shove scenario: BLUE, straight cross-field (2,5) -> (10,5).
    return TempoSimulator(_Pose(2.0, 5.0, 0.0), _Point(10.0, 5.0), Alliance.BLUE)


@requires_native
def test_none_is_identical_to_default(tempo_pack):
    plain = _sim()
    plain.run()
    none = _sim().with_realism(Realism.none())
    none.run()
    assert plain.frames() == none.frames()


@requires_native
def test_typical_separates_reported_from_true(tempo_pack):
    s = _sim().with_realism(Realism.typical())
    s.run()
    gap = math.hypot(
        s.true_pose().x_m - s.final_pose().x_m, s.true_pose().y_m - s.final_pose().y_m
    )
    assert gap > 0.0, "odometry noise produced no reported-vs-true gap"


@requires_native
def test_same_seed_is_deterministic(tempo_pack):
    a = _sim().with_realism(Realism.typical())
    a.run()
    b = _sim().with_realism(Realism.typical())
    b.run()
    assert a.frames() == b.frames()


@requires_native
def test_completes_under_typical_realism(tempo_pack):
    s = _sim().with_realism(Realism.typical())
    s.run()
    assert s.frames()[-1].complete, "did not complete under realism"
    err = math.hypot(s.true_pose().x_m - 10.0, s.true_pose().y_m - 5.0)
    # the follower clamps its commanded speed to the path's max_velocity, so PID
    # catch-up cannot command faster than the drivetrain is allowed to drive. This
    # synthetic sim's physics free-speed exceeds the configured max_velocity, so the
    # clamp binds during catch-up and end error under realism settles near 0.48 m.
    assert err < 0.55, f"true pose ended {err} m from target"


def test_negative_params_raise():
    with pytest.raises(ValueError):
        Realism.none().motor_lag_tau(-0.1)
    with pytest.raises(ValueError):
        Realism.none().accel_limit(-1.0)
    with pytest.raises(ValueError):
        Realism.none().odometry_noise(-0.01, 0.0)
    with pytest.raises(ValueError):
        Realism.none().loop_jitter(-0.001)


def test_non_finite_params_raise():
    with pytest.raises(ValueError):
        Realism.none().motor_lag_tau(math.nan)
    with pytest.raises(ValueError):
        Realism.none().accel_limit(math.inf)
    with pytest.raises(ValueError):
        Realism.none().odometry_noise(0.0, math.nan)


def test_none_realism_raises():
    with pytest.raises(ValueError):
        _sim().with_realism(None)
