"""holds TempoSimulator's chassis step to the core's sim physics step: the
field-frame golden trace (sim_physics.rs,
field_frame_golden_trace_for_binding_simulators) and a tick by tick replay
against a native session. The same trace is pinned in the Java and C++
suites; regenerate them together with
``cargo run -p tempo-core --example golden_sim_trace``."""

from __future__ import annotations

import ctypes
import math

import pytest

from tempo._native import _lib
from tempo.sim._engine import _Chassis

# true pose after steps 10, 20, 30, 40 and 50.
FIELD_FRAME_GOLDEN = [
    (1.08723199816462213, 2.09788375462757859, 0.865676437651821673),
    (1.20723337788572360, 2.40254423070842638, 1.43396419197241887),
    (1.15400615602943368, 2.78374953172832829, 2.02967240622132827),
    (0.898561263951201172, 3.07778989265365510, 2.62909157618111333),
    (0.522281691299660178, 3.17770739131921687, 3.22901296938310800),
]

DT = 0.02
LAG_S = 0.10
CLAMP_MPS2 = 6.0


def test_the_chassis_step_replays_the_field_frame_golden():
    chassis = _Chassis()
    x, y, h = 1.0, 2.0, 0.5
    for step in range(1, 51):
        chassis.step(2.0, 0.5, 3.0, h, DT, LAG_S, CLAMP_MPS2)
        x += chassis.vx * DT
        y += chassis.vy * DT
        h += chassis.omega * DT
        if step % 10 == 0:
            golden = FIELD_FRAME_GOLDEN[step // 10 - 1]
            assert x == pytest.approx(golden[0], abs=1e-12), step
            assert y == pytest.approx(golden[1], abs=1e-12), step
            assert h == pytest.approx(golden[2], abs=1e-12), step


def test_the_chassis_step_matches_the_native_session_tick_by_tick():
    sim = _lib.tempo_sim_physics_new(1.0, 2.0, 0.5, DT, LAG_S, CLAMP_MPS2, 0.0, 0.0, 0.0, 42)
    assert sim
    try:
        chassis = _Chassis()
        x, y, h = 1.0, 2.0, 0.5
        out = (ctypes.c_double * 8)()
        for tick in range(250):
            t = tick * 0.37
            vx = 3.0 * math.sin(t)
            vy = 2.0 * math.cos(1.3 * t)
            omega = 4.0 * math.sin(0.7 * t)
            if tick == 100:
                vx = math.nan
                omega = math.inf
            assert _lib.tempo_sim_physics_step(sim, vx, vy, omega, out) == 1
            chassis.step(vx, vy, omega, h, DT, LAG_S, CLAMP_MPS2)
            x += chassis.vx * DT
            y += chassis.vy * DT
            h += chassis.omega * DT
            assert out[0] == pytest.approx(x, abs=1e-12), tick
            assert out[1] == pytest.approx(y, abs=1e-12), tick
            assert out[2] == pytest.approx(h, abs=1e-12), tick
    finally:
        _lib.tempo_sim_physics_free(sim)
