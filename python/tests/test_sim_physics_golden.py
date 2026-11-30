"""pins the shared sim-physics session against the Rust golden trace
(sim_physics.rs, golden_trace_for_cross_binding_pins): a mismatch means this
binding is no longer stepping the core integrator. The same constants are
pinned in the Java and C++ suites; regenerate all four together with
``cargo run -p tempo-core --example golden_sim_trace``, or none of them."""

from __future__ import annotations

import ctypes

import pytest

from tempo._native import _lib

GOLDEN = [
    (1.00165723505793025, 2.00186857896494041, 0.500514455242757283, 0.0186015685958026353),
    (1.00183309477598792, 2.00978226351195000, 0.500371451515066679, 0.0379864019616324156),
    (1.00831637420474785, 2.01270013248708191, 0.499300825671771309, 0.0593154145894334156),
]

COMMANDS = [(1.0, 0.5, 0.25), (1.0, 0.5, 0.25), (2.0, -0.5, -0.25)]


def test_reported_trace_matches_the_rust_golden():
    sim = _lib.tempo_sim_physics_new(
        1.0, 2.0, 0.5, 0.02, 0.10, 6.0, 0.002, 0.001, 0.002, 42)
    assert sim
    try:
        out = (ctypes.c_double * 8)()
        for i, (vx, vy, omega) in enumerate(COMMANDS):
            assert _lib.tempo_sim_physics_step(sim, vx, vy, omega, out) == 1
            assert out[3] == pytest.approx(GOLDEN[i][0], abs=1e-12)
            assert out[4] == pytest.approx(GOLDEN[i][1], abs=1e-12)
            assert out[5] == pytest.approx(GOLDEN[i][2], abs=1e-12)
            assert out[6] == pytest.approx(GOLDEN[i][3], abs=1e-12)
    finally:
        _lib.tempo_sim_physics_free(sim)


def test_invalid_parameters_return_null():
    assert not _lib.tempo_sim_physics_new(
        1.0, 2.0, 0.5, 0.02, -1.0, 0.0, 0.0, 0.0, 0.0, 42)
