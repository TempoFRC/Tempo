"""
tests for the offline TempoSimulator. Requires the native library and a pack.
"""

from __future__ import annotations

import math

import pytest

from tempo._geometry import _Pose, _Point
from tempo.alliance import Alliance
from tempo.sim._engine import TempoSimulator
from tempo.sim._engine import Shove
from tempo._mirroring import flip
from .conftest import requires_native


@requires_native
def test_simulator_runs_and_converges(tempo_pack):
    start = _Pose(2.0, 5.0, 0.0)
    end = _Point(10.0, 5.0)
    sim = TempoSimulator(start, end, Alliance.BLUE)
    sim.run()

    frames = sim.frames()
    assert len(frames) > 1
    assert sim.duration_s() > 0.0
    assert frames[-1].complete is True

    # final pose lands near the target (no drift -> tight convergence).
    final = sim.final_pose()
    assert abs(final.x - end.x) < 0.5
    assert abs(final.y - end.y) < 0.5


@requires_native
def test_a_red_run_from_the_flipped_start_arrives_at_the_mirrored_end(tempo_pack):
    """the red run starts at the blue start turned half a turn about the field
    center, facing pi, so it arrives only if the chassis turns each
    robot-relative command into the field frame at the live heading. Mirrors
    Java's AllianceFlipE2ETest.mirroredEndPointIsSymmetricAboutFieldCenter."""
    center = tempo_pack._center()
    red_start = flip(_Pose(1.5, 4.03, 0.0), center)
    red_end = flip(_Point(3.3, 4.03), center)
    assert abs(red_start.rotation().radians()) == pytest.approx(math.pi)
    sim = TempoSimulator(red_start, red_end, Alliance.RED)
    sim.run()
    final = sim.final_pose()
    miss = math.hypot(final.x - red_end.x, final.y - red_end.y)
    assert miss < 0.15, f"the red run ended {miss} m from the mirrored end"


@requires_native
def test_simulator_writes_csv(tempo_pack, tmp_path):
    sim = TempoSimulator(_Pose(2.0, 5.0, 0.0), _Point(10.0, 5.0), Alliance.BLUE)
    sim.run()
    out = tmp_path / "sim.csv"
    sim.write_csv(out)
    lines = out.read_text(encoding="utf-8").splitlines()
    assert lines[0].startswith("time_s,actual_x,actual_y")
    assert len(lines) == len(sim.frames()) + 1  # header + one row per frame


@requires_native
def test_replanner_recovers_from_mid_run_shove(tempo_pack):
    # replanner shove recovery (Python half). Canonical scenario shared
    # with the Rust core test and the Java/C++ wrapper tests: BLUE, straight
    # cross-field run, 1.2 m sideways kick at t=1.2s. Keep all four in sync.
    start = _Pose(2.0, 5.0, 0.0)
    end = _Point(10.0, 5.0)
    sim = TempoSimulator(
        start, end, Alliance.BLUE,
        shove=Shove(at_time_s=1.2, dx_m=0.0, dy_m=1.2),
    )
    sim.run()

    frames = sim.frames()
    assert frames, "no frames recorded"

    last = frames[-1]
    assert last.complete is True, "did not complete before the safety cap"
    assert sim.duration_s() < 12.0, f"took too long: {sim.duration_s()}s"

    # the 1.2 m kick must register as a real tracking-error spike.
    assert sim.max_tracking_error_m() > 0.5, (
        f"shove never registered (max err {sim.max_tracking_error_m()}m)"
    )

    # ...and the robot must re-converge and arrive on target.
    final_dist = math.hypot(last.actual_pose.x - end.x, last.actual_pose.y - end.y)
    assert final_dist < 0.15, f"final pose {final_dist}m from target"
    assert last.tracking_error_m < 0.15, f"did not re-converge: {last.tracking_error_m}m"


@requires_native
def test_simulator_drift_increases_tracking_error(tempo_pack):
    clean = TempoSimulator(_Pose(2.0, 5.0, 0.0), _Point(10.0, 5.0), Alliance.BLUE)
    clean.run()
    drifty = TempoSimulator(
        _Pose(2.0, 5.0, 0.0), _Point(10.0, 5.0), Alliance.BLUE,
        drift_stdev_per_tick_m=0.02,
    )
    drifty.run()
    assert drifty.max_tracking_error_m() > clean.max_tracking_error_m()
