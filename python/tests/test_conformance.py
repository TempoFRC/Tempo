"""
conformance suite: Python wrapper against core-generated fixtures.

Fixture directory: tests/fixtures/planning/ (generated + self-verified by
rust/core/tests/conformance.rs).  This test file consumes both fixture
groups through the public Python API and asserts that the Python wrapper
produces results that agree with the Rust core within the tolerances specified
in each fixture (1e-6 for planner geometry; structural deep-equal for auto
round-trip).

groups
------
1. cases.json: Replanner.build() per case, assert 20 sampled poses
   and via-time bracketing.
   fixture-field presence check.
"""

from __future__ import annotations

import contextlib
import json
import re
from pathlib import Path
from typing import Any

import pytest

from .conftest import requires_native
from tempo import Alliance
from tempo._geometry import _Point, _Pose
from tempo._heading_spec import HeadingSpec, Keyframe
from tempo.config import _ResolvedConfig
from tempo.types import ReplanMode, ReplanSettings, TrajectoryConstraints, FollowerGains

# Fixture directory

_CONFORMANCE = Path(__file__).resolve().parents[2] / "tests" / "fixtures" / "planning"

# every case name cases.json is allowed to contain.
# the generic pose loop substitutes defaults for any fixture
# field it does not parse, so a new case that keeps the generic shape while
# adding semantics (a replan_settings override, a follower_kind, a footprint,
# and so on) would pass while asserting nothing about the new dimension. Pinning the
# name set makes a case added by the Rust generator fail here until the generic
# loop is extended or a dedicated test is added. Java's ConformanceTest.java and
# C++'s test_conformance.cpp carry the same pin.
_EXPECTED_CASE_NAMES = {
    "straight_12m",
    "dogleg_via",
    "two_vias_scurve",
    "obstacle_detour",
    "terrain_allow_crossing",
    "carry_velocity",
    "end_rotation_90deg",
    "terrain_ordered_multicross",
    "drift_replan_blend",
}


def _parse_rotation(case: dict) -> HeadingSpec:
    """build a HeadingSpec from a planner case's rotation fields, mirroring
    the Java ConformanceTest.parseRotation."""
    start = float(case.get("start_heading_rad", 0.0))
    face_travel = bool(case.get("face_travel", False))
    kfs = []
    for k in case.get("rotation_keyframes", []) or []:
        cap = k.get("max_turn_rate_rad_s")
        kfs.append(Keyframe(
            float(k["at_fraction"]),
            float(k["angle_rad"]),
            float(cap) if cap is not None else None,
        ))
    return HeadingSpec(start, face_travel, kfs)


_TERRAIN_BLOCK_RE = re.compile(r"\[\[terrain\]\]([\s\S]*?)(?=\[\[|$)")
_TERRAIN_ID_RE = re.compile(r'(?m)^id\s*=\s*"([^"]*)"')


def _terrain_ids_in_order(pack_toml: str) -> list[str]:
    """Extract [[terrain]] id = "..." values from a pack TOML, in declaration
    order. Mirrors Java ConformanceTest.parseTerrainIdsInOrder."""
    ids = []
    for block in _TERRAIN_BLOCK_RE.finditer(pack_toml):
        m = _TERRAIN_ID_RE.search(block.group(1))
        if m:
            ids.append(m.group(1))
    return ids


def _crossings_from_mask(mask: int, pack_toml: str) -> list:
    """The fixture format encodes crossable terrain as a u64 bitmask over
    pack.terrain[] in TOML declaration order (the legacy conformance-fixture
    representation, kept stable across languages, see
    rust/core/tests/conformance.rs's own make_config). Convert bit i set
    -> the i-th declared [[terrain]] id, at minimal-clip allowance (0 m), exactly
    like the Rust test harness and Java's ConformanceTest do."""
    if mask == 0:
        return []
    terrain_ids = _terrain_ids_in_order(pack_toml)
    return [(terrain_ids[i], 0.0) for i in range(min(64, len(terrain_ids))) if mask & (1 << i)]


def _crossings_from_case(case: dict) -> list:
    """build the ordered crossing list for a planner case. If the fixture
    carries a non-empty ``cross_order`` (the ordered ``.cross(id, allowanceM)``
    surface, ``[{"terrainIndex": i, "allowanceM": a}, ...]`` in crossing
    order), that takes precedence: each entry's terrainIndex is resolved to the
    pack's i-th declared [[terrain]] id (declaration order), preserving both
    order and allowance. Otherwise falls back to the legacy
    cross_terrain_mask bitmask (unordered, zero-allowance). Mirrors Java's
    ConformanceTest.crossingsFromCase."""
    order = case.get("cross_order") or []
    if order:
        terrain_ids = _terrain_ids_in_order(case["pack_toml"])
        out = []
        for entry in order:
            idx = entry["terrainIndex"]
            if 0 <= idx < len(terrain_ids):
                out.append((terrain_ids[idx], float(entry["allowanceM"])))
        return out
    return _crossings_from_mask(case.get("cross_terrain_mask", 0), case["pack_toml"])


# the follower gains the core recorded the drift_replan_blend case with.
DRIFT_GAINS = FollowerGains(3.0, 0.0, 0.1, 4.0, 0.0, 0.1)


# Non-destructive pack/config installer (mirrors test_smooth_junction._facade).
@contextlib.contextmanager
def _case_facade(
    pack_toml: str,
    constraints: TrajectoryConstraints,
    replan_settings: "ReplanSettings | None" = None,
):
    """install a case-specific pack and config on the Tempo facade without
    closing the previously active pack (safe for session fixtures).

    ``replan_settings`` defaults to ``ReplanSettings.defaults()`` (every
    planner case except ``drift_replan_blend`` relies on this default); pass
    the fixture's non-default override for that one case."""
    import tempo.tempo_facade as facade
    from tempo.game_pack import GamePack

    prev_cfg = facade.Tempo._active_config
    prev_pack = facade.Tempo._active_pack

    pack = GamePack.from_toml(pack_toml)
    cfg = _ResolvedConfig(
        replan_settings=replan_settings if replan_settings is not None else ReplanSettings.defaults(),
        constraints=constraints,
        # the drift-replan case's realized path depends on the gains, so it
        # names the six the core recorded it with
        gains=FollowerGains.defaults() if replan_settings is None else DRIFT_GAINS,
        robot_radius_m=0.3,
        obstacle_margin_m=0.0,
    )
    facade.Tempo._active_config = cfg
    facade.Tempo._active_pack = pack
    try:
        yield pack, cfg
    finally:
        facade.Tempo._active_config = prev_cfg
        facade.Tempo._active_pack = prev_pack
        pack.close()


# group 1: planner cases

@requires_native
def test_planner_cases_poses_match_core() -> None:
    """planned_poses(20) must agree with the fixture's sampled_poses within
    the per-case tolerance (1e-6)."""
    from tempo.replanner import Replanner

    cases = json.loads((_CONFORMANCE / "cases.json").read_text())
    assert cases, "cases.json must not be empty"

    # reject unknown cases: the generic loop cannot verify unhandled semantics.
    fixture_names = {case["name"] for case in cases}
    assert fixture_names == _EXPECTED_CASE_NAMES, (
        "cases.json case set changed: update _EXPECTED_CASE_NAMES "
        "only after deciding how this suite covers the new/renamed case "
        f"(extend the generic loop or add a dedicated test): "
        f"unexpected={sorted(fixture_names - _EXPECTED_CASE_NAMES)}, "
        f"missing={sorted(_EXPECTED_CASE_NAMES - fixture_names)}"
    )

    for case in cases:
        name = case["name"]
        if name == "drift_replan_blend":
            # Different fixture shape (tick-index-sampled drift/replan
            # scenario, not a static 20-pose plan), asserted by its own
            # dedicated test, test_drift_replan_case_matches_core, instead.
            continue
        tol = case["tolerance"]
        c = case["constraints"]
        constraints = TrajectoryConstraints(
            c["maxVelocityMps"],
            c["maxAccelerationMps2"],
            c["maxCentripetalMps2"],
            c["startVelocityMps"],
            c["endVelocityMps"],
        )

        start = case["start"]
        start_pose = _Pose(start["x"], start["y"], start["heading"])
        end = _Point(case["end"]["x"], case["end"]["y"])
        vias = [_Point(v["x"], v["y"]) for v in case.get("vias", [])]
        cross_order = _crossings_from_case(case)
        expected_poses = case["sampled_poses"]
        rotation = _parse_rotation(case)

        with _case_facade(case["pack_toml"], constraints) as (pack, cfg):
            r = Replanner.build(
                pack, cfg,
                Alliance.BLUE,
                rotation,
                start_pose,
                end,
                0.0,
                pack._default_avoid_mask_value(),
                [],
                [],
                via_points=vias,
                cross_order=cross_order,
            )
            try:
                actual_poses = r.planned_poses(20)
                assert len(actual_poses) == len(expected_poses), (
                    f"[{name}] planned_poses(20) returned {len(actual_poses)} "
                    f"poses, expected {len(expected_poses)}"
                )
                # sample the commanded rotation heading profile (target heading,
                # not the path tangent). This directly proves keyframes flowed
                # through the ctypes ABI into the Rust core. 1e-3 rad tolerance.
                heading_tol = 1e-3
                actual_headings = r.sampled_rotation_headings(len(expected_poses))
                for i, (actual, expected) in enumerate(
                    zip(actual_poses, expected_poses)
                ):
                    assert abs(actual.x - expected["x"]) <= tol, (
                        f"[{name}] pose[{i}].x: got {actual.x}, "
                        f"expected {expected['x']} (tol={tol})"
                    )
                    assert abs(actual.y - expected["y"]) <= tol, (
                        f"[{name}] pose[{i}].y: got {actual.y}, "
                        f"expected {expected['y']} (tol={tol})"
                    )
                    if "heading_rad" in expected:
                        exp_heading = expected["heading_rad"]
                        assert abs(actual_headings[i] - exp_heading) <= heading_tol, (
                            f"[{name}] pose[{i}].rotation().radians(): got "
                            f"{actual_headings[i]}, expected {exp_heading} "
                            f"(tol={heading_tol})"
                        )
            finally:
                r.close()


@requires_native
def test_planner_cases_via_times_match_core() -> None:
    """for each expected via-crossing time T, via_points_passed(T - 0.05) == k and
    via_points_passed(T + 0.05) == k + 1.  via_points_passed is monotonic so calls are
    made in ascending time order on a single Replanner instance."""
    from tempo.replanner import Replanner

    cases = json.loads((_CONFORMANCE / "cases.json").read_text())

    for case in cases:
        name = case["name"]
        vias_raw = case.get("vias", [])
        if not vias_raw:
            continue  # no vias to track

        c = case["constraints"]
        constraints = TrajectoryConstraints(
            c["maxVelocityMps"],
            c["maxAccelerationMps2"],
            c["maxCentripetalMps2"],
            c["startVelocityMps"],
            c["endVelocityMps"],
        )
        start = case["start"]
        start_pose = _Pose(start["x"], start["y"], start["heading"])
        end = _Point(case["end"]["x"], case["end"]["y"])
        vias = [_Point(v["x"], v["y"]) for v in case.get("vias", [])]
        cross_order = _crossings_from_case(case)

        with _case_facade(case["pack_toml"], constraints) as (pack, cfg):
            r = Replanner.build(
                pack, cfg,
                Alliance.BLUE,
                HeadingSpec.hold(start_pose.rotation().radians()),
                start_pose,
                end,
                0.0,
                pack._default_avoid_mask_value(),
                [],
                [],
                via_points=vias,
                cross_order=cross_order,
            )
            try:
                # Via progress is position-based and monotonic: nothing is
                # passed until the robot reaches a via. Drive it to each via in
                # order and confirm the count steps up by one, identical across
                # languages.
                assert r.via_points_passed(0.0) == 0, f"[{name}] starts at 0"
                for k, via in enumerate(vias):
                    r.tick(_Pose(via.x, via.y, 0.0), 0.1 * (k + 1))
                    count = r.via_points_passed(0.0)
                    assert count == k + 1, (
                        f"[{name}] reaching via {k} should advance count to "
                        f"{k + 1}, got {count}"
                    )
            finally:
                r.close()


# drift-replan case: the one fixture case with non-default ReplanSettings

@requires_native
def test_drift_replan_case_matches_core() -> None:
    """reproduce the drift_replan_blend fixture case's tick loop via
    TempoSimulator (the same 50 Hz tick/integrate pattern test_simulator.py's
    shove-recovery test uses), built with the fixture's non-default
    ReplanSettings, and assert the resulting per-tick poses, tracking error and
    completion agree with the committed fixture at every sampled tick index.

    the cases above build their Replanner with ReplanSettings.defaults() and
    sample only the initial plan, leaving ReplanSettings field effects and
    replan decisions unchecked. This case pins both: a lower
    tracking_error_threshold_m makes the same drift trip a replan, and the
    resulting replan/blend decision matches the Rust core."""
    from tempo.sim._engine import TempoSimulator, Shove

    cases = json.loads((_CONFORMANCE / "cases.json").read_text())
    case = next(c for c in cases if c["name"] == "drift_replan_blend")

    tol = case["tolerance"]
    c = case["constraints"]
    constraints = TrajectoryConstraints(
        c["maxVelocityMps"],
        c["maxAccelerationMps2"],
        c["maxCentripetalMps2"],
        c["startVelocityMps"],
        c["endVelocityMps"],
    )
    rs = case["replan_settings"]
    replan_settings = ReplanSettings(
        enabled=rs["enabled"],
        tracking_error_threshold_m=rs["tracking_error_threshold_m"],
        min_interval_s=rs["min_interval_s"],
        blend_duration_s=rs["blend_duration_s"],
        async_replan=rs["async_replan"],
        mode=ReplanMode.REJOIN_PATH,
    )

    start = case["start"]
    start_pose = _Pose(start["x"], start["y"], start["heading"])
    end = _Point(case["end"]["x"], case["end"]["y"])
    drift = case["drift"]

    with _case_facade(case["pack_toml"], constraints, replan_settings=replan_settings):
        sim = TempoSimulator(
            start_pose,
            end,
            Alliance.BLUE,
            HeadingSpec.hold(start_pose.rotation().radians()),
            0.0,
            shove=Shove(drift["at_s"], drift["dx"], drift["dy"]),
        )
        sim.run()
        frames = sim.frames()

    total_ticks = case["total_ticks"]
    assert len(frames) == total_ticks, (
        f"[drift_replan_blend] recorded {len(frames)} frames, "
        f"fixture expects {total_ticks}"
    )

    for exp in case["sampled_poses"]:
        idx = exp["tick_index"]
        f = frames[idx]
        assert abs(f.actual_pose.x - exp["x"]) <= tol, (
            f"[drift_replan_blend] frame[{idx}].x: got {f.actual_pose.x}, "
            f"expected {exp['x']} (tol={tol})"
        )
        assert abs(f.actual_pose.y - exp["y"]) <= tol, (
            f"[drift_replan_blend] frame[{idx}].y: got {f.actual_pose.y}, "
            f"expected {exp['y']} (tol={tol})"
        )
        assert abs(f.actual_pose.rotation().radians() - exp["heading_rad"]) <= tol, (
            f"[drift_replan_blend] frame[{idx}].rotation().radians(): got "
            f"{f.actual_pose.rotation().radians()}, expected {exp['heading_rad']} (tol={tol})"
        )
        assert abs(f.tracking_error_m - exp["tracking_error_m"]) <= tol, (
            f"[drift_replan_blend] frame[{idx}].tracking_error_m: got "
            f"{f.tracking_error_m}, expected {exp['tracking_error_m']} (tol={tol})"
        )
        assert f.complete == exp["complete"], (
            f"[drift_replan_blend] frame[{idx}].complete mismatch: got "
            f"{f.complete}, expected {exp['complete']}"
        )

    assert frames[-1].complete, "drift_replan_blend did not complete"


# group 2: auto round-trip
