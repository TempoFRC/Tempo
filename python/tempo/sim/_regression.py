"""
Auto-regression helpers: turn the deterministic :class:`TempoSimulator` into a
CI guardrail. Assert that a path completes within a time/error/end-distance
budget, so a broken auto fails a pytest run instead of a match.

Example (pytest)::

    from wpimath.geometry import Pose2d, Rotation2d, Translation2d
    from tempo.sim._regression import assert_path
    from tempo import Alliance

    def test_left_two_piece_is_fast_and_accurate():
        assert_path(
            Pose2d(2.0, 5.0, Rotation2d(0.0)), Translation2d(8.5, 5.0), Alliance.BLUE,
            max_duration_s=4.0,
            max_tracking_error_m=0.15,
            end_within_m=0.10,
        )

runs are deterministic when ``drift_stdev_per_tick_m`` is 0 (the default), so the
thresholds are stable across machines and CI.
"""

from __future__ import annotations

import math
from typing import Any, Optional

from ..types import TempoException
from .._geometry import _Pose, as_point, as_pose
from ..alliance import Alliance
from .._heading_spec import HeadingSpec
from ._engine import TempoSimulator


def assert_path(
    start_pose: Any,
    end_point: Any,
    alliance: Alliance,
    *,
    max_duration_s: Optional[float] = None,
    max_tracking_error_m: Optional[float] = None,
    end_within_m: Optional[float] = None,
    rotation: Optional[object] = None,
    drift_stdev_per_tick_m: float = 0.0,
) -> TempoSimulator:
    """Simulate ``start_pose`` -> ``end_point`` and assert it meets the given
    budget. Raises :class:`AssertionError` with a descriptive message on any
    breach; returns the completed :class:`TempoSimulator` for further inspection.

    only the thresholds given are checked. The path must always complete; a
    "no path found" or a timeout is always a failure.
    """
    start_pose = as_pose(start_pose, "start pose")
    end_point = as_point(end_point, "end point")
    sim = TempoSimulator(
        start_pose, end_point, alliance,
        rotation if rotation is not None else HeadingSpec.hold(start_pose.heading_rad),
        drift_stdev_per_tick_m,
    )
    try:
        sim.run()
    except TempoException as e:
        # a planning failure (no route to the target) is a regression failure,
        # surfaced as a clean AssertionError rather than a raw TempoException.
        raise AssertionError(
            f"path {_p(start_pose)} -> {_p(end_point)} did not complete "
            f"(no path found): {e}"
        ) from e

    frames = sim.frames()
    if not frames or not frames[-1].complete:
        raise AssertionError(
            f"path {_p(start_pose)} -> {_p(end_point)} did not complete "
            f"(hit the 30 s safety cap)"
        )

    if max_duration_s is not None and sim.duration_s() > max_duration_s:
        raise AssertionError(
            f"path took {sim.duration_s():.2f} s, budget was {max_duration_s:.2f} s"
        )

    if max_tracking_error_m is not None and sim.max_tracking_error_m() > max_tracking_error_m:
        raise AssertionError(
            f"peak tracking error {sim.max_tracking_error_m():.3f} m exceeded "
            f"budget {max_tracking_error_m:.3f} m"
        )

    if end_within_m is not None:
        final = sim.final_pose()
        dist = math.hypot(final.x_m - end_point.x_m, final.y_m - end_point.y_m)
        if dist > end_within_m:
            raise AssertionError(
                f"ended {dist:.3f} m from target, budget was {end_within_m:.3f} m"
            )

    return sim


def _p(p) -> str:
    if isinstance(p, _Pose):
        return f"({p.x_m:.2f}, {p.y_m:.2f})"
    return f"({p.x_m:.2f}, {p.y_m:.2f})"
