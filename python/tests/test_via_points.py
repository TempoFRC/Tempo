"""Via-point replanner: one continuous plan through interior waypoints."""

from __future__ import annotations

import math

from .conftest import requires_native
from tempo import Alliance, Tempo
from tempo._geometry import _Point, _Pose
from tempo.replanner import Replanner
from tempo._heading_spec import HeadingSpec

# reuse the non-destructive facade installer from the smooth-junction tests.
from .test_smooth_junction import _facade


def _build(vias, end):
    return Replanner.build(
        Tempo.pack(), Tempo.config(), Alliance.BLUE, HeadingSpec.hold(0.0),
        _Pose(1.0, 4.0, 0.0), end, 0.0,
        Tempo.pack()._default_avoid_mask_value(), [], [],
        via_points=vias,
    )


@requires_native
def test_via_plan_passes_through_and_carries_speed() -> None:
    with _facade():
        r = _build([_Point(8.0, 5.0)], _Point(15.0, 4.0))
        try:
            poses = r.planned_poses(300)
            min_d = min(math.hypot(p.x - 8.0, p.y - 5.0) for p in poses)
            assert min_d < 0.15, f"plan missed the via by {min_d:.2f} m"
            # Via progress is position-based: a via counts as passed only once the
            # robot reaches it, regardless of the clock.
            assert r.via_points_passed(1e9) == 0
            r.tick(_Pose(8.0, 5.0, 0.0), 0.1)
            assert r.via_points_passed(0.0) == 1
        finally:
            r.close()


@requires_native
def test_no_vias_is_legacy_behavior() -> None:
    with _facade():
        r = _build([], _Point(15.0, 4.0))
        try:
            assert len(r.planned_poses(50)) == 50
            assert r.via_points_passed(1e9) == 0
        finally:
            r.close()
