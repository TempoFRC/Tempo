"""Per-leg curve geometry through the native Composer runtime."""

import pytest

from tempo import Alliance, Composer, CurveStyle, ReplanSettings, TrajectoryConstraints
from tempo._geometry import _Pose

from .conftest import requires_native


@requires_native
def test_straight_middle_leg_keeps_smooth_neighbors(minimal_pack):
    start = _Pose(2, 2, 0)
    route = (Composer.start_at(start)
             .origin_alliance(Alliance.BLUE).preplan_ahead(0)
             .limits(TrajectoryConstraints(3, 2, 2, 0, 0))
             .replanning(ReplanSettings.defaults().disabled())
             .to(6, 2)
             .to(6, 6).curve(CurveStyle.STRAIGHT)
             .to(10, 6).curve(CurveStyle.SMOOTH))
    auto = route._new_runtime_for_testing()
    try:
        auto.warm()
        poses = auto._planned_poses(2000)
        assert len(poses) == 2000
        assert min(p.y_m for p in poses) < 1.9
        assert max(p.y_m for p in poses) > 6.1
        straight = [p for p in poses if 2.1 < p.y_m < 5.9]
        assert len(straight) > 100
        assert all(p.x_m == pytest.approx(6, abs=1e-9) for p in straight)
        assert poses[-1].x_m == pytest.approx(10)
        assert poses[-1].y_m == pytest.approx(6)
    finally:
        auto.close()
