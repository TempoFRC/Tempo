"""Composer.preplan_ahead() plans upcoming units while the robot drives the
current one. Identical multi-segment autos must drive the same path through
the native replanner with pre-generation enabled or disabled."""

from __future__ import annotations

import contextlib
import math

from .conftest import requires_native
from tempo import Alliance, Tempo
from tempo._geometry import _Point, _Pose
from tempo.config import TempoConfig
from tempo.types import FollowerGains, ReplanSettings, TrajectoryConstraints
from tempo.arrival import Arrival
from tempo.config import _ResolvedConfig

_PACK = (
    '[meta]\nname="P"\nyear=2026\nversion=1\n\n'
    '[field]\nlengthM=16.0\nwidthM=8.0\norigin="alwaysBlue"\nsymmetry="none"\n'
)

_VMAX, _AMAX = 4.0, 3.0


def _config() -> TempoConfig:
    return _ResolvedConfig(
        replan_settings=ReplanSettings.defaults(),
        constraints=TrajectoryConstraints(_VMAX, _AMAX, _AMAX),
        gains=FollowerGains.defaults(),
        robot_radius_m=0.3,
    )


@contextlib.contextmanager
def _facade():
    import tempo.tempo_facade as facade
    from tempo.game_pack import GamePack

    prev_cfg = facade.Tempo._active_config
    prev_pack = facade.Tempo._active_pack
    pack = GamePack.from_toml(_PACK)
    facade.Tempo._active_config = _config()
    facade.Tempo._active_pack = pack
    try:
        yield
    finally:
        facade.Tempo._active_config = prev_cfg
        facade.Tempo._active_pack = prev_pack
        pack.close()


def _route(preplan_ahead: int):
    """a four-leg, STOP-bounded route so every leg is its own planning unit."""
    return (Tempo.composer(_Pose(1.0, 4.0, 0.0))
            .origin_alliance(Alliance.BLUE)
            .preplan_ahead(preplan_ahead)
            .limits(TrajectoryConstraints(_VMAX, _AMAX, _AMAX))
                .arrival(Arrival.STOP)
            .to(_Point(4.0, 4.0))
            .to(_Point(7.0, 4.0))
            .to(_Point(10.0, 4.0))
            ._new_runtime_for_testing())


def _drive(auto) -> tuple:
    """Drive to completion by integrating commands; return (final_x, final_y, duration)."""
    pose = _Pose(1.0, 4.0, 0.0)
    t, tick = 0.0, 0.02
    try:
        while t <= 40.0 and not auto.is_complete(t):
            cmd = auto.tick(pose, t)
            if auto.phase in (auto.Phase.PRE_BLOCKING, auto.Phase.POST_BLOCKING):
                auto._drain_pending_blocking_commands()
                auto._notify_blocking_done(t)
                continue
            cos, sin = math.cos(pose.rotation().radians()), math.sin(pose.rotation().radians())
            pose = _Pose(
                pose.x + (cmd.vx * cos - cmd.vy * sin) * tick,
                pose.y + (cmd.vx * sin + cmd.vy * cos) * tick,
                pose.rotation().radians() + cmd.omega * tick,
            )
            t += tick
        return (pose.x, pose.y, t)
    finally:
        auto.cancel()


@requires_native
def test_preplan_is_transparent_to_driving() -> None:
    with _facade():
        off = _drive(_route(0))
        on = _drive(_route(2))

    assert math.hypot(off[0] - 10.0, off[1] - 4.0) < 0.15, "preplan-off missed target"
    assert math.hypot(on[0] - 10.0, on[1] - 4.0) < 0.15, "preplan-on missed target"
    # Pre-generation must not change where or how the robot drives.
    assert abs(off[0] - on[0]) < 0.05, "final X diverged with pre-generation on"
    assert abs(off[1] - on[1]) < 0.05, "final Y diverged with pre-generation on"
    assert abs(off[2] - on[2]) < 0.30, "duration diverged with pre-generation on"


@requires_native
def test_preplan_ahead_is_exposed_and_clamped() -> None:
    with _facade():
        assert _route(0).preplan_ahead() == 0
        assert _route(2).preplan_ahead() == 2
        assert _route(-5).preplan_ahead() == 0  # negative clamps to 0


@requires_native
def test_preplan_survives_many_units_ahead() -> None:
    with _facade():
        r = _drive(_route(10))  # deeper than the route is long, must be harmless
    assert math.hypot(r[0] - 10.0, r[1] - 4.0) < 0.15, "deep pre-generation broke the route"
