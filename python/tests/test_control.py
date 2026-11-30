"""standard and custom controllers drive a point-mass through the native sequencer."""

from __future__ import annotations

import math

import pytest

from tempo import Alliance, Control, Tempo
from tempo._geometry import _Point, _Pose
from tempo.config import TempoConfig
from tempo.tempo_auto import TempoAuto
from tempo.types import FollowerGains, ReplanSettings, TrajectoryConstraints
from tempo._geometry import _Speeds
from tempo.game_pack import GamePack
from tempo.config import _ResolvedConfig

from .conftest import _resolved_segments

_PACK = (
    '[meta]\nname="FollowTest"\nyear=2026\nschemaVersion=1\ntempoVersion="^1.0"\n\n'
    '[field]\nlengthM=20.0\nwidthM=20.0\norigin="alwaysBlue"\n\n'
    '[mirroring.alliance]\nstrategy="centerRotate"\nfieldCenterM=[10.0,10.0]\n\n'
    '[mirroring.naming]\nallianceSwaps=[]\nsymmetrySwaps=[]\n'
)

_START = _Pose(5.0, 10.0, 0.0)
_TARGET = _Point(13.0, 10.0)
_TICK_S = 0.02
_SAFETY_MAX_S = 30.0


def _config() -> TempoConfig:
    return _ResolvedConfig(
        replan_settings=ReplanSettings.defaults(),
        constraints=TrajectoryConstraints(5.0, 6.0, 7.0, 0.0, 0.0),
        gains=FollowerGains.defaults(),
        robot_radius_m=0.2,
    )


def _setup() -> None:
    Tempo.use_game_pack_for_testing(GamePack.from_toml(_PACK))
    Tempo.configure(_config())


def _run(auto: TempoAuto, tolerance_m: float):
    """Drive the auto with a holonomic point-mass, replicating the wrapper's
    blocking-phase advance and tolerance-based segment completion (so
    time-insensitive followers, which never clock-complete, can finish)."""
    pose = _START
    t = 0.0
    while not auto.is_complete(t) and t < _SAFETY_MAX_S:
        cmd = auto.tick(pose, t)
        auto._drain_pending_schedule_commands()

        phase = auto.phase
        if phase in (TempoAuto.Phase.PRE_BLOCKING, TempoAuto.Phase.POST_BLOCKING):
            auto._drain_pending_blocking_commands()
            auto._notify_blocking_done(t)
        elif phase == TempoAuto.Phase.DRIVING:
            spec = auto._current_segment_spec()
            if spec is not None:
                d = math.hypot(pose.x - spec.target.x, pose.y - spec.target.y)
                if d <= tolerance_m:
                    auto._notify_segment_arrived_by_tolerance(t)

        cos, sin = math.cos(pose.rotation().radians()), math.sin(pose.rotation().radians())
        fvx = cmd.vx * cos - cmd.vy * sin
        fvy = cmd.vx * sin + cmd.vy * cos
        pose = _Pose(pose.x + fvx * _TICK_S, pose.y + fvy * _TICK_S,
                      pose.rotation().radians() + cmd.omega * _TICK_S)
        t += _TICK_S
    return pose, t


def _dist_to_target(p: _Pose) -> float:
    return math.hypot(p.x - _TARGET.x, p.y - _TARGET.y)


# Tank behavior is inferred from the configured drivetrain.


def _tank_config() -> TempoConfig:
    return _ResolvedConfig(
        replan_settings=ReplanSettings.defaults(),
        constraints=TrajectoryConstraints(4.5, 5.0, 6.0, 0.0, 0.0),
        gains=FollowerGains.defaults(),
        robot_radius_m=0.2,
        drivetrain_type="differential",
        track_width_m=0.6,
    )


def test_standard_resolves_against_the_configured_drivetrain(monkeypatch) -> None:
    try:
        standard = Control.standard()
        filtered = standard.then_filter(lambda speeds: speeds)
        monkeypatch.setattr(Tempo, "_active_config", _config())
        assert standard.resolved_base is Control.Base.TRAJECTORY
        monkeypatch.setattr(Tempo, "_active_config", _tank_config())
        assert standard.resolved_base is Control.Base.DIFFERENTIAL
        assert filtered.resolved_base is Control.Base.DIFFERENTIAL
        assert standard._kind_code == 2
    finally:
        Tempo.reset_for_testing()


def test_standard_is_the_only_builtin_factory() -> None:
    factories = {name for name, value in Control.__dict__.items()
                 if isinstance(value, staticmethod) and not name.startswith("_")}
    assert factories == {"standard", "custom"}
    for invalid in (None, 1, "controller"):
        with pytest.raises(TypeError):
            Control.custom(invalid)
        with pytest.raises(TypeError):
            Control.standard().then_filter(invalid)


@pytest.mark.parametrize("filtered", [False, True])
def test_hooks_remain_exempt_and_native_braking_steps_from_their_output(filtered):
    from tempo import Composer
    from tempo._geometry import out_speeds
    _setup()
    calls = 0

    def output(suggested):
        nonlocal calls
        calls += 1
        return out_speeds(_Speeds(2, 0, 0)) if calls == 1 else suggested

    control = (Control.standard().then_filter(output) if filtered
               else Control.custom(lambda ctx: output(ctx.suggested)))
    auto = None
    try:
        route = (Composer.start_at(_START).limits(1, 1, 1).to(_TARGET)
                 .control(control).end_when(lambda: calls > 0))
        auto = route._new_runtime_for_testing()
        assert auto._tick(_START, 0.0).vx_mps == pytest.approx(2.0, abs=1e-9)
        assert auto._tick(_START, _TICK_S).vx_mps == pytest.approx(1.98, abs=1e-9)
        assert calls == 1
    finally:
        if auto is not None:
            auto.close()
        Tempo.reset_for_testing()


def test_composer_stores_per_segment_follow_mode() -> None:
    _setup()
    try:
        auto = (
            Tempo.composer(_START)
            .origin_alliance(Alliance.NEUTRAL)
            .control(Control.standard()).to(_Point(9.0, 10.0))
            .to(_TARGET).control(Control.custom(lambda ctx: ctx.suggested))
            ._new_runtime_for_testing()
        )
        segs = auto._segments_view()
        assert segs[0].follow_mode.base == Control.Base.TRAJECTORY
        assert not segs[0].follow_mode._has_hook
        assert segs[1].follow_mode.base == Control.Base.TRAJECTORY
        assert segs[1].follow_mode._has_hook
    finally:
        Tempo.reset_for_testing()


def test_heading_coupled_laws_have_no_determinate_end_heading() -> None:
    """RAMSETE puts the chassis on the path tangent and never reads the
    segment's rotation profile, so there is no authored heading for an arrival check
    to be "within": asking for one parks the robot short of its target forever.
    Holonomic standard control does track the baked profile, so it keeps the gate."""
    _setup()
    try:
        for coupled in (Control.Base.DIFFERENTIAL,):
            auto = _driving_leg(Control._of_base(coupled, 2.0, 0.6))
            assert auto._current_target_heading_rad() is None, (
                f"{coupled} faces where it drives; it has no end heading to be within")
            auto.close()
        for tracked in (Control.Base.TRAJECTORY,):
            auto = _driving_leg(Control._of_base(tracked, 0.5))
            assert auto._current_target_heading_rad() == pytest.approx(0.0), (
                f"{tracked} tracks the baked heading profile; the gate must stay")
            auto.close()
    finally:
        Tempo.reset_for_testing()


def test_arrival_gate_ignores_heading_only_for_heading_coupled_laws() -> None:
    """the same rule seen through the arrival predicate the robot runs."""
    _setup()
    try:
        on_target_turned = _Pose(_TARGET.x, _TARGET.y, math.radians(-20.0))
        trans_tol = Tempo.config().default_translation_tolerance_m
        rot_tol = Tempo.config().default_rotation_tolerance_rad

        differential = _driving_leg(Control._of_base(Control.Base.DIFFERENTIAL, 2.0, 0.6))
        assert differential._arrived_by_tolerance(on_target_turned, trans_tol, rot_tol), (
            "a RAMSETE leg on its target has arrived; its heading is the tangent")
        differential.close()

        trajectory = _driving_leg(Control.standard())
        assert not trajectory._arrived_by_tolerance(on_target_turned, trans_tol, rot_tol), (
            "a trajectory leg still has to finish its rotation")
        trajectory.close()
    finally:
        Tempo.reset_for_testing()


def _driving_leg(control) -> TempoAuto:
    """build a one-leg route on ``control`` and tick it into DRIVING, so the segment
    accessors have a current segment to answer about."""
    auto = (
        Tempo.composer(_START)
        .origin_alliance(Alliance.NEUTRAL)
        .control(control)
        .to(_TARGET)
        ._new_runtime_for_testing()
    )
    pose = _START
    for i in range(20):
        if auto.phase == TempoAuto.Phase.DRIVING:
            break
        auto.tick(pose, i * _TICK_S)
        auto._drain_pending_schedule_commands()
        if auto.phase in (TempoAuto.Phase.PRE_BLOCKING, TempoAuto.Phase.POST_BLOCKING):
            auto._drain_pending_blocking_commands()
            auto._notify_blocking_done(i * _TICK_S)
    assert auto.phase == TempoAuto.Phase.DRIVING, "leg should be driving by now"
    return auto


def test_standard_follower_reaches_target() -> None:
    _setup()
    try:
        auto = (
            Tempo.composer(_START)
            .origin_alliance(Alliance.NEUTRAL)
            .control(Control.standard())
            .to(_TARGET)
            ._new_runtime_for_testing()
        )
        pose, dur = _run(auto, 0.1)
        assert dur < _SAFETY_MAX_S, "custom control did not arrive by tolerance before the cap"
        assert _dist_to_target(pose) < 0.15, f"final off by {_dist_to_target(pose)}"
    finally:
        Tempo.reset_for_testing()


def test_custom_follower_is_invoked_and_drives() -> None:
    _setup()
    try:
        calls = {"n": 0}

        def follower(ctx):
            calls["n"] += 1
            kp = 3.0
            fvx = ctx.setpoint_vx_mps + kp * (ctx.setpoint_pose.x - ctx.robot_pose.x)
            fvy = ctx.setpoint_vy_mps + kp * (ctx.setpoint_pose.y - ctx.robot_pose.y)
            h = ctx.robot_pose.rotation().radians()
            rvx = fvx * math.cos(h) + fvy * math.sin(h)
            rvy = -fvx * math.sin(h) + fvy * math.cos(h)
            return _Speeds(rvx, rvy, 0.0)

        auto = (
            Tempo.composer(_START)
            .origin_alliance(Alliance.NEUTRAL)
            .control(Control.custom(follower))
            .to(_TARGET)
            ._new_runtime_for_testing()
        )
        pose, _ = _run(auto, 0.1)
        assert calls["n"] > 0, "the custom follower should have been invoked"
        assert _dist_to_target(pose) < 0.2, f"final off by {_dist_to_target(pose)}"
    finally:
        Tempo.reset_for_testing()


def test_filtered_follower_edits_builtin_and_reaches_target() -> None:
    _setup()
    try:
        calls = {"n": 0}

        def scale(speeds: _Speeds) -> _Speeds:
            calls["n"] += 1
            return _Speeds(speeds.vx * 0.8, speeds.vy * 0.8, speeds.omega)

        auto = (
            Tempo.composer(_START)
            .origin_alliance(Alliance.NEUTRAL)
            .control(Control.standard().then_filter(scale))
            .to(_TARGET)
            ._new_runtime_for_testing()
        )
        pose, _ = _run(auto, 0.1)
        assert calls["n"] > 0, "the filter should have run"
        assert _dist_to_target(pose) < 0.2, f"final off by {_dist_to_target(pose)}"
    finally:
        Tempo.reset_for_testing()


def test_slew_filtered_leg_stops_at_the_target() -> None:
    # the filter slews each component at 3 m/s^2, below the configured
    # acceleration limit, so the robot reaches the target too fast to stop
    # inside the 5 cm tolerance; the leg drives it back and ends where the
    # robot can stop
    _setup()
    try:
        assert Tempo.config().constraints.max_acceleration_mps2 > 3.0
        held = [0.0, 0.0]
        step = 3.0 * _TICK_S

        def slew(speeds: _Speeds) -> _Speeds:
            for i, wanted in enumerate((speeds.vx, speeds.vy)):
                held[i] += max(-step, min(step, wanted - held[i]))
            return _Speeds(held[0], held[1], speeds.omega)

        auto = (
            Tempo.composer(_START)
            .origin_alliance(Alliance.NEUTRAL)
            .control(Control.standard().then_filter(slew))
            .to(_TARGET)
            ._new_runtime_for_testing()
        )
        pose, t = _run(auto, 0.05)
        assert t < _SAFETY_MAX_S
        assert _dist_to_target(pose) <= 0.05 + 1e-9, f"final off by {_dist_to_target(pose)}"
    finally:
        Tempo.reset_for_testing()


def test_custom_leg_pushing_inside_its_tolerance_arrives_after_a_second() -> None:
    # the controller keeps commanding 1.5 m/s into a wall 2 cm short of the
    # target, inside the 5 cm tolerance: too fast to stop there, so the leg
    # arrives once the robot has stayed inside the tolerance for a second
    _setup()
    try:
        auto = (
            Tempo.composer(_START)
            .origin_alliance(Alliance.NEUTRAL)
            .to(_TARGET)
            .control(Control.custom(lambda ctx: _Speeds(1.5, 0.0, 0.0)))
            ._new_runtime_for_testing()
        )
        wall_x = _TARGET.x - 0.02
        x, t = _START.x, 0.0
        inside_s = arrived_s = None
        while not auto.is_complete(t) and t < _SAFETY_MAX_S:
            pose = _Pose(x, _START.y, 0.0)
            cmd = auto.tick(pose, t)
            auto._drain_pending_schedule_commands()
            phase = auto.phase
            if phase in (TempoAuto.Phase.PRE_BLOCKING, TempoAuto.Phase.POST_BLOCKING):
                arrived_s = t if arrived_s is None else arrived_s
                auto._drain_pending_blocking_commands()
                auto._notify_blocking_done(t)
            elif phase == TempoAuto.Phase.DRIVING and _dist_to_target(pose) <= 0.05:
                inside_s = t if inside_s is None else inside_s
                auto._notify_segment_arrived_by_tolerance(t)
                if auto.phase != TempoAuto.Phase.DRIVING and arrived_s is None:
                    arrived_s = t
            x = min(x + cmd.vx * _TICK_S, wall_x)
            t += _TICK_S
        assert inside_s is not None and arrived_s is not None
        assert 1.0 - 1e-9 <= arrived_s - inside_s < 1.0 + 2 * _TICK_S
        assert t - inside_s < 1.5
    finally:
        Tempo.reset_for_testing()


def test_custom_leg_stuck_short_of_its_heading_is_missed() -> None:
    # a custom follower whose heading correction cannot turn the robot under
    # 3.1 deg of error leaves it at its target just outside a 3 deg
    # tolerance, commanding next to nothing; the leg ends as missed and
    # failed once neither its distance nor its heading has progressed for
    # 2 s, instead of waiting out the auto
    tolerance = math.radians(3.0)
    target_heading = math.pi / 2

    def follower(ctx):
        suggested = ctx.suggested
        error = target_heading - ctx.robot_pose.rotation().radians()
        error = math.atan2(math.sin(error), math.cos(error))
        # the reference's turn, 10% short, and a correction that friction
        # swallows under 3.1 deg of error
        omega = 0.9 * ctx.setpoint_omega_rad_ps
        if abs(error) > math.radians(3.1):
            omega += error
        return _Speeds(suggested.vx, suggested.vy, omega)

    _setup()
    try:
        auto = (
            Tempo.composer(_START)
            .origin_alliance(Alliance.NEUTRAL)
            .to(_TARGET.x, _TARGET.y, target_heading)
            .arrive_within(0.05, tolerance)
            .control(Control.custom(follower))
            ._new_runtime_for_testing()
        )
        pose, t = _START, 0.0
        while not auto.is_complete(t) and t < _SAFETY_MAX_S:
            cmd = auto.tick(pose, t)
            auto._drain_pending_schedule_commands()
            phase = auto.phase
            if phase in (TempoAuto.Phase.PRE_BLOCKING, TempoAuto.Phase.POST_BLOCKING):
                auto._drain_pending_blocking_commands()
                auto._notify_blocking_done(t)
            elif phase == TempoAuto.Phase.DRIVING:
                if auto._arrived_by_tolerance(pose, 0.05, tolerance):
                    auto._notify_segment_arrived_by_tolerance(t)
            heading = pose.rotation().radians()
            cos, sin = math.cos(heading), math.sin(heading)
            pose = _Pose(pose.x + (cmd.vx * cos - cmd.vy * sin) * _TICK_S,
                         pose.y + (cmd.vx * sin + cmd.vy * cos) * _TICK_S,
                         heading + cmd.omega * _TICK_S)
            t += _TICK_S
        short = math.degrees(target_heading - pose.rotation().radians())
        assert auto.is_complete(t), f"the leg is still open at {t:.2f} s"
        assert t < 10.0
        assert auto.missed_segments() == 1, f"{short:.2f} deg short at {t:.2f} s"
        assert auto._failed_segment_indices() == [0]
    finally:
        Tempo.reset_for_testing()


def test_custom_follower_can_read_tempo_command() -> None:
    _setup()
    try:
        # forward Tempo's own command, shows tempo_command is in the context.
        auto = (
            Tempo.composer(_START)
            .origin_alliance(Alliance.NEUTRAL)
            .control(Control.custom(lambda ctx: ctx.suggested))
            .to(_TARGET)
            ._new_runtime_for_testing()
        )
        pose, _ = _run(auto, 0.1)
        assert _dist_to_target(pose) < 0.15, f"final off by {_dist_to_target(pose)}"
    finally:
        Tempo.reset_for_testing()


def test_differential_follower_never_strafes_and_arrives() -> None:
    _setup()
    try:
        auto = (
            Tempo.composer(_START)
            .origin_alliance(Alliance.NEUTRAL)
            .control(Control._of_base(Control.Base.DIFFERENTIAL, 0.0, 0.6))
            .to(_TARGET)
            ._new_runtime_for_testing()
        )
        pose = _START
        t = 0.0
        arrived = False
        while t < _SAFETY_MAX_S:
            cmd = auto.tick(pose, t)
            auto._drain_pending_schedule_commands()
            phase = auto.phase
            if phase in (TempoAuto.Phase.PRE_BLOCKING, TempoAuto.Phase.POST_BLOCKING):
                auto._drain_pending_blocking_commands()
                auto._notify_blocking_done(t)
            elif phase == TempoAuto.Phase.DRIVING:
                assert cmd.vy == 0.0, "differential must never command lateral velocity"
                if _dist_to_target(pose) <= 0.12:
                    auto._notify_segment_arrived_by_tolerance(t)
            # Unicycle integration: forward along heading, turn by omega.
            h = pose.rotation().radians()
            pose = _Pose(
                pose.x + cmd.vx * math.cos(h) * _TICK_S,
                pose.y + cmd.vx * math.sin(h) * _TICK_S,
                h + cmd.omega * _TICK_S,
            )
            if auto.is_complete(t):
                arrived = True
                break
            t += _TICK_S
        assert arrived, "differential auto should complete"
        assert _dist_to_target(pose) < 0.15, f"final off by {_dist_to_target(pose)}"
    finally:
        Tempo.reset_for_testing()


def test_differential_backs_to_a_point_behind() -> None:
    # a tank facing +x drives a leg to a point behind it backward: it never
    # turns, stays on the line, and commands a negative speed on the way.
    _setup()
    try:
        behind = (_START.x - 3.0, _START.y)
        auto = (
            Tempo.composer(_START)
            .origin_alliance(Alliance.NEUTRAL)
            .control(Control._of_base(Control.Base.DIFFERENTIAL, 0.0, 0.6))
            .to(*behind)
            ._new_runtime_for_testing()
        )
        pose = _START
        t = 0.0
        slowest = off_line = turned = 0.0
        arrived = False
        while t < _SAFETY_MAX_S:
            cmd = auto.tick(pose, t)
            auto._drain_pending_schedule_commands()
            if auto.phase in (TempoAuto.Phase.PRE_BLOCKING, TempoAuto.Phase.POST_BLOCKING):
                auto._drain_pending_blocking_commands()
                auto._notify_blocking_done(t)
            slowest = min(slowest, cmd.vx)
            h = pose.rotation().radians()
            pose = _Pose(
                pose.x + cmd.vx * math.cos(h) * _TICK_S,
                pose.y + cmd.vx * math.sin(h) * _TICK_S,
                h + cmd.omega * _TICK_S,
            )
            off_line = max(off_line, abs(pose.y - _START.y))
            turned = max(turned, abs(math.remainder(pose.rotation().radians(), 2.0 * math.pi)))
            if auto.is_complete(t):
                arrived = True
                break
            t += _TICK_S
        assert arrived, "the tank auto should complete"
        assert math.hypot(pose.x - behind[0], pose.y - behind[1]) < 0.15, pose
        assert slowest < -1.0, f"the robot never backed up: {slowest}"
        assert off_line < 0.02, f"the robot left the line by {off_line}"
        assert turned < 0.02, f"the robot turned {turned}"
    finally:
        Tempo.reset_for_testing()


def test_mixed_followers_in_one_auto_both_arrive() -> None:
    _setup()
    try:
        auto = (
            Tempo.composer(_START)
            .origin_alliance(Alliance.NEUTRAL)
            .control(Control.standard()).to(_Point(9.0, 10.0))
            .to(_TARGET).control(Control.custom(lambda ctx: ctx.suggested))
            ._new_runtime_for_testing()
        )
        pose, dur = _run(auto, 0.1)
        assert auto.is_complete(dur), "mixed-follower auto should complete"
        assert _dist_to_target(pose) < 0.2, f"final off by {_dist_to_target(pose)}"
    finally:
        Tempo.reset_for_testing()


def test_straight_curve_style_runs_and_arrives() -> None:
    from tempo import CurveStyle

    _setup()
    try:
        auto = (
            Tempo.composer(_START)
            .origin_alliance(Alliance.NEUTRAL)
            .curve(CurveStyle.STRAIGHT)
            .to(_TARGET)
            ._new_runtime_for_testing()
        )
        assert auto._segments_view()[0].curve_style == CurveStyle.STRAIGHT
        pose, dur = _run(auto, 0.1)
        assert _dist_to_target(pose) < 0.15, f"straight-curve auto should arrive, off by {_dist_to_target(pose)}"
    finally:
        Tempo.reset_for_testing()


def test_until_trigger_ends_segment_early() -> None:
    _setup()
    try:
        stop = {"v": False}
        far = _Point(18.0, 10.0)  # ~13 m from _START
        auto = (
            Tempo.composer(_START)
            .origin_alliance(Alliance.NEUTRAL)
            .to(far).end_when(lambda: stop["v"])
            ._new_runtime_for_testing()
        )
        pose = _START
        t = 0.0
        completed = False
        while t < _SAFETY_MAX_S:
            cmd = auto.tick(pose, t)
            auto._drain_pending_schedule_commands()
            phase = auto.phase
            if phase in (TempoAuto.Phase.PRE_BLOCKING, TempoAuto.Phase.POST_BLOCKING):
                auto._drain_pending_blocking_commands()
                auto._notify_blocking_done(t)
            if t >= 0.4:
                stop["v"] = True  # sensor "event" fires
            cos, sin = math.cos(pose.rotation().radians()), math.sin(pose.rotation().radians())
            fvx = cmd.vx * cos - cmd.vy * sin
            fvy = cmd.vx * sin + cmd.vy * cos
            pose = _Pose(pose.x + fvx * _TICK_S, pose.y + fvy * _TICK_S,
                          pose.rotation().radians() + cmd.omega * _TICK_S)
            if auto.is_complete(t):
                completed = True
                break
            t += _TICK_S
        assert completed, "auto should complete via the until-trigger"
        assert t < 2.0, f"should end shortly after the trigger, got t={t}"
        d_far = math.hypot(pose.x - far.x, pose.y - far.y)
        assert d_far > 5.0, f"should NOT have reached the far waypoint (early exit), off by {d_far}"
    finally:
        Tempo.reset_for_testing()


def test_trackless_differential_refusal_names_the_python_tank_entry_point() -> None:
    _setup()
    try:
        with pytest.raises(ValueError) as refusal:
            (Tempo.composer(_START)
             .origin_alliance(Alliance.NEUTRAL)
             .control(Control._of_base(Control.Base.DIFFERENTIAL, track_m=0.0))
             .to(_TARGET)
             ._new_runtime_for_testing())
        message = str(refusal.value)
        assert "TempoConfig.with_tank(...)" in message
        assert "withTank" not in message
    finally:
        Tempo.reset_for_testing()


def test_tank_route_takes_a_bias() -> None:
    from tempo import Bias

    Tempo.use_game_pack_for_testing(GamePack.from_toml(_PACK))
    Tempo.configure(_tank_config())
    try:
        route = (Tempo.composer(_START)
                 .origin_alliance(Alliance.NEUTRAL)
                 .to(_TARGET.x, _TARGET.y, Bias.toward(-math.pi / 2, 0.6)))
        auto = route._new_runtime_for_testing()
        segment = auto._segments[0]
        assert segment.bias == Bias.toward(-math.pi / 2, 0.6)
        encoded = _resolved_segments(route)[0]
        assert encoded["bias"] == pytest.approx([0.0, -0.6], abs=1e-12)
        auto.close()
    finally:
        Tempo.reset_for_testing()
