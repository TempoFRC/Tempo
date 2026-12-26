// Replanner shove recovery. Drives the real Replanner through a deterministic
// 1.2 m lateral shove mid-run and asserts it recovers and completes. The
// constants below define the canonical scenario; keep the wrapper tests
// (Java ShoveRecoveryTest, Python test_replanner_recovers_from_mid_run_shove,
// C++ test_shove_recovery) in sync with them.

#![allow(clippy::disallowed_methods)]

use std::sync::Arc;

use tempo_core::field::{parse_game_pack, Alliance, Point2d};
use tempo_core::follower::{make_follower, FollowerGains, FollowerKind, Pose2d};
use tempo_core::replanner::{ReplanSettings, Replanner, ReplannerConfig};
use tempo_core::spline::SegmentMode;
use tempo_core::trajectory::TrajectoryConstraints;

// canonical scenario
const START: (f64, f64, f64) = (2.0, 5.0, 0.0);
const END: (f64, f64) = (10.0, 5.0);
const SHOVE_AT_S: f64 = 1.2;
const SHOVE_DX: f64 = 0.0;
const SHOVE_DY: f64 = 1.2;
// the kick lands over this many consecutive ticks (0.3 m each), which is
// physical motion. A single-tick 1.2 m teleport is a different event: the
// pose-jump guard classifies it as relocalization (hold + fresh plan, no
// blend), pinned by its own test in replanner.rs. This scenario is a
// tracking-error spike, replan, blend, recover.
const SHOVE_TICKS: usize = 4;
const TICK_S: f64 = 0.02;
const MAX_DURATION_S: f64 = 30.0;

struct ShoveFrame {
    t: f64,
    pose: Pose2d,
    tracking_error_m: f64,
    blending: bool,
    complete: bool,
}

/// Build the planned Replanner for the canonical scenario, the same recipe as
/// ffi.rs `tempo_replanner_new` (plan_route -> make_follower -> Replanner::new).
fn build_replanner() -> Replanner {
    let pack_toml = std::fs::read_to_string(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../tests/fixtures/planning/fields/rebuilt2026Legacy.toml"
    ))
    .expect("read rebuilt2026Legacy.toml");
    let pack = Arc::new(parse_game_pack(&pack_toml).expect("parse pack"));

    let constraints = TrajectoryConstraints {
        max_velocity_mps: 5.0,
        max_acceleration_mps2: 6.0,
        max_centripetal_mps2: 7.0,
        start_velocity_mps: 0.0,
        end_velocity_mps: 0.0,
        max_steer_rate_radps: 0.0,
        mecanum: None,
        drive: None,
    };
    let gains = FollowerGains::defaults();
    let end_position = Point2d::new(END.0, END.1);

    let config = ReplannerConfig {
        pack: pack.clone(),
        alliance: Alliance::Blue,
        robot_radius_m: 0.46,
        obstacle_margin_m: 0.0,
        robot_footprint: None,
        constraints,
        gains,
        heading: tempo_core::rotation::HeadingSpec::hold(0.0),
        end_position,
        settings: ReplanSettings::default(),
        avoid_zone_mask: pack.default_avoid_mask(),
        custom_obstacles: Vec::new(),
        keep_in: Vec::new(),
        cross_order: Vec::new(),
        terrain_cross_speed_mps: vec![],
        follower_kind: FollowerKind::Trajectory,
        track_m: 0.6,
        curve_mode: SegmentMode::Smooth,
        via_points: Vec::new(),
        via_speed_caps: Vec::new(),
        leg_curve_modes: Vec::new(),
        boundary_tangents: [None; 2],
        biased_boundaries: [false; 2],
        curve: None,
        follower_latency_s: 0.0,
    };

    let trajectory =
        Replanner::plan_route(&config, Point2d::new(START.0, START.1)).expect("plan route");
    let follower = make_follower(FollowerKind::Trajectory, trajectory, gains, 0.0);
    Replanner::new(follower, config, 0.0)
}

/// run the 50 Hz integrator loop with the one-time shove.
fn run_shove() -> Vec<ShoveFrame> {
    let mut replanner = build_replanner();

    let mut pose = Pose2d::new(START.0, START.1, START.2);
    let mut t = 0.0;
    let mut shoved = false;
    let mut shove_ticks_left = 0usize;
    let mut frames = Vec::new();

    while t <= MAX_DURATION_S {
        // measure tracking error before tick(): tick() runs the replan check
        // first (replanner.rs compute()), so reading the error afterward would
        // sample the freshly-replanned trajectory and hide the shove spike.
        let tracking_error_m = replanner.tracking_error_m(pose, t);
        let cmd = replanner.tick(pose, t);
        let blending = replanner.is_blending();
        let complete = replanner.is_complete(t);
        frames.push(ShoveFrame {
            t,
            pose,
            tracking_error_m,
            blending,
            complete,
        });
        if complete {
            break;
        }

        // integrate the robot-frame command into the field frame.
        let cos = pose.theta_rad.cos();
        let sin = pose.theta_rad.sin();
        let field_vx = cmd.vx_mps * cos - cmd.vy_mps * sin;
        let field_vy = cmd.vx_mps * sin + cmd.vy_mps * cos;
        let mut nx = pose.x_m + field_vx * TICK_S;
        let mut ny = pose.y_m + field_vy * TICK_S;
        let nh = pose.theta_rad + cmd.omega_rad_ps * TICK_S;

        if !shoved && t >= SHOVE_AT_S {
            shove_ticks_left = SHOVE_TICKS;
            shoved = true;
        }
        if shove_ticks_left > 0 {
            nx += SHOVE_DX / SHOVE_TICKS as f64;
            ny += SHOVE_DY / SHOVE_TICKS as f64;
            shove_ticks_left -= 1;
        }
        pose = Pose2d::new(nx, ny, nh);
        t += TICK_S;
    }

    frames
}

#[test]
fn shove_recovery_recovers_and_completes() {
    let frames = run_shove();

    assert!(!frames.is_empty(), "no frames recorded");
    let last = frames.last().unwrap();
    assert!(last.complete, "did not complete before the safety cap");
    assert!(last.t < 12.0, "took too long: {} s", last.t);

    let max_err = frames
        .iter()
        .map(|f| f.tracking_error_m)
        .fold(0.0, f64::max);
    assert!(
        max_err > 0.5,
        "shove never registered (max err {} m)",
        max_err
    );

    let blended_after_shove = frames.iter().any(|f| f.t > SHOVE_AT_S && f.blending);
    assert!(
        blended_after_shove,
        "replanner never replanned after the shove"
    );

    let dist = ((last.pose.x_m - END.0).powi(2) + (last.pose.y_m - END.1).powi(2)).sqrt();
    assert!(dist < 0.15, "final pose {:.3} m from target", dist);
    assert!(
        last.tracking_error_m < 0.15,
        "did not re-converge: {} m",
        last.tracking_error_m
    );
}

// Repeated-replan scenario
// `replan_respects_rate_limit` covers a second attempt suppressed inside the
// rate window, and `shove_recovery_recovers_and_completes` above covers a
// single shove-and-recover. This scenario covers two independent shoves in
// one run: blend state resetting, the stall watchdog not latching during the
// second blend window, and via progress staying correct across a second
// replan landing while still recovering from the first. It has its own tick
// loop so `run_shove` stays as the single-shove tests use it.
const SHOVE2_AT_S_1: f64 = 1.2;
const SHOVE2_AT_S_2: f64 = 2.6;
const SHOVE2_DY: f64 = 1.2;
const SHOVE2_MAX_DURATION_S: f64 = 40.0;

struct TwoShoveFrame {
    t: f64,
    pose: Pose2d,
    tracking_error_m: f64,
    blending: bool,
    complete: bool,
    stalled: bool,
}

/// same 50 Hz integrator shape as `run_shove`, but injects two one-shot
/// lateral shoves well past `min_interval_s` apart (default 0.1 s) and also
/// well past the default `blend_duration_s` (0.25 s), so the second shove
/// lands mid-recovery from the first rather than inside its blend window.
fn run_two_shoves() -> Vec<TwoShoveFrame> {
    let mut replanner = build_replanner();

    let mut pose = Pose2d::new(START.0, START.1, START.2);
    let mut t = 0.0;
    let mut shoved_1 = false;
    let mut shoved_2 = false;
    let mut shove2_ticks_left = 0usize;
    let mut frames = Vec::new();

    while t <= SHOVE2_MAX_DURATION_S {
        // measure tracking error before tick(), same reasoning as run_shove:
        // tick() runs the replan check first, so post-tick sampling would
        // hide the shove spike behind the freshly-replanned trajectory.
        let tracking_error_m = replanner.tracking_error_m(pose, t);
        let cmd = replanner.tick(pose, t);
        let blending = replanner.is_blending();
        let complete = replanner.is_complete(t);
        let stalled = replanner.is_stalled();
        frames.push(TwoShoveFrame {
            t,
            pose,
            tracking_error_m,
            blending,
            complete,
            stalled,
        });
        if complete {
            break;
        }

        let cos = pose.theta_rad.cos();
        let sin = pose.theta_rad.sin();
        let field_vx = cmd.vx_mps * cos - cmd.vy_mps * sin;
        let field_vy = cmd.vx_mps * sin + cmd.vy_mps * cos;
        let nx = pose.x_m + field_vx * TICK_S;
        let mut ny = pose.y_m + field_vy * TICK_S;
        let nh = pose.theta_rad + cmd.omega_rad_ps * TICK_S;

        if !shoved_1 && t >= SHOVE2_AT_S_1 {
            shove2_ticks_left = SHOVE_TICKS;
            shoved_1 = true;
        }
        if !shoved_2 && t >= SHOVE2_AT_S_2 {
            shove2_ticks_left = SHOVE_TICKS;
            shoved_2 = true;
        }
        if shove2_ticks_left > 0 {
            ny += SHOVE2_DY / SHOVE_TICKS as f64;
            shove2_ticks_left -= 1;
        }
        pose = Pose2d::new(nx, ny, nh);
        t += TICK_S;
    }

    frames
}

#[test]
fn two_independent_shoves_each_trigger_a_clean_replan() {
    let frames = run_two_shoves();

    assert!(!frames.is_empty(), "no frames recorded");
    let last = frames.last().unwrap();
    assert!(last.complete, "did not complete before the safety cap");

    // each shove individually registers as a tracking-error spike in its own
    // window (before the next shove lands).
    let max_err_1 = frames
        .iter()
        .filter(|f| f.t >= SHOVE2_AT_S_1 && f.t < SHOVE2_AT_S_2)
        .map(|f| f.tracking_error_m)
        .fold(0.0, f64::max);
    assert!(
        max_err_1 > 0.5,
        "first shove never registered (max err {} m)",
        max_err_1
    );
    let max_err_2 = frames
        .iter()
        .filter(|f| f.t >= SHOVE2_AT_S_2)
        .map(|f| f.tracking_error_m)
        .fold(0.0, f64::max);
    assert!(
        max_err_2 > 0.5,
        "second shove never registered (max err {} m)",
        max_err_2
    );

    // each shove triggers its own distinct blend window: blend state resets
    // cleanly rather than getting wedged after the first replan.
    let blended_after_shove_1 = frames
        .iter()
        .any(|f| f.t > SHOVE2_AT_S_1 && f.t < SHOVE2_AT_S_2 && f.blending);
    assert!(
        blended_after_shove_1,
        "replanner never blended after the first shove"
    );
    let blended_after_shove_2 = frames.iter().any(|f| f.t > SHOVE2_AT_S_2 && f.blending);
    assert!(
        blended_after_shove_2,
        "replanner never blended after the second shove"
    );

    // the stall watchdog must not falsely latch while recovering from the
    // second shove atop still-settling state from the first (T-04-REPEAT).
    let falsely_stalled = frames.iter().any(|f| f.stalled);
    assert!(
        !falsely_stalled,
        "stall watchdog falsely latched during repeated-replan recovery"
    );

    // both replans converge back onto the original endpoint: via/goal
    // progress survives the second replan landing.
    let dist = ((last.pose.x_m - END.0).powi(2) + (last.pose.y_m - END.1).powi(2)).sqrt();
    assert!(dist < 0.15, "final pose {:.3} m from target", dist);
    assert!(
        last.tracking_error_m < 0.15,
        "did not re-converge after the second shove: {} m",
        last.tracking_error_m
    );
}
