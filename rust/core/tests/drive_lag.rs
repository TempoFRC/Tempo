//! A route measures how far the drivetrain trails its commands and brakes for
//! a stop by that lag when it is longer than the stated follower latency.
//! Where the latency is the drive model's estimate, with none stated and no
//! calibrated lag, the route leads its feedforward by the measured lag as
//! well.
//!
//! The commands change by at most the leg's acceleration a loop, so a plan at
//! that acceleration leaves feedback nothing to brake harder with. A
//! drivetrain answering 80 ms late, braked for as though it answered at once,
//! stops past the corner by about its speed times the lag and backs up to it.

#![allow(clippy::disallowed_methods)]

use std::sync::Arc;

use serde_json::Value;
use tempo_core::auto_runtime::{route_from_json, AutoPhase, AutoRuntime, AutoTick, AutoTickInputs};
use tempo_core::field::{parse_game_pack, Alliance, GamePack, Pose2d};
use tempo_core::sim_physics::{SimPhysics, SimPhysicsConfig};

const TICK_S: f64 = 0.02;
const CORNER: (f64, f64) = (10.0, 2.0);

fn pack() -> Arc<GamePack> {
    let toml = std::fs::read_to_string(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../tests/fixtures/planning/fields/rebuilt2026Legacy.toml"
    ))
    .expect("read rebuilt2026Legacy.toml");
    Arc::new(parse_game_pack(&toml).expect("pack parses"))
}

/// Two legs across the neutral zone with a 135 degree corner between them,
/// which no speed survives, at the stated follower latency.
fn runtime(stated_latency_s: f64) -> AutoRuntime {
    let path = concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../tests/fixtures/sequencing/aim.route.json"
    );
    let mut route: Value =
        serde_json::from_str(&std::fs::read_to_string(path).expect("aim route")).unwrap();
    route["startPose"] = serde_json::json!([6.0, 2.0, 0.0]);
    route["config"]["followerLatencyS"] = Value::from(stated_latency_s);
    let mut first = route["segments"][0].clone();
    first["target"] = serde_json::json!([CORNER.0, CORNER.1]);
    first["constraints"] = serde_json::json!([4.0, 6.0, 8.0, 0.0, 0.0, 0.0]);
    first["aims"] = serde_json::json!([]);
    let mut second = first.clone();
    second["target"] = serde_json::json!([7.0, 5.0]);
    route["segments"] = serde_json::json!([first, second]);
    let (mut config, start, segments) = route_from_json(&route.to_string()).expect("route parses");
    config.planning_mode = tempo_core::auto_runtime::PlanningMode::Replay;
    AutoRuntime::new(pack(), config, start, segments, Alliance::Blue)
}

/// Drive the route through a drivetrain answering with first-order lag
/// `lag_s`, arriving by a 0.05 m tolerance. Returns how far past the corner
/// along the first leg the robot went (m) and when the route completed (s).
fn drive(rt: &mut AutoRuntime, lag_s: f64) -> (f64, f64) {
    let mut sim = SimPhysics::new(
        rt.runtime_start_pose(),
        SimPhysicsConfig {
            tick_s: TICK_S,
            motor_lag_tau_s: lag_s,
            accel_limit_mps2: 0.0,
            odom_sigma_xy_m: 0.0,
            odom_sigma_theta_rad: 0.0,
            loop_jitter_sigma_s: 0.0,
            seed: 7,
        },
    );
    let mut pose: Pose2d = rt.runtime_start_pose();
    let mut t = 0.0;
    let mut past: f64 = 0.0;
    while t < 20.0 && !rt.is_complete() {
        let cmd = loop {
            match rt.tick(pose, t, AutoTickInputs::default()) {
                AutoTick::Command(cmd) => break cmd,
                AutoTick::NeedsFreshInputs => continue,
            }
        };
        if rt.phase() == AutoPhase::Driving {
            if let Some(target) = rt.current_segment_target() {
                if (pose.x_m - target.x_m).hypot(pose.y_m - target.y_m) <= 0.05 {
                    rt.notify_segment_arrived_by_tolerance(t);
                }
            }
        } else if matches!(rt.phase(), AutoPhase::PreBlocking | AutoPhase::PostBlocking) {
            rt.notify_blocking_done(t);
        }
        past = past.max(pose.x_m - CORNER.0);
        pose = sim.step(cmd).reported_pose;
        t += TICK_S;
    }
    assert!(rt.is_complete(), "the route completes");
    (past, t)
}

#[test]
fn a_lagging_drivetrain_stops_on_the_corner_it_was_not_told_about() {
    let (told, told_s) = drive(&mut runtime(0.08), 0.08);
    let (measured, measured_s) = drive(&mut runtime(0.0), 0.08);
    assert!(
        measured < 0.05,
        "braking for the measured lag stops within the arrival tolerance: {measured} m past"
    );
    assert!(
        measured <= told + 0.02 && measured_s <= told_s + 0.1,
        "measuring the lag brakes about as well as stating it: {measured} m past in \
         {measured_s} s against {told} m in {told_s} s"
    );
}

#[test]
fn a_drivetrain_that_tracks_its_commands_brakes_as_stated() {
    let (past, _) = drive(&mut runtime(0.0), 0.0);
    assert!(
        past < 0.02,
        "a lag-free drivetrain stops on the corner: {past} m past"
    );
}

/// The two-leg route at a 20 ms follower latency, the drive model's estimate
/// when `estimated`.
fn estimating(estimated: bool) -> AutoRuntime {
    let path = concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../tests/fixtures/sequencing/aim.route.json"
    );
    let mut route: Value =
        serde_json::from_str(&std::fs::read_to_string(path).expect("aim route")).unwrap();
    route["startPose"] = serde_json::json!([6.0, 2.0, 0.0]);
    route["config"]["followerLatencyS"] = Value::from(0.02);
    if estimated {
        route["config"]["followerLatencyEstimated"] = Value::from(true);
    }
    let mut first = route["segments"][0].clone();
    first["target"] = serde_json::json!([CORNER.0, CORNER.1]);
    first["constraints"] = serde_json::json!([4.0, 9.0, 9.0, 0.0, 0.0, 0.0]);
    first["aims"] = serde_json::json!([]);
    route["segments"] = serde_json::json!([first]);
    let (mut config, start, segments) = route_from_json(&route.to_string()).expect("route parses");
    config.planning_mode = tempo_core::auto_runtime::PlanningMode::Replay;
    AutoRuntime::new(pack(), config, start, segments, Alliance::Blue)
}

/// Drive `rt` through a drivetrain answering with first-order lag `lag_s`.
/// Returns the commands sent, the farthest the robot stood from where its
/// plan expected it from half a second in to the end of the leg (m), and
/// when the route completed (s).
fn follow(rt: &mut AutoRuntime, lag_s: f64) -> (Vec<[u64; 3]>, f64, f64) {
    let mut sim = SimPhysics::new(
        rt.runtime_start_pose(),
        SimPhysicsConfig {
            tick_s: TICK_S,
            motor_lag_tau_s: lag_s,
            accel_limit_mps2: 0.0,
            odom_sigma_xy_m: 0.0,
            odom_sigma_theta_rad: 0.0,
            loop_jitter_sigma_s: 0.0,
            seed: 7,
        },
    );
    let mut pose: Pose2d = rt.runtime_start_pose();
    let (mut t, mut behind) = (0.0, 0.0_f64);
    let mut commands = Vec::new();
    while t < 20.0 && !rt.is_complete() {
        let cmd = loop {
            match rt.tick(pose, t, AutoTickInputs::default()) {
                AutoTick::Command(cmd) => break cmd,
                AutoTick::NeedsFreshInputs => continue,
            }
        };
        commands.push([
            cmd.vx_mps.to_bits(),
            cmd.vy_mps.to_bits(),
            cmd.omega_rad_ps.to_bits(),
        ]);
        if rt.phase() == AutoPhase::Driving {
            if let Some(expected) = rt.current_target_state(t).filter(|_| t >= 0.5) {
                behind = behind.max(
                    (expected.position.x_m - pose.x_m).hypot(expected.position.y_m - pose.y_m),
                );
            }
            if let Some(target) = rt.current_segment_target() {
                if (pose.x_m - target.x_m).hypot(pose.y_m - target.y_m) <= 0.05 {
                    rt.notify_segment_arrived_by_tolerance(t);
                }
            }
        } else if matches!(rt.phase(), AutoPhase::PreBlocking | AutoPhase::PostBlocking) {
            rt.notify_blocking_done(t);
        }
        pose = sim.step(cmd).reported_pose;
        t += TICK_S;
    }
    assert!(rt.is_complete(), "the route completes");
    (commands, behind, t)
}

/// A drivetrain answering 60 ms late under a 20 ms latency sets off 40 ms
/// after its plan allows for and runs 4 m/s times that behind it, with
/// feedback pushing the whole way. A plan at its limits cannot make the time
/// up, so the route sets the plan's clock back to the start the robot made
/// and leads by the lag from there: the robot is where the plan now expects
/// it, and the route ends within the 40 ms its clock was set back.
#[test]
fn an_estimated_latency_gives_way_to_the_lag_the_route_measures() {
    let (_, kept, kept_s) = follow(&mut estimating(false), 0.06);
    let (_, led, led_s) = follow(&mut estimating(true), 0.06);
    assert!(kept > 0.12, "a stated 20 ms is kept: {kept} m behind");
    assert!(led < 0.04, "led by the measured lag: {led} m behind");
    assert!(
        led_s <= kept_s + 0.04 + 1e-9,
        "led, the route ends at {led_s} s against {kept_s} s"
    );
}

#[test]
fn a_drivetrain_that_tracks_its_commands_keeps_its_estimate() {
    let (stated, _, _) = follow(&mut estimating(false), 0.0);
    let (estimated, _, _) = follow(&mut estimating(true), 0.0);
    assert_eq!(stated, estimated);
    // 25 ms is inside half a loop of the 20 ms estimate
    let (stated, _, _) = follow(&mut estimating(false), 0.025);
    let (estimated, _, _) = follow(&mut estimating(true), 0.025);
    assert_eq!(stated, estimated);
}
