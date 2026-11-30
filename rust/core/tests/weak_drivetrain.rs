//! A drivetrain that reaches only part of the acceleration a route is
//! authored at.
//!
//! A plan at an acceleration the drivetrain does not reach runs ahead of the
//! robot on every straight and overshoots every stop. A replan that starts
//! from the command rather than from the robot, at the same acceleration,
//! falls behind again at once: measured on 2910's left pass authored at
//! 10 m/s^2, a drivetrain reaching 8, 6 and 4 m/s^2 replanned 11, 21 and 50
//! times. The route measures the acceleration the robot reaches and replans
//! within it, so it replans about once a leg and drives about as fast as a
//! route authored at the reached acceleration.

#![allow(clippy::disallowed_methods)]

use std::sync::Arc;

use serde_json::Value;
use tempo_core::auto_runtime::{route_from_json, AutoPhase, AutoRuntime, AutoTick, AutoTickInputs};
use tempo_core::field::{parse_game_pack, Alliance, GamePack, Pose2d};
use tempo_core::sim_physics::{SimPhysics, SimPhysicsConfig};

const TICK_S: f64 = 0.02;
/// the acceleration the drivetrain reaches (m/s^2)
const REACHED_MPS2: f64 = 3.6;
const LAG_S: f64 = 0.05;

fn pack() -> Arc<GamePack> {
    let toml = std::fs::read_to_string(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../tests/fixtures/planning/fields/rebuilt2026Legacy.toml"
    ))
    .expect("read rebuilt2026Legacy.toml");
    Arc::new(parse_game_pack(&toml).expect("pack parses"))
}

/// Three legs across the neutral zone, joined at speed through shallow
/// corners, every leg authored at `acceleration_mps2`. With `ceilings` the
/// commands are bounded by a drivetrain's ceilings above every leg's limits
/// (`config.commandCeilings`), else by the legs' limits.
fn runtime(acceleration_mps2: f64, ceilings: bool) -> AutoRuntime {
    let path = concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../tests/fixtures/sequencing/aim.route.json"
    );
    let mut route: Value =
        serde_json::from_str(&std::fs::read_to_string(path).expect("aim route")).unwrap();
    route["startPose"] = serde_json::json!([6.0, 2.0, 0.0]);
    route["config"]["followerLatencyS"] = Value::from(LAG_S);
    if ceilings {
        route["config"]["commandCeilings"] = serde_json::json!([5.0, 12.0, 12.0, "inf", "inf"]);
    }
    let mut first = route["segments"][0].clone();
    first["constraints"] =
        serde_json::json!([4.0, acceleration_mps2, acceleration_mps2, 0.0, 0.0, 0.0]);
    first["aims"] = serde_json::json!([]);
    first["target"] = serde_json::json!([9.0, 2.5]);
    let mut second = first.clone();
    second["target"] = serde_json::json!([11.0, 4.5]);
    second["junction"] = serde_json::json!({"type": "smooth", "fraction": 1.0});
    let mut third = second.clone();
    third["target"] = serde_json::json!([8.0, 6.0]);
    route["segments"] = serde_json::json!([first, second, third]);
    let (mut config, start, segments) = route_from_json(&route.to_string()).expect("route parses");
    config.planning_mode = tempo_core::auto_runtime::PlanningMode::Replay;
    AutoRuntime::new(pack(), config, start, segments, Alliance::Blue)
}

/// Drive the route on a drivetrain that reaches [`REACHED_MPS2`] and trails
/// its commands by [`LAG_S`]. Returns when the robot stopped moving (s) and
/// the replans the route made.
fn drive(rt: &mut AutoRuntime) -> (f64, u32) {
    let mut sim = SimPhysics::new(
        rt.runtime_start_pose(),
        SimPhysicsConfig {
            tick_s: TICK_S,
            motor_lag_tau_s: LAG_S,
            accel_limit_mps2: REACHED_MPS2,
            odom_sigma_xy_m: 0.002,
            odom_sigma_theta_rad: 0.0002,
            loop_jitter_sigma_s: 0.0,
            seed: 7,
        },
    );
    let mut pose: Pose2d = rt.runtime_start_pose();
    let mut truth = pose;
    let mut t = 0.0;
    let mut settled_s = 0.0;
    while t < 30.0 && !rt.is_complete() {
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
        let step = sim.step(cmd);
        if (step.true_pose.x_m - truth.x_m).hypot(step.true_pose.y_m - truth.y_m) > 0.05 * TICK_S {
            settled_s = step.t_s;
        }
        truth = step.true_pose;
        pose = step.reported_pose;
        t = step.t_s;
    }
    assert!(rt.is_complete(), "the route completes");
    (settled_s, rt.replan_stats().0)
}

#[test]
fn a_weak_drivetrain_replans_once_a_leg_and_drives_as_its_reach_allows() {
    for ceilings in [false, true] {
        let (weak_s, weak_replans) = drive(&mut runtime(2.0 * REACHED_MPS2, ceilings));
        let (reached_s, reached_replans) = drive(&mut runtime(REACHED_MPS2, ceilings));
        assert!(
            weak_replans <= 4,
            "ceilings {ceilings}: replans about once a leg: {weak_replans} (authored at the \
             reach: {reached_replans})"
        );
        assert!(
            weak_s <= reached_s + 0.5,
            "ceilings {ceilings}: settles within 0.5 s of a route authored at the reach: \
             {weak_s} s against {reached_s} s"
        );
    }
}
