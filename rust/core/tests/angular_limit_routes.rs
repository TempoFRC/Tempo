//! Routes driven with and without a stated angular acceleration limit
//! (`config.maxAngularAccelerationRadS2`). Under a limit a leg starts from the
//! turn rate the robot was last commanded, which a held heading's feedback
//! leaves a little off zero at every handoff. Both routes must drive the
//! same way at either setting.

#![allow(clippy::disallowed_methods)]

use std::sync::Arc;

use serde_json::{json, Value};
use tempo_core::auto_runtime::{
    route_from_json, AutoPhase, AutoRuntime, AutoTick, AutoTickInputs, PlanningMode,
};
use tempo_core::field::{parse_game_pack, Alliance, GamePack, Pose2d};
use tempo_core::follower::ChassisSpeeds;
use tempo_core::sim_physics::{SimPhysics, SimPhysicsConfig};

fn pack() -> Arc<GamePack> {
    let toml = std::fs::read_to_string(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../assets/fields/rebuilt-2026.toml"
    ))
    .expect("read rebuilt-2026.toml");
    Arc::new(parse_game_pack(&toml).expect("pack parses"))
}

/// `route` planned in replay mode, with `limit` as its robot's angular
/// acceleration limit or none.
fn runtime(route: &Value, limit: Option<f64>) -> AutoRuntime {
    let mut route = route.clone();
    let config = route["config"].as_object_mut().unwrap();
    match limit {
        Some(alpha) => {
            config.insert("maxAngularAccelerationRadS2".into(), Value::from(alpha));
        }
        None => {
            config.remove("maxAngularAccelerationRadS2");
        }
    }
    let (mut config, start, segments) = route_from_json(&route.to_string()).expect("route parses");
    config.planning_mode = PlanningMode::Replay;
    AutoRuntime::new(pack(), config, start, segments, Alliance::Blue)
}

fn command(rt: &mut AutoRuntime, pose: Pose2d, t: f64) -> ChassisSpeeds {
    loop {
        match rt.tick(pose, t, AutoTickInputs::default()) {
            AutoTick::Command(cmd) => return cmd,
            AutoTick::NeedsFreshInputs => continue,
        }
    }
}

/// The extended multi-leg route of Java's `ComposerTrenchClearanceTest`: a
/// 26 in frame on 3.25 in bumpers leaves the trench, turns through four
/// legs and crosses bumpLeft through a targeted point. Each leg hands off
/// with its heading held, and with a limit the next leg starts from the
/// feedback's residue, 0.0355 rad/s into the leg to (1.167, 2.039).
fn trench_route() -> Value {
    let leg = |target: [f64; 2], alpha: f64, rotation: Value| {
        json!({
            "target": target,
            "constraints": [5.45, 8.847, 11.772, 0.0, alpha, 0.0],
            "rotation": rotation,
            "runBefore": [], "runDuring": [], "runAfter": [], "triggers": [],
            "junction": {"type": "smooth", "fraction": 1.0},
            "extension": [0.1, 0.0, 0.0, 0.0],
            "hasUntil": false,
            "followBase": "TRAJECTORY",
            "followScalar": 0.0,
            "curveStyle": "SMOOTH"
        })
    };
    let half = 0.41275;
    let mut route = json!({
        "schema": "tempo.sequencing-route/v1",
        "route": "trench",
        "startPose": [6.483, 6.243, 0.028],
        "originAlliance": "BLUE",
        "config": {
            "robotRadiusM": 0.583716647869495,
            "obstacleMarginM": 0.1,
            "gains": [8.0, 0.0, 0.0, 6.0, 0.0, 0.0],
            "replan": {"enabled": true, "trackingErrorThresholdM": 0.23348665914779798,
                       "minIntervalS": 0.1, "blendDurationS": 0.25, "asyncReplan": false},
            "translationTolM": 0.05,
            "rotationTolRad": 0.05235987755982989,
            "preplanAhead": 2,
            "maxAngularVelocityRadS": 10.606601717798213,
            "outputAngularAccelerationRadS2": 25.0,
            "followerLatencyS": 0.019879046602632518,
            "footprint": [[half, -half], [half, half], [-half, half], [-half, -half]],
            "footprintPlainCircle": false
        },
        "avoidZoneMask": "0",
        "segments": [
            leg([8.774, 2.301], 5.0, json!({"startHeadingRad": 0.028, "faceTravel": false,
                "keyframes": [[1.0, -0.847, null]]})),
            leg([1.167, 2.039], 0.0, json!({"startHeadingRad": -0.847, "faceTravel": false,
                "keyframes": [[1.0, -2.157, null]]})),
            leg([2.693, 6.8], 0.0, json!({"startHeadingRad": -2.157, "faceTravel": false,
                "keyframes": [[0.788, 1.571, null], [1.0, -3.139, null]]})),
            leg([9.421, 7.25], 0.0, json!({"startHeadingRad": -3.139, "faceTravel": false,
                "freeHeading": true, "keyframes": []})),
            leg([14.698, 2.922], 0.0, json!({"startHeadingRad": -3.139, "faceTravel": false,
                "freeHeading": true, "keyframes": []})),
        ]
    });
    route["segments"][0]
        .as_object_mut()
        .unwrap()
        .remove("junction");
    route["segments"][4]["crossings"] =
        json!([{"id": "bumpLeft", "allowanceM": 0.0, "target": {"xM": 4.626, "yM": 5.559}}]);
    route
}

/// A leg entered with a turn rate it only has to shed is planned with the
/// robot's outline, its poses certified as the plan turns them. The
/// circumscribed body finds no route for the legs to (1.167, 2.039) and
/// (2.693, 6.8) or through the bumpLeft crossing.
#[test]
fn a_leg_entered_turning_slowly_keeps_the_outline() {
    let route = trench_route();
    for limit in [None, Some(25.0)] {
        let mut rt = runtime(&route, limit);
        let mut pose = rt.runtime_start_pose();
        let mut crossing_miss = f64::INFINITY;
        let mut now = 0.0;
        for i in 0..6000 {
            now = i as f64 * 0.01;
            let cmd = command(&mut rt, pose, now);
            if rt.current_segment_index() == 4 {
                crossing_miss = crossing_miss.min((pose.x_m - 4.626).hypot(pose.y_m - 5.559));
            }
            if rt.is_complete() {
                break;
            }
            let (s, c) = pose.theta_rad.sin_cos();
            pose = Pose2d::new(
                pose.x_m + (cmd.vx_mps * c - cmd.vy_mps * s) * 0.01,
                pose.y_m + (cmd.vx_mps * s + cmd.vy_mps * c) * 0.01,
                pose.theta_rad + cmd.omega_rad_ps * 0.01,
            );
        }
        assert!(
            rt.is_complete(),
            "{limit:?}: the route finishes by {now:.2} s"
        );
        assert_eq!(
            rt.skipped_segments(),
            &[] as &[u32],
            "{limit:?}: skipped legs"
        );
        assert_eq!(
            rt.missed_segments(),
            &[] as &[u32],
            "{limit:?}: missed legs"
        );
        assert!(
            crossing_miss < 0.08,
            "{limit:?}: the crossing target is missed by {crossing_miss:.3} m"
        );
        let end = (pose.x_m - 14.698).hypot(pose.y_m - 2.922);
        assert!(
            end < 0.08,
            "{limit:?}: the route ends {end:.3} m from its target"
        );
    }
}

/// The swerve example's dynamic-obstacle test: a route rebuilt toward
/// (10.8, 4.03) around a 1.45 m avoid circle at (8.4, 4.03) that appeared
/// ahead of a robot driving at 1.9 m/s. The robot coasts into the circle
/// before the route's replans start, which plan from inside it. They must
/// drive out of it and around: the center stays more than 1 m from the
/// circle's center. A replan that crosses the circle once, leaving it on the
/// far side, drives the center within 4 cm of it. Heading noise of 1 mrad
/// stands in for the jitter of a simulated chassis.
#[test]
fn a_route_started_inside_its_avoid_circle_drives_around_it() {
    let half = 0.44;
    let route = json!({
        "schema": "tempo.sequencing-route/v1",
        "route": "rebuilt",
        "startPose": [6.462, 4.03, 0.0],
        "originAlliance": "BLUE",
        "config": {
            "robotRadiusM": 0.6222539674441617,
            "obstacleMarginM": 0.1,
            "gains": [8.0, 0.0, 0.0, 6.0, 0.0, 0.0],
            "replan": {"enabled": true, "trackingErrorThresholdM": 0.2489015869776647,
                       "minIntervalS": 0.1, "blendDurationS": 0.25, "asyncReplan": false},
            "translationTolM": 0.05,
            "rotationTolRad": 0.05235987755982989,
            "preplanAhead": 2,
            "maxAngularVelocityRadS": 2.5,
            "outputAngularAccelerationRadS2": 50.0,
            "followerLatencyS": 0.1,
            "footprint": [[half, -half], [half, half], [-half, half], [-half, -half]],
            "footprintPlainCircle": false
        },
        "avoidZoneMask": "0",
        "customAvoidCircles": [{"centerX": 8.4, "centerY": 4.03, "radiusM": 1.45}],
        "segments": [{
            "target": [10.8, 4.03],
            "constraints": [4.0, 3.0, 5.0, 0.0, 0.0, 0.0],
            "rotation": {"startHeadingRad": 0.0, "faceTravel": false, "freeHeading": true,
                         "keyframes": []},
            "runBefore": [], "runDuring": [], "runAfter": [], "triggers": [],
            "hasUntil": false,
            "followBase": "TRAJECTORY",
            "followScalar": 0.0,
            "curveStyle": "SMOOTH"
        }]
    });
    for limit in [None, Some(50.0)] {
        for sigma in [0.0, 0.001] {
            let context = format!("limit {limit:?}, heading noise {sigma}");
            let mut rt = runtime(&route, limit);
            let start = rt.runtime_start_pose();
            // 0.95 m behind the start, 30 loops at 1.9 m/s bring the robot
            // to it at speed through a 0.1 s motor lag
            let mut sim = SimPhysics::new(
                Pose2d::new(start.x_m - 0.95, start.y_m, 0.0),
                SimPhysicsConfig {
                    tick_s: 0.02,
                    motor_lag_tau_s: 0.1,
                    accel_limit_mps2: 0.0,
                    odom_sigma_xy_m: 0.0,
                    odom_sigma_theta_rad: sigma,
                    loop_jitter_sigma_s: 0.0,
                    seed: 1,
                },
            );
            let cruise = ChassisSpeeds {
                vx_mps: 1.9,
                vy_mps: 0.0,
                omega_rad_ps: 0.0,
            };
            for _ in 0..30 {
                sim.step(cruise);
            }
            let mut truth = sim.true_pose();
            let mut pose = sim.reported_pose();
            let mut velocity = (1.9, 0.0);
            let mut nearest = f64::INFINITY;
            let mut t = 0.0;
            while t < 15.0 && !rt.is_complete() {
                rt.set_measured_motion(ChassisSpeeds {
                    vx_mps: velocity.0,
                    vy_mps: velocity.1,
                    omega_rad_ps: 0.0,
                });
                let cmd = command(&mut rt, pose, t);
                if rt.phase() == AutoPhase::Driving {
                    if let Some(target) = rt.current_segment_target() {
                        if (pose.x_m - target.x_m).hypot(pose.y_m - target.y_m) <= 0.05 {
                            rt.notify_segment_arrived_by_tolerance(t);
                        }
                    }
                }
                let step = sim.step(cmd);
                velocity = (
                    (step.true_pose.x_m - truth.x_m) / 0.02,
                    (step.true_pose.y_m - truth.y_m) / 0.02,
                );
                truth = step.true_pose;
                pose = step.reported_pose;
                nearest = nearest.min((truth.x_m - 8.4).hypot(truth.y_m - 4.03));
                t += 0.02;
            }
            assert!(rt.is_complete(), "{context}: the route finishes");
            assert!(
                nearest > 1.0,
                "{context}: the center came within {nearest:.3} m of the circle's center"
            );
            let end = (truth.x_m - 10.8).hypot(truth.y_m - 4.03);
            assert!(
                end < 0.1,
                "{context}: the route ends {end:.3} m from its target"
            );
        }
    }
}

/// A hold leg through a targeted bumpLeft crossing, the strip between the
/// hub and trenchLeft, after a leg that faces its travel. The robot enters
/// the hold leg on the travel leg's last tangent, more than 3 degrees off
/// the pi the leg holds and the crossing asks for, so under a limit the
/// leg's plan turns back to pi; it still routes through the crossing, at
/// either setting.
#[test]
fn a_hold_leg_entered_off_its_heading_still_crosses_a_bump() {
    let half = 0.445;
    let leg = |target: [f64; 2], rotation: Value| {
        json!({
            "target": target,
            "constraints": [3.0, 3.0, 5.0, 0.0, 0.0, 0.0],
            "rotation": rotation,
            "runBefore": [], "runDuring": [], "runAfter": [], "triggers": [],
            "hasUntil": false,
            "followBase": "TRAJECTORY",
            "followScalar": 0.0,
            "curveStyle": "SMOOTH"
        })
    };
    let mut route = json!({
        "schema": "tempo.sequencing-route/v1",
        "route": "bump",
        "startPose": [7.6, 7.3, std::f64::consts::PI],
        "originAlliance": "BLUE",
        "config": {
            "robotRadiusM": 0.6293250352560272,
            "obstacleMarginM": 0.1,
            "gains": [8.0, 0.0, 0.0, 6.0, 0.0, 0.0],
            "replan": {"enabled": true, "trackingErrorThresholdM": 0.25,
                       "minIntervalS": 0.1, "blendDurationS": 0.25, "asyncReplan": false},
            "translationTolM": 0.05,
            "rotationTolRad": 0.05235987755982989,
            "preplanAhead": 2,
            "maxAngularVelocityRadS": 10.0,
            "outputAngularAccelerationRadS2": 25.0,
            "followerLatencyS": 0.0,
            "footprint": [[half, -half], [half, half], [-half, half], [-half, -half]],
            "footprintPlainCircle": false
        },
        "avoidZoneMask": "0",
        "segments": [
            leg([6.4, 5.56], json!({"startHeadingRad": std::f64::consts::PI,
                "faceTravel": true, "keyframes": []})),
            leg([3.0, 5.56], json!({"startHeadingRad": std::f64::consts::PI,
                "faceTravel": false, "keyframes": []})),
        ]
    });
    route["segments"][1]["crossings"] = json!([{"id": "bumpLeft", "allowanceM": 0.0,
        "target": {"xM": 4.63, "yM": 5.56, "headingRad": std::f64::consts::PI}}]);
    for limit in [None, Some(25.0)] {
        let mut rt = runtime(&route, limit);
        let mut sim = SimPhysics::new(
            rt.runtime_start_pose(),
            SimPhysicsConfig {
                tick_s: 0.02,
                motor_lag_tau_s: 0.0,
                accel_limit_mps2: 0.0,
                odom_sigma_xy_m: 0.0,
                odom_sigma_theta_rad: 0.0,
                loop_jitter_sigma_s: 0.0,
                seed: 1,
            },
        );
        let mut pose = rt.runtime_start_pose();
        let mut entry_heading = None;
        let mut crossing_miss = f64::INFINITY;
        let mut t = 0.0;
        while t < 15.0 && !rt.is_complete() {
            let cmd = command(&mut rt, pose, t);
            if rt.phase() == AutoPhase::Driving {
                if let Some(target) = rt.current_segment_target() {
                    if (pose.x_m - target.x_m).hypot(pose.y_m - target.y_m) <= 0.05 {
                        rt.notify_segment_arrived_by_tolerance(t);
                    }
                }
            }
            if rt.current_segment_index() == 1 {
                entry_heading.get_or_insert(pose.theta_rad);
                crossing_miss = crossing_miss.min((pose.x_m - 4.63).hypot(pose.y_m - 5.56));
            }
            pose = sim.step(cmd).reported_pose;
            t += 0.02;
        }
        let entry = entry_heading.expect("the hold leg runs");
        let off = tempo_core::field::wrap_pi(entry - std::f64::consts::PI).abs();
        assert!(
            off > 3f64.to_radians(),
            "{limit:?}: the hold leg starts {off:.3} rad off"
        );
        assert!(rt.is_complete(), "{limit:?}: the route finishes");
        assert_eq!(
            rt.skipped_segments(),
            &[] as &[u32],
            "{limit:?}: skipped legs"
        );
        assert_eq!(
            rt.missed_segments(),
            &[] as &[u32],
            "{limit:?}: missed legs"
        );
        assert_eq!(
            rt.failed_segments(),
            &[] as &[u32],
            "{limit:?}: failed legs"
        );
        assert!(
            crossing_miss < 0.08,
            "{limit:?}: the crossing target is missed by {crossing_miss:.3} m"
        );
        let end = tempo_core::field::wrap_pi(pose.theta_rad - std::f64::consts::PI).abs();
        assert!(end < 0.06, "{limit:?}: the route ends {end:.3} rad off pi");
    }
}
