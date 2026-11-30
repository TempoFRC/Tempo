//! A replan made while the robot trails its plan starts from the live pose
//! and keeps the leg's heading intent for the rest of the leg.
//!
//! The route is the bump crossing of the docs' regions page (REBUILT 2026,
//! `reference/api/regions.mdx`), as the Python robot simulation serializes it:
//! the robot starts facing pi, and the second leg names no heading but crosses
//! bumpLeft through (4.63, 5.56) facing 0, so its plan turns to 0 for the bump
//! and holds 0 to its end. A third leg to (2.0, 3.0) names no heading either;
//! the bindings chain it from the start heading pi, and it starts from the
//! robot's heading and holds 0. The drivetrain answers through a first-order
//! lag, as the simulation's swerve does, and falls far enough behind that the
//! leg replans before and on the bump.

#![allow(clippy::disallowed_methods)]

use std::sync::Arc;

use serde_json::{json, Value};
use tempo_core::auto_log::{item, LogEvent, WarningCode};
use tempo_core::auto_runtime::{
    route_from_json, AutoRuntime, AutoTick, AutoTickInputs, PlanningMode,
};
use tempo_core::field::{parse_game_pack, Alliance, GamePack, Pose2d};
use tempo_core::follower::ChassisSpeeds;

const LOOP_S: f64 = 0.02;

fn pack() -> Arc<GamePack> {
    let toml = std::fs::read_to_string(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../assets/fields/rebuilt-2026.toml"
    ))
    .expect("read rebuilt-2026.toml");
    Arc::new(parse_game_pack(&toml).expect("pack parses"))
}

fn regions_route(angular_limit: Option<f64>) -> Value {
    let leg = |target: [f64; 2]| {
        json!({
            "target": target,
            "constraints": [4.571056096067638, 10.791, 10.791, 0.0, 0.0, 0.0],
            "rotation": {"startHeadingRad": std::f64::consts::PI, "faceTravel": false,
                         "freeHeading": true, "keyframes": []},
            "runBefore": [], "runDuring": [], "runAfter": [], "triggers": [],
            "hasUntil": false,
            "followBase": "TRAJECTORY",
            "followScalar": 0.0,
            "curveStyle": "SMOOTH"
        })
    };
    let half = 0.445;
    let mut first = leg([7.5, 2.0]);
    first["keepIn"] = json!([{"type": "rect", "minX": 5.2291, "minY": 0.0,
                              "maxX": 11.3119, "maxY": 8.0693}]);
    let mut second = leg([3.0, 5.5]);
    second["junction"] = json!({"type": "smooth", "fraction": 1.0});
    second["crossings"] = json!([{"id": "bumpLeft", "allowanceM": 0.0,
                                  "target": {"xM": 4.63, "yM": 5.56, "headingRad": 0.0}}]);
    // a later leg that names no heading either, chained by the bindings
    // from the authored start heading
    let mut third = leg([2.0, 3.0]);
    third["junction"] = json!({"type": "smooth", "fraction": 1.0});
    let mut route = json!({
        "schema": "tempo.sequencing-route/v1",
        "route": "regions",
        "startPose": [7.58, 5.85, std::f64::consts::PI],
        "originAlliance": "BLUE",
        "config": {
            "robotRadiusM": 0.6293250352560272,
            "obstacleMarginM": 0.1,
            "gains": [8.0, 0.0, 0.0, 6.0, 0.0, 0.0],
            "replan": {"enabled": true, "trackingErrorThresholdM": 0.2517300141024109,
                       "minIntervalS": 0.1, "blendDurationS": 0.25, "asyncReplan": false},
            "translationTolM": 0.05,
            "rotationTolRad": 0.05235987755982989,
            "preplanAhead": 2,
            "maxAngularVelocityRadS": 10.774082542378444,
            "followerLatencyS": 0.02019294159043912,
            "footprint": [[half, -half], [half, half], [-half, half], [-half, -half]],
            "footprintPlainCircle": false
        },
        "avoidZoneMask": "0",
        "customAvoidCircles": [{"centerX": 8.27, "centerY": 4.03, "radiusM": 0.6}],
        "segments": [first, second, third]
    });
    // without a stated limit the bindings bound the output by the limit the
    // drivetrain's configuration gives
    route["config"]["outputAngularAccelerationRadS2"] =
        Value::from(angular_limit.unwrap_or(25.43463091928012));
    if let Some(alpha) = angular_limit {
        route["config"]["maxAngularAccelerationRadS2"] = Value::from(alpha);
    }
    route
}

/// What one run of the route did.
struct Run {
    complete: bool,
    missed: Vec<u32>,
    /// the largest heading off 0 the robot showed on the second leg once its
    /// center passed the crossing's target, and on the third leg, rad; NaN
    /// when it never got there
    worst_heading_past_target: f64,
    /// whether the leg said a replan found no way back onto its line
    said_rejoin: bool,
}

/// Drive the route through a drivetrain that follows each robot-relative
/// command a loop later, through a first-order lag of `lag_s` and a 9 m/s^2
/// acceleration limit, and reports what it delivered, as the Python
/// simulation's swerve does.
fn drive(angular_limit: Option<f64>, lag_s: f64) -> Run {
    let (mut config, start, segments) =
        route_from_json(&regions_route(angular_limit).to_string()).expect("route parses");
    config.planning_mode = PlanningMode::Replay;
    let mut rt = AutoRuntime::new(pack(), config, start, segments, Alliance::Blue);
    rt.set_log_mask((1 << item::COUNT) - 1);
    let mut said_rejoin = false;
    let mut pose = rt.runtime_start_pose();
    let mut commanded = [0.0_f64; 3];
    let mut delivered = [0.0_f64; 3];
    let mut worst_heading_past_target = f64::NAN;
    let alpha = (LOOP_S / lag_s).min(1.0);
    let mut t = 0.0;
    while t < 15.0 && !rt.is_complete() {
        let was = delivered;
        let mut next = [0.0; 3];
        for i in 0..3 {
            next[i] = was[i] + alpha * (commanded[i] - was[i]);
        }
        let step = (next[0] - was[0]).hypot(next[1] - was[1]);
        let limit = 9.0 * LOOP_S;
        if step > limit {
            next[0] = was[0] + (next[0] - was[0]) * limit / step;
            next[1] = was[1] + (next[1] - was[1]) * limit / step;
        }
        delivered = next;
        pose = integrate(pose, delivered.map(|speed| speed * LOOP_S));
        rt.set_measured_motion(ChassisSpeeds {
            vx_mps: delivered[0],
            vy_mps: delivered[1],
            omega_rad_ps: delivered[2],
        });
        let command = loop {
            match rt.tick(pose, t, AutoTickInputs::default()) {
                AutoTick::Command(command) => break command,
                AutoTick::NeedsFreshInputs => continue,
            }
        };
        commanded = [command.vx_mps, command.vy_mps, command.omega_rad_ps];
        let log = rt.log_events();
        while let Some(event) = log.pop() {
            if let LogEvent::Warning {
                code: WarningCode::Rejoin,
                ..
            } = event
            {
                said_rejoin = true;
            }
        }
        let leg = rt.current_segment_index();
        if (leg == 1 && pose.x_m < 4.63) || leg == 2 {
            worst_heading_past_target = wrap(pose.theta_rad).abs().max(worst_heading_past_target);
        }
        t += LOOP_S;
    }
    Run {
        complete: rt.is_complete(),
        missed: rt.missed_segments().to_vec(),
        worst_heading_past_target,
        said_rejoin,
    }
}

/// `pose` moved by the robot-relative twist `[dx, dy, dtheta]` along a
/// constant-curvature arc, as WPILib's `Pose2d.exp` moves it.
fn integrate(pose: Pose2d, twist: [f64; 3]) -> Pose2d {
    let [dx, dy, dtheta] = twist;
    let (s, c) = if dtheta.abs() < 1e-9 {
        (1.0 - dtheta * dtheta / 6.0, 0.5 * dtheta)
    } else {
        (dtheta.sin() / dtheta, (1.0 - dtheta.cos()) / dtheta)
    };
    let (x, y) = (dx * s - dy * c, dx * c + dy * s);
    let (sin, cos) = pose.theta_rad.sin_cos();
    Pose2d::new(
        pose.x_m + x * cos - y * sin,
        pose.y_m + x * sin + y * cos,
        pose.theta_rad + dtheta,
    )
}

fn wrap(angle: f64) -> f64 {
    (angle + std::f64::consts::PI).rem_euclid(std::f64::consts::TAU) - std::f64::consts::PI
}

/// The leg crosses the bump and holds 0 past it and through the next leg,
/// through every replan the lag forces, at drivetrain lags from 30 to 70 ms
/// in 2.5 ms steps and with or without a stated angular acceleration limit.
/// Replans that rejoin the leg's line do so only while the robot keeps the
/// line's heading, so the robot still reaches the bump on its heading. Every replan
/// ends on the crossing's heading, so none turns the robot toward pi and off
/// the crossing's line, and a robot that reaches the bump off its heading
/// stops short of it, counting the drivetrain's lag, and turns before it
/// drives on.
#[test]
fn a_lagging_robot_crosses_the_regions_bump_and_keeps_its_heading() {
    let mut failures = Vec::new();
    let mut said = 0;
    for limit in [None, Some(25.0), Some(35.0), Some(50.0)] {
        for step in 0..=16 {
            let lag_s = 0.03 + 0.0025 * f64::from(step);
            let run = drive(limit, lag_s);
            said += usize::from(run.said_rejoin);
            if !run.complete
                || !run.missed.is_empty()
                || run.worst_heading_past_target.is_nan()
                || run.worst_heading_past_target >= 0.05
            {
                failures.push(format!(
                    "limit {limit:?}, lag {lag_s} s: complete {}, missed legs {:?}, worst \
                     heading past the target {:.3} rad",
                    run.complete, run.missed, run.worst_heading_past_target
                ));
            }
        }
    }
    assert!(failures.is_empty(), "{failures:#?}");
    // a robot trailing the leg's turn toward the crossing's heading is asked
    // no join back onto the line, and the fresh path it drives is said
    assert!(said > 0, "no run said it drove a fresh path");
}
