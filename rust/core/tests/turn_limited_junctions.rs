//! A through junction between two turn-limited swerve legs: CTRE's
//! PathPlanner "Tests" auto, (4.06, 5.04) through (5.29, 4.49) to
//! (6.15, 5.30), turning a quarter turn on each leg at 9.42 rad/s and
//! 12.57 rad/s^2 with a 4.5 m/s module 0.377 m from the center, on a pack
//! with nothing on the field.

#![allow(clippy::disallowed_methods)]

use std::sync::Arc;

use serde_json::json;
use tempo_core::auto_runtime::{
    route_from_json, AutoRuntime, AutoTick, AutoTickInputs, PlanningMode,
};
use tempo_core::field::{parse_game_pack, Alliance, GamePack, Pose2d};

fn empty_pack() -> Arc<GamePack> {
    let toml = r#"
[meta]
name = "Empty"
year = 2026
schemaVersion = 1
tempoVersion = "^1.0"

[field]
lengthM = 16.541
widthM = 8.0693
origin = "alwaysBlue"

[mirroring.alliance]
strategy = "centerRotate"
fieldCenterM = [8.2705, 4.03465]

[mirroring.naming]
allianceSwaps = []
symmetrySwaps = []
"#;
    Arc::new(parse_game_pack(toml).expect("pack parses"))
}

fn ctre_tests_route() -> String {
    let leg = |target: [f64; 2], start: f64, end: f64| {
        json!({
            "target": target,
            "constraints": [3.5, 7.0, 15.696, 0.0, 0.0, 0.0, 9.42477796076938, 0.0],
            "rotation": {"startHeadingRad": start, "faceTravel": false,
                "keyframes": [[1.0, end, null]]},
            "runBefore": [], "runDuring": [], "runAfter": [], "triggers": [],
            "hasUntil": false, "followBase": "TRAJECTORY", "followScalar": 0.0,
            "curveStyle": "SMOOTH"
        })
    };
    let half_pi = std::f64::consts::FRAC_PI_2;
    let mut second = leg([6.152, 5.296], half_pi, 0.0);
    second["junction"] = json!({"type": "smooth", "fraction": 1.0});
    json!({
        "originAlliance": "BLUE",
        "startPose": [4.061722123444247, 5.039, 0.0],
        "config": {
            "driveAcceleration": {"currentSlope": 0.18905759735390637,
                "restMps2": 20.287634983059604, "topMps": 4.5,
                "voltageSlope": 18.247085795395996},
            "footprint": [[0.381, -0.381], [0.381, 0.381], [-0.381, 0.381], [-0.381, -0.381]],
            "footprintPlainCircle": false,
            "gains": [8.0, 0.0, 0.0, 6.0, 0.0, 0.0],
            "maxAngularAccelerationRadS2": 12.566370614359172,
            "maxAngularVelocityRadS": 9.42477796076938,
            "moduleSpeed": [4.5, 0.37738294874040085],
            "obstacleMarginM": 0.1,
            "preplanAhead": 2,
            "replan": {"enabled": true, "trackingErrorThresholdM": 0.25, "minIntervalS": 0.1,
                "blendDurationS": 0.25, "asyncReplan": false},
            "robotRadiusM": 0.5388153672641492,
            "rotationTolRad": 0.05235987755982989,
            "translationTolM": 0.05
        },
        "avoidZoneMask": "0",
        "segments": [leg([5.292790014151457, 4.494829275372837], 0.0, half_pi), second],
        "runtimeAlliance": "BLUE"
    })
    .to_string()
}

/// Each turn peaks at 4.44 rad/s under its acceleration limit, so neither
/// leg reserves module speed for more, and each waits out its 0.71 s turn
/// with the speed it hands over kept: the junction passes above 1.5 m/s and
/// the auto finishes within 1.6 s on an ideal drive. Module speed reserved
/// for 6.3 rad/s held it to 1.76 s; a junction speed asked again on every
/// round, each time a little lower, stopped the robot at the junction and
/// took 1.82 s.
#[test]
fn turn_limited_legs_pass_their_through_junction_at_speed() {
    let (mut config, start, segments) = route_from_json(&ctre_tests_route()).expect("route parses");
    config.planning_mode = PlanningMode::Replay;
    let mut rt = AutoRuntime::new(empty_pack(), config, start, segments, Alliance::Blue);
    let mut pose = rt.runtime_start_pose();
    let dt = 0.01;
    let (mut now, mut through) = (0.0, f64::INFINITY);
    for i in 0..1000 {
        now = i as f64 * dt;
        let cmd = loop {
            match rt.tick(pose, now, AutoTickInputs::default()) {
                AutoTick::Command(cmd) => break cmd,
                AutoTick::NeedsFreshInputs => continue,
            }
        };
        if rt.is_complete() {
            break;
        }
        if (pose.x_m - 5.2928).hypot(pose.y_m - 4.4948) < 0.1 {
            through = through.min(cmd.vx_mps.hypot(cmd.vy_mps));
        }
        let (s, c) = pose.theta_rad.sin_cos();
        pose = Pose2d::new(
            pose.x_m + (cmd.vx_mps * c - cmd.vy_mps * s) * dt,
            pose.y_m + (cmd.vx_mps * s + cmd.vy_mps * c) * dt,
            pose.theta_rad + cmd.omega_rad_ps * dt,
        );
    }
    assert!(rt.is_complete(), "the auto finishes by {now:.2} s");
    assert!(through > 1.5, "passes the junction at {through:.2} m/s");
    assert!(now <= 1.6, "finishes at {now:.2} s");
}

/// Team 180's LowPath_Loop2 as ported from Choreo: a quarter turn to
/// (5.80, 4.52), then through to (5.80, 5.87) keeping that heading under
/// Choreo's 0.1 rad/s heading hold. With a 50 ms feedforward lead on an
/// ideal drive the first leg hands over by tolerance 5.6 degrees short of
/// its heading, and the second leg, planned from the robot's heading,
/// closes that gap at the robot's own rate: it takes 0.74 s and ends within
/// the heading tolerance, where closing the gap under the hold took 1.02 s.
#[test]
fn a_heading_hold_closes_the_robots_own_error_at_the_robots_rate() {
    let leg = |target: [f64; 2], start: f64, end: f64, hold: bool| {
        let mut constraints = json!([2.75, 7.360125649805917, 14.715, 0.0, 0.0, 0.0]);
        if hold {
            constraints = json!([2.75, 7.360125649805917, 14.715, 0.0, 0.0, 0.0, 0.1, 0.0]);
        }
        json!({
            "target": target,
            "constraints": constraints,
            "rotation": {"startHeadingRad": start, "faceTravel": false,
                "keyframes": [[1.0, end, null]]},
            "runBefore": [], "runDuring": [], "runAfter": [], "triggers": [],
            "hasUntil": false, "followBase": "TRAJECTORY", "followScalar": 0.0,
            "curveStyle": "SMOOTH",
            "junction": {"type": "smooth", "fraction": 1.0}
        })
    };
    let (pi, half_pi) = (std::f64::consts::PI, std::f64::consts::FRAC_PI_2);
    let mut first = leg([5.8, 4.521095085144043], pi, half_pi, false);
    first.as_object_mut().unwrap().remove("junction");
    let route = json!({
        "originAlliance": "BLUE",
        "startPose": [6.443771839141846, 3.87469482421875, pi],
        "config": {
            "driveAcceleration": {"currentSlope": 0.0, "restMps2": 7.646949758912567,
                "topMps": 4.38912, "voltageSlope": 17.45865868307579},
            "followerLatencyS": 0.05,
            "footprint": [[0.365125, -0.365125], [0.365125, 0.365125],
                [-0.365125, 0.365125], [-0.365125, -0.365125]],
            "footprintPlainCircle": false,
            "gains": [8.0, 0.0, 0.0, 6.0, 0.0, 0.0],
            "maxAngularVelocityRadS": 11.10800470809413,
            "outputAngularAccelerationRadS2": 33.996777706237744,
            "moduleSpeed": [4.38912, 0.39513126932704273],
            "obstacleMarginM": 0.1,
            "preplanAhead": 2,
            "replan": {"enabled": true, "trackingErrorThresholdM": 0.2065458907845905,
                "minIntervalS": 0.1, "blendDurationS": 0.25, "asyncReplan": false},
            "robotRadiusM": 0.5163647269614763,
            "rotationTolRad": 0.05235987755982989,
            "translationTolM": 0.05
        },
        "avoidZoneMask": "0",
        "segments": [first, leg([5.8, 5.867196083068848], half_pi, half_pi, true)],
        "runtimeAlliance": "BLUE"
    })
    .to_string();
    let (mut config, start, segments) = route_from_json(&route).expect("route parses");
    config.planning_mode = PlanningMode::Replay;
    let mut rt = AutoRuntime::new(empty_pack(), config, start, segments, Alliance::Blue);
    let mut pose = rt.runtime_start_pose();
    let dt = 0.02;
    let (mut now, mut entered, mut entry_error) = (0.0, None, 0.0);
    for i in 0..500 {
        now = i as f64 * dt;
        let cmd = loop {
            match rt.tick(pose, now, AutoTickInputs::default()) {
                AutoTick::Command(cmd) => break cmd,
                AutoTick::NeedsFreshInputs => continue,
            }
        };
        if rt.is_complete() {
            break;
        }
        if let Some(target) = rt.current_segment_target() {
            let heading = rt.current_target_heading_rad().unwrap_or(pose.theta_rad);
            if (pose.x_m - target.x_m).hypot(pose.y_m - target.y_m) <= 0.05
                && tempo_core::field::wrap_pi(pose.theta_rad - heading).abs() <= 0.0524
            {
                rt.notify_segment_arrived_by_tolerance(now);
            }
        }
        if rt.current_segment_index() == 1 && entered.is_none() {
            entered = Some(now);
            entry_error = tempo_core::field::wrap_pi(pose.theta_rad - half_pi).abs();
        }
        let (s, c) = pose.theta_rad.sin_cos();
        pose = Pose2d::new(
            pose.x_m + (cmd.vx_mps * c - cmd.vy_mps * s) * dt,
            pose.y_m + (cmd.vx_mps * s + cmd.vy_mps * c) * dt,
            pose.theta_rad + cmd.omega_rad_ps * dt,
        );
    }
    let entered = entered.expect("the hold leg starts");
    assert!(rt.is_complete(), "the auto finishes by {now:.2} s");
    assert!(entry_error > 0.01, "enters the hold {entry_error} rad off");
    let end_error = tempo_core::field::wrap_pi(pose.theta_rad - half_pi).abs();
    assert!(end_error <= 0.0524, "ends {end_error} rad off its heading");
    assert!(
        now - entered <= 0.8,
        "the hold leg takes {:.2} s",
        now - entered
    );
}
