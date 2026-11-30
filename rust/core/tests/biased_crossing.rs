//! A leg that leaves its start along a bias and crosses a bump keeps the
//! crossing: where the full bias bends the curve away from the bump, the bias
//! is shortened before the crossing is left out.

#![allow(clippy::disallowed_methods)]

use std::sync::Arc;

use serde_json::json;
use tempo_core::auto_log::{item, LogEvent};
use tempo_core::auto_runtime::{
    route_from_json, AutoRuntime, AutoTick, AutoTickInputs, PlanningMode,
};
use tempo_core::field::{parse_game_pack, Alliance, GamePack, Pose2d};

fn pack() -> Arc<GamePack> {
    let toml = std::fs::read_to_string(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../assets/fields/rebuilt-2026.toml"
    ))
    .expect("read rebuilt-2026.toml");
    Arc::new(parse_game_pack(&toml).expect("pack parses"))
}

/// Two legs: up the field's far side of the hub to `corner`, arriving along
/// -x on a bias of `reach_m`, then on through the junction to below the hub
/// through bumpRight.
fn runtime(corner: [f64; 2], reach_m: f64) -> AutoRuntime {
    let half = 0.431;
    let leg = |target: [f64; 2], heading: f64| {
        json!({
            "target": target,
            "constraints": [2.6, 5.4, 5.4, 0.0, 0.0, 0.0, 7.3, 24.7],
            "rotation": {"startHeadingRad": std::f64::consts::FRAC_PI_2, "faceTravel": false,
                         "keyframes": [[1.0, heading, null]]},
            "runBefore": [], "runDuring": [], "runAfter": [], "triggers": [],
            "hasUntil": false,
            "followBase": "TRAJECTORY",
            "followScalar": 0.0,
            "curveStyle": "SMOOTH"
        })
    };
    let mut first = leg(corner, std::f64::consts::PI);
    first["constraints"] = json!([1.3, 2.7, 2.7, 0.0, 0.0, 0.0, 3.7, 12.4]);
    first["bias"] = json!([-reach_m, 0.0]);
    let mut second = leg([3.5, 2.6], std::f64::consts::PI);
    second["rotation"]["startHeadingRad"] = json!(std::f64::consts::PI);
    second["junction"] = json!({"type": "smooth", "fraction": 1.0});
    second["extension"] = json!([0.254, 0.0, 0.0, 0.0]);
    second["crossings"] = json!([{"id": "bumpRight", "allowanceM": 0.0}]);
    let route = json!({
        "schema": "tempo.sequencing-route/v1",
        "route": "biased crossing",
        "startPose": [8.1, 1.0, std::f64::consts::FRAC_PI_2],
        "originAlliance": "BLUE",
        "config": {
            "robotRadiusM": 0.61,
            "obstacleMarginM": 0.1,
            "gains": [8.0, 0.0, 0.0, 6.0, 0.0, 0.0],
            "replan": {"enabled": true, "trackingErrorThresholdM": 0.25,
                       "minIntervalS": 0.1, "blendDurationS": 0.25, "asyncReplan": false},
            "translationTolM": 0.05,
            "rotationTolRad": 0.05235987755982989,
            "preplanAhead": 2,
            "maxAngularVelocityRadS": 14.0,
            "maxAngularAccelerationRadS2": 49.0,
            "outputAngularAccelerationRadS2": 49.0,
            "followerLatencyS": 0.025,
            "footprint": [[half, -half], [half, half], [-half, half], [-half, -half]],
            "footprintPlainCircle": false
        },
        "avoidZoneMask": "0",
        "segments": [first, second]
    });
    let (mut config, start, segments) = route_from_json(&route.to_string()).expect("route parses");
    config.planning_mode = PlanningMode::Replay;
    AutoRuntime::new(pack(), config, start, segments, Alliance::Blue)
}

/// Drive the route on a drivetrain that does what it is told; whether it
/// completed with no leg failed and no crossing left out of a plan.
fn crosses(start: [f64; 2], reach_m: f64) -> bool {
    let mut rt = runtime(start, reach_m);
    rt.set_log_mask((1 << item::COUNT) - 1);
    let mut left_out = false;
    let mut pose = rt.runtime_start_pose();
    let mut t = 0.0;
    while t < 15.0 && !rt.is_complete() {
        let command = loop {
            match rt.tick(pose, t, AutoTickInputs::default()) {
                AutoTick::Command(command) => break command,
                AutoTick::NeedsFreshInputs => continue,
            }
        };
        let (sin, cos) = pose.theta_rad.sin_cos();
        pose = Pose2d::new(
            pose.x_m + (command.vx_mps * cos - command.vy_mps * sin) * 0.02,
            pose.y_m + (command.vx_mps * sin + command.vy_mps * cos) * 0.02,
            pose.theta_rad + command.omega_rad_ps * 0.02,
        );
        let log = rt.log_events();
        while let Some(event) = log.pop() {
            if let LogEvent::Warning { text, .. } = event {
                left_out |= text.contains("cannot be reached");
            }
        }
        t += 0.02;
    }
    rt.is_complete() && rt.failed_segments().is_empty() && !left_out
}

#[test]
fn a_bias_that_bends_a_leg_off_its_crossing_is_shortened_before_the_crossing_is_dropped() {
    let mut failures = Vec::new();
    for corner in [[7.0, 3.9], [7.07, 3.97], [7.15, 4.05]] {
        for reach_m in [1.3, 1.63, 2.0] {
            if !crosses(corner, reach_m) {
                failures.push(format!("corner {corner:?}, bias {reach_m} m"));
            }
        }
    }
    assert!(failures.is_empty(), "{failures:#?}");
}
