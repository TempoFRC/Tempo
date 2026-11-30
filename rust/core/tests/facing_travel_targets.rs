//! A swerve leg marked as facing its travel that also names rotation
//! targets, driven through a route's JSON as the bindings send it. The leg
//! faces its travel until the first target, turns to each target by its
//! fraction of the path and holds the last to its end. A target at
//! fraction 0 leaves the leg no stretch that faces its travel. A leg that
//! faces its travel under a turn-rate cap needs an angular acceleration
//! limit to load, so those legs run under one.

#![allow(clippy::disallowed_methods)]

use std::f64::consts::{FRAC_PI_2, PI};
use std::sync::Arc;

use serde_json::{json, Value};
use tempo_core::auto_runtime::{
    route_from_json, AutoRuntime, AutoTick, AutoTickInputs, PlanningMode,
};
use tempo_core::field::{parse_game_pack, wrap_pi, Alliance, GamePack};

const FIXTURE: &str = concat!(
    env!("CARGO_MANIFEST_DIR"),
    "/../../tests/fixtures/api/fractionBasis.json"
);
const START: [f64; 2] = [1.0, 3.0];
const LENGTH_M: f64 = 6.0;

/// The empty field of the fraction-basis fixture.
fn pack() -> Arc<GamePack> {
    let fixture: Value = serde_json::from_str(&std::fs::read_to_string(FIXTURE).unwrap()).unwrap();
    Arc::new(parse_game_pack(fixture["leg"]["packToml"].as_str().unwrap()).expect("pack parses"))
}

/// One leg along +X from a start facing +X, facing its travel, with
/// `targets` as `[fraction, heading]` pairs and `limit` as the robot's
/// angular acceleration limit or none.
fn runtime(targets: &[[f64; 2]], limit: Option<f64>) -> AutoRuntime {
    let keyframes: Vec<Value> = targets
        .iter()
        .map(|target| json!([target[0], target[1], null]))
        .collect();
    let mut route = json!({
        "schema": "tempo.sequencing-route/v1",
        "route": "facing travel",
        "startPose": [START[0], START[1], 0.0],
        "originAlliance": "BLUE",
        "config": {
            "robotRadiusM": 0.4,
            "obstacleMarginM": 0.0,
            "gains": [8.0, 0.0, 0.0, 6.0, 0.0, 0.0],
            "replan": {"enabled": false, "trackingErrorThresholdM": 0.25,
                       "minIntervalS": 0.1, "blendDurationS": 0.25, "asyncReplan": false},
            "translationTolM": 0.05,
            "rotationTolRad": 0.05235987755982989,
            "preplanAhead": 0,
            "maxAngularVelocityRadS": 8.0,
            "followerLatencyS": 0.0
        },
        "avoidZoneMask": "0",
        "segments": [{
            "target": [START[0] + LENGTH_M, START[1]],
            "constraints": [3.0, 3.0, 6.0, 0.0, 0.0, 0.0],
            "rotation": {"startHeadingRad": 0.0, "faceTravel": true, "keyframes": keyframes},
            "runBefore": [], "runDuring": [], "runAfter": [], "triggers": [],
            "extension": [0.1, 0.0, 0.0, 0.0],
            "hasUntil": false,
            "followBase": "TRAJECTORY",
            "followScalar": 0.0,
            "curveStyle": "SMOOTH"
        }]
    });
    if let Some(alpha) = limit {
        route["config"]["maxAngularAccelerationRadS2"] = Value::from(alpha);
    }
    let (mut config, start, segments) = route_from_json(&route.to_string()).expect("route parses");
    config.planning_mode = PlanningMode::Replay;
    AutoRuntime::new(pack(), config, start, segments, Alliance::Blue)
}

/// The planned heading at each fraction of the leg's distance, read as the
/// robot rides its own reference, and the heading the leg ends on.
fn drive(targets: &[[f64; 2]], limit: Option<f64>) -> (Vec<(f64, f64)>, f64) {
    let mut rt = runtime(targets, limit);
    let mut pose = rt.runtime_start_pose();
    let mut headings = Vec::new();
    let mut t = 0.0;
    while t <= 20.0 && !rt.is_complete() {
        while let AutoTick::NeedsFreshInputs = rt.tick(pose, t, AutoTickInputs::default()) {}
        if let Some(expected) = rt.expected_pose(t) {
            pose = expected;
            headings.push(((pose.x_m - START[0]) / LENGTH_M, pose.theta_rad));
        }
        t += 0.005;
    }
    assert!(rt.is_complete(), "{targets:?} {limit:?}: the leg finishes");
    for (what, legs) in [
        ("skipped", rt.skipped_segments()),
        ("missed", rt.missed_segments()),
        ("failed", rt.failed_segments()),
    ] {
        assert_eq!(legs, &[] as &[u32], "{targets:?} {limit:?}: {what} legs");
    }
    (headings, pose.theta_rad)
}

fn off(a: f64, b: f64) -> f64 {
    wrap_pi(a - b).abs()
}

/// Every heading read between `from` and `to` of the leg is within
/// `tolerance` of `want`.
fn assert_faces(
    label: &str,
    headings: &[(f64, f64)],
    from: f64,
    to: f64,
    want: f64,
    tolerance: f64,
) {
    let mut read = 0;
    for &(fraction, heading) in headings {
        if fraction >= from && fraction <= to {
            read += 1;
            let by = off(heading, want);
            assert!(
                by <= tolerance,
                "{label}: {by:.3} rad off {want} at {fraction:.3}"
            );
        }
    }
    assert!(read > 0, "{label}: no heading read from {from} to {to}");
}

#[test]
fn a_target_takes_over_a_travel_facing_leg_from_its_fraction_on() {
    for limit in [Some(25.0), Some(60.0)] {
        let label = format!("{limit:?}");
        let (headings, end) = drive(&[[0.5, FRAC_PI_2]], limit);
        assert_faces(&label, &headings, 0.0, 0.3, 0.0, 0.05);
        assert_faces(&label, &headings, 0.5, 0.51, FRAC_PI_2, 0.2);
        assert_faces(&label, &headings, 0.6, 1.0, FRAC_PI_2, 0.02);
        assert!(off(end, FRAC_PI_2) <= 0.02, "{label}: ends {end} rad");
    }
}

#[test]
fn a_target_at_the_start_keeps_the_leg_off_its_travel_throughout() {
    for limit in [None, Some(25.0)] {
        let label = format!("{limit:?}");
        let (headings, end) = drive(&[[0.0, FRAC_PI_2]], limit);
        assert_faces(&label, &headings, 0.3, 1.0, FRAC_PI_2, 0.02);
        assert!(off(end, FRAC_PI_2) <= 0.02, "{label}: ends {end} rad");
    }
}

#[test]
fn a_target_at_the_end_is_faced_as_the_leg_arrives() {
    for limit in [Some(25.0), Some(60.0)] {
        let label = format!("{limit:?}");
        let (headings, end) = drive(&[[1.0, PI]], limit);
        assert_faces(&label, &headings, 0.0, 0.6, 0.0, 0.05);
        assert!(off(end, PI) <= 0.02, "{label}: ends {end} rad");
    }
}

#[test]
fn two_targets_are_each_faced_by_their_fraction() {
    for limit in [Some(25.0), Some(60.0)] {
        let label = format!("{limit:?}");
        let (headings, end) = drive(&[[0.3, FRAC_PI_2], [0.7, PI]], limit);
        assert_faces(&label, &headings, 0.0, 0.1, 0.0, 0.05);
        assert_faces(&label, &headings, 0.3, 0.31, FRAC_PI_2, 0.2);
        assert_faces(&label, &headings, 0.7, 0.71, PI, 0.2);
        assert_faces(&label, &headings, 0.8, 1.0, PI, 0.02);
        assert!(off(end, PI) <= 0.02, "{label}: ends {end} rad");
    }
}

#[test]
fn a_leg_with_no_target_faces_its_travel_to_its_end() {
    for limit in [Some(25.0), Some(60.0)] {
        let label = format!("{limit:?}");
        let (headings, end) = drive(&[], limit);
        assert_faces(&label, &headings, 0.0, 1.0, 0.0, 0.02);
        assert!(off(end, 0.0) <= 0.02, "{label}: ends {end} rad");
    }
}

/// A leg that faces its travel and names a target ends on that target as a
/// keyed leg does. A robot that follows the path and never turns has not
/// arrived: the leg keeps commanding the turn and ends missed, as a leg
/// with a waypoint heading does, in place of finishing 90 degrees off.
#[test]
fn a_leg_that_ends_on_a_target_waits_for_its_heading() {
    let mut rt = runtime(&[[1.0, FRAC_PI_2]], Some(25.0));
    let mut pose = rt.runtime_start_pose();
    let mut turning_at_the_end = false;
    let mut t = 0.0;
    while t <= 20.0 && !rt.is_complete() {
        let command = loop {
            match rt.tick(pose, t, AutoTickInputs::default()) {
                AutoTick::NeedsFreshInputs => continue,
                AutoTick::Command(command) => break command,
            }
        };
        if let Some(expected) = rt.expected_pose(t) {
            // the robot follows the path and holds the heading it started at
            pose = tempo_core::field::Pose2d::new(expected.x_m, expected.y_m, 0.0);
            if (expected.x_m - START[0] - LENGTH_M).abs() < 1e-3 {
                turning_at_the_end |= command.omega_rad_ps.abs() > 0.1;
            }
        }
        t += 0.005;
    }
    assert!(
        turning_at_the_end,
        "the leg stopped turning 90 degrees off its target"
    );
    assert!(
        !rt.is_complete() || !rt.missed_segments().is_empty() || !rt.failed_segments().is_empty(),
        "the leg finished as arrived, 90 degrees off its target"
    );
}

/// The exit heading the bindings read for a route's last leg: its last
/// target where it faces its travel and names one, and none where it faces
/// its travel to its end.
#[test]
fn a_leg_that_faces_its_travel_and_names_a_target_exits_on_the_target() {
    let leg = |keyframes: Value| {
        vec![json!({
            "rotation": {"startHeadingRad": 0.0, "faceTravel": true, "keyframes": keyframes},
            "rotationLocks": [], "hasAim": false
        })]
    };
    let exit = |keyframes: Value| tempo_core::authoring::exit_heading(&leg(keyframes)).unwrap();
    assert_eq!(exit(json!([[1.0, FRAC_PI_2]])), Some(FRAC_PI_2));
    assert_eq!(exit(json!([[0.4, 1.0]])), Some(1.0));
    assert_eq!(exit(json!([[0.0, 0.5], [0.6, 1.0]])), Some(1.0));
    assert_eq!(exit(json!([])), None);
}
