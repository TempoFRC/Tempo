//! A route's first leg measures its progress, its passed elements and its zone
//! latches from the live pose in the runtime frame, as every later leg does,
//! though its plan starts from the authored start (mirrored on the red
//! alliance). So on either alliance `progress(0.5)` fires halfway along the
//! leg, `passed` fires where the robot reaches the element, and `entered`
//! never fires for a zone the robot starts in.
//!
//! The field is 16 x 8 m and rotationally symmetric, with a start zone around
//! the authored start (2, 2) and a middle zone the 4 m leg to (6, 2) crosses
//! between x 3.5 and 4.5. Distances are measured along the leg from the start.

#![allow(clippy::disallowed_methods)]

use std::sync::Arc;

use serde_json::{json, Value};
use tempo_core::auto_runtime::{
    route_from_json, AutoFiredKind, AutoRuntime, AutoTick, AutoTickInputs,
};
use tempo_core::field::{parse_game_pack, Alliance, GamePack, Pose2d};

const TICK_S: f64 = 0.02;
const PACK: &str = r#"
[meta]
name = "First leg frame"
year = 2026
version = 1

[field]
lengthM = 16.0
widthM = 8.0
origin = "alwaysBlue"
symmetry = "rotational"

[[regions]]
id = "startZone"
shape = "rectangle"
minM = [1.0, 1.0]
maxM = [3.0, 3.0]

[[regions]]
id = "midZone"
shape = "rectangle"
minM = [3.5, 1.0]
maxM = [4.5, 3.0]
"#;

const LABELS: [&str; 7] = [
    "progress(0.5)",
    "entered(startZone)",
    "exited(startZone)",
    "entered(midZone)",
    "inside(midZone)",
    "exited(midZone)",
    "passed(midZone)",
];

fn pack() -> Arc<GamePack> {
    Arc::new(parse_game_pack(PACK).expect("pack parses"))
}

fn trigger(label: &str, mode: &str, value: f64, condition: Option<(&str, &str)>) -> Value {
    let mut trigger = json!({
        "label": label,
        "value": value,
        "mode": mode,
        "declarationId": 0
    });
    if let Some((kind, name)) = condition {
        trigger["conditionKind"] = json!(kind);
        trigger["conditionName"] = json!(name);
    }
    trigger
}

fn route() -> Value {
    json!({
        "schema": "tempo.sequencing-route/v1",
        "originAlliance": "BLUE",
        "startPose": [2.0, 2.0, 0.0],
        "config": {
            "robotRadiusM": 0.3,
            "gains": [3.0, 0.0, 0.1, 4.0, 0.0, 0.1],
            "replan": {
                "enabled": true,
                "trackingErrorThresholdM": 0.25,
                "minIntervalS": 0.1,
                "blendDurationS": 0.25,
                "asyncReplan": false
            },
            "translationTolM": 0.05,
            "rotationTolRad": 0.05,
            "preplanAhead": 2
        },
        "segments": [{
            "target": [6.0, 2.0],
            "constraints": [2.0, 2.0, 6.0, 0.0, 0.0, 0.0],
            "rotation": {"startHeadingRad": 0.0, "faceTravel": false, "keyframes": []},
            "runBefore": [],
            "runDuring": [],
            "runAfter": [],
            "triggers": [
                trigger(LABELS[0], "SPATIAL_PROGRESS", 0.5, None),
                trigger(LABELS[1], "CONDITION", 0.0, Some(("ENTERED", "startZone"))),
                trigger(LABELS[2], "CONDITION", 0.0, Some(("EXITED", "startZone"))),
                trigger(LABELS[3], "CONDITION", 0.0, Some(("ENTERED", "midZone"))),
                trigger(LABELS[4], "CONDITION", 0.0, Some(("INSIDE", "midZone"))),
                trigger(LABELS[5], "CONDITION", 0.0, Some(("EXITED", "midZone"))),
                trigger(LABELS[6], "CONDITION", 0.0, Some(("PASSED", "midZone")))
            ],
            "followBase": "TRAJECTORY",
            "followScalar": 0.0,
            "curveStyle": "SMOOTH"
        }]
    })
}

/// Drive the one-leg route on `alliance` with a robot that moves exactly as
/// commanded, and return how far along the leg each trigger fired, by label.
fn fired_at(alliance: Alliance) -> Vec<(&'static str, f64)> {
    let (mut config, start, segments) =
        route_from_json(&route().to_string()).expect("route lowers");
    config.planning_mode = tempo_core::auto_runtime::PlanningMode::Replay;
    let mut runtime = AutoRuntime::new(pack(), config, start, segments, alliance);
    let start = runtime.runtime_start_pose();
    let mut pose = start;
    let mut fired = Vec::new();
    let mut t = 0.0;
    while t <= 20.0 && !runtime.is_complete() {
        let command = loop {
            match runtime.tick(pose, t, AutoTickInputs::default()) {
                AutoTick::Command(command) => break command,
                AutoTick::NeedsFreshInputs => continue,
            }
        };
        runtime.notify_blocking_done(t);
        let along = (pose.x_m - start.x_m).hypot(pose.y_m - start.y_m);
        for f in runtime.drain_fired() {
            if f.kind == AutoFiredKind::Trigger {
                fired.push((LABELS[f.index as usize], along));
            }
        }
        let (sin, cos) = pose.theta_rad.sin_cos();
        pose = Pose2d {
            x_m: pose.x_m + (command.vx_mps * cos - command.vy_mps * sin) * TICK_S,
            y_m: pose.y_m + (command.vx_mps * sin + command.vy_mps * cos) * TICK_S,
            theta_rad: pose.theta_rad + command.omega_rad_ps * TICK_S,
        };
        t += TICK_S;
    }
    assert!(runtime.is_complete(), "the route must finish");
    fired
}

fn at(fired: &[(&str, f64)], label: &str) -> f64 {
    fired
        .iter()
        .find(|(name, _)| *name == label)
        .unwrap_or_else(|| panic!("{label} never fired: {fired:?}"))
        .1
}

#[test]
fn the_first_leg_measures_progress_and_zones_from_where_the_robot_is_on_both_alliances() {
    for alliance in [Alliance::Blue, Alliance::Red] {
        let fired = fired_at(alliance);
        let case = format!("{alliance:?}: {fired:?}");
        // one tick at the leg's peak speed covers about 0.04 m.
        let near = |label: &str, meters: f64| (at(&fired, label) - meters).abs() < 0.1;
        assert!(
            near(LABELS[0], 2.0),
            "progress(0.5) halfway along the 4 m leg; {case}"
        );
        assert!(
            !fired.iter().any(|(name, _)| *name == LABELS[1]),
            "the robot starts inside the start zone, so it never enters it; {case}"
        );
        assert!(
            near(LABELS[2], 1.0),
            "leaves the start zone at x 3.0; {case}"
        );
        assert!(
            near(LABELS[3], 1.5),
            "enters the middle zone at x 3.5; {case}"
        );
        assert!(
            near(LABELS[4], 1.5),
            "inside the middle zone from x 3.5; {case}"
        );
        assert!(
            near(LABELS[5], 2.5),
            "leaves the middle zone at x 4.5; {case}"
        );
        assert!(
            near(LABELS[6], 2.0),
            "passes the middle zone's center at x 4.0; {case}"
        );
    }
}

#[test]
fn both_alliances_fire_the_first_legs_triggers_at_the_same_points() {
    let blue = fired_at(Alliance::Blue);
    let red = fired_at(Alliance::Red);
    let names =
        |fired: &[(&'static str, f64)]| fired.iter().map(|(name, _)| *name).collect::<Vec<_>>();
    assert_eq!(names(&blue), names(&red));
    for ((label, blue_m), (_, red_m)) in blue.iter().zip(&red) {
        assert!(
            (blue_m - red_m).abs() < 1e-6,
            "{label}: blue {blue_m}, red {red_m}"
        );
    }
}
