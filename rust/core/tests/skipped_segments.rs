//! a leg the planner cannot route is skipped, so the auto never hangs. The skip
//! is observable: without it a route whose every leg is unplannable reports DONE
//! exactly like one that drove them all, leaving a robot that sat still through
//! auto with nothing in the log to say why (zones z4/z5/z9, failcases
//! goalInObstacle/startInObstacle/goalInAvoidZone).
//!
//! these pin the two observables: the skipped-leg list, and the leg's own
//! `runOnFailure` firing for a leg that never reached DRIVING.

use std::sync::Arc;

#[path = "support/sequencing.rs"]
mod sequencing;

use serde_json::Value;
use tempo_core::auto_runtime::{
    route_from_json, AutoFiredKind, AutoRuntime, AutoTick, AutoTickInputs,
};
use tempo_core::field::{parse_game_pack, Alliance, GamePack, Pose2d};

const TICK_S: f64 = 0.02;

fn pack() -> Arc<GamePack> {
    let toml = std::fs::read_to_string(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../tests/fixtures/planning/fields/rebuilt2026Legacy.toml"
    ))
    .expect("read rebuilt2026Legacy.toml");
    Arc::new(parse_game_pack(&toml).expect("pack parses"))
}

fn route_json(name: &str) -> Value {
    let path = sequencing::path(name, "route");
    serde_json::from_str(&std::fs::read_to_string(&path).expect("route fixture")).expect("parses")
}

/// run a lowered route to completion with instant blocking phases, no
/// physics: the poses do not matter here, only which legs the sequencer took.
/// returns (runtime, fired hook labels in order).
fn run(json: &Value) -> (AutoRuntime, Vec<(u32, AutoFiredKind)>) {
    let text = serde_json::to_string(json).expect("re-serializes");
    let (mut config, start_pose, segments) = route_from_json(&text).expect("route lowers");
    config.planning_mode = tempo_core::auto_runtime::PlanningMode::Replay;
    let mut rt = AutoRuntime::new(pack(), config, start_pose, segments, Alliance::Blue);
    let start: Pose2d = rt.runtime_start_pose();
    let mut fired = Vec::new();
    let mut t = 0.0;
    while t <= 30.0 && !rt.is_complete() {
        loop {
            match rt.tick(start, t, AutoTickInputs::default()) {
                AutoTick::Command(_) => break,
                AutoTick::NeedsFreshInputs => continue,
            }
        }
        // the wrapper seam: a simulation runs no commands, so blocking phases
        // complete on the tick they open.
        rt.notify_blocking_done(t);
        for f in rt.drain_fired() {
            fired.push((f.segment, f.kind));
        }
        t += TICK_S;
    }
    (rt, fired)
}

#[test]
fn doomed_leg_is_recorded_and_the_route_carries_on() {
    let (rt, fired) = run(&route_json("skip-doomed"));

    // leg 0's target sits behind an obstacle no route reaches; leg 1 is fine.
    assert_eq!(
        rt.skipped_segments(),
        &[0],
        "leg 0 was dropped, so it must be reported"
    );
    // the skip is a skip: leg 0's runDuring hook does not fire, leg 1 runs, and
    // the auto does not hang.
    assert!(
        !fired.iter().any(|(seg, _)| *seg == 0),
        "a skipped leg's hooks must stay unfired: {fired:?}"
    );
    assert!(
        fired
            .iter()
            .any(|(seg, kind)| *seg == 1 && *kind == AutoFiredKind::RunDuring),
        "leg 1 should still have run: {fired:?}"
    );
}

#[test]
fn a_skipped_leg_fires_its_run_on_failure() {
    // the zones z5 shape: an unplannable leg carrying giveUpAfter +
    // runOnFailure, followed by a plannable one. The leg never enters DRIVING,
    // so the wrapper's watchdog cannot fire the fallback; the skip site is the
    // only place that can.
    let mut json = route_json("skip-doomed");
    let seg0 = &mut json["segments"][0];
    seg0["failCaseTimeoutS"] = Value::from(3.0);
    seg0["failCaseLabel"] = Value::from("recover");

    let (rt, fired) = run(&json);

    assert_eq!(rt.skipped_segments(), &[0]);
    assert!(
        fired.contains(&(0, AutoFiredKind::FailCase)),
        "runOnFailure must fire for a leg that could not be planned: {fired:?}"
    );
    // ...and only once, not once per tick.
    assert_eq!(
        fired
            .iter()
            .filter(|(seg, kind)| *seg == 0 && *kind == AutoFiredKind::FailCase)
            .count(),
        1
    );
}

#[test]
fn a_healthy_route_skips_nothing() {
    let (rt, _) = run(&route_json("single-leg"));
    assert!(rt.skipped_segments().is_empty());
}

/// the sampled planned path is what the wrappers read to tell "driving a plan" from
/// "there is no plan": an all-skipped route samples empty and a driving one does not.
/// both halves are pinned here so the host-side token cannot be invalidated from the
/// core.
#[test]
fn a_route_whose_every_leg_is_doomed_samples_no_planned_path() {
    let mut json = route_json("skip-doomed");
    // keep only the unroutable leg.
    json["segments"] = Value::Array(vec![json["segments"][0].clone()]);

    let (rt, _) = run(&json);

    assert_eq!(rt.skipped_segments(), &[0]);
    assert!(
        rt.planned_poses(2).is_empty(),
        "no replanner was ever installed, so there is nothing to sample"
    );
}

#[test]
fn a_driving_route_samples_a_planned_path() {
    let json = route_json("single-leg");
    let text = serde_json::to_string(&json).expect("re-serializes");
    let (mut config, start_pose, segments) = route_from_json(&text).expect("route lowers");
    config.planning_mode = tempo_core::auto_runtime::PlanningMode::Replay;
    let mut rt = AutoRuntime::new(pack(), config, start_pose, segments, Alliance::Blue);
    let start: Pose2d = rt.runtime_start_pose();

    let mut t = 0.0;
    while t <= 5.0 && rt.planned_poses(2).is_empty() {
        loop {
            match rt.tick(start, t, AutoTickInputs::default()) {
                AutoTick::Command(_) => break,
                AutoTick::NeedsFreshInputs => continue,
            }
        }
        // a leg's first tick opens the blocking phase with its plan parked on the probe;
        // the wrapper seam closes it, and the plan moves onto the replanner.
        rt.notify_blocking_done(t);
        t += TICK_S;
    }

    assert_eq!(
        rt.planned_poses(2).len(),
        2,
        "a route that is driving has a path to sample"
    );
}

#[test]
fn a_leg_whose_route_vanishes_during_run_before_is_skipped() {
    // the leg plans while its runBefore runs, then the robot is shoved out of
    // the region the leg must stay within: there is no route when the
    // blocking hooks end. The leg is recorded as skipped and its
    // runOnFailure fires, so a route that never drove it does not read as
    // one that did.
    let mut json = route_json("single-leg");
    json["startPose"] = serde_json::json!([2.5, 6.5, 0.0]);
    let seg0 = &mut json["segments"][0];
    seg0["target"] = serde_json::json!([2.6, 4.0]);
    seg0["runBefore"] = serde_json::json!(["b1"]);
    seg0["keepIn"] =
        serde_json::json!([{"type": "rect", "minX": 2.1, "minY": 1.5, "maxX": 3.2, "maxY": 7.0}]);
    seg0["failCaseTimeoutS"] = Value::from(3.0);
    seg0["failCaseLabel"] = Value::from("recover");
    let text = serde_json::to_string(&json).expect("re-serializes");
    let (mut config, start_pose, segments) = route_from_json(&text).expect("route lowers");
    config.planning_mode = tempo_core::auto_runtime::PlanningMode::Replay;
    let mut rt = AutoRuntime::new(pack(), config, start_pose, segments, Alliance::Blue);
    let start = rt.runtime_start_pose();
    let _ = rt.tick(start, 0.0, AutoTickInputs::default());
    assert!(
        rt.skipped_segments().is_empty(),
        "the leg plans at its start"
    );
    let shoved = Pose2d {
        x_m: 1.5,
        y_m: 6.5,
        theta_rad: 0.0,
    };
    let _ = rt.tick(shoved, TICK_S, AutoTickInputs::default());
    rt.notify_blocking_done(TICK_S);
    assert_eq!(rt.skipped_segments(), &[0]);
    let fired: Vec<_> = rt
        .drain_fired()
        .into_iter()
        .map(|f| (f.segment, f.kind))
        .collect();
    assert!(
        fired.contains(&(0, AutoFiredKind::FailCase)),
        "runOnFailure fires for the leg: {fired:?}"
    );
}

/// A route that caps the turn rate of a travel-facing leg and states no
/// angular acceleration is refused as it is read, naming the leg, where the
/// leg would otherwise be skipped: this one starts 0.55 m from the field
/// edge facing 99 degrees off its way, inside the outline's 0.62 m
/// circumradius, and its lagging heading has no route there. With the
/// acceleration limit every binding writes, the leg plans.
#[test]
fn a_rate_capped_travel_facing_leg_without_an_angular_acceleration_is_refused() {
    let toml = std::fs::read_to_string(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../assets/fields/rebuilt-2026.toml"
    ))
    .expect("read the shipped pack");
    let pack = Arc::new(parse_game_pack(&toml).expect("pack parses"));
    let half = 0.44;
    let route = serde_json::json!({
        "schema": "tempo.sequencing-route/v1",
        "originAlliance": "BLUE",
        "startPose": [8.583774351088238, 0.5513877984766933, 0.2601051839542805],
        "config": {
            "robotRadiusM": half * std::f64::consts::SQRT_2,
            "gains": [3.0, 0.0, 0.1, 4.0, 0.0, 0.1],
            "replan": {"enabled": true, "trackingErrorThresholdM": 0.25, "minIntervalS": 0.1,
                       "blendDurationS": 0.25, "asyncReplan": false},
            "translationTolM": 0.05, "rotationTolRad": 0.0523, "preplanAhead": 2,
            "maxAngularVelocityRadS": 3.0, "followerLatencyS": 0.0,
            "footprint": [[-half, -half], [half, -half], [half, half], [-half, half]],
            "footprintPlainCircle": false,
            "planningMode": "replay"
        },
        "avoidZoneMask": pack.default_avoid_mask().to_string(),
        "segments": [{
            "target": [6.41159438980555, 5.0898247482001135],
            "constraints": [4.5, 6.0, 8.0, 0.0, 0.0, 0.0],
            "rotation": {"startHeadingRad": 0.2601051839542805, "faceTravel": true,
                         "keyframes": []},
            "runBefore": [], "runDuring": [], "runAfter": [], "triggers": [],
            "hasUntil": false, "followBase": "TRAJECTORY", "followScalar": 0.0,
            "curveStyle": "SMOOTH"
        }]
    });
    let refusal = route_from_json(&route.to_string()).unwrap_err();
    assert!(
        refusal.starts_with("segments[0]: a travel-facing leg under a turn-rate cap"),
        "{refusal}"
    );
    let mut route = route;
    route["config"]["outputAngularAccelerationRadS2"] = serde_json::json!(30.0);
    let (config, start_pose, segments) = route_from_json(&route.to_string()).expect("route lowers");
    let mut rt = AutoRuntime::new(pack, config, start_pose, segments, Alliance::Blue);
    let start = rt.runtime_start_pose();
    let mut t = 0.0;
    while t <= 1.0 && !rt.is_complete() {
        loop {
            match rt.tick(start, t, AutoTickInputs::default()) {
                AutoTick::Command(_) => break,
                AutoTick::NeedsFreshInputs => continue,
            }
        }
        rt.notify_blocking_done(t);
        rt.drain_fired();
        t += TICK_S;
    }
    assert!(rt.skipped_segments().is_empty(), "the leg planned");
}
