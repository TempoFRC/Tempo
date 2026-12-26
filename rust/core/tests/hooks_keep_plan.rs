//! A command never changes the path or its timing. Two flowing legs share
//! one plan whatever `run` triggers they carry: a point, a window, a
//! condition, a match time, a whole-drive fraction or a leg-entry command
//! leaves every commanded speed bit for bit as it is without one. A trigger
//! on a leg inside the shared plan reads that leg's stretch of it.
//!
//! The route runs from (2, 2) to (4, 2), on to (6, 2) and up to (6, 4), with
//! flowing junctions, on a 16 x 8 m field.

#![allow(clippy::disallowed_methods)]

use std::sync::Arc;

use serde_json::{json, Value};
use tempo_core::auto_runtime::{
    route_from_json, AutoFiredKind, AutoPhase, AutoRuntime, AutoTick, AutoTickInputs,
};
use tempo_core::field::{parse_game_pack, Alliance, GamePack, Pose2d};

const TICK_S: f64 = 0.02;
const TOLERANCE_M: f64 = 0.05;
const HORIZON_S: f64 = 20.0;
const PACK: &str = r#"
[meta]
name = "Hooks keep the plan"
year = 2026
version = 1

[field]
lengthM = 16.0
widthM = 8.0
origin = "alwaysBlue"
symmetry = "rotational"

[[regions]]
id = "second"
shape = "rectangle"
minM = [4.8, 1.0]
maxM = [5.2, 3.0]
"#;

fn pack() -> Arc<GamePack> {
    Arc::new(parse_game_pack(PACK).expect("pack parses"))
}

fn leg(target: [f64; 2], flowing: bool) -> Value {
    let mut leg = json!({
        "target": target,
        "constraints": [2.0, 2.0, 6.0, 0.0, 0.0, 0.0],
        "rotation": {"startHeadingRad": 0.0, "faceTravel": false, "keyframes": []},
        "runBefore": [],
        "runDuring": [],
        "runAfter": [],
        "triggers": [],
        "followBase": "TRAJECTORY",
        "followScalar": 0.0,
        "curveStyle": "SMOOTH"
    });
    if flowing {
        leg["junction"] = json!({"type": "smooth", "fraction": 1.0});
    }
    leg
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
                "enabled": false,
                "trackingErrorThresholdM": 0.25,
                "minIntervalS": 0.1,
                "blendDurationS": 0.25,
                "asyncReplan": false
            },
            "translationTolM": TOLERANCE_M,
            "rotationTolRad": 0.05,
            "preplanAhead": 2
        },
        "segments": [leg([4.0, 2.0], false), leg([6.0, 2.0], true), leg([6.0, 4.0], true)]
    })
}

fn trigger(label: &str, mode: &str, value: f64) -> Value {
    json!({"label": label, "value": value, "mode": mode, "declarationId": 1})
}

fn window(label: &str, mode: &str, from: f64, to: f64) -> Value {
    let mut window = trigger(label, mode, from);
    window["endFraction"] = json!(to);
    window
}

fn condition(label: &str, kind: &str, value: f64) -> Value {
    let mut condition = json!({
        "label": label, "value": value, "mode": "CONDITION", "declarationId": 0,
        "conditionKind": kind
    });
    if kind != "PREDICATE" && kind != "REMAINING" {
        condition["conditionName"] = json!("second");
    }
    condition
}

/// One drive of the route, the robot riding its reference: every commanded
/// speed and reference pose folded into a digest, and each firing with the
/// robot's x where it fired.
struct Run {
    digest: u64,
    fired: Vec<(String, bool, f64)>,
}

fn fold(digest: &mut u64, value: f64) {
    for byte in value.to_bits().to_le_bytes() {
        *digest ^= u64::from(byte);
        *digest = digest.wrapping_mul(0x100_0000_01b3);
    }
}

fn drive(route: &Value) -> Run {
    let (mut config, start, segments) = route_from_json(&route.to_string()).expect("route lowers");
    config.planning_mode = tempo_core::auto_runtime::PlanningMode::Replay;
    let mut rt = AutoRuntime::new(pack(), config, start, segments.clone(), Alliance::Blue);
    let mut pose = rt.runtime_start_pose();
    let mut run = Run {
        digest: 0xcbf2_9ce4_8422_2325,
        fired: Vec::new(),
    };
    let mut t = 0.0;
    while t <= HORIZON_S && !rt.is_complete() {
        let command = loop {
            match rt.tick(pose, t, AutoTickInputs::default()) {
                AutoTick::Command(command) => break command,
                AutoTick::NeedsFreshInputs => continue,
            }
        };
        rt.notify_blocking_done(t);
        if rt.phase() == AutoPhase::Driving {
            if let Some(target) = rt.current_segment_target() {
                if (pose.x_m - target.x_m).hypot(pose.y_m - target.y_m) <= TOLERANCE_M {
                    rt.notify_segment_arrived_by_tolerance(t);
                }
            }
        }
        for f in rt.drain_fired() {
            let end = match f.kind {
                AutoFiredKind::Trigger => false,
                AutoFiredKind::WindowEnd => true,
                AutoFiredKind::RunDuring => {
                    run.fired.push(("entry".into(), false, pose.x_m));
                    continue;
                }
                _ => continue,
            };
            let label = segments[f.segment as usize].triggers[f.index as usize]
                .label
                .clone();
            run.fired.push((label, end, pose.x_m));
        }
        fold(&mut run.digest, command.vx_mps);
        fold(&mut run.digest, command.vy_mps);
        fold(&mut run.digest, command.omega_rad_ps);
        if let Some(reference) = rt.expected_pose(t) {
            fold(&mut run.digest, reference.x_m);
            fold(&mut run.digest, reference.y_m);
            fold(&mut run.digest, reference.theta_rad);
            pose = Pose2d {
                theta_rad: pose.theta_rad,
                ..reference
            };
        }
        t += TICK_S;
    }
    assert!(rt.is_complete(), "the route finishes within {HORIZON_S} s");
    fold(&mut run.digest, t);
    run
}

/// The route with `hooks` added to leg `index`.
fn with(index: usize, hooks: Vec<Value>) -> Value {
    let mut route = route();
    route["segments"][index]["triggers"] = json!(hooks);
    route
}

#[test]
fn no_run_trigger_changes_the_plan_or_its_timing() {
    let bare = drive(&route()).digest;
    let mut entry = route();
    entry["segments"][1]["runDuring"] = json!(["entry"]);
    let variants: Vec<(&str, Value)> = vec![
        ("point", with(1, vec![trigger("p", "PATH_PROGRESS", 0.5)])),
        (
            "point at 0",
            with(1, vec![trigger("p", "PATH_PROGRESS", 0.0)]),
        ),
        (
            "window 0..0.99",
            with(1, vec![window("w", "PATH_PROGRESS", 0.0, 0.99)]),
        ),
        (
            "window 0..1",
            with(1, vec![window("w", "PATH_PROGRESS", 0.0, 1.0)]),
        ),
        (
            "window 0.2..0.6",
            with(1, vec![window("w", "PATH_PROGRESS", 0.2, 0.6)]),
        ),
        ("passed", with(1, vec![condition("c", "PASSED", 0.0)])),
        ("entered", with(1, vec![condition("c", "ENTERED", 0.0)])),
        ("exited", with(1, vec![condition("c", "EXITED", 0.0)])),
        ("inside", with(1, vec![condition("c", "INSIDE", 0.0)])),
        ("remaining", with(1, vec![condition("c", "REMAINING", 0.5)])),
        ("when", with(1, vec![condition("c", "PREDICATE", 0.0)])),
        (
            "match time",
            with(
                1,
                vec![
                    json!({"label": "m", "value": 1.0, "mode": "AUTO_SECONDS", "declarationId": 0}),
                ],
            ),
        ),
        (
            "whole-drive point",
            with(0, vec![trigger("d", "DRIVE_PROGRESS", 0.5)]),
        ),
        (
            "whole-drive window",
            with(0, vec![window("d", "DRIVE_PROGRESS", 0.25, 0.75)]),
        ),
        (
            "point on the first leg",
            with(0, vec![trigger("p", "PATH_PROGRESS", 0.5)]),
        ),
        ("leg-entry command", entry),
    ];
    for (name, variant) in variants {
        assert_eq!(
            drive(&variant).digest,
            bare,
            "{name} changed the plan or its timing"
        );
    }
    // the digest sees a change of plan: a runAfter stops the robot at the
    // waypoint, which splits the shared plan.
    let mut stopped = route();
    stopped["segments"][0]["runAfter"] = json!(["after"]);
    assert_ne!(drive(&stopped).digest, bare);
}

/// The second leg runs 2 m from x = 4 to x = 6 inside the shared plan.
#[test]
fn a_trigger_inside_a_shared_plan_reads_its_own_leg() {
    let run = drive(&with(
        1,
        vec![
            window("w", "PATH_PROGRESS", 0.2, 0.6),
            trigger("p", "PATH_PROGRESS", 0.5),
            condition("c", "PASSED", 0.0),
        ],
    ));
    let at = |label: &str, end: bool| {
        let found: Vec<f64> = run
            .fired
            .iter()
            .filter(|(l, e, _)| l == label && *e == end)
            .map(|(_, _, x)| *x)
            .collect();
        assert_eq!(
            found.len(),
            1,
            "{label} end={end} fires once: {:?}",
            run.fired
        );
        found[0]
    };
    for (label, end, x) in [
        ("w", false, 4.4),
        ("w", true, 5.2),
        ("p", false, 5.0),
        ("c", false, 5.0),
    ] {
        let fired = at(label, end);
        assert!(
            (fired - x).abs() < 0.1,
            "{label} end={end} fired at x {fired}, not {x}"
        );
    }
}

/// A whole-drive point at half of the drive, 6 m and the few centimeters its
/// curve rounds the corner by, fires 3 m along it, on the second leg, and a
/// window on the first leg ends at its waypoint.
#[test]
fn whole_drive_and_first_leg_triggers_read_the_shared_plan() {
    let mut route = with(
        0,
        vec![
            trigger("d", "DRIVE_PROGRESS", 0.5),
            window("w", "PATH_PROGRESS", 0.0, 1.0),
        ],
    );
    route["segments"][1]["triggers"] = json!([]);
    let run = drive(&route);
    let d = run
        .fired
        .iter()
        .find(|(l, _, _)| l == "d")
        .expect("the whole-drive point fires");
    assert!((d.2 - 5.0).abs() < 0.15, "fired at x {}", d.2);
    let end = run
        .fired
        .iter()
        .find(|(l, e, _)| l == "w" && *e)
        .expect("the first leg's window ends");
    assert!(end.2 > 3.5 && end.2 < 4.1, "ended at x {}", end.2);
}
