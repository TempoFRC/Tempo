//! A route shaped to sweep over three points, shoved sideways partway along,
//! gets back onto its planned line ahead and keeps following it: it still
//! passes over every sweep point ahead of the shove, and a whole-drive
//! trigger placed on the line after the rejoin fires where it fires on the
//! undisturbed drive.

#![allow(clippy::disallowed_methods)]

use std::sync::Arc;

use serde_json::{json, Value};
use tempo_core::auto_runtime::{
    route_from_json, AutoFiredKind, AutoPhase, AutoRuntime, AutoTick, AutoTickInputs, PlanningMode,
};
use tempo_core::field::{parse_game_pack, Alliance, GamePack, Point2d, Pose2d};

const TICK_S: f64 = 0.02;
const SWEEP: [(f64, f64); 3] = [(4.0, 5.0), (7.0, 3.0), (10.0, 5.0)];
const END: (f64, f64) = (13.0, 4.0);

fn pack() -> Arc<GamePack> {
    Arc::new(
        parse_game_pack(
            r#"
[meta]
name = "R"
year = 2026
version = 1

[field]
lengthM = 16.0
widthM = 8.0
origin = "alwaysBlue"
symmetry = "none"
"#,
        )
        .expect("pack parses"),
    )
}

/// The sweep as four legs merged by smooth junctions into one plan, with
/// whole-drive triggers at 15 % and 85 % of the drive.
fn runtime() -> AutoRuntime {
    let path = concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../tests/fixtures/sequencing/singleLeg.route.json"
    );
    let mut route: Value =
        serde_json::from_str(&std::fs::read_to_string(path).expect("route")).unwrap();
    route["startPose"] = json!([1.0, 4.0, 0.0]);
    route["config"]
        .as_object_mut()
        .unwrap()
        .remove("outputAngularAccelerationRadS2");
    let template = route["segments"][0].clone();
    let mut segments = Vec::new();
    for (i, (x, y)) in SWEEP.iter().chain(std::iter::once(&END)).enumerate() {
        let mut leg = template.clone();
        leg["target"] = json!([x, y]);
        leg["constraints"] = json!([3.0, 3.0, 4.0, 0.0, 0.0, 0.0]);
        leg["rotation"]["freeHeading"] = json!(false);
        if i > 0 {
            leg["junction"] = json!({"type": "smooth", "fraction": 1.0});
        }
        segments.push(leg);
    }
    segments[0]["triggers"] = json!([
        {"label": "early", "value": 0.15, "mode": "DRIVE_PROGRESS", "declarationId": 0},
        {"label": "late", "value": 0.85, "mode": "DRIVE_PROGRESS", "declarationId": 1}
    ]);
    route["segments"] = Value::Array(segments);
    let (mut config, start, segments) = route_from_json(&route.to_string()).expect("parses");
    config.planning_mode = PlanningMode::Replay;
    AutoRuntime::new(pack(), config, start, segments, Alliance::Blue)
}

struct Drive {
    poses: Vec<Pose2d>,
    /// where each trigger fired, by declaration
    fired: [Option<Point2d>; 2],
    replans: u32,
}

/// Drive the route on a drivetrain that does exactly what it is told,
/// moving the robot `shove` sideways once at `shove_at_s`.
fn drive(shove: (f64, f64), shove_at_s: f64) -> Drive {
    let mut rt = runtime();
    let mut pose = rt.runtime_start_pose();
    let mut out = Drive {
        poses: Vec::new(),
        fired: [None; 2],
        replans: 0,
    };
    let mut t = 0.0;
    let mut shoved = false;
    while t < 30.0 && !rt.is_complete() {
        let cmd = loop {
            match rt.tick(pose, t, AutoTickInputs::default()) {
                AutoTick::Command(cmd) => break cmd,
                AutoTick::NeedsFreshInputs => continue,
            }
        };
        for fired in rt.drain_fired() {
            if fired.kind == AutoFiredKind::Trigger {
                out.fired[fired.index as usize] = Some(Point2d::new(pose.x_m, pose.y_m));
            }
        }
        if rt.phase() == AutoPhase::Driving {
            if let Some(target) = rt.current_segment_target() {
                if (pose.x_m - target.x_m).hypot(pose.y_m - target.y_m) <= 0.05 {
                    rt.notify_segment_arrived_by_tolerance(t);
                }
            }
        } else if matches!(rt.phase(), AutoPhase::PreBlocking | AutoPhase::PostBlocking) {
            rt.notify_blocking_done(t);
        }
        out.replans = out.replans.max(rt.replan_stats().0);
        out.poses.push(pose);
        let (sin_h, cos_h) = pose.theta_rad.sin_cos();
        pose = Pose2d::new(
            pose.x_m + (cmd.vx_mps * cos_h - cmd.vy_mps * sin_h) * TICK_S,
            pose.y_m + (cmd.vx_mps * sin_h + cmd.vy_mps * cos_h) * TICK_S,
            pose.theta_rad + cmd.omega_rad_ps * TICK_S,
        );
        if !shoved && t >= shove_at_s {
            pose = Pose2d::new(pose.x_m + shove.0, pose.y_m + shove.1, pose.theta_rad);
            shoved = true;
        }
        t += TICK_S;
    }
    assert!(rt.is_complete(), "the route completes");
    out
}

fn passes_within(poses: &[Pose2d], (x, y): (f64, f64)) -> f64 {
    poses
        .iter()
        .map(|pose| (pose.x_m - x).hypot(pose.y_m - y))
        .fold(f64::INFINITY, f64::min)
}

#[test]
fn a_shoved_sweep_rejoins_its_line_and_keeps_its_triggers_in_place() {
    let calm = drive((0.0, 0.0), f64::INFINITY);
    let shoved = drive((0.0, 0.6), 1.5);
    assert!(shoved.replans > 0, "the shove replans");
    let shove_x = shoved.poses[(1.5 / TICK_S) as usize].x_m;
    for point in SWEEP.iter().filter(|(x, _)| *x > shove_x + 0.5) {
        let miss = passes_within(&shoved.poses, *point);
        assert!(
            miss < 0.15,
            "the shoved robot passes {miss} m from {point:?}"
        );
    }
    for (i, (calm, shoved)) in calm.fired.iter().zip(shoved.fired.iter()).enumerate() {
        let (calm, shoved) = (calm.expect("fires calm"), shoved.expect("fires shoved"));
        let apart = (calm.x_m - shoved.x_m).hypot(calm.y_m - shoved.y_m);
        // a trigger fires on the first loop past its point: at the sweep's
        // 3 m/s that is up to 6 cm along, so two drives a loop apart in phase
        // fire up to a loop's travel apart
        assert!(
            apart < 0.08,
            "trigger {i} fires {apart} m from where it fires calm"
        );
    }
}

/// A leg that sweeps up and over before it crosses a bump home through a
/// target on the bump, held at the crossing's heading all the way: the start
/// bias bows the line well above the straight way to the bump.
fn sweep_then_cross() -> AutoRuntime {
    let path = concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../tests/fixtures/sequencing/singleLeg.route.json"
    );
    let mut route: Value =
        serde_json::from_str(&std::fs::read_to_string(path).expect("route")).unwrap();
    route["startPose"] = json!([1.0, 4.0, 0.0]);
    route["startBias"] = json!([8.0, 5.0]);
    route["config"]
        .as_object_mut()
        .unwrap()
        .remove("outputAngularAccelerationRadS2");
    let leg = &mut route["segments"][0];
    leg["target"] = json!([14.0, 4.0]);
    leg["constraints"] = json!([3.0, 3.0, 4.0, 0.0, 0.0, 0.0]);
    leg["rotation"]["freeHeading"] = json!(false);
    leg["crossings"] = json!([{"id": "bump", "allowanceM": 0.0,
                               "target": {"xM": 11.5, "yM": 4.0, "headingRad": 0.0}}]);
    let pack = Arc::new(
        parse_game_pack(
            r#"
[meta]
name = "R"
year = 2026
version = 1

[field]
lengthM = 16.0
widthM = 8.0
origin = "alwaysBlue"
symmetry = "none"

[[terrain]]
id = "bump"
shape = "rectangle"
minM = [11.0, 2.0]
maxM = [12.0, 6.0]
"#,
        )
        .expect("pack parses"),
    );
    let (mut config, start, segments) = route_from_json(&route.to_string()).expect("parses");
    config.planning_mode = PlanningMode::Replay;
    AutoRuntime::new(pack, config, start, segments, Alliance::Blue)
}

/// The poses of [`sweep_then_cross`] driven by a drivetrain that does
/// exactly what it is told, moved `shove` once at `shove_at_s`, and whether
/// the leg was missed.
fn drive_sweep_then_cross(shove: (f64, f64, f64), shove_at_s: f64) -> (Vec<Pose2d>, bool) {
    let mut rt = sweep_then_cross();
    let mut pose = rt.runtime_start_pose();
    let mut poses = Vec::new();
    let mut t = 0.0;
    let mut shoved = false;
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
        poses.push(pose);
        let (sin_h, cos_h) = pose.theta_rad.sin_cos();
        pose = Pose2d::new(
            pose.x_m + (cmd.vx_mps * cos_h - cmd.vy_mps * sin_h) * TICK_S,
            pose.y_m + (cmd.vx_mps * sin_h + cmd.vy_mps * cos_h) * TICK_S,
            pose.theta_rad + cmd.omega_rad_ps * TICK_S,
        );
        if !shoved && t >= shove_at_s {
            pose = Pose2d::new(
                pose.x_m + shove.0,
                pose.y_m + shove.1,
                pose.theta_rad + shove.2,
            );
            shoved = true;
        }
        t += TICK_S;
    }
    assert!(rt.is_complete(), "the route completes");
    (
        poses,
        rt.missed_segments().is_empty() && rt.failed_segments().is_empty(),
    )
}

/// A shove on the sweep of a leg that then crosses a bump through its target
/// gets the robot back onto the sweep ahead, rather than onto a fresh path
/// straight to the bump, and the robot still crosses the bump through its
/// target, whether the shove turned the robot or not.
#[test]
fn a_shoved_sweep_rejoins_its_line_before_a_targeted_crossing() {
    let (calm, calm_made) = drive_sweep_then_cross((0.0, 0.0, 0.0), f64::INFINITY);
    assert!(calm_made, "the calm drive crosses the bump");
    let shove_at_s = 1.0;
    let shove_x = calm[(shove_at_s / TICK_S) as usize].x_m;
    // the sweep's highest point ahead of the shove, which a fresh path from
    // below it to the bump's entry never comes near
    let apex = calm
        .iter()
        .filter(|pose| pose.x_m > shove_x + 2.0 && pose.x_m < 10.0)
        .max_by(|a, b| a.y_m.total_cmp(&b.y_m))
        .expect("the sweep runs on ahead of the shove");
    assert!(apex.y_m > 5.5, "the sweep bows to {:.2} m", apex.y_m);
    let mut failures = Vec::new();
    for turn in [0.0, 0.03, 0.06, 0.1, 0.2, -0.1, -0.2] {
        let (shoved, made) = drive_sweep_then_cross((0.0, -0.6, turn), shove_at_s);
        let miss = passes_within(&shoved, (apex.x_m, apex.y_m));
        if !made || miss >= 0.15 {
            failures.push(format!(
                "turned {turn} rad: crossed {made}, passes {miss:.3} m from the apex ({:.2}, {:.2})",
                apex.x_m, apex.y_m
            ));
        }
    }
    assert!(failures.is_empty(), "{failures:#?}");
}
