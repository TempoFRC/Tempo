//! A route that resets odometry to its start tells the runtime so
//! (`AutoRuntime::await_start_reset`), and a pose getter may show that reset
//! some loops late: a swerve library applies it on its odometry thread and
//! the robot reads a snapshot refreshed once per loop. Until the getter shows
//! the start, or moves away from what it reported just before the reset,
//! the robot rests, no leg starts and no plan is made from the pose before
//! the reset. The first plan then starts at the reset pose and a
//! progress hook fires at its fraction of the leg, for a reset 1, 2 or 5
//! loops late on the blue alliance and 2 or 5 loops late on the red, whose
//! start is the blue one mirrored. Vision pulling the reset estimate back
//! toward the robot's true pose does not hold the route. A getter that never shows the reset holds the route for
//! `RESET_WAIT_S`, then the route drives from the poses it reports and says
//! so once.

#![allow(clippy::disallowed_methods)]

use std::ffi::c_void;
use std::ptr::null_mut;
use std::sync::Arc;

use serde_json::json;
use tempo_core::auto_log::{bit, item, LogEvent, WarningCode};
use tempo_core::auto_runtime::{
    route_from_json, AutoFiredKind, AutoPhase, AutoRuntime, AutoTick, AutoTickInputs, RESET_WAIT_S,
};
use tempo_core::ffi::{
    tempo_auto_await_start_reset_v1, tempo_auto_free, tempo_auto_new, tempo_auto_tick,
    tempo_free_pack, tempo_load_pack,
};
use tempo_core::field::{parse_game_pack, Alliance, Point2d, Pose2d};

const PACK: &str = r#"
[meta]
name = "Delayed reset"
year = 2026
version = 1
[field]
lengthM = 16.0
widthM = 8.0
origin = "alwaysBlue"
symmetry = "rotational"
"#;

const TICK_S: f64 = 0.02;
const START: Pose2d = Pose2d {
    x_m: 6.0,
    y_m: 1.5,
    theta_rad: std::f64::consts::PI,
};
/// where odometry stood before the reset: the end of the previous auto.
const STALE: Pose2d = Pose2d {
    x_m: 1.0,
    y_m: 6.0,
    theta_rad: 0.0,
};
/// halfway along the 2.24 m first leg from (6.0, 1.5) to (8.0, 2.5).
const HALFWAY: Point2d = Point2d { x_m: 7.0, y_m: 2.0 };

/// two legs; the first carries a progress hook at half its length.
fn route() -> String {
    let leg = |target: [f64; 2], triggers: serde_json::Value| {
        json!({
            "target": target,
            "constraints": [2.0, 2.0, 5.0, 0.0, 0.0, 0.0],
            "rotation": {"startHeadingRad": START.theta_rad, "faceTravel": false, "keyframes": []},
            "runBefore": [],
            "runDuring": [],
            "runAfter": [],
            "triggers": triggers,
            "followBase": "TRAJECTORY",
            "followScalar": 0.0,
            "curveStyle": "SMOOTH"
        })
    };
    json!({
        "schema": "tempo.sequencing-route/v1",
        "originAlliance": "BLUE",
        "startPose": [START.x_m, START.y_m, START.theta_rad],
        "config": {
            "planningMode": "replay",
            "robotRadiusM": 0.4,
            "gains": [3.0, 0.0, 0.1, 4.0, 0.0, 0.1],
            "replan": {
                "enabled": false,
                "trackingErrorThresholdM": 0.25,
                "minIntervalS": 0.1,
                "blendDurationS": 0.25,
                "asyncReplan": false
            },
            "translationTolM": 0.05,
            "rotationTolRad": 0.05,
            "preplanAhead": 0
        },
        "avoidZoneMask": "0",
        "segments": [
            leg([8.0, 2.5], json!([
                {"label": "spin up", "value": 0.5, "mode": "SPATIAL_PROGRESS", "declarationId": 1}
            ])),
            leg([9.5, 5.5], json!([])),
        ]
    })
    .to_string()
}

/// the route's runtime, run for `alliance`: red mirrors the blue route
/// through the field's center.
fn runtime(alliance: Alliance) -> AutoRuntime {
    let (config, start, segments) = route_from_json(&route()).unwrap();
    let mut runtime = AutoRuntime::new(
        Arc::new(parse_game_pack(PACK).unwrap()),
        config,
        start,
        segments,
        alliance,
    );
    runtime.set_log_mask(bit(item::WARNINGS));
    runtime
}

/// `point` on `alliance`: red rotates a blue point half a turn about the
/// field's center (8, 4).
fn on(alliance: Alliance, point: Point2d) -> Point2d {
    match alliance {
        Alliance::Red => Point2d::new(16.0 - point.x_m, 8.0 - point.y_m),
        _ => point,
    }
}

/// what a run did.
struct Run {
    /// the start odometry was reset to
    start: Pose2d,
    /// the first pose of the first plan
    first_plan: Option<Pose2d>,
    /// where the robot truly stood when the progress hook fired
    hook_at: Option<Point2d>,
    /// the farthest the robot truly moved before the route started its first
    /// leg
    moved_before_start_m: f64,
    /// the loop the first leg began driving on
    driving_from: Option<usize>,
    warnings: Vec<(WarningCode, String)>,
    end: Pose2d,
}

/// Drive the route on `alliance` through ideal physics, the robot truly at
/// `truth` as it starts. The getter reported `before` just before the reset;
/// `getter` answers each loop's pose from the loop's index, the robot's
/// true pose and the start odometry was reset to.
fn drive(
    alliance: Alliance,
    truth: Option<Pose2d>,
    before: Pose2d,
    mut getter: impl FnMut(usize, Pose2d, Pose2d) -> Pose2d,
) -> Run {
    let mut runtime = runtime(alliance);
    let start = runtime.runtime_start_pose();
    assert!(runtime.await_start_reset(before));
    let mut truth = truth.unwrap_or(start);
    let origin = truth;
    let mut run = Run {
        start,
        first_plan: None,
        hook_at: None,
        moved_before_start_m: 0.0,
        driving_from: None,
        warnings: Vec::new(),
        end: truth,
    };
    let mut loop_index = 0;
    while (loop_index as f64) * TICK_S < 30.0 && !runtime.is_complete() {
        let now = loop_index as f64 * TICK_S;
        let reported = getter(loop_index, truth, start);
        let command = loop {
            match runtime.tick(reported, now, AutoTickInputs::default()) {
                AutoTick::NeedsFreshInputs => continue,
                AutoTick::Command(command) => break command,
            }
        };
        runtime.notify_blocking_done(now);
        if runtime.phase() == AutoPhase::Driving && run.driving_from.is_none() {
            run.driving_from = Some(loop_index);
            run.first_plan = runtime.planned_poses(64).first().copied();
        }
        if runtime
            .drain_fired()
            .iter()
            .any(|fired| fired.kind == AutoFiredKind::Trigger)
        {
            run.hook_at
                .get_or_insert(Point2d::new(truth.x_m, truth.y_m));
        }
        if run.driving_from.is_none() {
            run.moved_before_start_m = run
                .moved_before_start_m
                .max((truth.x_m - origin.x_m).hypot(truth.y_m - origin.y_m));
        }
        // the robot follows its robot-relative command exactly
        let (sin, cos) = truth.theta_rad.sin_cos();
        truth = Pose2d {
            x_m: truth.x_m + (command.vx_mps * cos - command.vy_mps * sin) * TICK_S,
            y_m: truth.y_m + (command.vx_mps * sin + command.vy_mps * cos) * TICK_S,
            theta_rad: truth.theta_rad + command.omega_rad_ps * TICK_S,
        };
        loop_index += 1;
    }
    while let Some(event) = runtime.log_events().pop() {
        if let LogEvent::Warning { code, text } = event {
            run.warnings.push((code, text));
        }
    }
    run.end = truth;
    run
}

/// A getter that reports `STALE`, moved as the robot truly moved, until the
/// reset shows `shows_after` loops after it was made (`None`: never), then
/// the robot's true pose.
fn late(shows_after: Option<usize>) -> impl FnMut(usize, Pose2d, Pose2d) -> Pose2d {
    move |loop_index, truth, start| {
        if shows_after.is_some_and(|after| loop_index >= after) {
            truth
        } else {
            Pose2d {
                x_m: STALE.x_m + truth.x_m - start.x_m,
                y_m: STALE.y_m + truth.y_m - start.y_m,
                theta_rad: STALE.theta_rad + truth.theta_rad - start.theta_rad,
            }
        }
    }
}

fn distance(a: Point2d, b: Point2d) -> f64 {
    (a.x_m - b.x_m).hypot(a.y_m - b.y_m)
}

fn point(pose: Pose2d) -> Point2d {
    Point2d::new(pose.x_m, pose.y_m)
}

/// what a run whose getter showed the reset `late` loops late must have done.
fn assert_started_from_the_reset(alliance: Alliance, late: usize, run: &Run) {
    let case = format!("{alliance:?}, {late} loops late");
    assert_eq!(
        run.driving_from,
        Some(late),
        "{case}: the first leg starts on the first loop that shows the reset"
    );
    assert_eq!(
        run.moved_before_start_m, 0.0,
        "{case}: the robot rests until the reset shows"
    );
    let first = run.first_plan.expect("the first leg planned");
    assert!(
        distance(point(first), point(run.start)) < 0.05,
        "{case}: the first plan starts at ({:.3}, {:.3}), the start is ({:.3}, {:.3})",
        first.x_m,
        first.y_m,
        run.start.x_m,
        run.start.y_m
    );
    let hook = run.hook_at.expect("the progress hook fired");
    let halfway = on(alliance, HALFWAY);
    assert!(
        distance(hook, halfway) < 0.1,
        "{case}: the hook at 0.5 fired at ({:.3}, {:.3}), halfway is ({:.3}, {:.3})",
        hook.x_m,
        hook.y_m,
        halfway.x_m,
        halfway.y_m
    );
    let end = on(alliance, Point2d::new(9.5, 5.5));
    assert!(
        distance(point(run.end), end) < 0.06,
        "{case}: the route ends at ({:.3}, {:.3})",
        run.end.x_m,
        run.end.y_m
    );
    assert!(run.warnings.is_empty(), "{case}: {:?}", run.warnings);
}

#[test]
fn a_reset_shown_late_starts_the_route_from_the_reset_pose() {
    for late_by in [0, 1, 2, 5] {
        let run = drive(Alliance::Blue, None, STALE, late(Some(late_by)));
        assert_started_from_the_reset(Alliance::Blue, late_by, &run);
    }
}

#[test]
fn a_red_route_waits_for_the_reset_to_its_mirrored_start() {
    for late_by in [2, 5] {
        let run = drive(Alliance::Red, None, STALE, late(Some(late_by)));
        // the blue start (6.0, 1.5, 180 deg) turned half a turn about (8, 4)
        assert!(
            (run.start.x_m - 10.0).abs() < 1e-9
                && (run.start.y_m - 6.5).abs() < 1e-9
                && run.start.theta_rad.sin().abs() < 1e-9
                && run.start.theta_rad.cos() > 0.0,
            "red start {:?}",
            run.start
        );
        assert_started_from_the_reset(Alliance::Red, late_by, &run);
    }
}

#[test]
fn vision_pulling_the_reset_estimate_does_not_hold_the_route() {
    // the robot truly stands 0.6 m from the authored start, and vision had
    // the estimate there before the reset. From the reset on, each loop's
    // estimate moves with odometry and then halfway toward the vision pose,
    // so the first pose read after the reset is already 0.3 m from the
    // start, and never comes back within 0.15 m of it.
    let truth = Pose2d {
        x_m: START.x_m,
        y_m: START.y_m - 0.6,
        theta_rad: START.theta_rad,
    };
    let mut estimate: Option<Pose2d> = None;
    let mut last_truth = truth;
    let run = drive(Alliance::Blue, Some(truth), truth, |_, now_truth, start| {
        let odometry = estimate.unwrap_or(start);
        let moved = Pose2d {
            x_m: odometry.x_m + now_truth.x_m - last_truth.x_m,
            y_m: odometry.y_m + now_truth.y_m - last_truth.y_m,
            theta_rad: odometry.theta_rad + now_truth.theta_rad - last_truth.theta_rad,
        };
        last_truth = now_truth;
        let pulled = Pose2d {
            x_m: moved.x_m + 0.5 * (now_truth.x_m - moved.x_m),
            y_m: moved.y_m + 0.5 * (now_truth.y_m - moved.y_m),
            theta_rad: moved.theta_rad,
        };
        estimate = Some(pulled);
        pulled
    });
    assert_eq!(
        run.driving_from,
        Some(0),
        "the first pose after the reset left the reading from before it"
    );
    assert!(run.warnings.is_empty(), "{:?}", run.warnings);
    assert!(
        distance(point(run.end), Point2d::new(9.5, 5.5)) < 0.06,
        "the route ends at ({:.3}, {:.3})",
        run.end.x_m,
        run.end.y_m
    );
}

#[test]
fn a_reset_that_never_shows_holds_for_the_wait_then_drives_on_the_getter() {
    let run = drive(Alliance::Blue, None, STALE, late(None));
    let waited = run.driving_from.expect("the route drove") as f64 * TICK_S;
    assert!(
        (waited - RESET_WAIT_S).abs() < 1e-9,
        "the route waited {waited} s"
    );
    let poses: Vec<_> = run
        .warnings
        .iter()
        .filter(|(code, _)| *code == WarningCode::PoseReset)
        .collect();
    assert_eq!(poses.len(), 1, "{:?}", run.warnings);
    assert!(
        poses[0].1.contains("still reported") && poses[0].1.contains("vision"),
        "{}",
        poses[0].1
    );
    // the getter's frame was offset from the field throughout; the route
    // drove to its targets in that frame
    let first = run.first_plan.expect("the first leg planned");
    assert!((first.x_m - STALE.x_m).abs() < 0.05 && (first.y_m - STALE.y_m).abs() < 0.05);
}

#[test]
fn a_getter_with_no_pose_before_the_reset_waits_for_the_start() {
    let nan = Pose2d {
        x_m: f64::NAN,
        y_m: f64::NAN,
        theta_rad: f64::NAN,
    };
    let run = drive(Alliance::Blue, None, nan, late(Some(2)));
    assert_started_from_the_reset(Alliance::Blue, 2, &run);
}

#[test]
fn the_wait_is_refused_once_the_route_has_ticked() {
    let mut route = runtime(Alliance::Blue);
    route.tick(START, 0.0, AutoTickInputs::default());
    assert!(!route.await_start_reset(STALE));
}

#[test]
fn the_c_boundary_waits_for_the_reset_and_reports_refusals() {
    let pack = unsafe { tempo_load_pack(PACK.as_ptr(), PACK.len() as u32) };
    assert!(!pack.is_null());
    let json = route();
    let auto = unsafe { tempo_auto_new(pack, json.as_ptr(), json.len() as u32, 0) };
    assert!(!auto.is_null());
    unsafe {
        assert_eq!(
            tempo_auto_await_start_reset_v1(null_mut::<c_void>(), STALE.x_m, STALE.y_m, 0.0),
            -1
        );
        assert_eq!(
            tempo_auto_await_start_reset_v1(auto, STALE.x_m, STALE.y_m, STALE.theta_rad),
            1
        );
        let mut speeds = [0.0; 3];
        let mut fired = [0u32; 3 * 8];
        let mut tick = |pose: Pose2d, now: f64, speeds: &mut [f64; 3]| {
            tempo_auto_tick(
                auto,
                pose.x_m,
                pose.y_m,
                pose.theta_rad,
                now,
                0,
                0,
                0,
                std::ptr::null(),
                0,
                speeds.as_mut_ptr(),
                fired.as_mut_ptr(),
                8,
            )
        };
        for loop_index in 0..2 {
            assert!(tick(STALE, loop_index as f64 * TICK_S, &mut speeds) >= 0);
            assert_eq!(speeds, [0.0; 3], "the robot rests until the reset shows");
        }
        assert!(tick(START, 2.0 * TICK_S, &mut speeds) >= 0);
        assert!(
            speeds.iter().any(|v| *v != 0.0),
            "the route drives once the reset shows"
        );
        assert_eq!(
            tempo_auto_await_start_reset_v1(auto, STALE.x_m, STALE.y_m, STALE.theta_rad),
            0,
            "refused once running"
        );
        tempo_auto_free(auto);
        tempo_free_pack(pack);
    }
}
