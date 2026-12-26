//! `matchTime` counts on the auto's clock. A route that runs as a later step of
//! a larger auto is told when that auto started; without the anchor its clock
//! starts at its own first tick.

#![allow(clippy::disallowed_methods)]

use std::ffi::c_void;
use std::ptr::null_mut;

use serde_json::json;
use tempo_core::auto_runtime::{
    route_from_json, AutoFiredKind, AutoPhase, AutoRuntime, AutoTick, AutoTickInputs,
};
use tempo_core::ffi::{
    tempo_auto_free, tempo_auto_new, tempo_auto_set_auto_start, tempo_auto_tick, tempo_free_pack,
    tempo_load_pack,
};
use tempo_core::field::{parse_game_pack, Alliance, Pose2d};
use tempo_core::follower::ChassisSpeeds;

const PACK: &str = r#"
[meta]
name = "Auto clock"
year = 2026
version = 1
[field]
lengthM = 20.0
widthM = 20.0
origin = "alwaysBlue"
"#;

/// one slow leg carrying `matchTime` triggers at the given seconds.
fn route(match_times: &[f64]) -> String {
    let triggers: Vec<_> = match_times
        .iter()
        .enumerate()
        .map(|(i, at)| json!({"label": format!("at-{i}"), "mode": "AUTO_SECONDS", "value": at}))
        .collect();
    json!({
        "schema": "tempo.sequencing-route/v1",
        "originAlliance": "BLUE",
        "startPose": [2.0, 5.0, 0.0],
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
        "segments": [{
            "target": [12.0, 5.0],
            "constraints": [1.0, 1.0, 5.0, 0.0, 0.0, 0.0],
            "rotation": {"startHeadingRad": 0.0, "faceTravel": false, "keyframes": []},
            "runBefore": [],
            "runDuring": [],
            "runAfter": [],
            "triggers": triggers,
            "followBase": "TRAJECTORY",
            "followScalar": 0.0,
            "curveStyle": "SMOOTH"
        }]
    })
    .to_string()
}

fn runtime(match_times: &[f64]) -> AutoRuntime {
    runtime_from(&route(match_times))
}

fn runtime_from(json: &str) -> AutoRuntime {
    let (config, start, segments) = route_from_json(json).unwrap();
    AutoRuntime::new(
        std::sync::Arc::new(parse_game_pack(PACK).unwrap()),
        config,
        start,
        segments,
        Alliance::Blue,
    )
}

const START: Pose2d = Pose2d {
    x_m: 2.0,
    y_m: 5.0,
    theta_rad: 0.0,
};

/// the route time of each tick on which a trigger fired, ticking from `from_s`.
fn fire_times(runtime: &mut AutoRuntime, from_s: f64, ticks: usize) -> Vec<(u32, f64)> {
    let mut fired = Vec::new();
    for tick in 0..ticks {
        let now = from_s + tick as f64 * 0.02;
        runtime.tick(START, now, AutoTickInputs::default());
        for event in runtime.drain_fired() {
            fired.push((event.index, now));
        }
    }
    fired
}

#[test]
fn without_an_anchor_the_clock_starts_at_the_first_tick() {
    let mut route = runtime(&[1.0]);
    let fired = fire_times(&mut route, 5.0, 80);
    assert_eq!(fired.len(), 1);
    assert!((fired[0].1 - 6.0).abs() < 1e-9, "fired at {}", fired[0].1);
    assert!((route.elapsed_s(6.5) - 1.5).abs() < 1e-12);
}

#[test]
fn an_anchored_clock_counts_from_the_auto_start() {
    // the auto started 3 s before this route's time zero.
    let mut route = runtime(&[2.0, 4.0]);
    assert!(route.set_auto_start_time(-3.0));
    assert!((route.elapsed_s(0.0) - 3.0).abs() < 1e-12);
    let fired = fire_times(&mut route, 0.0, 80);
    // 2 s into the auto had already passed when the route started, so it fires
    // on the first tick; 4 s into the auto is 1 s into the route.
    assert_eq!(fired.len(), 2, "{fired:?}");
    assert_eq!(fired[0], (0, 0.0));
    assert_eq!(fired[1].0, 1);
    assert!((fired[1].1 - 1.0).abs() < 1e-9, "fired at {}", fired[1].1);
}

#[test]
fn the_anchor_is_refused_after_the_first_tick_and_for_a_nonfinite_time() {
    let mut route = runtime(&[1.0]);
    assert!(!route.set_auto_start_time(f64::NAN));
    assert!(!route.set_auto_start_time(f64::INFINITY));
    route.tick(START, 5.0, AutoTickInputs::default());
    assert!(!route.set_auto_start_time(0.0));
    assert!((route.elapsed_s(5.5) - 0.5).abs() < 1e-12);
}

#[test]
fn the_c_boundary_anchors_the_clock_and_reports_refusals() {
    let pack = unsafe { tempo_load_pack(PACK.as_ptr(), PACK.len() as u32) };
    assert!(!pack.is_null());
    let json = route(&[4.0]);
    let auto = unsafe { tempo_auto_new(pack, json.as_ptr(), json.len() as u32, 0) };
    assert!(!auto.is_null());
    unsafe {
        assert_eq!(tempo_auto_set_auto_start(null_mut::<c_void>(), -3.0), -1);
        assert_eq!(tempo_auto_set_auto_start(auto, f64::NAN), 0);
        assert_eq!(tempo_auto_set_auto_start(auto, -3.0), 1);
        assert_eq!(
            tempo_auto_set_auto_start(auto, -1.0),
            0,
            "the anchor is set once"
        );
        let mut speeds = [0.0; 3];
        let mut fired = [0u32; 3 * 8];
        let mut first_fire = None;
        for tick in 0..80 {
            let now = tick as f64 * 0.02;
            let n = tempo_auto_tick(
                auto,
                START.x_m,
                START.y_m,
                START.theta_rad,
                now,
                0,
                0,
                0,
                std::ptr::null(),
                0,
                speeds.as_mut_ptr(),
                fired.as_mut_ptr(),
                8,
            );
            assert!(n >= 0);
            if n > 0 && first_fire.is_none() {
                assert_eq!(fired[1], 1, "a trigger fired");
                first_fire = Some(now);
            }
        }
        let at = first_fire.expect("the matchTime trigger fired");
        assert!((at - 1.0).abs() < 1e-9, "fired at {at}");
        assert_eq!(
            tempo_auto_set_auto_start(auto, 0.0),
            0,
            "refused once running"
        );
        tempo_auto_free(auto);
        tempo_free_pack(pack);
    }
}

/// the route second of each tick through the C boundary on which a trigger
/// fired and of the first tick that commanded motion, the pose non-finite
/// over `lost` route seconds; every tick without a pose commands a stop.
fn c_boundary_fire_and_drive(lost: std::ops::Range<f64>) -> (Vec<f64>, Option<f64>) {
    let pack = unsafe { tempo_load_pack(PACK.as_ptr(), PACK.len() as u32) };
    assert!(!pack.is_null());
    let json = route(&[2.0]);
    let auto = unsafe { tempo_auto_new(pack, json.as_ptr(), json.len() as u32, 0) };
    assert!(!auto.is_null());
    let mut fired_at = Vec::new();
    let mut moving = None;
    unsafe {
        let mut speeds = [f64::NAN; 3];
        let mut fired = [0u32; 3 * 8];
        let mut last_speed = (0.0_f64, 0.0_f64);
        for tick in 0..400 {
            let now = tick as f64 * 0.02;
            let pose = if lost.contains(&now) { LOST } else { START };
            let n = tempo_auto_tick(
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
            );
            assert!(n >= 0, "tick at {now} returned {n}");
            for event in fired.chunks(3).take(n as usize) {
                assert_eq!(event[1], 1, "a trigger fired");
                fired_at.push(now);
            }
            if lost.contains(&now) {
                // a tick without a pose slows the command toward rest within
                // the leg's limits, never speeding it up
                let speed = speeds[0].hypot(speeds[1]);
                assert!(
                    speed <= last_speed.0 + 1e-12 && speeds[2].abs() <= last_speed.1 + 1e-12,
                    "a tick without a pose slows, at {now}: {speeds:?}"
                );
            } else if speeds[0] != 0.0 {
                moving = moving.or(Some(now));
            }
            last_speed = (speeds[0].hypot(speeds[1]), speeds[2].abs());
        }
        tempo_auto_free(auto);
        tempo_free_pack(pack);
    }
    (fired_at, moving)
}

/// a tick without a pose reaches the route through the C boundary: with the
/// pose missing for the first 3 s, `matchTime(2)` fires 2 s into the auto and
/// the leg drives only once the pose arrives; with the pose lost from 1 s to
/// 5 s it fires at 2 s, during the loss.
#[test]
fn the_c_boundary_runs_the_route_clock_without_a_pose() {
    let (fired, moving) = c_boundary_fire_and_drive(0.0..3.0);
    assert_eq!(fired.len(), 1, "{fired:?}");
    assert!((fired[0] - 2.0).abs() < 1e-9, "fired at {}", fired[0]);
    let moving = moving.expect("the leg drives once the pose arrives");
    assert!(moving >= 3.0 - 1e-9, "drove at {moving} without a pose");

    let (fired, moving) = c_boundary_fire_and_drive(1.0..5.0);
    assert_eq!(fired.len(), 1, "{fired:?}");
    assert!((fired[0] - 2.0).abs() < 1e-9, "fired at {}", fired[0]);
    assert!(
        moving.is_some_and(|at| at < 1.0),
        "the leg drove before the loss"
    );
}

/// a clock that jumps 100 s partway into a leg, forward or back, carries the
/// route's timers with it: a `matchTime(2)` moment fires 2 s into the route
/// and the leg's 3 s give-up time ends it with its fail case 3 s in, as on a
/// clock that never jumped.
#[test]
fn a_clock_jump_keeps_match_time_and_the_leg_timeout_on_the_route_clock() {
    let mut json: serde_json::Value = serde_json::from_str(&route(&[2.0])).unwrap();
    let leg = &mut json["segments"][0];
    leg["timeoutS"] = json!(3.0);
    leg["failCaseTimeoutS"] = json!(3.0);
    leg["failCaseLabel"] = json!("fallback");
    let json = json.to_string();
    for jump in [0.0, 100.0, -100.0] {
        let mut runtime = runtime_from(&json);
        let mut trigger = None;
        let mut fail_case = None;
        let mut left_driving = None;
        for tick in 0..250 {
            let route_s = tick as f64 * 0.02;
            let now = if tick < 50 { route_s } else { route_s + jump };
            runtime.tick(START, now, AutoTickInputs::default());
            if tick == 50 {
                assert!(
                    (runtime.segment_elapsed_s(now) - 1.0).abs() < 1e-9,
                    "jump {jump}: the leg is 1 s old, read {}",
                    runtime.segment_elapsed_s(now)
                );
                assert!(
                    (runtime.elapsed_s(now) - 1.0).abs() < 1e-9,
                    "jump {jump}: the auto clock reads {}",
                    runtime.elapsed_s(now)
                );
            }
            for event in runtime.drain_fired() {
                match event.kind {
                    AutoFiredKind::Trigger => trigger = trigger.or(Some(route_s)),
                    AutoFiredKind::FailCase => fail_case = fail_case.or(Some(route_s)),
                    _ => {}
                }
            }
            if left_driving.is_none() && runtime.phase() != AutoPhase::Driving {
                left_driving = Some(route_s);
            }
        }
        let trigger = trigger.expect("the matchTime moment fired");
        let fail_case = fail_case.expect("the give-up time fired the fail case");
        assert!(
            (trigger - 2.0).abs() < 0.03,
            "jump {jump}: fired at {trigger}"
        );
        assert!(
            (fail_case - 3.0).abs() < 0.03,
            "jump {jump}: gave up at {fail_case}"
        );
        assert_eq!(left_driving, Some(fail_case), "jump {jump}");
    }
}

/// a runBefore hook reported done on a clock that stepped 100 s back reads the
/// step as a jump: the auto clock carries on from where it was. A hook
/// reported done 10 s after the last tick, with no ticks between, is the hook
/// taking 10 s, and the auto clock counts them.
#[test]
fn a_host_signal_after_a_backward_step_keeps_the_auto_clock() {
    let mut json: serde_json::Value = serde_json::from_str(&route(&[])).unwrap();
    json["segments"][0]["runBefore"] = json!(["prepare"]);
    let json = json.to_string();

    let mut stepped = runtime_from(&json);
    stepped.tick(START, 100.0, AutoTickInputs::default());
    assert_eq!(stepped.phase(), AutoPhase::PreBlocking);
    stepped.notify_blocking_done(0.0);
    assert_eq!(stepped.phase(), AutoPhase::Driving);
    assert!(
        (stepped.elapsed_s(0.0) - 0.02).abs() < 1e-9,
        "the auto clock reads {}",
        stepped.elapsed_s(0.0)
    );
    assert_eq!(stepped.segment_elapsed_s(0.0), 0.0);

    let mut waited = runtime_from(&json);
    waited.tick(START, 100.0, AutoTickInputs::default());
    waited.notify_blocking_done(110.0);
    assert_eq!(waited.elapsed_s(110.0), 10.0);
    waited.tick(START, 110.0, AutoTickInputs::default());
    assert_eq!(waited.elapsed_s(110.0), 10.0);
    assert_eq!(waited.segment_elapsed_s(110.0), 0.0);
}

/// a route with a `matchTime(4)` moment and a 6 s give-up time with a fail
/// case on its one leg.
fn timed_route() -> String {
    let mut json: serde_json::Value = serde_json::from_str(&route(&[4.0])).unwrap();
    let leg = &mut json["segments"][0];
    leg["timeoutS"] = json!(6.0);
    leg["failCaseTimeoutS"] = json!(6.0);
    leg["failCaseLabel"] = json!("fallback");
    json.to_string()
}

const LOST: Pose2d = Pose2d {
    x_m: f64::NAN,
    y_m: 5.0,
    theta_rad: 0.0,
};

/// the route second of each tick on which a trigger and a fail case first
/// fired, the pose lost over `lost` route seconds and the clock stepped by
/// `jump` from route second 5 on.
fn fire_times_across_a_loss(
    runtime: &mut AutoRuntime,
    lost: std::ops::Range<f64>,
    jump: f64,
    ticks: usize,
) -> (Option<f64>, Option<f64>) {
    let mut trigger = None;
    let mut fail_case = None;
    for tick in 0..ticks {
        let route_s = tick as f64 * 0.02;
        let now = if route_s < 5.0 {
            route_s
        } else {
            route_s + jump
        };
        let pose = if lost.contains(&route_s) { LOST } else { START };
        runtime.tick(pose, now, AutoTickInputs::default());
        for event in runtime.drain_fired() {
            match event.kind {
                AutoFiredKind::Trigger => trigger = trigger.or(Some(route_s)),
                AutoFiredKind::FailCase => fail_case = fail_case.or(Some(route_s)),
                _ => {}
            }
        }
    }
    (trigger, fail_case)
}

/// the timers that need no pose run on real time while the pose is lost,
/// with or without a clock jump inside the loss: a `matchTime(4)` moment
/// fires 4 s into the route and the 6 s give-up time ends the leg 6 s in,
/// with the pose lost from 1 s to 7 s.
#[test]
fn a_stretch_of_ticks_without_a_pose_is_route_time() {
    for jump in [0.0, 100.0, -100.0] {
        let mut runtime = runtime_from(&timed_route());
        let (trigger, fail_case) = fire_times_across_a_loss(&mut runtime, 1.0..7.0, jump, 400);
        let trigger = trigger.expect("the matchTime moment fired");
        let fail_case = fail_case.expect("the give-up time fired the fail case");
        assert!(
            (trigger - 4.0).abs() < 0.03,
            "jump {jump}: fired at {trigger}"
        );
        assert!(
            (fail_case - 6.0).abs() < 0.03,
            "jump {jump}: gave up at {fail_case}"
        );
    }
}

/// a pose that never comes back: 1 s with a pose, then 120 s without. The
/// `matchTime(4)` moment fires at 4 s and the leg gives up at 6 s, missed,
/// with its fail case, and the route ends.
#[test]
fn a_pose_that_never_returns_still_runs_the_route_timers() {
    let mut runtime = runtime_from(&timed_route());
    let (trigger, fail_case) =
        fire_times_across_a_loss(&mut runtime, 1.0..f64::INFINITY, 0.0, 6050);
    let trigger = trigger.expect("the matchTime moment fired");
    let fail_case = fail_case.expect("the give-up time fired the fail case");
    assert!((trigger - 4.0).abs() < 0.03, "fired at {trigger}");
    assert!((fail_case - 6.0).abs() < 0.03, "gave up at {fail_case}");
    assert_eq!(
        runtime.missed_segments(),
        &[0],
        "no pose confirms an arrival"
    );
    assert_eq!(runtime.phase(), AutoPhase::Done);
}

/// the route second of each tick on which a trigger fired and of the tick the
/// leg started driving, the pose missing for the route's first `lost_s`
/// seconds.
fn fire_and_start_with_the_pose_missing_until(
    runtime: &mut AutoRuntime,
    lost_s: f64,
) -> (Vec<f64>, Option<f64>) {
    let mut fired = Vec::new();
    let mut driving = None;
    for tick in 0..300 {
        let now = tick as f64 * 0.02;
        let pose = if now < lost_s { LOST } else { START };
        runtime.tick(pose, now, AutoTickInputs::default());
        for event in runtime.drain_fired() {
            if event.kind == AutoFiredKind::Trigger {
                fired.push(now);
            }
        }
        if runtime.phase() == AutoPhase::Driving {
            driving = driving.or(Some(now));
        }
    }
    (fired, driving)
}

/// with the pose missing for the route's first 3 s, the auto clock still
/// starts at the first tick: a `matchTime(2)` moment fires 2 s in, while no
/// leg has started, and the leg starts on the first tick with a pose.
#[test]
fn a_pose_missing_at_the_start_leaves_the_auto_clock_at_the_first_tick() {
    let mut route = runtime(&[2.0]);
    let (fired, driving) = fire_and_start_with_the_pose_missing_until(&mut route, 3.0);
    assert_eq!(fired.len(), 1, "{fired:?}");
    assert!((fired[0] - 2.0).abs() < 1e-9, "fired at {}", fired[0]);
    let driving = driving.expect("the leg starts once a pose arrives");
    assert!((driving - 3.0).abs() < 1e-9, "the leg started at {driving}");
    assert!((route.elapsed_s(3.0) - 3.0).abs() < 1e-9);
}

/// an anchored clock counts from the anchor while the pose is missing: with
/// the auto started 1 s before the route's time zero, `matchTime(2)` fires 1 s
/// into the route, with no pose until 3 s.
#[test]
fn an_anchored_clock_fires_its_moments_before_the_first_pose() {
    let mut route = runtime(&[2.0]);
    assert!(route.set_auto_start_time(-1.0));
    let (fired, driving) = fire_and_start_with_the_pose_missing_until(&mut route, 3.0);
    assert_eq!(fired.len(), 1, "{fired:?}");
    assert!((fired[0] - 1.0).abs() < 1e-9, "fired at {}", fired[0]);
    assert!((driving.expect("the leg starts") - 3.0).abs() < 1e-9);
}

/// a leg that gives up while the pose is lost ends as missed, and the route
/// starts the next leg from the last pose seen. That leg holds too: its
/// reference waits at its start and the robot is told to stop until the
/// pose returns, and then it drives.
#[test]
fn the_leg_after_a_give_up_without_a_pose_holds_until_the_pose_returns() {
    let mut json: serde_json::Value = serde_json::from_str(&route(&[])).unwrap();
    json["segments"][0]["timeoutS"] = json!(3.0);
    json["segments"][0]["failCaseTimeoutS"] = json!(3.0);
    json["segments"][0]["failCaseLabel"] = json!("fallback");
    let mut next = json["segments"][0].clone();
    next["target"] = json!([2.0, 12.0]);
    for key in ["timeoutS", "failCaseTimeoutS", "failCaseLabel"] {
        next.as_object_mut().unwrap().remove(key);
    }
    json["segments"].as_array_mut().unwrap().push(next);
    let mut runtime = runtime_from(&json.to_string());
    let mut fail_case = None;
    let mut held = None;
    for tick in 0..500 {
        let now = tick as f64 * 0.02;
        let pose = if (1.0..8.0).contains(&now) {
            LOST
        } else {
            START
        };
        let command = runtime.tick(pose, now, AutoTickInputs::default());
        for event in runtime.drain_fired() {
            if event.kind == AutoFiredKind::FailCase {
                assert_eq!(event.segment, 0);
                fail_case = fail_case.or(Some(now));
            }
        }
        if (3.1..8.0).contains(&now) {
            assert_eq!(runtime.current_segment_index(), 1, "at {now}");
            assert_eq!(runtime.phase(), AutoPhase::Driving, "at {now}");
            assert_eq!(command, AutoTick::Command(ChassisSpeeds::ZERO), "at {now}");
            let reference = runtime.current_target_state(now).unwrap().position;
            let held = *held.get_or_insert(reference);
            assert!(
                (reference.x_m - held.x_m).abs() < 1e-9 && (reference.y_m - held.y_m).abs() < 1e-9,
                "the next leg's reference moved to {reference:?} at {now}"
            );
        }
    }
    let fail_case = fail_case.expect("the give-up time fired the fail case");
    assert!((fail_case - 3.0).abs() < 0.03, "gave up at {fail_case}");
    assert_eq!(runtime.missed_segments(), &[0]);
    let held = held.expect("the next leg drove without a pose");
    assert!(
        (held.x_m - 2.0).abs() < 1e-6 && (held.y_m - 5.0).abs() < 1e-6,
        "{held:?}"
    );
    let driven = runtime.current_target_state(9.98).unwrap().position;
    assert!(
        driven.y_m > held.y_m + 0.1,
        "the next leg drives once the pose returns: {held:?} -> {driven:?}"
    );
}

/// how far ahead of the robot the leg's reference sits on the first tick
/// with a pose after `lost_s` seconds without one; `jump` steps the clock by
/// that many seconds halfway through the loss. The robot tracks the
/// reference exactly for 2 s, cruising at 1 m/s, then stands still while its
/// pose is lost.
fn reference_lead_after_losing_the_pose_for(lost_s: f64, jump: f64) -> f64 {
    let mut runtime = runtime(&[]);
    let lost = LOST;
    let lost_from = 2.0;
    let mut robot = START;
    for tick in 0.. {
        let route_s = tick as f64 * 0.02;
        let now = if route_s < lost_from + lost_s / 2.0 {
            route_s
        } else {
            route_s + jump
        };
        if route_s < lost_from - 1e-9 {
            if let Some(state) = runtime.current_target_state(now) {
                robot = Pose2d::new(state.position.x_m, state.position.y_m, 0.0);
            }
            runtime.tick(robot, now, AutoTickInputs::default());
        } else if route_s < lost_from + lost_s - 1e-9 {
            runtime.tick(lost, now, AutoTickInputs::default());
        } else {
            runtime.tick(robot, now, AutoTickInputs::default());
            assert_eq!(runtime.phase(), AutoPhase::Driving);
            let reference = runtime.current_target_state(now).expect("a leg is driving");
            return reference.position.x_m - robot.x_m;
        }
    }
    unreachable!()
}

/// while the pose is lost the robot is told to stop and the leg holds: its
/// reference waits where the loss began, one 2 cm tick past the robot's last
/// pose, and the first tick with a pose finds it there after a loss of any
/// length, on either side of the 5 s clock-jump threshold and across a clock
/// jump. The auto's own timers keep counting route time through the loss.
#[test]
fn a_leg_holds_its_reference_through_a_pose_loss_of_any_length() {
    for (lost_s, jump) in [
        (3.0, 0.0),
        (4.9, 0.0),
        (5.1, 0.0),
        (6.0, 0.0),
        (3.0, 100.0),
        (3.0, -100.0),
    ] {
        let lead = reference_lead_after_losing_the_pose_for(lost_s, jump);
        assert!(
            (lead - 0.02).abs() < 1e-6,
            "after {lost_s} s without a pose, jump {jump}, the reference is {lead} m ahead"
        );
    }
}

/// A leg 7.5 cm short waits for settling or for a host controller. A leg
/// at the target but 0.2 rad short waits for its heading. Lose the pose
/// half a second before each watchdog ends the leg.
#[test]
fn a_pose_loss_leaves_an_armed_progress_watchdog_the_time_it_had_left() {
    for (host, heading) in [(false, false), (true, false), (false, true)] {
        let mut data: serde_json::Value = serde_json::from_str(&route(&[])).unwrap();
        data["config"]["gains"][0] = json!(1.0);
        data["segments"][0]["hookPaced"] = json!(host);
        if heading {
            data["segments"][0]["rotation"]["keyframes"] = json!([[1.0, 0.0]]);
        }
        let finish = |loss: std::ops::Range<usize>, jump: f64| {
            let mut leg = runtime_from(&data.to_string());
            let mut pose = START;
            for tick in 0..1000 {
                let now = tick as f64 * 0.02 + if tick >= loss.start + 75 { jump } else { 0.0 };
                if let Some(state) = leg.current_target_state(now) {
                    pose.x_m = state.position.x_m.min(if heading { 12.0 } else { 11.925 });
                    pose.theta_rad = if heading { 0.2 } else { 0.0 };
                }
                let sample = if loss.contains(&tick) { LOST } else { pose };
                leg.tick(sample, now, AutoTickInputs::default());
                if leg.phase() == AutoPhase::Done {
                    assert_eq!(!leg.missed_segments().is_empty(), host || heading);
                    return tick;
                }
            }
            panic!("watchdog did not end the leg");
        };
        let end = finish(0..0, 0.0);
        let start = end - 25;
        for jump in [0.0, 100.0, -100.0] {
            let after = finish(start..start + 150, jump);
            assert!(
                after.abs_diff(end + 150) <= 1,
                "host {host}, heading {heading}, jump {jump}: {end} ticks became {after}"
            );
        }
    }
}

/// the leg resumes from the command it was executing when the pose was lost,
/// less what one 20 ms stop at 1 m/s^2 takes off it: cruising at 1 m/s, a
/// one-tick loss resumes near 0.98 m/s, not from rest. The runtime hands the
/// leg the loss before its own stop clears that command.
#[test]
fn a_one_tick_pose_loss_resumes_near_cruise() {
    let mut runtime = runtime(&[]);
    let mut robot = START;
    let mut now = 0.0;
    while now < 3.0 - 1e-9 {
        if let Some(state) = runtime.current_target_state(now) {
            robot = Pose2d::new(state.position.x_m, state.position.y_m, 0.0);
        }
        runtime.tick(robot, now, AutoTickInputs::default());
        now += 0.02;
    }
    runtime.tick(LOST, now, AutoTickInputs::default());
    now += 0.02;
    let AutoTick::Command(command) = runtime.tick(robot, now, AutoTickInputs::default()) else {
        panic!("the leg drives");
    };
    let speed = command.vx_mps.hypot(command.vy_mps);
    assert!(
        (0.9..=1.0).contains(&speed),
        "the first command after a one-tick loss is {speed} m/s"
    );
}

/// one leg with triggers on the leg's clock: 2 s and 8 s into the leg, and a
/// quarter of its planned duration, about 2.75 s. `give_up_s` adds a give-up
/// time with a fail case.
fn leg_clock_route(give_up_s: Option<f64>) -> String {
    let mut json: serde_json::Value = serde_json::from_str(&route(&[])).unwrap();
    let leg = &mut json["segments"][0];
    leg["triggers"] = json!([
        {"label": "two", "mode": "SEGMENT_SECONDS", "value": 2.0},
        {"label": "eight", "mode": "SEGMENT_SECONDS", "value": 8.0},
        {"label": "quarter", "mode": "FRACTION", "value": 0.25}
    ]);
    if let Some(give_up_s) = give_up_s {
        leg["timeoutS"] = json!(give_up_s);
        leg["failCaseTimeoutS"] = json!(give_up_s);
        leg["failCaseLabel"] = json!("fallback");
    }
    json.to_string()
}

/// every trigger and fail case fired over `ticks`, with the tick's time, the
/// pose lost over `lost`. The robot stands at the route's start.
fn fired_across_a_loss(
    json: &str,
    lost: std::ops::Range<f64>,
    ticks: usize,
) -> Vec<(AutoFiredKind, u32, f64)> {
    let mut runtime = runtime_from(json);
    let mut fired = Vec::new();
    for tick in 0..ticks {
        let now = tick as f64 * 0.02;
        let pose = if lost.contains(&now) { LOST } else { START };
        runtime.tick(pose, now, AutoTickInputs::default());
        for event in runtime.drain_fired() {
            if matches!(event.kind, AutoFiredKind::Trigger | AutoFiredKind::FailCase) {
                fired.push((event.kind, event.index, now));
            }
        }
    }
    fired
}

/// the leg's own clock runs through a pose loss as it does through an
/// alignment hold, so its triggers fire when they would with a pose: 2 s
/// into the leg and a quarter of the way through its plan, though the pose
/// is lost from 1 s. The give-up at 6 s ends the leg as a posed give-up
/// does, leaving the 8 s trigger unfired.
#[test]
fn a_give_up_without_a_pose_treats_the_legs_clock_triggers_as_a_posed_one() {
    let json = leg_clock_route(Some(6.0));
    let lost = fired_across_a_loss(&json, 1.0..f64::INFINITY, 500);
    let posed = fired_across_a_loss(&json, 0.0..0.0, 500);
    assert_eq!(lost, posed);
    let at = |kind: AutoFiredKind, index: u32| {
        lost.iter()
            .find(|(k, i, _)| *k == kind && *i == index)
            .map(|(_, _, now)| *now)
    };
    let two = at(AutoFiredKind::Trigger, 0).expect("the 2 s trigger fired");
    assert!((two - 2.0).abs() < 0.03, "fired at {two}");
    let quarter = at(AutoFiredKind::Trigger, 2).expect("the quarter trigger fired");
    assert!((2.0..4.0).contains(&quarter), "fired at {quarter}");
    let gave_up = at(AutoFiredKind::FailCase, 0).expect("the leg gave up");
    assert!((gave_up - 6.0).abs() < 0.03, "gave up at {gave_up}");
    assert_eq!(
        at(AutoFiredKind::Trigger, 1),
        None,
        "the 8 s trigger is left unfired"
    );
}

/// a trigger that comes due on the tick the leg gives up fires on that tick,
/// ahead of the give-up, with the pose lost as with it present: 5.99 s into
/// the leg is first reached by the tick 6 s in, where the 6 s give-up ends it.
#[test]
fn a_trigger_due_on_the_give_up_tick_fires_during_a_pose_loss() {
    let mut json: serde_json::Value = serde_json::from_str(&leg_clock_route(Some(6.0))).unwrap();
    json["segments"][0]["triggers"] = json!([
        {"label": "at the give-up", "mode": "SEGMENT_SECONDS", "value": 5.99}
    ]);
    let json = json.to_string();
    let lost = fired_across_a_loss(&json, 1.0..f64::INFINITY, 400);
    let posed = fired_across_a_loss(&json, 0.0..0.0, 400);
    assert_eq!(lost, posed);
    let trigger = lost
        .iter()
        .find(|(kind, _, _)| *kind == AutoFiredKind::Trigger)
        .map(|(_, _, now)| *now)
        .expect("the trigger fired");
    let gave_up = lost
        .iter()
        .find(|(kind, _, _)| *kind == AutoFiredKind::FailCase)
        .map(|(_, _, now)| *now)
        .expect("the leg gave up");
    assert_eq!(trigger, gave_up, "{lost:?}");
    assert!((gave_up - 6.0).abs() < 0.03, "{lost:?}");
}

/// a 3 s loss from 1 s to 4 s: the 2 s trigger fires 2 s into the leg, during
/// the loss, and the quarter trigger at its time, as with the pose throughout.
#[test]
fn a_legs_clock_triggers_fire_on_time_through_a_pose_loss() {
    let json = leg_clock_route(None);
    let lost = fired_across_a_loss(&json, 1.0..4.0, 300);
    let posed = fired_across_a_loss(&json, 0.0..0.0, 300);
    assert_eq!(lost, posed);
    assert_eq!(lost.len(), 2, "{lost:?}");
    assert!((lost[0].2 - 2.0).abs() < 0.03, "{lost:?}");
}
