//! Missed-target diagnostics preserve each leg-exit time.
//!
//! Trajectory-clock completion, `.timeout()`, and watchdog failure through
//! `notify_segment_failed` can end DRIVING before positional arrival. The
//! clock's tracking threshold is ~0.7 m for a robot-sized footprint, versus
//! a 0.05 m arrival tolerance. `notify_segment_arrived_by_tolerance` is an
//! early-out; it cannot delay completion until the robot arrives.
//!
//! Bump-crossing regression measurements recorded misses of 1.698-4.889 m
//! against a 0.050 m tolerance. `Arrival.STOP` with `arriveWithin(0.05 m, 3 deg)`
//! measured 1.759 m versus 1.698 m: a final leg already has zero exit velocity.

use std::sync::Arc;

use tempo_core::auto_runtime::{
    AutoRuntime, AutoRuntimeConfig, AutoSegment, AutoTick, AutoTickInputs,
};
use tempo_core::field::{parse_game_pack, Alliance, GamePack, Point2d, Pose2d};
use tempo_core::follower::{FollowerGains, FollowerKind};
use tempo_core::replanner::ReplanSettings;
use tempo_core::rotation::HeadingSpec;
use tempo_core::spline::SegmentMode;
use tempo_core::trajectory::TrajectoryConstraints;

const TICK_S: f64 = 0.02;
const START: Pose2d = Pose2d {
    x_m: 2.60,
    y_m: 5.50,
    theta_rad: 0.0,
};
const TARGET: Point2d = Point2d {
    x_m: 6.60,
    y_m: 5.50,
};

fn pack() -> Arc<GamePack> {
    let toml = std::fs::read_to_string(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../tests/fixtures/planning/fields/rebuilt2026Derived.toml"
    ))
    .expect("read rebuilt2026Derived.toml");
    Arc::new(parse_game_pack(&toml).expect("pack parses"))
}

fn leg(target: Point2d, tolerance_m: Option<f64>) -> AutoSegment {
    AutoSegment {
        target,
        constraints: TrajectoryConstraints {
            max_velocity_mps: 4.0,
            max_acceleration_mps2: 4.0,
            max_centripetal_mps2: 8.0,
            start_velocity_mps: 0.0,
            end_velocity_mps: 0.0,
            max_steer_rate_radps: 0.0,
            mecanum: None,
            drive: None,
        },
        rotation: HeadingSpec::hold(0.0),
        timeout_s: None,
        fail_case_timeout_s: None,
        fail_case_label: None,
        translation_tolerance_m: tolerance_m,
        rotation_tolerance_rad: None,
        run_before: Vec::new(),
        run_during: Vec::new(),
        run_after: Vec::new(),
        triggers: Vec::new(),
        junction_from_previous: None,
        follower_kind: FollowerKind::Trajectory,
        follow_track_m: 0.6,
        curve_mode: SegmentMode::Smooth,
        has_until: false,
        keep_in: Vec::new(),
        extension: Default::default(),
        crossings: Vec::new(),
        gains_override: None,
        replan_override: None,
        aims: Vec::new(),
        hook_paced: false,
        arrive_with: None,
        bias: None,
        rotation_markers: Vec::new(),
    }
}

fn runtime(segments: Vec<AutoSegment>) -> AutoRuntime {
    let config = AutoRuntimeConfig {
        origin_alliance: Alliance::Blue,
        robot_radius_m: 0.46,
        obstacle_margin_m: 0.0,
        gains: FollowerGains::defaults(),
        // Replanning off so the leg's clock is the only thing that ends it, and
        // a wide arrival radius so the clock CAN end it while the robot is
        // still outside its 0.05 m tolerance. `Replanner::is_complete` finishes
        // a leg anywhere inside the tracking-error threshold, which a
        // robot-sized footprint derives at ~0.7 m, while the leg's arrival
        // tolerance is 0.05 m.
        settings: ReplanSettings {
            enabled: false,
            tracking_error_threshold_m: 1.0,
            ..ReplanSettings::default()
        },
        default_translation_tolerance_m: 0.05,
        default_rotation_tolerance_rad: 0.05,
        preplan_ahead: 2,
        follower_latency_s: 0.0,
        follower_steering_latency_s: None,
        measured_lead: Default::default(),
        max_angular_velocity_rad_s: f64::INFINITY,
        max_angular_acceleration_rad_s2: f64::INFINITY,
        footprint_vertices: Vec::new(),
        footprint_plain_circle: true,
        avoid_zone_mask: None,
        custom_obstacles: Vec::new(),
        planning_mode: tempo_core::auto_runtime::PlanningMode::Replay,
        plan_wait_s: tempo_core::auto_runtime::PLAN_WAIT_BUDGET.as_secs_f64(),
        warmup: false,
        start_from_live: false,
        fastest_curves: true,
        planning_margin: 0.0,
        output_angular_acceleration_rad_s2: f64::INFINITY,
        command_ceilings: None,
        start_bias: None,
    };
    AutoRuntime::new(pack(), config, START, segments, Alliance::Blue)
}

/// Drive to completion with a follower that trails the reference by
/// `lag_m` in +y. 0.0 is a perfect follower.
fn run(rt: &mut AutoRuntime, lag_m: f64) {
    let mut pose = START;
    let mut t = 0.0;
    while t <= 30.0 && !rt.is_complete() {
        loop {
            match rt.tick(pose, t, AutoTickInputs::default()) {
                AutoTick::Command(_) => break,
                AutoTick::NeedsFreshInputs => continue,
            }
        }
        rt.notify_blocking_done(t);
        if let Some(p) = rt.expected_pose(t) {
            pose = Pose2d {
                y_m: p.y_m + lag_m,
                ..p
            };
        }
        t += TICK_S;
    }
    assert!(rt.is_complete(), "the route must end either way");
}

/// Drive a robot that cannot move at all, then let the wrapper's watchdog give
/// up on it the way `TempoCommand` does for a wedged robot: the exit that ends
/// a leg stuck mid-ramp.
fn run_wedged(rt: &mut AutoRuntime) {
    let mut t = 0.0;
    while t <= 3.0 && !rt.is_complete() {
        loop {
            match rt.tick(START, t, AutoTickInputs::default()) {
                AutoTick::Command(_) => break,
                AutoTick::NeedsFreshInputs => continue,
            }
        }
        rt.notify_blocking_done(t);
        t += TICK_S;
    }
    assert!(rt.wedged(), "a robot that never moved is wedged");
    rt.notify_segment_failed(t);
    while t <= 6.0 && !rt.is_complete() {
        loop {
            match rt.tick(START, t, AutoTickInputs::default()) {
                AutoTick::Command(_) => break,
                AutoTick::NeedsFreshInputs => continue,
            }
        }
        rt.notify_blocking_done(t);
        t += TICK_S;
    }
    assert!(rt.is_complete(), "the watchdog must still end the auto");
}

/// the clock runs out with the robot 0.30 m from a 0.05 m tolerance. The leg
/// completes and reports the miss.
#[test]
fn a_leg_whose_clock_runs_out_short_of_the_target_says_so() {
    let mut rt = runtime(vec![leg(TARGET, None)]);

    run(&mut rt, 0.30);

    assert_eq!(
        rt.missed_segments(),
        &[0],
        "leg 0 ended 0.30 m out against a 0.05 m tolerance and must be reported"
    );
    // the leg completes and the auto ends; the miss is a report, not a skip.
    assert!(
        rt.skipped_segments().is_empty(),
        "the leg ran; it did not skip"
    );
}

/// the third exit: a wedged robot whose watchdog gives up. `crossBumpLeftCapped1mps`
/// ends this way, stuck mid-ramp 3.526 m from its target.
#[test]
fn a_wedged_leg_that_gives_up_says_it_missed() {
    let mut rt = runtime(vec![leg(TARGET, None)]);

    run_wedged(&mut rt);

    assert_eq!(
        rt.missed_segments(),
        &[0],
        "a leg abandoned 4 m from its target must be reported"
    );
}

/// a leg that arrives reports no miss and still ends on its clock.
#[test]
fn a_leg_that_arrives_reports_nothing() {
    let mut rt = runtime(vec![leg(TARGET, None)]);

    run(&mut rt, 0.0);

    assert!(
        rt.missed_segments().is_empty(),
        "a leg driven to its target must not be reported missed: {:?}",
        rt.missed_segments()
    );
}

/// `arriveWithin(...)` does not hold a leg open, but the tolerance it sets is
/// what the miss signal measures against. A leg told 0.50 m is good enough is
/// not a miss at 0.30 m.
#[test]
fn the_legs_own_tolerance_is_what_the_signal_measures() {
    let mut rt = runtime(vec![leg(TARGET, Some(0.50))]);

    run(&mut rt, 0.30);

    assert!(
        rt.missed_segments().is_empty(),
        "0.30 m out against a 0.50 m tolerance is an arrival"
    );
}

/// whether a run of `rt` ever stood in `POST_BLOCKING` after a tick or a
/// host signal: a leg waiting on its `runAfter` hooks.
fn waits_after(rt: &mut AutoRuntime, lag_m: f64, wedged: bool) -> bool {
    let mut pose = START;
    let mut t = 0.0;
    let mut waited = false;
    while t <= 30.0 && !rt.is_complete() {
        loop {
            match rt.tick(pose, t, AutoTickInputs::default()) {
                AutoTick::Command(_) => break,
                AutoTick::NeedsFreshInputs => continue,
            }
        }
        if wedged && t >= 3.0 && rt.phase() == tempo_core::auto_runtime::AutoPhase::Driving {
            rt.notify_segment_failed(t);
        }
        waited |= rt.phase() == tempo_core::auto_runtime::AutoPhase::PostBlocking;
        rt.notify_blocking_done(t);
        if !wedged {
            if let Some(p) = rt.expected_pose(t) {
                pose = Pose2d {
                    y_m: p.y_m + lag_m,
                    ..p
                };
            }
        }
        t += TICK_S;
    }
    waited
}

/// a leg whose clock ends it outside its tolerance is missed but has not
/// failed: it still runs its `runAfter`. A wedged leg the watchdog gives up
/// on has failed and skips it.
#[test]
fn only_a_failed_leg_skips_its_run_after() {
    let mut short = leg(TARGET, None);
    short.run_after = vec!["score".to_string()];
    let mut rt = runtime(vec![short.clone()]);
    assert!(
        waits_after(&mut rt, 0.30, false),
        "a missed leg waits on its runAfter"
    );
    assert_eq!(rt.missed_segments(), &[0]);
    assert!(
        rt.failed_segments().is_empty(),
        "ending outside tolerance is not failing"
    );

    let mut rt = runtime(vec![short]);
    assert!(
        !waits_after(&mut rt, 0.0, true),
        "a stalled leg skips its runAfter"
    );
    assert_eq!(rt.failed_segments(), &[0]);
}

#[test]
fn arrival_warnings_only_describe_missed_stopping_endpoints() {
    use tempo_core::auto_log::{item, LogEvent, WarningCode};
    use tempo_core::auto_runtime::{ArriveWith, AutoJunction, AutoPhase};
    for ending in [
        "final",
        "stop",
        "pause",
        "through",
        "merged through",
        "until",
        "handoff",
    ] {
        let mut first = leg(TARGET, Some(0.07));
        if ending == "merged through" {
            first.translation_tolerance_m = None;
        }
        first.has_until = ending == "until";
        first.arrive_with = (ending == "handoff").then_some(ArriveWith {
            at_fraction: Some(0.1),
        });
        let intermediate = matches!(ending, "stop" | "pause" | "through" | "merged through");
        let segments = if intermediate {
            let mut next = leg(Point2d::new(8.0, 5.5), None);
            next.junction_from_previous = Some(match ending {
                "stop" => AutoJunction::Stop,
                "pause" => AutoJunction::Wait { duration_s: 0.1 },
                _ => AutoJunction::Smooth { fraction: 1.0 },
            });
            vec![first, next]
        } else {
            vec![first]
        };
        let mut rt = runtime(segments);
        rt.set_log_mask(1 << item::WARNINGS);
        let mut pose = START;
        let mut handed_off = false;
        for i in 0..1500 {
            let now = i as f64 * TICK_S;
            let inputs = AutoTickInputs {
                until: now > 1.0,
                ..AutoTickInputs::default()
            };
            while matches!(
                rt.tick(pose, now, inputs.clone()),
                AutoTick::NeedsFreshInputs
            ) {}
            if rt.phase() == AutoPhase::HandedOff {
                handed_off = true;
                rt.notify_handoff_done(now);
            }
            rt.notify_blocking_done(now);
            if let Some(planned) = rt.expected_pose(now) {
                pose = if rt.current_segment_index() == 0 {
                    Pose2d {
                        y_m: planned.y_m + 0.23,
                        ..planned
                    }
                } else {
                    planned
                };
            }
        }
        assert!(rt.is_complete(), "{ending}");
        assert!(rt.failed_segments().is_empty(), "{ending}");
        assert_eq!(handed_off, ending == "handoff");
        let warnings: Vec<_> = std::iter::from_fn(|| rt.log_events().pop())
            .filter_map(|event| match event {
                LogEvent::Warning {
                    code: WarningCode::Arrival,
                    text,
                } => Some(text),
                _ => None,
            })
            .collect();
        if matches!(ending, "final" | "stop" | "pause") {
            assert_eq!(rt.missed_segments(), [0], "{ending}");
            assert_eq!(warnings, ["[Tempo] leg 1 (target 6.60, 5.50) ended 0.23 m from its target, outside its 0.07 m arrival tolerance; the arrival is missed"], "{ending}");
        } else {
            assert!(warnings.is_empty(), "{ending}: {warnings:?}");
            assert!(rt.missed_segments().is_empty(), "{ending}");
        }
    }
}
