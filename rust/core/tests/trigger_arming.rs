//! trigger arming and position triggers at arrival.
//!
//! `matchTime` uses the auto clock across the whole route. Clearing
//! `fired_triggers` at handoff must not lose `matchTime(2.60)` authored on a leg
//! ending near 1.5 s. Events at 0.60 s on that leg and 2.00 s on a later leg
//! must fire within 20 ms of their timestamps.
//!
//! A position trigger fires before its waypoint counts as reached: a short leg
//! with a loose arrival tolerance arrives well below progress 1.0, and the
//! arrival fires every position trigger the robot has not reached.

#![allow(clippy::disallowed_methods)]

use std::sync::Arc;

use tempo_core::auto_runtime::{
    AutoFiredKind, AutoPhase, AutoRuntime, AutoRuntimeConfig, AutoSegment, AutoTick,
    AutoTickInputs, AutoTrigger, TriggerCondition, TriggerMode,
};
use tempo_core::field::{parse_game_pack, Alliance, GamePack, Point2d, Pose2d};
use tempo_core::follower::{ChassisSpeeds, FollowerGains, FollowerKind};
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

fn pack() -> Arc<GamePack> {
    let toml = std::fs::read_to_string(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../tests/fixtures/planning/fields/rebuilt2026Derived.toml"
    ))
    .expect("read rebuilt2026Derived.toml");
    Arc::new(parse_game_pack(&toml).expect("pack parses"))
}

fn trigger(label: &str, value: f64, mode: TriggerMode) -> AutoTrigger {
    AutoTrigger {
        label: label.to_string(),
        value,
        mode,
        // path progress is a Rust-owned ("explicit") mode and needs a
        // non-zero declaration id; the legacy auto clock carries none.
        declaration_id: if matches!(
            mode,
            TriggerMode::SpatialProgress | TriggerMode::PathProgress
        ) {
            1
        } else {
            0
        },
        end_fraction: None,
        condition: None,
    }
}

fn leg(target: Point2d, triggers: Vec<AutoTrigger>) -> AutoSegment {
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
        translation_tolerance_m: None,
        rotation_tolerance_rad: None,
        run_before: Vec::new(),
        run_during: Vec::new(),
        run_after: Vec::new(),
        triggers,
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

fn runtime(segments: Vec<AutoSegment>, tolerance_m: f64) -> AutoRuntime {
    let config = AutoRuntimeConfig {
        origin_alliance: Alliance::Blue,
        robot_radius_m: 0.46,
        obstacle_margin_m: 0.0,
        gains: FollowerGains::defaults(),
        settings: ReplanSettings {
            enabled: false,
            ..ReplanSettings::default()
        },
        default_translation_tolerance_m: tolerance_m,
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

/// One tick, driving the robot along the follower's own reference so the run is
/// deterministic. Returns the labels of everything that fired this tick.
fn tick(rt: &mut AutoRuntime, pose: &mut Pose2d, t: f64, segments: &[AutoSegment]) -> Vec<String> {
    loop {
        match rt.tick(*pose, t, AutoTickInputs::default()) {
            AutoTick::Command(_) => break,
            AutoTick::NeedsFreshInputs => continue,
        }
    }
    rt.notify_blocking_done(t);
    if let Some(p) = rt.expected_pose(t) {
        *pose = p;
    }
    rt.drain_fired()
        .into_iter()
        .filter(|f| f.kind == AutoFiredKind::Trigger)
        .map(|f| {
            segments[f.segment as usize].triggers[f.index as usize]
                .label
                .clone()
        })
        .collect()
}

// matchTime is a whole-route clock

/// A `matchTime` authored on leg 1 whose moment arrives after leg 1 has ended:
/// the auto clock reaching the moment is all it takes.
#[test]
fn a_match_time_authored_on_leg_one_fires_after_leg_one_ends() {
    let segments = vec![
        leg(
            Point2d {
                x_m: 4.60,
                y_m: 5.50,
            },
            vec![
                trigger("early", 0.60, TriggerMode::AutoSeconds),
                trigger("late", 2.60, TriggerMode::AutoSeconds),
            ],
        ),
        leg(
            Point2d {
                x_m: 7.60,
                y_m: 5.50,
            },
            Vec::new(),
        ),
    ];
    let mut rt = runtime(segments.clone(), 0.05);

    let mut pose = START;
    let mut t = 0.0;
    let mut early_at = f64::NAN;
    let mut late_at = f64::NAN;
    let mut leg_one_ended_at = f64::NAN;
    while t <= 12.0 && !rt.is_complete() {
        let before = rt.current_segment_index();
        for label in tick(&mut rt, &mut pose, t, &segments) {
            if label == "early" {
                early_at = t;
            }
            if label == "late" {
                late_at = t;
            }
        }
        if before == 0 && rt.current_segment_index() > 0 && leg_one_ended_at.is_nan() {
            leg_one_ended_at = t;
        }
        t += TICK_S;
    }

    assert!(rt.is_complete(), "the route must finish");
    assert!(
        (early_at - 0.60).abs() <= TICK_S,
        "a matchTime on its own leg still fires at its moment, got {early_at}"
    );
    assert!(
        !late_at.is_nan(),
        "matchTime(2.60) authored on leg 1 must fire even though leg 1 ended first \
         (the stress run's R2: it never fired at all)"
    );
    assert!(
        (late_at - 2.60).abs() <= TICK_S,
        "and it must fire on the AUTO clock, at 2.60 s, not 2.60 s into some leg; got {late_at}"
    );
    assert!(
        !leg_one_ended_at.is_nan() && late_at > leg_one_ended_at,
        "the whole point is that it fired after its own leg ended \
         (leg 1 ended at {leg_one_ended_at}, trigger fired at {late_at})"
    );
}

/// exactly once, not twice. The moment lands while its own leg is driving, so
/// the route-wide cursor must not fire it a second time.
#[test]
fn a_match_time_on_the_driving_leg_still_fires_exactly_once() {
    let segments = vec![leg(
        Point2d {
            x_m: 7.60,
            y_m: 5.50,
        },
        vec![trigger("m1", 0.50, TriggerMode::AutoSeconds)],
    )];
    let mut rt = runtime(segments.clone(), 0.05);

    let mut pose = START;
    let mut t = 0.0;
    let mut fires = Vec::new();
    while t <= 12.0 && !rt.is_complete() {
        for label in tick(&mut rt, &mut pose, t, &segments) {
            fires.push((label, t));
        }
        t += TICK_S;
    }

    assert_eq!(
        fires.len(),
        1,
        "matchTime fired {} times: {fires:?}",
        fires.len()
    );
    assert!((fires[0].1 - 0.50).abs() <= TICK_S);
}

/// a moment landing while the route is parked in a blocking phase fires there
/// too: the evaluator runs off the driving path as well. Leg 2 here waits in
/// PRE_BLOCKING until the test releases it, well past 0.40 s.
#[test]
fn a_match_time_fires_while_the_route_sits_in_a_blocking_phase() {
    let mut second = leg(
        Point2d {
            x_m: 7.60,
            y_m: 5.50,
        },
        Vec::new(),
    );
    second.run_before = vec!["deploy".to_string()];
    let segments = vec![
        leg(
            Point2d {
                x_m: 3.10,
                y_m: 5.50,
            },
            vec![trigger("during_block", 1.60, TriggerMode::AutoSeconds)],
        ),
        second,
    ];
    let mut rt = runtime(segments.clone(), 0.30);

    let mut pose = START;
    let mut t = 0.0;
    let mut fired_at = f64::NAN;
    let mut fired_phase = AutoPhase::NotStarted;
    // Drive without ever answering the blocking phase, so the route parks in
    // PRE_BLOCKING on leg 2 and the auto clock runs past 1.60 s there.
    while t <= 3.0 {
        loop {
            match rt.tick(pose, t, AutoTickInputs::default()) {
                AutoTick::Command(_) => break,
                AutoTick::NeedsFreshInputs => continue,
            }
        }
        if rt.phase() == AutoPhase::Driving {
            rt.notify_blocking_done(t);
            if let Some(p) = rt.expected_pose(t) {
                pose = p;
            }
        }
        if rt.current_segment_index() == 0 && rt.phase() == AutoPhase::PreBlocking {
            // leg 1 has no runBefore, so this only happens on the very first
            // pass; let it through.
            rt.notify_blocking_done(t);
        }
        for f in rt.drain_fired() {
            if f.kind == AutoFiredKind::Trigger
                && segments[f.segment as usize].triggers[f.index as usize].label == "during_block"
            {
                fired_at = t;
                fired_phase = rt.phase();
            }
        }
        t += TICK_S;
    }

    assert_eq!(
        rt.phase(),
        AutoPhase::PreBlocking,
        "the route must still be parked in leg 2's runBefore"
    );
    assert!(
        !fired_at.is_nan(),
        "a matchTime moment landing during a blocking phase must still fire"
    );
    assert_eq!(
        fired_phase,
        AutoPhase::PreBlocking,
        "and it must fire from the blocking phase itself, not once driving resumes"
    );
}

// position triggers at a tolerance arrival

/// a short leg with a loose arrival tolerance reaches its tolerance long before
/// `run(0.99, ...)`. The arrival reaches the end of the leg's path, so it fires
/// the trigger as it ends the leg.
#[test]
fn tolerance_arrival_fires_an_unfired_position_trigger() {
    let segments = vec![leg(
        Point2d {
            x_m: 3.10,
            y_m: 5.50,
        },
        vec![trigger("handoff", 0.99, TriggerMode::SpatialProgress)],
    )];
    // 0.30 m of tolerance on a 0.50 m leg: the robot is "arrived" at a path
    // fraction of ~0.40, far below the trigger's 0.99.
    let mut rt = runtime(segments.clone(), 0.30);

    let mut pose = START;
    let mut t = 0.0;
    let mut fired_at = f64::NAN;
    let mut left_driving_at = f64::NAN;
    while t <= 6.0 && !rt.is_complete() {
        let was_driving = rt.phase() == AutoPhase::Driving;
        for label in tick(&mut rt, &mut pose, t, &segments) {
            if label == "handoff" {
                fired_at = t;
            }
        }
        // what TempoCommand does every tick: report tolerance arrival.
        if rt.phase() == AutoPhase::Driving {
            let target = rt.current_segment_target().expect("driving has a target");
            if (pose.x_m - target.x_m).hypot(pose.y_m - target.y_m) <= 0.30 {
                rt.notify_segment_arrived_by_tolerance(t);
                let arrival = rt.drain_fired();
                if fired_at.is_nan()
                    && arrival.iter().any(|f| {
                        f.kind == AutoFiredKind::Trigger
                            && segments[f.segment as usize].triggers[f.index as usize].label
                                == "handoff"
                    })
                {
                    fired_at = t;
                }
            }
        }
        if was_driving && rt.phase() != AutoPhase::Driving && left_driving_at.is_nan() {
            left_driving_at = t;
        }
        t += TICK_S;
    }

    assert!(
        !fired_at.is_nan(),
        "the position trigger must fire on the arrival"
    );
    assert!(
        !left_driving_at.is_nan() && left_driving_at >= fired_at,
        "the leg must not leave DRIVING before its position trigger fires \
         (fired at {fired_at}, left at {left_driving_at})"
    );
    assert!(rt.is_complete(), "and the route must still finish");
}

/// a leg with no trigger ends on tolerance immediately.
#[test]
fn a_leg_without_a_trigger_still_ends_on_tolerance() {
    let segments = vec![leg(
        Point2d {
            x_m: 3.10,
            y_m: 5.50,
        },
        Vec::new(),
    )];
    let mut rt = runtime(segments.clone(), 0.30);

    let mut pose = START;
    let mut t = 0.0;
    while t <= 6.0 && !rt.is_complete() {
        tick(&mut rt, &mut pose, t, &segments);
        if rt.phase() == AutoPhase::Driving {
            let target = rt.current_segment_target().expect("driving has a target");
            if (pose.x_m - target.x_m).hypot(pose.y_m - target.y_m) <= 0.30 {
                rt.notify_segment_arrived_by_tolerance(t);
            }
        }
        t += TICK_S;
    }

    assert!(rt.is_complete());
    assert!(
        t < 1.0,
        "a 0.50 m leg with a 0.30 m tolerance must still early-out, took {t} s"
    );
}

// entered/exited are crossings, inside is a state

/// a leg that STARTS at (3.00, 7.40), inside `allianceZone`
/// (rect [0,0]..[4.0219, 8.069]), must not fire `entered("allianceZone")` on
/// tick 0: the latch is seeded from the first sample, so being inside at the
/// start is not a false->true transition.
const INSIDE_ALLIANCE_ZONE: Pose2d = Pose2d {
    x_m: 3.00,
    y_m: 7.40,
    theta_rad: 0.0,
};
const OUTSIDE_ALLIANCE_ZONE: Pose2d = Pose2d {
    x_m: 5.50,
    y_m: 7.40,
    theta_rad: 0.0,
};

fn zone_trigger(label: &str, condition: TriggerCondition) -> AutoTrigger {
    AutoTrigger {
        label: label.to_string(),
        value: 0.0,
        mode: TriggerMode::Condition,
        declaration_id: 0,
        end_fraction: None,
        condition: Some(condition),
    }
}

fn runtime_from(start: Pose2d, segments: Vec<AutoSegment>) -> AutoRuntime {
    let config = AutoRuntimeConfig {
        origin_alliance: Alliance::Blue,
        robot_radius_m: 0.46,
        obstacle_margin_m: 0.0,
        gains: FollowerGains::defaults(),
        settings: ReplanSettings {
            enabled: false,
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
    AutoRuntime::new(pack(), config, start, segments, Alliance::Blue)
}

/// Drive the leg out and collect every (tick, label) that fired.
fn run_zone_route(
    start: Pose2d,
    target: Point2d,
    triggers: Vec<AutoTrigger>,
) -> Vec<(usize, String)> {
    let segments = vec![leg(target, triggers)];
    let mut rt = runtime_from(start, segments.clone());
    let mut pose = start;
    let mut t = 0.0;
    let mut n = 0usize;
    let mut fired = Vec::new();
    while t <= 8.0 && !rt.is_complete() {
        for label in tick(&mut rt, &mut pose, t, &segments) {
            fired.push((n, label));
        }
        t += TICK_S;
        n += 1;
    }
    fired
}

#[test]
fn a_leg_that_starts_inside_the_zone_does_not_fire_entered() {
    // never leaves allianceZone: nothing was ever entered.
    let fired = run_zone_route(
        INSIDE_ALLIANCE_ZONE,
        Point2d {
            x_m: 2.00,
            y_m: 7.40,
        },
        vec![zone_trigger(
            "in",
            TriggerCondition::Entered("allianceZone".to_string()),
        )],
    );
    assert!(
        fired.is_empty(),
        "entered() is a crossing: a leg that begins inside the zone crossed \
         nothing, but it fired {fired:?}"
    );
}

#[test]
fn a_leg_that_starts_inside_the_zone_fires_inside_on_tick_zero() {
    // `inside()` is the state test: a leg starting inside the zone fires it.
    let fired = run_zone_route(
        INSIDE_ALLIANCE_ZONE,
        Point2d {
            x_m: 2.00,
            y_m: 7.40,
        },
        vec![zone_trigger(
            "level",
            TriggerCondition::Inside("allianceZone".to_string()),
        )],
    );
    assert_eq!(
        fired.first().map(|(tick, _)| *tick),
        Some(0),
        "inside() is a state test and must fire on the first tick, got {fired:?}"
    );
    assert_eq!(fired.len(), 1, "a trigger fires once per leg: {fired:?}");
}

/// a blue region on a symmetric pack has a derived red copy under the same
/// id, and a zone condition holds in either.
#[test]
fn a_leg_inside_the_derived_copy_of_the_zone_fires_inside() {
    let center = pack().field_center();
    let start = Pose2d {
        x_m: 2.0 * center.x_m - INSIDE_ALLIANCE_ZONE.x_m,
        y_m: 2.0 * center.y_m - INSIDE_ALLIANCE_ZONE.y_m,
        theta_rad: 0.0,
    };
    assert!(pack().point_in_zone(Point2d::new(start.x_m, start.y_m), "allianceZone"));
    let fired = run_zone_route(
        start,
        Point2d {
            x_m: start.x_m + 1.0,
            y_m: start.y_m,
        },
        vec![zone_trigger(
            "level",
            TriggerCondition::Inside("allianceZone".to_string()),
        )],
    );
    assert_eq!(
        fired.first().map(|(tick, _)| *tick),
        Some(0),
        "inside() holds in the red copy too, got {fired:?}"
    );
}

fn tree_trigger(
    label: &str,
    tree: serde_json::Value,
    route_wide: bool,
    level: bool,
) -> AutoTrigger {
    AutoTrigger {
        label: label.to_string(),
        value: 0.0,
        mode: TriggerMode::Condition,
        declaration_id: 0,
        end_fraction: None,
        condition: Some(TriggerCondition::Tree {
            tree: tempo_core::auto_runtime::StateTree::from_json(&tree).expect("tree parses"),
            route_wide,
            level,
            resume: false,
            resume_slot: None,
        }),
    }
}

/// every form of a region condition gives one answer in the authored region
/// and in its derived copy: a plain `inside`, `inside` under `and`, `or` and
/// `not`, and the state a `runWhile` holds on. The leg stays inside the copy
/// it starts in.
#[test]
fn every_form_of_a_zone_condition_holds_in_both_copies_of_the_zone() {
    let inside = || serde_json::json!({ "inside": "allianceZone" });
    let triggers = || {
        vec![
            zone_trigger(
                "plain",
                TriggerCondition::Inside("allianceZone".to_string()),
            ),
            tree_trigger(
                "and",
                serde_json::json!({ "and": [inside(), { "matchTime": 0.0 }] }),
                false,
                false,
            ),
            tree_trigger(
                "or",
                serde_json::json!({ "or": [inside(), { "when": 0 }] }),
                false,
                false,
            ),
            tree_trigger(
                "not not",
                serde_json::json!({ "not": { "not": inside() } }),
                false,
                false,
            ),
            tree_trigger("not", serde_json::json!({ "not": inside() }), false, false),
            tree_trigger("while", inside(), true, true),
        ]
    };
    let center = pack().field_center();
    let derived = Pose2d {
        x_m: 2.0 * center.x_m - INSIDE_ALLIANCE_ZONE.x_m,
        y_m: 2.0 * center.y_m - INSIDE_ALLIANCE_ZONE.y_m,
        theta_rad: 0.0,
    };
    for (copy, start, toward) in [
        ("authored", INSIDE_ALLIANCE_ZONE, -1.0),
        ("derived", derived, 1.0),
    ] {
        let fired = run_zone_route(
            start,
            Point2d {
                x_m: start.x_m + toward,
                y_m: start.y_m,
            },
            triggers(),
        );
        let mut on_the_first_tick: Vec<&str> = fired
            .iter()
            .filter(|(tick, _)| *tick == 0)
            .map(|(_, label)| label.as_str())
            .collect();
        on_the_first_tick.sort_unstable();
        assert_eq!(
            on_the_first_tick,
            ["and", "not not", "or", "plain", "while"],
            "in the {copy} copy: {fired:?}"
        );
        assert!(
            fired.iter().all(|(_, label)| label != "not"),
            "the robot never left the {copy} copy: {fired:?}"
        );
    }
}

#[test]
fn crossing_into_the_zone_still_fires_entered_exactly_once() {
    let fired = run_zone_route(
        OUTSIDE_ALLIANCE_ZONE,
        Point2d {
            x_m: 3.00,
            y_m: 7.40,
        },
        vec![zone_trigger(
            "in",
            TriggerCondition::Entered("allianceZone".to_string()),
        )],
    );
    assert_eq!(
        fired.len(),
        1,
        "entered() must fire on the crossing: {fired:?}"
    );
    assert!(
        fired[0].0 > 0,
        "the crossing is mid-leg, not on tick 0: {fired:?}"
    );
}

#[test]
fn leaving_the_zone_still_fires_exited_from_a_leg_that_started_inside() {
    let fired = run_zone_route(
        INSIDE_ALLIANCE_ZONE,
        Point2d {
            x_m: 5.50,
            y_m: 7.40,
        },
        vec![zone_trigger(
            "out",
            TriggerCondition::Exited("allianceZone".to_string()),
        )],
    );
    assert_eq!(
        fired.len(),
        1,
        "exited() must fire on the crossing: {fired:?}"
    );
    assert!(fired[0].0 > 0, "the crossing is mid-leg: {fired:?}");
}

// FRACTION is a fraction of the leg's planned duration

/// Drive one leg carrying a `FRACTION 0.5` trigger with the given timeout;
/// returns (time the trigger fired, time the leg ended), NaN when it never did.
fn fraction_half_run(timeout_s: Option<f64>) -> (f64, f64) {
    let mut only = leg(
        Point2d {
            x_m: 6.10,
            y_m: 5.50,
        },
        vec![trigger("half", 0.5, TriggerMode::Fraction)],
    );
    only.timeout_s = timeout_s;
    let segments = vec![only];
    let mut rt = runtime(segments.clone(), 0.05);
    let mut pose = START;
    let mut t = 0.0;
    let mut fired_at = f64::NAN;
    let mut ended_at = f64::NAN;
    while t <= 12.0 && !rt.is_complete() {
        for label in tick(&mut rt, &mut pose, t, &segments) {
            if label == "half" && fired_at.is_nan() {
                fired_at = t;
            }
        }
        // the leg ends where the route turns DONE; a route that ends moving
        // completes once its command has slowed to rest
        if rt.phase() == AutoPhase::Done && ended_at.is_nan() {
            ended_at = t;
        }
        t += TICK_S;
    }
    (fired_at, ended_at)
}

/// `runAt(FRACTION, 0.5)` fires halfway through the leg's planned duration:
/// with no timeout at all, with a timeout longer than the leg, and with a
/// timeout shorter than the leg (where half the timeout lands too early).
#[test]
fn a_fraction_trigger_fires_on_the_planned_duration_whatever_the_timeout() {
    let (no_timeout_fired, planned_s) = fraction_half_run(None);
    assert!(
        !planned_s.is_nan() && planned_s > 1.2,
        "the leg must run to its planned end, got {planned_s}"
    );
    let half = 0.5 * planned_s;
    assert!(
        !no_timeout_fired.is_nan(),
        "FRACTION never fired on a leg with no timeout"
    );
    assert!(
        (no_timeout_fired - half).abs() <= 2.0 * TICK_S,
        "no timeout: fired at {no_timeout_fired}, planned half is {half}"
    );

    let (long_timeout_fired, _) = fraction_half_run(Some(5.0));
    assert!(
        (long_timeout_fired - half).abs() <= 2.0 * TICK_S,
        "timeout 5 s: fired at {long_timeout_fired}, planned half is {half}"
    );

    let (short_timeout_fired, short_ended) = fraction_half_run(Some(2.0));
    assert!(
        short_ended <= 2.0 + 2.0 * TICK_S,
        "the 2 s timeout must end the leg early, ended at {short_ended}"
    );
    assert!(
        (short_timeout_fired - half).abs() <= 2.0 * TICK_S,
        "timeout 2 s: fired at {short_timeout_fired}, planned half is {half} \
         (half the timeout would be 1.0)"
    );
}

/// a mid-leg replan installs a fresh plan from the current pose. The
/// fraction still measures the whole leg (time already spent plus the fresh
/// plan's duration), not the fresh plan alone, so a half-way trigger does
/// not fire early after a shove.
#[test]
fn a_fraction_trigger_measures_the_whole_leg_across_a_replan() {
    let mut only = leg(
        Point2d {
            x_m: 6.10,
            y_m: 5.50,
        },
        vec![trigger("half", 0.5, TriggerMode::Fraction)],
    );
    only.timeout_s = None;
    let segments = vec![only];
    let config = AutoRuntimeConfig {
        origin_alliance: Alliance::Blue,
        robot_radius_m: 0.46,
        obstacle_margin_m: 0.0,
        gains: FollowerGains::defaults(),
        settings: ReplanSettings {
            enabled: true,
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
    let mut rt = AutoRuntime::new(pack(), config, START, segments.clone(), Alliance::Blue);
    let mut pose = START;
    let mut t = 0.0;
    let shove_at = 0.30;
    let mut shoved = false;
    let mut fired_at = f64::NAN;
    let mut ended_at = f64::NAN;
    while t <= 12.0 && !rt.is_complete() {
        if !shoved && t >= shove_at {
            pose.y_m += 0.6;
            shoved = true;
        }
        for label in tick(&mut rt, &mut pose, t, &segments) {
            if label == "half" && fired_at.is_nan() {
                fired_at = t;
            }
        }
        if rt.current_target_state(t).is_some() {
            ended_at = t;
        }
        t += TICK_S;
    }
    let (replans, replanned_at, _) = rt.replan_stats();
    assert!(replans >= 1, "the shove must have forced a replan");
    assert!(
        (replanned_at - shove_at).abs() <= 2.0 * TICK_S,
        "replan installed at {replanned_at}, shove at {shove_at}"
    );
    assert!(!fired_at.is_nan(), "FRACTION never fired across the replan");
    // the leg's plans run to the last tick that has a target, before the robot
    // settles; half of that is where the trigger belongs.
    let half_of_leg = 0.5 * ended_at;
    // measured against the fresh plan alone, the trigger would fire once the
    // leg clock reached half that plan's duration, before half the leg.
    let half_of_fresh_plan = 0.5 * (ended_at - replanned_at);
    assert!(
        (fired_at - half_of_leg).abs() <= 3.0 * TICK_S,
        "fired at {fired_at}, half the leg is {half_of_leg} (leg ended {ended_at})"
    );
    assert!(
        fired_at > half_of_fresh_plan + 2.0 * TICK_S,
        "fired at {fired_at}: that is half the fresh plan ({half_of_fresh_plan}), \
         not half the leg ({half_of_leg})"
    );
}

// predicate triggers beyond bit 63

/// `when_bits` carries one bit per trigger index, so a leg with more than 64
/// triggers has predicates the host can never answer. The 65th predicate
/// neither panics the tick (a 64-bit shift) nor borrows trigger 0's bit.
#[test]
fn a_predicate_trigger_past_bit_63_never_fires_and_never_panics() {
    let mut triggers: Vec<AutoTrigger> = (0..65)
        .map(|i| AutoTrigger {
            label: format!("when{i}"),
            value: 0.0,
            mode: TriggerMode::Condition,
            declaration_id: i + 1,
            end_fraction: None,
            condition: Some(TriggerCondition::Predicate),
        })
        .collect();
    triggers[64].label = "when64".to_string();
    let segments = vec![leg(
        Point2d {
            x_m: 6.10,
            y_m: 5.50,
        },
        triggers,
    )];
    let mut rt = runtime(segments.clone(), 0.05);
    let inputs = AutoTickInputs {
        when_bits: 1, // only trigger 0's predicate is true
        ..AutoTickInputs::default()
    };
    let mut fired = Vec::new();
    let mut t = 0.0;
    for _ in 0..5 {
        loop {
            match rt.tick(START, t, inputs.clone()) {
                AutoTick::Command(_) => break,
                AutoTick::NeedsFreshInputs => continue,
            }
        }
        rt.notify_blocking_done(t);
        fired.extend(
            rt.drain_fired()
                .into_iter()
                .filter(|f| f.kind == AutoFiredKind::Trigger)
                .map(|f| segments[0].triggers[f.index as usize].label.clone()),
        );
        t += TICK_S;
    }
    assert!(
        fired.iter().any(|l| l == "when0"),
        "trigger 0 answered by bit 0 must fire, fired: {fired:?}"
    );
    assert!(
        !fired.iter().any(|l| l == "when64"),
        "trigger 64 has no bit of its own and must not fire from bit 0, fired: {fired:?}"
    );
}

// a poisoned runtime never drives

/// once a tick has panicked partway through, the runtime's state describes no
/// consistent run. After `poison()` every tick commands zero and changes
/// nothing: phase, segment and the fired-hook queue stay exactly as they were.
#[test]
fn a_poisoned_runtime_commands_zero_and_changes_nothing() {
    let segments = vec![leg(
        Point2d {
            x_m: 7.60,
            y_m: 5.50,
        },
        vec![trigger("late", 5.0, TriggerMode::SegmentSeconds)],
    )];
    let mut rt = runtime(segments.clone(), 0.05);
    let mut pose = START;
    let mut t = 0.0;
    for _ in 0..10 {
        tick(&mut rt, &mut pose, t, &segments);
        t += TICK_S;
    }
    assert_eq!(rt.phase(), AutoPhase::Driving);
    assert!(!rt.is_poisoned());

    rt.poison();
    assert!(rt.is_poisoned());
    let phase = rt.phase();
    let segment = rt.current_segment_index();
    for _ in 0..300 {
        match rt.tick(pose, t, AutoTickInputs::default()) {
            AutoTick::Command(cmd) => assert_eq!(
                cmd,
                ChassisSpeeds::ZERO,
                "a poisoned runtime commanded {cmd:?}"
            ),
            AutoTick::NeedsFreshInputs => panic!("a poisoned runtime asked for inputs"),
        }
        t += TICK_S;
    }
    assert_eq!(rt.phase(), phase, "a poisoned runtime changed phase");
    assert_eq!(rt.current_segment_index(), segment);
    assert!(
        rt.drain_fired().is_empty(),
        "a poisoned runtime fired the 5 s trigger its clock would have reached"
    );
}

// the matchTime schedule: ties and unreachable moments

/// two `matchTime` moments at the same second, authored on different legs,
/// fire on the same tick in drive order; a NaN moment is unreachable and
/// never fires, and does not disturb the schedule around it.
#[test]
fn simultaneous_match_times_fire_in_drive_order_and_a_nan_moment_never_fires() {
    let segments = vec![
        leg(
            Point2d {
                x_m: 3.60,
                y_m: 5.50,
            },
            vec![
                trigger("never", f64::NAN, TriggerMode::AutoSeconds),
                trigger("first", 1.0, TriggerMode::AutoSeconds),
            ],
        ),
        leg(
            Point2d {
                x_m: 4.60,
                y_m: 5.50,
            },
            vec![trigger("second", 1.0, TriggerMode::AutoSeconds)],
        ),
    ];
    let mut rt = runtime(segments.clone(), 0.05);
    let mut pose = START;
    let mut t = 0.0;
    let mut fired = Vec::new();
    while t <= 12.0 && !rt.is_complete() {
        for label in tick(&mut rt, &mut pose, t, &segments) {
            fired.push((t, label));
        }
        t += TICK_S;
    }
    assert!(rt.is_complete());
    assert_eq!(fired.len(), 2, "{fired:?}");
    assert_eq!(fired[0].1, "first");
    assert_eq!(fired[1].1, "second");
    assert_eq!(fired[0].0, fired[1].0, "a tie fires on one tick: {fired:?}");
    assert!((fired[0].0 - 1.0).abs() <= TICK_S, "{fired:?}");
}

// remaining(d): distance left to the leg's target

fn remaining(label: &str, meters: f64) -> AutoTrigger {
    AutoTrigger {
        label: label.to_string(),
        value: meters,
        mode: TriggerMode::Condition,
        declaration_id: 0,
        end_fraction: None,
        condition: Some(TriggerCondition::Remaining),
    }
}

fn distance(pose: Pose2d, to: Point2d) -> f64 {
    (to.x_m - pose.x_m).hypot(to.y_m - pose.y_m)
}

/// On a straight leg the travel left and the straight line agree, so
/// `remaining(1.0)` fires on the first tick the robot is within a meter, and
/// only once.
#[test]
fn remaining_fires_once_a_meter_out_on_a_straight_leg() {
    let target = Point2d {
        x_m: 7.60,
        y_m: 5.50,
    };
    let segments = vec![leg(target, vec![remaining("near", 1.0)])];
    let mut rt = runtime(segments.clone(), 0.05);

    let mut pose = START;
    let mut t = 0.0;
    let mut fires = Vec::new();
    while t <= 12.0 && !rt.is_complete() {
        let before = pose;
        for label in tick(&mut rt, &mut pose, t, &segments) {
            fires.push((label, distance(before, target)));
        }
        t += TICK_S;
    }

    assert!(rt.is_complete(), "the route must finish");
    assert_eq!(fires.len(), 1, "remaining fired {fires:?}");
    let at_m = fires[0].1;
    assert!(at_m <= 1.0, "fired {at_m} m out, outside the 1 m radius");
    // one tick at the leg's 4 m/s cap covers 0.08 m.
    assert!(at_m > 1.0 - 4.0 * TICK_S, "fired late, {at_m} m out");
}

/// A `remaining` distance shorter than the distance the robot stops at is
/// never read on a driving tick: the robot here stops 3 cm short, inside the
/// leg's 5 cm tolerance and outside the 1 cm radius. The arrival reaches the
/// end of the leg, so the trigger fires with it, once.
#[test]
fn remaining_shorter_than_the_stop_distance_fires_on_arrival() {
    let target = Point2d {
        x_m: 7.60,
        y_m: 5.50,
    };
    let segments = vec![leg(target, vec![remaining("late", 0.01)])];
    let mut rt = runtime(segments.clone(), 0.05);

    let mut pose = START;
    let mut t = 0.0;
    let mut fires = Vec::new();
    while t <= 12.0 && !rt.is_complete() {
        let mut next = pose;
        for label in tick(&mut rt, &mut next, t, &segments) {
            fires.push((label, distance(pose, target)));
        }
        if distance(next, target) >= 0.03 {
            pose = next;
        }
        t += TICK_S;
    }

    assert!(rt.is_complete(), "the route must finish");
    assert_eq!(fires.len(), 1, "remaining fired {fires:?}");
    assert!(
        fires[0].1 >= 0.03,
        "the robot was {} m out; it never came within the radius",
        fires[0].1
    );
}

/// The hub sits between start and target, so the route detours under it and
/// runs roughly 7 m where the straight line is 3.1 m. With a 3.5 m radius the
/// straight line reads inside from tick zero; the trigger waits until the
/// path has 3.5 m left. The robot follows the core's reference exactly, so
/// the distance it drives after the trigger fires is the plan's remaining
/// arc. A hook-paced leg (custom follower or output filter) still plans, and
/// measures the same way.
#[test]
fn remaining_measures_the_path_around_an_obstacle_not_the_straight_line() {
    let start = Pose2d {
        x_m: 3.10,
        y_m: 4.03,
        theta_rad: 0.0,
    };
    let target = Point2d {
        x_m: 6.20,
        y_m: 4.03,
    };
    let radius_m = 3.5;
    for hook_paced in [false, true] {
        let mut detour = leg(target, vec![remaining("near", radius_m)]);
        detour.hook_paced = hook_paced;
        let segments = vec![detour];
        let mut rt = runtime_from(start, segments.clone());

        let mut poses = Vec::new();
        let mut fired_at = None;
        let mut pose = start;
        let mut t = 0.0;
        while t <= 12.0 && distance(pose, target) > 0.02 {
            poses.push(pose);
            if !tick(&mut rt, &mut pose, t, &segments).is_empty() {
                assert!(fired_at.is_none(), "hook_paced={hook_paced}: fired twice");
                fired_at = Some(poses.len() - 1);
            }
            t += TICK_S;
        }
        poses.push(pose);

        assert!(
            distance(pose, target) <= 0.02,
            "hook_paced={hook_paced}: never reached the target"
        );
        assert!(distance(start, target) < radius_m);
        let fired = fired_at.unwrap_or_else(|| panic!("hook_paced={hook_paced}: never fired"));
        let driven_after_m: f64 = poses[fired..]
            .windows(2)
            .map(|w| distance(w[0], Point2d::new(w[1].x_m, w[1].y_m)))
            .sum();
        // one tick at the leg's 4 m/s cap covers 0.08 m, and the drive is
        // measured to within 0.02 m of the target.
        assert!(
            driven_after_m <= radius_m && driven_after_m > radius_m - 4.0 * TICK_S - 0.02,
            "hook_paced={hook_paced}: fired with {driven_after_m} m of path left, \
             not {radius_m}"
        );
    }
}

/// A leg that starts inside the radius fires on its first driving tick: the
/// leaf is a level test, like `inside`.
#[test]
fn remaining_fires_at_once_when_the_leg_starts_inside_the_radius() {
    let target = Point2d {
        x_m: 3.10,
        y_m: 5.50,
    };
    let segments = vec![leg(target, vec![remaining("near", 1.0)])];
    let mut rt = runtime(segments.clone(), 0.05);

    let mut pose = START;
    let fired = tick(&mut rt, &mut pose, 0.0, &segments);
    assert_eq!(fired, vec!["near".to_string()]);
}

/// Two 5 m legs out and back, each with remaining(1.0): each fires once, a
/// meter from its own target, and in drive order.
#[test]
fn remaining_starts_over_on_each_leg() {
    let out = Point2d {
        x_m: 7.60,
        y_m: 5.50,
    };
    let back = Point2d {
        x_m: 2.60,
        y_m: 5.50,
    };
    let segments = vec![
        leg(out, vec![remaining("out", 1.0)]),
        leg(back, vec![remaining("back", 1.0)]),
    ];
    let mut rt = runtime(segments.clone(), 0.05);

    let mut pose = START;
    let mut t = 0.0;
    let mut fires = Vec::new();
    while t <= 20.0 && !rt.is_complete() {
        let before = pose;
        let leg_index = rt.current_segment_index();
        for label in tick(&mut rt, &mut pose, t, &segments) {
            let target = if leg_index == 0 { out } else { back };
            fires.push((label, distance(before, target)));
        }
        t += TICK_S;
    }

    assert!(rt.is_complete(), "the route must finish");
    let labels: Vec<&str> = fires.iter().map(|(l, _)| l.as_str()).collect();
    assert_eq!(labels, ["out", "back"], "{fires:?}");
    for (label, at_m) in &fires {
        assert!(
            *at_m <= 1.0 && *at_m > 1.0 - 4.0 * TICK_S,
            "{label} fired {at_m} m from its target"
        );
    }
}
