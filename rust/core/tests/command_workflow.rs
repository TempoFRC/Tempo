//! the combined-condition decisions every binding shares, read from
//! `tests/fixtures/api/commandWorkflow.json`: `Condition.near` and the `and`,
//! `or` and `not` combinations of states, tested by the core on every tick, and
//! `runWhile`, which the core starts on each tick its state comes to hold and
//! ends on each tick it stops holding.

#![allow(clippy::disallowed_methods)]

use std::collections::HashMap;
use std::sync::Arc;

use serde_json::Value;
use tempo_core::auto_runtime::{
    AutoFiredKind, AutoPhase, AutoRuntime, AutoRuntimeConfig, AutoSegment, AutoTick,
    AutoTickInputs, AutoTrigger, StateTree, TriggerCondition, TriggerMode,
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

fn table() -> Value {
    let text = std::fs::read_to_string(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../tests/fixtures/api/commandWorkflow.json"
    ))
    .expect("read commandWorkflow.json");
    serde_json::from_str(&text).expect("commandWorkflow.json parses")
}

fn pack() -> Arc<GamePack> {
    let toml = std::fs::read_to_string(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../tests/fixtures/planning/fields/rebuilt2026Derived.toml"
    ))
    .expect("read rebuilt2026Derived.toml");
    Arc::new(parse_game_pack(&toml).expect("pack parses"))
}

/// a table tree with its named `when` leaves numbered into slots, in the
/// order they first appear, as a serializer numbers them.
fn slotted(tree: &Value, slots: &mut Vec<String>) -> Value {
    match tree {
        Value::Object(map) => {
            if let Some(Value::String(name)) = map.get("when") {
                let slot = match slots.iter().position(|known| known == name) {
                    Some(slot) => slot,
                    None => {
                        slots.push(name.clone());
                        slots.len() - 1
                    }
                };
                return serde_json::json!({ "when": slot });
            }
            Value::Object(
                map.iter()
                    .map(|(key, value)| (key.clone(), slotted(value, slots)))
                    .collect(),
            )
        }
        Value::Array(items) => {
            Value::Array(items.iter().map(|item| slotted(item, slots)).collect())
        }
        other => other.clone(),
    }
}

#[test]
fn the_shared_condition_cases_hold() {
    let table = table();
    let conditions = &table["conditions"];
    let zones: HashMap<String, (f64, f64, f64, f64)> = conditions["zones"]
        .as_object()
        .unwrap()
        .iter()
        .map(|(id, bounds)| {
            let corner = |i: usize, j: usize| bounds[i][j].as_f64().unwrap();
            (
                id.clone(),
                (corner(0, 0), corner(0, 1), corner(1, 0), corner(1, 1)),
            )
        })
        .collect();
    for case in conditions["cases"].as_array().unwrap() {
        let name = case["name"].as_str().unwrap();
        let mut slots = Vec::new();
        let tree = StateTree::from_json(&slotted(&case["condition"], &mut slots))
            .unwrap_or_else(|e| panic!("{name}: {e}"));
        let mut bits = 0u64;
        for (slot, predicate) in slots.iter().enumerate() {
            if case["predicates"][predicate].as_bool().unwrap() {
                bits |= 1u64 << (63 - slot);
            }
        }
        let at = Point2d::new(
            case["robot"][0].as_f64().unwrap(),
            case["robot"][1].as_f64().unwrap(),
        );
        let elapsed = case["elapsedS"].as_f64().unwrap_or(f64::NAN);
        let inside = |zone: &str| {
            zones.get(zone).is_some_and(|&(x0, y0, x1, y1)| {
                at.x_m >= x0 && at.x_m <= x1 && at.y_m >= y0 && at.y_m <= y1
            })
        };
        assert_eq!(
            tree.holds(at, elapsed, bits, &inside),
            case["holds"].as_bool().unwrap(),
            "{name}"
        );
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

fn runtime(segments: Vec<AutoSegment>, tolerance_m: f64, alliance: Alliance) -> AutoRuntime {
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
    AutoRuntime::new(pack(), config, START, segments, alliance)
}

fn tree_trigger(label: &str, tree: Value, route_wide: bool, level: bool) -> AutoTrigger {
    AutoTrigger {
        label: label.to_string(),
        value: 0.0,
        mode: TriggerMode::Condition,
        declaration_id: 0,
        end_fraction: None,
        condition: Some(TriggerCondition::Tree {
            tree: StateTree::from_json(&tree).expect("tree parses"),
            route_wide,
            level,
            resume: false,
            resume_slot: None,
        }),
    }
}

/// one tick on the follower's own reference, with `when_bits` answering the
/// route's `when` slots. Returns what fired, as (kind, label).
fn tick(
    rt: &mut AutoRuntime,
    pose: &mut Pose2d,
    t: f64,
    when_bits: u64,
    segments: &[AutoSegment],
) -> Vec<(AutoFiredKind, String)> {
    let inputs = AutoTickInputs {
        when_bits,
        ..AutoTickInputs::default()
    };
    loop {
        match rt.tick(*pose, t, inputs.clone()) {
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
        .map(|f| {
            let label = segments[f.segment as usize].triggers[f.index as usize]
                .label
                .clone();
            (f.kind, label)
        })
        .collect()
}

/// the runWhile sequences of the shared table: the state answered loop by
/// loop from the loop the drive starts. The core ends nothing at the route's
/// end; the route command ends every hook still running then.
#[test]
fn run_while_starts_and_ends_with_its_state() {
    let table = table();
    for case in table["runWhile"]["cases"].as_array().unwrap() {
        let name = case["name"].as_str().unwrap();
        let holds: Vec<bool> = case["holds"]
            .as_array()
            .unwrap()
            .iter()
            .map(|v| v.as_bool().unwrap())
            .collect();
        let segments = vec![leg(
            Point2d::new(12.6, 5.5),
            vec![tree_trigger(
                "while",
                serde_json::json!({ "when": 0 }),
                true,
                true,
            )],
        )];
        let mut rt = runtime(segments.clone(), 0.05, Alliance::Blue);
        let mut pose = START;
        let mut events = Vec::new();
        for (loop_index, held) in holds.iter().enumerate() {
            let bits = if *held { 1u64 << 63 } else { 0 };
            for (kind, _) in tick(
                &mut rt,
                &mut pose,
                loop_index as f64 * TICK_S,
                bits,
                &segments,
            ) {
                events.push((loop_index, kind));
            }
            assert_eq!(rt.phase(), AutoPhase::Driving, "{name}: the drive is on");
        }
        let expected: Vec<(usize, AutoFiredKind)> = case["events"]
            .as_array()
            .unwrap()
            .iter()
            .filter_map(|event| {
                let at = event[0].as_u64().unwrap() as usize;
                let kind = match event[1].as_str().unwrap() {
                    "start" => AutoFiredKind::Trigger,
                    _ => AutoFiredKind::WindowEnd,
                };
                // an end at the route's end is the route command's.
                (at < holds.len()).then_some((at, kind))
            })
            .collect();
        assert_eq!(events, expected, "{name}");
    }
}

/// a near point is authored for one alliance and mirrored with the route:
/// on red the robot reaches the mirrored point, never the authored one.
#[test]
fn near_is_mirrored_with_the_route() {
    let target = Point2d::new(4.6, 5.5);
    let segments = vec![leg(
        target,
        vec![
            tree_trigger(
                "near",
                serde_json::json!({ "near": [target.x_m, target.y_m], "distanceM": 0.3 }),
                true,
                false,
            ),
            tree_trigger(
                "unflipped",
                serde_json::json!({ "near": [16.0, 2.6], "distanceM": 0.3 }),
                true,
                false,
            ),
        ],
    )];
    let mut rt = runtime(segments.clone(), 0.05, Alliance::Red);
    let mut pose = rt.runtime_start_pose();
    let mut fired = Vec::new();
    let mut t = 0.0;
    while t <= 8.0 && !rt.is_complete() {
        for (kind, label) in tick(&mut rt, &mut pose, t, 0, &segments) {
            fired.push((kind, label));
        }
        t += TICK_S;
    }
    assert!(rt.is_complete(), "the route ran");
    assert_eq!(fired, vec![(AutoFiredKind::Trigger, "near".to_string())]);
}

/// a combination with a match time fires once, the first tick both hold.
#[test]
fn a_combination_with_a_match_time_fires_once() {
    let segments = vec![leg(
        Point2d::new(8.6, 5.5),
        vec![tree_trigger(
            "both",
            serde_json::json!({ "and": [{ "matchTime": 0.5 }, { "when": 0 }] }),
            false,
            false,
        )],
    )];
    let mut rt = runtime(segments.clone(), 0.05, Alliance::Blue);
    let mut pose = START;
    let mut fired_at = Vec::new();
    for i in 0..60 {
        let t = i as f64 * TICK_S;
        if !tick(&mut rt, &mut pose, t, 1u64 << 63, &segments).is_empty() {
            fired_at.push(i);
        }
    }
    assert_eq!(fired_at, vec![25], "fires once, at 0.5 s");
}

/// a route-wide level tree that continues a connecting drive's reports where
/// its state stands on its first test: an end when it does not hold, so a
/// command the drive before left running ends.
#[test]
fn a_resumed_run_while_reports_a_state_that_does_not_hold() {
    let mut trigger = tree_trigger("while", serde_json::json!({ "when": 0 }), true, true);
    if let Some(TriggerCondition::Tree { resume, .. }) = &mut trigger.condition {
        *resume = true;
    }
    let segments = vec![leg(Point2d::new(12.6, 5.5), vec![trigger])];
    let mut rt = runtime(segments.clone(), 0.05, Alliance::Blue);
    let mut pose = START;
    let first = tick(&mut rt, &mut pose, 0.0, 0, &segments);
    assert_eq!(first, vec![(AutoFiredKind::WindowEnd, "while".to_string())]);
    assert!(tick(&mut rt, &mut pose, TICK_S, 0, &segments).is_empty());
    let held = tick(&mut rt, &mut pose, 2.0 * TICK_S, 1u64 << 63, &segments);
    assert_eq!(held, vec![(AutoFiredKind::Trigger, "while".to_string())]);
}

/// a slot outside the 64-bit word is refused as the route is read.
#[test]
fn a_when_slot_must_fit_the_word() {
    assert!(StateTree::from_json(&serde_json::json!({ "when": 64 })).is_err());
    assert!(
        StateTree::from_json(&serde_json::json!({ "near": [1.0, 1.0], "distanceM": 0.0 })).is_err()
    );
}

/// a near holds from its distance in and lets go only past its release
/// distance, so a robot standing on the boundary does not flap.
#[test]
fn near_has_hysteresis() {
    let table = table();
    let case = &table["nearHysteresis"];
    let distance = case["distanceM"].as_f64().unwrap();
    let tree =
        StateTree::from_json(&serde_json::json!({ "near": [0.0, 0.0], "distanceM": distance }))
            .unwrap();
    let held: Vec<bool> = case["distances"]
        .as_array()
        .unwrap()
        .iter()
        .map(|away| {
            tree.holds(Point2d::new(away.as_f64().unwrap(), 0.0), 0.0, 0, &|_| {
                false
            })
        })
        .collect();
    let expected: Vec<bool> = case["holds"]
        .as_array()
        .unwrap()
        .iter()
        .map(|v| v.as_bool().unwrap())
        .collect();
    assert_eq!(held, expected);
}

/// a tree trigger with `resume` and its held-bit slot.
fn resumed_trigger(tree: serde_json::Value, slot: u32) -> AutoTrigger {
    let mut trigger = tree_trigger("while", tree, true, true);
    if let Some(TriggerCondition::Tree {
        resume,
        resume_slot,
        ..
    }) = &mut trigger.condition
    {
        *resume = true;
        *resume_slot = Some(slot);
    }
    trigger
}

/// a host that answers a check only on the leg whose trees read it, as the
/// bindings sample: a tick entering that leg, by a stop or flowing through a
/// merged waypoint, never tests the leg's trees with checks nobody read.
#[test]
fn a_leg_entered_mid_tick_asks_for_its_checks() {
    for flowing in [false, true] {
        a_leg_entered_mid_tick(flowing);
    }
}

fn a_leg_entered_mid_tick(flowing: bool) {
    let mut next = leg(
        Point2d::new(8.6, 5.5),
        vec![tree_trigger(
            "never",
            serde_json::json!({ "not": { "when": 0 } }),
            true,
            true,
        )],
    );
    if flowing {
        next.junction_from_previous =
            Some(tempo_core::auto_runtime::AutoJunction::Smooth { fraction: 1.0 });
    }
    let segments = vec![leg(Point2d::new(4.6, 5.5), Vec::new()), next];
    let mut rt = runtime(segments.clone(), 0.05, Alliance::Blue);
    let mut pose = START;
    let mut fired = Vec::new();
    let mut t = 0.0;
    while t <= 10.0 && !rt.is_complete() {
        loop {
            // the check is always true; the host reads it only on leg 1.
            let bits = if rt.current_segment_index() >= 1 {
                1u64 << 63
            } else {
                0
            };
            let inputs = AutoTickInputs {
                when_bits: bits,
                ..AutoTickInputs::default()
            };
            match rt.tick(pose, t, inputs) {
                AutoTick::Command(_) => break,
                AutoTick::NeedsFreshInputs => continue,
            }
        }
        rt.notify_blocking_done(t);
        if let Some(p) = rt.expected_pose(t) {
            pose = p;
        }
        fired.extend(rt.drain_fired());
        t += TICK_S;
    }
    assert!(rt.is_complete());
    assert!(
        fired.is_empty(),
        "flowing {flowing}: nothing fired: {fired:?}"
    );
}

/// a tick whose heading is not finite had no checks read, so it tests no
/// route-wide tree and starts or ends nothing.
#[test]
fn a_tick_without_a_whole_pose_tests_no_watch() {
    let segments = vec![leg(
        Point2d::new(12.6, 5.5),
        vec![tree_trigger(
            "while",
            serde_json::json!({ "when": 0 }),
            true,
            true,
        )],
    )];
    let mut rt = runtime(segments.clone(), 0.05, Alliance::Blue);
    let mut pose = START;
    let first = tick(&mut rt, &mut pose, 0.0, 1u64 << 63, &segments);
    assert_eq!(first, vec![(AutoFiredKind::Trigger, "while".to_string())]);
    let headless = Pose2d {
        theta_rad: f64::NAN,
        ..pose
    };
    let mut lost = headless;
    assert!(tick(&mut rt, &mut lost, TICK_S, 0, &segments).is_empty());
}

/// a resumed watch starts its `near` latches where the connecting drive's
/// watch left them: inside the release band, it keeps holding when that
/// watch held, and reports the state ended when it did not.
#[test]
fn a_resumed_near_keeps_the_connecting_drives_latch() {
    let tree = serde_json::json!({ "near": [2.6, 7.55], "distanceM": 2.0 });
    // the robot starts 2.05 m from the point: past 2.0, inside the 2.1 release.
    for (held, expected) in [
        (true, AutoFiredKind::Trigger),
        (false, AutoFiredKind::WindowEnd),
    ] {
        let segments = vec![leg(
            Point2d::new(12.6, 5.5),
            vec![resumed_trigger(tree.clone(), 0)],
        )];
        let mut rt = runtime(segments.clone(), 0.05, Alliance::Blue);
        let mut pose = START;
        let bits = if held { 1u64 << 63 } else { 0 };
        let first = tick(&mut rt, &mut pose, 0.0, bits, &segments);
        assert_eq!(first, vec![(expected, "while".to_string())], "held {held}");
    }
}
