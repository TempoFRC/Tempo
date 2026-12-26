//! The logging items a route's runtime reports (`crate::auto_log`): nothing
//! while the mask is clear, each event kind once it is set, the per-tick
//! frame, the zones in use, and the C ABI's buffers.

#![allow(clippy::disallowed_methods)]

use std::alloc::{GlobalAlloc, Layout, System};
use std::cell::Cell;
use std::ffi::c_void;
use std::sync::Arc;

use tempo_core::auto_log::{self, item, GiveUpCause, LogEvent, ReplanReason, WarningCode};
use tempo_core::auto_runtime::{
    AimKind, AutoAim, AutoJunction, AutoPhase, AutoRuntime, AutoRuntimeConfig, AutoSegment,
    AutoTick, AutoTickInputs,
};
use tempo_core::ffi::{
    tempo_auto_free, tempo_auto_log_v1, tempo_auto_log_zones_v1, tempo_auto_new,
    tempo_auto_set_log_mask, tempo_auto_tick, tempo_free_pack, tempo_load_pack,
    TEMPO_AUTO_LOG_EVENT_LEN, TEMPO_AUTO_LOG_FRAME_LEN,
};
use tempo_core::field::{parse_game_pack, Alliance, GamePack, Point2d, Pose2d};
use tempo_core::follower::{FollowerGains, FollowerKind};
use tempo_core::replanner::ReplanSettings;
use tempo_core::rotation::HeadingSpec;
use tempo_core::spline::SegmentMode;
use tempo_core::trajectory::TrajectoryConstraints;

thread_local! {
    static TRACK_ALLOCATIONS: Cell<bool> = const { Cell::new(false) };
    static THREAD_ALLOCATIONS: Cell<usize> = const { Cell::new(0) };
}

struct ThreadCountingAllocator;

unsafe impl GlobalAlloc for ThreadCountingAllocator {
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        TRACK_ALLOCATIONS.with(|tracking| {
            if tracking.get() {
                THREAD_ALLOCATIONS.with(|count| count.set(count.get() + 1));
            }
        });
        unsafe { System.alloc(layout) }
    }

    unsafe fn dealloc(&self, pointer: *mut u8, layout: Layout) {
        unsafe { System.dealloc(pointer, layout) }
    }

    unsafe fn realloc(&self, pointer: *mut u8, layout: Layout, new_size: usize) -> *mut u8 {
        TRACK_ALLOCATIONS.with(|tracking| {
            if tracking.get() {
                THREAD_ALLOCATIONS.with(|count| count.set(count.get() + 1));
            }
        });
        unsafe { System.realloc(pointer, layout, new_size) }
    }
}

#[global_allocator]
static TEST_ALLOCATOR: ThreadCountingAllocator = ThreadCountingAllocator;

const TICK_S: f64 = 0.02;
const START: Pose2d = Pose2d {
    x_m: 2.60,
    y_m: 5.50,
    theta_rad: 0.0,
};
const EVERY_ITEM: u32 = (1 << item::COUNT) - 1;

fn pack() -> Arc<GamePack> {
    let toml = std::fs::read_to_string(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../tests/fixtures/planning/fields/rebuilt2026Derived.toml"
    ))
    .expect("read rebuilt2026Derived.toml");
    Arc::new(parse_game_pack(&toml).expect("pack parses"))
}

fn leg(target: Point2d) -> AutoSegment {
    AutoSegment {
        target,
        constraints: TrajectoryConstraints {
            max_velocity_mps: 3.0,
            max_acceleration_mps2: 3.0,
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

fn config(replanning: bool) -> AutoRuntimeConfig {
    AutoRuntimeConfig {
        origin_alliance: Alliance::Blue,
        robot_radius_m: 0.46,
        obstacle_margin_m: 0.0,
        gains: FollowerGains::defaults(),
        settings: ReplanSettings {
            enabled: replanning,
            ..ReplanSettings::default()
        },
        default_translation_tolerance_m: 0.05,
        default_rotation_tolerance_rad: 0.05,
        preplan_ahead: 0,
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
    }
}

fn runtime(segments: Vec<AutoSegment>, replanning: bool) -> AutoRuntime {
    AutoRuntime::new(pack(), config(replanning), START, segments, Alliance::Blue)
}

fn drain(rt: &mut AutoRuntime) -> Vec<LogEvent> {
    let log = rt.log_events();
    std::iter::from_fn(|| log.pop()).collect()
}

/// Tick on the planned pose until the route is done or `limit_s` passes,
/// collecting every logging event in order.
fn drive(rt: &mut AutoRuntime, limit_s: f64) -> Vec<LogEvent> {
    let mut events = Vec::new();
    let mut pose = START;
    let mut t = 0.0;
    while t < limit_s && !rt.is_complete() {
        match rt.tick(pose, t, AutoTickInputs::default()) {
            AutoTick::Command(_) => {}
            AutoTick::NeedsFreshInputs => unreachable!("no host inputs on these legs"),
        }
        rt.notify_blocking_done(t);
        if let Some(p) = rt.expected_pose(t) {
            pose = p;
        }
        events.extend(drain(rt));
        t += TICK_S;
    }
    events
}

#[test]
fn a_runtime_nobody_logs_queues_nothing_and_reads_no_frame() {
    let mut rt = runtime(vec![leg(Point2d::new(6.0, 5.5))], false);
    let events = drive(&mut rt, 10.0);
    assert!(rt.is_complete());
    assert!(events.is_empty());
    let frame = rt.log_frame(1.0);
    assert_eq!(frame[0], 0.0);
    assert!(frame[1..20].iter().all(|v| v.is_nan()), "{frame:?}");
    assert_eq!(frame[20], 0.0, "nothing was dropped");
}

#[test]
fn a_leg_that_reaches_its_target_reports_its_arrival() {
    let mut rt = runtime(vec![leg(Point2d::new(6.0, 5.5))], false);
    rt.set_log_mask(EVERY_ITEM);
    let events = drive(&mut rt, 10.0);
    assert!(rt.is_complete());
    let arrivals: Vec<_> = events
        .iter()
        .filter_map(|event| match event {
            LogEvent::Arrival {
                leg,
                reached,
                translation_error_m,
                rotation_error_rad,
            } => Some((*leg, *reached, *translation_error_m, *rotation_error_rad)),
            _ => None,
        })
        .collect();
    assert_eq!(arrivals.len(), 1, "{events:?}");
    let (leg, reached, translation, rotation) = arrivals[0];
    assert_eq!(leg, 0);
    assert!(reached);
    assert!(translation <= 0.05, "{translation}");
    assert!(rotation.abs() <= 0.05, "{rotation}");
    assert!(!events
        .iter()
        .any(|event| matches!(event, LogEvent::GiveUp { .. })));
}

#[test]
fn a_leg_that_runs_out_of_time_gives_up_and_misses() {
    let mut segment = leg(Point2d::new(6.0, 5.5));
    segment.timeout_s = Some(0.5);
    let mut rt = runtime(vec![segment], false);
    rt.set_log_mask(EVERY_ITEM);
    let mut events = Vec::new();
    // the robot never moves, so the leg's give-up time ends it.
    let mut t = 0.0;
    while t < 2.0 && !rt.is_complete() {
        rt.tick(START, t, AutoTickInputs::default());
        rt.notify_blocking_done(t);
        events.extend(drain(&mut rt));
        t += TICK_S;
    }
    assert!(rt.is_complete());
    let give_up = events.iter().find_map(|event| match event {
        LogEvent::GiveUp {
            leg, cause, x_m, ..
        } => Some((*leg, *cause, *x_m)),
        _ => None,
    });
    assert_eq!(give_up, Some((0, GiveUpCause::Timeout, START.x_m)));
    let arrival = events.iter().find_map(|event| match event {
        LogEvent::Arrival {
            reached,
            translation_error_m,
            ..
        } => Some((*reached, *translation_error_m)),
        _ => None,
    });
    let (reached, error) = arrival.expect("the leg's end is reported");
    assert!(!reached);
    assert!((error - 3.4).abs() < 1e-9, "{error}");
}

#[test]
fn a_shove_off_the_path_replans_and_says_why() {
    let mut rt = runtime(vec![leg(Point2d::new(7.0, 5.5))], true);
    rt.set_log_mask(EVERY_ITEM);
    let mut pose = START;
    let mut t = 0.0;
    let mut events = Vec::new();
    // pushed sideways a little more each loop, slower than a pose jump
    let mut push = 0.0;
    while t < 10.0 && !rt.is_complete() {
        rt.tick(pose, t, AutoTickInputs::default());
        rt.notify_blocking_done(t);
        if let Some(p) = rt.expected_pose(t) {
            pose = p;
        }
        if rt.phase() == AutoPhase::Driving && t > 0.5 {
            push = f64::min(push + 0.02, 0.6);
        }
        pose.y_m += push;
        events.extend(drain(&mut rt));
        t += TICK_S;
    }
    let replan = events.iter().find_map(|event| match event {
        LogEvent::Replan { leg, outcome } => Some((*leg, *outcome)),
        _ => None,
    });
    let (leg, outcome) = replan.expect("the shove replans");
    assert_eq!(leg, 0);
    assert_eq!(outcome.reason, ReplanReason::OffPath);
    assert!(outcome.installed);
    assert!(
        outcome.tracking_error_m > 0.25,
        "{}",
        outcome.tracking_error_m
    );
}

#[test]
fn an_aim_taking_over_the_heading_is_a_rotation_event() {
    let mut segment = leg(Point2d::new(7.6, 5.5));
    segment.aims = vec![
        AutoAim {
            kind: AimKind::TowardPoint,
            angle_rad: 0.0,
            point: Point2d { x_m: 4.0, y_m: 4.0 },
            at_fraction: Some(0.0),
            until_fraction: None,
            condition: None,
            turn_rate_rad_s: None,
        },
        AutoAim {
            kind: AimKind::Heading,
            angle_rad: 1.0,
            point: Point2d { x_m: 0.0, y_m: 0.0 },
            at_fraction: Some(0.6),
            until_fraction: None,
            condition: None,
            turn_rate_rad_s: None,
        },
    ];
    let mut rt = runtime(vec![segment], false);
    rt.set_log_mask(1 << item::ROTATION_EVENTS);
    let events = drive(&mut rt, 10.0);
    let aims: Vec<_> = events
        .iter()
        .map(|event| match event {
            LogEvent::Aim {
                leg,
                aim,
                heading_rad,
            } => (*leg, *aim, *heading_rad),
            other => panic!("only rotation events are on: {other:?}"),
        })
        .collect();
    assert_eq!(aims.len(), 2, "{aims:?}");
    assert_eq!((aims[0].0, aims[0].1), (0, 0));
    assert_eq!((aims[1].0, aims[1].1), (0, 1));
    assert!((aims[1].2 - 1.0).abs() < 1e-12);
}

#[test]
fn warnings_turned_on_after_construction_still_carry_the_routes_corner_lines() {
    let mut first = leg(Point2d::new(6.0, 5.5));
    first.hook_paced = true;
    let mut second = leg(Point2d::new(3.0, 5.5));
    second.hook_paced = true;
    second.junction_from_previous = Some(AutoJunction::Smooth { fraction: 1.0 });
    let mut rt = runtime(vec![first, second], false);
    let said = rt.arrival_diagnostics();
    assert_eq!(said.len(), 1, "{said:?}");
    rt.set_log_mask(1 << item::WARNINGS);
    let events = drain(&mut rt);
    assert_eq!(
        events,
        vec![LogEvent::Warning {
            code: WarningCode::Arrival,
            text: said[0].clone(),
        }]
    );
}

/// A runtime of `segments` whose start is the robot's pose, read at `start`.
fn live_start_runtime(segments: Vec<AutoSegment>, start: Pose2d) -> AutoRuntime {
    let mut config = config(false);
    config.start_from_live = true;
    AutoRuntime::new(pack(), config, start, segments, Alliance::Blue)
}

fn arrival_warnings(events: &[LogEvent]) -> Vec<String> {
    events
        .iter()
        .filter_map(|event| match event {
            LogEvent::Warning {
                code: WarningCode::Arrival,
                text,
            } => Some(text.clone()),
            _ => None,
        })
        .collect()
}

/// A route with no start pose of its own, pre-planned from where the robot
/// is parked, whose first leg gives up after a time and so ends its own plan:
/// the corner at that leg's end is drawn from a start the route may never
/// drive from. The advice on it waits for the first tick, and is said then
/// when the start the route runs from does turn the corner.
#[test]
fn a_live_start_holds_the_first_corners_advice_until_the_first_tick() {
    let parked = Pose2d::new(6.0, 5.5, std::f64::consts::PI);
    let mut first = leg(Point2d::new(3.0, 5.5));
    first.timeout_s = Some(2.0);
    // back along the way the route around the obstacle arrives: a corner
    // that reverses the robot's travel
    let mut second = leg(Point2d::new(3.1, 6.1));
    second.junction_from_previous = Some(AutoJunction::Smooth { fraction: 1.0 });
    let mut rt = live_start_runtime(vec![first, second], parked);
    assert!(
        rt.arrival_diagnostics().is_empty(),
        "{:?}",
        rt.arrival_diagnostics()
    );
    rt.set_log_mask(1 << item::WARNINGS);
    assert!(arrival_warnings(&drain(&mut rt)).is_empty());

    match rt.tick(parked, 0.0, AutoTickInputs::default()) {
        AutoTick::Command(_) => {}
        AutoTick::NeedsFreshInputs => unreachable!("no host inputs on these legs"),
    }
    let said = rt.arrival_diagnostics();
    assert_eq!(said.len(), 1, "{said:?}");
    assert!(
        said[0].contains("carries no speed into leg 2"),
        "{}",
        said[0]
    );
    assert_eq!(arrival_warnings(&drain(&mut rt)), said);
}

/// The same route with its start authored: the corner is the one the route
/// drives, so the advice is said as the runtime is built.
#[test]
fn an_authored_start_says_the_first_corners_advice_as_it_is_built() {
    let mut first = leg(Point2d::new(3.0, 5.5));
    first.timeout_s = Some(2.0);
    // back along the way the route around the obstacle arrives: a corner
    // that reverses the robot's travel
    let mut second = leg(Point2d::new(3.1, 6.1));
    second.junction_from_previous = Some(AutoJunction::Smooth { fraction: 1.0 });
    let start = Pose2d::new(6.0, 5.5, std::f64::consts::PI);
    let rt = AutoRuntime::new(
        pack(),
        config(false),
        start,
        vec![first, second],
        Alliance::Blue,
    );
    let said = rt.arrival_diagnostics();
    assert_eq!(said.len(), 1, "{said:?}");
    assert!(
        said[0].contains("carries no speed into leg 2"),
        "{}",
        said[0]
    );
}

/// A corner between two authored targets reads nothing of the start, so a
/// live start leaves its advice where it was.
#[test]
fn a_live_start_says_a_later_corners_advice_as_it_is_built() {
    let parked = START;
    let mut first = leg(Point2d::new(3.6, 5.5));
    first.timeout_s = Some(2.0);
    let mut second = leg(Point2d::new(5.6, 5.5));
    second.timeout_s = Some(2.0);
    second.junction_from_previous = Some(AutoJunction::Smooth { fraction: 1.0 });
    let mut third = leg(Point2d::new(4.0, 5.5));
    third.junction_from_previous = Some(AutoJunction::Smooth { fraction: 1.0 });
    let rt = live_start_runtime(vec![first, second, third], parked);
    let said = rt.arrival_diagnostics();
    assert!(
        said.iter()
            .any(|line| line.contains("carries no speed into leg 3")),
        "{said:?}"
    );
}

#[test]
fn the_frame_carries_only_the_items_that_are_on() {
    let mut rt = runtime(vec![leg(Point2d::new(6.0, 5.5))], false);
    rt.set_log_mask((1 << item::PLANNED_POSE) | (1 << item::ERROR));
    let mut pose = START;
    let mut t = 0.0;
    while rt.phase() != AutoPhase::Driving {
        rt.tick(pose, t, AutoTickInputs::default());
        rt.notify_blocking_done(t);
        t += TICK_S;
    }
    for _ in 0..20 {
        rt.tick(pose, t, AutoTickInputs::default());
        pose = rt.expected_pose(t).unwrap();
        t += TICK_S;
    }
    // the robot sits 0.1 m short of the planned pose
    let behind = Pose2d {
        x_m: pose.x_m - 0.1,
        ..pose
    };
    rt.tick(behind, t, AutoTickInputs::default());
    let planned = rt.expected_pose(t).unwrap();
    let frame = rt.log_frame(t);
    assert_eq!(
        &frame[1..5],
        &[1.0, planned.x_m, planned.y_m, planned.theta_rad]
    );
    assert!(frame[5..9].iter().all(|v| v.is_nan()), "target is off");
    assert_eq!(frame[9], 1.0);
    let (sin, cos) = behind.theta_rad.sin_cos();
    let (dx, dy) = (planned.x_m - behind.x_m, planned.y_m - behind.y_m);
    assert!((frame[10] - (dx * cos + dy * sin)).abs() < 1e-9);
    assert!((frame[11] - (dy * cos - dx * sin)).abs() < 1e-9);
    assert!(frame[10] > 0.09, "the planned pose is ahead of the robot");
    assert!(frame[13..20].iter().all(|v| v.is_nan()), "{frame:?}");
}

/// The planned speeds in a frame: `None` when the frame leaves them out.
fn planned_speeds(frame: &[f64]) -> Option<[f64; 3]> {
    (frame[13] == 1.0).then(|| [frame[14], frame[15], frame[16]])
}

#[test]
fn the_planned_speeds_are_zero_on_every_loop_the_route_holds_the_robot_at_rest() {
    // loops with no plan installed yet hold the robot at rest; a consumer
    // handed nothing there would keep the planned speeds of the route that
    // ran before this one
    let mut first = leg(Point2d::new(6.0, 5.5));
    first.run_before = vec!["deploy".to_string()];
    let mut rt = runtime(vec![first], false);
    rt.set_log_mask(1 << item::PLANNED_SPEEDS);
    let mut pose = START;
    let mut t = 0.0;
    for _ in 0..5 {
        rt.tick(pose, t, AutoTickInputs::default());
        assert_eq!(rt.phase(), AutoPhase::PreBlocking);
        assert_eq!(planned_speeds(&rt.log_frame(t)), Some([0.0, 0.0, 0.0]));
        t += TICK_S;
    }
    rt.notify_blocking_done(t);
    let mut peak: f64 = 0.0;
    while !rt.is_complete() && t < 10.0 {
        rt.tick(pose, t, AutoTickInputs::default());
        rt.notify_blocking_done(t);
        let speeds = planned_speeds(&rt.log_frame(t));
        let [vx, vy, _] = speeds.expect("every loop of the route has planned speeds");
        peak = peak.max(vx.hypot(vy));
        if let Some(p) = rt.expected_pose(t) {
            pose = p;
        }
        t += TICK_S;
    }
    assert!(rt.is_complete());
    assert!(peak > 1.0, "the leg plans motion: {peak}");
    assert_eq!(planned_speeds(&rt.log_frame(t)), Some([0.0, 0.0, 0.0]));
}

#[test]
fn a_logged_driving_tick_allocates_nothing() {
    let mut segment = leg(Point2d::new(7.6, 5.5));
    segment.aims = vec![AutoAim {
        kind: AimKind::TowardPoint,
        angle_rad: 0.0,
        point: Point2d { x_m: 4.0, y_m: 4.0 },
        at_fraction: Some(0.0),
        until_fraction: None,
        condition: None,
        turn_rate_rad_s: Some(std::f64::consts::PI),
    }];
    for mask in [0, EVERY_ITEM] {
        let mut rt = runtime(vec![segment.clone()], false);
        rt.set_log_mask(mask);
        let mut pose = START;
        let mut t = 0.0;
        for _ in 0..10 {
            rt.tick(pose, t, AutoTickInputs::default());
            rt.notify_blocking_done(t);
            if let Some(p) = rt.expected_pose(t) {
                pose = p;
            }
            t += TICK_S;
        }
        drain(&mut rt);
        rt.drain_fired();
        THREAD_ALLOCATIONS.with(|count| count.set(0));
        TRACK_ALLOCATIONS.with(|tracking| tracking.set(true));
        let out = rt.tick(pose, t, AutoTickInputs::default());
        let frame = rt.log_frame(t);
        let log = rt.log_events();
        while log.pop().is_some() {}
        TRACK_ALLOCATIONS.with(|tracking| tracking.set(false));
        std::hint::black_box((out, frame));
        let allocations = THREAD_ALLOCATIONS.with(Cell::get);
        assert_eq!(allocations, 0, "mask {mask:#x}");
    }
}

#[test]
#[ignore = "manual release-mode tick timing; no wall-clock assertion"]
fn logged_tick_cost() {
    for (name, mask) in [("off", 0), ("on", EVERY_ITEM)] {
        let mut rt = runtime(vec![leg(Point2d::new(15.0, 5.5))], false);
        rt.set_log_mask(mask);
        let mut t = 0.0;
        while rt.phase() != AutoPhase::Driving {
            rt.tick(START, t, AutoTickInputs::default());
            rt.notify_blocking_done(t);
            t += TICK_S;
        }
        let mut batches = Vec::new();
        for _ in 0..9 {
            let started = std::time::Instant::now();
            for _ in 0..20_000 {
                std::hint::black_box(rt.tick(
                    std::hint::black_box(START),
                    t,
                    AutoTickInputs::default(),
                ));
                if mask != 0 {
                    std::hint::black_box(rt.log_frame(t));
                    let log = rt.log_events();
                    while log.pop().is_some() {}
                }
            }
            batches.push(started.elapsed().as_secs_f64() * 1e9 / 20_000.0);
        }
        batches.sort_by(f64::total_cmp);
        println!(
            "logging {name}: tick ns median={:.0} min={:.0} max={:.0}",
            batches[4], batches[0], batches[8]
        );
    }
}

const PACK: &str = r#"
[meta]
name = "Test"
year = 2026
schemaVersion = 1
tempoVersion = "^1.0"

[field]
lengthM = 20.0
widthM = 20.0
origin = "alwaysBlue"

[[field.obstacles]]
id = "pillar"
type = "rectangle"
minM = [9.0, 1.0]
maxM = [10.0, 2.0]
alliance = "neutral"

[mirroring.alliance]
strategy = "centerRotate"
fieldCenterM = [10.0, 10.0]

[mirroring.naming]
allianceSwaps = []
symmetrySwaps = []
"#;

const ROUTE: &str = r#"{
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
    "preplanAhead": 0,
    "maxAngularVelocityRadS": 0.0,
    "followerLatencyS": 0.0,
    "footprintPlainCircle": true
  },
  "avoidZoneMask": "0",
  "segments": [
    {
      "target": [6.0, 5.0],
      "constraints": [2.0, 2.0, 5.0, 0.0, 0.0, 0.0],
      "rotation": { "startHeadingRad": 0.0, "faceTravel": false, "keyframes": [] },
      "timeoutS": 0.1,
      "runBefore": [],
      "runDuring": [],
      "runAfter": [],
      "triggers": [],
      "hasUntil": false,
      "followBase": "TRAJECTORY",
      "followScalar": 0.0,
      "curveStyle": "SMOOTH",
      "advanced": false
    }
  ]
}"#;

fn ffi_auto() -> (*mut c_void, *mut c_void) {
    let pack = unsafe { tempo_load_pack(PACK.as_ptr(), PACK.len() as u32) };
    assert!(!pack.is_null());
    let auto = unsafe { tempo_auto_new(pack, ROUTE.as_ptr(), ROUTE.len() as u32, 0) };
    assert!(!auto.is_null());
    (pack, auto)
}

unsafe fn ffi_tick(auto: *mut c_void, now_s: f64) -> i32 {
    let mut speeds = [f64::NAN; 3];
    tempo_auto_tick(
        auto,
        2.0,
        5.0,
        0.0,
        now_s,
        0,
        0,
        0,
        std::ptr::null(),
        0,
        speeds.as_mut_ptr(),
        std::ptr::null_mut(),
        0,
    )
}

#[test]
fn the_c_abi_drains_events_with_their_codes_and_keeps_what_does_not_fit() {
    let (pack, auto) = ffi_auto();
    assert_eq!(unsafe { tempo_auto_set_log_mask(auto, EVERY_ITEM) }, 0);
    let mut t = 0.0;
    while t < 1.0 {
        assert!(unsafe { ffi_tick(auto, t) } >= 0);
        t += TICK_S;
    }
    // The timeout warning precedes the give-up and missed arrival.
    // A one-event buffer takes the oldest and keeps the other two.
    let mut frame = [0.0; TEMPO_AUTO_LOG_FRAME_LEN as usize];
    let mut events = [0.0; TEMPO_AUTO_LOG_EVENT_LEN as usize];
    let n = unsafe {
        tempo_auto_log_v1(
            auto,
            t,
            frame.as_mut_ptr(),
            frame.len() as u32,
            events.as_mut_ptr(),
            1,
            std::ptr::null_mut(),
            0,
        )
    };
    assert_eq!(n, 1);
    assert_eq!(frame[0], 2.0, "two events still wait");
    assert_eq!(events[0], 5.0);
    assert!(events[1].is_nan());
    assert_eq!(events[2], f64::from(WarningCode::LegGaveUp.code()));
    let n = unsafe {
        tempo_auto_log_v1(
            auto,
            t,
            frame.as_mut_ptr(),
            frame.len() as u32,
            events.as_mut_ptr(),
            1,
            std::ptr::null_mut(),
            0,
        )
    };
    assert_eq!(n, 1);
    assert_eq!(frame[0], 1.0, "one event still waits");
    assert_eq!(&events[..3], &[2.0, 0.0, 0.0]);
    assert_eq!(&events[3..6], &[2.0, 5.0, 0.0]);
    let n = unsafe {
        tempo_auto_log_v1(
            auto,
            t,
            frame.as_mut_ptr(),
            frame.len() as u32,
            events.as_mut_ptr(),
            1,
            std::ptr::null_mut(),
            0,
        )
    };
    assert_eq!(n, 1);
    assert_eq!(&events[..3], &[3.0, 0.0, 0.0]);
    assert!((events[3] - 4.0).abs() < 1e-9, "distance from the target");
    assert_eq!(frame[0], 0.0);
    unsafe { tempo_auto_free(auto) };
    unsafe { tempo_free_pack(pack) };
}

#[test]
fn the_c_abi_refuses_a_null_buffer_with_a_capacity() {
    let (pack, auto) = ffi_auto();
    let rc = unsafe {
        tempo_auto_log_v1(
            auto,
            0.0,
            std::ptr::null_mut(),
            4,
            std::ptr::null_mut(),
            0,
            std::ptr::null_mut(),
            0,
        )
    };
    assert_eq!(rc, -1);
    assert_eq!(
        unsafe { tempo_auto_set_log_mask(std::ptr::null_mut(), 1) },
        -1
    );
    unsafe { tempo_auto_free(auto) };
    unsafe { tempo_free_pack(pack) };
}

#[test]
fn the_zones_in_use_name_their_kind_and_outline() {
    let (pack, auto) = ffi_auto();
    unsafe { ffi_tick(auto, 0.0) };
    let mut sizes = [0u32; 2];
    let count = unsafe {
        tempo_auto_log_zones_v1(
            auto,
            std::ptr::null_mut(),
            0,
            std::ptr::null_mut(),
            0,
            sizes.as_mut_ptr(),
        )
    };
    assert_eq!(count, 1);
    assert_eq!(sizes, [10, 7]);
    let mut points = vec![0.0; sizes[0] as usize];
    let mut names = vec![0u8; sizes[1] as usize];
    let count = unsafe {
        tempo_auto_log_zones_v1(
            auto,
            points.as_mut_ptr(),
            sizes[0],
            names.as_mut_ptr(),
            sizes[1],
            sizes.as_mut_ptr(),
        )
    };
    assert_eq!(count, 1);
    assert_eq!(names, b"pillar\n");
    assert_eq!(
        points,
        vec![0.0, 4.0, 9.0, 1.0, 10.0, 1.0, 10.0, 2.0, 9.0, 2.0]
    );
    unsafe { tempo_auto_free(auto) };
    unsafe { tempo_free_pack(pack) };
}

const _: () = assert!(item::COUNT <= 32, "every item bit fits the u32 mask");

#[test]
fn every_event_bit_is_an_item_bit() {
    assert_eq!(auto_log::EVENT_BITS & !EVERY_ITEM, 0);
}

#[test]
fn a_leg_an_until_condition_ends_far_from_its_target_is_not_reached() {
    let mut segment = leg(Point2d::new(7.0, 5.5));
    segment.has_until = true;
    let mut rt = runtime(vec![segment], false);
    rt.set_log_mask(1 << item::ARRIVALS);
    let ended = AutoTickInputs {
        until: true,
        ..AutoTickInputs::default()
    };
    let mut events = Vec::new();
    let mut t = 0.0;
    while t < 2.0 && !rt.is_complete() {
        let inputs = if rt.phase() == AutoPhase::Driving {
            ended.clone()
        } else {
            AutoTickInputs::default()
        };
        rt.tick(START, t, inputs);
        rt.notify_blocking_done(t);
        events.extend(drain(&mut rt));
        t += TICK_S;
    }
    assert!(rt.is_complete());
    assert!(
        rt.missed_segments().is_empty(),
        "an until leg is not missed"
    );
    let arrival = events.iter().find_map(|event| match event {
        LogEvent::Arrival {
            reached,
            translation_error_m,
            ..
        } => Some((*reached, *translation_error_m)),
        _ => None,
    });
    let (reached, error) = arrival.expect("the leg's end is reported");
    assert!(
        !reached,
        "4.4 m from its target is not inside its tolerance"
    );
    assert!((error - 4.4).abs() < 1e-9, "{error}");
}

#[test]
fn events_past_the_queue_are_counted_in_the_frame() {
    // a route of sharp arrival(through) corners: each says a corner line, and
    // turning warnings on queues every one of them at once
    let mut segments = Vec::new();
    for i in 0..(auto_log::EVENT_CAPACITY + 6) {
        let mut segment = leg(Point2d::new(if i % 2 == 0 { 6.0 } else { 3.0 }, 5.5));
        segment.hook_paced = true;
        if i > 0 {
            segment.junction_from_previous = Some(AutoJunction::Smooth { fraction: 1.0 });
        }
        segments.push(segment);
    }
    let mut rt = runtime(segments, false);
    let lines = rt.arrival_diagnostics().len();
    assert!(lines > auto_log::EVENT_CAPACITY, "{lines} corner lines");
    rt.set_log_mask(1 << item::WARNINGS);
    let frame = rt.log_frame(0.0);
    assert_eq!(frame[0], auto_log::EVENT_CAPACITY as f64);
    assert_eq!(frame[20], (lines - auto_log::EVENT_CAPACITY) as f64);
}

#[test]
fn a_zone_probe_with_null_buffers_on_a_pack_with_no_zones_writes_nothing() {
    const EMPTY: &str = r#"
[meta]
name = "Empty"
year = 2026
schemaVersion = 1
tempoVersion = "^1.0"

[field]
lengthM = 20.0
widthM = 20.0
origin = "alwaysBlue"

[mirroring.alliance]
strategy = "centerRotate"
fieldCenterM = [10.0, 10.0]

[mirroring.naming]
allianceSwaps = []
symmetrySwaps = []
"#;
    let pack = unsafe { tempo_load_pack(EMPTY.as_ptr(), EMPTY.len() as u32) };
    assert!(!pack.is_null());
    let auto = unsafe { tempo_auto_new(pack, ROUTE.as_ptr(), ROUTE.len() as u32, 0) };
    assert!(!auto.is_null());
    unsafe { ffi_tick(auto, 0.0) };
    let mut sizes = [u32::MAX; 2];
    let count = unsafe {
        tempo_auto_log_zones_v1(
            auto,
            std::ptr::null_mut(),
            0,
            std::ptr::null_mut(),
            0,
            sizes.as_mut_ptr(),
        )
    };
    assert_eq!(count, 0);
    assert_eq!(sizes, [0, 0]);
    unsafe { tempo_auto_free(auto) };
    unsafe { tempo_free_pack(pack) };
}

/// Drive a two-leg route whose first leg hands over moving, the robot on
/// its plan shifted `aside_m` to its left, and return the first leg's
/// arrival as `(reached, translation error)` with how far the robot stood
/// from that leg's target on the loop it was logged.
fn passing_arrival(aside_m: f64) -> (bool, f64, f64) {
    passing_arrival_reset(aside_m, 0.0)
}

/// [`passing_arrival`] with the pose estimate `reset_m` behind the robot's
/// plan along x until the plan is 0.1 m short of the first target, and that
/// far ahead of it from then on: a pose reset that carries the estimate
/// across the target in one loop.
fn passing_arrival_reset(aside_m: f64, reset_m: f64) -> (bool, f64, f64) {
    let via = Point2d::new(START.x_m + 2.5, START.y_m);
    let mut second = leg(Point2d::new(START.x_m + 5.0, START.y_m + 1.2));
    second.junction_from_previous = Some(AutoJunction::Smooth { fraction: 1.0 });
    // a leg with its own tolerance keeps its own plan, so the first leg ends
    // by handing over to it
    second.translation_tolerance_m = Some(0.05);
    let mut rt = runtime(vec![leg(via), second], false);
    rt.set_log_mask(EVERY_ITEM);
    let mut pose = START;
    let mut t = 0.0;
    while t < 10.0 && !rt.is_complete() {
        match rt.tick(pose, t, AutoTickInputs::default()) {
            AutoTick::Command(_) => {}
            AutoTick::NeedsFreshInputs => unreachable!("no host inputs on these legs"),
        }
        rt.notify_blocking_done(t);
        for event in drain(&mut rt) {
            if let LogEvent::Arrival {
                leg: 0,
                reached,
                translation_error_m,
                ..
            } = event
            {
                let stood = (pose.x_m - via.x_m).hypot(pose.y_m - via.y_m);
                return (reached, translation_error_m, stood);
            }
        }
        if let Some(p) = rt.expected_pose(t) {
            let along = if p.x_m < via.x_m - 0.1 {
                -reset_m
            } else {
                reset_m
            };
            pose = Pose2d::new(p.x_m + along, p.y_m + aside_m, p.theta_rad);
        }
        t += TICK_S;
    }
    panic!("the first leg never arrived");
}

/// A leg that hands over moving ends on a loop, with the robot up to a
/// loop's travel from its target along its course. Its arrival says how
/// close the course passes the target: a robot 4.5 cm beside its plan stands
/// 5.7 cm from the target on that loop and passes it at 4.3 cm, inside the
/// 5 cm tolerance.
#[test]
fn a_leg_handed_over_moving_is_measured_where_the_robot_passes_its_target() {
    for aside_m in [0.04, 0.045, 0.048] {
        let (reached, error, stood) = passing_arrival(aside_m);
        assert!(stood > 0.05, "{aside_m}: the loop ended {stood} m away");
        assert!(
            reached && error < aside_m && error > aside_m - 0.005,
            "{aside_m}: reached {reached}, passing at {error} m"
        );
    }
    for aside_m in [0.06, 0.08] {
        let (reached, error, stood) = passing_arrival(aside_m);
        assert!(
            !reached && error < stood && error > aside_m - 0.005,
            "{aside_m}: reached {reached}, passing at {error} m, standing {stood} m away"
        );
    }
    // a robot inside the tolerance on a loop arrives there, as a leg that stops does
    let (reached, error, stood) = passing_arrival(0.0);
    assert!(
        reached && (error - stood).abs() < 1e-9 && error < 0.05,
        "{error}, {stood}"
    );
}

/// A pose estimate reset from short of a through target to past it never
/// drove the ground between, so the leg did not pass its target there.
#[test]
fn a_pose_reset_across_the_target_is_not_a_pass() {
    let (reached, error, stood) = passing_arrival_reset(0.0, 0.2);
    assert!(
        !reached && error > 0.1,
        "reached {reached}, passing at {error} m, standing {stood} m away"
    );
}
