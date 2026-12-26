//! Calling-thread allocation checks for steady driving ticks. Construction,
//! warmups and background workers are outside the measured interval.

#![allow(clippy::disallowed_methods)]

use std::alloc::{GlobalAlloc, Layout, System};
use std::cell::Cell;
use std::sync::Arc;

use tempo_core::auto_runtime::{
    AimKind, AutoAim, AutoRuntime, AutoRuntimeConfig, AutoSegment, AutoTick, AutoTickInputs,
    AutoTrigger, TriggerCondition, TriggerMode,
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

fn pack() -> Arc<GamePack> {
    let toml = std::fs::read_to_string(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../tests/fixtures/planning/fields/rebuilt2026Derived.toml"
    ))
    .expect("read rebuilt2026Derived.toml");
    Arc::new(parse_game_pack(&toml).expect("pack parses"))
}

fn aimed_leg() -> AutoSegment {
    AutoSegment {
        target: Point2d {
            x_m: 7.60,
            y_m: 5.50,
        },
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
        aims: vec![
            AutoAim {
                kind: AimKind::TowardPoint,
                angle_rad: 0.0,
                point: Point2d { x_m: 4.0, y_m: 4.0 },
                at_fraction: Some(0.0),
                until_fraction: None,
                condition: None,
                turn_rate_rad_s: Some(std::f64::consts::PI),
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
        ],
        hook_paced: false,
        arrive_with: None,
        bias: None,
        rotation_markers: Vec::new(),
    }
}

fn runtime() -> AutoRuntime {
    runtime_with_triggers(Vec::new())
}

fn runtime_with_triggers(triggers: Vec<AutoTrigger>) -> AutoRuntime {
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
    };
    let mut leg = aimed_leg();
    leg.triggers = triggers;
    AutoRuntime::new(pack(), config, START, vec![leg], Alliance::Blue)
}

fn boundary_triggers() -> Vec<AutoTrigger> {
    [
        TriggerCondition::Entered("neutralZone".into()),
        TriggerCondition::Exited("neutralZone".into()),
    ]
    .into_iter()
    .enumerate()
    .map(|(i, condition)| AutoTrigger {
        label: format!("boundary-{i}"),
        value: 0.0,
        mode: TriggerMode::Condition,
        declaration_id: i as u32,
        end_fraction: None,
        condition: Some(condition),
    })
    .collect()
}

#[test]
fn unchanged_zone_boundaries_do_not_allocate_during_driving() {
    let mut rt = runtime_with_triggers(boundary_triggers());
    for _ in 0..10 {
        let out = rt.tick(START, TICK_S, AutoTickInputs::default());
        assert!(matches!(out, AutoTick::Command(_)));
        rt.notify_blocking_done(TICK_S);
    }
    rt.drain_fired();
    assert_eq!(rt.phase(), tempo_core::auto_runtime::AutoPhase::Driving);
    THREAD_ALLOCATIONS.with(|count| count.set(0));
    TRACK_ALLOCATIONS.with(|tracking| tracking.set(true));
    for _ in 0..100 {
        std::hint::black_box(rt.tick(START, TICK_S, AutoTickInputs::default()));
    }
    TRACK_ALLOCATIONS.with(|tracking| tracking.set(false));
    let allocations = THREAD_ALLOCATIONS.with(Cell::get);
    assert_eq!(rt.phase(), tempo_core::auto_runtime::AutoPhase::Driving);
    assert!(rt.drain_fired().is_empty());
    assert_eq!(allocations, 0, "unchanged boundary latches allocated");
}

#[test]
fn targeted_crossing_ticks_with_an_unextended_footprint_allocate_nothing() {
    use serde_json::json;
    use tempo_core::auto_runtime::route_from_json;

    let pack = Arc::new(
        parse_game_pack(
            r#"
[meta]
name = "Crossing allocation check"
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
minM = [4.5, 1.0]
maxM = [5.5, 7.0]
"#,
        )
        .unwrap(),
    );
    for heading in [None, Some(0.0)] {
        let mut target = json!({"xM": 5.0, "yM": 5.5});
        if let Some(heading) = heading {
            target["headingRad"] = json!(heading);
        }
        let route = json!({
            "schema": "tempo.sequencing-route/v1",
            "originAlliance": "BLUE",
            "startPose": [START.x_m, START.y_m, START.theta_rad],
            "config": {
                "robotRadiusM": 0.2,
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
                "footprint": [[-0.3, -0.25], [0.3, -0.25], [0.3, 0.25], [-0.3, 0.25]],
                "footprintPlainCircle": false
            },
            "segments": [{
                "target": [7.6, 5.5],
                "constraints": [2.0, 3.0, 6.0, 0.0, 0.0, 0.0],
                "rotation": {"startHeadingRad": 0.0, "faceTravel": false, "keyframes": []},
                "runBefore": [],
                "runDuring": [],
                "runAfter": [],
                "triggers": [],
                "followBase": "TRAJECTORY",
                "followScalar": 0.0,
                "curveStyle": "SMOOTH",
                "crossings": [{"id": "bump", "allowanceM": 0.0, "target": target}]
            }]
        });
        let (mut config, start, segments) = route_from_json(&route.to_string()).unwrap();
        config.planning_mode = tempo_core::auto_runtime::PlanningMode::Replay;
        let mut runtime = AutoRuntime::new(pack.clone(), config, start, segments, Alliance::Blue);
        for index in 0..10 {
            let now_s = index as f64 * TICK_S;
            assert!(matches!(
                runtime.tick(START, now_s, AutoTickInputs::default()),
                AutoTick::Command(_)
            ));
            runtime.notify_blocking_done(now_s);
        }
        assert_eq!(
            runtime.phase(),
            tempo_core::auto_runtime::AutoPhase::Driving
        );
        assert!(runtime.drain_fired().is_empty());

        let mut command = tempo_core::follower::ChassisSpeeds::ZERO;
        THREAD_ALLOCATIONS.with(|count| count.set(0));
        TRACK_ALLOCATIONS.with(|tracking| tracking.set(true));
        for _ in 0..100 {
            match runtime.tick(START, 0.2, AutoTickInputs::default()) {
                AutoTick::Command(next) => command = std::hint::black_box(next),
                AutoTick::NeedsFreshInputs => unreachable!("no host inputs on this leg"),
            }
        }
        TRACK_ALLOCATIONS.with(|tracking| tracking.set(false));
        let allocations = THREAD_ALLOCATIONS.with(Cell::get);

        assert!(command.vx_mps.hypot(command.vy_mps) > 0.0);
        assert_eq!(
            runtime.phase(),
            tempo_core::auto_runtime::AutoPhase::Driving
        );
        assert!(runtime.drain_fired().is_empty());
        assert!(runtime.missed_segments().is_empty());
        assert_eq!(allocations, 0, "heading={heading:?}");
    }
}

#[test]
#[ignore = "manual release-mode tick timing; no wall-clock assertion"]
fn boundary_trigger_tick_benchmark() {
    let mut rt = runtime_with_triggers(boundary_triggers());
    for _ in 0..1000 {
        std::hint::black_box(rt.tick(START, TICK_S, AutoTickInputs::default()));
        rt.notify_blocking_done(TICK_S);
    }
    let mut batches = Vec::new();
    for _ in 0..9 {
        let started = std::time::Instant::now();
        for _ in 0..100_000 {
            std::hint::black_box(rt.tick(
                std::hint::black_box(START),
                TICK_S,
                AutoTickInputs::default(),
            ));
        }
        batches.push(started.elapsed().as_secs_f64() * 1e9 / 100_000.0);
    }
    batches.sort_by(f64::total_cmp);
    println!(
        "boundary tick ns: median={} batches={batches:?}",
        batches[4]
    );
}

#[test]
fn a_driving_tick_of_an_aimed_leg_allocates_nothing() {
    let mut rt = runtime();
    let mut pose = START;
    let mut t = 0.0;
    // warm up: plan, arm the first aim, settle into steady driving.
    for _ in 0..10 {
        match rt.tick(pose, t, AutoTickInputs::default()) {
            AutoTick::Command(_) => {}
            AutoTick::NeedsFreshInputs => unreachable!("no host inputs on this leg"),
        }
        rt.notify_blocking_done(t);
        if let Some(p) = rt.expected_pose(t) {
            pose = p;
        }
        t += TICK_S;
    }
    rt.drain_fired();

    let inputs = AutoTickInputs::default();
    THREAD_ALLOCATIONS.with(|count| count.set(0));
    TRACK_ALLOCATIONS.with(|tracking| tracking.set(true));
    let out = rt.tick(pose, t, inputs);
    TRACK_ALLOCATIONS.with(|tracking| tracking.set(false));
    let allocations = THREAD_ALLOCATIONS.with(Cell::get);

    assert!(matches!(out, AutoTick::Command(_)));
    assert_eq!(
        allocations, 0,
        "a steady driving tick of an aimed leg allocated {allocations} times"
    );
}
