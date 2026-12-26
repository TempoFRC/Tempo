//! A position along a drive is the fraction of distance along the planned
//! path: 0 leaving the previous waypoint, 1 arriving. On a straight leg that
//! accelerates from rest and brakes to a stop, a rotation keyframe's
//! deadline, an aim's activation and a progress trigger set at the same
//! fraction must all land on the point that fraction of the leg's length
//! names, within 1 cm. A fraction of the planned duration would put 0.25
//! and 0.75 well inside the slow ends. The leg and its points are the
//! `leg` of `tests/fixtures/api/fractionBasis.json`, which the bindings and
//! the editor read as well.

#![allow(clippy::disallowed_methods)]

use std::sync::Arc;

use serde_json::Value;
use tempo_core::auto_runtime::{
    AimKind, AutoAim, AutoFiredKind, AutoRuntime, AutoRuntimeConfig, AutoSegment, AutoTick,
    AutoTickInputs, AutoTrigger, TriggerMode,
};
use tempo_core::field::{parse_game_pack, Alliance, GamePack, Point2d, Pose2d};
use tempo_core::follower::{FollowerGains, FollowerKind};
use tempo_core::replanner::ReplanSettings;
use tempo_core::rotation::{HeadingSpec, RotationKeyframe};
use tempo_core::spline::SegmentMode;
use tempo_core::trajectory::TrajectoryConstraints;

/// Fine enough that the robot covers well under a centimeter per tick.
const TICK_S: f64 = 0.002;
const TURNED_RAD: f64 = 1.0;
const FIXTURE: &str = concat!(
    env!("CARGO_MANIFEST_DIR"),
    "/../../tests/fixtures/api/fractionBasis.json"
);

struct Leg {
    start: Point2d,
    end: Point2d,
    cases: Vec<(f64, Point2d)>,
    tolerance_m: f64,
}

fn point(value: &Value) -> Point2d {
    Point2d::new(value[0].as_f64().unwrap(), value[1].as_f64().unwrap())
}

fn leg() -> Leg {
    let fixture: Value = serde_json::from_str(&std::fs::read_to_string(FIXTURE).unwrap()).unwrap();
    let leg = &fixture["leg"];
    Leg {
        start: point(&leg["start"]),
        end: point(&leg["end"]),
        cases: leg["cases"]
            .as_array()
            .unwrap()
            .iter()
            .map(|case| (case["fraction"].as_f64().unwrap(), point(&case["point"])))
            .collect(),
        tolerance_m: fixture["toleranceM"].as_f64().unwrap(),
    }
}

fn pack() -> Arc<GamePack> {
    let fixture: Value = serde_json::from_str(&std::fs::read_to_string(FIXTURE).unwrap()).unwrap();
    Arc::new(parse_game_pack(fixture["leg"]["packToml"].as_str().unwrap()).expect("pack parses"))
}

fn segment(leg: &Leg) -> AutoSegment {
    AutoSegment {
        target: leg.end,
        // a 5 m leg that cannot reach this speed: it accelerates over its
        // first half and brakes over its second.
        constraints: TrajectoryConstraints {
            max_velocity_mps: 4.0,
            max_acceleration_mps2: 2.0,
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

fn runtime(leg: &Leg, segment: AutoSegment) -> AutoRuntime {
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
    let start = Pose2d::new(leg.start.x_m, leg.start.y_m, 0.0);
    AutoRuntime::new(pack(), config, start, vec![segment], Alliance::Blue)
}

/// Where the robot stood when each moment first came: the baked heading
/// reaching the keyframe's angle, a trigger firing, and the commanded turn
/// leaving zero once an aim arms. The robot rides its own reference.
struct Moments {
    keyframe: Option<Point2d>,
    trigger: Option<Point2d>,
    aim: Option<Point2d>,
    off_line_m: f64,
}

fn drive(leg: &Leg, segment: AutoSegment) -> Moments {
    let mut runtime = runtime(leg, segment);
    let mut pose = Pose2d::new(leg.start.x_m, leg.start.y_m, 0.0);
    let mut moments = Moments {
        keyframe: None,
        trigger: None,
        aim: None,
        off_line_m: 0.0,
    };
    let mut t = 0.0;
    while t <= 20.0 && !runtime.is_complete() {
        let command = loop {
            match runtime.tick(pose, t, AutoTickInputs::default()) {
                AutoTick::NeedsFreshInputs => continue,
                AutoTick::Command(command) => break command,
            }
        };
        runtime.notify_blocking_done(t);
        let at = Point2d::new(pose.x_m, pose.y_m);
        if runtime
            .drain_fired()
            .iter()
            .any(|fired| fired.kind == AutoFiredKind::Trigger)
        {
            moments.trigger.get_or_insert(at);
        }
        if command.omega_rad_ps.abs() > 1e-6 {
            moments.aim.get_or_insert(at);
        }
        if let Some(expected) = runtime.expected_pose(t) {
            pose = expected;
            if (pose.theta_rad - TURNED_RAD).abs() < 1e-9 {
                moments
                    .keyframe
                    .get_or_insert(Point2d::new(pose.x_m, pose.y_m));
            }
            moments.off_line_m = moments.off_line_m.max(off_line(leg, pose));
        }
        t += TICK_S;
    }
    assert!(runtime.is_complete(), "the leg must finish");
    moments
}

/// How far `pose` stands from the straight line through the leg.
fn off_line(leg: &Leg, pose: Pose2d) -> f64 {
    let (dx, dy) = (leg.end.x_m - leg.start.x_m, leg.end.y_m - leg.start.y_m);
    ((pose.x_m - leg.start.x_m) * dy - (pose.y_m - leg.start.y_m) * dx).abs() / dx.hypot(dy)
}

fn trigger(fraction: f64) -> AutoTrigger {
    AutoTrigger {
        label: "progress".to_string(),
        value: fraction,
        mode: TriggerMode::SpatialProgress,
        declaration_id: 1,
        end_fraction: None,
        condition: None,
    }
}

fn assert_near(what: &str, fraction: f64, actual: Option<Point2d>, expected: Point2d, tol: f64) {
    let actual = actual.unwrap_or_else(|| panic!("{what} at {fraction} never came"));
    let off = (actual.x_m - expected.x_m).hypot(actual.y_m - expected.y_m);
    assert!(
        off <= tol,
        "{what} at {fraction} came at ({:.4}, {:.4}), {off:.4} m from ({}, {})",
        actual.x_m,
        actual.y_m,
        expected.x_m,
        expected.y_m
    );
}

#[test]
fn keyframes_aims_and_triggers_share_the_distance_basis() {
    let leg = leg();
    for &(fraction, expected) in &leg.cases {
        let mut turned = segment(&leg);
        turned.rotation.keyframes = vec![RotationKeyframe {
            at_fraction: fraction,
            angle_rad: TURNED_RAD,
            max_turn_rate_rad_s: None,
            max_turn_acceleration_rad_s2: None,
        }];
        turned.triggers = vec![trigger(fraction)];
        let baked = drive(&leg, turned);
        assert!(
            baked.off_line_m < 1e-6,
            "the leg must drive straight to its target; it strayed {} m",
            baked.off_line_m
        );
        assert_near(
            "the keyframe deadline",
            fraction,
            baked.keyframe,
            expected,
            leg.tolerance_m,
        );
        assert_near(
            "the progress trigger",
            fraction,
            baked.trigger,
            expected,
            leg.tolerance_m,
        );

        let mut aimed = segment(&leg);
        aimed.aims = vec![AutoAim {
            kind: AimKind::Heading,
            angle_rad: TURNED_RAD,
            point: Point2d::new(0.0, 0.0),
            at_fraction: Some(fraction),
            until_fraction: None,
            condition: None,
            turn_rate_rad_s: None,
        }];
        let reactive = drive(&leg, aimed);
        assert_near(
            "the aim activation",
            fraction,
            reactive.aim,
            expected,
            leg.tolerance_m,
        );
    }
}

/// `progress(1.0)` fires when the robot stops inside the leg's arrival
/// tolerance short of the target: the arrival reaches the end of the path.
#[test]
fn a_progress_trigger_at_one_fires_on_an_arrival_within_tolerance() {
    let leg = leg();
    let mut segment = segment(&leg);
    segment.triggers = vec![trigger(1.0)];
    let mut runtime = runtime(&leg, segment);
    let short_m = 0.03;
    let mut pose = Pose2d::new(leg.start.x_m, leg.start.y_m, 0.0);
    let mut fired = false;
    let mut t = 0.0;
    while t <= 20.0 && !runtime.is_complete() {
        while let AutoTick::NeedsFreshInputs = runtime.tick(pose, t, AutoTickInputs::default()) {}
        runtime.notify_blocking_done(t);
        fired |= runtime
            .drain_fired()
            .iter()
            .any(|fired| fired.kind == AutoFiredKind::Trigger);
        if let Some(expected) = runtime.expected_pose(t) {
            // the robot trails its reference and stops 3 cm short of the
            // target, inside the 5 cm arrival tolerance.
            pose = Pose2d::new(
                (expected.x_m - short_m).max(leg.start.x_m),
                expected.y_m,
                expected.theta_rad,
            );
        }
        t += TICK_S;
    }
    assert!(
        runtime.is_complete(),
        "the leg must arrive within tolerance"
    );
    assert!(
        fired,
        "progress(1.0) must fire on an arrival within tolerance"
    );
}
