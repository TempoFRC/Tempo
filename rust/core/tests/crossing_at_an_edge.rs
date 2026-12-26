//! A crossing whose terrain lies off the leg's straight line is planned
//! through the point of the terrain's edge nearest that line
//! (`traversal::crossing_vias` at zero depth). The planned center touches the
//! terrain there and no farther, so a robot that tracks the plan, perfectly
//! or a few centimetres off the corner, never has its center
//! strictly inside. Such a leg still ends on arrival, and its crossing counts
//! as driven.

use std::sync::Arc;

use tempo_core::auto_runtime::{
    AutoCrossing, AutoRuntime, AutoRuntimeConfig, AutoSegment, AutoTick, AutoTickInputs,
};
use tempo_core::field::{parse_game_pack, Alliance, GamePack, Point2d, Pose2d};
use tempo_core::follower::{FollowerGains, FollowerKind};
use tempo_core::replanner::ReplanSettings;
use tempo_core::rotation::HeadingSpec;
use tempo_core::spline::SegmentMode;
use tempo_core::trajectory::TrajectoryConstraints;

const TICK_S: f64 = 0.02;
const START: Pose2d = Pose2d {
    x_m: 3.0,
    y_m: 7.301,
    theta_rad: -1.0817,
};
const TARGET: Point2d = Point2d {
    x_m: 0.6469,
    y_m: 4.8664,
};

fn pack() -> Arc<GamePack> {
    let toml = std::fs::read_to_string(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../assets/fields/rebuilt-2026.toml"
    ))
    .expect("read rebuilt-2026.toml");
    Arc::new(parse_game_pack(&toml).expect("pack parses"))
}

fn leg() -> AutoSegment {
    AutoSegment {
        target: TARGET,
        constraints: TrajectoryConstraints {
            max_velocity_mps: 4.8,
            max_acceleration_mps2: 8.0,
            max_centripetal_mps2: 15.0,
            start_velocity_mps: 0.0,
            end_velocity_mps: 0.0,
            max_steer_rate_radps: 0.0,
            mecanum: None,
            drive: None,
        },
        rotation: HeadingSpec::hold(-0.2818),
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
        crossings: vec![AutoCrossing {
            id: "depot".to_string(),
            allowance_m: 0.0,
            cap_mps: f64::INFINITY,
            target: None,
        }],
        gains_override: None,
        replan_override: None,
        aims: Vec::new(),
        hook_paced: false,
        arrive_with: None,
        bias: None,
        rotation_markers: Vec::new(),
    }
}

fn config() -> AutoRuntimeConfig {
    AutoRuntimeConfig {
        origin_alliance: Alliance::Blue,
        robot_radius_m: 0.46,
        obstacle_margin_m: 0.0,
        gains: FollowerGains::defaults(),
        settings: ReplanSettings::default(),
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
    }
}

fn tick(rt: &mut AutoRuntime, pose: Pose2d, t: f64) {
    loop {
        match rt.tick(pose, t, AutoTickInputs::default()) {
            AutoTick::Command(_) => break,
            AutoTick::NeedsFreshInputs => continue,
        }
    }
    rt.notify_blocking_done(t);
}

fn inside_depot(pack: &GamePack, p: Pose2d) -> bool {
    let depot = pack
        .terrain
        .iter()
        .find(|t| t.obstacle.id == "depot")
        .expect("depot in pack");
    tempo_core::geometry::point_in_shape(Point2d::new(p.x_m, p.y_m), &depot.obstacle.shape)
}

/// Drive the leg with a perfect follower, the robot standing on the planned
/// pose each tick, signalling arrival as a host does. Returns the time the
/// route completed, the time the robot first stood inside the arrival
/// tolerance, and whether its center was ever inside the depot.
fn drive() -> (f64, f64, bool) {
    let pack = pack();
    let mut rt = AutoRuntime::new(pack.clone(), config(), START, vec![leg()], Alliance::Blue);
    let mut pose = START;
    let mut t = 0.0;
    let mut arrived_at = f64::NAN;
    let mut entered = false;
    while t <= 10.0 && !rt.is_complete() {
        tick(&mut rt, pose, t);
        let d = ((pose.x_m - TARGET.x_m).powi(2) + (pose.y_m - TARGET.y_m).powi(2)).sqrt();
        let dh = (pose.theta_rad + 0.2818).abs();
        if d <= 0.05 && dh <= 0.05 {
            if arrived_at.is_nan() {
                arrived_at = t;
            }
            rt.notify_segment_arrived_by_tolerance(t);
        }
        entered |= inside_depot(&pack, pose);
        if let Some(p) = rt.expected_pose(t) {
            pose = p;
        }
        t += TICK_S;
    }
    assert!(
        rt.missed_segments().is_empty(),
        "the leg ended as missed: the settle watchdog ended it, owing the crossing"
    );
    (t - TICK_S, arrived_at, entered)
}

#[test]
fn a_crossing_planned_through_the_terrain_edge_ends_on_arrival() {
    let (done, arrived, entered) = drive();
    assert!(
        !entered,
        "the case needs a plan whose center never stands inside the depot"
    );
    // the reference ends a few loops after the robot is inside the
    // tolerance; owing the crossing, the leg waited out the settle
    // watchdog's 1 s without a centimetre of progress (1.10 s late).
    assert!(
        done - arrived <= 0.2,
        "completed at {done:.2} s, inside the arrival tolerance at {arrived:.2} s"
    );
}
