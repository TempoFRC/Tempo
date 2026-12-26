//! A `.cross()` over terrain whose edge carries obstacles. The CRESCENDO stage
//! is a terrain polygon with a hard leg over each of three corners, so a
//! straight leg across it can enter or leave right at a leg. The two points
//! read off that line, each moved to the nearest place the body fits, then land
//! on opposite sides of the leg. A route forced through both overshot each one
//! and came back: 11.03 m and 6.85 s with a 176 deg reversal for the 0.83 m
//! robot below, where the leg's way around the amp leg is 10.19 m and 3.80 s.

#![allow(clippy::disallowed_methods)]

use std::sync::Arc;

use tempo_core::auto_log::{item, LogEvent};
use tempo_core::auto_runtime::{
    AutoCrossing, AutoRuntime, AutoRuntimeConfig, AutoSegment, AutoTick, AutoTickInputs,
};
use tempo_core::field::{
    parse_game_pack, Alliance, GamePack, Point2d, Pose2d, RobotExtension, RobotFootprint, Shape,
};
use tempo_core::follower::{FollowerGains, FollowerKind};
use tempo_core::pathfinding::find_path_with_footprint;
use tempo_core::replanner::{segment_cross_mask, ReplanSettings, Replanner, ReplannerConfig};
use tempo_core::rotation::HeadingSpec;
use tempo_core::spline::SegmentMode;
use tempo_core::trajectory::{Trajectory, TrajectoryConstraints};
use tempo_core::traversal::{crossing_vias, Crossing, CrossingTarget};
use tempo_core::visibility_graph::SweepHeading;

const CRESCENDO: &str = r#"
[meta]
name = "CRESCENDO 2024"
year = 2024
version = 1

[field]
lengthM = 16.541
widthM = 8.211
origin = "alwaysBlue"
symmetry = "mirror"

[[obstacles]]
id = "speaker"
shape = "polygon"
verticesM = [
  [0, 4.491], [0.919, 5.021], [0.919, 6.074], [0, 6.604],
]

[[obstacles]]
id = "stagePodiumLeg"
shape = "cRectangle"
centerM = [3.3782, 4.1058]
lengthM = 0.3048
widthM = 0.3048

[[obstacles]]
id = "stageAmpLeg"
shape = "cRectangle"
centerM = [5.6122, 5.3956]
lengthM = 0.3048
widthM = 0.3048
rotationDeg = -30

[[obstacles]]
id = "stageSourceLeg"
shape = "cRectangle"
centerM = [5.6122, 2.8159]
lengthM = 0.3048
widthM = 0.3048
rotationDeg = 30

[[terrain]]
id = "stage"
shape = "polygon"
verticesM = [
  [3.2258, 3.9534], [5.5564, 2.6077], [5.8204, 2.7601],
  [5.8204, 5.4514], [5.5564, 5.6038], [3.2258, 4.2582],
]
"#;

const START: Point2d = Point2d {
    x_m: 3.315,
    y_m: 5.411,
};
const END: Point2d = Point2d {
    x_m: 13.159,
    y_m: 5.185,
};
/// The editor's default body, 26 in square with 3.25 in bumpers, and sizes
/// either side of it.
const SIDES_M: [f64; 4] = [0.70, 0.8255, 0.90, 1.00];

fn pack() -> Arc<GamePack> {
    Arc::new(parse_game_pack(CRESCENDO).expect("pack parses"))
}

fn constraints() -> TrajectoryConstraints {
    TrajectoryConstraints {
        max_velocity_mps: 4.5,
        max_acceleration_mps2: 3.0,
        max_centripetal_mps2: 8.1,
        start_velocity_mps: 0.0,
        end_velocity_mps: 0.0,
        max_steer_rate_radps: 0.0,
        mecanum: None,
        drive: None,
    }
}

fn square(side_m: f64) -> Vec<Point2d> {
    let half = side_m / 2.0;
    vec![
        Point2d::new(half, half),
        Point2d::new(-half, half),
        Point2d::new(-half, -half),
        Point2d::new(half, -half),
    ]
}

fn config(pack: &Arc<GamePack>, side_m: f64, end: Point2d) -> ReplannerConfig {
    ReplannerConfig {
        pack: pack.clone(),
        alliance: Alliance::Blue,
        robot_radius_m: std::f64::consts::SQRT_2 * side_m / 2.0,
        obstacle_margin_m: 0.10,
        robot_footprint: Some(RobotFootprint {
            vertices: square(side_m),
            extension: RobotExtension::none(),
        }),
        constraints: constraints(),
        gains: FollowerGains::defaults(),
        heading: HeadingSpec::hold(0.0),
        end_position: end,
        settings: ReplanSettings::default(),
        avoid_zone_mask: pack.default_avoid_mask(),
        custom_obstacles: vec![],
        keep_in: vec![],
        cross_order: vec![Crossing {
            terrain_index: pack.terrain_index_by_id("stage").unwrap() as u32,
            allowance_m: 0.0,
            anchor: true,
            target: None,
        }],
        terrain_cross_speed_mps: vec![],
        follower_kind: FollowerKind::Trajectory,
        track_m: 0.0,
        curve_mode: SegmentMode::Smooth,
        via_points: vec![],
        via_speed_caps: vec![],
        leg_curve_modes: Vec::new(),
        boundary_tangents: [None; 2],
        biased_boundaries: [false; 2],
        curve: None,
        follower_latency_s: 0.0,
    }
}

fn positions(trajectory: &Trajectory) -> Vec<Point2d> {
    let duration = trajectory.duration_s();
    (0..=1200)
        .map(|i| trajectory.sample(duration * i as f64 / 1200.0).position)
        .collect()
}

fn length(points: &[Point2d]) -> f64 {
    points
        .windows(2)
        .map(|w| tempo_core::geometry::distance(w[0], w[1]))
        .sum()
}

/// The largest change of travel direction over 20 cm of path, in degrees,
/// read from chords 5 cm long on a line resampled every centimeter.
fn sharpest_turn_deg(points: &[Point2d]) -> f64 {
    const STEP_M: f64 = 0.01;
    let mut line = vec![points[0]];
    let mut carried = 0.0;
    for w in points.windows(2) {
        let d = tempo_core::geometry::distance(w[0], w[1]);
        if d <= 1e-12 {
            continue;
        }
        let mut at = STEP_M - carried;
        while at <= d {
            let t = at / d;
            line.push(Point2d::new(
                w[0].x_m + (w[1].x_m - w[0].x_m) * t,
                w[0].y_m + (w[1].y_m - w[0].y_m) * t,
            ));
            at += STEP_M;
        }
        carried = d - (at - STEP_M);
    }
    let direction = |i: usize| {
        let j = (i + 5).min(line.len() - 1);
        (line[j].y_m - line[i].y_m).atan2(line[j].x_m - line[i].x_m)
    };
    let mut sharpest = 0.0f64;
    for i in 0..line.len().saturating_sub(26) {
        let turn = (direction(i + 20) - direction(i)).rem_euclid(std::f64::consts::TAU);
        sharpest = sharpest.max(turn.min(std::f64::consts::TAU - turn));
    }
    sharpest.to_degrees()
}

fn on_stage(pack: &GamePack, index: usize, points: &[Point2d]) -> bool {
    let shape: &Shape = &pack.terrain[index].obstacle.shape;
    points
        .iter()
        .any(|&p| tempo_core::geometry::point_in_shape(p, shape))
}

/// How far the line `points` runs on terrain copy `index`, and how deep its
/// center goes there, the distance to the polygon's nearest edge, read every
/// centimeter along the line.
fn pass_over(pack: &GamePack, index: usize, points: &[Point2d]) -> (f64, f64) {
    const STEP_M: f64 = 0.01;
    let shape = &pack.terrain[index].obstacle.shape;
    let Shape::Polygon { vertices } = shape else {
        panic!("the stage is a polygon");
    };
    let (mut on_m, mut deepest) = (0.0f64, 0.0f64);
    for w in points.windows(2) {
        let d = tempo_core::geometry::distance(w[0], w[1]);
        let steps = (d / STEP_M).ceil().max(1.0) as usize;
        for i in 0..steps {
            let t = (i as f64 + 0.5) / steps as f64;
            let p = Point2d::new(
                w[0].x_m + (w[1].x_m - w[0].x_m) * t,
                w[0].y_m + (w[1].y_m - w[0].y_m) * t,
            );
            if tempo_core::geometry::point_in_shape(p, shape) {
                on_m += d / steps as f64;
                let depth = (0..vertices.len())
                    .map(|k| {
                        tempo_core::geometry::distance_point_to_segment(
                            p,
                            vertices[k],
                            vertices[(k + 1) % vertices.len()],
                        )
                    })
                    .fold(f64::INFINITY, f64::min);
                deepest = deepest.max(depth);
            }
        }
    }
    (on_m, deepest)
}

/// A leg over both stages drives a real pass over each: the leg runs
/// 1.46 to 1.73 m on a stage and 0.62 to 0.71 m deep for these bodies.
fn assert_passes_over_both(pack: &GamePack, points: &[Point2d], what: &str) {
    for index in pack.terrain_indices_by_id("stage") {
        let (on_m, deepest) = pass_over(pack, index, points);
        assert!(
            on_m >= 1.3 && deepest >= 0.55,
            "{what}: {on_m:.2} m on stage copy {index}, {deepest:.2} m deep"
        );
    }
}

fn free_route_length(config: &ReplannerConfig, from: Point2d, to: Point2d) -> f64 {
    let sweep = SweepHeading::for_leg(config.follower_kind, &config.heading);
    find_path_with_footprint(
        &config.pack,
        from,
        to,
        config.alliance,
        config.robot_radius_m,
        config.avoid_zone_mask,
        segment_cross_mask(&config.pack, &config.cross_order),
        &[],
        &[],
        config.robot_footprint.as_ref(),
        &sweep,
    )
    .expect("a route exists")
    .total_distance_m
}

/// Clearance between the held-heading square at `p` and a convex obstacle
/// outline, negative when they overlap, from the separating-axis test.
fn clearance(p: Point2d, side_m: f64, outline: &[Point2d]) -> f64 {
    let half = side_m / 2.0;
    let body = [
        Point2d::new(p.x_m + half, p.y_m + half),
        Point2d::new(p.x_m - half, p.y_m + half),
        Point2d::new(p.x_m - half, p.y_m - half),
        Point2d::new(p.x_m + half, p.y_m - half),
    ];
    let mut separation = f64::NEG_INFINITY;
    for shape in [&body[..], outline] {
        for i in 0..shape.len() {
            let (a, b) = (shape[i], shape[(i + 1) % shape.len()]);
            let (ex, ey) = (b.x_m - a.x_m, b.y_m - a.y_m);
            let norm = ex.hypot(ey);
            let (nx, ny) = (ey / norm, -ex / norm);
            let project = |v: &Point2d| v.x_m * nx + v.y_m * ny;
            let (mut lo_a, mut hi_a) = (f64::INFINITY, f64::NEG_INFINITY);
            for v in &body {
                lo_a = lo_a.min(project(v));
                hi_a = hi_a.max(project(v));
            }
            let (mut lo_b, mut hi_b) = (f64::INFINITY, f64::NEG_INFINITY);
            for v in outline {
                lo_b = lo_b.min(project(v));
                hi_b = hi_b.max(project(v));
            }
            separation = separation.max(lo_b - hi_a).max(lo_a - hi_b);
        }
    }
    separation
}

fn leg_outlines(pack: &GamePack) -> Vec<Vec<Point2d>> {
    pack.obstacles
        .iter()
        .filter(|o| o.id.starts_with("stage"))
        .map(|o| match &o.shape {
            Shape::Polygon { vertices } => vertices.clone(),
            Shape::Rectangle { min, max } => vec![
                *min,
                Point2d::new(max.x_m, min.y_m),
                *max,
                Point2d::new(min.x_m, max.y_m),
            ],
            Shape::Circle { .. } => panic!("the stage's legs are rectangles"),
        })
        .collect()
}

#[test]
fn a_leg_across_the_stage_passes_its_amp_leg_without_doubling_back() {
    let pack = pack();
    let legs = leg_outlines(&pack);
    assert_eq!(legs.len(), 6, "three legs on each side");
    for side in SIDES_M {
        let config = config(&pack, side, END);
        let trajectory = Replanner::plan_route(&config, START).expect("the leg plans");
        let points = positions(&trajectory);
        let turn = sharpest_turn_deg(&points);
        assert!(turn < 30.0, "{side} m: a {turn:.1} deg turn over 20 cm");
        let driven = length(&points);
        let shortest = free_route_length(&config, START, END);
        assert!(
            driven <= shortest * 1.02,
            "{side} m: drives {driven:.3} m of a {shortest:.3} m route"
        );
        assert!(
            trajectory.duration_s() < 4.0,
            "{side} m: takes {:.2} s",
            trajectory.duration_s()
        );
        assert_passes_over_both(&pack, &points, &format!("{side} m"));
        let gap = points
            .iter()
            .flat_map(|&p| legs.iter().map(move |leg| clearance(p, side, leg)))
            .fold(f64::INFINITY, f64::min);
        assert!(gap > 0.0, "{side} m: body within {gap:.3} m of a leg");
    }
}

#[test]
fn the_same_leg_mirrored_plans_the_same_way_on_the_red_stage() {
    let pack = pack();
    let length_m = 16.541;
    let mirror = |p: Point2d| Point2d::new(length_m - p.x_m, p.y_m);
    for side in SIDES_M {
        let forward = Replanner::plan_route(&config(&pack, side, END), START).unwrap();
        let mirrored_config = config(&pack, side, mirror(END));
        let mirrored = Replanner::plan_route(&mirrored_config, mirror(START)).unwrap();
        let points = positions(&mirrored);
        assert!(sharpest_turn_deg(&points) < 30.0, "{side} m");
        assert_passes_over_both(&pack, &points, &format!("mirrored, {side} m"));
        assert!(
            (length(&points) - length(&positions(&forward))).abs() < 0.02,
            "{side} m: {:.3} m against {:.3} m",
            length(&points),
            length(&positions(&forward))
        );
    }
}

#[test]
fn a_leg_around_the_stage_keeps_a_point_clear_of_the_legs() {
    // both ends north of the blue stage: the shortest route never touches
    // it, so the one point the leg threads is the whole crossing.
    let pack = pack();
    let (start, end) = (Point2d::new(8.39, 6.134), Point2d::new(3.968, 6.071));
    let blue = pack.terrain_indices_by_id("stage")[0];
    for side in SIDES_M {
        let config = config(&pack, side, end);
        let trajectory = Replanner::plan_route(&config, start).expect("the leg plans");
        let points = positions(&trajectory);
        let turn = sharpest_turn_deg(&points);
        assert!(turn < 120.0, "{side} m: a {turn:.1} deg turn over 20 cm");
        let (on_m, deepest) = pass_over(&pack, blue, &points);
        assert!(
            on_m >= 1.0 && deepest >= 0.45,
            "{side} m: {on_m:.2} m on the stage, {deepest:.2} m deep"
        );
    }
}

#[test]
fn a_clear_crossing_keeps_the_points_of_its_straight_line() {
    // through the stage's open middle, far from every leg
    let pack = pack();
    let (start, end) = (Point2d::new(4.4, 6.6), Point2d::new(4.9, 1.5));
    let config = config(&pack, 0.70, end);
    let copy = pack.terrain_indices_by_id("stage")[0];
    let mask = segment_cross_mask(&pack, &config.cross_order);
    let expected = crossing_vias(start, end, &pack.terrain[copy].obstacle.shape, 0.0);
    assert_eq!(expected.len(), 2);
    let anchors =
        Replanner::crossing_anchors_for_leg(&config, mask, start, end, &config.cross_order)
            .expect("the crossing happens");
    assert_eq!(anchors, expected);
}

#[test]
fn a_route_that_goes_on_to_a_via_keeps_a_point_on_the_terrain() {
    // the shortest route to the end runs over the stage, but the leg goes
    // through a via north of it first, so only a point holds the crossing.
    let pack = pack();
    let mut through_via = config(&pack, 0.8255, END);
    through_via.via_points = vec![Point2d::new(8.0, 7.2)];
    let mask = segment_cross_mask(&pack, &through_via.cross_order);
    let anchors = Replanner::crossing_anchors_for_leg(
        &through_via,
        mask,
        START,
        END,
        &through_via.cross_order,
    )
    .expect("the crossing happens");
    let blue = &pack.terrain[pack.terrain_indices_by_id("stage")[0]]
        .obstacle
        .shape;
    assert_eq!(anchors.len(), 1, "{anchors:?}");
    assert!(tempo_core::geometry::point_in_shape(anchors[0], blue));
    let trajectory = Replanner::plan_route(&through_via, START).expect("the leg plans");
    let (on_m, deepest) = pass_over(
        &pack,
        pack.terrain_indices_by_id("stage")[0],
        &positions(&trajectory),
    );
    assert!(
        on_m >= 1.2 && deepest >= 0.5,
        "{on_m:.2} m on the stage, {deepest:.2} m deep"
    );

    let direct = config(&pack, 0.8255, END);
    let none = Replanner::crossing_anchors_for_leg(&direct, mask, START, END, &direct.cross_order)
        .expect("the crossing happens");
    assert!(none.is_empty(), "{none:?}");
}

#[test]
fn a_robot_too_big_for_the_stage_drives_on_without_the_crossing() {
    let pack = pack();
    let config = config(&pack, 2.4, Point2d::new(13.159, 6.8));
    let start = Point2d::new(3.0, 6.8);
    let mask = segment_cross_mask(&pack, &config.cross_order);
    assert!(
        Replanner::crossing_anchors_for_leg(
            &config,
            mask,
            start,
            config.end_position,
            &config.cross_order
        )
        .is_none(),
        "no point of the stage holds a 2.4 m body"
    );
    assert!(
        Replanner::plan_route_head_cached(&config, start, None).is_none(),
        "a head plan cannot leave the crossing out unmarked"
    );
    let trajectory = Replanner::plan_route(&config, start).expect("the leg still plans");
    assert!(trajectory.left_out_crossings());
    let points = positions(&trajectory);
    assert!(sharpest_turn_deg(&points) < 30.0);
    for &index in &pack.terrain_indices_by_id("stage") {
        assert!(!on_stage(&pack, index, &points));
    }
}

#[test]
fn a_plain_crossing_before_a_targeted_one_keeps_its_leg() {
    // the wall spans the field, so the only way to the end is the target's
    // own line through it, which a route from the first terrain cannot see
    let pack = Arc::new(
        parse_game_pack(
            r#"
[meta]
name = "Wall"
year = 2026
version = 1
[field]
lengthM = 10.0
widthM = 8.0
origin = "alwaysBlue"
symmetry = "none"
[[terrain]]
id = "stage"
shape = "rectangle"
minM = [2.0, 2.0]
maxM = [3.0, 4.0]
[[terrain]]
id = "wall"
shape = "rectangle"
minM = [6.0, 0.0]
maxM = [7.0, 8.0]
"#,
        )
        .unwrap(),
    );
    let (start, end) = (Point2d::new(1.0, 3.0), Point2d::new(9.0, 3.0));
    let mut leg = config(&pack, 0.70, end);
    leg.cross_order = vec![
        Crossing {
            terrain_index: pack.terrain_index_by_id("stage").unwrap() as u32,
            allowance_m: 0.0,
            anchor: true,
            target: None,
        },
        Crossing {
            terrain_index: pack.terrain_index_by_id("wall").unwrap() as u32,
            allowance_m: 0.0,
            anchor: true,
            target: Some(CrossingTarget::new(Point2d::new(6.5, 3.0), None)),
        },
    ];
    let trajectory = Replanner::plan_route(&leg, start).expect("the leg keeps its route");
    let reached = trajectory.sample(trajectory.duration_s()).position;
    assert!(tempo_core::geometry::distance(reached, end) < 0.05);
}

#[test]
fn a_leg_planned_for_its_reach_chooses_the_same_points_from_its_outline() {
    let pack = pack();
    for side in SIDES_M {
        let mut outlined = config(&pack, side, END);
        outlined.heading = HeadingSpec::face_travel(0.0);
        outlined.heading.max_angular_acceleration_rad_s2 = 20.0;
        let mut disk = outlined.clone();
        disk.robot_footprint = None;
        let mask = segment_cross_mask(&pack, &outlined.cross_order);
        for (from, to) in [
            (START, END),
            (Point2d::new(8.39, 6.134), Point2d::new(3.968, 6.071)),
            (Point2d::new(8.271, 1.005), Point2d::new(11.339, 6.176)),
        ] {
            let order = outlined.cross_order.clone();
            assert_eq!(
                Replanner::crossing_anchors_for_leg(&outlined, mask, from, to, &order),
                Replanner::crossing_anchors_for_leg(&disk, mask, from, to, &order),
                "{side} m from {from:?} to {to:?}"
            );
        }
    }
}

fn runtime_config(side_m: f64) -> AutoRuntimeConfig {
    AutoRuntimeConfig {
        origin_alliance: Alliance::Blue,
        robot_radius_m: std::f64::consts::SQRT_2 * side_m / 2.0,
        obstacle_margin_m: 0.10,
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
        footprint_vertices: square(side_m),
        footprint_plain_circle: false,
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

fn runtime_leg() -> AutoSegment {
    AutoSegment {
        target: END,
        constraints: constraints(),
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
        crossings: vec![AutoCrossing {
            id: "stage".to_string(),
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

#[test]
fn the_runtime_drives_the_leg_and_counts_the_crossing() {
    const TICK_S: f64 = 0.02;
    let pack = pack();
    let start = Pose2d {
        x_m: START.x_m,
        y_m: START.y_m,
        theta_rad: 0.0,
    };
    let mut runtime = AutoRuntime::new(
        pack.clone(),
        runtime_config(0.8255),
        start,
        vec![runtime_leg()],
        Alliance::Blue,
    );
    let mut pose = start;
    let mut t = 0.0;
    let mut driven = vec![START];
    while t <= 8.0 && !runtime.is_complete() {
        loop {
            match runtime.tick(pose, t, AutoTickInputs::default()) {
                AutoTick::Command(_) => break,
                AutoTick::NeedsFreshInputs => continue,
            }
        }
        runtime.notify_blocking_done(t);
        let at_end = ((pose.x_m - END.x_m).powi(2) + (pose.y_m - END.y_m).powi(2)).sqrt() <= 0.05;
        if at_end {
            runtime.notify_segment_arrived_by_tolerance(t);
        }
        if let Some(next) = runtime.expected_pose(t + TICK_S) {
            pose = next;
            driven.push(Point2d::new(next.x_m, next.y_m));
        }
        t += TICK_S;
    }
    assert!(runtime.is_complete(), "the leg ended by {t:.2} s");
    assert!(t < 4.6, "the leg took {t:.2} s");
    assert_passes_over_both(&pack, &driven, "driven");
    assert!(sharpest_turn_deg(&driven) < 30.0);
}

#[test]
fn a_robot_that_cannot_cross_is_told_which_leg_and_terrain() {
    let pack = pack();
    let start = Pose2d {
        x_m: 3.0,
        y_m: 6.8,
        theta_rad: 0.0,
    };
    let mut leg = runtime_leg();
    leg.target = Point2d::new(13.159, 6.8);
    let mut runtime = AutoRuntime::new(pack, runtime_config(2.4), start, vec![leg], Alliance::Blue);
    runtime.set_log_mask((1 << item::COUNT) - 1);
    let mut said = Vec::new();
    for tick in 0..5 {
        loop {
            match runtime.tick(start, tick as f64 * 0.02, AutoTickInputs::default()) {
                AutoTick::Command(_) => break,
                AutoTick::NeedsFreshInputs => continue,
            }
        }
        let log = runtime.log_events();
        while let Some(event) = log.pop() {
            if let LogEvent::Warning { text, .. } = event {
                said.push(text);
            }
        }
    }
    assert!(
        said.iter()
            .any(|line| line.contains("leg 1 (target 13.16, 6.80)")
                && line.contains("crossing 'stage' cannot be reached")
                && line.contains("without crossing it")),
        "{said:#?}"
    );
}
