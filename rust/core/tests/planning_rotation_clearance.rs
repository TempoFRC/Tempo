//! final trajectories and live aiming must preserve the graph's clearance.

#![allow(clippy::disallowed_methods)]

use std::f64::consts::{FRAC_PI_2, TAU};
use std::sync::Arc;

use tempo_core::auto_runtime::{
    AimKind, AutoAim, AutoJunction, AutoRuntime, AutoRuntimeConfig, AutoSegment, AutoTick,
    AutoTickInputs, TriggerCondition,
};
use tempo_core::field::{
    parse_game_pack, Alliance, GamePack, Point2d, Pose2d, RobotExtension, RobotFootprint,
};
use tempo_core::follower::{FollowerGains, FollowerKind};
use tempo_core::replanner::{ReplanSettings, Replanner, ReplannerConfig};
use tempo_core::rotation::{HeadingSpec, RotationKeyframe};
use tempo_core::spline::SegmentMode;
use tempo_core::trajectory::TrajectoryConstraints;

fn pack(min: Point2d, max: Point2d) -> Arc<GamePack> {
    Arc::new(
        parse_game_pack(&format!(
            r#"
[meta]
name="clearance"
year=2026
version=1
[field]
lengthM=20.0
widthM=20.0
origin="alwaysBlue"
symmetry="none"
[[obstacles]]
id="face"
shape="rectangle"
minM=[{},{}]
maxM=[{},{}]
[[regions]]
id="arm"
shape="rectangle"
minM=[3.1,0.0]
maxM=[20.0,20.0]
"#,
            min.x_m, min.y_m, max.x_m, max.y_m
        ))
        .unwrap(),
    )
}

fn rectangle(half_length: f64, half_width: f64) -> RobotFootprint {
    RobotFootprint::new(
        vec![
            Point2d::new(-half_length, -half_width),
            Point2d::new(half_length, -half_width),
            Point2d::new(half_length, half_width),
            Point2d::new(-half_length, half_width),
        ],
        RobotExtension::none(),
    )
    .unwrap()
}

fn circle(radius: f64) -> RobotFootprint {
    RobotFootprint::new(
        (0..32)
            .map(|i| {
                let a = TAU * i as f64 / 32.0;
                Point2d::new(radius * a.cos(), radius * a.sin())
            })
            .collect(),
        RobotExtension::none(),
    )
    .unwrap()
}

fn constraints() -> TrajectoryConstraints {
    TrajectoryConstraints {
        max_velocity_mps: 3.0,
        max_acceleration_mps2: 3.0,
        max_centripetal_mps2: 3.0,
        start_velocity_mps: 0.0,
        end_velocity_mps: 0.0,
        max_steer_rate_radps: 0.0,
        mecanum: None,
        drive: None,
    }
}

fn config(pack: Arc<GamePack>, end: Point2d) -> ReplannerConfig {
    ReplannerConfig {
        pack,
        alliance: Alliance::Blue,
        robot_radius_m: 0.45,
        obstacle_margin_m: 0.0,
        robot_footprint: None,
        constraints: constraints(),
        gains: FollowerGains::defaults(),
        heading: HeadingSpec::hold(0.0),
        end_position: end,
        settings: ReplanSettings {
            enabled: false,
            ..ReplanSettings::default()
        },
        avoid_zone_mask: 0,
        custom_obstacles: Vec::new(),
        keep_in: Vec::new(),
        cross_order: Vec::new(),
        terrain_cross_speed_mps: Vec::new(),
        follower_kind: FollowerKind::Trajectory,
        track_m: 0.6,
        curve_mode: SegmentMode::Smooth,
        via_points: Vec::new(),
        via_speed_caps: Vec::new(),
        leg_curve_modes: Vec::new(),
        boundary_tangents: [None; 2],
        biased_boundaries: [false; 2],
        curve: None,
        follower_latency_s: 0.0,
    }
}

fn box_distance(p: Point2d, min: Point2d, max: Point2d) -> f64 {
    let dx = (min.x_m - p.x_m).max(p.x_m - max.x_m).max(0.0);
    let dy = (min.y_m - p.y_m).max(p.y_m - max.y_m).max(0.0);
    dx.hypot(dy)
}

#[test]
fn asymmetric_bumper_sides_change_the_route_and_clear_the_obstacle() {
    let min = Point2d::new(5.6, 4.0);
    let max = Point2d::new(6.6, 6.0);
    for (side, heading) in [
        (0, 0.0),
        (1, std::f64::consts::PI),
        (2, -FRAC_PI_2),
        (3, FRAC_PI_2),
    ] {
        for thickness in [0.0, 0.4] {
            let mut extents = [0.3; 4];
            extents[side] += thickness;
            let [front, back, left, right] = extents;
            let footprint = RobotFootprint::new(
                vec![
                    Point2d::new(front, left),
                    Point2d::new(-back, left),
                    Point2d::new(-back, -right),
                    Point2d::new(front, -right),
                ],
                RobotExtension::none(),
            )
            .unwrap();
            let mut cfg = config(pack(min, max), Point2d::new(5.0, 8.0));
            cfg.robot_radius_m = footprint.circumradius_m();
            cfg.robot_footprint = Some(footprint.clone());
            cfg.heading = HeadingSpec::hold(heading);
            let route = Replanner::plan_route(&cfg, Point2d::new(5.0, 2.0)).unwrap();
            assert!(route.duration_s() > 1.0);
            let mut detour: f64 = 0.0;
            for i in 0..=2000 {
                let sample = route.sample(route.duration_s() * i as f64 / 2000.0);
                let pose = Pose2d::new(
                    sample.position.x_m,
                    sample.position.y_m,
                    sample.target_heading_rad,
                );
                assert!(!overlaps_box(&footprint, pose, min, max), "{pose:?}");
                assert!((pose.theta_rad - heading).abs() < 1e-8);
                detour = detour.max((pose.x_m - 5.0).abs());
            }
            assert!(if thickness == 0.0 {
                detour < 1e-7
            } else {
                detour > 0.09
            });
            let end = route.sample(route.duration_s()).position;
            assert!((end.x_m - 5.0).abs() < 1e-5);
            assert!((end.y_m - 8.0).abs() < 1e-5);
        }
    }
}

#[test]
fn radius_only_spline_repair_checks_between_sparse_sample_locations() {
    let (min, max) = (Point2d::new(5.9345, 4.4455), Point2d::new(5.9545, 4.4655));
    let mut cfg = config(pack(min, max), Point2d::new(9.0, 13.0));
    cfg.robot_radius_m = 0.2;
    cfg.via_points.push(Point2d::new(9.0, 5.0));
    let route =
        Replanner::plan_route(&cfg, Point2d::new(1.0, 5.0)).expect("clear graph chords exist");
    assert!(route.duration_s() > 1.0);
    assert!(route.sample(route.duration_s()).position.y_m > 12.9);
    let clearance = (0..=20000)
        .map(|i| {
            box_distance(
                route
                    .sample(route.duration_s() * i as f64 / 20000.0)
                    .position,
                min,
                max,
            )
        })
        .fold(f64::INFINITY, f64::min);
    assert!(
        clearance >= cfg.robot_radius_m - 1e-6,
        "clearance={clearance}"
    );
}

#[test]
fn radius_only_smoothing_keeps_the_final_curve_outside_the_obstacle() {
    let (min, max) = (Point2d::new(5.5, 6.0), Point2d::new(7.0, 7.0));
    for explicit in [false, true] {
        let mut cfg = config(pack(min, max), Point2d::new(5.0, 9.0));
        cfg.constraints.max_velocity_mps = 4.0;
        cfg.via_points.push(Point2d::new(5.0, 5.0));
        cfg.robot_footprint = explicit.then(|| circle(0.45));
        let route = Replanner::plan_route(&cfg, Point2d::new(1.0, 5.0)).expect("clear graph route");
        assert!(route.duration_s() > 1.0);
        let clearance = (0..=10000)
            .map(|i| {
                box_distance(
                    route
                        .sample(route.duration_s() * i as f64 / 10000.0)
                        .position,
                    min,
                    max,
                )
            })
            .fold(f64::INFINITY, f64::min);
        assert!(
            clearance >= 0.45 - 1e-6,
            "explicit={explicit}: clearance={clearance}"
        );
    }
}

#[test]
fn rotating_footprints_at_exact_circumradius_plan_a_clear_nonempty_detour() {
    let (min, max) = (Point2d::new(4.0, 5.25), Point2d::new(8.0, 6.25));
    for fp in [rectangle(0.45, 0.1), rectangle(0.3, 0.3), circle(0.4)] {
        let mut cfg = config(pack(min, max), Point2d::new(10.0, 5.0));
        cfg.robot_radius_m = fp.circumradius_m();
        cfg.robot_footprint = Some(fp.clone());
        cfg.heading.keyframes.push(RotationKeyframe {
            at_fraction: 0.2,
            angle_rad: FRAC_PI_2,
            max_turn_rate_rad_s: None,
            max_turn_acceleration_rad_s2: None,
        });
        let route = Replanner::plan_route(&cfg, Point2d::new(2.0, 5.0)).expect(
            "a rotating footprint must find the available detour at its exact circumradius",
        );
        assert!(route.duration_s() > 1.0);
        assert!(route.sample(route.duration_s()).position.x_m > 9.9);
        for i in 0..=1000 {
            let sample = route.sample(route.duration_s() * i as f64 / 1000.0);
            assert!(
                !overlaps_box(
                    &fp,
                    Pose2d::new(
                        sample.position.x_m,
                        sample.position.y_m,
                        sample.target_heading_rad
                    ),
                    min,
                    max
                ),
                "sample {i}: {sample:?}"
            );
        }
        let mut segment = leg(cfg.end_position);
        segment.rotation = cfg.heading;
        drive_clear(&fp, vec![segment], AimKind::Heading);
    }
}

#[test]
fn exhausted_spline_repair_keeps_a_clear_route_instead_of_a_colliding_curve() {
    let (min, max) = (Point2d::new(5.45, 5.01), Point2d::new(7.0, 7.0));
    for explicit in [false, true] {
        let mut cfg = config(pack(min, max), Point2d::new(5.0, 9.0));
        cfg.via_points.push(Point2d::new(5.0, 5.0));
        cfg.robot_footprint = explicit.then(|| circle(0.45));
        let route = Replanner::plan_route(&cfg, Point2d::new(1.0, 5.0))
            .expect("the checked polyline is an available safe route");
        assert!(route.duration_s() > 1.0);
        assert!(route.sample(route.duration_s()).position.y_m > 8.9);
        let clearance = (0..=10000)
            .map(|i| {
                box_distance(
                    route
                        .sample(route.duration_s() * i as f64 / 10000.0)
                        .position,
                    min,
                    max,
                )
            })
            .fold(f64::INFINITY, f64::min);
        assert!(
            clearance >= 0.45 - 1e-6,
            "explicit={explicit}: clearance={clearance}"
        );
    }
}

// independent separating-axis check of the actual physical outline, not the
// planner's envelope. A microscopic tangency allowance absorbs floating-point noise.
fn overlaps_box(fp: &RobotFootprint, pose: Pose2d, min: Point2d, max: Point2d) -> bool {
    let (s, c) = pose.theta_rad.sin_cos();
    let body: Vec<_> = fp
        .effective_vertices()
        .iter()
        .map(|p| {
            Point2d::new(
                pose.x_m + c * p.x_m - s * p.y_m,
                pose.y_m + s * p.x_m + c * p.y_m,
            )
        })
        .collect();
    let obstacle = [
        min,
        Point2d::new(max.x_m, min.y_m),
        max,
        Point2d::new(min.x_m, max.y_m),
    ];
    let mut axes = vec![(1.0, 0.0), (0.0, 1.0)];
    for i in 0..body.len() {
        let a = body[i];
        let b = body[(i + 1) % body.len()];
        axes.push((b.y_m - a.y_m, a.x_m - b.x_m));
    }
    axes.into_iter().all(|(x, y)| {
        let project = |points: &[Point2d]| {
            points
                .iter()
                .map(|p| p.x_m * x + p.y_m * y)
                .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), p| {
                    (lo.min(p), hi.max(p))
                })
        };
        let (a, b) = project(&body);
        let (c, d) = project(&obstacle);
        b > c + 1e-7 && d > a + 1e-7
    })
}

fn leg(target: Point2d) -> AutoSegment {
    AutoSegment {
        target,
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
        extension: RobotExtension::none(),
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

#[test]
fn reactive_aims_after_merged_groups_complete_without_footprint_overlap() {
    let mut extended = rectangle(0.2, 0.1);
    extended.extension.front_m = 0.25;
    for fp in [rectangle(0.45, 0.1), rectangle(0.3, 0.3), extended] {
        for merged in [false, true] {
            for kind in [
                AimKind::SuppliedHeading,
                AimKind::TowardPoint,
                AimKind::TowardSupplier,
                AimKind::Heading,
            ] {
                // Aimed legs remain separate plans. The first two hookless
                // legs merge, and the live aim starts after their handoff.
                let mut segments = if merged {
                    vec![
                        leg(Point2d::new(2.5, 5.0)),
                        leg(Point2d::new(3.0, 5.0)),
                        leg(Point2d::new(10.0, 5.0)),
                    ]
                } else {
                    vec![leg(Point2d::new(10.0, 5.0))]
                };
                for segment in segments.iter_mut().skip(1) {
                    segment.junction_from_previous = Some(AutoJunction::Smooth { fraction: 0.5 });
                }
                segments.last_mut().unwrap().aims.push(AutoAim {
                    kind,
                    angle_rad: FRAC_PI_2,
                    point: Point2d::new(6.0, 100.0),
                    at_fraction: (kind != AimKind::Heading).then_some(0.0),
                    until_fraction: None,
                    condition: (kind == AimKind::Heading)
                        .then_some(TriggerCondition::Entered("arm".into())),
                    turn_rate_rad_s: None,
                });
                drive_clear(&fp, segments, kind);
            }
        }
    }
}

fn drive_clear(fp: &RobotFootprint, mut segments: Vec<AutoSegment>, kind: AimKind) {
    let (min, max) = (Point2d::new(4.0, 5.25), Point2d::new(8.0, 6.25));
    for segment in &mut segments {
        segment.extension = fp.extension;
    }
    let cfg = AutoRuntimeConfig {
        origin_alliance: Alliance::Blue,
        robot_radius_m: RobotFootprint::new(fp.vertices.clone(), RobotExtension::none())
            .unwrap()
            .circumradius_m(),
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
        footprint_vertices: fp.vertices.clone(),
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
    };
    let mut pose = Pose2d::new(2.0, 5.0, 0.0);
    let mut runtime = AutoRuntime::new(pack(min, max), cfg, pose, segments, Alliance::Blue);
    let mut moved = false;
    for tick in 0..1000 {
        let t = tick as f64 * 0.02;
        let speeds = loop {
            let inputs = AutoTickInputs {
                aim_when_bits: 1,
                aim_supplied: if kind == AimKind::SuppliedHeading {
                    vec![FRAC_PI_2, 0.0]
                } else {
                    vec![6.0, 100.0]
                },
                ..AutoTickInputs::default()
            };
            if let AutoTick::Command(v) = runtime.tick(pose, t, inputs) {
                break v;
            }
        };
        runtime.notify_blocking_done(t);
        let (s, c) = pose.theta_rad.sin_cos();
        pose.x_m += (speeds.vx_mps * c - speeds.vy_mps * s) * 0.02;
        pose.y_m += (speeds.vx_mps * s + speeds.vy_mps * c) * 0.02;
        pose.theta_rad += speeds.omega_rad_ps * 0.02;
        moved |= pose.x_m > 2.1;
        assert!(
            !overlaps_box(fp, pose, min, max),
            "{kind:?} tick={tick} pose={pose:?}"
        );
        if runtime.is_complete() {
            break;
        }
    }
    assert!(
        moved && runtime.is_complete() && pose.x_m > 9.9,
        "{kind:?}: must plan, move, and arrive; pose={pose:?}"
    );
    assert!(
        pose.theta_rad.abs() > 1.0,
        "aim must actually turn the robot: {pose:?}"
    );
}
