#![allow(clippy::disallowed_methods)]

use std::sync::Arc;

use tempo_core::field::{parse_game_pack, Alliance, Point2d, Shape};
use tempo_core::follower::{FollowerGains, FollowerKind};
use tempo_core::geometry::point_in_shape;
use tempo_core::replanner::{ReplanSettings, Replanner, ReplannerConfig};
use tempo_core::rotation::HeadingSpec;
use tempo_core::spline::{SegmentMode, Spline};
use tempo_core::trajectory::{Trajectory, TrajectoryConstraints};
use tempo_core::traversal::{Crossing, CrossingTarget};

#[test]
fn timed_curves_respect_acceleration_across_chord_lengths() {
    let constraints = TrajectoryConstraints {
        max_velocity_mps: 5.0,
        max_acceleration_mps2: 6.0,
        max_centripetal_mps2: 8.1,
        start_velocity_mps: 0.0,
        end_velocity_mps: 0.0,
        max_steer_rate_radps: 0.0,
        mecanum: None,
        drive: None,
    };
    let mut failures = Vec::new();
    let mut cases = 0;
    for length in [0.05, 0.2, 1.0, 5.0] {
        for ratio in [0.2, 1.0, 5.0] {
            for angle in [15.0_f64, 45.0, 75.0, 105.0, 135.0] {
                let radians = angle.to_radians();
                let points = [
                    Point2d::new(0.0, 0.0),
                    Point2d::new(length, 0.0),
                    Point2d::new(
                        length + length * ratio * radians.cos(),
                        length * ratio * radians.sin(),
                    ),
                ];
                let spline = Spline::fit_catmull_rom(&points).unwrap();
                let trajectory =
                    Trajectory::build(&spline, constraints, 120, &HeadingSpec::hold(0.0));
                let duration = trajectory.duration_s();
                assert!(duration.is_finite() && duration > 0.0);
                let dt = duration / 4000.0;
                let mut previous = trajectory.sample(0.0);
                let mut peak = 0.0_f64;
                let mut peak_time = 0.0;
                for step in 1..=4000 {
                    let state = trajectory.sample(dt * step as f64);
                    assert!(state.arc_length_m >= previous.arc_length_m);
                    assert!(state.velocity.magnitude() <= constraints.max_velocity_mps + 1e-9);
                    let vx = (state.velocity.dx_m + previous.velocity.dx_m) * 0.5;
                    let vy = (state.velocity.dy_m + previous.velocity.dy_m) * 0.5;
                    let speed = vx.hypot(vy);
                    if speed > 1e-3 {
                        let ax = (state.velocity.dx_m - previous.velocity.dx_m) / dt;
                        let ay = (state.velocity.dy_m - previous.velocity.dy_m) / dt;
                        let tangential = (ax * vx + ay * vy) / speed;
                        let lateral = (ax * vy - ay * vx) / speed;
                        let demand = (tangential / constraints.max_acceleration_mps2).powi(2)
                            + (lateral / constraints.max_centripetal_mps2).powi(2);
                        if demand > peak {
                            peak = demand;
                            peak_time = dt * step as f64;
                        }
                    }
                    previous = state;
                }
                if peak > 1.35 {
                    failures.push(format!("length={length}, ratio={ratio}, angle={angle}, demand={peak}, t={peak_time}"));
                }
                cases += 1;
            }
        }
    }
    assert!(
        failures.is_empty(),
        "{} of {cases} curves exceed the grip budget:\n{}",
        failures.len(),
        failures.join("\n")
    );
}

#[test]
fn narrow_speed_zones_apply_between_spatial_samples() {
    let points = [Point2d::new(0.0, 0.0), Point2d::new(10.0, 0.0)];
    let spline = Spline::fit_catmull_rom(&points).unwrap();
    let constraints = TrajectoryConstraints {
        max_velocity_mps: 5.0,
        max_acceleration_mps2: 6.0,
        max_centripetal_mps2: 8.1,
        start_velocity_mps: 0.0,
        end_velocity_mps: 0.0,
        max_steer_rate_radps: 0.0,
        mecanum: None,
        drive: None,
    };
    let mut failures = Vec::new();
    for samples in [50, 120] {
        for width in [0.02, 0.05, 0.2, 0.5] {
            for center in [4.91, 5.0] {
                let zone = Shape::Rectangle {
                    min: Point2d::new(center - width * 0.5, -1.0),
                    max: Point2d::new(center + width * 0.5, 1.0),
                };
                let trajectory = Trajectory::build_with_speed_zones(
                    &spline,
                    constraints,
                    samples,
                    &[(zone, 1.0)],
                    &HeadingSpec::hold(0.0),
                );
                let mut peak = 0.0_f64;
                let mut inside = 0;
                for i in 0..=10000 {
                    let state = trajectory.sample(trajectory.duration_s() * i as f64 / 10000.0);
                    if (state.position.x_m - center).abs() < width * 0.49 {
                        inside += 1;
                        peak = peak.max(state.velocity.magnitude());
                    }
                }
                assert!(inside > 0);
                if peak > 1.001 {
                    failures.push(format!(
                        "samples={samples}, width={width}, center={center}, peak={peak}"
                    ));
                }
            }
        }
    }
    assert!(
        failures.is_empty(),
        "{} speed-zone cases exceed the local limit:\n{}",
        failures.len(),
        failures.join("\n")
    );
}

#[test]
fn terrain_crossings_obey_the_cap_through_the_whole_shape() {
    let mut failures = Vec::new();
    for targeted in [false, true] {
        for width in [0.02, 0.2, 0.5, 2.0] {
            let center = 6.01;
            let pack = Arc::new(
                parse_game_pack(&format!(
                    r#"
[meta]
name = "Terrain cap"
year = 2026
version = 1
[field]
lengthM = 20.0
widthM = 10.0
origin = "alwaysBlue"
symmetry = "none"
[[terrain]]
id = "slow"
shape = "rectangle"
minM = [{}, 4.0]
maxM = [{}, 6.0]
alliance = "neutral"
"#,
                    center - width * 0.5,
                    center + width * 0.5
                ))
                .unwrap(),
            );
            let config = ReplannerConfig {
                pack,
                alliance: Alliance::Blue,
                robot_radius_m: 0.2,
                obstacle_margin_m: 0.0,
                robot_footprint: None,
                constraints: TrajectoryConstraints {
                    max_velocity_mps: 5.0,
                    max_acceleration_mps2: 6.0,
                    max_centripetal_mps2: 8.1,
                    start_velocity_mps: 0.0,
                    end_velocity_mps: 0.0,
                    max_steer_rate_radps: 0.0,
                    mecanum: None,
                    drive: None,
                },
                gains: FollowerGains::defaults(),
                heading: HeadingSpec::hold(0.0),
                end_position: Point2d::new(11.0, 5.0),
                settings: ReplanSettings::default(),
                avoid_zone_mask: 0,
                custom_obstacles: Vec::new(),
                keep_in: Vec::new(),
                cross_order: vec![Crossing {
                    terrain_index: 0,
                    allowance_m: 0.0,
                    anchor: true,
                    target: targeted.then(|| CrossingTarget::new(Point2d::new(center, 5.0), None)),
                }],
                terrain_cross_speed_mps: vec![1.0],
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
            };
            let trajectory = Replanner::plan_route(&config, Point2d::new(1.0, 5.0)).unwrap();
            let mut peak = 0.0_f64;
            let mut inside = 0;
            for i in 0..=10000 {
                let state = trajectory.sample(trajectory.duration_s() * i as f64 / 10000.0);
                if (state.position.x_m - center).abs() < width * 0.49 {
                    inside += 1;
                    peak = peak.max(state.velocity.magnitude());
                }
            }
            assert!(inside > 0);
            if peak > 1.001 {
                failures.push(format!("targeted={targeted}, width={width}, peak={peak}"));
            }
        }
    }
    assert!(
        failures.is_empty(),
        "terrain speed cap violations:\n{}",
        failures.join("\n")
    );
}

#[test]
fn spatial_caps_cover_shapes_overlap_and_coarse_grids() {
    let mut seed = 0x391c_aea2_613d_09bf_u64;
    let mut random = || {
        seed ^= seed << 13;
        seed ^= seed >> 7;
        seed ^= seed << 17;
        (seed >> 11) as f64 / ((1_u64 << 53) as f64)
    };
    for case in 0..240 {
        let points = [
            Point2d::new(1.0, 2.0),
            Point2d::new(6.0, 2.0 + 7.0 * random()),
            Point2d::new(12.0, 3.0),
        ];
        let spline = Spline::fit_catmull_rom(&points).unwrap();
        let samples = [2, 7, 50, 120][case % 4];
        let index = (random() * (2 * samples - 1) as f64) as usize;
        let a = spline.evaluate(index as f64 / samples as f64);
        let b = spline.evaluate((index + 1) as f64 / samples as f64);
        let center = Point2d::new((a.x_m + b.x_m) * 0.5, (a.y_m + b.y_m) * 0.5);
        let radius = 0.01 + random() * 0.5;
        let shape = match case % 3 {
            0 => Shape::Rectangle {
                min: Point2d::new(center.x_m - radius, center.y_m - radius),
                max: Point2d::new(center.x_m + radius, center.y_m + radius),
            },
            1 => Shape::Circle {
                center,
                radius_m: radius,
            },
            _ => Shape::Polygon {
                vertices: vec![
                    Point2d::new(center.x_m - radius, center.y_m),
                    Point2d::new(center.x_m, center.y_m - radius),
                    Point2d::new(center.x_m + radius, center.y_m),
                    Point2d::new(center.x_m, center.y_m + radius),
                ],
            },
        };
        let cap = 0.4 + random() * 1.6;
        let broad_zone = Shape::Rectangle {
            min: Point2d::new(center.x_m - 1.0, center.y_m - 1.0),
            max: Point2d::new(center.x_m + 1.0, center.y_m + 1.0),
        };
        let mut zones = vec![(shape, cap), (broad_zone, cap + 0.3)];
        if case % 2 == 0 {
            zones.reverse();
        }
        let trajectory = Trajectory::build_with_speed_zones(
            &spline,
            TrajectoryConstraints::defaults(),
            samples,
            &zones,
            &HeadingSpec::hold(0.0),
        );
        assert!(trajectory.duration_s().is_finite() && trajectory.duration_s() > 0.0);
        let mut hits = [0; 2];
        for i in 0..=20000 {
            let state = trajectory.sample(trajectory.duration_s() * i as f64 / 20000.0);
            for (zone, (shape, cap)) in zones.iter().enumerate() {
                if point_in_shape(state.position, shape) {
                    hits[zone] += 1;
                    assert!(
                        state.velocity.magnitude() <= cap + 1e-8,
                        "case={case}, samples={samples}, zone={zone}, speed={}, cap={cap}",
                        state.velocity.magnitude()
                    );
                }
            }
        }
        assert!(hits.into_iter().all(|n| n > 0), "case={case}: missed zone");
    }
}

#[test]
fn disjoint_and_nonbinding_speed_zones_leave_the_timeline_unchanged() {
    let spline = Spline::fit_catmull_rom(&[
        Point2d::new(1.0, 2.0),
        Point2d::new(6.0, 7.0),
        Point2d::new(12.0, 3.0),
    ])
    .unwrap();
    let heading = HeadingSpec::hold(0.0);
    let constraints = TrajectoryConstraints::defaults();
    let baseline = Trajectory::build(&spline, constraints, 120, &heading);
    for (center, cap) in [
        (Point2d::new(-10.0, -10.0), 0.2),
        (Point2d::new(6.0, 7.0), 100.0),
        (Point2d::new(6.0, 7.0), f64::INFINITY),
    ] {
        let trajectory = Trajectory::build_with_speed_zones(
            &spline,
            constraints,
            120,
            &[(
                Shape::Circle {
                    center,
                    radius_m: 2.0,
                },
                cap,
            )],
            &heading,
        );
        assert_eq!(trajectory.duration_s(), baseline.duration_s());
        for i in 0..=1000 {
            let time = baseline.duration_s() * i as f64 / 1000.0;
            assert_eq!(trajectory.sample(time), baseline.sample(time));
        }
    }
}

#[test]
fn uneven_curves_keep_finite_time_and_bounded_acceleration() {
    let mut failures = Vec::new();
    for length in [0.05, 0.2, 1.0, 5.0] {
        for ratio in [0.05, 0.5, 2.0, 20.0] {
            for angle in [150.0_f64, 165.0, 175.0] {
                let radians = angle.to_radians();
                let spline = Spline::fit_catmull_rom(&[
                    Point2d::new(0.0, 0.0),
                    Point2d::new(length, 0.0),
                    Point2d::new(
                        length + length * ratio * radians.cos(),
                        length * ratio * radians.sin(),
                    ),
                ])
                .unwrap();
                let constraints = TrajectoryConstraints::defaults();
                let trajectory =
                    Trajectory::build(&spline, constraints, 120, &HeadingSpec::hold(0.0));
                let duration = trajectory.duration_s();
                assert!(duration.is_finite() && duration > 0.0);
                let dt = duration / 10000.0;
                let mut previous = trajectory.sample(0.0);
                let mut peak = 0.0_f64;
                for i in 1..=10000 {
                    let state = trajectory.sample(dt * i as f64);
                    assert!(state.arc_length_m >= previous.arc_length_m);
                    let vx = (state.velocity.dx_m + previous.velocity.dx_m) * 0.5;
                    let vy = (state.velocity.dy_m + previous.velocity.dy_m) * 0.5;
                    let speed = vx.hypot(vy);
                    if speed > 1e-3 {
                        let ax = (state.velocity.dx_m - previous.velocity.dx_m) / dt;
                        let ay = (state.velocity.dy_m - previous.velocity.dy_m) / dt;
                        let tangential = (ax * vx + ay * vy) / speed;
                        let lateral = (ax * vy - ay * vx) / speed;
                        peak = peak.max(
                            (tangential / constraints.max_acceleration_mps2).powi(2)
                                + (lateral / constraints.max_centripetal_mps2).powi(2),
                        );
                    }
                    previous = state;
                }
                if peak > 1.001 {
                    failures.push(format!(
                        "length={length}, ratio={ratio}, angle={angle}, demand={peak}"
                    ));
                }
            }
        }
    }
    assert!(
        failures.is_empty(),
        "{} uneven curves exceed grip limits:\n{}",
        failures.len(),
        failures.join("\n")
    );
}
