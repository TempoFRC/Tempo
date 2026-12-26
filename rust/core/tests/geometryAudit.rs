#![allow(non_snake_case)]
#![allow(clippy::disallowed_methods)]

use std::sync::Arc;

use tempo_core::field::{
    parse_game_pack, Alliance, GamePack, KeepIn, Obstacle, Point2d, RobotExtension, RobotFootprint,
    Shape,
};
use tempo_core::follower::{make_follower, FollowerGains, FollowerKind, Pose2d};
use tempo_core::pathfinding::PlanGraphCache;
use tempo_core::replanner::{ReplanSettings, Replanner, ReplannerConfig};
use tempo_core::rotation::{HeadingSpec, RotationKeyframe};
use tempo_core::spline::SegmentMode;
use tempo_core::trajectory::{Trajectory, TrajectoryConstraints};
use tempo_core::traversal::{Crossing, CrossingTarget};

fn pack(obstacles: &str) -> Arc<GamePack> {
    Arc::new(
        parse_game_pack(&format!(
            r#"
[meta]
name = "Geometry audit"
year = 2026
version = 1
[field]
lengthM = 20.0
widthM = 20.0
origin = "alwaysBlue"
symmetry = "none"
{obstacles}
"#
        ))
        .unwrap(),
    )
}

fn rectangle(x: f64, y: f64) -> RobotFootprint {
    RobotFootprint::new(
        vec![
            Point2d::new(-x, -y),
            Point2d::new(x, -y),
            Point2d::new(x, y),
            Point2d::new(-x, y),
        ],
        RobotExtension::none(),
    )
    .unwrap()
}

fn config(pack: Arc<GamePack>, end: Point2d) -> ReplannerConfig {
    ReplannerConfig {
        pack,
        alliance: Alliance::Blue,
        robot_radius_m: 0.2,
        obstacle_margin_m: 0.0,
        robot_footprint: None,
        constraints: TrajectoryConstraints {
            max_velocity_mps: 3.0,
            max_acceleration_mps2: 3.0,
            max_centripetal_mps2: 3.0,
            start_velocity_mps: 0.0,
            end_velocity_mps: 0.0,
            max_steer_rate_radps: 0.0,
            mecanum: None,
            drive: None,
        },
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

#[test]
fn authored_turn_preserves_explicit_keep_in() {
    let mut failures = Vec::new();
    for explicit in [false, true] {
        let mut cfg = config(pack(""), Point2d::new(8.0, 9.79));
        cfg.robot_footprint = explicit.then(|| rectangle(0.2, 0.2));
        cfg.keep_in.push(KeepIn::Rect {
            min: Point2d::new(1.0, 1.0),
            max: Point2d::new(10.0, 10.0),
        });
        cfg.via_points.push(Point2d::new(2.0, 9.79));
        let route = Replanner::plan_route(&cfg, Point2d::new(2.0, 2.0))
            .expect("all authored poses and graph chords fit inside the keep-in");
        let max_y = (0..=10000)
            .map(|i| {
                route
                    .sample(route.duration_s() * i as f64 / 10000.0)
                    .position
                    .y_m
            })
            .fold(f64::NEG_INFINITY, f64::max);
        if max_y + 0.2 > 10.0 + 1e-7 {
            failures.push(format!(
                "explicit={explicit}, max center y={max_y}, bumper y={}",
                max_y + 0.2
            ));
        }
    }
    assert!(failures.is_empty(), "{}", failures.join("\n"));
}

fn overlap(body: &[Point2d], shape: &Shape) -> bool {
    if let Shape::Circle { center, radius_m } = shape {
        if tempo_core::geometry::point_in_shape(
            *center,
            &Shape::Polygon {
                vertices: body.to_vec(),
            },
        ) {
            return true;
        }
        return (0..body.len()).any(|i| {
            tempo_core::geometry::distance_point_to_segment(
                *center,
                body[i],
                body[(i + 1) % body.len()],
            ) < radius_m - 1e-7
        });
    }
    let obstacle = match shape {
        Shape::Rectangle { min, max } => vec![
            *min,
            Point2d::new(max.x_m, min.y_m),
            *max,
            Point2d::new(min.x_m, max.y_m),
        ],
        Shape::Polygon { vertices } => vertices.clone(),
        Shape::Circle { .. } => unreachable!(),
    };
    let overlaps = [body, obstacle.as_slice()].into_iter().all(|polygon| {
        (0..polygon.len()).all(|i| {
            let a = polygon[i];
            let b = polygon[(i + 1) % polygon.len()];
            let axis = (b.y_m - a.y_m, a.x_m - b.x_m);
            let project = |points: &[Point2d]| {
                points
                    .iter()
                    .map(|p| p.x_m * axis.0 + p.y_m * axis.1)
                    .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), p| {
                        (lo.min(p), hi.max(p))
                    })
            };
            let (a, b) = project(body);
            let (c, d) = project(&obstacle);
            b > c + 1e-7 && d > a + 1e-7
        })
    });
    overlaps
}

fn circle_distance(point: Point2d, shape: &Shape) -> f64 {
    match shape {
        Shape::Rectangle { min, max } => (min.x_m - point.x_m)
            .max(point.x_m - max.x_m)
            .max(0.0)
            .hypot((min.y_m - point.y_m).max(point.y_m - max.y_m).max(0.0)),
        Shape::Circle { center, radius_m } => {
            (tempo_core::geometry::distance(point, *center) - radius_m).max(0.0)
        }
        Shape::Polygon { vertices } => {
            if tempo_core::geometry::point_in_shape(point, shape) {
                return 0.0;
            }
            (0..vertices.len())
                .map(|i| {
                    tempo_core::geometry::distance_point_to_segment(
                        point,
                        vertices[i],
                        vertices[(i + 1) % vertices.len()],
                    )
                })
                .fold(f64::INFINITY, f64::min)
        }
    }
}

fn collides(cfg: &ReplannerConfig, point: Point2d, heading: f64, shape: &Shape) -> bool {
    if let Some(fp) = &cfg.robot_footprint {
        let (s, c) = heading.sin_cos();
        let body: Vec<_> = fp
            .effective_vertices()
            .iter()
            .map(|p| {
                Point2d::new(
                    point.x_m + c * p.x_m - s * p.y_m,
                    point.y_m + s * p.x_m + c * p.y_m,
                )
            })
            .collect();
        overlap(&body, shape)
    } else {
        circle_distance(point, shape) < cfg.robot_radius_m - 1e-7
    }
}

#[test]
fn endpoint_exemptions_cannot_create_new_obstacle_contact() {
    let mut failures = Vec::new();
    let mut checked = 0;
    for explicit in [false, true] {
        for side in [0.5, 1.0, 2.0, 4.0] {
            for turn in 0..4 {
                let angle = turn as f64 * std::f64::consts::FRAC_PI_2;
                let (s, c) = angle.sin_cos();
                let transform =
                    |x: f64, y: f64| Point2d::new(5.0 + c * x - s * y, 5.0 + s * x + c * y);
                for shape_id in 0..3 {
                    let raw = match shape_id {
                        0 => format!(
                            "shape=\"rectangle\"\nminM=[{},{}]\nmaxM=[{},{}]",
                            side + 0.205,
                            side * 0.2,
                            side + 0.5,
                            side * 0.8
                        ),
                        1 => format!(
                            "shape=\"circle\"\ncenterM=[{},{}]\nradiusM=0.05",
                            side + 0.255,
                            side * 0.5
                        ),
                        _ => format!(
                            "shape=\"polygon\"\nverticesM=[[{},{}],[{},{}],[{},{}],[{},{}]]",
                            side + 0.205,
                            side * 0.2,
                            side + 0.5,
                            side * 0.2,
                            side + 0.5,
                            side * 0.8,
                            side + 0.205,
                            side * 0.8
                        ),
                    };
                    let source = pack(&format!("[[obstacles]]\nid=\"block\"\n{raw}"));
                    let mut transformed = (*source).clone();
                    let shape = match &source.obstacles[0].shape {
                        Shape::Rectangle { min, max } => {
                            let a = transform(min.x_m, min.y_m);
                            let b = transform(max.x_m, max.y_m);
                            Shape::Rectangle {
                                min: Point2d::new(a.x_m.min(b.x_m), a.y_m.min(b.y_m)),
                                max: Point2d::new(a.x_m.max(b.x_m), a.y_m.max(b.y_m)),
                            }
                        }
                        Shape::Circle { center, radius_m } => Shape::Circle {
                            center: transform(center.x_m, center.y_m),
                            radius_m: *radius_m,
                        },
                        Shape::Polygon { vertices } => Shape::Polygon {
                            vertices: vertices.iter().map(|p| transform(p.x_m, p.y_m)).collect(),
                        },
                    };
                    transformed.obstacles[0].shape = shape.clone();
                    for reverse in [false, true] {
                        let points = if reverse {
                            [
                                transform(side, side),
                                transform(side, 0.0),
                                transform(0.0, 0.0),
                            ]
                        } else {
                            [
                                transform(0.0, 0.0),
                                transform(side, 0.0),
                                transform(side, side),
                            ]
                        };
                        let mut cfg = config(Arc::new(transformed.clone()), points[2]);
                        cfg.heading = HeadingSpec::hold(angle);
                        cfg.robot_footprint = explicit.then(|| rectangle(0.2, 0.2));
                        cfg.via_points.push(points[1]);
                        for p in points {
                            assert!(!collides(&cfg, p, angle, &shape), "invalid authored pose");
                        }
                        let route = Replanner::plan_route(&cfg, points[0])
                            .expect("clear graph chords exist");
                        checked += 1;
                        if let Some((i, state)) = (0..=2000)
                            .map(|i| (i, route.sample(route.duration_s() * i as f64 / 2000.0)))
                            .find(|(_, state)| {
                                collides(&cfg, state.position, state.target_heading_rad, &shape)
                            })
                        {
                            failures.push(format!("explicit={explicit}, side={side}, turn={turn}, shape={shape_id}, reverse={reverse}, sample={i}, point={:?}",state.position));
                        }
                    }
                }
            }
        }
    }
    eprintln!(
        "obstacle matrix: {checked} cases, {} collisions",
        failures.len()
    );
    assert!(
        failures.is_empty(),
        "{}",
        failures
            .iter()
            .take(12)
            .cloned()
            .collect::<Vec<_>>()
            .join("\n")
    );
}

#[test]
fn thin_obstacle_between_fallback_samples_remains_blocking() {
    let obstacles = "[[obstacles]]\nid=\"thin\"\nshape=\"rectangle\"\nminM=[5.0435,4.5525]\nmaxM=[5.0475,4.5565]";
    let mut failures = Vec::new();
    for half_width in [0.02, 0.05, 0.1, 0.2] {
        let mut cfg = config(pack(obstacles), Point2d::new(9.0, 13.0));
        cfg.robot_footprint = Some(rectangle(half_width, half_width));
        cfg.robot_radius_m = cfg.robot_footprint.as_ref().unwrap().circumradius_m();
        cfg.via_points.push(Point2d::new(9.0, 5.0));
        let shape = &cfg.pack.obstacles[0].shape;
        let route = Replanner::plan_route(&cfg, Point2d::new(1.0, 5.0))
            .expect("both authored chords clear the obstacle");
        if let Some((i, state)) = (0..=20000)
            .map(|i| (i, route.sample(route.duration_s() * i as f64 / 20000.0)))
            .find(|(_, state)| collides(&cfg, state.position, state.target_heading_rad, shape))
        {
            failures.push(format!(
                "half_width={half_width}, sample={i}, point={:?}",
                state.position
            ));
        }
    }
    assert!(failures.is_empty(), "{}", failures.join("\n"));
}

#[test]
fn capped_face_travel_preserves_actual_heading_clearance() {
    let obstacles =
        "[[obstacles]]\nid=\"wall\"\nshape=\"rectangle\"\nminM=[4.0,5.2]\nmaxM=[8.0,6.0]";
    let mut failures = Vec::new();
    for cap in [0.2, 1.0, 3.0, f64::INFINITY] {
        let mut cfg = config(pack(obstacles), Point2d::new(10.0, 5.0));
        cfg.robot_footprint = Some(rectangle(0.45, 0.1));
        cfg.robot_radius_m = cfg.robot_footprint.as_ref().unwrap().circumradius_m();
        cfg.heading =
            HeadingSpec::face_travel(std::f64::consts::FRAC_PI_2).with_max_angular_velocity(cap);
        let shape = &cfg.pack.obstacles[0].shape;
        assert!(!collides(
            &cfg,
            Point2d::new(3.0, 5.0),
            cfg.heading.start_heading_rad,
            shape
        ));
        let route = Replanner::plan_route(&cfg, Point2d::new(3.0, 5.0))
            .expect("an in-place alignment followed by the straight route fits");
        if let Some((i, state)) = (0..=5000)
            .map(|i| (i, route.sample(route.duration_s() * i as f64 / 5000.0)))
            .find(|(_, state)| collides(&cfg, state.position, state.target_heading_rad, shape))
        {
            failures.push(format!(
                "cap={cap}, sample={i}, point={:?}, heading={}",
                state.position, state.target_heading_rad
            ));
        }
    }
    assert!(failures.is_empty(), "{}", failures.join("\n"));
}

#[test]
fn targeted_terrain_matrix_preserves_body_alignment_and_solid_clearance() {
    let base=pack("[[terrain]]\nid=\"cross\"\nshape=\"rectangle\"\nminM=[7.0,7.0]\nmaxM=[9.0,9.0]\n[[obstacles]]\nid=\"post\"\nshape=\"circle\"\ncenterM=[5.0,7.0]\nradiusM=0.2");
    let mut cases = 0;
    let mut accepted = 0;
    let mut failures = Vec::new();
    for shape_id in 0..3 {
        for start_y in [4.0, 8.0, 12.0] {
            for end_y in [4.0, 8.0, 12.0] {
                for required in [-1.2, 0.0, 1.2] {
                    for body_id in 0..3 {
                        cases += 1;
                        let mut fp = rectangle(0.35, 0.2);
                        if body_id == 2 {
                            fp.extension.front_m = 0.2;
                            fp.extension.right_m = 0.1;
                        }
                        let mut field = (*base).clone();
                        field.terrain[0].obstacle.shape = match shape_id {
                            0 => Shape::Rectangle {
                                min: Point2d::new(7.0, 7.0),
                                max: Point2d::new(9.0, 9.0),
                            },
                            1 => Shape::Circle {
                                center: Point2d::new(8.0, 8.0),
                                radius_m: 1.0,
                            },
                            _ => Shape::Polygon {
                                vertices: vec![
                                    Point2d::new(7.0, 7.5),
                                    Point2d::new(8.0, 7.0),
                                    Point2d::new(9.0, 8.5),
                                    Point2d::new(8.0, 9.0),
                                ],
                            },
                        };
                        let mut cfg = config(Arc::new(field), Point2d::new(14.0, end_y));
                        cfg.robot_radius_m = if body_id == 0 {
                            0.3
                        } else {
                            fp.circumradius_m()
                        };
                        cfg.robot_footprint = (body_id > 0).then_some(fp);
                        cfg.heading = HeadingSpec::hold(0.4).with_max_angular_velocity(1.0);
                        cfg.cross_order.push(Crossing {
                            terrain_index: 0,
                            allowance_m: 0.0,
                            anchor: true,
                            target: Some(CrossingTarget::new(
                                Point2d::new(8.0, 8.0),
                                Some(required),
                            )),
                        });
                        let Some(route) = Replanner::plan_route(&cfg, Point2d::new(2.0, start_y))
                        else {
                            continue;
                        };
                        accepted += 1;
                        let miss = (0..=1000)
                            .map(|i| {
                                tempo_core::geometry::distance(
                                    route
                                        .sample(route.duration_s() * i as f64 / 1000.0)
                                        .position,
                                    Point2d::new(8.0, 8.0),
                                )
                            })
                            .fold(f64::INFINITY, f64::min);
                        assert!(miss < 0.03, "target miss {miss}");
                        for i in 0..=1000 {
                            let state = route.sample(route.duration_s() * i as f64 / 1000.0);
                            let contact = collides(
                                &cfg,
                                state.position,
                                state.target_heading_rad,
                                &cfg.pack.terrain[0].obstacle.shape,
                            );
                            let hits_solid = collides(
                                &cfg,
                                state.position,
                                state.target_heading_rad,
                                &cfg.pack.obstacles[0].shape,
                            );
                            if hits_solid
                                || (contact
                                    && tempo_core::field::wrap_pi(
                                        state.target_heading_rad - required,
                                    )
                                    .abs()
                                        > 1e-7)
                            {
                                failures.push(format!("shape={shape_id}, start_y={start_y}, end_y={end_y}, required={required}, body={body_id}, sample={i}, solid={hits_solid}, contact={contact}, state={state:?}"));
                                break;
                            }
                        }
                    }
                }
            }
        }
    }
    eprintln!(
        "terrain matrix: {cases} attempted, {accepted} accepted, {} failures",
        failures.len()
    );
    assert!(
        accepted >= 200,
        "unexpected route refusal count: {accepted}"
    );
    assert!(
        failures.is_empty(),
        "{}",
        failures
            .iter()
            .take(12)
            .cloned()
            .collect::<Vec<_>>()
            .join("\n")
    );
}

#[test]
fn long_authored_curve_clears_a_four_centimetre_post() {
    let obstacles="[[obstacles]]\nid=\"post\"\nshape=\"rectangle\"\nminM=[7.04825,4.31175]\nmaxM=[7.08825,4.35175]";
    let mut cfg = config(pack(obstacles), Point2d::new(13.0, 17.0));
    cfg.robot_footprint = Some(rectangle(0.4, 0.4));
    cfg.robot_radius_m = cfg.robot_footprint.as_ref().unwrap().circumradius_m();
    cfg.via_points.push(Point2d::new(13.0, 5.0));
    let route = Replanner::plan_route(&cfg, Point2d::new(1.0, 5.0))
        .expect("the checked graph chords clear the post");
    for i in 0..=20000 {
        let state = route.sample(route.duration_s() * i as f64 / 20000.0);
        assert!(
            !collides(
                &cfg,
                state.position,
                state.target_heading_rad,
                &cfg.pack.obstacles[0].shape
            ),
            "sample={i}, position={:?}",
            state.position
        );
    }
}

#[test]
fn circular_keep_in_contains_an_uneven_authored_turn() {
    let mut cfg = config(pack(""), Point2d::new(13.65, 10.5));
    cfg.via_points.push(Point2d::new(13.7, 10.0));
    cfg.keep_in.push(KeepIn::Circle {
        center: Point2d::new(10.0, 10.0),
        radius_m: 4.0,
    });
    let route = Replanner::plan_route(&cfg, Point2d::new(6.3, 10.0))
        .expect("all three poses and both chords fit the circular keep-in");
    let furthest = (0..=10000)
        .map(|i| {
            tempo_core::geometry::distance(
                route
                    .sample(route.duration_s() * i as f64 / 10000.0)
                    .position,
                Point2d::new(10.0, 10.0),
            )
        })
        .fold(0.0, f64::max);
    assert!(
        furthest + cfg.robot_radius_m <= 4.0 + 1e-7,
        "furthest center radius={furthest}, outer radius={}",
        furthest + cfg.robot_radius_m
    );
}

#[test]
fn rounded_detour_matrix_preserves_body_clearance_and_cache_parity() {
    let base =
        pack("[[obstacles]]\nid=\"block\"\nshape=\"rectangle\"\nminM=[8.0,8.0]\nmaxM=[10.0,10.0]");
    let mut checked = 0;
    let mut failures = Vec::new();
    for shape_id in 0..3 {
        let cache = PlanGraphCache::new();
        for body_id in 0..3 {
            for heading_id in 0..5 {
                for reverse in [false, true] {
                    let mut field = (*base).clone();
                    field.obstacles[0].shape = match shape_id {
                        0 => Shape::Rectangle {
                            min: Point2d::new(8.0, 8.0),
                            max: Point2d::new(10.0, 10.0),
                        },
                        1 => Shape::Circle {
                            center: Point2d::new(9.0, 9.0),
                            radius_m: 1.0,
                        },
                        _ => Shape::Polygon {
                            vertices: vec![
                                Point2d::new(8.0, 8.5),
                                Point2d::new(9.0, 8.0),
                                Point2d::new(10.0, 9.5),
                                Point2d::new(9.0, 10.0),
                            ],
                        },
                    };
                    let (start, end) = if reverse {
                        (Point2d::new(14.0, 9.5), Point2d::new(4.0, 8.5))
                    } else {
                        (Point2d::new(4.0, 8.5), Point2d::new(14.0, 9.5))
                    };
                    let mut cfg = config(Arc::new(field), end);
                    let mut fp = match body_id {
                        0 => rectangle(0.45, 0.1),
                        _ => rectangle(0.3, 0.3),
                    };
                    if body_id == 2 {
                        fp.extension.front_m = 0.2;
                        fp.extension.left_m = 0.1;
                    }
                    cfg.robot_radius_m = fp.circumradius_m();
                    cfg.robot_footprint = Some(fp);
                    cfg.heading = match heading_id {
                        0 => HeadingSpec::hold(0.0),
                        1 => HeadingSpec::hold(0.7),
                        2 => HeadingSpec::hold(std::f64::consts::FRAC_PI_2),
                        3 => {
                            let mut h = HeadingSpec::hold(0.4);
                            h.keyframes.push(RotationKeyframe {
                                at_fraction: 0.7,
                                angle_rad: 1.2,
                                max_turn_rate_rad_s: None,
                                max_turn_acceleration_rad_s2: None,
                            });
                            h
                        }
                        _ => HeadingSpec::face_travel(0.0),
                    };
                    let label = format!(
                        "shape={shape_id}, body={body_id}, heading={heading_id}, reverse={reverse}"
                    );
                    let Some(route) = Replanner::plan_route(&cfg, start) else {
                        failures.push(format!("unexpected refusal: {label}"));
                        continue;
                    };
                    let cached = Replanner::plan_route_cached(&cfg, start, Some(&cache))
                        .expect("cached route");
                    let warm = Replanner::plan_route_cached(&cfg, start, Some(&cache))
                        .expect("warm route");
                    assert_eq!(route.duration_s(), cached.duration_s(), "{label}");
                    assert_eq!(route.duration_s(), warm.duration_s(), "{label}");
                    checked += 1;
                    for i in 0..=2000 {
                        let t = route.duration_s() * i as f64 / 2000.0;
                        let state = route.sample(t);
                        let a = cached.sample(t);
                        let b = warm.sample(t);
                        assert_eq!(
                            (state.position, state.target_heading_rad),
                            (a.position, a.target_heading_rad),
                            "cold {label}"
                        );
                        assert_eq!(
                            (state.position, state.target_heading_rad),
                            (b.position, b.target_heading_rad),
                            "warm {label}"
                        );
                        if collides(
                            &cfg,
                            state.position,
                            state.target_heading_rad,
                            &cfg.pack.obstacles[0].shape,
                        ) {
                            failures
                                .push(format!("collision {label}, sample={i}, state={state:?}"));
                            break;
                        }
                    }
                }
            }
        }
    }
    eprintln!(
        "rounded detour matrix: {checked} cases, {} failures",
        failures.len()
    );
    assert!(
        failures.is_empty(),
        "{}",
        failures
            .iter()
            .take(12)
            .cloned()
            .collect::<Vec<_>>()
            .join("\n")
    );
}

#[test]
fn escaped_custom_region_cannot_be_reentered_by_smoothing() {
    let mut failures = Vec::new();
    let destinations = [
        Point2d::new(6.21, 5.0),
        Point2d::new(6.21, 6.21),
        Point2d::new(5.0, 6.21),
        Point2d::new(3.79, 6.21),
        Point2d::new(3.79, 5.0),
        Point2d::new(3.79, 3.79),
        Point2d::new(5.0, 3.79),
        Point2d::new(6.21, 3.79),
        Point2d::new(8.0, 5.0),
        Point2d::new(5.0, 8.0),
        Point2d::new(2.0, 5.0),
        Point2d::new(5.0, 2.0),
    ];
    let mut checked = 0;
    for explicit in [false, true] {
        for (v, via) in destinations.iter().enumerate() {
            for (g, goal) in destinations.iter().enumerate() {
                if v == g {
                    continue;
                }
                let mut cfg = config(pack(""), *goal);
                cfg.robot_footprint = explicit.then(|| rectangle(0.2, 0.2));
                if let Some(fp) = &cfg.robot_footprint {
                    cfg.robot_radius_m = fp.circumradius_m();
                }
                cfg.via_points.push(*via);
                cfg.custom_obstacles.push(Obstacle {
                    id: "avoid".into(),
                    shape: Shape::Rectangle {
                        min: Point2d::new(4.0, 4.0),
                        max: Point2d::new(6.0, 6.0),
                    },
                    alliance: Alliance::Neutral,
                    note: None,
                });
                let shape = &cfg.custom_obstacles[0].shape;
                assert!(!collides(&cfg, cfg.via_points[0], 0.0, shape));
                assert!(!collides(&cfg, cfg.end_position, 0.0, shape));
                let route = Replanner::plan_route(&cfg, Point2d::new(5.0, 5.0))
                    .expect("start can escape to a clear via and then skirt the region");
                checked += 1;
                let mut exited = false;
                for i in 0..=2000 {
                    let state = route.sample(route.duration_s() * i as f64 / 2000.0);
                    let contact = collides(&cfg, state.position, state.target_heading_rad, shape);
                    if exited && contact {
                        failures.push(format!(
                            "explicit={explicit}, via={v},goal={g}, sample={i}, point={:?}",
                            state.position
                        ));
                        break;
                    }
                    exited |= !contact;
                }
            }
        }
    }
    eprintln!(
        "custom escape matrix: {checked} cases, {} failures",
        failures.len()
    );
    assert!(
        failures.is_empty(),
        "{}",
        failures
            .iter()
            .take(12)
            .cloned()
            .collect::<Vec<_>>()
            .join("\n")
    );
}

#[test]
fn a_start_inside_a_pack_avoid_zone_leaves_it_and_stays_out() {
    let shape = avoid_zone_shape();
    let start = Point2d::new(5.0, 5.0);
    let mut checked = 0;
    let mut failures = Vec::new();
    for explicit in [false, true] {
        for goal in [
            Point2d::new(8.0, 5.0),
            Point2d::new(5.0, 8.0),
            Point2d::new(2.0, 5.0),
            Point2d::new(5.0, 2.0),
            Point2d::new(2.0, 2.0),
        ] {
            let mut cfg = config(pack(AVOID_ZONE), goal);
            cfg.avoid_zone_mask = 1;
            cfg.robot_footprint = explicit.then(|| rectangle(0.2, 0.2));
            if let Some(fp) = &cfg.robot_footprint {
                cfg.robot_radius_m = fp.circumradius_m();
            }
            let cache = PlanGraphCache::new();
            for cached in [None, Some(&cache), Some(&cache)] {
                let route = Replanner::plan_route_cached(&cfg, start, cached)
                    .expect("a start inside a pack avoid zone drives out of it");
                checked += 1;
                let mut exited = false;
                for i in 0..=2000 {
                    let state = route.sample(route.duration_s() * i as f64 / 2000.0);
                    let contact = collides(&cfg, state.position, state.target_heading_rad, &shape);
                    if exited && contact {
                        failures.push(format!(
                            "explicit={explicit}, goal={goal:?}, sample={i}, point={:?}",
                            state.position
                        ));
                        break;
                    }
                    exited |= !contact;
                }
            }
        }
    }
    assert_eq!(checked, 30);
    assert!(failures.is_empty(), "{}", failures.join("\n"));
}

/// A start 10 cm inside the pack avoid zone's left edge, its goal straight
/// across the zone: the edge between them leaves the zone once, at the far
/// side, and would carry the center 1 m in. The route drives out of the zone
/// with its center never deeper inside than 1.5 times the start's 10 cm, in
/// point and footprint mode, planned fresh and from a shared cache.
#[test]
fn a_start_inside_a_pack_avoid_zone_does_not_cross_it() {
    let Shape::Rectangle { min, max } = avoid_zone_shape() else {
        unreachable!()
    };
    let depth = |p: Point2d| {
        (p.x_m - min.x_m)
            .min(max.x_m - p.x_m)
            .min(p.y_m - min.y_m)
            .min(max.y_m - p.y_m)
            .max(0.0)
    };
    let start = Point2d::new(4.1, 5.0);
    for explicit in [false, true] {
        let mut cfg = config(pack(AVOID_ZONE), Point2d::new(8.0, 5.0));
        cfg.avoid_zone_mask = 1;
        cfg.robot_footprint = explicit.then(|| rectangle(0.2, 0.2));
        if let Some(fp) = &cfg.robot_footprint {
            cfg.robot_radius_m = fp.circumradius_m();
        }
        let cache = PlanGraphCache::new();
        for cached in [None, Some(&cache), Some(&cache)] {
            let route = Replanner::plan_route_cached(&cfg, start, cached)
                .unwrap_or_else(|| panic!("explicit={explicit}: a route leaves the zone"));
            let deepest = (0..=2000)
                .map(|i| {
                    depth(
                        route
                            .sample(route.duration_s() * i as f64 / 2000.0)
                            .position,
                    )
                })
                .fold(0.0f64, f64::max);
            let limit = depth(start) + cfg.robot_radius_m.min(0.5 * depth(start)).min(0.25) + 1e-3;
            assert!(
                deepest <= limit,
                "explicit={explicit}, cached={}: the center reaches {deepest:.3} m into the \
                 zone from a start {:.3} m in",
                cached.is_some(),
                depth(start)
            );
            assert!(
                leaves_once(&cfg, &route),
                "explicit={explicit}: the route leaves the zone once"
            );
        }
    }
}

/// A start inside a pack avoid zone drawn against the field's bottom wall,
/// nearer that wall than any other edge of the zone. The wall is no way out:
/// every route plans and leaves up or sideways without crossing the zone, in
/// point and footprint mode. In the rectangle the center never stands
/// farther from the left, right or top edge than the start, by more than
/// the least of the robot's reach, half the start's distance and 0.25 m. In a 3 m circle touching
/// the wall, whose outline near the wall is no way out either, it never
/// comes within 1 m of the circle's center.
#[test]
fn a_start_inside_a_pack_avoid_zone_against_a_wall_leaves_it() {
    let zones = [
        (
            "[[regions]]\nid=\"avoid\"\nshape=\"rectangle\"\nminM=[4.0,0.0]\nmaxM=[8.0,4.0]\neffect=\"avoid\"",
            // the distance to the left, right or top edge
            (|p: Point2d| (p.x_m - 4.0).min(8.0 - p.x_m).min(4.0 - p.y_m).max(0.0))
                as fn(Point2d) -> f64,
            None,
        ),
        (
            "[[regions]]\nid=\"avoid\"\nshape=\"circle\"\ncenterM=[6.0,3.0]\nradiusM=3.0\neffect=\"avoid\"",
            // how far inside the circle the robot's center stands
            (|p: Point2d| (3.0 - (p.x_m - 6.0).hypot(p.y_m - 3.0)).max(0.0)) as fn(Point2d) -> f64,
            Some(2.0),
        ),
    ];
    for (zone, depth, middle) in zones {
        for start in [Point2d::new(6.0, 0.5), Point2d::new(4.5, 0.5)] {
            for goal in [
                Point2d::new(2.0, 10.0),
                Point2d::new(6.0, 10.0),
                Point2d::new(12.0, 2.0),
            ] {
                for explicit in [false, true] {
                    let mut cfg = config(pack(zone), goal);
                    cfg.avoid_zone_mask = 1;
                    cfg.robot_footprint = explicit.then(|| rectangle(0.2, 0.2));
                    if let Some(fp) = &cfg.robot_footprint {
                        cfg.robot_radius_m = fp.circumradius_m();
                    }
                    let context = format!("{zone}, start {start:?}, goal {goal:?}, {explicit}");
                    let route = Replanner::plan_route_cached(&cfg, start, None)
                        .unwrap_or_else(|| panic!("{context}: a route leaves the zone"));
                    let deepest = (0..=2000)
                        .map(|i| {
                            depth(
                                route
                                    .sample(route.duration_s() * i as f64 / 2000.0)
                                    .position,
                            )
                        })
                        .fold(0.0f64, f64::max);
                    let limit = middle.unwrap_or(
                        depth(start) + cfg.robot_radius_m.min(0.5 * depth(start)).min(0.25) + 1e-3,
                    );
                    assert!(
                        deepest <= limit,
                        "{context}: {deepest:.3} m into the zone, past {limit:.3} m"
                    );
                }
            }
        }
    }
}

/// A pack avoid zone shaped as a U opening up: a 1 m base at y 4 to 5 and
/// arms up to y 10. A start in the base, 0.4 m from the pocket between the
/// arms and 0.6 m from the outer edge, drives straight out of the bottom:
/// its distance from the zone's way out rises by less than the robot's
/// reach, half the start's distance and 0.25 m on the way. Point mode keeps
/// master's times, measured 2026-10-26, to within 2 %, and in both modes the
/// center never stands farther from the outline than the start by more
/// than that.
#[test]
fn a_start_in_the_base_of_a_u_shaped_zone_leaves_it_the_short_way() {
    let zone = "[[regions]]\nid=\"avoid\"\nshape=\"polygon\"\n\
        verticesM=[[4,4],[10,4],[10,10],[9,10],[9,5],[5,5],[5,10],[4,10]]\neffect=\"avoid\"";
    let outline = [
        (4.0, 4.0),
        (10.0, 4.0),
        (10.0, 10.0),
        (9.0, 10.0),
        (9.0, 5.0),
        (5.0, 5.0),
        (5.0, 10.0),
        (4.0, 10.0),
    ]
    .map(|(x, y)| Point2d::new(x, y));
    let shape = Shape::Polygon {
        vertices: outline.to_vec(),
    };
    let depth = |p: Point2d| {
        if !tempo_core::geometry::point_in_shape(p, &shape) {
            return 0.0;
        }
        (0..outline.len())
            .map(|i| {
                tempo_core::geometry::distance_point_to_segment(
                    p,
                    outline[i],
                    outline[(i + 1) % outline.len()],
                )
            })
            .fold(f64::INFINITY, f64::min)
    };
    for (start, goal, master_s) in [
        ((7.0, 4.6), (15.0, 2.0), 3.804),
        ((7.0, 4.6), (2.0, 7.0), 4.222),
        ((7.0, 4.4), (15.0, 7.0), 4.412),
    ] {
        let (start, goal) = (Point2d::new(start.0, start.1), Point2d::new(goal.0, goal.1));
        for explicit in [false, true] {
            let mut cfg = config(pack(zone), goal);
            cfg.avoid_zone_mask = 1;
            cfg.robot_footprint = explicit.then(|| rectangle(0.2, 0.2));
            if let Some(fp) = &cfg.robot_footprint {
                cfg.robot_radius_m = fp.circumradius_m();
            }
            let context = format!("start {start:?}, goal {goal:?}, footprint {explicit}");
            let route = Replanner::plan_route_cached(&cfg, start, None)
                .unwrap_or_else(|| panic!("{context}: a route leaves the zone"));
            if !explicit {
                assert!(
                    route.duration_s() <= master_s * 1.02,
                    "{context}: {:.3} s, master {master_s:.3} s",
                    route.duration_s()
                );
            }
            let limit = depth(start) + cfg.robot_radius_m.min(0.5 * depth(start)).min(0.25) + 1e-3;
            let deepest = (0..=2000)
                .map(|i| {
                    depth(
                        route
                            .sample(route.duration_s() * i as f64 / 2000.0)
                            .position,
                    )
                })
                .fold(0.0f64, f64::max);
            assert!(
                deepest <= limit,
                "{context}: {deepest:.3} m inside the zone, past {limit:.3} m"
            );
        }
    }
}

/// A pack avoid zone spanning the field's height, x 8 to 12: from inside it
/// the only way out is a side, and a goal across the field lies past the far
/// side. No route leaves toward the way out without heading deeper first,
/// so the plan falls back to leaving the zone once by any way that stays out
/// of it. Every route plans, leaves the zone, and never comes back in.
#[test]
fn a_start_inside_a_zone_spanning_the_field_still_drives_out() {
    let zone = "[[regions]]\nid=\"avoid\"\nshape=\"rectangle\"\nminM=[8.0,0.0]\nmaxM=[12.0,20.0]\n\
        effect=\"avoid\"";
    let band = Shape::Rectangle {
        min: Point2d::new(8.0, 0.0),
        max: Point2d::new(12.0, 20.0),
    };
    for (start, goal) in [
        ((9.0, 10.0), (2.0, 10.0)),
        ((9.0, 10.0), (18.0, 10.0)),
        ((11.5, 0.5), (2.0, 19.0)),
    ] {
        let (start, goal) = (Point2d::new(start.0, start.1), Point2d::new(goal.0, goal.1));
        for explicit in [false, true] {
            let mut cfg = config(pack(zone), goal);
            cfg.avoid_zone_mask = 1;
            cfg.robot_footprint = explicit.then(|| rectangle(0.2, 0.2));
            if let Some(fp) = &cfg.robot_footprint {
                cfg.robot_radius_m = fp.circumradius_m();
            }
            let context = format!("start {start:?}, goal {goal:?}, footprint {explicit}");
            let route = Replanner::plan_route_cached(&cfg, start, None)
                .unwrap_or_else(|| panic!("{context}: a route leaves the zone"));
            let mut left = false;
            for i in 0..=2000 {
                let p = route
                    .sample(route.duration_s() * i as f64 / 2000.0)
                    .position;
                let inside = tempo_core::geometry::point_in_shape(p, &band);
                assert!(
                    !(left && inside),
                    "{context}: the route comes back in at {p:?}"
                );
                left |= !inside;
            }
            assert!(left, "{context}: the route leaves the zone");
        }
    }
}

/// A start 0.6 m inside a 1.45 m custom avoid circle, the size of the swerve
/// example's S6 obstacle, its goal straight across: the escape may draw at
/// most 0.25 m nearer the circle's center, so every route stays 0.6 m from
/// it, the start's 0.85 m less that rise, in point and footprint mode.
#[test]
fn a_start_deep_inside_an_avoid_circle_does_not_cross_its_middle() {
    let toml = std::fs::read_to_string(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../assets/fields/rebuilt-2026.toml"
    ))
    .expect("read rebuilt-2026.toml");
    let field = Arc::new(parse_game_pack(&toml).expect("pack parses"));
    let center = Point2d::new(8.4, 4.03);
    let start = Point2d::new(center.x_m - 0.85, center.y_m);
    for explicit in [false, true] {
        let mut cfg = config(field.clone(), Point2d::new(10.8, 4.03));
        cfg.obstacle_margin_m = 0.1;
        cfg.custom_obstacles = vec![Obstacle {
            id: "obstacle".into(),
            shape: Shape::Circle {
                center,
                radius_m: 1.45,
            },
            alliance: Alliance::Neutral,
            note: None,
        }];
        cfg.robot_footprint = explicit.then(|| rectangle(0.44, 0.44));
        cfg.robot_radius_m = cfg
            .robot_footprint
            .as_ref()
            .map_or(0.62, |fp| fp.circumradius_m());
        let route = Replanner::plan_route_cached(&cfg, start, None)
            .unwrap_or_else(|| panic!("footprint {explicit}: a route leaves the circle"));
        let nearest = (0..=2000)
            .map(|i| {
                let p = route
                    .sample(route.duration_s() * i as f64 / 2000.0)
                    .position;
                (p.x_m - center.x_m).hypot(p.y_m - center.y_m)
            })
            .fold(f64::INFINITY, f64::min);
        assert!(
            nearest >= 0.6 - 1e-3,
            "footprint {explicit}: the center comes within {nearest:.3} m of the circle's center"
        );
    }
}

const AVOID_ZONE: &str = "[[regions]]\nid=\"avoid\"\nshape=\"rectangle\"\nminM=[4.0,4.0]\nmaxM=[6.0,6.0]\neffect=\"avoid\"";

/// the pack's avoid zone, [`AVOID_ZONE`]
fn avoid_zone_shape() -> Shape {
    Shape::Rectangle {
        min: Point2d::new(4.0, 4.0),
        max: Point2d::new(6.0, 6.0),
    }
}

/// how far the robot reaches into `shape` at each of `samples` + 1 poses of
/// `route`, measured as the shortest axis-aligned move apart: the footprint
/// in these tests is a square held at heading 0
fn rectangle_depths(cfg: &ReplannerConfig, route: &Trajectory, samples: usize) -> Vec<f64> {
    let Shape::Rectangle { min, max } = avoid_zone_shape() else {
        unreachable!()
    };
    let fp = cfg.robot_footprint.as_ref().expect("a footprint");
    let (lo_x, hi_x, lo_y, hi_y) = fp.effective_vertices().iter().fold(
        (f64::MAX, f64::MIN, f64::MAX, f64::MIN),
        |(a, b, c, d), p| (a.min(p.x_m), b.max(p.x_m), c.min(p.y_m), d.max(p.y_m)),
    );
    (0..=samples)
        .map(|i| {
            let state = route.sample(route.duration_s() * i as f64 / samples as f64);
            let p = state.position;
            let x = (p.x_m + hi_x).min(max.x_m) - (p.x_m + lo_x).max(min.x_m);
            let y = (p.y_m + hi_y).min(max.y_m) - (p.y_m + lo_y).max(min.y_m);
            x.min(y).max(0.0)
        })
        .collect()
}

/// whether `route` leaves the zone once and never touches it again
fn leaves_once(cfg: &ReplannerConfig, route: &Trajectory) -> bool {
    let shape = avoid_zone_shape();
    let mut exited = false;
    for i in 0..=2000 {
        let state = route.sample(route.duration_s() * i as f64 / 2000.0);
        let contact = collides(cfg, state.position, state.target_heading_rad, &shape);
        if exited && contact {
            return false;
        }
        exited |= !contact;
    }
    exited
}

/// A footprint robot starting inside the avoid zone, on for the route as a
/// pack avoid zone or authored as a custom avoid region, on a leg whose
/// rotation target falls partway along: the turn that target asks for, made
/// while the robot is still inside, would press the outline deeper into the
/// zone. Every such leg plans, leaves the zone once, turns and ends on the
/// target's heading, as a leg turning to a heading at its end does.
#[test]
fn a_leg_with_a_rotation_target_partway_leaves_an_avoid_zone_it_starts_inside() {
    let zone = avoid_zone_shape();
    let mut failures = Vec::new();
    let starts = [(5.0, 5.0), (4.5, 5.0), (4.2, 4.2), (5.8, 5.0), (5.0, 4.6)];
    let goals = [(8.0, 5.0), (5.0, 8.0), (2.0, 5.0), (5.0, 2.0), (8.0, 8.0)];
    for pack_zone in [true, false] {
        for size in [(0.3, 0.15), (0.445, 0.445)] {
            for alpha in [f64::INFINITY, 25.0] {
                for at_fraction in [0.1, 0.25, 0.5, 0.75] {
                    for angle_rad in [1.2, std::f64::consts::FRAC_PI_2, 3.0, -2.5] {
                        for (start, goal) in starts
                            .iter()
                            .flat_map(|s| goals.iter().map(move |g| (*s, *g)))
                        {
                            let (start, goal) =
                                (Point2d::new(start.0, start.1), Point2d::new(goal.0, goal.1));
                            let mut cfg =
                                config(pack(if pack_zone { AVOID_ZONE } else { "" }), goal);
                            if pack_zone {
                                cfg.avoid_zone_mask = 1;
                            } else {
                                cfg.custom_obstacles.push(Obstacle {
                                    id: "avoid".into(),
                                    shape: zone.clone(),
                                    alliance: Alliance::Neutral,
                                    note: None,
                                });
                            }
                            cfg.robot_footprint = Some(rectangle(size.0, size.1));
                            cfg.robot_radius_m = rectangle(size.0, size.1).circumradius_m();
                            let mut heading =
                                HeadingSpec::hold(0.0).with_max_angular_acceleration(alpha);
                            heading.keyframes.push(RotationKeyframe {
                                at_fraction,
                                angle_rad,
                                max_turn_rate_rad_s: None,
                                max_turn_acceleration_rad_s2: None,
                            });
                            cfg.heading = heading;
                            let context = format!(
                                "pack zone {pack_zone}, footprint {size:?}, alpha {alpha}, \
                                 target {angle_rad} at {at_fraction}, start {start:?}, \
                                 goal {goal:?}"
                            );
                            let Some(route) = Replanner::plan_route(&cfg, start) else {
                                failures.push(format!("{context}: no route"));
                                continue;
                            };
                            let end = route.sample(route.duration_s()).target_heading_rad;
                            if tempo_core::field::wrap_pi(end - angle_rad).abs() > 1e-6 {
                                failures.push(format!("{context}: the leg ends on {end} rad"));
                            }
                            if !leaves_once(&cfg, &route) {
                                failures.push(format!("{context}: the leg does not leave once"));
                            }
                        }
                    }
                }
            }
        }
    }
    assert!(
        failures.is_empty(),
        "{} failures:\n{}",
        failures.len(),
        failures.join("\n")
    );
}

/// A robot leaving the avoid zone with two rotation targets on the way out,
/// both of which the escape passes before the robot stands clear, reaches
/// each heading in turn after it leaves.
#[test]
fn every_rotation_target_an_avoid_zone_escape_passes_is_still_reached() {
    let zone = avoid_zone_shape();
    for pack_zone in [true, false] {
        let mut cfg = config(
            pack(if pack_zone { AVOID_ZONE } else { "" }),
            Point2d::new(8.0, 5.0),
        );
        if pack_zone {
            cfg.avoid_zone_mask = 1;
        } else {
            cfg.custom_obstacles.push(Obstacle {
                id: "avoid".into(),
                shape: zone.clone(),
                alliance: Alliance::Neutral,
                note: None,
            });
        }
        cfg.robot_footprint = Some(rectangle(0.3, 0.15));
        cfg.robot_radius_m = rectangle(0.3, 0.15).circumradius_m();
        let mut heading = HeadingSpec::hold(0.0);
        for (at_fraction, angle_rad) in [(0.1, 1.2), (0.25, -1.2)] {
            heading.keyframes.push(RotationKeyframe {
                at_fraction,
                angle_rad,
                max_turn_rate_rad_s: None,
                max_turn_acceleration_rad_s2: None,
            });
        }
        cfg.heading = heading;
        let route = Replanner::plan_route(&cfg, Point2d::new(4.5, 5.0))
            .unwrap_or_else(|| panic!("pack zone {pack_zone}: no route"));
        assert!(
            leaves_once(&cfg, &route),
            "pack zone {pack_zone}: leaves once"
        );
        let mut reached = Vec::new();
        for i in 0..=2000 {
            let state = route.sample(route.duration_s() * i as f64 / 2000.0);
            for target in [1.2, -1.2] {
                if (state.target_heading_rad - target).abs() < 1e-3
                    && reached.last() != Some(&target)
                {
                    reached.push(target);
                }
            }
        }
        assert_eq!(
            reached,
            vec![1.2, -1.2],
            "pack zone {pack_zone}: headings reached in turn"
        );
    }
}

#[test]
fn one_cache_serves_starts_inside_and_outside_a_pack_avoid_zone() {
    let inside = Point2d::new(5.0, 5.0);
    let outside = Point2d::new(2.0, 5.0);
    for explicit in [false, true] {
        let mut cfg = config(pack(AVOID_ZONE), Point2d::new(8.0, 5.0));
        cfg.avoid_zone_mask = 1;
        cfg.robot_footprint = explicit.then(|| rectangle(0.2, 0.2));
        if let Some(fp) = &cfg.robot_footprint {
            cfg.robot_radius_m = fp.circumradius_m();
        }
        let shape = avoid_zone_shape();
        for order in [[inside, outside], [outside, inside]] {
            let cache = PlanGraphCache::new();
            for start in order {
                let route = Replanner::plan_route_cached(&cfg, start, Some(&cache))
                    .unwrap_or_else(|| panic!("explicit={explicit}, start={start:?} plans"));
                if start == outside {
                    for i in 0..=2000 {
                        let state = route.sample(route.duration_s() * i as f64 / 2000.0);
                        assert!(
                            !collides(&cfg, state.position, state.target_heading_rad, &shape),
                            "explicit={explicit}, order={order:?}: the outside start stays clear \
                             of the zone, sample {i} at {:?}",
                            state.position
                        );
                    }
                } else {
                    assert!(
                        leaves_once(&cfg, &route),
                        "explicit={explicit}, order={order:?}"
                    );
                }
            }
        }
    }
}

#[test]
fn a_footprint_touching_a_pack_avoid_zone_leaves_it_no_deeper() {
    // the center stands 5 cm outside the zone and the 0.2 m half-width square
    // overlaps it by 0.15 m
    let start = Point2d::new(3.95, 5.0);
    for goal in [
        Point2d::new(2.0, 5.0),
        Point2d::new(3.95, 8.0),
        Point2d::new(8.0, 5.0),
    ] {
        let mut cfg = config(pack(AVOID_ZONE), goal);
        cfg.avoid_zone_mask = 1;
        cfg.robot_footprint = Some(rectangle(0.2, 0.2));
        cfg.robot_radius_m = cfg.robot_footprint.as_ref().unwrap().circumradius_m();
        let route = Replanner::plan_route(&cfg, start)
            .unwrap_or_else(|| panic!("goal={goal:?}: a touching start plans"));
        let depths = rectangle_depths(&cfg, &route, 4000);
        let first = depths[0];
        assert!(
            first > 0.1,
            "goal={goal:?}: the start overlaps the zone ({first})"
        );
        let deepest = depths.iter().cloned().fold(0.0, f64::max);
        assert!(
            deepest <= first + 1e-3,
            "goal={goal:?}: the route reaches {deepest} into the zone, deeper than its start's {first}"
        );
        assert!(
            *depths.last().unwrap() == 0.0,
            "goal={goal:?}: the route ends clear of the zone"
        );
    }
}

#[test]
fn a_turning_leg_starting_inside_a_pack_avoid_zone_leaves_it() {
    // the robot starts facing away from travel and turns to face it
    for goal in [Point2d::new(8.0, 5.0), Point2d::new(5.0, 8.0)] {
        let mut cfg = config(pack(AVOID_ZONE), goal);
        cfg.avoid_zone_mask = 1;
        cfg.robot_footprint = Some(rectangle(0.3, 0.15));
        cfg.robot_radius_m = cfg.robot_footprint.as_ref().unwrap().circumradius_m();
        cfg.heading = HeadingSpec::face_travel(std::f64::consts::PI);
        let route = Replanner::plan_route(&cfg, Point2d::new(5.0, 5.0)).unwrap_or_else(|| {
            panic!("goal={goal:?}: a turning leg starting inside the zone plans")
        });
        let turned = (route.sample(0.0).target_heading_rad
            - route.sample(route.duration_s()).target_heading_rad)
            .abs();
        assert!(turned > 0.5, "goal={goal:?}: the leg turns ({turned} rad)");
        assert!(leaves_once(&cfg, &route), "goal={goal:?}");
    }
}

#[test]
fn a_replan_from_inside_a_pack_avoid_zone_drives_out_of_it() {
    let mut cfg = config(pack(AVOID_ZONE), Point2d::new(8.0, 5.0));
    cfg.avoid_zone_mask = 1;
    cfg.settings = ReplanSettings {
        enabled: true,
        min_interval_s: 0.0,
        async_replan: false,
        ..ReplanSettings::default()
    };
    let start = Point2d::new(2.0, 5.0);
    let route = Replanner::plan_route(&cfg, start).expect("the route plans around the zone");
    let follower = make_follower(FollowerKind::Trajectory, route, cfg.gains, 0.0);
    let mut replanner = Replanner::new(follower, cfg.clone(), 0.0);
    replanner.tick(Pose2d::new(2.0, 5.0, 0.0), 0.0);
    // the robot is pushed into the zone mid-leg
    replanner.tick(Pose2d::new(4.6, 5.0, 0.0), 0.5);
    assert!(
        !replanner.replan_failed(),
        "the replan from inside the zone found a route"
    );
    assert!(replanner.replans_completed() >= 1, "a replan installed");
    let replanned = replanner.follower_trajectory().clone();
    let first = replanned.sample(0.0).position;
    assert!(
        (first.x_m - 4.6).abs() < 0.3 && (first.y_m - 5.0).abs() < 0.3,
        "the replan starts at the pushed pose, not {first:?}"
    );
    assert!(leaves_once(&cfg, &replanned));
}

#[test]
fn a_pack_avoid_zone_still_refuses_a_target_and_obstacles_a_start() {
    // a target inside the zone has no route, from outside it or from inside
    for start in [Point2d::new(2.0, 5.0), Point2d::new(4.5, 4.5)] {
        let mut cfg = config(pack(AVOID_ZONE), Point2d::new(5.0, 5.0));
        cfg.avoid_zone_mask = 1;
        assert!(Replanner::plan_route(&cfg, start).is_none(), "{start:?}");
        cfg.avoid_zone_mask = 0;
        assert!(Replanner::plan_route(&cfg, start).is_some(), "{start:?}");
    }
    // a start inside a physical obstacle has no route
    let solid = "[[obstacles]]\nid=\"solid\"\nshape=\"rectangle\"\nminM=[4.0,4.0]\nmaxM=[6.0,6.0]";
    let cfg = config(pack(solid), Point2d::new(8.0, 5.0));
    assert!(Replanner::plan_route(&cfg, Point2d::new(5.0, 5.0)).is_none());
    assert!(Replanner::plan_route(&cfg, Point2d::new(2.0, 5.0)).is_some());
}

#[test]
fn custom_region_escape_prefix_does_not_disable_later_avoidance() {
    let mut cfg = config(pack(""), Point2d::new(5.0, 8.0));
    cfg.custom_obstacles.push(Obstacle {
        id: "avoid".into(),
        shape: Shape::Rectangle {
            min: Point2d::new(4.0, 4.0),
            max: Point2d::new(6.0, 6.0),
        },
        alliance: Alliance::Neutral,
        note: None,
    });
    let clear_via = Point2d::new(6.21, 5.0);
    let clear_route =
        Replanner::plan_route(&cfg, clear_via).expect("clear departure around avoid region");
    let shape = &cfg.custom_obstacles[0].shape;
    for i in 0..=10000 {
        let state = clear_route.sample(clear_route.duration_s() * i as f64 / 10000.0);
        assert!(
            !collides(&cfg, state.position, state.target_heading_rad, shape),
            "clear-route control collides"
        );
    }
    cfg.via_points.push(clear_via);
    let route = Replanner::plan_route(&cfg, Point2d::new(5.0, 5.0))
        .expect("initial region escape is permitted");
    let mut exited = false;
    let mut depth: f64 = 0.0;
    let mut deepest = Point2d::new(0.0, 0.0);
    for i in 0..=10000 {
        let state = route.sample(route.duration_s() * i as f64 / 10000.0);
        let distance = circle_distance(state.position, shape);
        if exited && cfg.robot_radius_m - distance > depth {
            depth = cfg.robot_radius_m - distance;
            deepest = state.position;
        }
        exited |= distance > cfg.robot_radius_m + 1e-7;
    }
    assert!(
        depth <= 1e-7,
        "new contact depth={depth}, deepest={deepest:?}"
    );
}

#[test]
fn capped_face_travel_keeps_a_narrow_passage_available() {
    let obstacles="[[obstacles]]\nid=\"lower\"\nshape=\"rectangle\"\nminM=[4.0,0.0]\nmaxM=[8.0,4.85]\n[[obstacles]]\nid=\"upper\"\nshape=\"rectangle\"\nminM=[4.0,5.15]\nmaxM=[8.0,20.0]";
    for start_heading in [0.0, std::f64::consts::FRAC_PI_2] {
        let mut cfg = config(pack(obstacles), Point2d::new(10.0, 5.0));
        cfg.robot_footprint = Some(rectangle(0.45, 0.1));
        cfg.robot_radius_m = cfg.robot_footprint.as_ref().unwrap().circumradius_m();
        cfg.heading = HeadingSpec::face_travel(start_heading).with_max_angular_velocity(0.5);
        let start = Point2d::new(2.0, 5.0);
        let route = Replanner::plan_route(&cfg, start)
            .expect("the start has room to align before entering the narrow passage");
        assert!((route.arc_length_m() - 8.0).abs() < 1e-8);
        for i in 0..=10000 {
            let state = route.sample(route.duration_s() * i as f64 / 10000.0);
            assert!(
                cfg.pack.obstacles.iter().all(|o| !collides(
                    &cfg,
                    state.position,
                    state.target_heading_rad,
                    &o.shape
                )),
                "heading={start_heading}, sample={i}, state={state:?}"
            );
        }
    }
}

#[test]
fn seeded_authored_turns_preserve_rotated_extended_body_clearance() {
    let mut seed = 0x625a_8cc3_d018_946fu64;
    let mut unit = || {
        seed ^= seed << 13;
        seed ^= seed >> 7;
        seed ^= seed << 17;
        (seed >> 11) as f64 / (1u64 << 53) as f64
    };
    for case in 0..128 {
        let side = 0.4 + 2.0 * unit();
        let angle = std::f64::consts::TAU * unit();
        let (s, c) = angle.sin_cos();
        let point = |x: f64, y: f64| Point2d::new(10.0 + c * x - s * y, 10.0 + s * x + c * y);
        let mut fp = rectangle(0.15, 0.1);
        fp.extension.front_m = 0.05;
        fp.extension.left_m = 0.03;
        let mut field = (*pack("")).clone();
        field.obstacles.push(Obstacle {
            id: "block".into(),
            shape: Shape::Polygon {
                vertices: vec![
                    point(side + 0.205, side * 0.2),
                    point(side + 0.5, side * 0.2),
                    point(side + 0.5, side * 0.8),
                    point(side + 0.205, side * 0.8),
                ],
            },
            alliance: Alliance::Neutral,
            note: None,
        });
        let mut cfg = config(Arc::new(field), point(side, side));
        cfg.robot_radius_m = fp.circumradius_m();
        cfg.robot_footprint = Some(fp);
        cfg.heading = HeadingSpec::hold(angle);
        cfg.via_points.push(point(side, 0.0));
        let start = point(0.0, 0.0);
        for p in [start, cfg.via_points[0], cfg.end_position] {
            assert!(!collides(&cfg, p, angle, &cfg.pack.obstacles[0].shape));
        }
        let route =
            Replanner::plan_route(&cfg, start).expect("clear authored chords remain routable");
        for i in 0..=2000 {
            let state = route.sample(route.duration_s() * i as f64 / 2000.0);
            assert!(
                !collides(
                    &cfg,
                    state.position,
                    state.target_heading_rad,
                    &cfg.pack.obstacles[0].shape
                ),
                "case={case}, side={side}, angle={angle}, sample={i}, state={state:?}"
            );
        }
    }
}

#[test]
fn initial_heading_alignment_preserves_waypoint_receipts_and_stationary_motion() {
    let obstacles="[[obstacles]]\nid=\"lower\"\nshape=\"rectangle\"\nminM=[4.0,0.0]\nmaxM=[8.0,4.85]\n[[obstacles]]\nid=\"upper\"\nshape=\"rectangle\"\nminM=[4.0,5.15]\nmaxM=[8.0,20.0]";
    let mut cfg = config(pack(obstacles), Point2d::new(10.0, 5.0));
    cfg.robot_footprint = Some(rectangle(0.45, 0.1));
    cfg.robot_radius_m = cfg.robot_footprint.as_ref().unwrap().circumradius_m();
    cfg.heading = HeadingSpec::face_travel(0.0).with_max_angular_velocity(0.5);
    cfg.via_points.push(Point2d::new(6.0, 5.0));
    let start = Point2d::new(2.0, 5.0);
    let (aligned, aligned_times) =
        Replanner::plan_route_cached_with_waypoints(&cfg, start, None).unwrap();
    cfg.heading.start_heading_rad = std::f64::consts::FRAC_PI_2;
    let (turned, times) = Replanner::plan_route_cached_with_waypoints(&cfg, start, None).unwrap();
    let turn_time = std::f64::consts::PI;
    assert_eq!(times[0], 0.0);
    for (actual, expected) in times.iter().zip(&aligned_times).skip(1) {
        assert!((actual - expected - turn_time).abs() < 1e-8);
    }
    assert!((turned.duration_s() - aligned.duration_s() - turn_time).abs() < 1e-8);
    for i in 0..=1000 {
        let t = turn_time * i as f64 / 1000.0;
        let state = turned.sample(t);
        assert!(tempo_core::geometry::distance(state.position, start) < 1e-10);
        assert!(state.velocity.magnitude() < 1e-10);
        assert!(state.acceleration.magnitude() < 1e-10);
        assert!(state.arc_length_m.abs() < 1e-10);
        assert!((state.target_heading_rad - (std::f64::consts::FRAC_PI_2 - 0.5 * t)).abs() < 1e-9);
    }
    assert!(
        tempo_core::geometry::distance(turned.sample(times[1]).position, cfg.via_points[0]) < 1e-8
    );
    for offset in [0.0, 1e-5, 0.001, 0.01, 0.04, 0.1] {
        let query = Point2d::new(start.x_m + offset, start.y_m + 0.03);
        let expected = aligned.closest_arc(query.x_m, query.y_m);
        let actual = turned.closest_arc(query.x_m, query.y_m);
        assert!(
            (actual.0 - expected.0).abs() < 1e-10,
            "offset={offset}, actual={actual:?}, expected={expected:?}"
        );
        assert!((actual.1 - expected.1).abs() < 1e-10);
    }
}

#[test]
fn capped_face_travel_preserves_legal_initial_escape() {
    for custom in [false, true] {
        for start_heading in [0.0, std::f64::consts::FRAC_PI_2] {
            if !custom && start_heading != 0.0 {
                continue;
            }
            let mut cfg = config(pack(""), Point2d::new(9.0, 5.0));
            cfg.robot_footprint = Some(rectangle(0.3, 0.2));
            cfg.robot_radius_m = cfg.robot_footprint.as_ref().unwrap().circumradius_m();
            cfg.heading = HeadingSpec::face_travel(start_heading).with_max_angular_velocity(0.5);
            let obstacle = Obstacle {
                id: "escape".into(),
                shape: Shape::Rectangle {
                    min: Point2d::new(3.0, 4.0),
                    max: Point2d::new(if custom { 6.0 } else { 4.9 }, 6.0),
                },
                alliance: Alliance::Neutral,
                note: None,
            };
            if custom {
                cfg.custom_obstacles.push(obstacle);
            } else {
                Arc::make_mut(&mut cfg.pack).obstacles.push(obstacle);
            }
            let shape = &if custom {
                &cfg.custom_obstacles
            } else {
                &cfg.pack.obstacles
            }[0]
            .shape;
            let route = Replanner::plan_route(&cfg, Point2d::new(5.0, 5.0)).unwrap_or_else(|| {
                panic!("legal escape refused: custom={custom}, heading={start_heading}")
            });
            let mut exited = false;
            for i in 0..=4000 {
                let state = route.sample(route.duration_s() * i as f64 / 4000.0);
                let contact = collides(&cfg, state.position, state.target_heading_rad, shape);
                assert!(
                    !exited || !contact,
                    "escape reentered: custom={custom}, sample={i}"
                );
                exited |= !contact;
            }
            assert!(exited);
        }
    }
}

#[test]
fn capped_heading_narrow_passage_symmetry_matrix() {
    for quarter in 0..4 {
        let angle = quarter as f64 * std::f64::consts::FRAC_PI_2;
        let point = |x: f64, y: f64| {
            let (s, c) = angle.sin_cos();
            Point2d::new(10.0 + c * x - s * y, 10.0 + s * x + c * y)
        };
        for half_width in [0.1, 0.2] {
            let gap = half_width + 0.04;
            let mut field = (*pack("")).clone();
            for (id, low, high) in [("upper", gap, 8.0), ("lower", -8.0, -gap)] {
                field.obstacles.push(Obstacle {
                    id: id.into(),
                    shape: Shape::Polygon {
                        vertices: vec![
                            point(-3.0, low),
                            point(3.0, low),
                            point(3.0, high),
                            point(-3.0, high),
                        ],
                    },
                    alliance: Alliance::Neutral,
                    note: None,
                });
            }
            for cap in [0.2, 0.7, 2.0] {
                for sign in [-1.0, 1.0] {
                    let mut cfg = config(Arc::new(field.clone()), point(5.0, 0.0));
                    cfg.robot_footprint = Some(rectangle(0.45, half_width));
                    cfg.robot_radius_m = cfg.robot_footprint.as_ref().unwrap().circumradius_m();
                    cfg.heading =
                        HeadingSpec::face_travel(angle + sign * std::f64::consts::FRAC_PI_2)
                            .with_max_angular_velocity(cap);
                    let route = Replanner::plan_route(&cfg, point(-5.0, 0.0))
                        .expect("clear start supports alignment before the narrow passage");
                    assert!((route.arc_length_m() - 10.0).abs() < 1e-7);
                    for i in 0..=2000 {
                        let state = route.sample(route.duration_s() * i as f64 / 2000.0);
                        assert!(cfg.pack.obstacles.iter().all(|obstacle| !collides(
                            &cfg, state.position, state.target_heading_rad, &obstacle.shape
                        )), "quarter={quarter}, width={half_width}, cap={cap}, sign={sign}, sample={i}");
                    }
                }
            }
        }
    }
}

#[test]
fn capped_endpoint_contact_matrix_preserves_only_contiguous_contact() {
    for quarter in 0..4 {
        let angle = quarter as f64 * std::f64::consts::FRAC_PI_2;
        let point = |x: f64, y: f64| {
            let (s, c) = angle.sin_cos();
            Point2d::new(10.0 + c * x - s * y, 10.0 + s * x + c * y)
        };
        for custom in [false, true] {
            for shape_id in 0..3 {
                let right = if custom { 1.0 } else { -0.1 };
                let corners = vec![
                    point(-2.0, -1.0),
                    point(right, -1.0),
                    point(right, 1.0),
                    point(-2.0, 1.0),
                ];
                let shape = match shape_id {
                    0 => Shape::Rectangle {
                        min: Point2d::new(
                            corners.iter().map(|p| p.x_m).fold(f64::INFINITY, f64::min),
                            corners.iter().map(|p| p.y_m).fold(f64::INFINITY, f64::min),
                        ),
                        max: Point2d::new(
                            corners
                                .iter()
                                .map(|p| p.x_m)
                                .fold(f64::NEG_INFINITY, f64::max),
                            corners
                                .iter()
                                .map(|p| p.y_m)
                                .fold(f64::NEG_INFINITY, f64::max),
                        ),
                    },
                    1 => Shape::Polygon { vertices: corners },
                    _ => Shape::Circle {
                        center: point(right - 1.0, 0.0),
                        radius_m: 1.0,
                    },
                };
                for reverse in [false, true] {
                    for cap in [0.3, 1.2] {
                        let mut cfg = config(pack(""), point(if reverse { 0.0 } else { 4.0 }, 0.0));
                        cfg.robot_footprint = Some(rectangle(0.3, 0.2));
                        cfg.robot_radius_m = cfg.robot_footprint.as_ref().unwrap().circumradius_m();
                        cfg.heading = HeadingSpec::face_travel(
                            angle + if reverse { std::f64::consts::PI } else { 0.0 },
                        )
                        .with_max_angular_velocity(cap);
                        let obstacle = Obstacle {
                            id: "contact".into(),
                            shape: shape.clone(),
                            alliance: Alliance::Neutral,
                            note: None,
                        };
                        if custom {
                            cfg.custom_obstacles.push(obstacle);
                        } else {
                            Arc::make_mut(&mut cfg.pack).obstacles.push(obstacle);
                        }
                        let start = point(if reverse { 4.0 } else { 0.0 }, 0.0);
                        let route = Replanner::plan_route(&cfg, start);
                        if custom && reverse {
                            assert!(
                                route.is_none(),
                                "a target inside an explicit avoid region is invalid"
                            );
                            continue;
                        }
                        let route = route.unwrap_or_else(|| panic!("quarter={quarter}, custom={custom}, shape={shape_id}, reverse={reverse}, cap={cap}"));
                        let mut cleared = false;
                        for i in 0..=2000 {
                            let fraction = if reverse {
                                1.0 - i as f64 / 2000.0
                            } else {
                                i as f64 / 2000.0
                            };
                            let state = route.sample(route.duration_s() * fraction);
                            let contact =
                                collides(&cfg, state.position, state.target_heading_rad, &shape);
                            assert!(!cleared || !contact, "new contact: quarter={quarter}, custom={custom}, shape={shape_id}, reverse={reverse}, cap={cap}, sample={i}");
                            cleared |= !contact;
                        }
                        assert!(cleared);
                    }
                }
            }
        }
    }
}

#[test]
fn repeated_targets_preserve_the_moving_plan_and_waypoint_receipts() {
    let from = Point2d::new(2.0, 2.0);
    let first = Point2d::new(5.0, 2.0);
    let second = Point2d::new(5.0, 6.0);
    let end = Point2d::new(8.0, 6.0);
    let mut cfg = config(pack(""), end);
    cfg.via_points = vec![first, second];
    for stop in [false, true] {
        cfg.via_speed_caps = vec![if stop { 0.0 } else { f64::INFINITY }; 2];
        let (expected, times) =
            Replanner::plan_route_cached_with_waypoints(&cfg, from, None).unwrap();
        for duplicate in 0..=3 {
            let mut repeated = cfg.clone();
            let point = [from, first, second, end][duplicate];
            repeated.via_points.insert(duplicate.min(2), point);
            repeated.via_speed_caps.insert(
                duplicate.min(2),
                if duplicate == 1 && stop {
                    0.0
                } else {
                    f64::INFINITY
                },
            );
            let (actual, receipts) =
                Replanner::plan_route_cached_with_waypoints(&repeated, from, None).unwrap();
            assert_eq!(actual.duration_s(), expected.duration_s());
            let mut expected_times = times.clone();
            expected_times.insert(duplicate + 1, times[duplicate]);
            assert_eq!(receipts, expected_times);
            for i in 0..=100 {
                let t = expected.duration_s() * i as f64 / 100.0;
                assert_eq!(actual.sample(t), expected.sample(t));
            }
        }
    }
}

#[test]
fn repeated_endpoint_keeps_the_circle_detour_fit() {
    let from = Point2d::new(2.0, 10.0);
    let end = Point2d::new(18.0, 10.0);
    let mut cfg = config(
        pack(
            r#"
[[obstacles]]
id = "wall"
shape = "rectangle"
minM = [8.0, 5.0]
maxM = [10.0, 15.0]
"#,
        ),
        end,
    );
    cfg.robot_radius_m = 0.5;
    let expected = Replanner::plan_route(&cfg, from).unwrap();
    for point in [from, end] {
        cfg.via_points = vec![point];
        for caps in [vec![], vec![f64::INFINITY], vec![0.0]] {
            cfg.via_speed_caps = caps;
            let actual = Replanner::plan_route(&cfg, from).unwrap();
            assert_eq!(actual.duration_s(), expected.duration_s());
            for i in 0..=100 {
                let t = expected.duration_s() * i as f64 / 100.0;
                assert_eq!(actual.sample(t), expected.sample(t));
            }
        }
    }
    cfg.constraints.start_velocity_mps = 1.0;
    cfg.constraints.end_velocity_mps = 1.0;
    let cache = PlanGraphCache::deferring();
    for point in [from, end] {
        cfg.via_points = vec![point];
        for cap in [f64::INFINITY, 0.0, f64::INFINITY] {
            cfg.via_speed_caps = vec![cap];
            let expected = Replanner::plan_route(&cfg, from).unwrap();
            let (actual, _) =
                Replanner::plan_route_cached_with_waypoints(&cfg, from, Some(&cache)).unwrap();
            assert_eq!(actual.duration_s(), expected.duration_s());
            for i in 0..=100 {
                let t = expected.duration_s() * i as f64 / 100.0;
                assert_eq!(actual.sample(t), expected.sample(t));
            }
            if cap == 0.0 {
                let at = if point == from {
                    0.0
                } else {
                    actual.duration_s()
                };
                assert_eq!(actual.sample(at).velocity.magnitude(), 0.0);
            }
        }
    }
}

/// How far `p` stands inside [`avoid_zone_shape`], from its nearest edge;
/// zero outside. The zone stands clear of every wall, so its whole outline
/// is its way out.
fn zone_exit_depth(p: Point2d) -> f64 {
    let Shape::Rectangle { min, max } = avoid_zone_shape() else {
        unreachable!()
    };
    (p.x_m - min.x_m)
        .min(max.x_m - p.x_m)
        .min(p.y_m - min.y_m)
        .min(max.y_m - p.y_m)
        .max(0.0)
}

/// A footprint or point robot starting inside the avoid zone, on for the
/// route as a pack avoid zone or authored as a custom avoid region, turning
/// as it leaves: an explicit keyframe at the goal, one partway along, and
/// face-travel under a turn-rate cap. Each turn goes through the turning
/// certificate, which exempts the zone while the robot stands inside it as
/// it does for a custom region. Every leg plans, leaves the zone once and
/// never comes back in, and its center draws no farther from the zone's
/// outline than the start by more than the escape's rise (0.25 m, at most
/// half the start's depth), so the start 0.5 m in does not cross the middle.
#[test]
fn a_turning_leg_leaves_an_avoid_zone_it_starts_inside() {
    let zone = avoid_zone_shape();
    let mut failures = Vec::new();
    let keyframe = |at_fraction: f64, angle_rad: f64| {
        let mut heading = HeadingSpec::hold(0.0);
        heading.keyframes.push(RotationKeyframe {
            at_fraction,
            angle_rad,
            max_turn_rate_rad_s: None,
            max_turn_acceleration_rad_s2: None,
        });
        heading
    };
    let headings = [
        (
            "keyframe pi/2 at the goal",
            keyframe(1.0, std::f64::consts::FRAC_PI_2),
        ),
        ("keyframe 1.2 halfway", keyframe(0.5, 1.2)),
        (
            "face travel capped at 2 rad/s",
            HeadingSpec::face_travel(std::f64::consts::PI).with_max_angular_velocity(2.0),
        ),
    ];
    let legs = [
        ((5.0, 5.0), (8.0, 5.0)),
        ((5.0, 5.0), (5.0, 8.0)),
        ((4.5, 5.0), (8.0, 5.0)),
    ];
    for pack_zone in [true, false] {
        for explicit in [true, false] {
            for (name, heading) in &headings {
                for (start, goal) in legs {
                    let (start, goal) =
                        (Point2d::new(start.0, start.1), Point2d::new(goal.0, goal.1));
                    let mut cfg = config(pack(if pack_zone { AVOID_ZONE } else { "" }), goal);
                    if pack_zone {
                        cfg.avoid_zone_mask = 1;
                    } else {
                        cfg.custom_obstacles.push(Obstacle {
                            id: "avoid".into(),
                            shape: zone.clone(),
                            alliance: Alliance::Neutral,
                            note: None,
                        });
                    }
                    cfg.robot_footprint = explicit.then(|| rectangle(0.3, 0.15));
                    if let Some(fp) = &cfg.robot_footprint {
                        cfg.robot_radius_m = fp.circumradius_m();
                    }
                    cfg.heading = heading.clone();
                    let context = format!(
                        "pack zone {pack_zone}, footprint {explicit}, {name}, \
                         start {start:?}, goal {goal:?}"
                    );
                    let Some(route) = Replanner::plan_route(&cfg, start) else {
                        failures.push(format!("{context}: no route"));
                        continue;
                    };
                    let turned = tempo_core::field::wrap_pi(
                        route.sample(0.0).target_heading_rad
                            - route.sample(route.duration_s()).target_heading_rad,
                    )
                    .abs();
                    if turned <= 0.5 {
                        failures.push(format!("{context}: the leg turns {turned} rad"));
                    }
                    if !leaves_once(&cfg, &route) {
                        failures.push(format!("{context}: the leg does not leave once"));
                    }
                    let from = zone_exit_depth(start);
                    let floor = from + (0.5 * from).min(0.25) + 1e-3;
                    let deepest = (0..=2000)
                        .map(|i| {
                            zone_exit_depth(
                                route
                                    .sample(route.duration_s() * i as f64 / 2000.0)
                                    .position,
                            )
                        })
                        .fold(0.0, f64::max);
                    if deepest > floor {
                        failures.push(format!(
                            "{context}: the center stands {deepest:.3} m inside, \
                             the start {from:.3} m"
                        ));
                    }
                }
            }
        }
    }
    assert!(failures.is_empty(), "{}", failures.join("\n"));
}
