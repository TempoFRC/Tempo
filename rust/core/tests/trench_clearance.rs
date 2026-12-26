#![allow(clippy::disallowed_methods)]

use std::sync::Arc;

use tempo_core::field::{
    parse_game_pack, Alliance, GamePack, Point2d, RobotExtension, RobotFootprint,
};
use tempo_core::follower::{FollowerGains, FollowerKind};
use tempo_core::geometry::{distance, point_in_shape, segment_crosses_shape};
use tempo_core::pathfinding::{bake_plan_graph, find_path_with_footprint_cached, PlanGraphCache};
use tempo_core::replanner::{ReplanSettings, Replanner, ReplannerConfig};
use tempo_core::rotation::HeadingSpec;
use tempo_core::spline::SegmentMode;
use tempo_core::trajectory::TrajectoryConstraints;
use tempo_core::traversal::{Crossing, CrossingTarget};
use tempo_core::visibility_graph::SweepHeading;

fn rebuilt() -> Arc<GamePack> {
    let toml = std::fs::read_to_string(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../assets/fields/rebuilt-2026.toml"
    ))
    .unwrap();
    Arc::new(parse_game_pack(&toml).unwrap())
}

fn footprint(bumper_inches: f64) -> RobotFootprint {
    let half = (15.0 + bumper_inches) * 0.0254;
    square_footprint(half)
}

fn square_footprint(half: f64) -> RobotFootprint {
    RobotFootprint::new(
        vec![
            Point2d::new(-half, -half),
            Point2d::new(half, -half),
            Point2d::new(half, half),
            Point2d::new(-half, half),
        ],
        RobotExtension::none(),
    )
    .unwrap()
}

fn config(pack: Arc<GamePack>, alliance: Alliance, goal: Point2d) -> ReplannerConfig {
    let footprint = footprint(3.25);
    ReplannerConfig {
        avoid_zone_mask: pack.default_avoid_mask(),
        pack,
        alliance,
        robot_radius_m: footprint.circumradius_m(),
        obstacle_margin_m: 0.0,
        robot_footprint: Some(footprint),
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
        end_position: goal,
        settings: ReplanSettings::default(),
        custom_obstacles: Vec::new(),
        keep_in: Vec::new(),
        cross_order: Vec::new(),
        terrain_cross_speed_mps: Vec::new(),
        follower_kind: FollowerKind::Trajectory,
        track_m: 0.0,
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
fn neutral_zone_avoidance_rejects_authored_targets_inside_the_zone() {
    let pack = rebuilt();
    let mut config = config(pack.clone(), Alliance::Blue, Point2d::new(5.614, 4.015));
    config.robot_footprint = Some(square_footprint(0.4));
    config.robot_radius_m = 0.4 * std::f64::consts::SQRT_2;
    config.constraints.max_velocity_mps = 4.5;
    config.constraints.max_acceleration_mps2 = 12.0;
    config.constraints.max_centripetal_mps2 = 8.1;
    config.custom_obstacles.push(tempo_core::field::Obstacle {
        id: "neutralZone".into(),
        alliance: Alliance::Neutral,
        note: None,
        shape: tempo_core::field::Shape::Rectangle {
            min: Point2d::new(5.2291, 0.0),
            max: Point2d::new(11.3119, 8.0693),
        },
    });
    config.via_points = vec![
        Point2d::new(2.126, 4.893),
        Point2d::new(1.628, 0.823),
        Point2d::new(5.614, 0.971),
    ];
    let start = Point2d::new(1.628, 7.098);
    let cache = PlanGraphCache::new();
    for cached in [None, Some(&cache), Some(&cache)] {
        assert!(Replanner::plan_route_cached(&config, start, cached).is_none());
        assert!(Replanner::plan_route_head_cached(&config, start, cached).is_none());
    }
    config.end_position = Point2d::new(2.0, 4.0);
    assert!(
        Replanner::plan_route(&config, start).is_none(),
        "A contained via cannot acquire an entry exemption"
    );
    config.via_points.pop();
    assert!(
        Replanner::plan_route(&config, start).is_some(),
        "Legal waypoints on the blue side still plan"
    );
}

#[test]
fn targeted_bump_crossing_keeps_moving_with_full_bumpers_on_either_alliance() {
    let pack = rebuilt();
    for alliance in [Alliance::Blue, Alliance::Red] {
        for required in [None, Some(0.5)] {
            for cap in [f64::INFINITY, 0.7] {
                let transform = |p| {
                    if alliance == Alliance::Blue {
                        p
                    } else {
                        mirror(&pack, p)
                    }
                };
                let start = transform(Point2d::new(15.477, 2.053));
                let goal = transform(Point2d::new(8.721, 3.801));
                let target = transform(Point2d::new(11.901, 2.519));
                let mut config = config(pack.clone(), alliance, goal);
                let index = pack.terrain_index_by_id("bumpLeft").unwrap();
                config.cross_order = vec![Crossing {
                    terrain_index: index as u32,
                    allowance_m: 0.0,
                    anchor: true,
                    target: Some(CrossingTarget::new(target, required)),
                }];
                config.terrain_cross_speed_mps = vec![f64::INFINITY; pack.terrain.len()];
                config.terrain_cross_speed_mps[index] = cap;
                let mask = pack
                    .terrain_indices_by_id("bumpLeft")
                    .into_iter()
                    .fold(0, |mask, i| mask | 1u64 << i);
                let (hard, _) = pack.planning_sets(alliance, config.avoid_zone_mask, mask);
                let mut clear = vec![false; hard.len()];
                let crossed = pack
                    .terrain
                    .iter()
                    .find(|t| point_in_shape(target, &t.obstacle.shape))
                    .unwrap();
                let trajectory = Replanner::plan_route(&config, start).unwrap();
                let cached =
                    Replanner::plan_route_cached(&config, start, Some(&PlanGraphCache::new()))
                        .unwrap();
                assert_eq!(trajectory.duration_s(), cached.duration_s());
                let mut nearest = f64::INFINITY;
                let footprint = config.robot_footprint.as_ref().unwrap();
                let mut polygon = footprint.vertices.clone();
                let (min, max) = pack.coordinate_bounds();
                for i in 0..=4000 {
                    let now = trajectory.duration_s() * i as f64 / 4000.0;
                    let state = trajectory.sample(now);
                    assert_eq!(state.position, cached.sample(now).position);
                    nearest = nearest.min(distance(state.position, target));
                    if state.arc_length_m > 0.25
                        && trajectory.arc_length_m() - state.arc_length_m > 0.25
                    {
                        assert!(
                            state.velocity.magnitude() > 0.1,
                            "automatic stop at {state:?}"
                        );
                    }
                    if point_in_shape(state.position, &crossed.obstacle.shape) {
                        assert!(state.velocity.magnitude() <= cap + 1e-8);
                        assert!((state.target_heading_rad - required.unwrap_or(0.0)).abs() < 1e-8);
                    }
                    let (s, c) = state.target_heading_rad.sin_cos();
                    for (p, v) in polygon.iter_mut().zip(&footprint.vertices) {
                        *p = Point2d::new(
                            state.position.x_m + c * v.x_m - s * v.y_m,
                            state.position.y_m + s * v.x_m + c * v.y_m,
                        );
                        assert!(
                            p.x_m >= min.x_m
                                && p.x_m <= max.x_m
                                && p.y_m >= min.y_m
                                && p.y_m <= max.y_m
                        );
                    }
                    for (index, obstacle) in hard.iter().enumerate() {
                        let edge_contact = (0..polygon.len()).any(|j| {
                            point_in_shape(polygon[j], &obstacle.shape)
                                || segment_crosses_shape(
                                    polygon[j],
                                    polygon[(j + 1) % polygon.len()],
                                    &obstacle.shape,
                                )
                        });
                        let witness = match &obstacle.shape {
                            tempo_core::field::Shape::Rectangle { min, .. } => *min,
                            tempo_core::field::Shape::Circle { center, .. } => *center,
                            tempo_core::field::Shape::Polygon { vertices } => vertices[0],
                        };
                        let contact = edge_contact
                            || point_in_shape(
                                witness,
                                &tempo_core::field::Shape::Polygon {
                                    vertices: polygon.clone(),
                                },
                            );
                        // the supplied start overlaps the depot. It may leave
                        // that initial contact but cannot enter it again.
                        assert!(
                            !contact || !clear[index],
                            "bumper enters {} at {:?}",
                            obstacle.id,
                            state.position
                        );
                        clear[index] |= !contact;
                    }
                }
                assert!(nearest < 0.005, "target miss: {nearest}");
                assert!(clear.into_iter().all(|escaped| escaped));
            }
        }
    }
}

fn mirror(pack: &GamePack, point: Point2d) -> Point2d {
    Point2d::new(pack.length_m - point.x_m, pack.width_m - point.y_m)
}

fn blue_trench_cap_bounds(pack: &GamePack, id: &str) -> (Point2d, Point2d) {
    let cap = pack
        .obstacles
        .iter()
        .find(|obstacle| obstacle.id == id && obstacle.alliance == Alliance::Blue)
        .expect("the bundled field has the named blue trench cap");
    match &cap.shape {
        tempo_core::field::Shape::Rectangle { min, max } => (*min, *max),
        _ => panic!("the bundled trench cap must be rectangular"),
    }
}

fn assert_nearby_route(config: &ReplannerConfig, start: Point2d, max_distance_m: f64) {
    let cache = PlanGraphCache::new();
    let baked = PlanGraphCache::new();
    bake_plan_graph(config, &baked);
    let mut expected = None;
    for cache in [None, Some(&cache), Some(&cache), Some(&baked)] {
        let path = find_path_with_footprint_cached(
            &config.pack,
            start,
            config.end_position,
            config.alliance,
            config.robot_radius_m,
            config.avoid_zone_mask,
            0,
            &[],
            &config.keep_in,
            config.robot_footprint.as_ref(),
            &SweepHeading::Hold(config.heading.start_heading_rad),
            cache,
        )
        .expect("the bumper outline fits through the trench");
        assert!(
            path.total_distance_m < max_distance_m,
            "detour is {} m through {:?}",
            path.total_distance_m,
            path.waypoints
        );
        if let Some(ref waypoints) = expected {
            assert_eq!(&path.waypoints, waypoints);
        } else {
            expected = Some(path.waypoints);
        }
    }
}

fn assert_clear_trajectory(config: &ReplannerConfig, start: Point2d, max_distance_m: f64) {
    let trajectory = Replanner::plan_route(config, start).expect("trench route is driveable");
    let footprint = config.robot_footprint.as_ref().unwrap();
    let (min, max) = config.pack.coordinate_bounds();
    let (hard, _) = config
        .pack
        .planning_sets(config.alliance, config.avoid_zone_mask, 0);
    let mut length = 0.0;
    let mut previous = start;
    let mut polygon = vec![Point2d::new(0.0, 0.0); footprint.vertices.len()];
    for i in 0..=1000 {
        let state = trajectory.sample(trajectory.duration_s() * i as f64 / 1000.0);
        length += distance(previous, state.position);
        previous = state.position;
        let (s, c) = state.target_heading_rad.sin_cos();
        for (out, vertex) in polygon.iter_mut().zip(&footprint.vertices) {
            *out = Point2d::new(
                state.position.x_m + c * vertex.x_m - s * vertex.y_m,
                state.position.y_m + s * vertex.x_m + c * vertex.y_m,
            );
            assert!(
                out.x_m >= min.x_m
                    && out.x_m <= max.x_m
                    && out.y_m >= min.y_m
                    && out.y_m <= max.y_m,
                "bumper leaves the field at sample {i}: {out:?}"
            );
        }
        for obstacle in &hard {
            for index in 0..polygon.len() {
                assert!(
                    !point_in_shape(polygon[index], &obstacle.shape)
                        && !segment_crosses_shape(
                            polygon[index],
                            polygon[(index + 1) % polygon.len()],
                            &obstacle.shape,
                        ),
                    "bumper overlaps {} at sample {i}: {:?}",
                    obstacle.id,
                    state.position
                );
            }
        }
    }
    assert!(distance(previous, config.end_position) < 1e-9);
    assert!(length < max_distance_m, "trajectory detour is {length} m");
}

#[test]
fn swerve_leaves_either_right_trench_through_the_nearby_corner() {
    let pack = rebuilt();
    for alliance in [Alliance::Blue, Alliance::Red] {
        let mut start = Point2d::new(4.522, 0.658);
        let mut goal = Point2d::new(6.125, 2.682);
        if alliance == Alliance::Red {
            start = mirror(&pack, start);
            goal = mirror(&pack, goal);
        }
        let config = config(pack.clone(), alliance, goal);
        assert_nearby_route(&config, start, 4.0);
        assert_clear_trajectory(&config, start, 4.0);
    }
}

#[test]
fn swerve_between_right_trenches_does_not_zigzag_across_the_field() {
    let pack = rebuilt();
    let blue = Point2d::new(4.522, 0.658);
    let red = mirror(&pack, blue);
    for (alliance, start, goal) in [(Alliance::Blue, blue, red), (Alliance::Red, red, blue)] {
        let config = config(pack.clone(), alliance, goal);
        assert_nearby_route(&config, start, 12.0);
        assert_clear_trajectory(&config, start, 12.0);
    }
}

#[test]
fn automatic_trench_corners_do_not_bow_toward_field_walls() {
    let pack = rebuilt();
    let (cap_min, _) = blue_trench_cap_bounds(&pack, "trenchRight");
    let (field_min, _) = pack.coordinate_bounds();
    // the 2 cm envelope is measured from corridor-centered endpoints.
    let blue = Point2d::new(4.522, (field_min.y_m + cap_min.y_m) * 0.5);
    for alliance in [Alliance::Blue, Alliance::Red] {
        for end in [Point2d::new(6.125, 2.682), mirror(&pack, blue)] {
            let (start, goal) = if alliance == Alliance::Blue {
                (blue, end)
            } else {
                (mirror(&pack, blue), mirror(&pack, end))
            };
            let config = config(pack.clone(), alliance, goal);
            let trajectory = Replanner::plan_route(&config, start).unwrap();
            for i in 0..=1000 {
                let state = trajectory.sample(trajectory.duration_s() * i as f64 / 1000.0);
                assert!(
                    state.position.y_m >= start.y_m.min(goal.y_m) - 0.02
                        && state.position.y_m <= start.y_m.max(goal.y_m) + 0.02,
                    "automatic corner bows toward the wall: {:?}",
                    state.position
                );
            }
        }
    }
}

#[test]
fn endpoint_bumper_overlap_does_not_add_a_wave_in_the_trench() {
    let pack = rebuilt();
    let endpoints = [
        Point2d::new(1.647236514522822, 4.008761929460581),
        Point2d::new(6.048446576763485, 4.008761929460581),
    ];
    for alliance in [Alliance::Blue, Alliance::Red] {
        for reverse in [false, true] {
            for heading in [0.0, std::f64::consts::PI] {
                let transform = |p| {
                    if alliance == Alliance::Blue {
                        p
                    } else {
                        mirror(&pack, p)
                    }
                };
                let start = transform(endpoints[usize::from(reverse)]);
                let goal = transform(endpoints[usize::from(!reverse)]);
                let mut config = config(pack.clone(), alliance, goal);
                let body = square_footprint((13.0 + 3.25) * 0.0254);
                config.robot_radius_m = body.circumradius_m();
                config.robot_footprint = Some(body);
                config.heading = HeadingSpec::hold(heading);
                config.constraints.max_velocity_mps = 4.5;
                config.constraints.max_centripetal_mps2 = 8.1;
                let (hard, _) = pack.planning_sets(alliance, config.avoid_zone_mask, 0);
                let body = config.robot_footprint.as_ref().unwrap();
                let (field_min, field_max) = pack.coordinate_bounds();
                let cache = PlanGraphCache::new();
                let mut expected: Option<tempo_core::trajectory::Trajectory> = None;
                for cached in [None, Some(&cache), Some(&cache)] {
                    let (trajectory, times) =
                        Replanner::plan_route_cached_with_waypoints(&config, start, cached)
                            .unwrap();
                    assert_eq!(times, [0.0, trajectory.duration_s()]);
                    assert!(distance(trajectory.sample(0.0).position, start) < 1e-10);
                    assert!(distance(trajectory.sample(times[1]).position, goal) < 1e-10);
                    let mut min_y = f64::INFINITY;
                    let mut previous_y = transform(start).y_m;
                    let mut rising = false;
                    let mut escaped = vec![false; hard.len()];
                    let mut polygon = body.vertices.clone();
                    for i in 0..=4000 {
                        let time = trajectory.duration_s() * i as f64 / 4000.0;
                        let state = trajectory.sample(time);
                        let p = transform(state.position);
                        if (4.05..=5.26).contains(&p.x_m) && p.y_m < 1.3 {
                            min_y = min_y.min(p.y_m);
                        }
                        assert!(
                            !rising || p.y_m >= previous_y - 1e-9,
                            "{alliance:?}, reverse={reverse}, heading={heading}: y reverses from {previous_y} to {}",
                            p.y_m
                        );
                        rising |= p.y_m > previous_y + 1e-9;
                        previous_y = p.y_m;
                        assert!((state.target_heading_rad - heading).abs() < 1e-10);
                        assert!(state.velocity.magnitude() <= 4.5 + 1e-8);
                        if let Some(ref previous) = expected {
                            assert_eq!(state, previous.sample(time));
                        }
                        let clearance = trajectory.sample(if reverse {
                            trajectory.duration_s() - time
                        } else {
                            time
                        });
                        let (s, c) = clearance.target_heading_rad.sin_cos();
                        for (p, v) in polygon.iter_mut().zip(&body.vertices) {
                            *p = Point2d::new(
                                clearance.position.x_m + c * v.x_m - s * v.y_m,
                                clearance.position.y_m + s * v.x_m + c * v.y_m,
                            );
                            assert!(p.x_m >= field_min.x_m && p.x_m <= field_max.x_m);
                            assert!(p.y_m >= field_min.y_m && p.y_m <= field_max.y_m);
                        }
                        for (index, obstacle) in hard.iter().enumerate() {
                            let contact = polygon.iter().enumerate().any(|(j, &p)| {
                                point_in_shape(p, &obstacle.shape)
                                    || segment_crosses_shape(
                                        p,
                                        polygon[(j + 1) % polygon.len()],
                                        &obstacle.shape,
                                    )
                            });
                            assert!(
                                !contact || !escaped[index],
                                "bumper enters {} after becoming clear at {:?}",
                                obstacle.id,
                                clearance.position
                            );
                            escaped[index] |= !contact;
                        }
                    }
                    assert!(min_y.is_finite(), "route must use the lower trench");
                    assert!(escaped.into_iter().all(|clear| clear));
                    expected = Some(trajectory);
                }
            }
        }
    }
}

#[test]
fn final_bumper_contact_does_not_add_a_wave_to_the_first_leg() {
    let pack = rebuilt();
    for half in [(13.0 + 3.25) * 0.0254, (15.0 + 3.25) * 0.0254] {
        for goal_x in [3.55, 3.63, 3.64, 3.6548060165975107] {
            let points = [
                Point2d::new(6.065605290456432, 4.017341286307055),
                Point2d::new(3.2344175311203323, 0.5255430497925313),
                Point2d::new(2.5223309128630707, 5.527308091286308),
                Point2d::new(goal_x, 6.290870850622407),
            ];
            for alliance in [Alliance::Blue, Alliance::Red] {
                let transform = |p| {
                    if alliance == Alliance::Blue {
                        p
                    } else {
                        mirror(&pack, p)
                    }
                };
                for reverse in [false, true] {
                    let mut authored = points.map(transform);
                    if reverse {
                        authored.reverse();
                    }
                    let mut config = config(pack.clone(), alliance, authored[3]);
                    let body = square_footprint(half);
                    config.robot_radius_m = body.circumradius_m();
                    config.robot_footprint = Some(body.clone());
                    config.constraints.max_velocity_mps = 4.5;
                    config.constraints.max_centripetal_mps2 = 8.1;
                    config.via_points = authored[1..3].to_vec();
                    config.heading = HeadingSpec::hold(0.0);
                    let cache = PlanGraphCache::new();
                    let mut expected = None;
                    for cached in [None, Some(&cache), Some(&cache)] {
                        let (trajectory, times) = Replanner::plan_route_cached_with_waypoints(
                            &config,
                            authored[0],
                            cached,
                        )
                        .unwrap();
                        assert_eq!(times.len(), 4);
                        assert_eq!(times[0], 0.0);
                        assert_eq!(times[3], trajectory.duration_s());
                        for (i, (&time, &point)) in times.iter().zip(&authored).enumerate() {
                            let state = trajectory.sample(time);
                            assert!(distance(state.position, point) < 1e-9);
                            if i == 1 || i == 2 {
                                assert!(state.velocity.magnitude() > 0.1);
                            }
                        }
                        let mut previous_y = points[0].y_m;
                        let mut rising = false;
                        for i in 0..=2000 {
                            let fraction = i as f64 / 2000.0;
                            let time = if reverse {
                                times[3] + (times[2] - times[3]) * fraction
                            } else {
                                times[1] * fraction
                            };
                            let p = transform(trajectory.sample(time).position);
                            assert!(
                                !rising || p.y_m >= previous_y - 1e-9,
                                "half={half}, goal_x={goal_x}, {alliance:?}, reverse={reverse}: first leg reverses from {previous_y} to {}",
                                p.y_m
                            );
                            rising |= p.y_m > previous_y + 1e-9;
                            previous_y = p.y_m;
                        }
                        let (hard, _) = pack.planning_sets(alliance, config.avoid_zone_mask, 0);
                        let (field_min, field_max) = pack.coordinate_bounds();
                        let mut escaped = vec![false; hard.len()];
                        let mut polygon = body.vertices.clone();
                        let mut samples = Vec::new();
                        for i in 0..=2000 {
                            let t = trajectory.duration_s() * i as f64 / 2000.0;
                            let state = trajectory.sample(if reverse { t } else { times[3] - t });
                            assert_eq!(state.target_heading_rad, 0.0);
                            assert!(state.velocity.magnitude() <= 4.5 + 1e-8);
                            for (p, v) in polygon.iter_mut().zip(&body.vertices) {
                                *p = Point2d::new(
                                    state.position.x_m + v.x_m,
                                    state.position.y_m + v.y_m,
                                );
                                assert!(p.x_m >= field_min.x_m && p.x_m <= field_max.x_m);
                                assert!(p.y_m >= field_min.y_m && p.y_m <= field_max.y_m);
                            }
                            for (index, obstacle) in hard.iter().enumerate() {
                                let contact = polygon.iter().enumerate().any(|(j, &p)| {
                                    point_in_shape(p, &obstacle.shape)
                                        || segment_crosses_shape(
                                            p,
                                            polygon[(j + 1) % polygon.len()],
                                            &obstacle.shape,
                                        )
                                });
                                assert!(
                                    !contact || !escaped[index],
                                    "new contact with {} at {:?}",
                                    obstacle.id,
                                    state.position
                                );
                                escaped[index] |= !contact;
                            }
                            samples.push(state);
                        }
                        assert!(escaped.into_iter().all(|clear| clear));
                        if let Some((previous_times, previous_samples)) = &expected {
                            assert_eq!(&times, previous_times);
                            assert_eq!(&samples, previous_samples);
                        }
                        expected = Some((times, samples));
                    }
                }
            }
        }
    }
}

#[test]
fn a_clear_bumper_cannot_enter_an_obstacle_on_an_endpoint_chord() {
    let pack = rebuilt();
    let half = (13.0 + 3.25) * 0.0254;
    let body = square_footprint(half);
    let (_, cap_max) = blue_trench_cap_bounds(&pack, "trenchLeft");
    // the starting bumper clears the cap by 0.25 mm.
    let start = Point2d::new(4.5364309701492544, cap_max.y_m + half + 0.00025);
    let goal = Point2d::new(2.99342723880597, 6.688466417910448);
    let path = find_path_with_footprint_cached(
        &pack,
        start,
        goal,
        Alliance::Blue,
        body.circumradius_m(),
        0,
        0,
        &[],
        &[],
        Some(&body),
        &SweepHeading::Hold(0.0),
        None,
    )
    .unwrap();
    let (hard, _) = pack.planning_sets(Alliance::Blue, 0, 0);
    for pair in path.waypoints.windows(2) {
        for i in 0..=1000 {
            let t = i as f64 / 1000.0;
            let center = Point2d::new(
                pair[0].x_m + t * (pair[1].x_m - pair[0].x_m),
                pair[0].y_m + t * (pair[1].y_m - pair[0].y_m),
            );
            let polygon: Vec<_> = body
                .vertices
                .iter()
                .map(|v| Point2d::new(center.x_m + v.x_m, center.y_m + v.y_m))
                .collect();
            for obstacle in &hard {
                assert!(
                    !polygon.iter().enumerate().any(|(j, &p)| {
                        point_in_shape(p, &obstacle.shape)
                            || segment_crosses_shape(
                                p,
                                polygon[(j + 1) % polygon.len()],
                                &obstacle.shape,
                            )
                    }),
                    "new contact with {} at {center:?}",
                    obstacle.id
                );
            }
        }
    }
}

#[test]
fn intermediate_bumper_contact_does_not_reshape_earlier_legs() {
    let pack = rebuilt();
    let (_, cap_max) = blue_trench_cap_bounds(&pack, "trenchLeft");
    let points = [
        Point2d::new(2.5223309128630707, 4.25052052238806),
        Point2d::new(13.1258184079602, 2.635509950248757),
        Point2d::new(4.5364309701492544, cap_max.y_m + 0.370507462686568),
        Point2d::new(2.99342723880597, 6.688466417910448),
    ];
    for half in [(13.0 + 3.25) * 0.0254, (15.0 + 3.25) * 0.0254] {
        for alliance in [Alliance::Blue, Alliance::Red] {
            let transform = |p| {
                if alliance == Alliance::Blue {
                    p
                } else {
                    mirror(&pack, p)
                }
            };
            for reverse in [false, true] {
                for cap in [f64::INFINITY, 0.35] {
                    let mut reference: Option<Vec<Point2d>> = None;
                    for via_y in [
                        cap_max.y_m + 0.75,
                        cap_max.y_m + 0.55,
                        cap_max.y_m + half + 0.00005,
                        cap_max.y_m + half - 0.00005,
                        points[2].y_m,
                    ] {
                        let mut authored = points.map(transform);
                        authored[2] = transform(Point2d::new(points[2].x_m, via_y));
                        if reverse {
                            authored.reverse();
                        }
                        let mut config = config(pack.clone(), alliance, authored[3]);
                        let body = square_footprint(half);
                        config.robot_radius_m = body.circumradius_m();
                        config.robot_footprint = Some(body.clone());
                        config.constraints.max_velocity_mps = 4.5;
                        config.constraints.max_centripetal_mps2 = 8.1;
                        config.via_points = authored[1..3].to_vec();
                        config.via_speed_caps = if reverse {
                            vec![cap, f64::INFINITY]
                        } else {
                            vec![f64::INFINITY, cap]
                        };
                        let cache = PlanGraphCache::new();
                        let mut cached_reference = None;
                        for cached in [None, Some(&cache), Some(&cache)] {
                            let (trajectory, times) = Replanner::plan_route_cached_with_waypoints(
                                &config,
                                authored[0],
                                cached,
                            )
                            .unwrap();
                            assert_eq!(times.len(), 4);
                            for (i, (&time, &point)) in times.iter().zip(&authored).enumerate() {
                                let state = trajectory.sample(time);
                                assert!(distance(state.position, point) < 1e-9);
                                if i == 1 || i == 2 {
                                    assert!(state.velocity.magnitude() > 0.1);
                                    assert!(
                                        state.velocity.magnitude()
                                            <= config.via_speed_caps[i - 1] + 1e-9
                                    );
                                }
                            }
                            let first_leg: Vec<_> = (0..=2000)
                                .map(|i| {
                                    let fraction = i as f64 / 2000.0;
                                    let time = if reverse {
                                        times[3] + (times[2] - times[3]) * fraction
                                    } else {
                                        times[1] * fraction
                                    };
                                    trajectory.sample(time).position
                                })
                                .collect();
                            if let Some(previous) = &reference {
                                let difference = first_leg
                                    .iter()
                                    .zip(previous)
                                    .map(|(&a, &b)| distance(a, b))
                                    .fold(0.0, f64::max);
                                assert!(difference < 1e-10, "half={half}, {alliance:?}, reverse={reverse}, cap={cap}, via_y={via_y}: distant leg changed by {difference}");
                            }
                            reference = Some(first_leg);
                            let (hard, _) = pack.planning_sets(alliance, config.avoid_zone_mask, 0);
                            let (field_min, field_max) = pack.coordinate_bounds();
                            let mut sampled = Vec::new();
                            let mut polygon = body.vertices.clone();
                            for leg in 0..3 {
                                let mut contact = vec![Vec::new(); hard.len()];
                                for i in 0..=1000 {
                                    let time = times[leg]
                                        + (times[leg + 1] - times[leg]) * i as f64 / 1000.0;
                                    let state = trajectory.sample(time);
                                    assert_eq!(state.target_heading_rad, 0.0);
                                    assert!(state.velocity.magnitude() <= 4.5 + 1e-8);
                                    for (p, v) in polygon.iter_mut().zip(&body.vertices) {
                                        *p = Point2d::new(
                                            state.position.x_m + v.x_m,
                                            state.position.y_m + v.y_m,
                                        );
                                        assert!(p.x_m >= field_min.x_m && p.x_m <= field_max.x_m);
                                        assert!(p.y_m >= field_min.y_m && p.y_m <= field_max.y_m);
                                    }
                                    for (j, obstacle) in hard.iter().enumerate() {
                                        assert!(!point_in_shape(state.position, &obstacle.shape));
                                        contact[j].push(polygon.iter().enumerate().any(
                                            |(k, &p)| {
                                                point_in_shape(p, &obstacle.shape)
                                                    || segment_crosses_shape(
                                                        p,
                                                        polygon[(k + 1) % polygon.len()],
                                                        &obstacle.shape,
                                                    )
                                            },
                                        ));
                                    }
                                    sampled.push(state);
                                }
                                for (obstacle, flags) in hard.iter().zip(contact) {
                                    let lead = flags.iter().take_while(|&&hit| hit).count();
                                    let tail = flags.iter().rev().take_while(|&&hit| hit).count();
                                    assert!(
                                        flags.iter().enumerate().all(|(i, &hit)| !hit
                                            || i < lead
                                            || i >= flags.len() - tail),
                                        "contact away from authored knots with {} in leg {leg}",
                                        obstacle.id
                                    );
                                }
                            }
                            if let Some((previous_times, previous_samples)) = &cached_reference {
                                assert_eq!(&times, previous_times);
                                assert_eq!(&sampled, previous_samples);
                            }
                            cached_reference = Some((times, sampled));
                        }
                    }
                }
            }
        }
    }
}

#[test]
fn field_wall_endpoints_do_not_add_a_wave_to_the_trench_approach() {
    let pack = rebuilt();
    for half in [(13.0 + 3.25) * 0.0254, (15.0 + 3.25) * 0.0254] {
        for start_y in [
            pack.width_m - half - 0.00005,
            pack.width_m - half + 0.00005,
            pack.width_m,
            8.786951492537312,
            9.7,
        ] {
            let points = [
                Point2d::new(9.227162313432835, start_y),
                Point2d::new(3.2344175311203323, 0.5255430497925313),
                Point2d::new(2.5223309128630707, 5.527308091286308),
                Point2d::new(2.99342723880597, 6.688466417910448),
            ];
            for alliance in [Alliance::Blue, Alliance::Red] {
                let transform = |p| {
                    if alliance == Alliance::Blue {
                        p
                    } else {
                        mirror(&pack, p)
                    }
                };
                for reverse in [false, true] {
                    let mut authored = points.map(transform);
                    if reverse {
                        authored.reverse();
                    }
                    let mut config = config(pack.clone(), alliance, authored[3]);
                    let body = square_footprint(half);
                    config.robot_radius_m = body.circumradius_m();
                    config.robot_footprint = Some(body.clone());
                    config.constraints.max_velocity_mps = 4.5;
                    config.constraints.max_centripetal_mps2 = 8.1;
                    config.via_points = authored[1..3].to_vec();
                    let cache = PlanGraphCache::new();
                    let mut expected = None;
                    for cached in [None, Some(&cache), Some(&cache)] {
                        let (trajectory, times) = Replanner::plan_route_cached_with_waypoints(
                            &config,
                            authored[0],
                            cached,
                        )
                        .unwrap();
                        assert_eq!(times.len(), 4);
                        assert_eq!(times[0], 0.0);
                        assert_eq!(times[3], trajectory.duration_s());
                        for (i, (&time, &point)) in times.iter().zip(&authored).enumerate() {
                            let state = trajectory.sample(time);
                            assert!(distance(state.position, point) < 1e-9);
                            if i == 1 || i == 2 {
                                assert!(state.velocity.magnitude() > 0.1);
                            }
                        }
                        let mut previous_y = start_y;
                        let mut rising = false;
                        for i in 0..=2000 {
                            let fraction = i as f64 / 2000.0;
                            let time = if reverse {
                                times[3] + (times[2] - times[3]) * fraction
                            } else {
                                times[1] * fraction
                            };
                            let p = transform(trajectory.sample(time).position);
                            assert!(
                                !rising || p.y_m >= previous_y - 1e-9,
                                "half={half}, start_y={start_y}, {alliance:?}, reverse={reverse}: first leg reverses from {previous_y} to {}",
                                p.y_m
                            );
                            rising |= p.y_m > previous_y + 1e-9;
                            previous_y = p.y_m;
                        }
                        let (hard, _) = pack.planning_sets(alliance, config.avoid_zone_mask, 0);
                        let (field_min, field_max) = pack.coordinate_bounds();
                        let mut entered = false;
                        let mut previous_overhang = f64::INFINITY;
                        let mut polygon = body.vertices.clone();
                        let mut samples = Vec::new();
                        for i in 0..=2000 {
                            let t = trajectory.duration_s() * i as f64 / 2000.0;
                            let state = trajectory.sample(if reverse { times[3] - t } else { t });
                            assert_eq!(state.target_heading_rad, 0.0);
                            assert!(state.velocity.magnitude() <= 4.5 + 1e-8);
                            let mut overhang: f64 = 0.0;
                            for (p, v) in polygon.iter_mut().zip(&body.vertices) {
                                *p = Point2d::new(
                                    state.position.x_m + v.x_m,
                                    state.position.y_m + v.y_m,
                                );
                                overhang = overhang.max(
                                    (field_min.x_m - p.x_m)
                                        .max(p.x_m - field_max.x_m)
                                        .max(field_min.y_m - p.y_m)
                                        .max(p.y_m - field_max.y_m),
                                );
                            }
                            assert!(!entered || overhang <= 1e-9);
                            assert!(overhang <= previous_overhang + 1e-9);
                            entered |= overhang <= 1e-9;
                            previous_overhang = overhang;
                            for obstacle in &hard {
                                assert!(
                                    !polygon.iter().enumerate().any(|(j, &p)| {
                                        point_in_shape(p, &obstacle.shape)
                                            || segment_crosses_shape(
                                                p,
                                                polygon[(j + 1) % polygon.len()],
                                                &obstacle.shape,
                                            )
                                    }),
                                    "contact with {} at {:?}",
                                    obstacle.id,
                                    state.position
                                );
                            }
                            samples.push(state);
                        }
                        assert!(entered);
                        if let Some((previous_times, previous_samples)) = &expected {
                            assert_eq!(&times, previous_times);
                            assert_eq!(&samples, previous_samples);
                        }
                        expected = Some((times, samples));
                    }
                }
            }
        }
    }
}

#[test]
fn long_following_leg_does_not_pull_the_trench_approach_backward() {
    let pack = rebuilt();
    for first_via in [
        Point2d::new(2.5137515560165973, 1.1439396766169159),
        Point2d::new(1.6252972636815928, 0.8250522388059705),
        Point2d::new(1.6252972636815928, 1.1439396766169159),
        Point2d::new(2.5137515560165973, 0.8250522388059705),
    ] {
        let points = [
            Point2d::new(6.03128786307054, 2.8677074688796687),
            first_via,
            Point2d::new(2.5137515560165973, 6.908584543568465),
            Point2d::new(4.015139004149377, 7.517718879668051),
        ];
        for alliance in [Alliance::Blue, Alliance::Red] {
            for reverse in [false, true] {
                for cap in [f64::INFINITY, 0.35] {
                    let transform = |p| {
                        if alliance == Alliance::Blue {
                            p
                        } else {
                            mirror(&pack, p)
                        }
                    };
                    let mut authored = points.map(transform);
                    if reverse {
                        authored.reverse();
                    }
                    let start = authored[0];
                    let mut config = config(pack.clone(), alliance, authored[3]);
                    let body = square_footprint((13.0 + 3.25) * 0.0254);
                    config.robot_radius_m = body.circumradius_m();
                    config.robot_footprint = Some(body);
                    config.constraints.max_velocity_mps = 4.5;
                    config.constraints.max_centripetal_mps2 = 8.1;
                    config.via_points = authored[1..3].to_vec();
                    config.via_speed_caps = vec![cap; 2];
                    config.heading = HeadingSpec::hold(if alliance == Alliance::Blue {
                        0.0
                    } else {
                        std::f64::consts::PI
                    });
                    let cache = PlanGraphCache::new();
                    let mut expected = None;
                    for cached in [None, Some(&cache), Some(&cache)] {
                        let (trajectory, times) =
                            Replanner::plan_route_cached_with_waypoints(&config, start, cached)
                                .unwrap();
                        assert_eq!(times.len(), authored.len());
                        assert_eq!(times[0], 0.0);
                        assert_eq!(times[3], trajectory.duration_s());
                        for (i, (&time, &point)) in times.iter().zip(&authored).enumerate() {
                            let state = trajectory.sample(time);
                            assert!(distance(state.position, point) < 1e-9);
                            if i == 1 || i == 2 {
                                assert!(state.velocity.magnitude() > 0.1);
                                assert!(state.velocity.magnitude() <= cap + 1e-9);
                            }
                        }
                        let mut previous_y = points[0].y_m;
                        let mut previous_x = points[0].x_m;
                        let mut rising = false;
                        let mut in_trench = false;
                        for i in 0..=2000 {
                            let t = i as f64 / 2000.0;
                            let time = if reverse {
                                times[3] + (times[2] - times[3]) * t
                            } else {
                                times[1] * t
                            };
                            let state = trajectory.sample(time);
                            let p = transform(state.position);
                            assert!(
                                p.x_m <= previous_x + 1e-9,
                                "sideways reversal: {previous_x} to {}",
                                p.x_m
                            );
                            previous_x = p.x_m;
                            assert!(
                                !rising || p.y_m >= previous_y - 1e-9,
                                "{alliance:?}, reverse={reverse}, cap={cap}: y reverses from {previous_y} to {}",
                                p.y_m
                            );
                            rising |= p.y_m > previous_y + 1e-9;
                            previous_y = p.y_m;
                            in_trench |= (4.05..=5.26).contains(&p.x_m) && p.y_m < 1.3;
                            assert!(state.velocity.magnitude() <= 4.5 + 1e-9);
                            assert_eq!(
                                state.target_heading_rad,
                                if alliance == Alliance::Blue {
                                    0.0
                                } else {
                                    std::f64::consts::PI
                                }
                            );
                        }
                        assert!(in_trench);
                        let mut previous_y = points[2].y_m;
                        for i in 0..=1000 {
                            let t = i as f64 / 1000.0;
                            let time = if reverse {
                                times[1] * (1.0 - t)
                            } else {
                                times[2] + (times[3] - times[2]) * t
                            };
                            let point = transform(trajectory.sample(time).position);
                            assert!(
                                point.y_m >= previous_y - 1e-9,
                                "final leg reverses: {previous_y} to {}",
                                point.y_m
                            );
                            previous_y = point.y_m;
                        }
                        let samples: Vec<_> = (0..=1000)
                            .map(|i| trajectory.sample(trajectory.duration_s() * i as f64 / 1000.0))
                            .collect();
                        if let Some((previous_times, previous_samples)) = &expected {
                            assert_eq!(&times, previous_times);
                            assert_eq!(&samples, previous_samples);
                        }
                        expected = Some((times, samples));
                    }
                    assert_clear_trajectory(&config, start, 15.0);
                }
            }
        }
    }
}

#[test]
fn rounded_trench_exit_preserves_capped_via_times_and_straight_legs() {
    let pack = rebuilt();
    let start = Point2d::new(4.522, 0.658);
    let via = Point2d::new(6.125, 2.682);
    let mut config = config(pack, Alliance::Blue, Point2d::new(8.0, 4.0));
    config.via_points = vec![via];
    config.via_speed_caps = vec![0.35];
    config.leg_curve_modes = vec![SegmentMode::Smooth, SegmentMode::Straight];
    let plain = Replanner::plan_route(&config, start).unwrap();
    let cache = PlanGraphCache::new();
    for cached in [None, Some(&cache), Some(&cache)] {
        let (trajectory, times) =
            Replanner::plan_route_cached_with_waypoints(&config, start, cached).unwrap();
        assert_eq!(times.len(), 3);
        assert_eq!(times[0], 0.0);
        assert_eq!(times[2], trajectory.duration_s());
        let arrival = trajectory.sample(times[1]);
        assert!(distance(arrival.position, via) < 1e-10);
        assert!(arrival.velocity.magnitude() <= 0.35 + 1e-9);
        for i in 0..=1000 {
            let time = trajectory.duration_s() * i as f64 / 1000.0;
            let state = trajectory.sample(time);
            assert_eq!(state, plain.sample(time));
            assert!(state.velocity.magnitude() <= 3.0 + 1e-9);
            assert_eq!(state.target_heading_rad, 0.0);
            if time > times[1] {
                assert!(
                    tempo_core::geometry::distance_point_to_segment(
                        state.position,
                        via,
                        config.end_position,
                    ) < 1e-10
                );
            }
        }
    }
    assert_clear_trajectory(&config, start, 6.0);
}

/// The editor's default robot leaves a trench for a waypoint it turns sharply
/// away from. The span from the rounded exit corner to that waypoint needs a
/// handle long enough that it bends where the following leg pulls it, not in
/// a hook just past the corner. The corner's own 1.06 m handle on the 3.08 m
/// span puts a 2.7 1/m hook there, which caps the robot at 2.01 m/s about
/// 1.1 m past the exit and the leg at 2.262 s. The sized handle keeps it
/// above 4.95 m/s there and the leg at 2.083 s, on both trenches of both
/// alliances (2026-10-31).
#[test]
fn trench_exit_span_keeps_speed_before_a_sharp_waypoint() {
    let pack = rebuilt();
    let half = 0.41275;
    let footprint = square_footprint(half);
    for (lower, red) in [(false, false), (true, false), (false, true), (true, true)] {
        let place = |x: f64, y: f64| {
            let y = if lower { pack.width_m - y } else { y };
            if red {
                Point2d::new(pack.length_m - x, y)
            } else {
                Point2d::new(x, y)
            }
        };
        let start = place(2.076, 5.478);
        let via = place(9.121, 5.979);
        let alliance = if red { Alliance::Red } else { Alliance::Blue };
        let mut config = config(pack.clone(), alliance, place(10.442, 2.736));
        config.avoid_zone_mask = 0;
        config.robot_radius_m = footprint.circumradius_m();
        config.robot_footprint = Some(footprint.clone());
        config.obstacle_margin_m = 0.1;
        config.constraints.max_velocity_mps = 5.042;
        config.constraints.max_acceleration_mps2 = 10.791;
        config.constraints.max_centripetal_mps2 = 10.791;
        config.via_points = vec![via, place(7.365, 3.451)];
        config.via_speed_caps = vec![f64::INFINITY; 2];
        let (trajectory, times) = Replanner::plan_route_cached_with_waypoints(&config, start, None)
            .expect("the route plans");
        assert!(distance(trajectory.sample(times[1]).position, via) < 1e-9);
        let mut slowest = f64::INFINITY;
        for i in 1..=4000 {
            let state = trajectory.sample(times[1] * i as f64 / 4000.0);
            // From the trench exit until the robot brakes for the waypoint.
            let along = if red {
                pack.length_m - state.position.x_m
            } else {
                state.position.x_m
            };
            if (5.4..7.5).contains(&along) {
                slowest = slowest.min(state.velocity.magnitude());
            }
        }
        assert!(
            slowest > 4.9,
            "the robot slows to {slowest} m/s past the trench"
        );
        assert!(times[1] < 2.1, "the first leg takes {} s", times[1]);
        assert_clear_trajectory(&config, start, 16.0);
    }
}

#[test]
fn nearby_bumper_sizes_keep_the_same_trench_exit_available() {
    let pack = rebuilt();
    let start = Point2d::new(4.522, 0.658);
    for inches in [3.0, 3.2, 3.25, 3.3, 3.5] {
        let mut config = config(pack.clone(), Alliance::Blue, Point2d::new(6.125, 2.682));
        let footprint = footprint(inches);
        config.robot_radius_m = footprint.circumradius_m();
        config.robot_footprint = Some(footprint);
        assert_nearby_route(&config, start, 4.0);
        assert_clear_trajectory(&config, start, 4.0);
    }
}

#[test]
fn a_rectangular_keep_in_preserves_the_trench_exit() {
    let pack = rebuilt();
    let start = Point2d::new(4.522, 0.658);
    let mut config = config(pack, Alliance::Blue, Point2d::new(6.125, 2.682));
    config.keep_in.push(tempo_core::field::KeepIn::Rect {
        min: Point2d::new(3.0, 0.0),
        max: Point2d::new(7.0, 4.0),
    });
    assert_nearby_route(&config, start, 4.0);
    assert_clear_trajectory(&config, start, 4.0);
}
