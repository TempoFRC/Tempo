//! Physical rotation-clearance and shared-timebase coverage for per-leg holds.

use std::sync::Arc;
use tempo_core::field::{
    parse_game_pack, wrap_pi, Alliance, Point2d, RobotExtension, RobotFootprint,
};
use tempo_core::follower::{FollowerGains, FollowerKind};
use tempo_core::portable_math::PortableMath;
use tempo_core::replanner::{ReplanSettings, Replanner, ReplannerConfig};
use tempo_core::rotation::{HeadingSpec, RotationKeyframe};
use tempo_core::spline::SegmentMode;
use tempo_core::trajectory::{Trajectory, TrajectoryConstraints};

fn config(end: Point2d, angle: f64, enabled: bool) -> ReplannerConfig {
    let pack = std::fs::read_to_string(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../assets/fields/rebuilt-2026.toml"
    ))
    .unwrap();
    let mut heading = HeadingSpec::hold(0.0)
        .with_max_angular_velocity(2.0)
        .with_max_angular_acceleration(4.0);
    heading.no_narrow_turns = enabled;
    heading.keyframes.push(RotationKeyframe {
        at_fraction: 1.0,
        angle_rad: angle,
        max_turn_rate_rad_s: None,
        max_turn_acceleration_rad_s2: None,
    });
    ReplannerConfig {
        obstacle_margin_m: 0.0,
        pack: Arc::new(parse_game_pack(&pack).unwrap()),
        alliance: Alliance::Blue,
        robot_radius_m: 0.6222539674441618,
        robot_footprint: RobotFootprint::new(
            vec![
                Point2d::new(-0.44, -0.44),
                Point2d::new(0.44, -0.44),
                Point2d::new(0.44, 0.44),
                Point2d::new(-0.44, 0.44),
            ],
            RobotExtension::none(),
        ),
        constraints: TrajectoryConstraints::defaults(),
        gains: FollowerGains::defaults(),
        heading,
        end_position: end,
        settings: ReplanSettings::default(),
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
        boundary_tangents: [None, None],
        biased_boundaries: [false; 2],
        curve: None,
        follower_latency_s: 0.0,
    }
}

fn top_lane_config(enabled: bool) -> ReplannerConfig {
    let mut cfg = config(Point2d::new(7.413, 7.489), -1.11, enabled);
    cfg.robot_radius_m = 0.583716647869495;
    cfg.robot_footprint = RobotFootprint::new(
        vec![
            Point2d::new(0.41275, 0.41275),
            Point2d::new(-0.41275, 0.41275),
            Point2d::new(-0.41275, -0.41275),
            Point2d::new(0.41275, -0.41275),
        ],
        RobotExtension::none(),
    );
    cfg.constraints.max_velocity_mps = 5.041605988309895;
    cfg.constraints.max_acceleration_mps2 = 10.791000000000002;
    cfg.constraints.max_centripetal_mps2 = 10.791000000000002;
    cfg.heading.max_angular_velocity_rad_s = 12.759319192572057;
    cfg.heading.max_angular_acceleration_rad_s2 = 58.6597507573203;
    cfg
}

#[test]
fn top_lane_with_default_robot_preserves_the_required_end_heading() {
    let start = Point2d::new(0.94, 7.489);
    assert!(Replanner::plan_route(&top_lane_config(false), start).is_some());
    let cfg = top_lane_config(true);
    let plan = Replanner::plan_route(&cfg, start).expect("enabled top lane");
    assert!((plan.sample(plan.duration_s()).target_heading_rad + 1.11).abs() < 1e-9);
    check_angular_limits(
        &plan,
        cfg.heading.max_angular_velocity_rad_s,
        cfg.heading.max_angular_acceleration_rad_s2,
    );
    assert_eq!(
        plan.narrow_turn_warning(),
        Some(tempo_core::trajectory::NarrowTurnWarning::BoundaryClearance)
    );
    let footprint = cfg.robot_footprint.as_ref().unwrap().effective_vertices();
    let mut narrow_samples = 0;
    for i in 0..=10000 {
        let time = plan.duration_s() * i as f64 / 10000.0;
        let state = plan.sample(time);
        let (sin, cos) = state.target_heading_rad.sin_cos_p();
        for corner in &footprint {
            let y = state.position.y_m + corner.x_m * sin + corner.y_m * cos;
            assert!(
                y <= cfg.pack.width_m + 1e-9,
                "corner over field edge at {time}: {y}"
            );
        }
        if cfg.pack.width_m - state.position.y_m < cfg.robot_radius_m {
            narrow_samples += 1;
            assert!(
                plan.angular_velocity_at(time).abs() < 1e-9,
                "avoidable turn at {time}"
            );
        }
    }
    assert!(narrow_samples > 100);
    let cache = tempo_core::pathfinding::PlanGraphCache::deferring();
    for _ in 0..2 {
        let cached = Replanner::plan_route_cached(&cfg, start, Some(&cache)).unwrap();
        assert_eq!(cached.duration_s().to_bits(), plan.duration_s().to_bits());
        for i in 0..=1000 {
            let time = plan.duration_s() * i as f64 / 1000.0;
            assert_eq!(cached.sample(time), plan.sample(time));
        }
        assert_eq!(cached.narrow_turn_warning(), plan.narrow_turn_warning());
    }
}

fn check_hold(plan: &Trajectory) {
    let mut count = 0;
    for i in 0..=2000 {
        let t = plan.duration_s() * i as f64 / 2000.0;
        let sample = plan.sample(t);
        let dx = (4.03 - sample.position.x_m)
            .max(sample.position.x_m - 5.225)
            .max(0.0);
        if dx * dx + 0.56_f64.powi(2) < 2.0 * 0.44_f64.powi(2) {
            assert!(
                plan.angular_velocity_at(t).abs() < 1e-10,
                "turn in trench at {t}: {sample:?}"
            );
            count += 1;
        }
    }
    assert!(count > 20);
}

#[test]
fn trench_holds_heading_and_reaches_the_end_target() {
    for (start, end) in [(2.5, 6.3), (3.3, 7.0)] {
        let cfg = config(Point2d::new(end, 7.35), std::f64::consts::FRAC_PI_2, true);
        let plan = Replanner::plan_route(&cfg, Point2d::new(start, 7.35)).expect("trench plan");
        check_hold(&plan);
        assert_eq!(plan.narrow_turn_warning(), None);
        assert!(
            wrap_pi(
                plan.sample(plan.duration_s()).target_heading_rad - std::f64::consts::FRAC_PI_2
            )
            .abs()
                < 1e-10
        );
        eprintln!("trench {start} to {end}: {} s", plan.duration_s());
    }
}

#[test]
fn destination_in_trench_turns_before_entry() {
    let cfg = config(Point2d::new(4.7, 7.35), std::f64::consts::FRAC_PI_2, true);
    let plan = Replanner::plan_route(&cfg, Point2d::new(2.5, 7.35)).expect("inside end");
    check_hold(&plan);
    assert!(
        wrap_pi(plan.sample(plan.duration_s()).target_heading_rad - std::f64::consts::FRAC_PI_2)
            .abs()
            < 1e-10
    );
}

fn corridor(end_x: f64, angle: f64) -> ReplannerConfig {
    corridor_with_width(end_x, angle, 1.0, true)
}

fn corridor_with_width(end_x: f64, angle: f64, width: f64, mirror: bool) -> ReplannerConfig {
    let mut cfg = config(Point2d::new(end_x, 2.0), angle, true);
    cfg.pack = Arc::new(
        parse_game_pack(&format!(
            r#"
[meta]
name = "Corridor"
year = 2026
version = 1
[field]
lengthM = 12
widthM = 4
origin = "alwaysBlue"
[[obstacles]]
id = "lower"
shape = "rectangle"
mirror = {mirror}
minM = [4, 0]
maxM = [6, {}]
[[obstacles]]
id = "upper"
shape = "rectangle"
mirror = {mirror}
minM = [4, {}]
maxM = [6, 4]
"#,
            2.0 - width / 2.0,
            2.0 + width / 2.0
        ))
        .unwrap(),
    );
    cfg
}

fn check_angular_limits(plan: &Trajectory, omega: f64, alpha: f64) {
    let dt = plan.duration_s() / 10000.0;
    let mut previous = plan.angular_velocity_at(0.0);
    for i in 1..=10000 {
        let rate = plan.angular_velocity_at(i as f64 * dt);
        assert!(rate.abs() <= omega + 1e-8, "angular speed {rate}");
        assert!(
            (rate - previous).abs() / dt <= alpha + 1e-6,
            "angular acceleration {}",
            (rate - previous).abs() / dt
        );
        previous = rate;
    }
}

fn empty_field_config() -> ReplannerConfig {
    let mut cfg = config(Point2d::new(7.0, 4.0), std::f64::consts::FRAC_PI_2, false);
    cfg.pack = Arc::new(
        parse_game_pack(
            r#"
[meta]
name = "Stationary alignment"
year = 2026
version = 1
[field]
lengthM = 12
widthM = 8
origin = "alwaysBlue"
"#,
        )
        .unwrap(),
    );
    cfg.heading.keyframes[0].at_fraction = 0.0;
    cfg
}

#[test]
fn fraction_zero_heading_aligns_at_rest_before_translation() {
    let mut cfg = empty_field_config();
    let start = Point2d::new(2.0, 4.0);
    let cache = tempo_core::pathfinding::PlanGraphCache::deferring();
    for enabled in [false, true] {
        cfg.heading.no_narrow_turns = enabled;
        for cached in [false, true] {
            let plan = Replanner::plan_route_cached(&cfg, start, cached.then_some(&cache))
                .unwrap_or_else(|| {
                    panic!("fraction-zero alignment: enabled={enabled}, cached={cached}")
                });
            let mut turning = 0;
            let mut translating = 0;
            assert!(plan.sample(0.0).target_heading_rad.abs() < 1e-9);
            for i in 0..=2000 {
                let time = plan.duration_s() * i as f64 / 2000.0;
                let state = plan.sample(time);
                if (state.target_heading_rad - std::f64::consts::FRAC_PI_2).abs() > 1e-9 {
                    assert_eq!(state.position, start);
                    assert_eq!(state.velocity.magnitude(), 0.0);
                    turning += 1;
                }
                if state.velocity.magnitude() > 1e-9 {
                    translating += 1;
                }
            }
            assert!(turning > 100 && translating > 100);
            let end = plan.sample(plan.duration_s());
            assert_eq!(end.position, cfg.end_position);
            assert!((end.target_heading_rad - std::f64::consts::FRAC_PI_2).abs() < 1e-9);
            assert_eq!(plan.narrow_turn_warning(), None);
            check_angular_limits(&plan, 2.0, 4.0);
        }
    }
}

#[test]
fn start_alignment_preserves_later_heading_deadlines() {
    let mut cfg = empty_field_config();
    cfg.heading.no_narrow_turns = true;
    cfg.heading.keyframes.push(RotationKeyframe {
        at_fraction: 0.5,
        angle_rad: 0.0,
        max_turn_rate_rad_s: None,
        max_turn_acceleration_rad_s2: None,
    });
    let start = Point2d::new(2.0, 4.0);
    let plan = Replanner::plan_route(&cfg, start).unwrap();
    assert!(
        plan.sample(plan.time_at_distance_fraction(0.5))
            .target_heading_rad
            .abs()
            < 1e-9
    );
    // a quarter turn from rest at 2 rad/s and 4 rad/s^2 reaches the cap
    // and cruises: d / w + w / a
    let prefix = std::f64::consts::FRAC_PI_2 / 2.0 + 2.0 / 4.0;
    assert_eq!(plan.sample(prefix * 0.5).position, start);
    assert!((plan.sample(prefix).target_heading_rad - std::f64::consts::FRAC_PI_2).abs() < 1e-9);
    check_angular_limits(&plan, 2.0, 4.0);

    let mut crossing = inside_crossing_config();
    crossing.heading.keyframes = vec![RotationKeyframe {
        at_fraction: 0.0,
        angle_rad: std::f64::consts::FRAC_PI_2,
        max_turn_rate_rad_s: None,
        max_turn_acceleration_rad_s2: None,
    }];
    let start = Point2d::new(5.0, 2.0);
    let plan = Replanner::plan_route(&crossing, start).unwrap();
    assert_eq!(plan.sample(prefix * 0.5).position, start);
    assert!((plan.sample(prefix).target_heading_rad - std::f64::consts::FRAC_PI_2).abs() < 1e-9);
    check_angular_limits(&plan, 2.0, 4.0);
}

#[test]
fn tied_heading_deadlines_use_the_last_keyframe() {
    for fraction in [0.0, 0.5, 1.0] {
        let mut cfg = empty_field_config();
        cfg.heading.keyframes = [0.0, std::f64::consts::FRAC_PI_2]
            .map(|angle_rad| RotationKeyframe {
                at_fraction: fraction,
                angle_rad,
                max_turn_rate_rad_s: None,
                max_turn_acceleration_rad_s2: None,
            })
            .to_vec();
        let start = Point2d::new(2.0, 4.0);
        let cache = tempo_core::pathfinding::PlanGraphCache::deferring();
        for enabled in [false, true] {
            cfg.heading.no_narrow_turns = enabled;
            for cached in [false, true, true] {
                let plan = Replanner::plan_route_cached(&cfg, start, cached.then_some(&cache))
                    .unwrap_or_else(|| panic!("tied fraction {fraction}, enabled={enabled}"));
                let deadline = if fraction == 0.0 {
                    (6.0 * std::f64::consts::FRAC_PI_2 / 4.0).sqrt()
                } else {
                    plan.time_at_distance_fraction(fraction)
                };
                assert!(
                    wrap_pi(plan.sample(deadline).target_heading_rad - std::f64::consts::FRAC_PI_2)
                        .abs()
                        < 1e-8
                );
                check_angular_limits(&plan, 2.0, 4.0);
            }
        }
    }
}

#[test]
fn retimed_matching_deadlines_preserve_the_whole_crossing_hold() {
    use tempo_core::traversal::{Crossing, CrossingTarget};
    let cases: serde_json::Value = serde_json::from_str(
        &std::fs::read_to_string(concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/../../tests/fixtures/planning/narrowTurns/matchingHolds.json"
        ))
        .unwrap(),
    )
    .unwrap();
    for case in cases.as_array().unwrap() {
        let request = &case["request"];
        let n = |value: &serde_json::Value| value.as_f64().unwrap();
        let start = Point2d::new(n(&request["start"]["x"]), n(&request["start"]["y"]));
        let end = &request["targets"][0];
        let mut cfg = config(Point2d::new(n(&end["x"]), n(&end["y"])), 0.0, false);
        cfg.heading.start_heading_rad = n(&request["start"]["heading"]);
        cfg.heading.max_angular_velocity_rad_s = n(&request["max_angular_velocity_rad_s"]);
        cfg.heading.max_angular_acceleration_rad_s2 =
            n(&request["max_angular_acceleration_rad_s2"]);
        cfg.constraints.max_velocity_mps = n(&request["constraints"]["max_velocity_mps"]);
        cfg.constraints.max_acceleration_mps2 = n(&request["constraints"]["max_acceleration_mps2"]);
        cfg.robot_footprint = RobotFootprint::new(
            request["footprint"]["vertices"]
                .as_array()
                .unwrap()
                .iter()
                .map(|p| Point2d::new(n(&p[0]), n(&p[1])))
                .collect(),
            serde_json::from_value(request["footprint"]["extension"].clone()).unwrap(),
        );
        cfg.robot_radius_m = cfg.robot_footprint.as_ref().unwrap().circumradius_m();
        cfg.heading.keyframes = request["keyframes"]
            .as_array()
            .unwrap()
            .iter()
            .map(|key| RotationKeyframe {
                at_fraction: n(&key["at"]),
                angle_rad: n(&key["angle"]),
                max_turn_rate_rad_s: key["turn_rate"].as_f64(),
                max_turn_acceleration_rad_s2: None,
            })
            .collect();
        let target = &end["cross"][0]["target"];
        let aligned = n(&target["headingRad"]);
        cfg.cross_order = vec![Crossing {
            terrain_index: 1,
            allowance_m: 0.0,
            anchor: true,
            target: Some(CrossingTarget::new(
                Point2d::new(n(&target["xM"]), n(&target["yM"])),
                Some(aligned),
            )),
        }];
        assert!(Replanner::plan_route(&cfg, start).is_some());
        cfg.heading.no_narrow_turns = true;
        let plan = Replanner::plan_route(&cfg, start).unwrap_or_else(|| panic!("{}", case["name"]));
        assert!(
            wrap_pi(plan.sample(plan.duration_s() * 0.5).target_heading_rad - aligned).abs() < 1e-8
        );
        assert!(
            wrap_pi(
                plan.sample(plan.duration_s()).target_heading_rad
                    - cfg.heading.keyframes.last().unwrap().angle_rad
            )
            .abs()
                < 1e-8
        );
        for i in 0..=2000 {
            let state = plan.sample(plan.duration_s() * i as f64 / 2000.0);
            if (4.061..=5.19).contains(&state.position.x_m) {
                assert!(wrap_pi(state.target_heading_rad - aligned).abs() < 1e-8);
            }
        }
        check_angular_limits(
            &plan,
            cfg.heading.max_angular_velocity_rad_s,
            cfg.heading.max_angular_acceleration_rad_s2,
        );
    }
}

#[test]
fn narrow_turns_preserve_plannability_over_random_routes() {
    use tempo_core::field::Shape;
    use tempo_core::traversal::{Crossing, CrossingTarget};
    let cases = std::env::var("TEMPO_NARROW_CASES")
        .ok()
        .map(|s| s.parse::<usize>().unwrap())
        .unwrap_or(4096);
    let mut seed = 0x6e6172726f775f31_u64;
    let mut random = || {
        seed ^= seed << 13;
        seed ^= seed >> 7;
        seed ^= seed << 17;
        (seed >> 11) as f64 / (1_u64 << 53) as f64
    };
    let base = empty_field_config();
    let corridor = corridor(8.0, 0.0);
    let crossing = inside_crossing_config();
    let shipped = config(Point2d::new(6.3, 7.35), 0.0, false);
    let mut identity = std::env::var("TEMPO_NARROW_IDENTITY")
        .ok()
        .map(|path| std::io::BufWriter::new(std::fs::File::create(path).unwrap()));
    let mut planned = [0; 8];
    let mut tied = 0;
    let mut extensions = 0;
    let mut changed_headings = 0;
    let mut multiple = 0;
    let mut narrow_legs = 0;
    let mut tied_fractions = [0; 3];
    for case in 0..cases {
        let family = case % planned.len();
        let mut cfg = match family {
            0 => base.clone(),
            1 => corridor.clone(),
            2 => crossing.clone(),
            _ => shipped.clone(),
        };
        cfg.heading.no_narrow_turns = false;
        cfg.heading.max_angular_velocity_rad_s = 1.0 + 3.0 * random();
        cfg.heading.max_angular_acceleration_rad_s2 = 1.0 + 5.0 * random();
        cfg.constraints.max_velocity_mps = 1.0 + 4.0 * random();
        cfg.constraints.max_acceleration_mps2 = 1.0 + 5.0 * random();
        let half_x = 0.24 + 0.14 * random();
        let half_y = if family == 1 {
            0.5 + 0.22 * random()
        } else {
            0.24 + 0.14 * random()
        };
        let shift_x = (random() - 0.5) * 0.12;
        let shift_y = (random() - 0.5) * 0.12;
        let extension = if case % 3 == 0 {
            RobotExtension::none()
        } else {
            RobotExtension {
                front_m: random() * 0.09,
                back_m: random() * 0.06,
                left_m: random() * 0.07,
                right_m: random() * 0.05,
            }
        };
        cfg.robot_footprint = RobotFootprint::new(
            vec![
                Point2d::new(shift_x - half_x, shift_y - half_y),
                Point2d::new(shift_x + half_x, shift_y - half_y * (0.7 + random() * 0.3)),
                Point2d::new(shift_x + half_x * (0.7 + random() * 0.3), shift_y + half_y),
                Point2d::new(shift_x - half_x, shift_y + half_y * (0.7 + random() * 0.3)),
            ],
            extension,
        );
        cfg.robot_radius_m = cfg.robot_footprint.as_ref().unwrap().circumradius_m();
        let pi = std::f64::consts::PI;
        let mut initial = (2.0 * random() - 1.0) * pi;
        let mut aligned = (2.0 * random() - 1.0) * pi;
        let mut final_angle = (2.0 * random() - 1.0) * pi;
        let start = match family {
            0 => {
                cfg.end_position = Point2d::new(1.2 + 9.6 * random(), 1.2 + 5.6 * random());
                Point2d::new(1.2 + 9.6 * random(), 1.2 + 5.6 * random())
            }
            1 => {
                aligned = pi * 0.5;
                if case % 3 == 0 {
                    initial = aligned;
                    final_angle = aligned;
                }
                cfg.end_position = Point2d::new(7.5 + 2.0 * random(), 1.95 + 0.1 * random());
                Point2d::new(1.3 + random(), 1.95 + 0.1 * random())
            }
            2 => {
                let direction = (random() * 2.0 - 1.0) * pi;
                let (sin, cos) = direction.sin_cos_p();
                let at =
                    |x: f64, y: f64| Point2d::new(6.0 + x * cos - y * sin, 4.0 + x * sin + y * cos);
                let depth = 0.6 + random() * 0.5;
                let width = 0.5 + random() * 0.5;
                let mut pack = (*base.pack).clone();
                pack.terrain = crossing.pack.terrain.clone();
                pack.terrain[0].obstacle.shape = Shape::Polygon {
                    vertices: vec![
                        at(-depth, -width),
                        at(depth, -width),
                        at(depth, width),
                        at(-depth, width),
                    ],
                };
                cfg.pack = Arc::new(pack);
                aligned = direction + (random() - 0.5) * pi;
                final_angle = aligned + (random() - 0.5) * pi;
                cfg.cross_order[0].target = Some(CrossingTarget::new(
                    at(random() * depth * 0.5, 0.0),
                    Some(aligned),
                ));
                cfg.end_position = at(2.4 + random() * 0.5, 0.0);
                at(
                    if case % 3 == 0 {
                        -0.3 * random()
                    } else {
                        -2.2 - random() * 0.5
                    },
                    0.0,
                )
            }
            3 | 4 => {
                let y = 7.35 + (random() - 0.5) * 0.12;
                let y = if family == 4 { cfg.pack.width_m - y } else { y };
                aligned = if case % 3 == 0 { 0.0 } else { pi * 0.5 };
                cfg.end_position = Point2d::new(6.2 + 1.3 * random(), y);
                Point2d::new(2.0 + random(), y)
            }
            5 => {
                initial = 0.0;
                aligned = (random() - 0.5) * 0.12;
                final_angle = (random() - 0.5) * 0.12;
                let y = 0.50 + random() * 0.15;
                let y = if case % 3 == 0 {
                    cfg.pack.width_m - y
                } else {
                    y
                };
                cfg.end_position = Point2d::new(9.4 + random(), y);
                Point2d::new(6.5 + random(), y)
            }
            6 => {
                let y = 5.35 + random() * 0.4;
                let terrain = cfg
                    .pack
                    .terrain
                    .iter()
                    .position(|t| t.obstacle.id == "bumpLeft")
                    .unwrap();
                aligned = (random() - 0.5) * pi;
                cfg.cross_order = vec![Crossing {
                    terrain_index: terrain as u32,
                    allowance_m: 0.0,
                    anchor: true,
                    target: Some(CrossingTarget::new(
                        Point2d::new(4.45 + 0.3 * random(), y),
                        Some(aligned),
                    )),
                }];
                cfg.end_position = Point2d::new(6.5 + random(), y + (random() - 0.5) * 0.3);
                Point2d::new(2.5 + random() * 0.4, y + (random() - 0.5) * 0.3)
            }
            _ => {
                cfg.end_position = Point2d::new(1.65 + random() * 0.5, 6.6 + random() * 0.3);
                Point2d::new(1.65 + random() * 0.5, 1.4 + random() * 0.5)
            }
        };
        cfg.heading.start_heading_rad = initial;
        cfg.heading.keyframes.clear();
        let fractions: &[f64] = if family == 0 {
            &[0.0, 0.25, 0.5, 0.75, 1.0]
        } else {
            &[0.0, 0.5, 1.0]
        };
        for &fraction in fractions {
            if fraction == 0.0 && case % 4 == 0 {
                continue;
            }
            let angle = if fraction == 1.0 {
                final_angle
            } else if family == 0 {
                (random() * 2.0 - 1.0) * pi
            } else {
                aligned
            };
            if random() < 0.65 {
                cfg.heading.keyframes.push(RotationKeyframe {
                    at_fraction: fraction,
                    angle_rad: if family == 1 && case % 3 == 0 {
                        aligned
                    } else {
                        (random() * 2.0 - 1.0) * pi
                    },
                    max_turn_rate_rad_s: Some(0.1 + random()),
                    max_turn_acceleration_rad_s2: None,
                });
            }
            cfg.heading.keyframes.push(RotationKeyframe {
                at_fraction: fraction,
                angle_rad: angle,
                max_turn_rate_rad_s: if random() < 0.3 {
                    Some(1.0 + random() * 2.0)
                } else {
                    None
                },
                max_turn_acceleration_rad_s2: None,
            });
        }
        let Some(off) = Replanner::plan_route(&cfg, start) else {
            continue;
        };
        planned[family] += 1;
        tied += usize::from(
            cfg.heading
                .keyframes
                .windows(2)
                .any(|p| p[0].at_fraction == p[1].at_fraction),
        );
        extensions += usize::from(extension != RobotExtension::none());
        changed_headings += usize::from(wrap_pi(initial - final_angle).abs() > 0.1);
        multiple += usize::from(
            cfg.heading
                .keyframes
                .windows(2)
                .any(|p| p[0].at_fraction != p[1].at_fraction),
        );
        for (i, fraction) in [0.0, 0.5, 1.0].iter().enumerate() {
            tied_fractions[i] += usize::from(
                cfg.heading
                    .keyframes
                    .iter()
                    .filter(|key| key.at_fraction == *fraction)
                    .count()
                    > 1,
            );
        }
        cfg.heading.no_narrow_turns = true;
        let plan = Replanner::plan_route(&cfg, start).unwrap_or_else(|| {
            panic!("off plans but on fails: case {case}, start={start:?}, config={cfg:?}")
        });
        if let Some(out) = identity.as_mut() {
            use std::io::Write;
            for trajectory in [&off, &plan] {
                out.write_all(&trajectory.duration_s().to_bits().to_le_bytes())
                    .unwrap();
                for i in 0..=64 {
                    let t = trajectory.duration_s() * i as f64 / 64.0;
                    let state = trajectory.sample(t);
                    for value in [
                        state.position.x_m,
                        state.position.y_m,
                        state.velocity.dx_m,
                        state.velocity.dy_m,
                        state.acceleration.dx_m,
                        state.acceleration.dy_m,
                        state.target_heading_rad,
                        trajectory.angular_velocity_at(t),
                    ] {
                        out.write_all(&value.to_bits().to_le_bytes()).unwrap();
                    }
                }
            }
        }
        let mask = tempo_core::replanner::segment_cross_mask(&cfg.pack, &cfg.cross_order);
        let (obstacles, _) = cfg.pack.planning_sets(cfg.alliance, 0, mask);
        let (min, max) = cfg.pack.coordinate_bounds();
        let mut narrow = false;
        for i in 0..=100 {
            let state = plan.sample(plan.duration_s() * i as f64 / 100.0);
            let p = state.position;
            let radius = cfg.robot_radius_m;
            narrow |= p.x_m - radius < min.x_m
                || p.x_m + radius > max.x_m
                || p.y_m - radius < min.y_m
                || p.y_m + radius > max.y_m
                || obstacles.iter().any(|o| match o.shape {
                    Shape::Rectangle { min, max } => {
                        let x = (min.x_m - p.x_m).max(p.x_m - max.x_m).max(0.0);
                        let y = (min.y_m - p.y_m).max(p.y_m - max.y_m).max(0.0);
                        x.hypot_p(y) < radius
                    }
                    _ => false,
                });
            for cross in &cfg.cross_order {
                if state.velocity.magnitude() > 1e-6
                    && tempo_core::geometry::point_in_shape(
                        p,
                        &cfg.pack.terrain[cross.terrain_index as usize]
                            .obstacle
                            .shape,
                    )
                {
                    assert!(
                        wrap_pi(
                            state.target_heading_rad - cross.target.unwrap().heading_rad.unwrap()
                        )
                        .abs()
                            < 1e-8,
                        "missed crossing heading in case {case}: {state:?}"
                    );
                }
            }
        }
        narrow_legs += usize::from(narrow);
        for (i, key) in cfg.heading.keyframes.iter().enumerate() {
            if cfg
                .heading
                .keyframes
                .get(i + 1)
                .is_some_and(|next| next.at_fraction == key.at_fraction)
                || key.at_fraction == 0.0
            {
                continue;
            }
            assert!(
                wrap_pi(
                    plan.sample(plan.time_at_distance_fraction(key.at_fraction))
                        .target_heading_rad
                        - key.angle_rad
                )
                .abs()
                    < 1e-8,
                "missed deadline in case {case}: {key:?}"
            );
        }
    }
    assert!(
        planned.iter().all(|&count| count >= cases / 64),
        "{planned:?}"
    );
    eprintln!("random narrow-turn routes: {cases} generated; off/on plans by family {planned:?}; tied={tied}, extended={extensions}, changing headings={changed_headings}, multiple keys={multiple}, narrow legs={narrow_legs}, tied fractions 0/0.5/1={tied_fractions:?}");
}

#[test]
fn differential_heading_ignores_the_holonomic_hold_option() {
    let mut cfg = corridor(8.0, std::f64::consts::FRAC_PI_2);
    cfg.follower_kind = FollowerKind::Differential;
    cfg.heading.no_narrow_turns = false;
    let start = Point2d::new(2.0, 2.0);
    let ordinary = Replanner::plan_route(&cfg, start).unwrap();
    cfg.heading.no_narrow_turns = true;
    let held = Replanner::plan_route(&cfg, start).unwrap();
    assert_eq!(ordinary.duration_s().to_bits(), held.duration_s().to_bits());
    for i in 0..=1000 {
        let t = ordinary.duration_s() * i as f64 / 1000.0;
        assert_eq!(ordinary.sample(t), held.sample(t));
    }
    assert_eq!(held.narrow_turn_warning(), None);
}

#[test]
fn narrow_corridor_preserves_a_safe_sideways_held_footprint() {
    let mut cfg = corridor(8.0, std::f64::consts::FRAC_PI_2);
    cfg.heading.start_heading_rad = std::f64::consts::FRAC_PI_2;
    cfg.robot_footprint = RobotFootprint::new(
        vec![
            Point2d::new(-0.2, -0.8),
            Point2d::new(0.2, -0.8),
            Point2d::new(0.2, 0.8),
            Point2d::new(-0.2, 0.8),
        ],
        RobotExtension::none(),
    );
    for enabled in [false, true] {
        cfg.heading.no_narrow_turns = enabled;
        let plan = Replanner::plan_route(&cfg, Point2d::new(2.0, 2.0))
            .expect("a sideways footprint fits the corridor");
        for i in 0..=1000 {
            let t = plan.duration_s() * i as f64 / 1000.0;
            assert!((plan.sample(t).position.y_m - 2.0).abs() < 1e-10);
            assert!(
                (plan.sample(t).target_heading_rad - std::f64::consts::FRAC_PI_2).abs() < 1e-10
            );
            assert!(plan.angular_velocity_at(t).abs() < 1e-10);
        }
    }
}

#[test]
fn trench_turn_overlaps_fast_translation() {
    let cfg = config(Point2d::new(6.3, 7.35), std::f64::consts::FRAC_PI_2, true);
    let plan = Replanner::plan_route(&cfg, Point2d::new(2.5, 7.35)).unwrap();
    check_hold(&plan);
    check_angular_limits(&plan, 2.0, 4.0);
    assert!(plan.duration_s() < 2.43, "drive time {}", plan.duration_s());
    let mut entry_speed = 0.0_f64;
    for i in 0..=4000 {
        let t = plan.duration_s() * i as f64 / 4000.0;
        let s = plan.sample(t);
        if (3.7..3.75).contains(&s.position.x_m) {
            entry_speed = entry_speed.max(s.velocity.magnitude());
        }
        assert!(s.velocity.magnitude() <= 5.0 + 1e-8);
        assert!(s.acceleration.magnitude() <= 6.0 + 1e-5);
    }
    assert!(entry_speed > 3.5, "entry speed {entry_speed}");
}

#[test]
fn fractional_heading_deadlines_follow_retimed_translation() {
    for fraction in [0.4, 0.5, 0.6] {
        let mut cfg = config(Point2d::new(6.3, 7.35), std::f64::consts::FRAC_PI_2, true);
        cfg.heading.keyframes[0].at_fraction = fraction;
        let plan = Replanner::plan_route(&cfg, Point2d::new(2.5, 7.35)).unwrap();
        let time = plan.time_at_distance_fraction(fraction);
        let angle = plan.sample(time).target_heading_rad;
        assert!(
            (angle - std::f64::consts::FRAC_PI_2).abs() < 1e-9,
            "fraction {fraction}: heading {angle} at {time} s"
        );
        check_hold(&plan);
        check_angular_limits(&plan, 2.0, 4.0);
    }
}

fn inside_crossing_config() -> ReplannerConfig {
    use tempo_core::traversal::{Crossing, CrossingTarget};
    let mut cfg = config(Point2d::new(8.0, 2.0), 0.0, true);
    cfg.heading.keyframes.clear();
    cfg.pack = Arc::new(
        parse_game_pack(
            r#"
[meta]
name = "Inside crossing"
year = 2026
version = 1
[field]
lengthM = 12
widthM = 4
origin = "alwaysBlue"
[[terrain]]
id = "crossing"
shape = "rectangle"
minM = [4, 1.5]
maxM = [6, 2.5]
"#,
        )
        .unwrap(),
    );
    cfg.cross_order.push(Crossing {
        terrain_index: 0,
        allowance_m: 0.0,
        anchor: true,
        target: Some(CrossingTarget::new(
            Point2d::new(5.5, 2.0),
            Some(std::f64::consts::FRAC_PI_2),
        )),
    });
    cfg
}

#[test]
fn required_crossing_heading_from_inside_terrain_is_preserved() {
    let mut cfg = inside_crossing_config();
    let plan = Replanner::plan_route(&cfg, Point2d::new(5.0, 2.0)).expect("inside crossing plan");
    assert!(plan.sample(0.0).target_heading_rad.abs() < 1e-9);
    let mut observed = false;
    for i in 0..=2000 {
        let s = plan.sample(plan.duration_s() * i as f64 / 2000.0);
        if (5.49..6.5).contains(&s.position.x_m) {
            assert!(
                (s.target_heading_rad - std::f64::consts::FRAC_PI_2).abs() < 1e-9,
                "crossing heading {} at {}",
                s.target_heading_rad,
                s.position.x_m
            );
            observed = true;
        }
    }
    assert!(observed);
    check_angular_limits(&plan, 2.0, 4.0);
    cfg.heading.keyframes.push(RotationKeyframe {
        at_fraction: 0.5,
        angle_rad: std::f64::consts::FRAC_PI_2,
        max_turn_rate_rad_s: None,
        max_turn_acceleration_rad_s2: None,
    });
    let deadline = Replanner::plan_route(&cfg, Point2d::new(5.0, 2.0)).unwrap();
    assert!(
        (deadline
            .sample(deadline.time_at_distance_fraction(0.5))
            .target_heading_rad
            - std::f64::consts::FRAC_PI_2)
            .abs()
            < 1e-9
    );
}

#[test]
fn required_alignment_inside_a_narrow_span_reports_the_exception() {
    let mut cfg = inside_crossing_config();
    cfg.cross_order[0].target.as_mut().unwrap().heading_rad = Some(0.05);
    let obstacle_pack = parse_game_pack(
        r#"
[meta]
name = "Alignment clearance"
year = 2026
version = 1
[field]
lengthM = 12
widthM = 4
origin = "alwaysBlue"
[[obstacles]]
id = "upper"
shape = "rectangle"
minM = [4.3, 2.5]
maxM = [5.0, 4.0]
"#,
    )
    .unwrap();
    cfg.custom_obstacles = obstacle_pack.obstacles;
    let plan = Replanner::plan_route(&cfg, Point2d::new(5.0, 2.0)).unwrap();
    assert_eq!(
        plan.narrow_turn_warning(),
        Some(tempo_core::trajectory::NarrowTurnWarning::HoldRelaxed)
    );
    let aligned = plan.sample((6.0_f64 * 0.05 / 4.0).sqrt() + 1e-8);
    assert!((aligned.target_heading_rad - 0.05).abs() < 1e-9);
    check_angular_limits(&plan, 2.0, 4.0);
}

#[test]
fn crossing_hold_cannot_override_an_authored_heading_deadline() {
    let mut cfg = inside_crossing_config();
    cfg.heading.start_heading_rad = std::f64::consts::FRAC_PI_2;
    cfg.heading.keyframes.push(RotationKeyframe {
        at_fraction: 0.5,
        angle_rad: 0.0,
        max_turn_rate_rad_s: None,
        max_turn_acceleration_rad_s2: None,
    });
    let start = Point2d::new(5.0, 2.0);
    if let Some(plan) = Replanner::plan_route(&cfg, start) {
        panic!(
            "conflicting heading accepted: T={}, heading at T/2={}",
            plan.duration_s(),
            plan.sample(plan.duration_s() * 0.5).target_heading_rad
        );
    }
    let cache = tempo_core::pathfinding::PlanGraphCache::deferring();
    for _ in 0..2 {
        assert!(Replanner::plan_route_cached(&cfg, start, Some(&cache)).is_none());
    }
    cfg.heading.keyframes[0].angle_rad = std::f64::consts::FRAC_PI_2;
    let plan = Replanner::plan_route_cached(&cfg, start, Some(&cache)).unwrap();
    assert!(
        (plan.sample(plan.duration_s() * 0.5).target_heading_rad
            - cfg.heading.keyframes[0].angle_rad)
            .abs()
            < 1e-9
    );
}

#[test]
fn a_required_safe_partial_turn_inside_a_narrow_span_takes_priority() {
    let angle = 0.05;
    let mut cfg = corridor(5.5, angle);
    let start = Point2d::new(4.5, 2.0);
    cfg.heading.no_narrow_turns = false;
    let original = Replanner::plan_route(&cfg, start).unwrap();
    cfg.heading.no_narrow_turns = true;
    let plan = Replanner::plan_route(&cfg, start).expect("required partial turn fits");
    check_angular_limits(&plan, 2.0, 4.0);
    assert_eq!(
        plan.narrow_turn_warning(),
        Some(tempo_core::trajectory::NarrowTurnWarning::HoldRelaxed)
    );
    assert_eq!(plan.duration_s().to_bits(), original.duration_s().to_bits());
    for i in 0..=100 {
        let time = plan.duration_s() * i as f64 / 100.0;
        assert_eq!(plan.sample(time), original.sample(time));
    }
    assert!((plan.sample(plan.duration_s()).target_heading_rad - angle).abs() < 1e-9);
}

#[test]
fn turn_uses_the_roomier_side_without_slowing_the_whole_leg() {
    for (start, end, expected) in [(1.0, 6.8, std::f64::consts::FRAC_PI_2), (3.2, 10.0, 0.0)] {
        let cfg = corridor(end, std::f64::consts::FRAC_PI_2);
        let plan = Replanner::plan_route(&cfg, Point2d::new(start, 2.0)).unwrap();
        check_angular_limits(&plan, 2.0, 4.0);
        for i in 0..1000 {
            let t = plan.duration_s() * i as f64 / 1000.0;
            let sample = plan.sample(t);
            if (4.0..6.0).contains(&sample.position.x_m) {
                assert!(
                    wrap_pi(sample.target_heading_rad - expected).abs()
                        < std::f64::consts::FRAC_PI_4,
                    "{start} to {end}: {sample:?}"
                );
                assert!(plan.angular_velocity_at(t).abs() < 1e-9);
            }
        }
    }
}

#[test]
fn incompatible_end_heading_and_turn_inside_a_passage_are_refused() {
    // from 2 m the 45 degree turn cannot finish before the passage begins
    let cfg = corridor(5.0, std::f64::consts::FRAC_PI_4);
    assert!(Replanner::plan_route(&cfg, Point2d::new(2.0, 2.0)).is_none());
    let cfg = corridor(5.5, std::f64::consts::FRAC_PI_2);
    assert!(Replanner::plan_route(&cfg, Point2d::new(4.5, 2.0)).is_none());
    let cfg = corridor(5.5, 0.0);
    assert!(Replanner::plan_route(&cfg, Point2d::new(4.5, 2.0)).is_some());
}

#[test]
fn short_approach_slows_enough_to_finish_before_an_inside_destination() {
    let cfg = corridor(5.0, std::f64::consts::FRAC_PI_2);
    let start = Point2d::new(3.2, 2.0);
    let plan = Replanner::plan_route(&cfg, start).unwrap();
    check_angular_limits(&plan, 2.0, 4.0);
    let mut held = cfg.clone();
    held.heading.keyframes.clear();
    let straight = Replanner::plan_route(&held, start).unwrap();
    assert!(plan.duration_s() > straight.duration_s());
    assert!(
        wrap_pi(plan.sample(plan.duration_s()).target_heading_rad - std::f64::consts::FRAC_PI_2)
            .abs()
            < 1e-9
    );
}

#[test]
fn separate_passages_allow_a_turn_between_them() {
    let mut cfg = corridor(10.0, std::f64::consts::PI);
    let mut pack = (*cfg.pack).clone();
    for obstacle in &mut pack.obstacles {
        if let tempo_core::field::Shape::Rectangle { min, max } = &mut obstacle.shape {
            min.x_m = 3.0;
            max.x_m = 4.0;
        }
    }
    let mut second = pack.obstacles.clone();
    for obstacle in &mut second {
        obstacle.id.push_str("Second");
        if let tempo_core::field::Shape::Rectangle { min, max } = &mut obstacle.shape {
            min.x_m = 7.0;
            max.x_m = 8.0;
        }
    }
    pack.obstacles.extend(second);
    cfg.pack = Arc::new(pack);
    cfg.heading.keyframes.insert(
        0,
        RotationKeyframe {
            at_fraction: 0.5,
            angle_rad: std::f64::consts::FRAC_PI_2,
            max_turn_rate_rad_s: Some(1.0),
            max_turn_acceleration_rad_s2: None,
        },
    );
    let plan = Replanner::plan_route(&cfg, Point2d::new(1.0, 2.0)).unwrap();
    check_angular_limits(&plan, 1.0, 4.0);
    for key in &cfg.heading.keyframes {
        assert!(
            wrap_pi(
                plan.sample(plan.time_at_distance_fraction(key.at_fraction))
                    .target_heading_rad
                    - key.angle_rad
            )
            .abs()
                < 1e-9
        );
    }
    for i in 0..1000 {
        let t = plan.duration_s() * i as f64 / 1000.0;
        let x = plan.sample(t).position.x_m;
        if (3.0..4.0).contains(&x) || (7.0..8.0).contains(&x) {
            assert!(plan.angular_velocity_at(t).abs() < 1e-9);
        }
    }
}

#[test]
fn zero_length_turn_in_a_passage_is_refused() {
    let cfg = corridor(5.0, std::f64::consts::FRAC_PI_2);
    assert!(Replanner::plan_route(&cfg, Point2d::new(5.0, 2.0)).is_none());
}

#[test]
fn footprint_extension_expands_the_physical_hold_span() {
    let start = Point2d::new(1.0, 2.0);
    let mut small = corridor(10.0, std::f64::consts::FRAC_PI_2);
    small.robot_footprint = RobotFootprint::new(
        vec![
            Point2d::new(-0.2, -0.2),
            Point2d::new(0.2, -0.2),
            Point2d::new(0.2, 0.2),
            Point2d::new(-0.2, 0.2),
        ],
        RobotExtension::none(),
    );
    let free = Replanner::plan_route(&small, start).unwrap();
    let mut extended = small.clone();
    extended.robot_footprint.as_mut().unwrap().extension.front_m = 0.4;
    let held = Replanner::plan_route(&extended, start).unwrap();
    let mut samples = 0;
    let mut free_turn: f64 = 0.0;
    for i in 0..1000 {
        let t = held.duration_s() * i as f64 / 1000.0;
        if (4.0..6.0).contains(&held.sample(t).position.x_m) {
            assert!(held.angular_velocity_at(t).abs() < 1e-9);
            samples += 1;
        }
        let t = free.duration_s() * i as f64 / 1000.0;
        if (4.0..6.0).contains(&free.sample(t).position.x_m) {
            free_turn = free_turn.max(free.angular_velocity_at(t).abs());
        }
    }
    assert!(samples > 10);
    assert!(free_turn > 0.1);
}

#[test]
#[ignore]
fn trench_evidence() {
    use std::io::Write;
    let mut output = std::env::var("TEMPO_NARROW_SAMPLES")
        .ok()
        .map(|p| std::fs::File::create(p).unwrap());
    if let Some(out) = output.as_mut() {
        writeln!(out, "enabled,time_s,x_m,y_m,heading_rad,omega_rad_s").unwrap();
    }
    for enabled in [false, true] {
        let cfg = config(
            Point2d::new(6.3, 7.35),
            std::f64::consts::FRAC_PI_2,
            enabled,
        );
        let start = Point2d::new(2.5, 7.35);
        let plan = Replanner::plan_route(&cfg, start).unwrap();
        let mut times = Vec::new();
        for _ in 0..101 {
            let now = std::time::Instant::now();
            std::hint::black_box(Replanner::plan_route(&cfg, start).unwrap());
            times.push(now.elapsed().as_nanos());
        }
        times.sort_unstable();
        let mut peak = 0.0_f64;
        let mut min_heading = f64::INFINITY;
        let mut max_heading = f64::NEG_INFINITY;
        for i in 0..=1000 {
            let t = plan.duration_s() * i as f64 / 1000.0;
            let sample = plan.sample(t);
            let omega = plan.angular_velocity_at(t);
            if (4.03..5.225).contains(&sample.position.x_m) {
                peak = peak.max(omega.abs());
                min_heading = min_heading.min(sample.target_heading_rad);
                max_heading = max_heading.max(sample.target_heading_rad);
            }
            if let Some(out) = output.as_mut() {
                writeln!(
                    out,
                    "{enabled},{t},{},{},{},{omega}",
                    sample.position.x_m, sample.position.y_m, sample.target_heading_rad
                )
                .unwrap();
            }
        }
        println!("enabled={enabled} drive_s={} plan_p50_us={} plan_p95_us={} trench_heading=[{min_heading},{max_heading}] peak_omega={peak}", plan.duration_s(), times[50] as f64 / 1000.0, times[95] as f64 / 1000.0);
    }
}

#[test]
#[ignore]
fn top_lane_evidence() {
    use std::io::Write;
    let mut output = std::env::var("TEMPO_NARROW_SAMPLES")
        .ok()
        .map(|p| std::fs::File::create(p).unwrap());
    if let Some(out) = output.as_mut() {
        writeln!(
            out,
            "enabled,time_s,x_m,y_m,heading_rad,omega_rad_s,field_clearance_m,narrow"
        )
        .unwrap();
    }
    for enabled in [false, true] {
        let cfg = top_lane_config(enabled);
        let start = Point2d::new(0.94, 7.489);
        let plan = Replanner::plan_route(&cfg, start).unwrap();
        let mut times = Vec::new();
        for _ in 0..101 {
            let now = std::time::Instant::now();
            std::hint::black_box(Replanner::plan_route(&cfg, start).unwrap());
            times.push(now.elapsed().as_nanos());
        }
        times.sort_unstable();
        let mut peak = 0.0_f64;
        let mut inward = 0.0_f64;
        let mut least_clearance = f64::INFINITY;
        let corners = cfg.robot_footprint.as_ref().unwrap().effective_vertices();
        for i in 0..=2000 {
            let t = plan.duration_s() * i as f64 / 2000.0;
            let s = plan.sample(t);
            let omega = plan.angular_velocity_at(t);
            let narrow = cfg.pack.width_m - s.position.y_m < cfg.robot_radius_m;
            if narrow {
                peak = peak.max(omega.abs());
            }
            inward = inward.max(7.489 - s.position.y_m);
            let (sin, cos) = s.target_heading_rad.sin_cos_p();
            let clearance = corners
                .iter()
                .map(|p| cfg.pack.width_m - (s.position.y_m + p.x_m * sin + p.y_m * cos))
                .fold(f64::INFINITY, f64::min);
            least_clearance = least_clearance.min(clearance);
            if let Some(out) = output.as_mut() {
                writeln!(
                    out,
                    "{enabled},{t},{},{},{},{omega},{clearance},{narrow}",
                    s.position.x_m, s.position.y_m, s.target_heading_rad
                )
                .unwrap();
            }
        }
        println!("enabled={enabled} drive_s={} plan_p50_us={} plan_p95_us={} peak_narrow_omega={peak} inward_m={inward} minimum_field_clearance_m={least_clearance} warning={:?}",
            plan.duration_s(), times[50] as f64 / 1000.0, times[95] as f64 / 1000.0,
            plan.narrow_turn_warning());
    }
}

#[test]
fn required_headings_override_a_narrow_hold() {
    for fraction in [0.0, 0.4, 0.5, 0.6, 1.0] {
        let mut cfg = config(Point2d::new(6.3, 7.35), std::f64::consts::FRAC_PI_2, true);
        cfg.heading.keyframes[0].at_fraction = fraction;
        let plan = Replanner::plan_route(&cfg, Point2d::new(2.5, 7.35)).unwrap();
        check_hold(&plan);
        check_angular_limits(&plan, 2.0, 4.0);
        if fraction > 0.0 {
            assert!(
                (plan
                    .sample(plan.time_at_distance_fraction(fraction))
                    .target_heading_rad
                    - std::f64::consts::FRAC_PI_2)
                    .abs()
                    < 1e-8,
                "{fraction}"
            );
        }
    }
    let mut cfg = inside_crossing_config();
    cfg.heading.keyframes.push(RotationKeyframe {
        at_fraction: 0.5,
        angle_rad: std::f64::consts::FRAC_PI_2,
        max_turn_rate_rad_s: None,
        max_turn_acceleration_rad_s2: None,
    });
    let plan = Replanner::plan_route(&cfg, Point2d::new(5.0, 2.0)).unwrap();
    check_angular_limits(&plan, 2.0, 4.0);
    for i in 0..=2000 {
        let s = plan.sample(plan.duration_s() * i as f64 / 2000.0);
        if s.position.x_m > 5.01 && s.position.x_m < 6.5 {
            assert!((s.target_heading_rad - std::f64::consts::FRAC_PI_2).abs() < 1e-8);
        }
    }
}

#[test]
fn trench_departure_with_a_curved_via_holds() {
    for margin in [0.0, 0.1] {
        let mut cfg = config(Point2d::new(8.0, 4.5), std::f64::consts::FRAC_PI_2, true);
        cfg.via_points = vec![Point2d::new(6.3, 7.35)];
        cfg.obstacle_margin_m = margin;
        let plan = Replanner::plan_route(&cfg, Point2d::new(2.5, 7.35)).unwrap();
        check_hold(&plan);
        check_angular_limits(&plan, 2.0, 4.0);
        assert!(
            (plan.sample(plan.duration_s()).target_heading_rad - std::f64::consts::FRAC_PI_2).abs()
                < 1e-9
        );
    }
}

#[path = "support/narrow_routes.rs"]
mod narrow_routes;

#[test]
fn shipped_routes_hold_inside_narrow_spans_or_report_the_exception() {
    let pack = narrow_routes::pack();
    let mut narrow_legs = 0;
    let mut planned = 0;
    for (case, request) in narrow_routes::requests().iter().enumerate() {
        for leg in 0..request["targets"].as_array().unwrap().len() {
            let (start, cfg) = narrow_routes::config(&pack, request, leg);
            let plan = Replanner::plan_route(&cfg, start)
                .unwrap_or_else(|| panic!("case {case}, leg {}: no route", leg + 1));
            planned += 1;
            if !cfg.heading.no_narrow_turns {
                continue;
            }
            let mut narrow = false;
            for i in 0..=2000 {
                let time = plan.duration_s() * i as f64 / 2000.0;
                if narrow_routes::narrow(&cfg, start, plan.sample(time).position) {
                    narrow = true;
                    assert!(
                        plan.angular_velocity_at(time).abs() < 1e-8
                            || plan.narrow_turn_warning().is_some(),
                        "case {case}, leg {}, time {time}: unreported narrow turn",
                        leg + 1
                    );
                }
            }
            narrow_legs += usize::from(narrow);
            if case < 3 {
                assert!(
                    plan.narrow_turn_warning()
                        != Some(tempo_core::trajectory::NarrowTurnWarning::HoldRelaxed),
                    "case {case}: the authored route admits a held schedule on leg {}",
                    leg + 1
                );
            }
        }
    }
    assert_eq!(planned, 100, "narrow legs {narrow_legs}");
    assert!(narrow_legs >= 25, "narrow legs {narrow_legs}");
}

#[test]
#[ignore = "paired release planning measurements"]
fn shipped_narrow_planning_time() {
    let pack = narrow_routes::pack();
    let cases: Vec<_> = narrow_routes::requests()
        .iter()
        .enumerate()
        .filter(|(i, _)| *i < 4 || *i % 4 == 0)
        .flat_map(|(_, request)| {
            (0..4)
                .map(|leg| narrow_routes::config(&pack, request, leg))
                .collect::<Vec<_>>()
        })
        .collect();
    for enabled in [false, true] {
        let mut cases = cases.clone();
        for (_, cfg) in &mut cases {
            cfg.heading.no_narrow_turns &= enabled;
        }
        let now = std::time::Instant::now();
        for _ in 0..8 {
            for (start, cfg) in &cases {
                std::hint::black_box(Replanner::plan_route(cfg, *start));
            }
        }
        println!(
            "enabled={enabled} ns={} plans={}",
            now.elapsed().as_nanos(),
            cases.len() * 8
        );
    }
}

#[path = "support/narrow_boundaries.rs"]
mod narrow_boundaries;

#[test]
fn physically_clear_short_legs_preserve_drive_time() {
    for (case, (text, request)) in narrow_boundaries::cases().into_iter().enumerate() {
        let pack = Arc::new(parse_game_pack(&text).unwrap());
        let (start, cfg) = narrow_routes::config(&pack, &request, 0);
        let mut original = cfg.clone();
        original.obstacle_margin_m = 0.0;
        let original = Replanner::plan_route(&original, start).unwrap();
        let plan = Replanner::plan_route(&cfg, start).unwrap();
        assert_eq!(
            plan.duration_s().to_bits(),
            original.duration_s().to_bits(),
            "case {case}: {} != {}",
            plan.duration_s(),
            original.duration_s()
        );
        assert_ne!(
            plan.narrow_turn_warning(),
            Some(tempo_core::trajectory::NarrowTurnWarning::BoundaryClearance)
        );
        for i in 0..=240 {
            let time = original.duration_s() * i as f64 / 240.0;
            if plan.narrow_turn_warning()
                == Some(tempo_core::trajectory::NarrowTurnWarning::HoldRelaxed)
            {
                assert_eq!(plan.sample(time), original.sample(time), "case {case}");
            }
            let position = original.sample(time).position;
            let radius = cfg.robot_radius_m;
            assert!(position.x_m >= radius && position.x_m <= 10.0 - radius);
            assert!(position.y_m >= radius && position.y_m <= 8.0 - radius);
            for obstacle in &pack.obstacles {
                let tempo_core::field::Shape::Rectangle { min, max } = obstacle.shape else {
                    panic!("rectangular obstacle");
                };
                let dx = (min.x_m - position.x_m)
                    .max(position.x_m - max.x_m)
                    .max(0.0);
                let dy = (min.y_m - position.y_m)
                    .max(position.y_m - max.y_m)
                    .max(0.0);
                assert!(dx.hypot_p(dy) > radius);
            }
            if narrow_routes::narrow(&cfg, start, plan.sample(time).position) {
                assert!(
                    plan.angular_velocity_at(time).abs() < 1e-8
                        || plan.narrow_turn_warning().is_some()
                );
            }
        }
    }
}

#[test]
#[ignore = "paired per-leg release planning measurements"]
fn clear_short_leg_planning_time() {
    if let Some(path) = std::env::var_os("TEMPO_CLEAR_LEG_DUMP") {
        std::fs::write(
            path,
            serde_json::to_vec(&narrow_boundaries::cases()).unwrap(),
        )
        .unwrap();
    }
    for (case, (text, request)) in narrow_boundaries::cases().into_iter().enumerate() {
        let pack = Arc::new(parse_game_pack(&text).unwrap());
        let (start, cfg) = narrow_routes::config(&pack, &request, 0);
        let plan = Replanner::plan_route(&cfg, start).unwrap();
        let count = 64;
        let now = std::time::Instant::now();
        for _ in 0..count {
            std::hint::black_box(Replanner::plan_route(&cfg, start).unwrap());
        }
        println!(
            "case={case} ns={} plans={count} drive_s={}",
            now.elapsed().as_nanos(),
            plan.duration_s()
        );
    }
}
