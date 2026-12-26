use serde_json::{json, Value};
use std::sync::Arc;
use tempo_core::{
    field::{parse_game_pack, Alliance, GamePack, Point2d, RobotExtension, RobotFootprint, Shape},
    follower::{FollowerGains, FollowerKind},
    geometry::point_in_shape,
    portable_math::PortableMath,
    replanner::{ReplanSettings, ReplannerConfig},
    rotation::{HeadingSpec, RotationKeyframe},
    spline::SegmentMode,
    trajectory::TrajectoryConstraints,
};

pub fn pack_text() -> String {
    std::fs::read_to_string(
        std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../assets/fields/rebuilt-2026.toml"),
    )
    .unwrap()
}

pub fn pack() -> Arc<GamePack> {
    Arc::new(parse_game_pack(&pack_text()).unwrap())
}

pub fn requests() -> Vec<Value> {
    let fixture: Value = serde_json::from_str(
        &std::fs::read_to_string(
            std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
                .join("../../tests/fixtures/planning/narrowTurns/shippedRoute.json"),
        )
        .unwrap(),
    )
    .unwrap();
    let mut seed = 0x6e61_7272_6f77_3236_u64;
    let mut random = || {
        seed ^= seed << 13;
        seed ^= seed >> 7;
        seed ^= seed << 17;
        (seed >> 11) as f64 / (1_u64 << 53) as f64
    };
    let mut requests = Vec::new();
    for case in 0..25 {
        let mut request = fixture["request"].clone();
        if case > 0 {
            let half_x = 0.38 + 0.06 * random();
            let half_y = 0.38 + 0.06 * random();
            request["footprint"]["vertices"] = json!([
                [-half_x, -half_y],
                [half_x, -half_y],
                [half_x, half_y],
                [-half_x, half_y]
            ]);
            request["obstacle_margin_m"] = json!(if case % 4 == 0 {
                0.0
            } else {
                0.05 + 0.10 * random()
            });
            request["start"]["heading"] = json!((random() - 0.5) * std::f64::consts::TAU);
            for target in request["targets"].as_array_mut().unwrap() {
                target["x"] = json!(target["x"].as_f64().unwrap() + (random() - 0.5) * 0.6);
                target["y"] = json!(target["y"].as_f64().unwrap() + (random() - 0.5) * 0.6);
                target["no_narrow_turns"] = json!(random() < 0.75);
            }
            for key in request["keyframes"].as_array_mut().unwrap() {
                key["angle"] = json!((random() - 0.5) * std::f64::consts::TAU);
            }
            // Terrain endpoints exercise the same exemption as a robot leaving a bump.
            if case % 6 == 0 {
                request["targets"][1]["x"] = json!(4.5);
                request["targets"][1]["y"] = json!(5.5);
            }
        }
        requests.push(request);
    }
    requests
}

pub fn point(value: &Value) -> Point2d {
    Point2d::new(value["x"].as_f64().unwrap(), value["y"].as_f64().unwrap())
}

pub fn config(pack: &Arc<GamePack>, request: &Value, leg: usize) -> (Point2d, ReplannerConfig) {
    let start = if leg == 0 {
        &request["start"]
    } else {
        &request["targets"][leg - 1]
    };
    let target = &request["targets"][leg];
    let mut heading = HeadingSpec::hold(request["start"]["heading"].as_f64().unwrap());
    for key in request["keyframes"].as_array().unwrap() {
        let segment = key["seg"].as_u64().unwrap() as usize;
        if segment <= leg {
            heading.start_heading_rad = key["angle"].as_f64().unwrap();
        } else if segment == leg + 1 {
            heading.keyframes.push(RotationKeyframe {
                at_fraction: key["at"].as_f64().unwrap(),
                angle_rad: key["angle"].as_f64().unwrap(),
                max_turn_rate_rad_s: None,
                max_turn_acceleration_rad_s2: None,
            });
        }
    }
    heading.no_narrow_turns = target["no_narrow_turns"].as_bool().unwrap_or(false);
    heading.max_angular_velocity_rad_s = request["max_angular_velocity_rad_s"].as_f64().unwrap();
    heading.max_angular_acceleration_rad_s2 =
        request["max_angular_acceleration_rad_s2"].as_f64().unwrap();
    let footprint = RobotFootprint::new(
        request["footprint"]["vertices"]
            .as_array()
            .unwrap()
            .iter()
            .map(|v| Point2d::new(v[0].as_f64().unwrap(), v[1].as_f64().unwrap()))
            .collect(),
        RobotExtension::none(),
    )
    .unwrap();
    (
        point(start),
        ReplannerConfig {
            pack: Arc::clone(pack),
            alliance: Alliance::Blue,
            robot_radius_m: footprint.circumradius_m(),
            robot_footprint: Some(footprint),
            obstacle_margin_m: request["obstacle_margin_m"].as_f64().unwrap(),
            constraints: TrajectoryConstraints {
                max_velocity_mps: request["constraints"]["max_velocity_mps"].as_f64().unwrap(),
                max_acceleration_mps2: request["constraints"]["max_acceleration_mps2"]
                    .as_f64()
                    .unwrap(),
                max_centripetal_mps2: request["constraints"]["max_centripetal_mps2"]
                    .as_f64()
                    .unwrap(),
                ..TrajectoryConstraints::defaults()
            },
            heading,
            end_position: point(target),
            gains: FollowerGains::defaults(),
            settings: ReplanSettings::default(),
            avoid_zone_mask: 0,
            custom_obstacles: Vec::new(),
            keep_in: Vec::new(),
            cross_order: Vec::new(),
            terrain_cross_speed_mps: Vec::new(),
            follower_kind: FollowerKind::Trajectory,
            track_m: 0.6096,
            curve_mode: SegmentMode::Smooth,
            via_points: Vec::new(),
            via_speed_caps: Vec::new(),
            leg_curve_modes: Vec::new(),
            boundary_tangents: [None; 2],
            biased_boundaries: [false; 2],
            curve: None,
            follower_latency_s: 0.0,
        },
    )
}

pub fn narrow(config: &ReplannerConfig, start: Point2d, p: Point2d) -> bool {
    let r = config.robot_radius_m + config.obstacle_margin_m - 1e-7;
    let (min, max) = config.pack.coordinate_bounds();
    if p.x_m - r < min.x_m || p.x_m + r > max.x_m || p.y_m - r < min.y_m || p.y_m + r > max.y_m {
        return true;
    }
    let (hard, _) = config
        .pack
        .planning_sets(config.alliance, config.avoid_zone_mask, 0);
    hard.iter().any(|o| {
        if config.pack.terrain.iter().any(|terrain| {
            std::ptr::eq(*o, &terrain.obstacle)
                && (point_in_shape(start, &o.shape)
                    || point_in_shape(config.end_position, &o.shape))
        }) {
            return false;
        }
        match o.shape {
            Shape::Rectangle { min, max } => {
                let dx = (min.x_m - p.x_m).max(p.x_m - max.x_m).max(0.0);
                let dy = (min.y_m - p.y_m).max(p.y_m - max.y_m).max(0.0);
                dx.hypot_p(dy) < r
            }
            _ => panic!("shipped clearance oracle requires rectangles"),
        }
    })
}
