use std::sync::Arc;

use serde::{Deserialize, Serialize};
use tempo_core::field::{
    parse_game_pack, Alliance, GamePack, KeepIn, Obstacle, Point2d, RobotExtension, RobotFootprint,
    Shape,
};
use tempo_core::follower::{FollowerGains, FollowerKind};
use tempo_core::geometry::{outline_box_clearance, outline_shape_clearance, point_in_shape};
use tempo_core::pathfinding::PlanGraphCache;
use tempo_core::portable_math::PortableMath;
use tempo_core::replanner::{segment_cross_mask, ReplanSettings, Replanner, ReplannerConfig};
use tempo_core::rotation::{HeadingSpec, RotationKeyframe};
use tempo_core::spline::SegmentMode;
use tempo_core::trajectory::{Trajectory, TrajectoryConstraints};
use tempo_core::traversal::{Crossing, CrossingTarget};

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub struct RuntimeFeatures {
    pub preplan_ahead: bool,
    pub latency: bool,
    pub simulated_physics: bool,
    pub aim_mask: u64,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Scenario {
    pub seed: u64,
    pub pack: String,
    pub start: Point2d,
    pub targets: Vec<Point2d>,
    pub caps: Vec<f64>,
    pub limits: [f64; 6],
    #[serde(deserialize_with = "read_heading")]
    pub heading: HeadingSpec,
    pub footprint: RobotFootprint,
    pub margin: f64,
    pub differential: bool,
    pub straight: bool,
    pub avoid_mask: u64,
    pub keep_in: Option<[f64; 4]>,
    pub avoid: Option<[f64; 4]>,
    pub crossing: Option<(u32, Option<(Point2d, f64)>)>,
    pub crossing_speed: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub runtime_features: Option<RuntimeFeatures>,
}

/// JSON null preserves an unbounded angular limit in saved reproducers.
fn read_heading<'de, D: serde::Deserializer<'de>>(input: D) -> Result<HeadingSpec, D::Error> {
    let mut value = serde_json::Value::deserialize(input)?;
    let velocity = value
        .get("max_angular_velocity_rad_s")
        .is_some_and(serde_json::Value::is_null);
    let acceleration = value
        .get("max_angular_acceleration_rad_s2")
        .is_some_and(serde_json::Value::is_null);
    if velocity {
        value["max_angular_velocity_rad_s"] = serde_json::json!(0.0);
    }
    if acceleration {
        value["max_angular_acceleration_rad_s2"] = serde_json::json!(0.0);
    }
    let mut heading = HeadingSpec::deserialize(value).map_err(serde::de::Error::custom)?;
    if velocity {
        heading.max_angular_velocity_rad_s = f64::INFINITY;
    }
    if acceleration {
        heading.max_angular_acceleration_rad_s2 = f64::INFINITY;
    }
    Ok(heading)
}

struct Rng(u64);

impl Rng {
    fn word(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9e37_79b9_7f4a_7c15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
        z ^ (z >> 31)
    }

    fn pick(&mut self, n: usize) -> usize {
        (self.word() % n as u64) as usize
    }

    fn between(&mut self, lo: f64, hi: f64) -> f64 {
        lo + (hi - lo) * (self.word() >> 11) as f64 / (1u64 << 53) as f64
    }

    fn point(&mut self, pack: &GamePack, radius: f64, avoid: Option<&Shape>) -> Point2d {
        for _ in 0..1000 {
            let p = Point2d::new(
                self.between(radius, pack.length_m - radius),
                self.between(radius, pack.width_m - radius),
            );
            if avoid.map_or(true, |shape| shape_distance(p, shape) > radius + 0.001)
                && pack
                    .obstacles_for_planning(Alliance::Blue, u64::MAX)
                    .all(|o| {
                        !point_in_shape(p, &o.shape) && shape_distance(p, &o.shape) > radius + 0.001
                    })
            {
                return p;
            }
        }
        Point2d::new(radius, radius)
    }
}

impl Scenario {
    pub fn runtime_features(&self) -> RuntimeFeatures {
        self.runtime_features.unwrap_or_else(|| RuntimeFeatures {
            preplan_ahead: self.seed % 2 != 0,
            latency: self.seed % 5 == 0,
            simulated_physics: self.seed % 5 == 2,
            aim_mask: (0..self.targets.len()).fold(0, |mask, index| {
                mask | (u64::from((self.seed + index as u64) % 4 == 1) << index)
            }),
        })
    }

    pub fn reduce(&self, error: &str) -> Self {
        let class = error.split_whitespace().next().unwrap();
        let mut current = self.clone();
        for field in 0..10 {
            let mut candidate = current.clone();
            match field {
                0 => candidate.heading.no_narrow_turns = false,
                1 => candidate.heading.keyframes.clear(),
                2 => candidate.crossing = None,
                3 => candidate.margin = 0.0,
                4 => candidate.keep_in = None,
                5 => candidate.avoid = None,
                6 => candidate.avoid_mask = 0,
                7 => candidate.footprint.extension = RobotExtension::none(),
                8 => candidate.limits[3..].fill(0.0),
                _ => candidate.caps.fill(candidate.limits[0]),
            }
            if check(&candidate).is_err_and(|found| found.split_whitespace().next() == Some(class))
            {
                current = candidate;
            }
        }
        loop {
            let mut changed = false;
            for index in 0..current.targets.len().saturating_sub(1) {
                let mut candidate = current.clone();
                candidate.targets.remove(index);
                candidate.caps.remove(index);
                if check(&candidate)
                    .is_err_and(|found| found.split_whitespace().next() == Some(class))
                {
                    current = candidate;
                    changed = true;
                    break;
                }
            }
            if !changed {
                break;
            }
        }
        current
    }

    pub fn generate(seed: u64) -> Self {
        let mut rng = Rng(seed ^ 0x728f_b456_9274_aa13);
        let mut pack = if seed % 2 == 0 {
            let root = std::env::var("TEMPO_SCENARIO_ROOT")
                .unwrap_or_else(|_| format!("{}/../..", env!("CARGO_MANIFEST_DIR")));
            std::fs::read_to_string(format!("{root}/assets/fields/rebuilt-2026.toml"))
                .expect("shipped rebuilt-2026 pack")
        } else {
            let mut text = String::from(
                "[meta]\nname=\"Generated\"\nyear=2026\nversion=1\n\
                 [field]\nlengthM=16.0\nwidthM=8.0\norigin=\"alwaysBlue\"\nsymmetry=\"none\"\n",
            );
            for i in 0..rng.pick(6) {
                let x = rng.between(2.0, 13.0);
                let y = rng.between(1.0, 6.0);
                let w = rng.between(0.01, 1.5);
                let h = rng.between(0.01, 1.5);
                text.push_str(&format!(
                    "[[obstacles]]\nid=\"o{i}\"\nshape=\"rectangle\"\nminM=[{x:?},{y:?}]\nmaxM=[{:?},{:?}]\n",
                    x + w, y + h
                ));
            }
            text.push_str(
                "[[terrain]]\nid=\"crossing\"\nshape=\"rectangle\"\nminM=[7.0,3.0]\nmaxM=[8.0,5.0]\n",
            );
            text
        };
        let avoid_zone = rng.pick(7) == 0;
        if avoid_zone {
            pack.push_str("[[regions]]\nid=\"avoid\"\neffect=\"avoid\"\nshape=\"rectangle\"\nminM=[9.0,1.0]\nmaxM=[10.0,3.0]\nenabled=true\n");
        }
        let parsed = parse_game_pack(&pack).expect("generated pack");
        let hx = rng.between(0.15, 0.55);
        let hy = rng.between(0.15, 0.55);
        let footprint = RobotFootprint::new(
            vec![
                Point2d::new(-hx, -hy),
                Point2d::new(hx, -hy),
                Point2d::new(hx, hy),
                Point2d::new(-hx, hy),
            ],
            RobotExtension {
                front_m: if rng.pick(3) == 0 {
                    rng.between(0.0, 0.4)
                } else {
                    0.0
                },
                back_m: if rng.pick(29) == 0 { 0.15 } else { 0.0 },
                left_m: if rng.pick(31) == 0 { 0.25 } else { 0.0 },
                right_m: if rng.pick(11) == 0 { 0.2 } else { 0.0 },
            },
        )
        .unwrap();
        let reach = footprint.circumradius_m();
        let avoid = (rng.pick(19) == 0).then_some(Shape::Rectangle {
            min: Point2d::new(10.0, 5.0),
            max: Point2d::new(11.0, 6.0),
        });
        let mut start = rng.point(&parsed, reach + 0.02, avoid.as_ref());
        let near_wall = rng.pick(13) == 0;
        if near_wall {
            let wall_start = Point2d::new(start.x_m, hy + footprint.extension.right_m + 0.002);
            let outline: Vec<_> = footprint
                .effective_vertices()
                .into_iter()
                .map(|point| Point2d::new(wall_start.x_m + point.x_m, wall_start.y_m + point.y_m))
                .collect();
            if parsed
                .obstacles_for_planning(Alliance::Blue, u64::MAX)
                .all(|obstacle| body_gap(&outline, &obstacle.shape) > 1e-6)
                && avoid
                    .as_ref()
                    .map_or(true, |shape| body_gap(&outline, shape) > 1e-6)
            {
                start = wall_start;
            }
        }
        let count = if rng.pick(23) == 0 {
            10
        } else {
            1 + rng.pick(4)
        };
        let mut targets: Vec<_> = (0..count)
            .map(|_| rng.point(&parsed, reach + 0.02, avoid.as_ref()))
            .collect();
        if rng.pick(9) == 0 {
            targets = vec![Point2d::new(
                start.x_m + [0.0, 1e-5, 0.01][rng.pick(3)],
                start.y_m,
            )];
        }
        let v = [0.001, 0.01, 0.1, 0.5, 1.5, 4.5, 12.0][rng.pick(7)];
        let a = [0.001, 0.1, 1.0, 6.0, 20.0][rng.pick(5)];
        let mut heading = HeadingSpec::hold(if near_wall {
            0.0
        } else {
            rng.between(-3.1, 3.1)
        })
        .with_max_angular_velocity([0.02, 0.2, 2.0, 12.0][rng.pick(4)])
        .with_max_angular_acceleration([0.01, 0.3, 4.0, 60.0][rng.pick(4)]);
        heading.no_narrow_turns = rng.pick(5) != 0;
        // This draw keeps each seed's scenario the one that measurements
        // recorded against the same seed list generated.
        rng.pick(4);
        for i in 0..rng.pick(4) {
            heading.keyframes.push(RotationKeyframe {
                at_fraction: [0.25, 0.5, 1.0][i],
                angle_rad: rng.between(-3.1, 3.1),
                max_turn_rate_rad_s: if rng.pick(3) == 0 { Some(0.2) } else { None },
                max_turn_acceleration_rad_s2: None,
            });
        }
        let differential = rng.pick(6) == 0;
        heading.face_travel = differential || rng.pick(17) == 0;
        if rng.pick(29) == 0 {
            heading.max_angular_velocity_rad_s = f64::INFINITY;
        }
        if rng.pick(31) == 0 {
            heading.max_angular_acceleration_rad_s2 = f64::INFINITY;
        }
        if rng.pick(37) == 0 {
            heading.face_travel = true;
            heading.max_angular_velocity_rad_s = f64::INFINITY;
            heading.max_angular_acceleration_rad_s2 = f64::INFINITY;
        }
        let crossing = if !parsed.terrain.is_empty() && rng.pick(3) == 0 {
            let index = rng.pick(parsed.terrain.len());
            let target = match &parsed.terrain[index].obstacle.shape {
                Shape::Rectangle { min, max } if rng.pick(2) == 0 => Some((
                    Point2d::new((min.x_m + max.x_m) * 0.5, (min.y_m + max.y_m) * 0.5),
                    rng.between(-3.1, 3.1),
                )),
                _ => None,
            };
            Some((index as u32, target))
        } else {
            None
        };
        let caps = targets
            .iter()
            .map(|_| [0.0, v * 0.01, v * 0.5, v][rng.pick(4)])
            .collect();
        let keep_in = (rng.pick(10) == 0).then(|| {
            let padding = reach + 0.05 + rng.pick(4) as f64 * 0.1;
            let bounds = std::iter::once(&start).chain(&targets).fold(
                [start.x_m, start.y_m, start.x_m, start.y_m],
                |[x, y, xx, yy], point| {
                    [
                        x.min(point.x_m),
                        y.min(point.y_m),
                        xx.max(point.x_m),
                        yy.max(point.y_m),
                    ]
                },
            );
            [
                (bounds[0] - padding).max(0.0),
                (bounds[1] - padding).max(0.0),
                (bounds[2] + padding).min(parsed.length_m),
                (bounds[3] + padding).min(parsed.width_m),
            ]
        });
        let runtime_features = Some(RuntimeFeatures {
            preplan_ahead: rng.pick(2) != 0,
            latency: rng.pick(5) == 0,
            simulated_physics: rng.pick(5) == 0,
            aim_mask: (0..targets.len()).fold(0, |mask, index| {
                mask | (u64::from(rng.pick(4) == 0) << index)
            }),
        });
        Self {
            seed,
            runtime_features,
            pack,
            start,
            targets,
            caps,
            limits: [
                v,
                a,
                [0.01, 0.5, 8.0, 20.0][rng.pick(4)],
                if rng.pick(4) == 0 { v * 0.25 } else { 0.0 },
                if rng.pick(5) == 0 { v * 0.5 } else { 0.0 },
                if rng.pick(8) == 0 { 0.2 } else { 0.0 },
            ],
            heading,
            footprint,
            margin: [0.0, 0.001, 0.1, 0.3][rng.pick(4)],
            differential,
            straight: rng.pick(11) == 0,
            avoid_mask: if avoid_zone { 1 } else { 0 },
            keep_in,
            avoid: if avoid.is_some() {
                Some([10.0, 5.0, 11.0, 6.0])
            } else {
                None
            },
            crossing,
            crossing_speed: [0.005, 0.1, 1.0, 10.0][rng.pick(4)],
        }
    }

    pub fn config(&self) -> ReplannerConfig {
        let pack = Arc::new(parse_game_pack(&self.pack).unwrap());
        let [v, a, c, start, end, steer] = self.limits;
        ReplannerConfig {
            terrain_cross_speed_mps: vec![self.crossing_speed; pack.terrain.len()],
            pack,
            alliance: Alliance::Blue,
            robot_radius_m: self.footprint.circumradius_m(),
            obstacle_margin_m: self.margin,
            robot_footprint: Some(self.footprint.clone()),
            constraints: TrajectoryConstraints {
                max_velocity_mps: v,
                max_acceleration_mps2: a,
                max_centripetal_mps2: c,
                start_velocity_mps: start,
                end_velocity_mps: end,
                max_steer_rate_radps: steer,
                mecanum: None,
                drive: None,
            },
            gains: FollowerGains::defaults(),
            heading: self.heading.clone(),
            end_position: *self.targets.last().unwrap(),
            settings: ReplanSettings::default(),
            avoid_zone_mask: self.avoid_mask,
            custom_obstacles: self
                .avoid
                .map(|[x, y, xx, yy]| Obstacle {
                    id: "custom".into(),
                    shape: Shape::Rectangle {
                        min: Point2d::new(x, y),
                        max: Point2d::new(xx, yy),
                    },
                    alliance: Alliance::Neutral,
                    note: None,
                })
                .into_iter()
                .collect(),
            keep_in: self
                .keep_in
                .map(|[x, y, xx, yy]| KeepIn::Rect {
                    min: Point2d::new(x, y),
                    max: Point2d::new(xx, yy),
                })
                .into_iter()
                .collect(),
            cross_order: self
                .crossing
                .map(|(index, target)| Crossing {
                    terrain_index: index,
                    allowance_m: 0.0,
                    anchor: true,
                    target: target.map(|(p, h)| CrossingTarget::new(p, Some(h))),
                })
                .into_iter()
                .collect(),
            follower_kind: if self.differential {
                FollowerKind::Differential
            } else {
                FollowerKind::Trajectory
            },
            track_m: 0.6,
            curve_mode: if self.straight {
                SegmentMode::Straight
            } else {
                SegmentMode::Smooth
            },
            via_points: self.targets[..self.targets.len() - 1].to_vec(),
            via_speed_caps: self.caps[..self.targets.len() - 1].to_vec(),
            leg_curve_modes: Vec::new(),
            boundary_tangents: [None; 2],
            biased_boundaries: [false; 2],
            curve: None,
            follower_latency_s: 0.0,
        }
    }
}

fn shape_distance(p: Point2d, shape: &Shape) -> f64 {
    match shape {
        Shape::Rectangle { min, max } => (min.x_m - p.x_m)
            .max(p.x_m - max.x_m)
            .max(0.0)
            .hypot_p((min.y_m - p.y_m).max(p.y_m - max.y_m).max(0.0)),
        Shape::Circle { center, radius_m } => {
            (p.x_m - center.x_m).hypot_p(p.y_m - center.y_m) - radius_m
        }
        Shape::Polygon { vertices } => vertices
            .iter()
            .zip(vertices.iter().cycle().skip(1))
            .take(vertices.len())
            .map(|(a, b)| tempo_core::geometry::distance_point_to_segment(p, *a, *b))
            .fold(f64::INFINITY, f64::min),
    }
}

fn body_gap(outline: &[Point2d], shape: &Shape) -> f64 {
    let gap = outline_shape_clearance(outline, shape);
    if gap >= 0.0 {
        return gap;
    }
    let other = match shape {
        Shape::Rectangle { min, max } => vec![
            *min,
            Point2d::new(max.x_m, min.y_m),
            *max,
            Point2d::new(min.x_m, max.y_m),
        ],
        Shape::Polygon { vertices } => vertices.clone(),
        Shape::Circle { .. } => return gap,
    };
    // Parked-body clearance is the least separating translation. Vertex depth
    // alone can increase while a corner slides out at constant penetration.
    let mut depth = f64::INFINITY;
    for ring in [outline, other.as_slice()] {
        for (a, b) in ring
            .iter()
            .zip(ring.iter().cycle().skip(1))
            .take(ring.len())
        {
            let dx = b.x_m - a.x_m;
            let dy = b.y_m - a.y_m;
            let norm = dx.hypot_p(dy);
            if norm <= 1e-12 {
                continue;
            }
            let (nx, ny) = (-dy / norm, dx / norm);
            let bounds = |vertices: &[Point2d]| {
                vertices
                    .iter()
                    .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), p| {
                        let dot = p.x_m * nx + p.y_m * ny;
                        (lo.min(dot), hi.max(dot))
                    })
            };
            let (al, ah) = bounds(outline);
            let (bl, bh) = bounds(&other);
            depth = depth.min((ah - bl).min(bh - al));
        }
    }
    -depth
}

fn clearance(config: &ReplannerConfig, plan: &Trajectory, time: f64) -> Vec<f64> {
    clearance_with_heading(config, plan, time, None)
}

fn clearance_with_heading(
    config: &ReplannerConfig,
    plan: &Trajectory,
    time: f64,
    heading: Option<f64>,
) -> Vec<f64> {
    let state = plan.sample(time);
    let (s, c) = heading.unwrap_or(state.target_heading_rad).sin_cos_p();
    let outline: Vec<_> = config
        .robot_footprint
        .as_ref()
        .unwrap()
        .effective_vertices()
        .iter()
        .map(|v| {
            Point2d::new(
                state.position.x_m + v.x_m * c - v.y_m * s,
                state.position.y_m + v.x_m * s + v.y_m * c,
            )
        })
        .collect();
    let mask = segment_cross_mask(&config.pack, &config.cross_order);
    let (hard, _) = config
        .pack
        .planning_sets(config.alliance, config.avoid_zone_mask, mask);
    let start = plan.sample(0.0).position;
    let end = plan.sample(plan.duration_s()).position;
    let mut values: Vec<_> = hard
        .into_iter()
        .filter(|obstacle| {
            !config.pack.terrain.iter().any(|terrain| {
                terrain.obstacle == **obstacle
                    && (point_in_shape(start, &obstacle.shape)
                        || point_in_shape(end, &obstacle.shape)
                        || config
                            .via_points
                            .iter()
                            .any(|p| point_in_shape(*p, &obstacle.shape)))
            })
        })
        .chain(config.custom_obstacles.iter())
        .map(|o| body_gap(&outline, &o.shape))
        .collect();
    let (lo, hi) = config.pack.coordinate_bounds();
    values.push(outline_box_clearance(&outline, lo, hi));
    for keep in &config.keep_in {
        match keep {
            KeepIn::Rect { min, max } => values.push(outline_box_clearance(&outline, *min, *max)),
            KeepIn::Circle { center, radius_m } => values.push(
                outline
                    .iter()
                    .map(|p| radius_m - (p.x_m - center.x_m).hypot_p(p.y_m - center.y_m))
                    .fold(f64::INFINITY, f64::min),
            ),
        }
    }
    values
}

fn narrow(config: &ReplannerConfig, at: Point2d, start: Point2d) -> bool {
    let radius = config.robot_radius_m + config.obstacle_margin_m - 1e-6;
    let mask = segment_cross_mask(&config.pack, &config.cross_order);
    let (hard, _) = config
        .pack
        .planning_sets(config.alliance, config.avoid_zone_mask, mask);
    let blocked = hard
        .into_iter()
        .filter(|obstacle| {
            !config.pack.terrain.iter().any(|terrain| {
                terrain.obstacle == **obstacle
                    && (point_in_shape(start, &obstacle.shape)
                        || point_in_shape(config.end_position, &obstacle.shape)
                        || config
                            .via_points
                            .iter()
                            .any(|p| point_in_shape(*p, &obstacle.shape)))
            })
        })
        .chain(config.custom_obstacles.iter())
        .any(|obstacle| shape_distance(at, &obstacle.shape) < radius);
    let (min, max) = config.pack.coordinate_bounds();
    blocked
        || !KeepIn::Rect { min, max }.allows_center(at, radius)
        || config
            .keep_in
            .iter()
            .any(|region| !region.allows_center(at, radius))
}

pub fn check_installed_footprint(
    config: &ReplannerConfig,
    plan: &Trajectory,
    initial_heading: f64,
) -> Result<(), String> {
    if !plan.duration_s().is_finite() || plan.duration_s() < 0.0 {
        return Err(format!("installed invalid duration {}", plan.duration_s()));
    }
    let start = clearance_with_heading(config, plan, 0.0, Some(initial_heading));
    let end = clearance(config, plan, plan.duration_s());
    for time in sample_times(plan) {
        let state = plan.sample(time);
        if ![
            time,
            state.position.x_m,
            state.position.y_m,
            state.target_heading_rad,
            state.velocity.dx_m,
            state.velocity.dy_m,
            state.acceleration.dx_m,
            state.acceleration.dy_m,
            state.arc_length_m,
            plan.angular_velocity_at(time),
        ]
        .iter()
        .all(|value| value.is_finite())
        {
            return Err(format!("installed nonfinite sample at {time}"));
        }
        for (index, value) in clearance(config, plan, time).into_iter().enumerate() {
            let floor = start[index].min(end[index]).min(0.0);
            if value < floor - 0.001001 {
                return Err(format!(
                    "installed clearance at {time}, boundary {index}: {value} < {floor}; {state:?}"
                ));
            }
        }
    }
    Ok(())
}

pub fn check(case: &Scenario) -> Result<bool, String> {
    let config = case.config();
    let first = Replanner::plan_route_cached_with_waypoints(&config, case.start, None);
    let cache = PlanGraphCache::deferring();
    for _ in 0..2 {
        let repeat = Replanner::plan_route_cached_with_waypoints(&config, case.start, Some(&cache));
        match (&first, repeat) {
            (None, None) => {}
            (Some((a, at)), Some((b, bt))) => {
                if a.duration_s().to_bits() != b.duration_s().to_bits()
                    || at.len() != bt.len()
                    || at.iter().zip(&bt).any(|(a, b)| a.to_bits() != b.to_bits())
                    || a.narrow_turn_warning() != b.narrow_turn_warning()
                {
                    return Err("cache changes duration, waypoint times or warning".into());
                }
                if plan_digest(a) != plan_digest(&b) {
                    return Err("cache changes stored trajectory bits".into());
                }
                for i in 0..=128 {
                    let t = a.duration_s() * i as f64 / 128.0;
                    if sample_bits(a, t) != sample_bits(&b, t) {
                        return Err(format!("cache changes sample at {t}"));
                    }
                }
            }
            _ => return Err("cache changes reachability".into()),
        }
    }
    let Some((plan, times)) = first else {
        return Ok(false);
    };
    if let Ok(path) = std::env::var("TEMPO_SCENARIO_PLAN") {
        std::fs::write(path, format!("{plan:#?}\n{times:?}\n")).unwrap();
    }
    let duration = plan.duration_s();
    if !duration.is_finite() || duration < 0.0 {
        return Err(format!("invalid duration {duration}"));
    }
    let artifact = format!("{plan:?}");
    let stored_samples = artifact.split(", spline_prefix_samples:").next().unwrap();
    if stored_samples
        .split(|c: char| c.is_whitespace() || [',', ':', '[', ']', '{', '}'].contains(&c))
        .any(|word| matches!(word, "NaN" | "inf" | "-inf"))
    {
        return Err("nonfinite stored trajectory value".into());
    }
    let stored_times: Vec<f64> = stored_samples
        .split("time_s: ")
        .skip(1)
        .map(|part| part.split(',').next().unwrap().parse().unwrap())
        .collect();
    if stored_times
        .iter()
        .any(|time| *time < 0.0 || *time > duration)
        || stored_times.windows(2).any(|times| times[0] > times[1])
    {
        return Err("invalid stored trajectory clock".into());
    }
    if !case.differential
        && !case.heading.face_travel
        && (case.heading.no_narrow_turns || case.crossing.is_none())
    {
        for (index, key) in case.heading.keyframes.iter().enumerate() {
            if key.at_fraction <= 0.0
                || case.heading.keyframes[index + 1..]
                    .iter()
                    .any(|later| later.at_fraction == key.at_fraction)
            {
                continue;
            }
            // Velocity-only profiles may miss a capped keyframe deadline.
            // Narrow holds and acceleration-bounded profiles retime translation.
            if !case.heading.no_narrow_turns
                && !case.heading.max_angular_acceleration_rad_s2.is_finite()
                && (case.heading.max_angular_velocity_rad_s.is_finite()
                    || key.max_turn_rate_rad_s.is_some_and(f64::is_finite))
            {
                continue;
            }
            let actual = plan.heading_at(duration * key.at_fraction);
            if tempo_core::field::wrap_pi(actual - key.angle_rad).abs() > 1e-7 {
                return Err(format!(
                    "required heading at {}: {actual} != {}",
                    key.at_fraction, key.angle_rad
                ));
            }
        }
    }
    if times.len() != case.targets.len() + 1 {
        return Err(format!("lost waypoint times: {times:?}"));
    }
    for (i, (&time, target)) in times.iter().skip(1).zip(&case.targets).enumerate() {
        let sample = plan.sample(time);
        if time < times[i]
            || time > duration
            || (sample.position.x_m - target.x_m).hypot_p(sample.position.y_m - target.y_m) > 1e-5
        {
            return Err(format!(
                "waypoint {i} at {time} misses {target:?}: {:?}",
                sample.position
            ));
        }
        if i + 1 < case.targets.len() && sample.velocity.magnitude() > case.caps[i] + 1e-8 {
            return Err(format!(
                "passing-speed at waypoint {i}: {} exceeds {}",
                sample.velocity.magnitude(),
                case.caps[i]
            ));
        }
    }
    let endpoints: Vec<_> = times
        .iter()
        .enumerate()
        .map(|(index, &t)| {
            clearance_with_heading(
                &config,
                &plan,
                t,
                (index == 0).then_some(case.heading.start_heading_rad),
            )
        })
        .collect();
    let mut last_arc = 0.0;
    for t in sample_times(&plan) {
        let state = plan.sample(t);
        let values = [
            state.position.x_m,
            state.position.y_m,
            state.velocity.dx_m,
            state.velocity.dy_m,
            state.acceleration.dx_m,
            state.acceleration.dy_m,
            state.arc_length_m,
            state.target_heading_rad,
            plan.angular_velocity_at(t),
        ];
        if !values.iter().all(|v| v.is_finite()) || state.arc_length_m < last_arc - 1e-8 {
            return Err(format!("invalid sample at {t}: {state:?}"));
        }
        if state.velocity.magnitude() > case.limits[0] + 1e-8 {
            return Err(format!(
                "velocity at {t}: {} exceeds {}",
                state.velocity.magnitude(),
                case.limits[0]
            ));
        }
        if let Some((terrain, _)) = case.crossing {
            let id = &config.pack.terrain[terrain as usize].obstacle.id;
            if config
                .pack
                .terrain_indices_by_id(id)
                .iter()
                .any(|&i| point_in_shape(state.position, &config.pack.terrain[i].obstacle.shape))
                && state.velocity.magnitude() > case.crossing_speed + 1e-8
            {
                return Err(format!(
                    "speed-zone at {t}: {} exceeds {}",
                    state.velocity.magnitude(),
                    case.crossing_speed
                ));
            }
        }
        let omega_cap = case
            .heading
            .max_angular_velocity_rad_s
            .max(case.heading.initial_angular_velocity_rad_s.abs());
        if !case.differential
            && omega_cap.is_finite()
            && plan.angular_velocity_at(t).abs() > omega_cap + omega_cap.max(1.0) * 1e-7
        {
            return Err(format!(
                "angular velocity at {t}: {} exceeds {omega_cap}",
                plan.angular_velocity_at(t)
            ));
        }
        last_arc = state.arc_length_m;
        if case.heading.no_narrow_turns
            && !case.differential
            && plan.narrow_turn_warning().is_none()
            && plan.angular_velocity_at(t).abs() > 1e-6
            && narrow(&config, state.position, case.start)
        {
            return Err(format!("narrow rotation without warning at {t}: {state:?}"));
        }
        let leg = times
            .partition_point(|&at| at <= t)
            .saturating_sub(1)
            .min(times.len() - 2);
        for (obstacle, gap) in clearance(&config, &plan, t).iter().enumerate() {
            let floor = endpoints[leg][obstacle]
                .min(endpoints[leg + 1][obstacle])
                .min(0.0);
            let contact = endpoints[leg][obstacle].min(endpoints[leg + 1][obstacle]) <= 1e-6;
            let tolerance = if contact { 0.0011 } else { 1e-7 };
            if *gap < floor - tolerance {
                return Err(format!("clearance at {t}: shape {obstacle}, gap {gap}, endpoint floor {floor}, {state:?}"));
            }
        }
    }
    if case.margin > 0.0 {
        let mut relaxed = config.clone();
        relaxed.obstacle_margin_m = 0.0;
        if let Some(plain) = Replanner::plan_route(&relaxed, case.start) {
            if duration > plain.duration_s() + 1e-7
                && (!case.heading.no_narrow_turns
                    || case.differential
                    || sample_times(&plain).windows(2).all(|times| {
                        let pair = [plain.sample(times[0]), plain.sample(times[1])];
                        // A short turn can cross a narrow boundary between
                        // temporal probes. A rotating chord needs clear ends.
                        tempo_core::field::wrap_pi(
                            pair[1].target_heading_rad - pair[0].target_heading_rad,
                        )
                        .abs()
                            <= 1e-9
                            || pair
                                .iter()
                                .all(|sample| !narrow(&config, sample.position, case.start))
                    }))
                && sample_times(&plain).into_iter().all(|t| {
                    clearance(&relaxed, &plain, t)
                        .iter()
                        .all(|&gap| gap >= case.margin + 1e-6)
                        && (!case.heading.no_narrow_turns
                            || case.differential
                            || plain.angular_velocity_at(t).abs() <= 1e-6
                            || !narrow(&config, plain.sample(t).position, case.start))
                })
            {
                return Err(format!(
                    "margin slows an already-clear route: {} -> {duration}",
                    plain.duration_s()
                ));
            }
        }
    }
    Ok(true)
}

pub fn sample_bits(plan: &Trajectory, time: f64) -> [u64; 9] {
    let state = plan.sample(time);
    [
        state.position.x_m,
        state.position.y_m,
        state.velocity.dx_m,
        state.velocity.dy_m,
        state.acceleration.dx_m,
        state.acceleration.dy_m,
        state.arc_length_m,
        state.target_heading_rad,
        plan.angular_velocity_at(time),
    ]
    .map(f64::to_bits)
}

pub fn plan_digest(plan: &Trajectory) -> String {
    // Rust's float Debug format round-trips the stored bits, including signed
    // zero. The lazy footprint index is derived state, outside the profile.
    let debug = format!("{plan:?}");
    let profile = debug.split(", foot_chunks:").next().unwrap();
    let digest = profile
        .bytes()
        .fold(0xcbf2_9ce4_8422_2325u64, |hash, byte| {
            (hash ^ u64::from(byte)).wrapping_mul(0x100_0000_01b3)
        });
    format!("{digest:016x}:{:?}", plan.narrow_turn_warning())
}

fn sample_times(plan: &Trajectory) -> Vec<f64> {
    let duration = plan.duration_s();
    // Include stored knots and angular events: a uniform temporal grid can
    // skip a close corner or a short turn on a very slow route. The Debug
    // artifact also supplies the complete bit digest above.
    let artifact = format!("{plan:?}");
    let number = |part: &str| -> f64 { part.split(',').next().unwrap().trim().parse().unwrap() };
    let mut boundaries = vec![0.0, duration];
    boundaries.extend(artifact.split("time_s: ").skip(1).map(number));
    for span in artifact.split("AngularSpan { ").skip(1) {
        let start = number(span.split_once("start_s: ").unwrap().1);
        let length = number(span.split_once("duration_s: ").unwrap().1);
        boundaries.extend((0..=4).map(|i| start + length * i as f64 / 4.0));
    }
    boundaries.retain(|t| t.is_finite() && *t >= 0.0 && *t <= duration);
    boundaries.sort_by(f64::total_cmp);
    boundaries.dedup();
    let mut times = vec![0.0];
    let mut stack: Vec<_> = boundaries.windows(2).rev().map(|p| (p[0], p[1])).collect();
    while let Some((a, b)) = stack.pop() {
        let middle = (a + b) * 0.5;
        if middle > a
            && middle < b
            && (b - a > duration / 512.0
                || plan.arc_at(b) - plan.arc_at(a) > 0.01
                || tempo_core::field::wrap_pi(plan.heading_at(b) - plan.heading_at(a)).abs() > 0.01)
        {
            stack.push((middle, b));
            stack.push((a, middle));
        } else {
            times.push(b);
        }
    }
    times
}
