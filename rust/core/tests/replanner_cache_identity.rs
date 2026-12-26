//! `Replanner::plan_route_cached` produces the same trajectory bits whether it
//! plans without a cache, against a cold cache, against a cache warmed by an
//! earlier plan, or against a baked field. The cache may only skip deriving
//! the static corner subgraph.

use std::sync::Arc;

use tempo_core::field::{parse_game_pack, Alliance, GamePack, Point2d, RobotFootprint};
use tempo_core::follower::{FollowerGains, FollowerKind};
use tempo_core::pathfinding::{bake_plan_graph, PlanGraphCache};
use tempo_core::replanner::{ReplanSettings, Replanner, ReplannerConfig};
use tempo_core::rotation::HeadingSpec;
use tempo_core::spline::SegmentMode;
use tempo_core::trajectory::{Trajectory, TrajectoryConstraints};
use tempo_core::traversal::{Crossing, CrossingTarget};

fn shipped_pack() -> Arc<GamePack> {
    let toml = std::fs::read_to_string(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../assets/fields/rebuilt-2026.toml"
    ))
    .expect("read the shipped pack");
    Arc::new(parse_game_pack(&toml).expect("pack parses"))
}

fn footprint() -> Option<RobotFootprint> {
    RobotFootprint::new(
        vec![
            Point2d::new(0.44, 0.44),
            Point2d::new(-0.44, 0.44),
            Point2d::new(-0.44, -0.44),
            Point2d::new(0.44, -0.44),
        ],
        Default::default(),
    )
}

fn config(pack: Arc<GamePack>, end: Point2d) -> ReplannerConfig {
    ReplannerConfig {
        avoid_zone_mask: pack.default_avoid_mask(),
        terrain_cross_speed_mps: vec![1.0; pack.terrain.len()],
        pack,
        alliance: Alliance::Blue,
        robot_radius_m: 0.622,
        obstacle_margin_m: 0.0,
        robot_footprint: None,
        constraints: TrajectoryConstraints {
            max_velocity_mps: 4.0,
            max_acceleration_mps2: 6.0,
            max_centripetal_mps2: 7.0,
            start_velocity_mps: 0.0,
            end_velocity_mps: 0.0,
            max_steer_rate_radps: 0.0,
            mecanum: None,
            drive: None,
        },
        gains: FollowerGains::defaults(),
        heading: HeadingSpec::hold(0.0),
        end_position: end,
        settings: ReplanSettings::default(),
        custom_obstacles: Vec::new(),
        keep_in: Vec::new(),
        cross_order: Vec::new(),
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

fn crossing(pack: &GamePack, id: &str, target: Option<CrossingTarget>) -> Crossing {
    Crossing {
        terrain_index: pack.terrain_index_by_id(id).expect("terrain in pack") as u32,
        allowance_m: 0.0,
        anchor: true,
        target,
    }
}

/// Every bit a follower can observe: the profile summary and the interpolated
/// state on a 400-point grid.
fn bits(trajectory: &Trajectory) -> Vec<u64> {
    let mut out = vec![
        trajectory.duration_s().to_bits(),
        trajectory.arc_length_m().to_bits(),
        trajectory.max_velocity_mps().to_bits(),
    ];
    for i in 0..=400 {
        let state = trajectory.sample(trajectory.duration_s() * i as f64 / 400.0);
        out.extend(
            [
                state.position.x_m,
                state.position.y_m,
                state.velocity.dx_m,
                state.velocity.dy_m,
                state.acceleration.dx_m,
                state.acceleration.dy_m,
                state.arc_length_m,
                state.target_heading_rad,
            ]
            .map(f64::to_bits),
        );
    }
    out
}

fn scenarios() -> Vec<(&'static str, ReplannerConfig)> {
    let pack = shipped_pack();
    let mut point = config(pack.clone(), Point2d::new(10.0, 5.0));
    point.robot_radius_m = 0.46;

    let mut held = config(pack.clone(), Point2d::new(10.0, 5.0));
    held.robot_footprint = footprint();

    let mut turning = config(pack.clone(), Point2d::new(10.0, 5.0));
    turning.robot_footprint = footprint();
    turning.heading = HeadingSpec::face_travel(0.0).with_max_angular_velocity(3.0);

    let mut plain_cross = config(pack.clone(), Point2d::new(8.0, 5.5));
    plain_cross.robot_footprint = footprint();
    plain_cross.cross_order = vec![crossing(&pack, "bumpLeft", None)];

    let mut targeted_cross = config(pack.clone(), Point2d::new(8.0, 5.5));
    targeted_cross.robot_footprint = footprint();
    targeted_cross.cross_order = vec![crossing(
        &pack,
        "bumpLeft",
        Some(CrossingTarget::new(Point2d::new(4.6, 5.5), None)),
    )];

    let mut vias = config(pack.clone(), Point2d::new(10.0, 5.0));
    vias.robot_footprint = footprint();
    vias.via_points = vec![Point2d::new(3.0, 2.5), Point2d::new(7.0, 6.5)];
    vias.via_speed_caps = vec![1.0, 0.5];

    let mut tank = config(pack, Point2d::new(10.0, 5.0));
    tank.follower_kind = FollowerKind::Differential;
    tank.heading = HeadingSpec::face_travel(0.0);

    vec![
        ("point robot", point),
        ("held footprint", held),
        ("capped face-travel footprint", turning),
        ("plain crossing", plain_cross),
        ("targeted crossing", targeted_cross),
        ("capped vias", vias),
        ("differential", tank),
    ]
}

#[test]
fn cached_plans_match_uncached_plans_bit_for_bit() {
    let starts = [Point2d::new(2.0, 5.0), Point2d::new(1.5, 5.5)];
    for (name, config) in scenarios().into_iter().flat_map(|(name, config)| {
        let mut padded = config.clone();
        padded.obstacle_margin_m = tempo_core::clearance_margin::DEFAULT_MARGIN_M;
        [(name, config), (name, padded)]
    }) {
        let cache = PlanGraphCache::new();
        let baked = PlanGraphCache::new();
        bake_plan_graph(&config, &baked);
        for (i, start) in starts.iter().enumerate() {
            let uncached = Replanner::plan_route_cached(&config, *start, None)
                .unwrap_or_else(|| panic!("{name}: route from {start:?} plans"));
            let expected = bits(&uncached);
            let label = if i == 0 { "cold" } else { "warm" };
            let cached = Replanner::plan_route_cached(&config, *start, Some(&cache)).unwrap();
            assert_eq!(bits(&cached), expected, "{name}: {label} cache differs");
            let again = Replanner::plan_route_cached(&config, *start, Some(&cache)).unwrap();
            assert_eq!(bits(&again), expected, "{name}: repeated plan differs");
            let from_bake = Replanner::plan_route_cached(&config, *start, Some(&baked)).unwrap();
            assert_eq!(bits(&from_bake), expected, "{name}: baked field differs");
        }
    }
}
