//! two ordered crossings on one leg, where the clip anchors land in a gap too
//! narrow for the robot.
//!
//! `stackedRightThenLeft`:
//! `.to(8.00, 5.50).cross(bumpRight).cross(bumpLeft)` from (2.60, 2.50).
//!
//! when the leg's line misses terrain, `crossing_vias` clamps to its boundary.
//! the regression geometry placed bumpLeft [4.10, 4.65]-[5.18, 6.45] 10 mm
//! above hub [4.05, 3.43]-[5.25, 4.64]. Anchors (4.247, 3.415) and
//! (5.180, 4.650) cleared the hub by 15 mm and 10 mm as points, but overlapped
//! it by about 0.6 m with a 0.622 m robot circumradius.
//!
//! endpoint escape in `find_path_with_footprint_cached` permits departure from
//! contact, so anchors also need a reachability check. Without it, the measured
//! leg drove 1.6 m to (3.78, 3.11), made six hub contacts, and completed 4.889 m
//! short. These tests exercise the canonical pack's current geometry.

use std::sync::Arc;

use tempo_core::field::{parse_game_pack, Alliance, GamePack, Point2d};
use tempo_core::follower::{FollowerGains, FollowerKind};
use tempo_core::geometry::point_in_shape;
use tempo_core::replanner::{ReplanSettings, Replanner, ReplannerConfig};
use tempo_core::rotation::HeadingSpec;
use tempo_core::spline::SegmentMode;
use tempo_core::trajectory::TrajectoryConstraints;
use tempo_core::traversal::Crossing;

const FROM: Point2d = Point2d {
    x_m: 2.60,
    y_m: 2.50,
};
const TARGET: Point2d = Point2d {
    x_m: 8.00,
    y_m: 5.50,
};

fn pack() -> Arc<GamePack> {
    let toml = std::fs::read_to_string(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../assets/fields/rebuilt-2026.toml"
    ))
    .expect("read the shipped pack");
    Arc::new(parse_game_pack(&toml).expect("pack parses"))
}

fn crossing(pack: &GamePack, id: &str) -> Crossing {
    Crossing {
        terrain_index: pack.terrain_index_by_id(id).expect("terrain in pack") as u32,
        allowance_m: 0.0,
        anchor: true,
        target: None,
    }
}

/// A 0.88 m square bumper outline, circumradius 0.622 m. The outline is what
/// selects the exact-footprint planner: a plain circle takes the radius-only
/// path, where the leg into the hub anchor fails outright and the fallback
/// rescues it. A real robot carries the footprint.
fn footprint() -> Option<tempo_core::field::RobotFootprint> {
    tempo_core::field::RobotFootprint::new(
        vec![
            Point2d::new(0.44, 0.44),
            Point2d::new(-0.44, 0.44),
            Point2d::new(-0.44, -0.44),
            Point2d::new(0.44, -0.44),
        ],
        Default::default(),
    )
}

fn config(pack: Arc<GamePack>, cross_order: Vec<Crossing>) -> ReplannerConfig {
    let terrain_cross_speed_mps = vec![f64::INFINITY; pack.terrain.len()];
    ReplannerConfig {
        pack,
        alliance: Alliance::Blue,
        robot_radius_m: 0.622,
        obstacle_margin_m: 0.0,
        robot_footprint: footprint(),
        constraints: TrajectoryConstraints {
            max_velocity_mps: 4.0,
            max_acceleration_mps2: 4.0,
            max_centripetal_mps2: 8.0,
            start_velocity_mps: 0.0,
            end_velocity_mps: 0.0,
            max_steer_rate_radps: 0.0,
            mecanum: None,
            drive: None,
        },
        gains: FollowerGains::defaults(),
        heading: HeadingSpec::hold(0.0),
        end_position: TARGET,
        settings: ReplanSettings::default(),
        avoid_zone_mask: 0,
        custom_obstacles: vec![],
        keep_in: vec![],
        cross_order,
        terrain_cross_speed_mps,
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

/// how close the planned centre line ever gets to a named rectangular
/// obstacle. Below the robot radius means the plan asks the footprint to drive
/// through it.
fn closest_approach(pack: &GamePack, traj: &tempo_core::trajectory::Trajectory, id: &str) -> f64 {
    let shape = &pack
        .obstacles
        .iter()
        .find(|o| o.id == id)
        .expect("obstacle in pack")
        .shape;
    let (min, max) = match shape {
        tempo_core::field::Shape::Rectangle { min, max } => (*min, *max),
        other => panic!("expected a rectangle for {id}, got {other:?}"),
    };
    (0..=800)
        .map(|i| {
            let p = traj.sample(traj.duration_s() * i as f64 / 800.0).position;
            let dx = (min.x_m - p.x_m).max(p.x_m - max.x_m).max(0.0);
            let dy = (min.y_m - p.y_m).max(p.y_m - max.y_m).max(0.0);
            (dx * dx + dy * dy).sqrt()
        })
        .fold(f64::INFINITY, f64::min)
}

#[test]
fn stacked_crossings_never_anchor_inside_a_hard_obstacle() {
    let pack = pack();
    let order = vec![crossing(&pack, "bumpRight"), crossing(&pack, "bumpLeft")];
    let cfg = config(Arc::clone(&pack), order);

    let traj = Replanner::plan_route(&cfg, FROM).expect(
        "an unsatisfiable crossing pair must still produce a best-effort route \
         to the target, not freeze the leg",
    );

    // the regression anchor (5.180, 4.650) cleared the hub by 10 mm as a point
    // but overlapped it by 0.6 m as a robot. Endpoint escape admitted six hub
    // contacts and a 4.889 m miss; the route must retain footprint clearance.
    let clearance = closest_approach(&pack, &traj, "hub");
    assert!(
        clearance >= 0.44,
        "the planned route passes {clearance:.3} m from the hub, inside the \
         bumper half-width; a crossing anchor landed in a hard obstacle and \
         the plan threaded it anyway"
    );

    // and the leg ends where it was told to.
    let end = traj.sample(traj.duration_s()).position;
    let err = ((end.x_m - TARGET.x_m).powi(2) + (end.y_m - TARGET.y_m).powi(2)).sqrt();
    assert!(
        err < 0.10,
        "the route must still reach its target; ended {err:.3} m away at \
         ({:.3}, {:.3})",
        end.x_m,
        end.y_m
    );
}

/// a crossing whose anchors ARE clear is unaffected: single-leg
/// `.cross(bumpLeft)`, which drives 33 ticks inside the terrain.
#[test]
fn a_reachable_crossing_is_still_crossed() {
    let pack = pack();
    let order = vec![crossing(&pack, "bumpLeft")];
    let mut cfg = config(Arc::clone(&pack), order);
    cfg.end_position = Point2d::new(8.00, 5.50);

    let traj = Replanner::plan_route(&cfg, Point2d::new(2.60, 5.50)).expect("plans");

    let shape = &pack
        .terrain
        .iter()
        .find(|t| t.obstacle.id == "bumpLeft")
        .expect("bumpLeft")
        .obstacle
        .shape;
    let inside = (0..=800)
        .filter(|i| {
            let t = traj.duration_s() * *i as f64 / 800.0;
            point_in_shape(traj.sample(t).position, shape)
        })
        .count();
    assert!(
        inside > 0,
        "a crossing the geometry supports must still be driven through"
    );
}

/// when the ideal anchor is blocked but the terrain has room, `.cross()` still
/// crosses. On this pack the bumps flank the hub, so the minimal clip lands in
/// the 10 mm gap for any leg approaching from the far side, which is most of
/// them.
#[test]
fn a_cross_whose_ideal_anchor_is_blocked_still_crosses() {
    let pack = pack();
    for id in ["bumpLeft", "bumpRight"] {
        let mut cfg = config(Arc::clone(&pack), vec![crossing(&pack, id)]);
        cfg.end_position = TARGET;
        let traj = Replanner::plan_route(&cfg, FROM).expect("plans");

        let shape = &pack
            .terrain
            .iter()
            .find(|t| t.obstacle.id == id)
            .expect("terrain")
            .obstacle
            .shape;
        let inside = (0..=800)
            .filter(|i| {
                let t = traj.duration_s() * *i as f64 / 800.0;
                point_in_shape(traj.sample(t).position, shape)
            })
            .count();
        assert!(
            inside > 0,
            "{id}: asked to cross, never entered the terrain"
        );

        // and crossing it did not mean pressing into the hub next door.
        let clearance = closest_approach(&pack, &traj, "hub");
        assert!(
            clearance >= 0.44,
            "{id}: crossed, but the route passes {clearance:.3} m from the hub"
        );
    }
}
