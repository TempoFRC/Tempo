//! the field-centre origin is a WPILib convention: 2026 packs measure from the
//! blue corner, 2027 packs measure from the middle, so half of a 2027 field's
//! coordinates are negative.
//!
//! the planning fence therefore reads its bounds from the pack's origin rather
//! than assuming (0,0)-(length,width). A fixed corner-origin fence puts the
//! entire negative half of a centre-origin field out of bounds, and
//! `plan_route` returns None for a start that is on the carpet.

use std::sync::Arc;

use tempo_core::field::{parse_game_pack, Alliance, Point2d, Shape};
use tempo_core::follower::{FollowerGains, FollowerKind};
use tempo_core::replanner::{ReplanSettings, Replanner, ReplannerConfig};
use tempo_core::rotation::HeadingSpec;
use tempo_core::spline::SegmentMode;
use tempo_core::trajectory::TrajectoryConstraints;

const PACK: &str = r#"
[meta]
name = "Centre origin"
year = 2027
version = 1

[field]
lengthM = 16.541
widthM = 8.0693
origin = "fieldCenter"
symmetry = "rotational"

[[obstacles]]
id = "hub"
shape = "rectangle"
minM = [-2.6, -0.6]
maxM = [-1.4, 0.6]
"#;

fn config(pack: Arc<tempo_core::field::GamePack>, end: Point2d) -> ReplannerConfig {
    let n = pack.terrain.len();
    ReplannerConfig {
        pack,
        alliance: Alliance::Blue,
        robot_radius_m: 0.45,
        obstacle_margin_m: 0.0,
        robot_footprint: None,
        constraints: TrajectoryConstraints {
            max_velocity_mps: 4.0,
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
        settings: ReplanSettings::default(),
        avoid_zone_mask: 0,
        custom_obstacles: vec![],
        keep_in: vec![],
        cross_order: vec![],
        terrain_cross_speed_mps: vec![f64::INFINITY; n],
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

#[test]
fn a_route_may_run_through_the_negative_half_of_a_centre_origin_field() {
    let pack = Arc::new(parse_game_pack(PACK).expect("parses"));
    let cfg = config(Arc::clone(&pack), Point2d::new(0.5, 0.0));
    let traj = Replanner::plan_route(&cfg, Point2d::new(-4.5, 0.0))
        .expect("a start at x = -4.5 is on the carpet, not out of bounds");

    let end = traj.sample(traj.duration_s()).position;
    assert!(
        (end.x_m - 0.5).abs() < 0.1 && end.y_m.abs() < 0.1,
        "ended at ({:.3}, {:.3})",
        end.x_m,
        end.y_m
    );

    // and the route goes around the obstacle rather than through it.
    let Shape::Rectangle { min, max } =
        &pack.obstacles.iter().find(|o| o.id == "hub").unwrap().shape
    else {
        panic!("expected a rectangle")
    };
    let clearance = (0..=600)
        .map(|i| {
            let p = traj.sample(traj.duration_s() * i as f64 / 600.0).position;
            let dx = (min.x_m - p.x_m).max(p.x_m - max.x_m).max(0.0);
            let dy = (min.y_m - p.y_m).max(p.y_m - max.y_m).max(0.0);
            (dx * dx + dy * dy).sqrt()
        })
        .fold(f64::INFINITY, f64::min);
    assert!(clearance >= 0.45, "passed {clearance:.3} m from the hub");
}

#[test]
fn targeted_crossing_accepts_negative_field_coordinates() {
    let pack = parse_game_pack(&format!("{PACK}\n[[terrain]]\nid=\"bump\"\nshape=\"rectangle\"\nminM=[-5.0,-3.0]\nmaxM=[-3.0,-1.0]\nalliance=\"neutral\"\n")).unwrap();
    let index = pack.terrain_index_by_id("bump").unwrap();
    let mut cfg = config(Arc::new(pack), Point2d::new(-1.0, -2.0));
    cfg.cross_order.push(tempo_core::traversal::Crossing {
        terrain_index: index as u32,
        allowance_m: 0.0,
        anchor: true,
        target: Some(tempo_core::traversal::CrossingTarget::new(
            Point2d::new(-4.0, -2.0),
            None,
        )),
    });
    let trajectory = Replanner::plan_route(&cfg, Point2d::new(-7.0, -2.0)).unwrap();
    let miss = (0..=1000)
        .map(|i| {
            tempo_core::geometry::distance(
                trajectory
                    .sample(trajectory.duration_s() * i as f64 / 1000.0)
                    .position,
                Point2d::new(-4.0, -2.0),
            )
        })
        .fold(f64::INFINITY, f64::min);
    assert!(miss < 0.01);
}

#[test]
fn a_centre_origin_field_is_still_fenced_at_its_real_edge() {
    // the fence moves with the origin rather than disappearing: a target past
    // the half-width is off the carpet.
    let pack = Arc::new(parse_game_pack(PACK).expect("parses"));
    let (lo, hi) = pack.coordinate_bounds();
    assert!((lo.x_m + 16.541 / 2.0).abs() < 1e-9 && (hi.y_m - 8.0693 / 2.0).abs() < 1e-9);

    let blue = parse_game_pack(
        &PACK
            .replace(r#"origin = "fieldCenter""#, r#"origin = "alwaysBlue""#)
            .replace(
                "minM = [-2.6, -0.6]\nmaxM = [-1.4, 0.6]",
                "minM = [5.6, 3.4]\nmaxM = [6.8, 4.6]",
            ),
    )
    .expect("the corner-origin pack parses too");
    let (lo, hi) = blue.coordinate_bounds();
    assert_eq!((lo.x_m, lo.y_m), (0.0, 0.0));
    assert!((hi.x_m - 16.541).abs() < 1e-9);
}

/// rotational symmetry about a centre origin is exact negation.
#[test]
fn red_is_the_negation_of_blue_about_a_centre_origin() {
    let pack = parse_game_pack(PACK).expect("parses");
    let blue = pack
        .obstacles
        .iter()
        .find(|o| o.id == "hub" && o.alliance == Alliance::Blue)
        .expect("blue hub");
    let red = pack
        .obstacles
        .iter()
        .find(|o| o.id == "hub" && o.alliance == Alliance::Red)
        .expect("derived red hub");
    let (
        Shape::Rectangle {
            min: bmin,
            max: bmax,
        },
        Shape::Rectangle {
            min: rmin,
            max: rmax,
        },
    ) = (&blue.shape, &red.shape)
    else {
        panic!("expected rectangles")
    };
    assert!((rmin.x_m + bmax.x_m).abs() < 1e-9 && (rmax.x_m + bmin.x_m).abs() < 1e-9);
    assert!((rmin.y_m + bmax.y_m).abs() < 1e-9 && (rmax.y_m + bmin.y_m).abs() < 1e-9);
}
