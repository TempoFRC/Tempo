//! a `fieldCenter` pack fixes the origin, the bounds and the flip pivot, and
//! no axis direction. A field authored with its origin at the center and its
//! axes turned 180 degrees about +Z (WPILib's frame since 2027 beta 1, +X
//! toward the blue wall) is therefore an ordinary `fieldCenter` pack, and it must
//! behave as its corner-origin twin seen through that turn:
//! `x' = L/2 - x`, `y' = W/2 - y`, `theta' = theta + pi`.
//!
//! the twin is `tests/fixtures/planning/fields/rebuilt2026Field.toml` and the
//! turned copy is `rebuilt2026FieldCenter.toml` beside it, test data that no
//! artifact bundles. The last test holds the packs that artifacts do bundle,
//! `assets/fields/*.toml` and `assets/fields/center/*.toml`, to the same rules.

use std::f64::consts::PI;
use std::sync::Arc;

use tempo_core::field::{parse_game_pack, Alliance, GamePack, Point2d, Pose2d, Shape};
use tempo_core::follower::{FollowerGains, FollowerKind};
use tempo_core::replanner::{ReplanSettings, Replanner, ReplannerConfig};
use tempo_core::rotation::HeadingSpec;
use tempo_core::spline::SegmentMode;
use tempo_core::trajectory::TrajectoryConstraints;

const LENGTH_M: f64 = 16.541;
const WIDTH_M: f64 = 8.0693;
const GEOMETRY_TOL_M: f64 = 1e-9;

fn fixture(name: &str) -> String {
    let path = format!(
        "{}/../../tests/fixtures/planning/fields/{name}",
        env!("CARGO_MANIFEST_DIR")
    );
    std::fs::read_to_string(&path).unwrap_or_else(|e| panic!("read {path}: {e}"))
}

fn corner_text() -> String {
    fixture("rebuilt2026Field.toml")
}

fn center_text() -> String {
    fixture("rebuilt2026FieldCenter.toml")
}

/// the corner frame -> the center frame.
fn turn(pack: &GamePack, p: Point2d) -> Point2d {
    Point2d::new(pack.length_m / 2.0 - p.x_m, pack.width_m / 2.0 - p.y_m)
}

fn aabb(shape: &Shape) -> (Point2d, Point2d) {
    match shape {
        Shape::Rectangle { min, max } => (*min, *max),
        Shape::Circle { center, radius_m } => (
            Point2d::new(center.x_m - radius_m, center.y_m - radius_m),
            Point2d::new(center.x_m + radius_m, center.y_m + radius_m),
        ),
        Shape::Polygon { vertices } => {
            let mut min = Point2d::new(f64::INFINITY, f64::INFINITY);
            let mut max = Point2d::new(f64::NEG_INFINITY, f64::NEG_INFINITY);
            for v in vertices {
                min = Point2d::new(min.x_m.min(v.x_m), min.y_m.min(v.y_m));
                max = Point2d::new(max.x_m.max(v.x_m), max.y_m.max(v.y_m));
            }
            (min, max)
        }
    }
}

type Element = (String, Alliance, (Point2d, Point2d));

/// every element the pack holds after loading, red copies derived by its
/// symmetry included, with its alliance and bounding box.
fn elements(pack: &GamePack) -> Vec<Element> {
    let mut all: Vec<Element> = pack
        .obstacles
        .iter()
        .map(|o| (format!("obstacle {}", o.id), o.alliance, aabb(&o.shape)))
        .collect();
    all.extend(pack.terrain.iter().map(|t| {
        let o = &t.obstacle;
        (format!("terrain {}", o.id), o.alliance, aabb(&o.shape))
    }));
    all.extend(
        pack.zones
            .iter()
            .map(|z| (format!("region {}", z.id), z.alliance, aabb(&z.shape))),
    );
    all.extend(pack.avoid_zones.iter().map(|a| {
        let o = &a.obstacle;
        (format!("avoid {}", o.id), o.alliance, aabb(&o.shape))
    }));
    all
}

fn near(a: Point2d, b: Point2d, tol: f64) -> bool {
    (a.x_m - b.x_m).abs() < tol && (a.y_m - b.y_m).abs() < tol
}

fn assert_elements_turn(corner: &GamePack, center: &GamePack) {
    let (from, to) = (elements(corner), elements(center));
    assert_eq!(from.len(), to.len(), "element count");
    assert!(
        from.iter()
            .any(|(_, alliance, _)| *alliance == Alliance::Red),
        "derived red copies are part of the check"
    );
    for (id, alliance, (min, max)) in &from {
        let (a, b) = (turn(corner, *min), turn(corner, *max));
        let want_min = Point2d::new(a.x_m.min(b.x_m), a.y_m.min(b.y_m));
        let want_max = Point2d::new(a.x_m.max(b.x_m), a.y_m.max(b.y_m));
        let twin = to.iter().find(|(other, other_alliance, (lo, hi))| {
            other == id
                && other_alliance == alliance
                && near(*lo, want_min, GEOMETRY_TOL_M)
                && near(*hi, want_max, GEOMETRY_TOL_M)
        });
        assert!(twin.is_some(), "{id} ({alliance:?}) has no turned twin");
    }
}

fn assert_flips_commute(corner: &GamePack, center: &GamePack) {
    let poses = [
        (1.0, 1.0, 0.3),
        (3.5, 6.0, -2.0),
        (12.0, 2.0, 3.0),
        (8.2705, 4.03465, 0.0),
        (0.4, 7.6, 1.2),
    ];
    for (x, y, theta) in poses {
        let flipped = corner.mirror_pose(Pose2d::new(x, y, theta));
        let start = turn(corner, Point2d::new(x, y));
        let got = center.mirror_pose(Pose2d::new(start.x_m, start.y_m, theta + PI));
        let want = turn(corner, Point2d::new(flipped.x_m, flipped.y_m));
        assert!(
            near(Point2d::new(got.x_m, got.y_m), want, GEOMETRY_TOL_M),
            "flip of ({x}, {y}): got ({}, {}), want ({}, {})",
            got.x_m,
            got.y_m,
            want.x_m,
            want.y_m
        );
        let heading_gap = (got.theta_rad - (flipped.theta_rad + PI)).rem_euclid(2.0 * PI);
        assert!(
            heading_gap < GEOMETRY_TOL_M || 2.0 * PI - heading_gap < GEOMETRY_TOL_M,
            "heading flip of ({x}, {y}, {theta}) is off by {heading_gap} rad"
        );
    }
}

#[test]
fn the_center_pack_spans_the_centered_bounds_about_the_origin() {
    let corner = parse_game_pack(&corner_text()).expect("corner twin parses");
    let center = parse_game_pack(&center_text()).expect("center pack parses");
    let (lo, hi) = center.coordinate_bounds();
    assert!(near(
        lo,
        Point2d::new(-LENGTH_M / 2.0, -WIDTH_M / 2.0),
        1e-12
    ));
    assert!(near(hi, Point2d::new(LENGTH_M / 2.0, WIDTH_M / 2.0), 1e-12));
    assert_eq!(
        (center.field_center().x_m, center.field_center().y_m),
        (0.0, 0.0)
    );
    assert_eq!(center.symmetry(), corner.symmetry());
    assert_eq!(center.length_m, corner.length_m);
    assert_eq!(center.width_m, corner.width_m);
}

#[test]
fn every_element_including_derived_red_copies_maps_by_the_turn() {
    let corner = parse_game_pack(&corner_text()).expect("corner twin parses");
    let center = parse_game_pack(&center_text()).expect("center pack parses");
    assert_elements_turn(&corner, &center);
}

#[test]
fn the_alliance_flip_commutes_with_the_turn() {
    let corner = parse_game_pack(&corner_text()).expect("corner twin parses");
    let center = parse_game_pack(&center_text()).expect("center pack parses");
    assert_flips_commute(&corner, &center);
}

/// a mirror-symmetric field reflects across x = pivot, and the turn carries
/// that reflection onto the reflection across x = 0.
#[test]
fn mirror_symmetry_also_commutes_with_the_turn() {
    let as_mirror =
        |text: String| text.replace("symmetry = \"rotational\"", "symmetry = \"mirror\"");
    let corner = parse_game_pack(&as_mirror(corner_text())).expect("corner twin parses");
    let center = parse_game_pack(&as_mirror(center_text())).expect("center pack parses");
    assert_eq!(corner.symmetry(), center.symmetry());
    assert_elements_turn(&corner, &center);
    assert_flips_commute(&corner, &center);
}

fn config(pack: Arc<GamePack>, alliance: Alliance, end: Point2d) -> ReplannerConfig {
    let n = pack.terrain.len();
    ReplannerConfig {
        pack,
        alliance,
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

/// a drive from one point to another, in the corner frame.
type Route = ((f64, f64), (f64, f64), Alliance);

fn assert_routes_plan_alike(corner: &Arc<GamePack>, center: &Arc<GamePack>, routes: &[Route]) {
    for &((sx, sy), (ex, ey), alliance) in routes {
        let in_corner = Replanner::plan_route(
            &config(Arc::clone(corner), alliance, Point2d::new(ex, ey)),
            Point2d::new(sx, sy),
        )
        .unwrap_or_else(|| panic!("({sx}, {sy}) -> ({ex}, {ey}) plans on the corner twin"));
        let in_center = Replanner::plan_route(
            &config(
                Arc::clone(center),
                alliance,
                turn(corner, Point2d::new(ex, ey)),
            ),
            turn(corner, Point2d::new(sx, sy)),
        )
        .unwrap_or_else(|| panic!("({sx}, {sy}) -> ({ex}, {ey}) plans on the center pack"));
        let (t_corner, t_center) = (in_corner.duration_s(), in_center.duration_s());
        assert!(
            (t_corner - t_center).abs() < 1e-6,
            "({sx}, {sy}) -> ({ex}, {ey}): {t_corner} s vs {t_center} s"
        );
        for i in 0..=200 {
            let fraction = i as f64 / 200.0;
            let a = turn(corner, in_corner.sample(t_corner * fraction).position);
            let b = in_center.sample(t_center * fraction).position;
            assert!(
                near(a, b, 1e-6),
                "({sx}, {sy}) -> ({ex}, {ey}) at {fraction}: ({}, {}) vs ({}, {})",
                a.x_m,
                a.y_m,
                b.x_m,
                b.y_m
            );
        }
    }
}

#[test]
fn the_same_physical_route_plans_alike_in_both_frames() {
    let corner = Arc::new(parse_game_pack(&corner_text()).expect("corner twin parses"));
    let center = Arc::new(parse_game_pack(&center_text()).expect("center pack parses"));
    // corner-frame start and goal; the hub, the trench caps and the red half
    // all sit between some pair of them.
    let routes = [
        ((2.0, 1.0), (2.5, 7.0), Alliance::Blue),
        ((1.5, 4.0), (7.0, 2.0), Alliance::Blue),
        ((15.0, 7.0), (14.0, 1.0), Alliance::Red),
        ((6.5, 0.8), (6.5, 7.2), Alliance::Blue),
        ((3.0, 2.5), (13.5, 5.5), Alliance::Blue),
    ];
    assert_routes_plan_alike(&corner, &center, &routes);
}

#[test]
fn the_bundled_packs_are_one_field_in_both_frames() {
    let bundled = |path: &str| {
        let path = format!("{}/../../assets/fields/{path}", env!("CARGO_MANIFEST_DIR"));
        let text = std::fs::read_to_string(&path).unwrap_or_else(|e| panic!("read {path}: {e}"));
        Arc::new(parse_game_pack(&text).unwrap_or_else(|e| panic!("parse {path}: {e:?}")))
    };
    // each pack's routes pass its blue structure, its red one, and midfield.
    let packs: [(&str, [Route; 3]); 3] = [
        (
            "rebuilt-2026",
            [
                ((1.5, 4.0), (7.0, 2.0), Alliance::Blue),
                ((15.0, 7.0), (14.0, 1.0), Alliance::Red),
                ((3.0, 2.5), (13.5, 5.5), Alliance::Blue),
            ],
        ),
        (
            "reefscape-2025",
            [
                ((2.5, 5.5), (6.5, 3.0), Alliance::Blue),
                ((15.0, 5.5), (11.0, 3.0), Alliance::Red),
                ((6.5, 2.0), (11.0, 6.5), Alliance::Blue),
            ],
        ),
        (
            "crescendo-2024",
            [
                ((1.5, 5.5), (7.5, 2.0), Alliance::Blue),
                ((15.0, 5.5), (9.0, 2.0), Alliance::Red),
                ((2.0, 2.0), (14.0, 6.5), Alliance::Blue),
            ],
        ),
    ];
    for (id, routes) in packs {
        let corner = bundled(&format!("{id}.toml"));
        let center = bundled(&format!("center/{id}.toml"));
        assert_elements_turn(&corner, &center);
        assert_flips_commute(&corner, &center);
        assert_routes_plan_alike(&corner, &center, &routes);
    }
}
