use super::*;
use crate::field::{
    parse_game_pack, Alliance, GamePack, KeepIn, Obstacle, Point2d, RobotExtension, RobotFootprint,
    Shape,
};
use crate::visibility_graph::SweepHeading;

const PACK: &str = r#"
[meta]
name = "Direct edge parity"
year = 2026
version = 1
[field]
lengthM = 16.0
widthM = 8.0
origin = "alwaysBlue"
symmetry = "rotational"
[[obstacles]]
id = "wall"
shape = "rectangle"
minM = [4.0, 3.0]
maxM = [5.0, 5.0]
[[obstacles]]
id = "disc"
shape = "circle"
centerM = [10.0, 3.0]
radiusM = 0.5
[[terrain]]
id = "bump"
shape = "rectangle"
minM = [7.0, 2.0]
maxM = [8.0, 6.0]
[[regions]]
id = "keepout"
shape = "circle"
centerM = [12.0, 6.0]
radiusM = 1.0
effect = "avoid"
"#;

fn bits(path: Option<PlannedPath>) -> Option<(Vec<(u64, u64)>, u64)> {
    path.map(|p| {
        (
            p.waypoints
                .iter()
                .map(|p| (p.x_m.to_bits(), p.y_m.to_bits()))
                .collect(),
            p.total_distance_m.to_bits(),
        )
    })
}

#[allow(clippy::too_many_arguments)]
fn assert_parity(
    pack: &GamePack,
    start: Point2d,
    end: Point2d,
    alliance: Alliance,
    radius: f64,
    avoid_mask: u64,
    cross_mask: u64,
    extras: &[Obstacle],
    keep_in: &[KeepIn],
    footprint: Option<&RobotFootprint>,
    sweep: &SweepHeading,
) {
    let reference = bits(find_path_with_footprint_impl::<false>(
        pack, start, end, alliance, radius, avoid_mask, cross_mask, extras, keep_in, footprint,
        sweep, None, &mut None,
    ));
    // a cache miss runs the uncached build and then stores it, so the first
    // cached row covers the uncached path; the second row is the hit. The
    // last two plan through the route memo: the first keeps its route and
    // the second returns it.
    let cache = PlanGraphCache::new();
    let graph_row = || {
        bits(find_path_with_footprint_impl::<true>(
            pack,
            start,
            end,
            alliance,
            radius,
            avoid_mask,
            cross_mask,
            extras,
            keep_in,
            footprint,
            sweep,
            Some(&cache),
            &mut None,
        ))
    };
    let memo_row = || {
        bits(find_path_with_footprint_cached(
            pack,
            start,
            end,
            alliance,
            radius,
            avoid_mask,
            cross_mask,
            extras,
            keep_in,
            footprint,
            sweep,
            Some(&cache),
        ))
    };
    for actual in [graph_row(), graph_row(), memo_row(), memo_row()] {
        assert_eq!(
            actual, reference,
            "start={start:?}, end={end:?}, alliance={alliance:?}, radius={radius}, avoid={avoid_mask}, sweep={sweep:?}"
        );
    }
}

fn footprint() -> RobotFootprint {
    RobotFootprint::new(
        vec![
            Point2d::new(-0.4, -0.3),
            Point2d::new(0.4, -0.3),
            Point2d::new(0.4, 0.3),
            Point2d::new(-0.4, 0.3),
        ],
        RobotExtension::none(),
    )
    .unwrap()
}

#[test]
fn custom_avoid_regions_allow_escape_but_reject_contained_targets() {
    let pack = parse_game_pack(PACK).unwrap();
    let cache = PlanGraphCache::new();
    let center = Point2d::new(2.0, 6.0);
    let outside = Point2d::new(2.0, 3.0);
    let footprint = footprint();
    for shape in [
        Shape::Circle {
            center,
            radius_m: 0.7,
        },
        Shape::Rectangle {
            min: Point2d::new(1.3, 5.3),
            max: Point2d::new(2.7, 6.7),
        },
    ] {
        let obstacles = [Obstacle {
            id: "keep-out".into(),
            shape,
            alliance: Alliance::Neutral,
            note: None,
        }];
        for footprint in [None, Some(&footprint)] {
            for cached in [None, Some(&cache), Some(&cache)] {
                let plan = |start, end, alliance| {
                    find_path_with_footprint_cached(
                        &pack,
                        start,
                        end,
                        alliance,
                        0.5,
                        0,
                        0,
                        &obstacles,
                        &[],
                        footprint,
                        &SweepHeading::from_heading_spec(&crate::rotation::HeadingSpec::hold(0.0)),
                        cached,
                    )
                };
                for alliance in [Alliance::Blue, Alliance::Red, Alliance::Neutral] {
                    assert!(
                        plan(outside, center, alliance).is_none(),
                        "An avoided destination cannot have an entry exemption"
                    );
                    assert!(plan(center, center, alliance).is_none());
                    let escape = plan(center, outside, alliance)
                        .expect("A robot can leave a region it starts inside");
                    assert_eq!(escape.waypoints.first(), Some(&center));
                    assert_eq!(escape.waypoints.last(), Some(&outside));
                }
            }
        }
    }
}

#[test]
fn direct_path_matches_full_graph_for_endpoint_and_policy_boundaries() {
    let pack = parse_game_pack(PACK).unwrap();
    let fp = footprint();
    let extra = [Obstacle {
        id: "policy".into(),
        shape: Shape::Circle {
            center: Point2d::new(2.0, 2.0),
            radius_m: 1.0,
        },
        alliance: Alliance::Blue,
        note: None,
    }];
    let rectangle = [KeepIn::Rect {
        min: Point2d::new(1.0, 1.0),
        max: Point2d::new(15.0, 7.0),
    }];
    let circle = [KeepIn::Circle {
        center: Point2d::new(8.0, 4.0),
        radius_m: 6.0,
    }];
    for (start, end) in [
        ((1.0, 1.0), (15.0, 1.0)), // keep-in boundary admission.
        ((0.999999999, 1.0), (2.0, 1.0)),
        ((0.99, 1.0), (2.0, 1.0)),           // Outside explicit keep-in.
        ((-0.1, 1.0), (2.0, 1.0)),           // Implicit field bound admits endpoints.
        ((2.0, 2.0), (3.0, 1.0)),            // custom policy containment escape.
        ((4.5, 4.0), (2.0, 4.0)),            // Solid containment still refused.
        ((3.8, 4.0), (2.0, 4.0)),            // bumper overlap escape.
        ((2.0, 2.7), (6.0, 2.7)),            // exact rectangle tangency.
        ((9.0, 2.2), (11.0, 2.2)),           // exact circle tangency.
        ((7.5, 4.0), (6.0, 4.0)),            // Terrain containment escape.
        ((6.0, 4.0), (9.0, 4.0)),            // Crossed versus un-crossed terrain.
        ((2.0, 1.0), (2.0, 1.0)),            // distinct endpoint indices, same pose.
        ((2.0, 1.0), (14.0, 7.0)),           // Detour.
        ((f64::MAX, 1.0), (-f64::MAX, 1.0)), // infinite chord distance.
    ] {
        for alliance in [Alliance::Blue, Alliance::Red] {
            for keep_in in [&[][..], &rectangle[..], &circle[..]] {
                for (footprint, sweep) in [
                    (None, SweepHeading::Hold(0.0)),
                    (Some(&fp), SweepHeading::Hold(0.0)),
                    (Some(&fp), SweepHeading::Travel),
                    (
                        Some(&fp),
                        SweepHeading::Rotating {
                            start_rad: 0.0,
                            targets_rad: vec![1.2],
                        },
                    ),
                ] {
                    for mask in [0, 1] {
                        assert_parity(
                            &pack,
                            Point2d::new(start.0, start.1),
                            Point2d::new(end.0, end.1),
                            alliance,
                            0.3,
                            0,
                            mask,
                            &extra,
                            keep_in,
                            footprint,
                            &sweep,
                        );
                    }
                }
            }
        }
    }
}

#[test]
fn direct_path_matches_full_graph_over_seeded_geometry_matrix() {
    let pack = parse_game_pack(PACK).unwrap();
    let fp = footprint();
    let mut seed = 0x79bb_bc43_01d5_9201u64;
    let mut random = || {
        seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1);
        (seed >> 11) as f64 / (1u64 << 53) as f64
    };
    for i in 0..256 {
        let start = Point2d::new(random() * 18.0 - 1.0, random() * 10.0 - 1.0);
        let end = Point2d::new(random() * 18.0 - 1.0, random() * 10.0 - 1.0);
        let footprint = (i % 3 == 0).then_some(&fp);
        let sweep = if i % 2 == 0 {
            SweepHeading::Travel
        } else {
            SweepHeading::Hold(random() * 6.0)
        };
        assert_parity(
            &pack,
            start,
            end,
            if i % 2 == 0 {
                Alliance::Blue
            } else {
                Alliance::Red
            },
            [0.0, 0.1, 0.3, 0.5][i % 4],
            if i % 3 == 0 {
                pack.default_avoid_mask()
            } else {
                0
            },
            (i % 2) as u64,
            &[],
            &[],
            footprint,
            &sweep,
        );
    }
}

#[test]
fn direct_path_matches_full_graph_for_centered_and_unbounded_fields() {
    let centered = parse_game_pack(
        &PACK
            .split("[[obstacles]]")
            .next()
            .unwrap()
            .replace("alwaysBlue", "fieldCenter"),
    )
    .unwrap();
    let mut unbounded = parse_game_pack(PACK).unwrap();
    unbounded.length_m = 0.0;
    unbounded.width_m = 0.0;
    for pack in [&centered, &unbounded] {
        for alliance in [Alliance::Blue, Alliance::Red] {
            assert_parity(
                pack,
                Point2d::new(-7.0, -3.0),
                Point2d::new(-1.0, -3.0),
                alliance,
                0.3,
                0,
                0,
                &[],
                &[],
                None,
                &SweepHeading::Hold(0.0),
            );
        }
    }
}

#[test]
fn direct_paths_leave_corner_cache_unbuilt_and_detours_populate_it() {
    let pack = parse_game_pack(PACK).unwrap();
    let cache = PlanGraphCache::new();
    let start = Point2d::new(2.0, 1.0);
    let direct = find_path_with_footprint_cached(
        &pack,
        start,
        Point2d::new(6.0, 1.0),
        Alliance::Blue,
        0.3,
        0,
        0,
        &[],
        &[],
        None,
        &SweepHeading::Hold(0.0),
        Some(&cache),
    )
    .unwrap();
    assert_eq!(direct.waypoints.len(), 2);
    assert_eq!(cache.entry_count(), 0);
    let detour = find_path_with_footprint_cached(
        &pack,
        start,
        Point2d::new(6.0, 6.0),
        Alliance::Blue,
        0.3,
        0,
        0,
        &[],
        &[],
        None,
        &SweepHeading::Hold(0.0),
        Some(&cache),
    )
    .unwrap();
    assert!(detour.waypoints.len() > 2);
    assert_eq!(cache.entry_count(), 1);
}

#[test]
fn containment_escape_preserves_full_graph_floating_point_tie_breaking() {
    let mut pack = parse_game_pack(PACK).unwrap();
    pack.obstacles.clear();
    pack.terrain.clear();
    let extra = [Obstacle {
        id: "policy".into(),
        shape: Shape::Rectangle {
            min: Point2d::new(4.0, 3.0),
            max: Point2d::new(5.0, 5.0),
        },
        alliance: Alliance::Blue,
        note: None,
    }];
    assert_parity(
        &pack,
        Point2d::new(4.2, 3.2),
        Point2d::new(3.4875000000000003, 2.4875000000000003),
        Alliance::Blue,
        0.3,
        0,
        0,
        &extra,
        &[],
        None,
        &SweepHeading::Hold(0.0),
    );
    pack.obstacles.push(extra[0].clone());
    assert_parity(
        &pack,
        Point2d::new(3.8, 2.8),
        Point2d::new(3.6968, 2.6968),
        Alliance::Blue,
        0.3,
        0,
        0,
        &[],
        &[],
        None,
        &SweepHeading::Hold(0.0),
    );
}
