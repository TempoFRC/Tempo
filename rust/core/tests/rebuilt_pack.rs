// integration tests for REBUILT game packs through the crate's public API.
// Archived geometry in tests/fixtures/planning/fields/ preserves the original
// schema forms, alliance naming, dimensions, and scoring locations. The
// assets_pack_* tests separately check the current bundled pack.

use tempo_core::ffi;
use tempo_core::field::{parse_game_pack, Alliance, Point2d};

/// path to the legacy REBUILT fixture, relative to the crate root.
/// env!("CARGO_MANIFEST_DIR") gives rust/core/, two levels below the repository root.
const REBUILT_TOML_PATH: &str = concat!(
    env!("CARGO_MANIFEST_DIR"),
    "/../../tests/fixtures/planning/fields/rebuilt2026Legacy.toml"
);

fn load_rebuilt() -> tempo_core::field::GamePack {
    let toml_str = std::fs::read_to_string(REBUILT_TOML_PATH)
        .expect("should find tests/fixtures/planning/fields/rebuilt2026Legacy.toml");
    parse_game_pack(&toml_str).expect("should parse without errors")
}

#[test]
fn parses_full_rebuilt_pack() {
    let pack = load_rebuilt();
    assert_eq!(pack.meta.name, "REBUILT 2026");
    assert_eq!(pack.meta.year, 2026);
    assert_eq!(pack.meta.schema_version, 1);
}

#[test]
fn field_dimensions_match_manual() {
    // Manual §5.1: "317.7in (~8.07m) by 651.2in (~16.54m)"
    let pack = load_rebuilt();
    assert!((pack.length_m - 16.54).abs() < 0.01);
    assert!((pack.width_m - 8.07).abs() < 0.01);
}

#[test]
fn field_center_is_middle_of_field() {
    // Alliance mirror rotates around this point, so every red-alliance auto
    // depends on it.
    let pack = load_rebuilt();
    let center = pack.field_center();
    assert!((center.x_m - 8.27).abs() < 0.01);
    assert!((center.y_m - 4.035).abs() < 0.01);
}

#[test]
fn has_both_hubs() {
    let pack = load_rebuilt();
    assert!(pack.obstacles.iter().any(|o| o.id == "hubBlue"));
    assert!(pack.obstacles.iter().any(|o| o.id == "hubRed"));
}

#[test]
fn has_both_towers() {
    let pack = load_rebuilt();
    assert!(pack.obstacles.iter().any(|o| o.id == "towerBlue"));
    assert!(pack.obstacles.iter().any(|o| o.id == "towerRed"));
}

#[test]
fn alliance_filtering_returns_correct_obstacles() {
    // a blue-alliance plan sees blue and neutral obstacles and no red-only
    // ones. REBUILT declares no neutral obstacles, so the blue view is exactly
    // the blue-colored obstacles.
    let pack = load_rebuilt();
    let blue_obstacles: Vec<_> = pack.obstacles_for(Alliance::Blue).collect();
    let red_obstacles: Vec<_> = pack.obstacles_for(Alliance::Red).collect();

    assert!(blue_obstacles.iter().any(|o| o.id == "hubBlue"));
    assert!(blue_obstacles.iter().any(|o| o.id == "towerBlue"));
    assert!(!blue_obstacles.iter().any(|o| o.id == "hubRed"));
    assert!(!blue_obstacles.iter().any(|o| o.id == "towerRed"));

    assert!(red_obstacles.iter().any(|o| o.id == "hubRed"));
    assert!(red_obstacles.iter().any(|o| o.id == "towerRed"));
    assert!(!red_obstacles.iter().any(|o| o.id == "hubBlue"));
}

#[test]
fn point_inside_hub_is_detected_as_obstacle() {
    // exercises the full query path: alliance filtering + shape test.
    let pack = load_rebuilt();
    let hub_blue_center = Point2d::new(4.03, 4.035);
    assert!(pack.point_in_obstacle(hub_blue_center, Alliance::Blue));
}

#[test]
fn point_in_neutral_zone_is_clear() {
    // a point in the middle of the NEUTRAL ZONE, away from any HUB, is not an
    // obstacle.
    let pack = load_rebuilt();
    let mid_neutral = Point2d::new(8.0, 2.0); // center-ish, but offset in Y
    assert!(!pack.point_in_obstacle(mid_neutral, Alliance::Blue));
    assert!(!pack.point_in_obstacle(mid_neutral, Alliance::Red));
}

#[test]
fn all_zones_present() {
    let pack = load_rebuilt();
    let zone_ids: Vec<&str> = pack.zones.iter().map(|z| z.id.as_str()).collect();
    assert!(zone_ids.contains(&"allianceZoneBlue"));
    assert!(zone_ids.contains(&"allianceZoneRed"));
    assert!(zone_ids.contains(&"neutralZone"));
}

#[test]
fn point_in_zone_distinguishes_alliance_and_neutral_zones() {
    let pack = load_rebuilt();
    // a point 2m into the blue half lands in the blue ALLIANCE ZONE
    assert!(pack.point_in_zone(Point2d::new(2.0, 4.0), "allianceZoneBlue"));
    // the same point is outside the NEUTRAL ZONE
    assert!(!pack.point_in_zone(Point2d::new(2.0, 4.0), "neutralZone"));
    // a point in the middle lands in the NEUTRAL ZONE
    assert!(pack.point_in_zone(Point2d::new(8.0, 4.0), "neutralZone"));
}

#[test]
fn tempo_pack_field_center_ffi_roundtrip() {
    // the FFI getter returns the field center over the C ABI: the pivot every
    // Java alliance-flip uses.
    let toml_str =
        std::fs::read_to_string(REBUILT_TOML_PATH).expect("should find rebuilt-2026.toml");
    let len: u32 = toml_str.len().try_into().expect("pack fits in u32");
    let ptr = unsafe { ffi::tempo_load_pack(toml_str.as_ptr(), len) };
    assert!(!ptr.is_null(), "tempo_load_pack should succeed");

    let mut out = [0.0f64; 2];
    let ok = unsafe { ffi::tempo_pack_field_center(ptr.cast_const(), out.as_mut_ptr()) };
    assert_eq!(ok, 1, "tempo_pack_field_center should return 1 on success");
    assert!(
        (out[0] - 8.27).abs() < 0.01,
        "cx should be ~8.27, got {}",
        out[0]
    );
    assert!(
        (out[1] - 4.035).abs() < 0.01,
        "cy should be ~4.035, got {}",
        out[1]
    );

    unsafe { ffi::tempo_free_pack(ptr) };
}

#[test]
fn tempo_pack_field_center_null_returns_zero() {
    let mut out = [0.0f64; 2];
    let ok = unsafe { ffi::tempo_pack_field_center(std::ptr::null(), out.as_mut_ptr()) };
    assert_eq!(ok, 0, "should return 0 for null handle");
}

#[test]
fn mirroring_name_swaps_present() {
    // the mirror system reads these rules to rename places. Dropping them from
    // the pack makes mirrored autos fail with no other symptom.
    let pack = load_rebuilt();
    let alliance_swaps = &pack.mirroring.alliance_swaps;

    assert!(
        alliance_swaps
            .iter()
            .any(|s| s.from == "hubBlue" && s.to == "hubRed"),
        "expected hubBlue -> hubRed in alliance swaps, got {:?}",
        alliance_swaps
            .iter()
            .map(|s| (&s.from, &s.to))
            .collect::<Vec<_>>()
    );
    assert!(
        alliance_swaps
            .iter()
            .any(|s| s.from == "towerBlue" && s.to == "towerRed"),
        "expected towerBlue -> towerRed in alliance swaps"
    );
    assert!(
        alliance_swaps
            .iter()
            .any(|s| s.from == "allianceZoneBlue" && s.to == "allianceZoneRed"),
        "expected allianceZoneBlue -> allianceZoneRed in alliance swaps"
    );

    let symmetry_swaps = &pack.mirroring.symmetry_swaps;
    assert!(
        symmetry_swaps
            .iter()
            .any(|s| s.from == "bumpBlueLeft" && s.to == "bumpBlueRight"),
        "expected bumpBlueLeft -> bumpBlueRight in symmetry swaps"
    );
}

// derive-authored pack: the same field authored blue-only with a declared symmetry.
// 79-line TOML vs the v1 pack's 170.

const REBUILT_DERIVED_TOML_PATH: &str = concat!(
    env!("CARGO_MANIFEST_DIR"),
    "/../../tests/fixtures/planning/fields/rebuilt2026Derived.toml"
);

fn load_rebuilt_derived() -> tempo_core::field::GamePack {
    let toml_str = std::fs::read_to_string(REBUILT_DERIVED_TOML_PATH)
        .expect("should find tests/fixtures/planning/fields/rebuilt2026Derived.toml");
    parse_game_pack(&toml_str).expect("derived pack should parse")
}

#[test]
fn derived_pack_parses() {
    let pack = load_rebuilt_derived();
    assert_eq!(pack.meta.name, "REBUILT 2026");
    assert_eq!(pack.meta.schema_version, 1);
}

#[test]
fn v2_derives_the_red_half_from_blue() {
    let pack = load_rebuilt_derived();
    // authored blue + derived red for each per-alliance element.
    assert!(pack
        .obstacles
        .iter()
        .any(|o| o.id == "hub" && o.alliance == Alliance::Blue));
    assert!(pack
        .obstacles
        .iter()
        .any(|o| o.id == "hub" && o.alliance == Alliance::Red));
    assert!(pack
        .terrain
        .iter()
        .any(|t| t.obstacle.id == "bumpLeft" && t.obstacle.alliance == Alliance::Red));
    // the neutral region spans the center and is not duplicated.
    assert_eq!(
        pack.zones.iter().filter(|z| z.id == "neutralZone").count(),
        1
    );
}

#[test]
fn v2_bumps_are_terrain_zones() {
    let pack = load_rebuilt_derived();
    // Terrain is a named zone (id + geometry). The incline/speed fields are
    // parsed leniently (ignored), so a v2 pack carrying them still loads.
    let _bump = pack
        .terrain
        .iter()
        .find(|t| t.obstacle.id == "bumpLeft" && t.obstacle.alliance == Alliance::Blue)
        .expect("bumpLeft terrain");
    // Default: terrain is routed around (planned as a hard obstacle) unless a
    // segment opts in via .cross(). obstacles_for_planning always treats it hard.
    let mask = pack.default_avoid_mask();
    assert!(pack
        .obstacles_for_planning(Alliance::Blue, mask)
        .any(|o| o.id == "bumpLeft"));
    // planning_sets with no cross bit keeps it hard; setting its bit makes it crossable.
    let idx = pack
        .terrain
        .iter()
        .position(|t| t.obstacle.id == "bumpLeft")
        .unwrap();
    let (hard0, cross0) = pack.planning_sets(Alliance::Blue, mask, 0);
    assert!(hard0.iter().any(|o| o.id == "bumpLeft"));
    assert!(cross0.is_empty());
    let (_, cross1) = pack.planning_sets(Alliance::Blue, mask, 1u64 << idx);
    assert!(cross1.iter().any(|t| t.obstacle.id == "bumpLeft"));
}

#[test]
fn v2_derived_red_hub_is_self_consistent_rotation_of_blue() {
    use tempo_core::field::Shape;
    let pack = load_rebuilt_derived();
    let c = pack.field_center();
    let blue = pack
        .obstacles
        .iter()
        .find(|o| o.id == "hub" && o.alliance == Alliance::Blue)
        .unwrap();
    let red = pack
        .obstacles
        .iter()
        .find(|o| o.id == "hub" && o.alliance == Alliance::Red)
        .unwrap();
    if let (Shape::Polygon { vertices: bv }, Shape::Polygon { vertices: rv }) =
        (&blue.shape, &red.shape)
    {
        // every red vertex is the 180° rotation of the matching blue vertex.
        for (b, r) in bv.iter().zip(rv.iter()) {
            assert!((r.x_m - (2.0 * c.x_m - b.x_m)).abs() < 1e-6);
            assert!((r.y_m - (2.0 * c.y_m - b.y_m)).abs() < 1e-6);
        }
    } else {
        panic!("expected hub polygons");
    }
}

// Simulator pack (tests/fixtures/planning/fields/rebuilt2026Sim.toml).
// Every obstacle was verified against the physics geometry of maple-sim's
// Arena2026Rebuilt(false), physics-engine bugs included, by dumping the dyn4j
// world bodies (FieldGeometryDumpTest); the pack's header records the quirks.
// These tests pin that geometry so an edit that corrupts it fails here rather
// than on a robot. The Java swerve example carries a deploy copy for its
// simulator, which CI checks against this fixture.
//
// The field_pack_* tests check rebuilt2026Field.toml, which is authored from
// the FE-2026 dimension drawings for competition use.

const REBUILT_SIM_TOML_PATH: &str = concat!(
    env!("CARGO_MANIFEST_DIR"),
    "/../../tests/fixtures/planning/fields/rebuilt2026Sim.toml"
);

fn load_sim_pack() -> tempo_core::field::GamePack {
    let toml_str = std::fs::read_to_string(REBUILT_SIM_TOML_PATH)
        .expect("should find tests/fixtures/planning/fields/rebuilt2026Sim.toml");
    parse_game_pack(&toml_str).expect("sim-faithful pack should parse")
}

#[test]
fn sim_pack_field_dimensions() {
    // Pack header: "Matches maple-sim's border segments exactly
    // (FIELD_LENGTH = 16.541)."
    // width_m = 8.052 reproduces an internal maple-sim inconsistency rather
    // than the real field width; see field_pack_dimensions below for the
    // competition pack (8.0693).
    let pack = load_sim_pack();
    assert!(
        (pack.length_m - 16.541).abs() < 1e-3,
        "length_m = {}",
        pack.length_m
    );
    assert!(
        (pack.width_m - 8.052).abs() < 1e-3,
        "width_m = {}",
        pack.width_m
    );
}

#[test]
fn sim_pack_all_obstacles_present() {
    let pack = load_sim_pack();
    for id in [
        "hub",
        "hubRed",
        "tower",
        "towerRed",
        "trenchRight",
        "trenchLeft",
        "trenchRightRed",
    ] {
        assert!(
            pack.obstacles.iter().any(|o| o.id == id),
            "expected obstacle '{}' in sim-faithful pack",
            id
        );
    }
}

#[test]
fn sim_pack_no_red_far_trench_cap() {
    // Pack header: "There is NO red far trench cap at all -- the arena builds
    // the blue near cap twice (duplicate body) instead of a red far cap. The
    // red far lane ... is physically open." Pins that asymmetry, which is
    // sim-only; see field_pack_has_four_symmetric_trench_caps below for the
    // competition pack, where all four caps exist.
    let pack = load_sim_pack();
    assert!(
        !pack.obstacles.iter().any(|o| o.id == "trenchLeftRed"),
        "trenchLeftRed should not exist -- the red left lane is physically open"
    );
}

#[test]
fn sim_pack_hub_coordinates() {
    let pack = load_sim_pack();
    let (min, max) = pack
        .element_bounds("hub")
        .expect("hub obstacle should exist");
    assert!((min.x_m - 4.0005).abs() < 1e-3, "min.x_m = {}", min.x_m);
    assert!((min.y_m - 3.4376).abs() < 1e-3, "min.y_m = {}", min.y_m);
    assert!((max.x_m - 5.1943).abs() < 1e-3, "max.x_m = {}", max.x_m);
    assert!((max.y_m - 4.6314).abs() < 1e-3, "max.y_m = {}", max.y_m);
}

#[test]
fn sim_pack_red_tower_is_higher_than_blue() {
    // Pack header: "The red tower is a genuine one-off: y-center 4.318
    // (170 in), 12 in higher than the blue tower's 4.0386 (159 in)." A pure
    // 180-degree mirror would put the two y-centers symmetric about field
    // center; this offset is physics-verified. See
    // field_pack_tower_is_symmetric below for the competition pack,
    // where the tower is an exact mirror pair.
    let pack = load_sim_pack();
    let (blue_min, blue_max) = pack
        .element_bounds("tower")
        .expect("tower obstacle should exist");
    let (red_min, red_max) = pack
        .element_bounds("towerRed")
        .expect("towerRed obstacle should exist");
    let blue_y_center = (blue_min.y_m + blue_max.y_m) * 0.5;
    let red_y_center = (red_min.y_m + red_max.y_m) * 0.5;
    let delta = red_y_center - blue_y_center;
    assert!(
        (0.27..=0.29).contains(&delta),
        "expected red tower y-center offset in [0.27, 0.29] m, got {}",
        delta
    );
}

#[test]
fn sim_pack_bump_terrain_is_symmetric() {
    // Pack header: "The bump TERRAIN is genuinely symmetric (defined off
    // field center) and is the one family still derived by the declared
    // symmetry." bumpNear/bumpFar are authored blue; their red copies are
    // rotational-symmetry derived (mirror defaults to true, unlike the
    // explicitly-authored obstacles above which all set mirror = false).
    let pack = load_sim_pack();
    assert_eq!(
        pack.terrain.len(),
        4,
        "expected 4 terrain entries (2 authored blue + 2 derived red)"
    );
    let red_count = pack
        .terrain
        .iter()
        .filter(|t| t.obstacle.alliance == Alliance::Red)
        .count();
    assert_eq!(
        red_count, 2,
        "expected exactly 2 derived Red-alliance terrain entries"
    );
}

#[test]
fn sim_pack_regions_present() {
    let pack = load_sim_pack();
    let zone_ids: Vec<&str> = pack.zones.iter().map(|z| z.id.as_str()).collect();
    assert!(zone_ids.contains(&"neutralZone"));
    assert!(zone_ids.contains(&"allianceZone"));
}

// the bundled pack supplies the default field to the editor and robot bindings.
// its blue geometry expands across the field width through mirrorH and across
// alliances through rotational symmetry.

const REBUILT_ASSETS_TOML_PATH: &str = concat!(
    env!("CARGO_MANIFEST_DIR"),
    "/../../assets/fields/rebuilt-2026.toml"
);

fn load_assets() -> tempo_core::field::GamePack {
    let toml_str = std::fs::read_to_string(REBUILT_ASSETS_TOML_PATH)
        .expect("should find assets/fields/rebuilt-2026.toml");
    parse_game_pack(&toml_str).expect("assets pack should parse")
}

#[test]
fn assets_pack_loads_and_is_v2() {
    let pack = load_assets();
    assert_eq!(pack.meta.schema_version, 1);
}

#[test]
fn assets_pack_dimensions() {
    let pack = load_assets();
    assert!(
        (pack.length_m - 16.541).abs() < 1e-3,
        "length_m = {}",
        pack.length_m
    );
    assert!(
        (pack.width_m - 8.0693).abs() < 1e-3,
        "width_m = {}",
        pack.width_m
    );
}

#[test]
fn assets_pack_has_symmetry_derived_red() {
    // Confirms the pack authors blue and the rotational-symmetry derivation
    // actually ran to produce the red half (mirrors v2_derives_the_red_half_from_blue).
    let pack = load_assets();
    assert!(pack
        .obstacles
        .iter()
        .any(|o| o.id == "hub" && o.alliance == Alliance::Blue));
    assert!(pack
        .obstacles
        .iter()
        .any(|o| o.id == "hub" && o.alliance == Alliance::Red));
}

#[test]
fn assets_pack_trench_caps_derive_their_red_halves() {
    // mirrorH creates trenchRight on blue; rotational symmetry creates the
    // red pair under the same ids.
    let pack = load_assets();
    for id in ["trenchLeft", "trenchRight"] {
        assert!(
            pack.obstacles.iter().any(|o| o.id == id),
            "expected trench-cap obstacle '{}' in the assets pack",
            id
        );
    }
    let blue_count = pack
        .obstacles
        .iter()
        .filter(|o| o.id.starts_with("trench") && o.alliance == Alliance::Blue)
        .count();
    let red_count = pack
        .obstacles
        .iter()
        .filter(|o| o.id.starts_with("trench") && o.alliance == Alliance::Red)
        .count();
    assert_eq!(
        blue_count, 2,
        "expected 2 blue trench caps, got {}",
        blue_count
    );
    assert_eq!(
        red_count, 2,
        "expected 2 derived red trench caps, got {}",
        red_count
    );
}

#[test]
fn assets_pack_geometry_matches_authored_bounds_and_both_mirrors() {
    use tempo_core::field::Shape;
    let pack = load_assets();
    assert_eq!(pack.obstacles.len(), 8);
    assert_eq!(pack.terrain.len(), 6);
    // the two authored regions, with the alliance one carrying a rotated copy.
    let zone_ids: Vec<&str> = pack.zones.iter().map(|z| z.id.as_str()).collect();
    assert_eq!(zone_ids, ["neutralZone", "allianceZone", "allianceZone"]);
    for (id, alliance, bounds) in [
        (
            "neutralZone",
            Alliance::Neutral,
            [5.2291, 0.0, 11.3119, 8.0693],
        ),
        ("allianceZone", Alliance::Blue, [0.0, 0.0, 4.0218, 8.0693]),
        (
            "allianceZone",
            Alliance::Red,
            [12.5192, 0.0, 16.541, 8.0693],
        ),
    ] {
        let zone = pack
            .zones
            .iter()
            .find(|z| z.id == id && z.alliance == alliance)
            .unwrap_or_else(|| panic!("{id} for {alliance:?}"));
        match zone.shape {
            Shape::Rectangle { min, max } => {
                for (found, want) in [min.x_m, min.y_m, max.x_m, max.y_m].iter().zip(bounds) {
                    assert!(
                        (found - want).abs() < 1e-9,
                        "{id} for {alliance:?} bounds: {found} against {want}"
                    );
                }
            }
            _ => panic!("{id} is authored as a rectangle"),
        }
    }
    for (id, terrain, bounds) in [
        ("hub", false, [4.03, 3.436, 5.225, 4.633]),
        ("tower", false, [1.0, 3.1, 1.125, 4.4]),
        ("trenchLeft", false, [4.03, 6.485, 5.225, 6.79]),
        ("trenchRight", false, [4.03, 1.2793, 5.225, 1.5843]),
        ("depot", true, [0.0, 5.43, 0.682, 6.5]),
        ("bumpLeft", true, [4.061, 4.633, 5.19, 6.485]),
        ("bumpRight", true, [4.061, 1.5843, 5.19, 3.4363]),
    ] {
        for alliance in [Alliance::Blue, Alliance::Red] {
            let obstacle = if terrain {
                pack.terrain
                    .iter()
                    .map(|t| &t.obstacle)
                    .find(|o| o.id == id && o.alliance == alliance)
            } else {
                pack.obstacles
                    .iter()
                    .find(|o| o.id == id && o.alliance == alliance)
            }
            .expect("field element must exist for each alliance");
            let expected = if alliance == Alliance::Blue {
                bounds
            } else {
                [
                    pack.length_m - bounds[2],
                    pack.width_m - bounds[3],
                    pack.length_m - bounds[0],
                    pack.width_m - bounds[1],
                ]
            };
            let Shape::Rectangle { min, max } = &obstacle.shape else {
                panic!("{id} must be a rectangle");
            };
            for (actual, expected) in [min.x_m, min.y_m, max.x_m, max.y_m]
                .into_iter()
                .zip(expected)
            {
                assert!(
                    (actual - expected).abs() < 1e-9,
                    "{id} {alliance:?}: {actual} != {expected}"
                );
            }
        }
    }
}

#[test]
fn assets_pack_tower_is_symmetric() {
    // sheet 11 AprilTags: Tower Blue Y-center + Tower Red Y-center =
    // 8.0693 m = field width exactly, a true 180-degree mirror pair without
    // the sim pack's +279mm offset. Mirrors field_pack_tower_is_symmetric.
    // Red is derived under the same "tower" id, so element_bounds(id) (which
    // returns the first match) can't distinguish alliances; looked up
    // directly via the alliance-filtered obstacle list instead.
    use tempo_core::field::Shape;
    let pack = load_assets();
    let c = pack.field_center();
    let blue = pack
        .obstacles
        .iter()
        .find(|o| o.id == "tower" && o.alliance == Alliance::Blue)
        .expect("blue tower should exist");
    let red = pack
        .obstacles
        .iter()
        .find(|o| o.id == "tower" && o.alliance == Alliance::Red)
        .expect("red tower should exist (derived by rotational symmetry)");
    let (blue_min, blue_max) = match &blue.shape {
        Shape::Rectangle { min, max } => (*min, *max),
        other => panic!("expected tower to be a Rectangle, got {:?}", other),
    };
    let (red_min, red_max) = match &red.shape {
        Shape::Rectangle { min, max } => (*min, *max),
        other => panic!("expected tower to be a Rectangle, got {:?}", other),
    };
    assert!((red_min.x_m - (2.0 * c.x_m - blue_max.x_m)).abs() < 1e-3);
    assert!((red_min.y_m - (2.0 * c.y_m - blue_max.y_m)).abs() < 1e-3);
    assert!((red_max.x_m - (2.0 * c.x_m - blue_min.x_m)).abs() < 1e-3);
    assert!((red_max.y_m - (2.0 * c.y_m - blue_min.y_m)).abs() < 1e-3);

    let blue_y_center = (blue_min.y_m + blue_max.y_m) * 0.5;
    let red_y_center = (red_min.y_m + red_max.y_m) * 0.5;
    let delta = red_y_center - blue_y_center;
    assert!(
        !(0.27..=0.29).contains(&delta),
        "red tower y-center offset {} should NOT fall in the sim pack's +279mm quirk range",
        delta
    );
}

// Competition pack (tests/fixtures/planning/fields/rebuilt2026Field.toml),
// authored from the official FE-2026 Rev B field dimension drawings
// (2026-field-dimension-dwgs.pdf). Where the sim block pins maple-sim's
// quirks (width 8.052, no red-far trench cap, +279mm red-tower offset), this
// block pins the drawing-derived geometry: width 8.069, a hexagonal hub whose
// red half is an exact rotational mirror of blue, a symmetric tower, and 4
// symmetric trench caps including the red-far cap the sim pack omits. The
// fixture header lists the drawing-sheet references; all 7 flagged values
// are pinned as authored. The robot example checker compares the deploy
// copies against this fixture.

const REBUILT_FIELD_TOML_PATH: &str = concat!(
    env!("CARGO_MANIFEST_DIR"),
    "/../../tests/fixtures/planning/fields/rebuilt2026Field.toml"
);

fn load_field() -> tempo_core::field::GamePack {
    let toml_str = std::fs::read_to_string(REBUILT_FIELD_TOML_PATH)
        .expect("should find tests/fixtures/planning/fields/rebuilt2026Field.toml");
    parse_game_pack(&toml_str).expect("field-faithful deploy pack should parse")
}

#[test]
fn field_pack_dimensions() {
    // sheet 3 (317.69 in) + Sheet 4 Section A-A (317.688 in) both give
    // ~8.0693 m, unlike the sim block's sim_pack_field_dimensions pin of
    // 8.052 m (a reproduced maple-sim internal inconsistency).
    let pack = load_field();
    assert!(
        (pack.length_m - 16.541).abs() < 1e-3,
        "length_m = {}",
        pack.length_m
    );
    assert!(
        (pack.width_m - 8.0693).abs() < 1e-3,
        "width_m = {}",
        pack.width_m
    );
}

#[test]
fn field_pack_hub_is_hexagon() {
    // sheet 3/7/11: the hub is a hexagonal hopper/funnel, not a plain rectangle.
    use tempo_core::field::Shape;
    let pack = load_field();
    let hub = pack
        .obstacles
        .iter()
        .find(|o| o.id == "hub")
        .expect("hub obstacle should exist");
    match &hub.shape {
        Shape::Polygon { vertices } => {
            assert_eq!(
                vertices.len(),
                6,
                "expected a hexagonal hub, got {} vertices",
                vertices.len()
            );
        }
        other => panic!("expected hub to be a Polygon, got {:?}", other),
    }
}

#[test]
fn field_pack_hub_coordinates() {
    // pins the hub extents from the pack's own audit table: the Y-extent
    // (135.09-182.60 in -> 3.4313-4.6380 m) is Sheet 11 tag-derived; the X
    // point-tip extent (3.9286-5.3224 m, FLAG-2) is the hexagon geometry
    // authored in this pack. Mirrors the sim block's
    // sim_pack_hub_coordinates idiom, but computes bounds from the blue
    // polygon directly: element_bounds(id) returns the first match and can't
    // distinguish alliances here because the red hub is symmetry-derived
    // under the same "hub" id.
    use tempo_core::field::Shape;
    let pack = load_field();
    let blue = pack
        .obstacles
        .iter()
        .find(|o| o.id == "hub" && o.alliance == Alliance::Blue)
        .expect("blue hub should exist");
    let vertices = match &blue.shape {
        Shape::Polygon { vertices } => vertices,
        other => panic!("expected hub to be a Polygon, got {:?}", other),
    };
    let min_x = vertices.iter().map(|v| v.x_m).fold(f64::INFINITY, f64::min);
    let max_x = vertices
        .iter()
        .map(|v| v.x_m)
        .fold(f64::NEG_INFINITY, f64::max);
    let min_y = vertices.iter().map(|v| v.y_m).fold(f64::INFINITY, f64::min);
    let max_y = vertices
        .iter()
        .map(|v| v.y_m)
        .fold(f64::NEG_INFINITY, f64::max);
    assert!((min_x - 3.9286).abs() < 1e-3, "hub min x = {}", min_x);
    assert!((max_x - 5.3224).abs() < 1e-3, "hub max x = {}", max_x);
    assert!((min_y - 3.4313).abs() < 1e-3, "hub min y = {}", min_y);
    assert!((max_y - 4.6380).abs() < 1e-3, "hub max y = {}", max_y);
    // Audit table: Hub Blue center [4.6255, 4.03465].
    let cx = (min_x + max_x) * 0.5;
    let cy = (min_y + max_y) * 0.5;
    assert!((cx - 4.6255).abs() < 1e-3, "hub center x = {}", cx);
    assert!((cy - 4.03465).abs() < 1e-3, "hub center y = {}", cy);
}

#[test]
fn field_pack_red_hub_is_rotational_mirror_of_blue() {
    // same idiom as v2_derived_red_hub_is_self_consistent_rotation_of_blue
    // above: every red hub vertex is the 180-degree rotation of the matching
    // blue vertex about the field center.
    use tempo_core::field::Shape;
    let pack = load_field();
    let c = pack.field_center();
    let blue = pack
        .obstacles
        .iter()
        .find(|o| o.id == "hub" && o.alliance == Alliance::Blue)
        .expect("blue hub should exist");
    let red = pack
        .obstacles
        .iter()
        .find(|o| o.id == "hub" && o.alliance == Alliance::Red)
        .expect("red hub should exist (derived by rotational symmetry)");
    if let (Shape::Polygon { vertices: bv }, Shape::Polygon { vertices: rv }) =
        (&blue.shape, &red.shape)
    {
        assert_eq!(
            bv.len(),
            rv.len(),
            "blue/red hub vertex counts should match"
        );
        for (b, r) in bv.iter().zip(rv.iter()) {
            assert!((r.x_m - (2.0 * c.x_m - b.x_m)).abs() < 1e-6);
            assert!((r.y_m - (2.0 * c.y_m - b.y_m)).abs() < 1e-6);
        }
    } else {
        panic!("expected hub polygons");
    }
}

#[test]
fn field_pack_tower_is_symmetric() {
    // sheet 11 AprilTags: Tower Blue Y-center (3.9616) + Tower Red Y-center
    // (4.1077) = 8.0693 m = field width exactly, a true 180-degree mirror
    // pair. Contrasts the sim block's sim_pack_red_tower_is_higher_than_blue
    // pin, which puts the red tower 0.27-0.29 m higher than a true mirror
    // (the sim's blue/red Y-centers sum to 329 in != 317.69 in, not a valid
    // mirror).
    //
    // the field pack derives red via `mirror = true` on the same id ("tower")
    // rather than a separate "towerRed" id, so element_bounds(id), which
    // returns the first match, cannot distinguish the alliances; the lookup
    // goes through the alliance-filtered obstacle list instead, still reading
    // only public GamePack fields.
    use tempo_core::field::Shape;
    let pack = load_field();
    let c = pack.field_center();
    let blue = pack
        .obstacles
        .iter()
        .find(|o| o.id == "tower" && o.alliance == Alliance::Blue)
        .expect("blue tower should exist");
    let red = pack
        .obstacles
        .iter()
        .find(|o| o.id == "tower" && o.alliance == Alliance::Red)
        .expect("red tower should exist (derived by rotational symmetry)");
    let (blue_min, blue_max) = match &blue.shape {
        Shape::Rectangle { min, max } => (*min, *max),
        other => panic!("expected tower to be a Rectangle, got {:?}", other),
    };
    let (red_min, red_max) = match &red.shape {
        Shape::Rectangle { min, max } => (*min, *max),
        other => panic!("expected tower to be a Rectangle, got {:?}", other),
    };
    // exact rotational mirror: red bounds = 180-degree rotation of blue bounds
    // about field center (min/max swap under rotation).
    assert!((red_min.x_m - (2.0 * c.x_m - blue_max.x_m)).abs() < 1e-3);
    assert!((red_min.y_m - (2.0 * c.y_m - blue_max.y_m)).abs() < 1e-3);
    assert!((red_max.x_m - (2.0 * c.x_m - blue_min.x_m)).abs() < 1e-3);
    assert!((red_max.y_m - (2.0 * c.y_m - blue_min.y_m)).abs() < 1e-3);

    let blue_y_center = (blue_min.y_m + blue_max.y_m) * 0.5;
    let red_y_center = (red_min.y_m + red_max.y_m) * 0.5;
    let delta = red_y_center - blue_y_center;
    assert!(
        !(0.27..=0.29).contains(&delta),
        "red tower y-center offset {} should NOT fall in the sim pack's +279mm quirk range",
        delta
    );
}

#[test]
fn field_pack_tower_coordinates() {
    // pins the blue tower bounds: Sheet 11 tag-derived Y-center 3.9616 m
    // (flush at the alliance wall, X~0) and the FLAG-3 grounded footprint:
    // depth 1.016 m (40.00 in) x width 1.1938 m (47.00 in), from GE-26500
    // (TOWER) sheet 2 of 2. See the worksheet addendum for the sheet-cited
    // derivation. Same alliance-filtered lookup rationale as
    // field_pack_tower_is_symmetric (red is derived under the same "tower" id).
    use tempo_core::field::Shape;
    let pack = load_field();
    let blue = pack
        .obstacles
        .iter()
        .find(|o| o.id == "tower" && o.alliance == Alliance::Blue)
        .expect("blue tower should exist");
    let (min, max) = match &blue.shape {
        Shape::Rectangle { min, max } => (*min, *max),
        other => panic!("expected tower to be a Rectangle, got {:?}", other),
    };
    assert!((min.x_m - 0.0).abs() < 1e-3, "tower min x = {}", min.x_m);
    assert!((min.y_m - 3.3647).abs() < 1e-3, "tower min y = {}", min.y_m);
    assert!((max.x_m - 1.016).abs() < 1e-3, "tower max x = {}", max.x_m);
    assert!((max.y_m - 4.5585).abs() < 1e-3, "tower max y = {}", max.y_m);
    let y_center = (min.y_m + max.y_m) * 0.5;
    assert!(
        (y_center - 3.9616).abs() < 1e-3,
        "tower y-center = {}, want the Sheet 11 tag-derived 3.9616",
        y_center
    );
    let depth = max.x_m - min.x_m;
    assert!(
        (depth - 1.016).abs() < 1e-3,
        "tower depth = {}, want the FLAG-3 grounded 1.016 (GE-26500)",
        depth
    );
    let width = max.y_m - min.y_m;
    assert!(
        (width - 1.1938).abs() < 1e-3,
        "tower width = {}, want the FLAG-3 grounded 1.1938 (GE-26500)",
        width
    );
}

#[test]
fn field_pack_trench_cap_centers() {
    // Pin all four trench-cap centers from the Sheet 11 AprilTag locations:
    // blue-near 17/28, blue-far 22/23, red-near 6/7, and red-far 1/12.
    // Each cap has a distinct explicitly-authored id (mirror = false),
    // so element_bounds is unambiguous here, unlike hub/tower above. Only
    // centers are pinned: the FLAG-4 footprint (53x12 in) is provisional and
    // flagged as possibly wrong in Y-depth, so pinning the bounds would
    // over-constrain a later footprint correction that the centers survive.
    let pack = load_field();
    for (id, cx, cy) in [
        ("trenchRight", 4.6257, 0.6444),
        ("trenchLeft", 4.6257, 7.4247),
        ("trenchRightRed", 11.9155, 0.6444),
        ("trenchLeftRed", 11.9155, 7.4247),
    ] {
        let (min, max) = pack
            .element_bounds(id)
            .unwrap_or_else(|| panic!("trench cap '{}' should exist", id));
        let x = (min.x_m + max.x_m) * 0.5;
        let y = (min.y_m + max.y_m) * 0.5;
        assert!(
            (x - cx).abs() < 1e-3,
            "{} center x = {}, want {}",
            id,
            x,
            cx
        );
        assert!(
            (y - cy).abs() < 1e-3,
            "{} center y = {}, want {}",
            id,
            y,
            cy
        );
    }
}

#[test]
fn field_pack_has_four_symmetric_trench_caps() {
    // sheet 11 AprilTag pairs exist for all four caps (blue-near, blue-far,
    // red-near, red-far), contrasting the sim block's
    // sim_pack_no_red_far_trench_cap pin (the sim pack omits the red-far
    // cap entirely). All four caps are explicitly authored with distinct ids
    // in the field pack (not symmetry-derived under a shared id):
    // trenchRight, trenchLeft, trenchRightRed, trenchLeftRed.
    let pack = load_field();
    for id in [
        "trenchRight",
        "trenchLeft",
        "trenchRightRed",
        "trenchLeftRed",
    ] {
        assert!(
            pack.obstacles.iter().any(|o| o.id == id),
            "expected trench-cap obstacle '{}' in the field-faithful pack",
            id
        );
    }
    let blue_count = pack
        .obstacles
        .iter()
        .filter(|o| o.id.starts_with("trench") && o.alliance == Alliance::Blue)
        .count();
    let red_count = pack
        .obstacles
        .iter()
        .filter(|o| o.id.starts_with("trench") && o.alliance == Alliance::Red)
        .count();
    assert_eq!(
        blue_count, 2,
        "expected 2 blue-alliance trench caps, got {}",
        blue_count
    );
    assert_eq!(
        red_count, 2,
        "expected 2 red-alliance trench caps (incl. red-far), got {}",
        red_count
    );
}

#[test]
fn field_pack_meta() {
    // pins pack identity (precedent: parses_full_rebuilt_pack /
    // assets_pack_loads_and_is_v2) so a meta edit or accidental
    // schema-version change in the deploy file fails here.
    let pack = load_field();
    assert_eq!(pack.meta.name, "REBUILT 2026 (field)");
    assert_eq!(pack.meta.year, 2026);
    assert_eq!(pack.meta.schema_version, 1);
}

#[test]
fn field_pack_terrain_present() {
    // Robot code opts into crossing terrain by id via .cross("bumpLeft") etc.,
    // so a rename, deletion, or id typo in the deploy file fails here instead
    // of surfacing at robot runtime. The FLAG-5/FLAG-6 footprints are
    // provisional, so this pins ids and alliance counts only (3 authored blue
    // => 6 after rotational derivation), not numeric footprints.
    let pack = load_field();
    for id in ["bumpLeft", "bumpRight", "depot"] {
        assert!(
            pack.terrain
                .iter()
                .any(|t| t.obstacle.id == id && t.obstacle.alliance == Alliance::Blue),
            "expected authored blue terrain '{}'",
            id
        );
        assert!(
            pack.terrain
                .iter()
                .any(|t| t.obstacle.id == id && t.obstacle.alliance == Alliance::Red),
            "expected symmetry-derived red terrain '{}'",
            id
        );
    }
    assert_eq!(
        pack.terrain.len(),
        6,
        "expected 3 authored blue + 3 derived red terrain entries"
    );
}

#[test]
fn field_pack_regions_present() {
    let pack = load_field();
    let zone_ids: Vec<&str> = pack.zones.iter().map(|z| z.id.as_str()).collect();
    assert!(zone_ids.contains(&"neutralZone"));
    assert!(zone_ids.contains(&"allianceZone"));
    // the pack authors a single blue `allianceZone` region with mirror = true
    // (default); the parser derives the red counterpart under the same id, so
    // both alliance zones are present.
    let alliance_zone_count = pack.zones.iter().filter(|z| z.id == "allianceZone").count();
    assert_eq!(
        alliance_zone_count, 2,
        "expected symmetry-derived blue + red allianceZone, got {}",
        alliance_zone_count
    );
}
