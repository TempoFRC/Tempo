// A symmetric pack holds a blue and a derived red copy of an avoid region
// under one id, at two avoid-mask bits. A route's ignore(zone) / allow(zone)
// resolves the id through tempo_pack_avoid_zone_mask, which must name both
// bits so the zone switches on either alliance half.
use tempo_core::ffi::{
    tempo_pack_avoid_zone_index, tempo_pack_avoid_zone_mask, tempo_pack_default_avoid_mask,
};
use tempo_core::field::{parse_game_pack, Alliance, GamePack, Point2d};
use tempo_core::pathfinding::find_path;

fn pack(symmetry: &str, enabled: bool) -> GamePack {
    parse_game_pack(&format!(
        r#"[meta]
name = "Avoid ignore test"
year = 2026
version = 1
[field]
lengthM = 16.0
widthM = 8.0
origin = "alwaysBlue"
symmetry = "{symmetry}"

[[regions]]
id = "wall"
shape = "rectangle"
minM = [4.0, 0.0]
maxM = [5.0, 8.0]
effect = "avoid"
enabled = {enabled}

[[regions]]
id = "corner"
shape = "rectangle"
minM = [0.0, 0.0]
maxM = [0.5, 0.5]
effect = "avoid"
mirror = false
"#
    ))
    .unwrap()
}

// The mask every binding's ignore/allow closure reads.
fn zone_mask(pack: &GamePack, id: &str) -> u64 {
    unsafe {
        tempo_pack_avoid_zone_mask(
            pack as *const GamePack as *const _,
            id.as_ptr(),
            id.len() as u32,
        )
    }
}

fn zone_index(pack: &GamePack, id: &str) -> i32 {
    unsafe {
        tempo_pack_avoid_zone_index(
            pack as *const GamePack as *const _,
            id.as_ptr(),
            id.len() as u32,
        )
    }
}

fn default_mask(pack: &GamePack) -> u64 {
    unsafe { tempo_pack_default_avoid_mask(pack as *const GamePack as *const _) }
}

// A 5 m straight drive through the wall, as authored on blue and as the
// runtime mirrors it for red. `None` means the wall blocks it: the wall spans
// the field's full width, so no detour exists.
fn plan(pack: &GamePack, alliance: Alliance, mask: u64) -> Option<f64> {
    let (mut start, mut end) = (Point2d::new(2.0, 4.0), Point2d::new(7.0, 4.0));
    if alliance == Alliance::Red {
        start = pack.mirror_point(start);
        end = pack.mirror_point(end);
    }
    find_path(pack, start, end, alliance, 0.4, mask, 0, &[], &[]).map(|p| p.total_distance_m)
}

#[test]
fn zone_mask_names_every_copy_of_the_id() {
    for symmetry in ["rotational", "mirror"] {
        let pack = pack(symmetry, true);
        let ids: Vec<&str> = pack
            .avoid_zones
            .iter()
            .map(|z| z.obstacle.id.as_str())
            .collect();
        assert_eq!(ids, ["wall", "corner", "wall"], "{symmetry}");
        assert_eq!(zone_index(&pack, "wall"), 0, "{symmetry}");
        assert_eq!(zone_mask(&pack, "wall"), 0b101, "{symmetry}");
        assert_eq!(zone_mask(&pack, "corner"), 0b010, "{symmetry}");
        assert_eq!(zone_mask(&pack, "missing"), 0, "{symmetry}");
        assert_eq!(default_mask(&pack), 0b111, "{symmetry}");
    }
}

#[test]
fn zone_mask_is_the_index_bit_without_a_derived_copy() {
    let pack = pack("none", true);
    assert_eq!(pack.avoid_zones.len(), 2);
    for id in ["wall", "corner"] {
        assert_eq!(zone_mask(&pack, id), 1u64 << zone_index(&pack, id), "{id}");
    }
}

#[test]
fn zone_mask_rejects_null_and_invalid_utf8() {
    let pack = pack("rotational", true);
    let handle = &pack as *const GamePack as *const _;
    let id = "wall";
    let invalid = [0xffu8, 0xfe];
    unsafe {
        assert_eq!(
            tempo_pack_avoid_zone_mask(std::ptr::null(), id.as_ptr(), id.len() as u32),
            0
        );
        assert_eq!(tempo_pack_avoid_zone_mask(handle, std::ptr::null(), 4), 0);
        assert_eq!(
            tempo_pack_avoid_zone_mask(handle, invalid.as_ptr(), invalid.len() as u32),
            0
        );
    }
}

#[test]
fn ignore_frees_the_zone_on_both_alliances() {
    for symmetry in ["rotational", "mirror"] {
        let pack = pack(symmetry, true);
        for alliance in [Alliance::Blue, Alliance::Red] {
            assert_eq!(
                plan(&pack, alliance, default_mask(&pack)),
                None,
                "{symmetry} {alliance:?}: the wall should block the default route"
            );
        }
        let ignored = default_mask(&pack) & !zone_mask(&pack, "wall");
        assert_eq!(ignored, 0b010, "{symmetry}: the other zone keeps its bit");
        for alliance in [Alliance::Blue, Alliance::Red] {
            let distance = plan(&pack, alliance, ignored);
            assert!(
                matches!(distance, Some(d) if (d - 5.0).abs() < 1e-6),
                "{symmetry} {alliance:?}: {distance:?}"
            );
        }
    }
}

#[test]
fn allow_restores_the_zone_on_both_alliances() {
    for symmetry in ["rotational", "mirror"] {
        let pack = pack(symmetry, false);
        assert_eq!(default_mask(&pack), 0b010, "{symmetry}");
        for alliance in [Alliance::Blue, Alliance::Red] {
            let distance = plan(&pack, alliance, default_mask(&pack));
            assert!(
                matches!(distance, Some(d) if (d - 5.0).abs() < 1e-6),
                "{symmetry} {alliance:?}: a zone disabled in the pack should not block"
            );
        }
        let allowed = default_mask(&pack) | zone_mask(&pack, "wall");
        for alliance in [Alliance::Blue, Alliance::Red] {
            assert_eq!(
                plan(&pack, alliance, allowed),
                None,
                "{symmetry} {alliance:?}: allow should block the route"
            );
        }
    }
}
