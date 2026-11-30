// Game pack edge-case coverage: black-box, pack-level tests.
//
// Scope: boundary coordinates (edge-touching vs. just-outside), an empty
// obstacle section, and integration-level confirmations of
// degenerate-polygon / duplicate-id / out-of-field rejection.
//
// these are pack-level tests reached only through the public parse_game_pack
// API (unlike the #[cfg(test)] unit tests inside field.rs, which can see
// private helpers and Raw* structs). The parser-internals unit tests in
// field.rs and the shipped-pack tests in rebuilt_pack.rs cover the rest.
//
// the terrain>64 cap and the v1 silent-drop are pinned as field.rs unit tests
// alongside their implementation; nothing in this file depends on them.

use tempo_core::field::{parse_game_pack, FieldError};

/// a valid v2 base pack: 16.0 x 8.0 alwaysBlue field, symmetry = "none" so no
/// mirrored elements are derived and element counts stay simple. Each test
/// appends the obstacle/section under test to this base string.
fn base_toml() -> String {
    r#"
[meta]
name = "Edge Case Test"
year = 2026
version = 1

[field]
lengthM = 16.0
widthM = 8.0
origin = "alwaysBlue"
symmetry = "none"
"#
    .to_string()
}

// boundary coordinates + empty section

#[test]
fn boundary_obstacle_touching_field_edge_is_accepted() {
    // touches the origin corner exactly: minM = [0.0, 0.0].
    let mut toml = base_toml();
    toml.push_str(
        r#"
[[obstacles]]
id = "originCorner"
shape = "rectangle"
minM = [0.0, 0.0]
maxM = [1.0, 1.0]
"#,
    );
    let pack = parse_game_pack(&toml).expect("AABB touching field edge must be accepted");
    assert!(pack.obstacles.iter().any(|o| o.id == "originCorner"));
}

#[test]
fn boundary_obstacle_touching_far_field_edge_is_accepted() {
    // touches the far corner exactly: maxM = [16.0, 8.0] == field bounds.
    let mut toml = base_toml();
    toml.push_str(
        r#"
[[obstacles]]
id = "farCorner"
shape = "rectangle"
minM = [15.0, 7.0]
maxM = [16.0, 8.0]
"#,
    );
    let pack = parse_game_pack(&toml).expect("AABB touching far field edge must be accepted");
    assert!(pack.obstacles.iter().any(|o| o.id == "farCorner"));
}

#[test]
fn boundary_obstacle_just_outside_field_edge_is_rejected() {
    // x just past lengthM = 16.0.
    let mut toml = base_toml();
    toml.push_str(
        r#"
[[obstacles]]
id = "justOutside"
shape = "rectangle"
minM = [15.0, 7.0]
maxM = [16.001, 8.0]
"#,
    );
    let err = parse_game_pack(&toml).unwrap_err();
    assert!(
        matches!(err, FieldError::ShapeOutOfBounds { .. }),
        "expected ShapeOutOfBounds, got {err:?}"
    );
}

#[test]
fn empty_obstacle_section_loads_as_ok_empty() {
    // no [[obstacles]] tables at all: an empty section is legal and loads as
    // Ok with an empty list. A misplaced or misspelled section is rejected
    // instead of being dropped.
    let toml = base_toml();
    let pack = parse_game_pack(&toml).expect("pack with no obstacles must still parse");
    assert!(pack.obstacles.is_empty());
}

// degenerate polygon, duplicate id, out-of-field

#[test]
fn edgecase_degenerate_polygon_rejected() {
    // complements field.rs's parse_shape_rejects_self_intersecting_polygon
    // (private-helper unit test) at the public-API level: here the polygon
    // is degenerate because it has fewer than 3 vertices.
    let mut toml = base_toml();
    toml.push_str(
        r#"
[[obstacles]]
id = "degenerate"
shape = "polygon"
verticesM = [[0.0, 0.0], [1.0, 1.0]]
"#,
    );
    let err = parse_game_pack(&toml).unwrap_err();
    assert!(
        matches!(err, FieldError::InvalidShape { .. }),
        "expected InvalidShape, got {err:?}"
    );
}

#[test]
fn edgecase_duplicate_obstacle_id_rejected() {
    // complements field.rs's DuplicateId unit test at the public-API level.
    let mut toml = base_toml();
    toml.push_str(
        r#"
[[obstacles]]
id = "dup"
shape = "rectangle"
minM = [1.0, 1.0]
maxM = [2.0, 2.0]

[[obstacles]]
id = "dup"
shape = "rectangle"
minM = [3.0, 3.0]
maxM = [4.0, 4.0]
"#,
    );
    let err = parse_game_pack(&toml).unwrap_err();
    match err {
        FieldError::DuplicateId { namespace, id } => {
            assert_eq!(namespace, "obstacle");
            assert_eq!(id, "dup");
        }
        other => panic!("expected DuplicateId {{ namespace: \"obstacle\", .. }}, got {other:?}"),
    }
}

#[test]
fn edgecase_out_of_field_obstacle_rejected() {
    // complements field.rs's obstacle_out_of_bounds_rejected unit test at
    // the public-API level: here the AABB lies wholly outside the field
    // (not just straddling an edge).
    let mut toml = base_toml();
    toml.push_str(
        r#"
[[obstacles]]
id = "wayOutside"
shape = "rectangle"
minM = [20.0, 20.0]
maxM = [21.0, 21.0]
"#,
    );
    let err = parse_game_pack(&toml).unwrap_err();
    assert!(
        matches!(err, FieldError::ShapeOutOfBounds { .. }),
        "expected ShapeOutOfBounds, got {err:?}"
    );
}
