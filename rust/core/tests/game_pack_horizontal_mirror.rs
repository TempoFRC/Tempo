use tempo_core::field::{parse_game_pack, Alliance, FieldError, GamePack, Point2d, Shape};

fn document(symmetry: &str, elements: &str) -> String {
    format!(
        r#"[meta]
name = "Mirror test"
year = 2026
version = 1
[field]
lengthM = 16.0
widthM = 8.0
origin = "alwaysBlue"
symmetry = "{symmetry}"
{elements}"#
    )
}

fn rectangle(bucket: &str, id: &str, options: &str) -> String {
    format!(
        r#"[[{bucket}]]
id = "{id}"
shape = "rectangle"
minM = [4.0, 5.0]
maxM = [5.0, 7.0]
{options}
"#
    )
}

fn bounds(min: [f64; 2], max: [f64; 2]) -> Shape {
    Shape::Rectangle {
        min: Point2d::new(min[0], min[1]),
        max: Point2d::new(max[0], max[1]),
    }
}

fn shapes(pack: &GamePack) -> Vec<(&str, Alliance, &Shape)> {
    pack.obstacles
        .iter()
        .chain(pack.terrain.iter().map(|t| &t.obstacle))
        .chain(pack.avoid_zones.iter().map(|a| &a.obstacle))
        .map(|o| (o.id.as_str(), o.alliance, &o.shape))
        .chain(
            pack.zones
                .iter()
                .map(|z| (z.id.as_str(), z.alliance, &z.shape)),
        )
        .collect()
}

#[test]
fn horizontal_copy_then_alliance_symmetry_expands_all_buckets() {
    for bucket in ["obstacles", "terrain", "regions"] {
        let text = rectangle(bucket, "bumpLeft", "mirrorH = \"bumpRight\"");
        let pack = parse_game_pack(&document("rotational", &text)).unwrap();
        assert_eq!(
            shapes(&pack),
            vec![
                ("bumpLeft", Alliance::Blue, &bounds([4.0, 5.0], [5.0, 7.0])),
                ("bumpRight", Alliance::Blue, &bounds([4.0, 1.0], [5.0, 3.0])),
                ("bumpLeft", Alliance::Red, &bounds([11.0, 1.0], [12.0, 3.0])),
                (
                    "bumpRight",
                    Alliance::Red,
                    &bounds([11.0, 5.0], [12.0, 7.0])
                ),
            ],
            "{bucket}"
        );
    }
}

#[test]
fn horizontal_copy_is_independent_of_alliance_mirroring() {
    for alliance in ["blue", "red", "neutral"] {
        for symmetry in ["none", "mirror", "rotational"] {
            let text = rectangle(
                "obstacles",
                "left",
                &format!("mirrorH = \"right\"\nalliance = \"{alliance}\"\nmirror = false"),
            );
            let pack = parse_game_pack(&document(symmetry, &text)).unwrap();
            assert_eq!(pack.obstacles.len(), 2);
            assert_eq!(pack.obstacles[0].alliance, pack.obstacles[1].alliance);
            assert_eq!(pack.obstacles[1].shape, bounds([4.0, 1.0], [5.0, 3.0]));
        }
    }
}

#[test]
fn horizontal_copy_keeps_avoid_settings_and_notes() {
    let text = rectangle(
        "regions",
        "left",
        "mirrorH = \"right\"\neffect = \"avoid\"\nenabled = false\nnote = \"Protected area\"",
    );
    let pack = parse_game_pack(&document("rotational", &text)).unwrap();
    assert_eq!(pack.avoid_zones.len(), 4);
    for region in &pack.avoid_zones {
        assert!(!region.enabled_by_default);
        assert_eq!(region.obstacle.note.as_deref(), Some("Protected area"));
    }
}

#[test]
fn horizontal_copy_ids_are_available_to_terrain_queries_and_planning() {
    let text = rectangle("terrain", "left", "mirrorH = \"right\"");
    let pack = parse_game_pack(&document("rotational", &text)).unwrap();
    assert_eq!(pack.terrain_indices_by_id("left"), vec![0, 2]);
    assert_eq!(pack.terrain_indices_by_id("right"), vec![1, 3]);
    assert_eq!(
        pack.terrain[1].obstacle.shape,
        bounds([4.0, 1.0], [5.0, 3.0])
    );
    assert_eq!(pack.obstacles_for_planning(Alliance::Blue, 0).count(), 4);
}

#[test]
fn horizontal_copy_preserves_polygon_winding_and_reflects_rotation() {
    for geometry in [
        "shape = \"polygon\"\nverticesM = [[2.0, 1.0], [3.0, 1.0], [2.5, 2.0]]",
        "shape = \"rectangle\"\nminM = [3.0, 1.0]\nmaxM = [5.0, 2.0]\nrotationDeg = 20",
        "shape = \"cRectangle\"\ncenterM = [3.0, 1.0]\nlengthM = 1.0\nwidthM = 0.5\nrotationDeg = -15",
        "shape = \"polygon\"\nsides = 5\ncenterM = [3.0, 1.0]\ndiameterM = 0.5\nrotationDeg = 30",
    ] {
        let source = format!("[[obstacles]]\nid = \"left\"\n{geometry}\nmirrorH = \"right\"\n");
        let pack = parse_game_pack(&document("none", &source)).unwrap();
        let Shape::Polygon { vertices: original } = &pack.obstacles[0].shape else { panic!("polygon expected") };
        let Shape::Polygon { vertices: reflected } = &pack.obstacles[1].shape else { panic!("polygon expected") };
        assert_eq!(original.len(), reflected.len());
        for (a, b) in original.iter().zip(reflected.iter().rev()) {
            assert_eq!(a.x_m, b.x_m);
            assert_eq!(8.0 - a.y_m, b.y_m);
        }
    }
}

#[test]
fn horizontal_copy_circle_uses_the_configured_origin_and_center() {
    let elements = "[[obstacles]]\nid = \"left\"\nshape = \"circle\"\ncenterM = [2.0, 1.0]\nradiusM = 0.5\nmirrorH = \"right\"\n";
    for (origin, extra, expected_y) in [
        ("alwaysBlue", "", 7.0),
        ("alwaysBlue", "fieldCenterM = [8.0, 3.5]\n", 6.0),
        ("fieldCenter", "", -1.0),
        ("fieldCenter", "fieldCenterM = [8.0, 3.5]\n", -1.0),
    ] {
        let text = document("none", &format!("{extra}{elements}"))
            .replace("origin = \"alwaysBlue\"", &format!("origin = \"{origin}\""));
        let pack = parse_game_pack(&text).unwrap();
        assert_eq!(
            pack.obstacles[1].shape,
            Shape::Circle {
                center: Point2d::new(2.0, expected_y),
                radius_m: 0.5,
            }
        );
    }
}

#[test]
fn horizontal_copy_outside_field_is_rejected_even_without_alliance_symmetry() {
    for bucket in ["obstacles", "terrain", "regions"] {
        let elements = rectangle(bucket, "left", "mirrorH = \"right\"");
        let text = document("none", &format!("fieldCenterM = [8.0, 1.0]\n{elements}"));
        assert!(
            matches!(parse_game_pack(&text), Err(FieldError::ShapeOutOfBounds { id, .. }) if id == "right")
        );
    }
}

#[test]
fn horizontal_copies_allow_other_namespaces_and_explicit_red_overrides() {
    let mut text = String::new();
    for bucket in ["obstacles", "terrain", "regions"] {
        text.push_str(&rectangle(
            bucket,
            "left",
            "mirrorH = \"right\"\nnote = \"Source\"",
        ));
        text.push_str(&rectangle(
            bucket,
            "right",
            "alliance = \"red\"\nnote = \"Explicit\"",
        ));
    }
    let pack = parse_game_pack(&document("rotational", &text)).unwrap();
    assert_eq!(shapes(&pack).len(), 12);
    for (id, alliance, shape) in shapes(&pack) {
        if id == "right" && alliance == Alliance::Red {
            assert_eq!(*shape, bounds([4.0, 5.0], [5.0, 7.0]));
        }
    }
    assert_eq!(pack.obstacles[1].note.as_deref(), Some("Source"));
    assert_eq!(pack.obstacles[2].note.as_deref(), Some("Explicit"));
}

#[test]
fn horizontal_copy_rejects_invalid_or_colliding_names() {
    for bucket in ["obstacles", "terrain", "regions"] {
        for target in ["\"\"", "\"  \"", "\"left\"", "true", "42", "[\"right\"]"] {
            let text = rectangle(bucket, "left", &format!("mirrorH = {target}"));
            assert!(
                parse_game_pack(&document("none", &text)).is_err(),
                "{bucket} {target}"
            );
        }
        let source = rectangle(bucket, "left", "mirrorH = \"right\"");
        for other in [
            rectangle(bucket, "right", ""),
            rectangle(bucket, "another", "mirrorH = \"right\""),
            rectangle(bucket, "right", "mirrorH = \"left\""),
        ] {
            for text in [format!("{source}{other}"), format!("{other}{source}")] {
                assert!(matches!(
                    parse_game_pack(&document("none", &text)),
                    Err(FieldError::DuplicateId { .. })
                ));
            }
        }
    }
}

#[test]
fn horizontal_copy_counts_toward_both_bitmask_limits() {
    for bucket in ["terrain", "regions"] {
        for count in [16, 17] {
            let elements: String = (0..count)
                .map(|n| {
                    rectangle(
                        bucket,
                        &format!("left{n}"),
                        &format!(
                            "mirrorH = \"right{n}\"{}",
                            if bucket == "regions" {
                                "\neffect = \"avoid\""
                            } else {
                                ""
                            }
                        ),
                    )
                })
                .collect();
            let result = parse_game_pack(&document("rotational", &elements));
            if count == 16 {
                assert_eq!(shapes(&result.unwrap()).len(), 64);
            } else {
                assert!(matches!(result, Err(FieldError::InvalidField(_))));
            }
        }
    }
}

#[test]
fn horizontal_copy_resolves_through_the_robot_c_abi() {
    use tempo_core::ffi::{
        tempo_free_pack, tempo_load_pack, tempo_pack_element_bounds, tempo_pack_terrain_count,
        tempo_pack_terrain_index_by_id,
    };

    struct PackHandle(*mut std::ffi::c_void);
    impl Drop for PackHandle {
        fn drop(&mut self) {
            // the handle owns the reference returned by tempo_load_pack.
            unsafe { tempo_free_pack(self.0) };
        }
    }

    let source = document(
        "rotational",
        &rectangle("terrain", "left", "mirrorH = \"right\""),
    );
    // the source and output buffers remain live for each length-checked call.
    unsafe {
        let handle = PackHandle(tempo_load_pack(source.as_ptr(), source.len() as u32));
        assert!(!handle.0.is_null());
        assert_eq!(tempo_pack_terrain_count(handle.0), 4);
        assert_eq!(
            tempo_pack_terrain_index_by_id(handle.0, b"right".as_ptr(), 5),
            1
        );
        let mut out = [f64::NAN; 4];
        assert_eq!(
            tempo_pack_element_bounds(handle.0, b"right".as_ptr(), 5, out.as_mut_ptr()),
            1
        );
        assert_eq!(out, [4.0, 1.0, 5.0, 3.0]);
    }
}
