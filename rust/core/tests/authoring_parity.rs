use serde_json::{json, Value};
use tempo_core::{authoring, drive_model};

fn fixture(path: &str) -> Value {
    let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../tests/fixtures")
        .join(path);
    serde_json::from_str(
        &std::fs::read_to_string(&path).unwrap_or_else(|e| panic!("{}: {e}", path.display())),
    )
    .unwrap()
}

fn number(value: &Value) -> f64 {
    match value.as_str() {
        Some("inf") => f64::INFINITY,
        Some("-inf") => f64::NEG_INFINITY,
        Some("nan") => f64::NAN,
        _ => value.as_f64().unwrap(),
    }
}

#[test]
fn drive_model_matches_the_shared_fixture_through_the_c_boundary() {
    let fixture = fixture("api/driveModel.json");
    for case in fixture["cases"].as_array().unwrap() {
        let mut input = case.clone();
        input["motor"] = fixture["motor"].clone();
        input["group"] = json!("drive module");
        input["op"] = json!("drive");
        let bytes = input.to_string();
        let output = unsafe {
            let pointer = tempo_core::ffi::tempo_authoring_query_v1(
                std::ptr::null(),
                bytes.as_ptr(),
                bytes.len() as u32,
            );
            assert!(!pointer.is_null(), "{case}");
            let text = std::ffi::CStr::from_ptr(pointer)
                .to_str()
                .unwrap()
                .to_owned();
            tempo_core::ffi::tempo_authoring_free_v1(pointer);
            text
        };
        let model: Value = serde_json::from_str(&output).unwrap();
        for key in [
            "netTorque",
            "lossCurrent",
            "staticLossCurrent",
            "torqueFade",
            "voltageTorqueSlope",
        ] {
            assert!(
                (number(&model[key]) - number(&case[key])).abs() < 1e-12,
                "{case}: {model}"
            );
        }
        assert_eq!(model["warningCode"], case["warningCode"], "{case}");
    }
    unsafe {
        assert!(
            tempo_core::ffi::tempo_authoring_query_v1(std::ptr::null(), std::ptr::null(), 1)
                .is_null()
        );
        tempo_core::ffi::tempo_authoring_free_v1(std::ptr::null_mut());
    }
}

#[test]
fn angular_limits_match_the_shared_caps() {
    let fixture = fixture("api/defaultAngularLimits.json");
    for case in fixture["radius"].as_array().unwrap() {
        let points = |key: &str| {
            case[key]
                .as_array()
                .into_iter()
                .flatten()
                .map(|p| tempo_core::field::Point2d {
                    x_m: number(&p[0]),
                    y_m: number(&p[1]),
                })
                .collect::<Vec<_>>()
        };
        let result = drive_model::drive_radius(
            case["kind"].as_str().unwrap(),
            &points("moduleOffsets"),
            &points("vertices"),
            case["mecanumTurnRadius"].as_f64(),
            number(&case["robotRadius"]),
        );
        assert!((result - number(&case["expected"])).abs() < 1e-12, "{case}");
    }
    for case in fixture["acceleration"].as_array().unwrap() {
        let mut request = case.clone();
        request["op"] = json!("angularAcceleration");
        let result = authoring::query(&request, None).unwrap().as_f64().unwrap();
        let expected = number(&case["expected"]);
        assert!(
            (result - expected).abs() <= expected.abs() * 1e-12,
            "{case}: {result}"
        );
    }
    for case in fixture["limits"].as_array().unwrap() {
        let velocity = drive_model::angular_limit(
            number(&case["stated"][0]),
            number(&case["velocity"]),
            number(&case["radius"]),
        );
        let acceleration = drive_model::effective_angular(
            number(&case["stated"][1]),
            number(&case["derivedAcceleration"]),
        );
        for (i, result) in [velocity, acceleration].into_iter().enumerate() {
            assert!(
                (result - number(&case["expected"][i])).abs() < 1e-11,
                "{case}"
            );
        }
    }
}

/// A stated moment of inertia, as the editor passes one, replaces the plate
/// estimate: `a r / (I / m)`.
#[test]
fn a_stated_gyration_replaces_the_plate_estimate() {
    let result = authoring::query(
        &json!({"op": "angularAcceleration", "kind": "swerve",
            "moduleOffsets": [[0.3, 0.4], [0.3, -0.4], [-0.3, 0.4], [-0.3, -0.4]],
            "vertices": [], "frame": [0.7, 0.7], "robotRadius": 0.5,
            "acceleration": 9.0, "gyrationSq": 0.1}),
        None,
    )
    .unwrap();
    assert!((result.as_f64().unwrap() - 45.0).abs() < 1e-12, "{result}");
}

#[test]
fn freeze_problems_distinguish_state_argument_and_pack_failures() {
    let result = authoring::query(&json!({"op": "route", "legs": []}), None).unwrap();
    assert_eq!(result["problems"].as_array().unwrap().len(), 2);
    assert_eq!(result["problems"][0]["code"], "missing_start");
    assert_eq!(result["problems"][1]["code"], "empty_route");
    let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../tests/fixtures/planning/fields/rebuilt2026Derived.toml");
    let mut pack =
        tempo_core::field::parse_game_pack(&std::fs::read_to_string(path).unwrap()).unwrap();
    assert!(authoring::cross_problem(
        &pack,
        &pack.terrain[0].obstacle.id,
        authoring::Language::Java
    )
    .is_none());
    let unknown = authoring::cross_problem(&pack, "missing", authoring::Language::Java).unwrap();
    assert_eq!(unknown.code, "pack");
    assert!(unknown.message.contains("no terrain"));
    let mut obstacle = pack.terrain[0].obstacle.clone();
    obstacle.id = "test-avoid-zone".into();
    pack.avoid_zones.push(tempo_core::field::AvoidZone {
        obstacle,
        enabled_by_default: true,
    });
    let zone =
        authoring::cross_problem(&pack, "test-avoid-zone", authoring::Language::Java).unwrap();
    assert!(zone.message.contains("avoid zone"));
    let bounds = authoring::bounds_problems(
        &pack,
        &json!([-100.0, 0.0]),
        0.4,
        "target",
        authoring::Language::Java,
    );
    assert_eq!(bounds[0].code, "argument");
}

#[test]
fn exit_headings_match_the_shared_lock_cases() {
    for case in fixture("api/rotationLocks.json")["exitHeadings"]
        .as_array()
        .unwrap()
    {
        let mut chain = 0.0;
        let mut legs = Vec::new();
        for leg in case["legs"].as_array().unwrap() {
            let mut keys = leg["targets"].as_array().cloned().unwrap_or_default();
            if let Some(end) = leg["heading"].as_f64() {
                keys.push(json!([1.0, end]));
            }
            keys.sort_by(|a, b| number(&a[0]).total_cmp(&number(&b[0])));
            let markers: Vec<_> = leg["markers"]
                .as_array()
                .into_iter()
                .flatten()
                .map(|m| json!({"kind":m[0], "at":m[1]}))
                .collect();
            legs.push(json!({
                "rotation": {"startHeadingRad":chain,
                    "faceTravel":leg["facingTravel"].as_bool().unwrap_or(false),"keyframes":keys},
                "rotationLocks": markers, "hasAim": !leg["aim"].is_null()
            }));
            if let Some(key) = keys.last() {
                chain = number(&key[1]);
            }
        }
        let result = authoring::exit_heading(&legs).unwrap();
        assert_eq!(result, case["exit"].as_f64(), "{case}");
    }
}

#[test]
fn connecting_drive_stops_and_drops_the_following_legs_options() {
    for free in [false, true] {
        let result = authoring::connector(&json!({
            "route": {"config": {"preplanAhead": 2}, "avoidZoneMask": "7",
                "segments": [{"timeoutS": 0.1, "crossings": [{"id": "bump"}]}]},
            "start": [1, 2, 0.3], "entry": [3, 4, 0.8], "freeHeading": free,
            "constraints": [4, 3, 2, 1, 1, 6, 7, 8]
        }))
        .unwrap();
        assert_eq!(result["startPose"], json!([1, 2, 0.3]));
        assert_eq!(result["avoidZoneMask"], "7");
        let leg = &result["segments"][0];
        assert_eq!(leg["constraints"], json!([4, 3, 2, 0.0, 0.0, 6, 7, 8]));
        assert_eq!(leg["target"], json!([3, 4]));
        assert_eq!(leg["rotation"]["startHeadingRad"], 0.3);
        // a holonomic drive ends on the entry heading either way
        assert_eq!(leg["rotation"]["keyframes"], json!([[1.0, 0.8, null]]));
        assert!(leg.get("timeoutS").is_none());
        assert!(leg.get("crossings").is_none());
    }
}

#[test]
fn limits_warnings_match_the_shared_fixture() {
    for case in fixture("api/limitsAboveFull.json")["cases"]
        .as_array()
        .unwrap()
    {
        let mut request = case.clone();
        request["op"] = json!("limits");
        assert_eq!(
            authoring::query(&request, None).unwrap(),
            case["expected"],
            "{case}"
        );
    }
}

#[test]
fn a_key_at_the_exit_releases_a_lock_and_a_lock_at_the_exit_holds_no_heading() {
    for markers in [
        json!([{"at": 0.5, "kind": "lock"}, {"at": 1.0, "kind": "key"}]),
        json!([{"at": 1.0, "kind": "lock"}]),
    ] {
        let leg = json!({"rotation": {"startHeadingRad": 0.0, "faceTravel": false,
            "keyframes": [[0.3, 0.7]]}, "hasAim": true, "rotationLocks": markers});
        assert_eq!(authoring::exit_heading(&[leg]).unwrap(), Some(0.7));
    }
}

#[test]
fn drive_defaults_keep_physical_caps_before_scaling_full() {
    let caps = [8.0, 10.0, 12.0, 0.3, 0.4, 9.0, 0.0, 0.0];
    assert_eq!(
        drive_model::speed_limits(
            2,
            caps,
            Some([6.0, 200.0, 8.0, 50.0]),
            [0.0; 3],
            Some([4.0, f64::INFINITY])
        )
        .unwrap(),
        [3.0, 2.0, 4.0, 0.3, 0.4, 9.0, 2.0, 0.0]
    );
    // a stated limit above an estimate rises to its ceiling and no further
    assert_eq!(
        drive_model::speed_limits(
            2,
            caps,
            Some([6.0, 200.0, 8.0, 50.0]),
            [7.0, 4.5, 8.0],
            Some([4.0, f64::INFINITY])
        )
        .unwrap(),
        [3.5, 2.25, 4.0, 0.3, 0.4, 9.0, 2.0, 0.0]
    );
    assert_eq!(
        drive_model::speed_limits(1, caps, None, [f64::INFINITY; 3], None).unwrap(),
        [6.4, 5.0, 12.0 * 0.71, 0.3, 0.4, 9.0, 0.0, 0.0]
    );
    assert!((drive_model::feedforward_latency(12.0, 0.05, 5.0, 60.0) - 0.02).abs() < 1e-15);
    assert_eq!(
        drive_model::feedforward_latency(120.0, 0.05, 5.0, 6.0),
        0.05
    );
    assert_eq!(drive_model::feedforward_latency(12.0, 0.05, 5.0, 0.0), 0.0);
}

#[test]
fn shared_refusals_keep_each_code_and_order() {
    let fixture = fixture("api/authoringRefusals.json");
    let toml = fixture["pack"]
        .as_array()
        .unwrap()
        .iter()
        .map(|line| line.as_str().unwrap())
        .collect::<Vec<_>>()
        .join("\n");
    let pack = tempo_core::field::parse_game_pack(&toml).unwrap();
    let mut seen = std::collections::BTreeSet::new();
    for case in fixture["cases"].as_array().unwrap() {
        for language in ["java", "python", "cpp"] {
            let mut request = case["request"].clone();
            request["language"] = json!(language);
            let result = authoring::query(&request, Some(&pack)).unwrap();
            let codes = result["problems"]
                .as_array()
                .unwrap()
                .iter()
                .map(|problem| {
                    let code = problem["code"].as_str().unwrap().to_owned();
                    assert!(fixture["types"].get(&code).is_some(), "{case}");
                    seen.insert(code.clone());
                    json!(code)
                })
                .collect::<Vec<_>>();
            assert_eq!(json!(codes), case["codes"], "{language}: {case}");
        }
    }
    assert_eq!(
        seen,
        fixture["types"]
            .as_object()
            .unwrap()
            .keys()
            .cloned()
            .collect()
    );
}
