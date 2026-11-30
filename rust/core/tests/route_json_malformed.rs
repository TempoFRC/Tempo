//! a malformed route must be an error, never a panic.
//!
//! `route_from_json` is the single path a lowered Composer route takes into
//! the core, and it is `pub`. The `tempo_auto_new` ABI wraps it in
//! `catch_unwind`, so a panic there fails only the route load, but that wrapper
//! covers one caller: the trace-replay tests, the authority CLIs and any
//! embedder call `route_from_json` directly and take the panic.
//!
//! every array-of-arrays field length-checks before indexing, so a route
//! carrying `[[]]` is named in an error rather than aborting with
//! index-out-of-bounds. These pin that for the two nested-array fields
//! alongside the scalar ones (startPose, gains, target/constraints, extension).

use serde_json::{json, Value};
use tempo_core::auto_runtime::route_from_json;

/// the smallest route the parser accepts: one leg, no triggers, no hooks.
fn minimal_route() -> Value {
    json!({
        "startPose": [1.0, 1.0, 0.0],
        "originAlliance": "BLUE",
        "config": {
            "robotRadiusM": 0.4,
            "gains": [1.0, 0.0, 0.0, 1.0, 0.0, 0.0],
            "replan": {
                "enabled": false,
                "trackingErrorThresholdM": 0.5,
                "minIntervalS": 0.5,
                "blendDurationS": 0.25
            },
            "translationTolM": 0.05,
            "rotationTolRad": 0.05,
            "preplanAhead": 1
        },
        "segments": [{
            "target": [3.0, 1.0],
            "constraints": [3.0, 2.0, 2.0, 0.0, 0.0, 0.0],
            "rotation": {
                "startHeadingRad": 0.0,
                "faceTravel": false,
                "keyframes": []
            },
            "followScalar": 0.0,
            "followBase": "TRAJECTORY",
            "curveStyle": "SMOOTH",
            "hasUntil": false,
            "runBefore": [],
            "runDuring": [],
            "runAfter": [],
            "triggers": []
        }]
    })
}

fn parse(route: &Value) -> Result<(), String> {
    route_from_json(&serde_json::to_string(route).expect("re-serializes")).map(|_| ())
}

#[test]
fn the_minimal_route_this_file_mutates_is_itself_valid() {
    // without this the assertions below would pass on a route that never
    // parsed.
    parse(&minimal_route()).expect("the baseline route parses");
}

#[test]
fn an_empty_footprint_vertex_is_an_error_not_a_panic() {
    let mut route = minimal_route();
    route["config"]["footprint"] = json!([[]]);
    let err = parse(&route).expect_err("an empty vertex is refused");
    assert!(err.contains("config.footprint"), "{err}");
}

#[test]
fn a_one_element_footprint_vertex_is_an_error_not_a_panic() {
    // the second index is length-checked the same way as the first.
    let mut route = minimal_route();
    route["config"]["footprint"] = json!([[1.0]]);
    let err = parse(&route).expect_err("a one-element vertex is refused");
    assert!(err.contains("config.footprint"), "{err}");
}

#[test]
fn a_well_formed_footprint_still_loads() {
    let mut route = minimal_route();
    route["config"]["footprint"] = json!([[0.3, 0.3], [-0.3, 0.3], [-0.3, -0.3], [0.3, -0.3]]);
    parse(&route).expect("a square footprint parses");
}

#[test]
fn an_empty_rotation_keyframe_is_an_error_not_a_panic() {
    let mut route = minimal_route();
    route["segments"][0]["rotation"]["keyframes"] = json!([[]]);
    let err = parse(&route).expect_err("an empty keyframe is refused");
    assert!(err.contains("keyframes"), "{err}");
}

#[test]
fn a_two_element_rotation_keyframe_keeps_its_turn_rate_optional() {
    // the turn-rate slot is optional on the way out, so a keyframe that omits
    // it parses the same as the null the serializers emit when uncapped.
    let mut route = minimal_route();
    route["segments"][0]["rotation"]["keyframes"] = json!([[0.5, 1.57]]);
    parse(&route).expect("an uncapped keyframe parses");
}

#[test]
fn an_over_long_rotation_keyframe_is_refused() {
    let mut route = minimal_route();
    route["segments"][0]["rotation"]["keyframes"] = json!([[0.5, 1.57, 2.0, 99.0]]);
    let err = parse(&route).expect_err("a four-element keyframe is refused");
    assert!(err.contains("keyframes"), "{err}");
}

#[test]
fn the_three_element_keyframe_the_serializers_emit_still_loads() {
    let mut route = minimal_route();
    route["segments"][0]["rotation"]["keyframes"] = json!([[0.5, 1.57, 2.0], [1.0, 2.25, null]]);
    parse(&route).expect("the serializers' own shape parses");
}

fn trigger(mode: &str) -> Value {
    json!({"label": "t", "value": 0.5, "mode": mode})
}

type Mutation = Box<dyn Fn(&mut Value)>;

/// every parser arm that rejects a route names the field it rejected.
#[test]
fn each_rejected_field_is_named_in_the_error() {
    let cases: Vec<(&str, Mutation, &str)> = vec![
        (
            "short startPose",
            Box::new(|r| r["startPose"] = json!([1.0, 1.0])),
            "startPose",
        ),
        (
            "startPose text",
            Box::new(|r| r["startPose"] = json!("origin")),
            "startPose",
        ),
        (
            "five gains",
            Box::new(|r| r["config"]["gains"] = json!([1.0, 0.0, 0.0, 1.0, 0.0])),
            "config.gains",
        ),
        (
            "avoidZoneMask text",
            Box::new(|r| r["avoidZoneMask"] = json!("all")),
            "avoidZoneMask",
        ),
        (
            "no segments",
            Box::new(|r| r["segments"] = json!([])),
            "segments",
        ),
        (
            "segments object",
            Box::new(|r| r["segments"] = json!({})),
            "segments",
        ),
        (
            "advanced config",
            Box::new(|r| r["config"]["advanced"] = json!({"mode": "mpc"})),
            "config.advanced",
        ),
        (
            "replan.enabled missing",
            Box::new(|r| {
                r["config"]["replan"]
                    .as_object_mut()
                    .unwrap()
                    .remove("enabled");
            }),
            "replan.enabled",
        ),
        (
            "preplanAhead missing",
            Box::new(|r| {
                r["config"].as_object_mut().unwrap().remove("preplanAhead");
            }),
            "config.preplanAhead",
        ),
        (
            "segment gains short",
            Box::new(|r| r["segments"][0]["gains"] = json!([1.0, 0.0, 0.0])),
            "gains needs 6",
        ),
        (
            "extension short",
            Box::new(|r| r["segments"][0]["extension"] = json!([0.1, 0.1])),
            "extension needs 4",
        ),
        (
            "65 triggers",
            Box::new(|r| {
                r["segments"][0]["triggers"] = Value::Array(vec![trigger("SEGMENT_SECONDS"); 65])
            }),
            "at most 64 triggers",
        ),
        (
            "unknown junction",
            Box::new(|r| r["segments"][0]["junction"] = json!({"type": "teleport"})),
            "unknown junction",
        ),
        (
            "unknown trigger mode",
            Box::new(|r| r["segments"][0]["triggers"] = json!([trigger("SOMETIME")])),
            "unknown mode",
        ),
        (
            "unknown trigger condition",
            Box::new(|r| {
                let mut t = trigger("CONDITION");
                t["conditionKind"] = json!("NEAR");
                r["segments"][0]["triggers"] = json!([t]);
            }),
            "unknown condition",
        ),
        (
            "zone trigger without a name",
            Box::new(|r| {
                let mut t = trigger("CONDITION");
                t["conditionKind"] = json!("ENTERED");
                r["segments"][0]["triggers"] = json!([t]);
            }),
            "missing conditionName",
        ),
        (
            "trigger value text",
            Box::new(|r| {
                let mut t = trigger("SEGMENT_SECONDS");
                t["value"] = json!("soon");
                r["segments"][0]["triggers"] = json!([t]);
            }),
            "triggers.value",
        ),
        (
            "unknown aim kind",
            Box::new(|r| r["segments"][0]["aims"] = json!([{"kind": "STARE"}])),
            "unknown aim kind",
        ),
        (
            "unknown aim condition",
            Box::new(|r| {
                r["segments"][0]["aims"] = json!([{"kind": "HEADING", "conditionKind": "NEAR"}])
            }),
            "unknown aim condition",
        ),
        (
            "aim zone without a name",
            Box::new(|r| {
                r["segments"][0]["aims"] = json!([{"kind": "HEADING", "conditionKind": "INSIDE"}])
            }),
            "aims.conditionName",
        ),
        (
            "unknown keepIn type",
            Box::new(|r| r["segments"][0]["keepIn"] = json!([{"type": "hexagon"}])),
            "unknown keepIn type",
        ),
        (
            "crossing without an id",
            Box::new(|r| r["segments"][0]["crossings"] = json!([{"allowanceM": 0.0}])),
            "crossings.id",
        ),
        (
            "crossing allowance text",
            Box::new(|r| {
                r["segments"][0]["crossings"] = json!([{"id": "bump", "allowanceM": "wide"}])
            }),
            "crossings.allowanceM",
        ),
        (
            "unsupported follower",
            Box::new(|r| r["segments"][0]["followBase"] = json!("PURE_PURSUIT")),
            "followBase",
        ),
        (
            "followBase missing",
            Box::new(|r| {
                r["segments"][0]
                    .as_object_mut()
                    .unwrap()
                    .remove("followBase");
            }),
            "followBase",
        ),
        (
            "one-element target",
            Box::new(|r| r["segments"][0]["target"] = json!([3.0])),
            "malformed target/constraints",
        ),
        (
            "five constraints",
            Box::new(|r| r["segments"][0]["constraints"] = json!([3.0, 2.0, 2.0, 0.0, 0.0])),
            "malformed target/constraints",
        ),
        (
            "faceTravel missing",
            Box::new(|r| {
                r["segments"][0]["rotation"]
                    .as_object_mut()
                    .unwrap()
                    .remove("faceTravel");
            }),
            "faceTravel",
        ),
        (
            "runBefore not strings",
            Box::new(|r| r["segments"][0]["runBefore"] = json!([1, 2])),
            "runBefore",
        ),
        (
            "segment advanced",
            Box::new(|r| r["segments"][0]["advanced"] = json!(true)),
            "advanced",
        ),
        (
            "custom rect text",
            Box::new(|r| {
                r["customAvoidRects"] =
                    json!([{"minX": "a", "minY": 0.0, "maxX": 1.0, "maxY": 1.0}])
            }),
            "customAvoidRects",
        ),
    ];
    for (what, mutate, expected) in cases {
        let mut route = minimal_route();
        mutate(&mut route);
        let err = parse(&route).expect_err(what);
        assert!(err.contains(expected), "{what}: {err}");
    }
}
