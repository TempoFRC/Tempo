//! The core's join test ([`tempo_core::route_join`]) decides every case in
//! `tests/fixtures/sequencing/routeJoins.json` as the Java, Python and C++
//! bindings do.

#![allow(clippy::disallowed_methods)]

use serde_json::Value;
use tempo_core::field::Pose2d;
use tempo_core::route_join::{compares_heading, needs_connector, JoinFlow};
use tempo_core::spline::Vector2d;

fn fixture() -> Value {
    let text = std::fs::read_to_string(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../tests/fixtures/sequencing/routeJoins.json"
    ))
    .expect("read routeJoins.json");
    serde_json::from_str(&text).expect("routeJoins.json parses")
}

fn number(value: &Value) -> f64 {
    match value {
        Value::String(text) => match text.as_str() {
            "inf" => f64::INFINITY,
            "-inf" => f64::NEG_INFINITY,
            "nan" => f64::NAN,
            other => panic!("unknown number {other:?}"),
        },
        other => other.as_f64().expect("a number"),
    }
}

fn pose(value: &Value) -> Pose2d {
    Pose2d {
        x_m: number(&value[0]),
        y_m: number(&value[1]),
        theta_rad: number(&value[2]),
    }
}

#[test]
fn the_core_decides_every_route_join_case_as_the_bindings_do() {
    let fixture = fixture();
    let default = &fixture["defaultTolerance"];
    let cases = fixture["cases"].as_array().expect("cases");
    assert!(cases.len() > 40);
    for case in cases {
        let previous = if case["previous"].is_null() {
            default
        } else {
            &case["previous"]
        };
        let flow = case.get("flow").map(|flow| JoinFlow {
            travel: Vector2d::new(number(&flow["travel"][0]), number(&flow["travel"][1])),
            reach_m: number(&flow["reachM"]),
        });
        let connect = needs_connector(
            pose(&case["live"]),
            pose(&case["start"]),
            case["compareHeading"].as_bool().expect("compareHeading"),
            case["differential"].as_bool().expect("differential"),
            (number(&previous[0]), number(&previous[1])),
            flow,
        );
        assert_eq!(
            connect,
            case["connect"].as_bool().expect("connect"),
            "{}",
            case["name"]
        );
    }
}

#[test]
fn the_core_compares_headings_as_the_bindings_do() {
    let fixture = fixture();
    for case in fixture["headingCompared"]
        .as_array()
        .expect("headingCompared")
    {
        let previous_static = case["previousEnd"] != "dynamic";
        let next_free = case["nextStart"] == "free";
        assert_eq!(
            compares_heading(previous_static, next_free),
            case["compareHeading"].as_bool().expect("compareHeading"),
            "{case}"
        );
    }
}
