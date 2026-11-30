//! A differential base faces along its path, so a route refuses an aim or a
//! heading due before a leg's end on a tank leg instead of ignoring it. A
//! waypoint heading (a keyframe at the leg's end) is accepted only where the
//! leg ends at rest, since the tank faces along its path while it moves.

use serde_json::{json, Value};
use std::sync::Arc;
use tempo_core::auto_runtime::{route_from_json, AutoRuntime, AutoTick, AutoTickInputs};
use tempo_core::field::{parse_game_pack, Alliance};

fn read(path: &str) -> Value {
    let path = format!("{}/../../{path}", env!("CARGO_MANIFEST_DIR"));
    serde_json::from_str(&std::fs::read_to_string(&path).unwrap())
        .unwrap_or_else(|e| panic!("{path}: {e}"))
}

fn fixture() -> Value {
    read("tests/fixtures/planning/interactions/differential-aim-corridor.json")
}

/// The route with `field` of its only leg set to `value`, on a tank base.
fn route_with(fixture: &Value, field: &str, value: &Value) -> Value {
    let mut route = fixture["route"].clone();
    let leg = &mut route["segments"][0];
    assert_eq!(leg["followBase"], "DIFFERENTIAL");
    match field {
        "aims" => leg["aims"] = value.clone(),
        "keyframes" => leg["rotation"]["keyframes"] = value.clone(),
        other => panic!("unknown field {other}"),
    }
    route
}

#[test]
fn tank_legs_refuse_aims_and_mid_leg_rotation_targets_with_the_fixture_text() {
    let fixture = fixture();
    let messages = read("tests/fixtures/api/rotationMessages.json");
    for case in fixture["rejected"].as_array().unwrap() {
        let route = route_with(&fixture, case["field"].as_str().unwrap(), &case["value"]);
        let err = route_from_json(&route.to_string())
            .err()
            .unwrap_or_else(|| panic!("{} was accepted", case["name"]));
        let expected = messages["route"][case["message"].as_str().unwrap()]
            .as_str()
            .unwrap()
            .replace("{segment}", "0");
        assert_eq!(err, expected, "{}", case["name"]);
    }
}

#[test]
fn the_same_legs_on_a_holonomic_base_are_accepted() {
    let fixture = fixture();
    for case in fixture["rejected"].as_array().unwrap() {
        let mut route = route_with(&fixture, case["field"].as_str().unwrap(), &case["value"]);
        route["segments"][0]["followBase"] = json!("TRAJECTORY");
        route["segments"][0]
            .as_object_mut()
            .unwrap()
            .remove("followTrackM");
        assert!(
            route_from_json(&route.to_string()).is_ok(),
            "{}",
            case["name"]
        );
    }
}

#[test]
fn a_tank_waypoint_heading_at_the_end_is_accepted_and_not_turned_to() {
    let fixture = fixture();
    let pack = Arc::new(parse_game_pack(fixture["pack"].as_str().unwrap()).unwrap());
    let drive = |route: &Value| {
        let (config, start, segments) = route_from_json(&route.to_string()).unwrap();
        let mut runtime =
            AutoRuntime::new(Arc::clone(&pack), config, start, segments, Alliance::Blue);
        let mut pose = runtime.runtime_start_pose();
        let mut commands = Vec::new();
        for frame in 0..600 {
            let now = frame as f64 * 0.02;
            let mut command = None;
            for _ in 0..64 {
                if let AutoTick::Command(c) = runtime.tick(pose, now, AutoTickInputs::default()) {
                    runtime.notify_blocking_done(now);
                    command = Some([c.vx_mps, c.vy_mps, c.omega_rad_ps].map(f64::to_bits));
                    break;
                }
            }
            commands.push(command.expect("runtime did not finish re-entry"));
            if runtime.is_complete() {
                break;
            }
            if let Some(next) = runtime.expected_pose(now + 0.02) {
                pose = next;
            }
        }
        assert!(runtime.is_complete());
        assert!(runtime.skipped_segments().is_empty());
        commands
    };
    let accepted = fixture["accepted"].as_array().unwrap();
    let plain = drive(&route_with(&fixture, "keyframes", &accepted[0]["value"]));
    for case in accepted {
        let route = route_with(&fixture, case["field"].as_str().unwrap(), &case["value"]);
        assert_eq!(drive(&route), plain, "{}", case["name"]);
    }
}

#[test]
fn a_tank_waypoint_heading_is_accepted_only_where_the_leg_stops() {
    let fixture = fixture();
    let messages = read("tests/fixtures/api/rotationMessages.json");
    for case in fixture["waypointHeadings"].as_array().unwrap() {
        // the first leg arrives at (5, 2) with a heading; the second leg
        // leaves it the way the case says.
        let mut route = route_with(&fixture, "keyframes", &json!([[1.0, 1.0, null]]));
        let mut second = route["segments"][0].clone();
        route["segments"][0]["target"] = json!([5.0, 2.0]);
        second["rotation"]["keyframes"] = json!([]);
        second["junction"] = case["junction"].clone();
        if let Some(handoff) = case.get("arriveWith") {
            route["segments"][0]["arriveWith"] = handoff.clone();
        }
        route["segments"].as_array_mut().unwrap().push(second);
        let result = route_from_json(&route.to_string());
        match case["message"].as_str() {
            Some(key) => assert_eq!(
                result.err().as_deref(),
                Some(
                    messages["route"][key]
                        .as_str()
                        .unwrap()
                        .replace("{segment}", "0")
                        .as_str()
                ),
                "{}",
                case["name"]
            ),
            None => assert!(result.is_ok(), "{}: {:?}", case["name"], result.err()),
        }
    }
}
