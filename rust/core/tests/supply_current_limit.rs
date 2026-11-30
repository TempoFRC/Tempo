//! A drive's supply current limit lowers the acceleration a route plans
//! with at speed and leaves every limit from rest alone
//! (`tests/fixtures/api/supplyCurrentLimit.json`, which Java, Python and C++
//! replay through their config builders). This side checks the curve the
//! core plans with for the route config a binding writes.

#![allow(clippy::disallowed_methods)]

use std::path::PathBuf;

use serde_json::{json, Value};
use tempo_core::drive_model::{ResolvedConfig, ROUTE_CONFIG_SCHEMA};

fn fixture_path() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../../tests/fixtures/api/supplyCurrentLimit.json")
}

fn close(actual: f64, expected: f64) -> bool {
    actual == expected || (actual - expected).abs() <= 1e-12 * expected.abs()
}

/// WPILib's `DCMotor.getKrakenX60Foc(1)` behind `reduction`.
fn kraken_foc(reduction: f64) -> Value {
    let free_speed = 5800.0 * 2.0 * std::f64::consts::PI / 60.0;
    json!({"nominalVoltage": 12.0, "stallTorque": 9.37 * reduction, "stallCurrent": 483.0,
           "freeCurrent": 2.0, "freeSpeed": free_speed / reduction})
}

/// The route config a binding writes for the fixture's robot: its derived
/// limits as the constraints, and the case's supply limit in the drive
/// group where it states one.
fn blob(drive: &Value, case: &Value) -> Value {
    let query = |request: Value| tempo_core::authoring::query(&request, None).unwrap();
    let radius = drive["wheelRadiusM"].as_f64().unwrap();
    let motor = kraken_foc(drive["gearReduction"].as_f64().unwrap());
    let torque = query(json!({
        "op": "drive", "group": "", "current": drive["currentLimitA"],
        "count": drive["motorCount"], "speed": drive["speedAt12VMps"], "radius": radius,
        "fraction": 1.0, "motor": motor
    }))["netTorque"]
        .as_f64()
        .unwrap();
    let grip = drive["wheelCof"].as_f64().unwrap() * 9.81;
    let mass = drive["massKg"].as_f64().unwrap();
    let mut group = json!({
        "radius": radius, "wheels": 4, "current": drive["currentLimitA"],
        "count": drive["motorCount"], "motor": motor
    });
    if let Some(supply) = case.get("supplyCurrentLimitA") {
        group["supplyCurrent"] = supply.clone();
    }
    json!({
        "schema": ROUTE_CONFIG_SCHEMA,
        "route": {
            "robotRadiusM": 0.45, "obstacleMarginM": 0.0,
            "gains": [8.0, 0.0, 0.0, 6.0, 0.0, 0.0],
            "replan": {"enabled": true, "trackingErrorThresholdM": 0.25, "minIntervalS": 0.1,
                       "blendDurationS": 0.25, "asyncReplan": false},
            "translationTolM": 0.05, "rotationTolRad": 0.05235987755982989,
            "followerLatencyS": 0.0,
            "footprint": [[0.4, 0.3], [-0.4, 0.3], [-0.4, -0.3], [0.4, -0.3]],
            "footprintPlainCircle": false
        },
        "constraints": [drive["speedAt12VMps"], (torque / radius * 4.0 / mass).min(grip), grip,
                        0.0, 0.0, 0.0, 0.0, 0.0],
        "angular": [0.0, 0.0],
        "drivetrain": "swerve",
        "physics": {"speedMps": drive["speedAt12VMps"], "wheelCof": drive["wheelCof"],
                    "massKg": mass, "groups": [group]},
        "wheelOffsets": drive["moduleOffsets"],
    })
}

/// Each case's curve at the fixture's speeds is the expected one, its
/// written supply limit is the one stated, and Speed.FULL matches the robot
/// without one. `TEMPO_REGEN_FIXTURES=1` writes the curves.
#[test]
fn a_supply_limit_lowers_the_planned_acceleration_at_speed_alone() {
    let path = fixture_path();
    let mut fixture: Value =
        serde_json::from_str(&std::fs::read_to_string(&path).unwrap()).unwrap();
    let regen = std::env::var("TEMPO_REGEN_FIXTURES").is_ok_and(|v| v == "1");
    let drive = fixture["drivetrain"].clone();
    let speeds: Vec<f64> = fixture["speedsMps"]
        .as_array()
        .unwrap()
        .iter()
        .map(|v| v.as_f64().unwrap())
        .collect();
    let plain = ResolvedConfig::from_json(&blob(&drive, &json!({})).to_string()).unwrap();
    let full = plain.speed(0).unwrap();
    for case in fixture["cases"].as_array_mut().unwrap() {
        let name = case["name"].as_str().unwrap().to_owned();
        let written = blob(&drive, case);
        assert_eq!(
            written["physics"]["groups"][0]
                .get("supplyCurrent")
                .cloned()
                .unwrap_or(Value::Null),
            case["expected"]["supplyCurrent"],
            "{name}"
        );
        let config = ResolvedConfig::from_json(&written.to_string()).unwrap();
        assert_eq!(
            config.speed(0).unwrap().map(f64::to_bits),
            full.map(f64::to_bits),
            "{name}"
        );
        let curve = config.drive_acceleration().unwrap();
        let actual: Vec<f64> = speeds.iter().map(|&v| curve.at(v)).collect();
        if regen {
            case["expected"]["acceleration"] = json!(actual);
            continue;
        }
        let expected = case["expected"]["acceleration"].as_array().unwrap();
        assert_eq!(expected.len(), speeds.len(), "{name}");
        for (i, (a, e)) in actual.iter().zip(expected).enumerate() {
            assert!(
                close(*a, e.as_f64().unwrap()),
                "{name} at {} m/s: {a} {e}",
                speeds[i]
            );
        }
    }
    if regen {
        let text = serde_json::to_string_pretty(&fixture).unwrap();
        std::fs::write(&path, text + "\n").unwrap();
    }
    for rejected in fixture["rejected"].as_array().unwrap() {
        let written = blob(&drive, &json!({"supplyCurrentLimitA": rejected}));
        assert!(
            ResolvedConfig::from_json(&written.to_string()).is_err(),
            "{rejected}"
        );
    }
}
