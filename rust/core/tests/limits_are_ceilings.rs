//! A stated limit can raise one of the drive model's estimates up to the
//! drivetrain's ceiling and never past it (`tests/fixtures/api/limitsAreCeilings.json`,
//! which Java, Python and C++ replay through their config builders). The
//! ceilings are simple physics with no loss estimate, or a measurement where
//! one was made; without either a stated value stands.

#![allow(clippy::disallowed_methods)]

use std::path::PathBuf;

use serde_json::{json, Value};
use tempo_core::auto_runtime::{resolve, RouteTemplate};
use tempo_core::drive_model::{ResolvedConfig, ROUTE_CONFIG_SCHEMA};

fn fixture() -> Value {
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../../tests/fixtures/api/limitsAreCeilings.json");
    serde_json::from_str(&std::fs::read_to_string(path).unwrap()).unwrap()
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

/// The case's drivetrain: the fixture's with the case's overrides.
fn drive_of(fixture: &Value, case: &Value) -> Value {
    let mut drive = fixture["drivetrain"].clone();
    if let Some(overrides) = case.get("drive").and_then(Value::as_object) {
        for (key, value) in overrides {
            drive[key] = value.clone();
        }
    }
    drive
}

/// The 12 V speed, the net force over the mass within grip and grip: what a
/// binding writes for a limit nobody stated, from the core's drive model.
fn estimates(drive: &Value) -> [f64; 3] {
    let query = |request: Value| tempo_core::authoring::query(&request, None).unwrap();
    let radius = drive["wheelRadiusM"].as_f64().unwrap();
    let speed = drive["speedAt12VMps"].clone();
    let torque = query(json!({
        "op": "drive", "group": "", "current": drive["currentLimitA"],
        "count": drive["motorCount"], "speed": speed, "radius": radius, "fraction": 1.0,
        "motor": kraken_foc(drive["gearReduction"].as_f64().unwrap())
    }))["netTorque"]
        .as_f64()
        .unwrap();
    // no ceiling above the estimates, so unstated limits read as them
    let limits = query(json!({
        "op": "speed", "level": 0, "constraints": ["inf", "inf", "inf", 0, 0, 0, 0, 0],
        "physics": [speed, torque / radius * 4.0,
                    drive["wheelCof"].as_f64().unwrap() * 9.81, drive["massKg"]],
        "ceilings": [0.0, 0.0, 0.0]
    }))["limits"]
        .clone();
    std::array::from_fn(|i| limits[i].as_f64().unwrap())
}

fn blob(drive: &Value, case: &Value) -> Value {
    blob_with(drive, case, false)
}

/// The route config a binding writes for a fixture case: each limit nobody
/// stated as the drive model's estimate (`infinite` for the estimates
/// themselves, which then lower nothing).
fn blob_with(drive: &Value, case: &Value, infinite: bool) -> Value {
    let number = |value: &Value| value.as_f64().unwrap();
    let [width, length] = [
        number(&drive["frameWidthLength"][0]),
        number(&drive["frameWidthLength"][1]),
    ];
    let bumper = number(&drive["bumpersM"]);
    let (x, y) = (length / 2.0 + bumper, width / 2.0 + bumper);
    let outline = json!([[x, -y], [x, y], [-x, y], [-x, -y]]);
    let swerve = case["drivetrain"] == "swerve";
    let unstated = if infinite || !swerve {
        [f64::INFINITY; 3]
    } else {
        estimates(drive)
    };
    let spelled = |value: f64| {
        if value.is_finite() {
            json!(value)
        } else {
            json!("inf")
        }
    };
    let mut caps = json!([
        spelled(unstated[0]),
        spelled(unstated[1]),
        spelled(unstated[2]),
        0.0,
        0.0,
        0.0,
        0.0,
        0.0
    ]);
    if let Some(trajectory) = case.get("trajectory") {
        caps[0] = trajectory["velocity"].clone();
        if let Some(acceleration) = trajectory.get("acceleration") {
            caps[1] = acceleration.clone();
            // the centripetal limit defaults to the acceleration beside it
            caps[2] = trajectory
                .get("centripetal")
                .unwrap_or(acceleration)
                .clone();
        }
        for (i, key) in ["angularVelocity", "angularAcceleration"]
            .into_iter()
            .enumerate()
        {
            if let Some(value) = trajectory.get(key) {
                caps[6 + i] = value.clone();
            }
        }
    }
    if let Some(constraints) = case.get("trajectoryOf") {
        caps = constraints.clone();
    }
    let mut route = json!({
        "robotRadiusM": x.hypot(y),
        "obstacleMarginM": 0.0,
        "gains": [8.0, 0.0, 0.0, 6.0, 0.0, 0.0],
        "replan": {"enabled": true, "trackingErrorThresholdM": 0.25, "minIntervalS": 0.1,
                   "blendDurationS": 0.25, "asyncReplan": false},
        "translationTolM": 0.05,
        "rotationTolRad": 0.05235987755982989,
        "followerLatencyS": 0.0,
        "footprint": outline,
        "footprintPlainCircle": false
    });
    if !swerve {
        route["mecanum"] = json!({"strafeEfficiency": 0.8, "mecanumMargin": 0.0});
    }
    json!({
        "schema": ROUTE_CONFIG_SCHEMA,
        "route": route,
        "constraints": caps,
        "angular": case.get("angular").cloned().unwrap_or(json!([0.0, 0.0])),
        "drivetrain": case["drivetrain"],
        "physics": if swerve {
            json!({"speedMps": drive["speedAt12VMps"], "wheelCof": drive["wheelCof"],
                   "massKg": drive["massKg"],
                   "groups": [{"radius": drive["wheelRadiusM"], "wheels": 4,
                               "current": drive["currentLimitA"], "count": drive["motorCount"],
                               "motor": kraken_foc(number(&drive["gearReduction"]))}]})
        } else {
            Value::Null
        },
        "wheelOffsets": if swerve { drive["moduleOffsets"].clone() } else { json!([]) },
        "outline": outline,
        "frame": [length, width],
        "bumpers": [bumper, bumper, bumper, bumper],
        "measured": case.get("measured").cloned().unwrap_or(Value::Null),
    })
}

fn named(name: &str) -> (Value, Value) {
    let fixture = fixture();
    let case = fixture["cases"]
        .as_array()
        .unwrap()
        .iter()
        .find(|case| case["name"] == name)
        .unwrap()
        .clone();
    (drive_of(&fixture, &case), case)
}

#[test]
fn stated_limits_rise_to_the_drivetrains_ceilings_and_no_further() {
    let fixture = fixture();
    for case in fixture["cases"].as_array().unwrap() {
        let name = case["name"].as_str().unwrap();
        let drive = drive_of(&fixture, case);
        let config = ResolvedConfig::from_json(&blob(&drive, case).to_string())
            .unwrap_or_else(|e| panic!("{name}: {e}"));
        let expected = &case["expected"];
        let full = config.speed(0).unwrap();
        for (i, slot) in [0, 1, 2, 6, 7].into_iter().enumerate() {
            let want = expected["full"][i].as_f64().unwrap();
            assert!(
                close(full[slot], want),
                "{name} full[{slot}]: {} against {want}",
                full[slot]
            );
        }
        match (
            config.command_ceilings(),
            expected["commandCeilings"].as_array(),
        ) {
            (None, None) => {}
            (Some(command), Some(want)) => {
                for (i, want) in want.iter().enumerate() {
                    assert!(
                        close(command[i], want.as_f64().unwrap()),
                        "{name} command ceiling[{i}]: {}",
                        command[i]
                    );
                }
            }
            (command, want) => panic!("{name} command ceilings: {command:?} against {want:?}"),
        }
        let angular = config.angular().unwrap();
        let ceilings = config.angular_ceilings();
        for i in 0..2 {
            let want = expected["angular"][i].as_f64().unwrap();
            assert!(
                close(angular[i], want),
                "{name} angular[{i}]: {} against {want}",
                angular[i]
            );
            match expected["angularCeilings"][i].as_f64() {
                Some(want) => assert!(close(ceilings[i], want), "{name} ceiling[{i}]"),
                None => assert_eq!(ceilings[i], f64::INFINITY, "{name} ceiling[{i}]"),
            }
        }
    }
}

#[test]
fn limits_within_the_estimates_resolve_bit_for_bit_as_stated() {
    let (drive, mut case) = named("everythingAbove");
    case["trajectory"] = json!({"velocity": 4.25, "acceleration": 7.5, "centripetal": 9.5,
                                "angularVelocity": 9.0, "angularAcceleration": 20.0});
    case["angular"] = json!([11.0, 22.0]);
    let mut blob = blob(&drive, &case);
    blob["route"]["maxAngularAccelerationRadS2"] = json!(22.0);
    let config = ResolvedConfig::from_json(&blob.to_string()).unwrap();
    let full = config.speed(0).unwrap();
    assert_eq!(
        [full[0], full[1], full[2], full[6], full[7]].map(f64::to_bits),
        [4.25, 7.5, 9.5, 9.0, 20.0].map(f64::to_bits)
    );
    assert_eq!(
        config.angular().unwrap().map(f64::to_bits),
        [11.0f64, 22.0].map(f64::to_bits)
    );
    let settings = config.route_settings().unwrap();
    assert_eq!(settings.runtime.max_angular_acceleration_rad_s2, 22.0);
    // the model's acceleration curve and module speed stay the drive model's
    let (_, unstated) = named("derived");
    let plain = ResolvedConfig::from_json(&self::blob(&drive, &unstated).to_string()).unwrap();
    assert_eq!(config.drive_acceleration(), plain.drive_acceleration());
    assert_eq!(
        config.module_speed().unwrap().speed_mps,
        plain.module_speed().unwrap().speed_mps
    );
}

#[test]
fn a_stated_acceleration_above_the_estimate_plans_along_the_simple_physics_curve() {
    let (drive, between) = named("lightDriveBetween");
    let config = ResolvedConfig::from_json(&blob(&drive, &between).to_string()).unwrap();
    let curve = config.drive_acceleration().unwrap();
    // from rest the curve gives the current limit's whole force, no loss
    let (_, above) = named("lightDriveAbove");
    let ceiling = above["expected"]["full"][1].as_f64().unwrap();
    assert!(
        close(curve.at(0.0), ceiling),
        "{} against {ceiling}",
        curve.at(0.0)
    );
    assert_eq!(curve.current_slope, 0.0);
    // and falls with back EMF alone to zero at the theoretical free speed
    let free = 5800.0 * 2.0 * std::f64::consts::PI / 60.0 / 8.142857142857142 * 0.07493;
    assert!(close(curve.top_mps, free));
    assert!(curve.at(free) == 0.0);
    // the stated 9.5 m/s^2 holds wherever back EMF leaves that much
    let full = config.speed(0).unwrap();
    assert_eq!(full[1], 9.5);
    assert!(curve.at(2.0) >= 9.5);
    // the module speed turns share rises to the stated speed
    assert_eq!(config.module_speed().unwrap().speed_mps, 5.4);
}

#[test]
fn a_route_plans_within_the_ceilings_whatever_the_config_states() {
    let (drive, case) = named("lightDriveAbove");
    let mut blob = blob(&drive, &case);
    blob["route"]["maxAngularAccelerationRadS2"] = json!(80.0);
    let config = ResolvedConfig::from_json(&blob.to_string()).unwrap();
    let authored = json!({
        "schema": "tempo.authored-route/v1",
        "route": "ceilings",
        "language": "java",
        "startPose": [1.0, 1.0, 0.0],
        "originAlliance": "BLUE",
        "preplanAhead": 2,
        "avoidZoneMask": "0",
        "segments": [
            {"target": [6.0, 1.0], "constraints": {"level": 0},
             "rotation": {"startHeadingRad": 0.0, "faceTravel": false, "keyframes": []},
             "runBefore": [], "runDuring": [], "runAfter": [], "triggers": [],
             "hasUntil": false, "followBase": "TRAJECTORY", "followScalar": 0.0,
             "curveStyle": "SMOOTH"},
            {"target": [6.0, 4.0], "constraints": [9.0, 20.0, 20.0, 0.0, 0.0, 0.0, 40.0, 80.0],
             "rotation": {"startHeadingRad": 0.0, "faceTravel": false, "keyframes": []},
             "junction": {"type": "stop"},
             "runBefore": [], "runDuring": [], "runAfter": [], "triggers": [],
             "hasUntil": false, "followBase": "TRAJECTORY", "followScalar": 0.0,
             "curveStyle": "SMOOTH"}
        ]
    });
    let template = RouteTemplate::from_json(&authored.to_string()).unwrap();
    let (runtime, _, legs) = resolve(&template, &config, None, None).unwrap();
    let ceilings = config.angular_ceilings();
    let full = config.speed(0).unwrap();
    assert_eq!(runtime.max_angular_acceleration_rad_s2, ceilings[1]);
    assert!(runtime.max_angular_velocity_rad_s <= ceilings[0]);
    for (i, leg) in legs.iter().enumerate() {
        let c = &leg.constraints;
        assert_eq!(
            [
                c.max_velocity_mps,
                c.max_acceleration_mps2,
                c.max_centripetal_mps2
            ],
            [full[0], full[1], full[2]],
            "leg {i}: {full:?}"
        );
        // a leg without its own angular limit runs under the robot's
        let rotation = &leg.rotation;
        assert!(
            rotation
                .max_angular_velocity_rad_s
                .min(runtime.max_angular_velocity_rad_s)
                <= ceilings[0],
            "leg {i}"
        );
        assert!(
            rotation
                .max_angular_acceleration_rad_s2
                .min(runtime.max_angular_acceleration_rad_s2)
                <= ceilings[1],
            "leg {i}"
        );
        if i == 1 {
            assert_eq!(rotation.max_angular_velocity_rad_s, ceilings[0]);
            assert_eq!(rotation.max_angular_acceleration_rad_s2, ceilings[1]);
        }
    }
}

#[test]
fn an_infinite_stated_cap_takes_the_ceiling_where_one_is_known() {
    let (drive, mut case) = named("derived");
    case["angular"] = json!(["inf", "inf"]);
    let config = ResolvedConfig::from_json(&blob(&drive, &case).to_string()).unwrap();
    assert_eq!(config.angular().unwrap(), config.angular_ceilings());
    // with nothing physical known an infinite cap leaves the turn uncapped
    case["drivetrain"] = json!("mecanum");
    case["trajectory"] = json!({"velocity": 3.0, "acceleration": 4.0});
    let config = ResolvedConfig::from_json(&blob(&drive, &case).to_string()).unwrap();
    assert_eq!(config.angular().unwrap(), [0.0, 0.0]);
    assert_eq!(config.angular_ceilings(), [f64::INFINITY; 2]);
}

#[test]
fn no_measured_limit_moves_the_command_ceilings() {
    // the bound on a swerve module's speed reads the farthest module's
    // radius as the speed ceiling over the turn-rate ceiling
    let (drive, case) = named("derived");
    let model = ResolvedConfig::from_json(&blob(&drive, &case).to_string())
        .unwrap()
        .command_ceilings()
        .expect("a drive model gives ceilings");
    let radius = drive["moduleOffsets"]
        .as_array()
        .unwrap()
        .iter()
        .map(|offset| {
            offset[0]
                .as_f64()
                .unwrap()
                .hypot(offset[1].as_f64().unwrap())
        })
        .fold(0.0, f64::max);
    assert!(close(model[0] / model[3], radius));
    for measured in [
        json!({"maxVelocityMps": 9.0}),
        json!({"maxAngularVelocityRadS": 40.0}),
        json!({"maxVelocityMps": 3.0, "maxAccelerationMps2": 20.0,
               "maxAngularVelocityRadS": 5.0, "maxAngularAccelerationRadS2": 90.0}),
    ] {
        let mut case = case.clone();
        case["measured"] = measured.clone();
        let ceilings = ResolvedConfig::from_json(&blob(&drive, &case).to_string())
            .unwrap()
            .command_ceilings()
            .unwrap();
        assert_eq!(
            ceilings.map(f64::to_bits),
            model.map(f64::to_bits),
            "{measured}"
        );
    }
}
