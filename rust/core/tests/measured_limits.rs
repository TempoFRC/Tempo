//! Limits measured on the robot (`measured` in `tempo.route-config/v1`):
//! they take the drive model's place in every speed level and angular cap,
//! stated limits stay ceilings, routes plan within them and within the
//! module speed fitted to the measured turning headroom, and the serialized
//! route spells what the legs resolved to.

#![allow(clippy::disallowed_methods)]

use serde_json::{json, Value};
use tempo_core::auto_runtime::{resolve, route_from_json, route_json, AutoSegment, RouteTemplate};
use tempo_core::drive_model::{ResolvedConfig, ROUTE_CONFIG_SCHEMA};
use tempo_core::ffi::{
    tempo_config_free_v1, tempo_config_measured_warning_v1, tempo_config_new_v1,
};
use tempo_core::field::Point2d;
use tempo_core::rotation::{ModuleSpeed, TurnAcceleration};
use tempo_core::spline::Spline;
use tempo_core::trajectory::Trajectory;

fn config(measured: Value, constraints: [f64; 8], angular: [f64; 2]) -> Value {
    json!({
        "schema": ROUTE_CONFIG_SCHEMA,
        "route": {
            "robotRadiusM": 0.46,
            "obstacleMarginM": 0.0,
            "gains": [3.0, 0.0, 0.1, 4.0, 0.0, 0.1],
            "replan": {"enabled": true, "trackingErrorThresholdM": 0.25, "minIntervalS": 0.1,
                       "blendDurationS": 0.25, "asyncReplan": false},
            "translationTolM": 0.05,
            "rotationTolRad": 0.05235987755982989,
            "followerLatencyS": 0.0,
            "footprint": [[0.4, 0.3], [-0.4, 0.3], [-0.4, -0.3], [0.4, -0.3]],
            "footprintPlainCircle": false
        },
        "constraints": constraints,
        "angular": angular,
        "drivetrain": "swerve",
        "physics": {"speedMps": 4.5, "wheelCof": 1.2, "massKg": 60.0, "groups": [{
            "radius": 0.0508, "wheels": 4, "current": 60.0, "count": 1,
            "motor": {"nominalVoltage": 12.0, "stallTorque": 63.247499999999995,
                      "stallCurrent": 483.0, "freeCurrent": 2.0, "freeSpeed": 89.98141921392988},
        }]},
        "wheelOffsets": [[0.3, 0.3], [0.3, -0.3], [-0.3, 0.3], [-0.3, -0.3]],
        "measured": measured,
    })
}

fn read(config: &Value) -> ResolvedConfig {
    ResolvedConfig::from_json(&config.to_string()).unwrap()
}

const CAPS: [f64; 8] = [4.5, 9.0, 8.0, 0.0, 0.0, 0.0, 0.0, 0.0];

#[test]
fn measured_limits_take_the_drive_models_place_under_stated_caps() {
    let plain = read(&config(Value::Null, CAPS, [0.0, 0.0]));
    let measured = json!({"maxVelocityMps": 3.4, "maxAccelerationMps2": 6.6,
                          "maxDecelerationMps2": 7.2, "maxAngularVelocityRadS": 9.0,
                          "maxAngularAccelerationRadS2": 21.0});
    let weak = read(&config(measured.clone(), CAPS, [0.0, 0.0]));
    let full = weak.speed(0).unwrap();
    assert_eq!((full[0], full[1]), (3.4, 6.6));
    // centripetal and the rest come from the drive model as before
    assert_eq!(full[2], plain.speed(0).unwrap()[2]);
    let careful = weak.speed(1).unwrap();
    assert_eq!((careful[0], careful[1]), (3.4 * 0.95, 6.6 * 0.85));
    let half = weak.speed(2).unwrap();
    assert_eq!((half[0], half[1]), (1.7, 3.3));
    assert_eq!(weak.angular().unwrap(), [9.0, 21.0]);
    // a stated angular cap below the measured one stays
    let capped = read(&config(measured, CAPS, [7.0, 0.0]));
    assert_eq!(capped.angular().unwrap(), [7.0, 21.0]);
    // a robot stronger than its stated caps keeps them
    let strong = json!({"maxVelocityMps": 5.0, "maxAccelerationMps2": 10.0});
    let full = read(&config(strong.clone(), CAPS, [0.0, 0.0]))
        .speed(0)
        .unwrap();
    assert_eq!((full[0], full[1]), (4.5, 9.0));
    // and where the binding writes the measured values in place of derived
    // ones, routes run at them
    let mut raised = CAPS;
    raised[0] = 5.0;
    raised[1] = 10.0;
    let full = read(&config(strong, raised, [0.0, 0.0])).speed(0).unwrap();
    assert_eq!((full[0], full[1]), (5.0, 10.0));
    assert!(!plain.same_route(&weak));
}

#[test]
fn measured_limits_far_from_the_drive_model_warn() {
    let plain = read(&config(Value::Null, CAPS, [0.0, 0.0]));
    let full = plain.speed(0).unwrap();
    assert!(plain.measured_warning().is_none());
    let close = read(&config(
        json!({"maxVelocityMps": full[0] * 0.9, "maxAccelerationMps2": full[1] * 0.95}),
        CAPS,
        [0.0, 0.0],
    ));
    assert!(close.measured_warning().is_none());
    let far = config(json!({"maxVelocityMps": full[0] * 0.6}), CAPS, [0.0, 0.0]);
    let warning = read(&far).measured_warning().unwrap().to_string();
    assert!(warning.contains("top speed"), "{warning}");
    let blob = far.to_string();
    unsafe {
        let handle = tempo_config_new_v1(blob.as_ptr(), blob.len() as u32);
        assert!(!handle.is_null());
        let length = tempo_config_measured_warning_v1(handle, std::ptr::null_mut(), 0);
        let mut text = vec![0u8; length as usize];
        tempo_config_measured_warning_v1(handle, text.as_mut_ptr(), length as u32);
        assert_eq!(String::from_utf8(text).unwrap(), warning);
        tempo_config_free_v1(handle);
    }
}

#[test]
fn a_measured_value_that_is_not_a_limit_refuses() {
    for bad in [
        json!({"maxVelocityMps": -1.0}),
        json!({"maxAccelerationMps2": "nan"}),
        json!({"turning": [[1.0, 2.0]]}),
        json!({"turning": [[1.0, -2.0, 3.0]]}),
        json!({"acceleration": [[1.0, 2.0, 3.0]]}),
        json!({"acceleration": [[0.5, 0.0], [1.0, 2.0]]}),
        json!({"acceleration": [[1.0, -2.0]]}),
        json!([1, 2]),
    ] {
        let err = ResolvedConfig::from_json(&config(bad.clone(), CAPS, [0.0, 0.0]).to_string())
            .unwrap_err();
        assert!(err.starts_with("measured"), "{bad}: {err}");
    }
}

fn route() -> Value {
    let leg = |target: [f64; 2], constraints: Value, keyframes: Value| {
        json!({
            "target": target,
            "constraints": constraints,
            "rotation": {"startHeadingRad": 0.0, "faceTravel": false, "keyframes": keyframes},
            "runBefore": [], "runDuring": [], "runAfter": [], "triggers": [],
            "junction": {"type": "smooth", "fraction": 0.5},
            "hasUntil": false, "followBase": "TRAJECTORY", "followScalar": 0.0,
            "curveStyle": "SMOOTH"
        })
    };
    let mut legs = vec![
        // holds its heading at full speed
        leg([4.0, 1.0], json!({"level": 0}), json!([])),
        // asks for more than the robot has, and turns half a turn
        leg(
            [7.0, 1.0],
            json!([5.5, 12.0, 8.0, 0.0, 0.0, 0.0, 15.0, 40.0]),
            json!([[1.0, std::f64::consts::PI]]),
        ),
    ];
    legs[0].as_object_mut().unwrap().remove("junction");
    json!({
        "schema": tempo_core::auto_runtime::AUTHORED_ROUTE_SCHEMA,
        "route": "measured",
        "language": "java",
        "startPose": [1.0, 1.0, 0.0],
        "originAlliance": "BLUE",
        "preplanAhead": 2,
        "segments": legs
    })
}

/// the trajectory a resolved leg starting at `from` plans
fn plan(leg: &AutoSegment, from: [f64; 2]) -> Trajectory {
    let spline = Spline::fit_catmull_rom(&[
        Point2d::new(from[0], from[1]),
        Point2d::new(leg.target.x_m, leg.target.y_m),
    ])
    .unwrap();
    let mut constraints = leg.constraints;
    constraints.start_velocity_mps = 0.0;
    constraints.end_velocity_mps = 0.0;
    Trajectory::build(&spline, constraints, 50, &leg.rotation.clone().normalized())
}

/// the most `v + |omega| r` asks of a module of lever arm `radius_m` over
/// `trajectory`
fn peak_module_demand(trajectory: &Trajectory, radius_m: f64) -> f64 {
    let dt = trajectory.duration_s() / 4000.0;
    (0..=4000)
        .map(|index| {
            let time = index as f64 * dt;
            trajectory.sample(time).velocity.magnitude()
                + trajectory.angular_velocity_at(time).abs() * radius_m
        })
        .fold(0.0, f64::max)
}

#[test]
fn legs_plan_within_the_measured_limits_and_the_measured_module_speed() {
    // the turn rate falls on the line omega = (4.0 - v) / 0.3636
    let turning = json!([
        [0.0, 11.0, 21.0],
        [0.8, 8.8, 20.0],
        [1.7, 6.325, 15.0],
        [2.6, 3.85, 9.0]
    ]);
    let limits = |turning: Value| {
        json!({
            "maxVelocityMps": 3.4, "maxAccelerationMps2": 6.6, "maxDecelerationMps2": 7.2,
            "maxAngularVelocityRadS": 11.0, "maxAngularAccelerationRadS2": 21.0,
            "turning": turning
        })
    };
    let calibrated = read(&config(limits(turning), CAPS, [0.0, 0.0]));
    let uncoupled = read(&config(limits(json!([])), CAPS, [0.0, 0.0]));
    let template = RouteTemplate::from_json(&route().to_string()).unwrap();
    let (_, _, legs) = resolve(&template, &calibrated, None, None).unwrap();
    // every leg runs within the measured FULL, under the motor model's curve
    // scaled to the measured acceleration
    for leg in &legs {
        assert_eq!(leg.constraints.max_velocity_mps, 3.4);
        assert_eq!(leg.constraints.max_acceleration_mps2, 6.6);
        assert_eq!(leg.constraints.drive, calibrated.drive_acceleration());
    }
    assert!((calibrated.drive_acceleration().unwrap().at(0.0) - 6.6).abs() < 1e-9);
    // the turning leg shares the module speed fitted to the measured turning
    // headroom, in place of the 4.5 m/s drive speed the model derives
    let (speed, radius) = calibrated
        .measured()
        .unwrap()
        .headroom()
        .unwrap()
        .module_speed()
        .unwrap();
    assert!((speed - 4.0).abs() < 1e-6 && (radius - 0.3636).abs() < 1e-3);
    // with the angular acceleration the robot reached at each measured speed
    let module = ModuleSpeed {
        speed_mps: speed,
        radius_m: radius,
        turn_acceleration: TurnAcceleration::new(&[
            [0.0, 21.0],
            [0.8, 20.0],
            [1.7, 15.0],
            [2.6, 9.0],
        ]),
    };
    assert_eq!(calibrated.module_speed(), Some(module));
    assert_eq!(legs[1].rotation.module_speed, Some(module));
    let derived = uncoupled.module_speed().unwrap();
    assert_eq!(derived.speed_mps, 4.5);
    assert!(!calibrated.same_route(&uncoupled));
    // and the plan keeps every module within it, where the plan made with the
    // derived module speed asks more of the measured one
    let (_, _, plain) = resolve(&template, &uncoupled, None, None).unwrap();
    let coupled = plan(&legs[1], [4.0, 1.0]);
    let derived_plan = plan(&plain[1], [4.0, 1.0]);
    assert!(peak_module_demand(&coupled, radius) <= speed * (1.0 + 1e-6));
    assert!(
        peak_module_demand(&derived_plan, radius) > speed,
        "{} m/s",
        peak_module_demand(&derived_plan, radius)
    );
    assert!(coupled.duration_s() > derived_plan.duration_s());
    // the turn keeps within the angular acceleration the robot reached at the
    // speed it drives
    let curve = module.turn_acceleration.unwrap();
    let dt = coupled.duration_s() / 4000.0;
    for index in 1..4000 {
        let time = index as f64 * dt;
        let alpha =
            (coupled.angular_velocity_at(time + dt) - coupled.angular_velocity_at(time - dt)).abs()
                / (2.0 * dt);
        let reached = curve.at(coupled.sample(time).velocity.magnitude());
        assert!(
            alpha <= reached * (1.0 + 1e-3),
            "{alpha} rad/s^2 against {reached} at {time} s"
        );
    }
    // the serialized route spells what the legs resolved to
    let text = route_json(&template, &calibrated).unwrap();
    let reread = route_from_json(&text).unwrap();
    assert_eq!(format!("{:?}", reread.2), format!("{legs:?}"));
}

#[test]
fn a_config_without_measured_limits_resolves_as_before() {
    let config = read(&config(Value::Null, CAPS, [0.0, 0.0]));
    let template = RouteTemplate::from_json(&route().to_string()).unwrap();
    let (_, _, legs) = resolve(&template, &config, None, None).unwrap();
    // a leg's own speed above FULL is lowered to FULL's
    assert_eq!(legs[1].constraints.max_velocity_mps, 4.5);
    // and its own turn rate above the drivetrain's ceiling, the theoretical
    // free speed over the farthest module, to the ceiling
    let free = 89.98141921392988 * 0.0508;
    assert!((legs[1].rotation.max_angular_velocity_rad_s - free / 0.3f64.hypot(0.3)).abs() < 1e-12);
}

#[test]
fn the_turn_acceleration_falls_with_the_wheel_acceleration_the_motors_give() {
    // derived angular acceleration with a motor model: the angular cap scaled
    // by the share of FULL's acceleration the motors give at each speed
    let plain = read(&config(Value::Null, CAPS, [0.0, 0.0]));
    let curve = plain
        .module_speed()
        .unwrap()
        .turn_acceleration
        .expect("a derived curve");
    let alpha = plain.angular().unwrap()[1];
    let full = plain.speed(0).unwrap()[1];
    let drive = plain.drive_acceleration().unwrap();
    for point in curve.points() {
        let expected = alpha * (drive.at(point[0]) / full).min(1.0);
        assert!(
            (point[1] - expected).abs() < 1e-9,
            "{point:?} against {expected}"
        );
    }
    assert_eq!(curve.points()[0][1], alpha);
    assert!(curve
        .points()
        .windows(2)
        .all(|pair| pair[1][1] <= pair[0][1]));
    assert!(curve.at(0.95 * drive.top_mps) < 0.5 * alpha);
    // a stated angular acceleration is the team's own cap, which the curve
    // leaves alone
    let stated = read(&config(Value::Null, CAPS, [0.0, 30.0]));
    assert_eq!(stated.module_speed().unwrap().turn_acceleration, None);
    // an angular acceleration measured in place falls with the measured
    // drive curve the same way
    let measured = read(&config(
        json!({"maxAccelerationMps2": 6.6, "maxAngularAccelerationRadS2": 21.0}),
        CAPS,
        [0.0, 0.0],
    ));
    let curve = measured
        .module_speed()
        .unwrap()
        .turn_acceleration
        .expect("a curve from the measured angular acceleration");
    let drive = measured.drive_acceleration().unwrap();
    let full = measured.speed(0).unwrap()[1];
    for point in curve.points() {
        let expected = 21.0 * (drive.at(point[0]) / full).min(1.0);
        assert!(
            (point[1] - expected).abs() < 1e-9,
            "{point:?} against {expected}"
        );
    }
    assert!((curve.points()[0][1] - 21.0).abs() < 1e-9);
    // under a stated cap it stays the team's flat cap
    let capped = read(&config(
        json!({"maxAccelerationMps2": 6.6, "maxAngularAccelerationRadS2": 21.0}),
        CAPS,
        [0.0, 18.0],
    ));
    assert_eq!(capped.module_speed().unwrap().turn_acceleration, None);
}

/// A measured acceleration alone keeps the motor model's speed-dependent
/// shape, scaled so that the curve from rest (within grip) reads the measured
/// value. A measured curve replaces the model's, and without a motor model a
/// measured acceleration is a flat limit.
#[test]
fn a_measured_acceleration_scales_the_motor_models_curve() {
    let plain = read(&config(Value::Null, CAPS, [0.0, 0.0]));
    let model = plain.drive_acceleration().unwrap();
    let grip = 1.2 * 9.81;
    let at_rest = model.at(0.0).min(grip);
    let scaled = read(&config(
        json!({"maxAccelerationMps2": 6.6}),
        CAPS,
        [0.0, 0.0],
    ))
    .drive_acceleration()
    .unwrap();
    for k in 0..=20 {
        let v = model.top_mps * k as f64 / 20.0;
        let expected = model.at(v) * 6.6 / at_rest;
        assert!(
            (scaled.at(v) - expected).abs() < 1e-9,
            "{} against {expected} at {v} m/s",
            scaled.at(v)
        );
    }
    // a deceleration alone leaves the model's curve as it is
    let braking = read(&config(
        json!({"maxDecelerationMps2": 6.0}),
        CAPS,
        [0.0, 0.0],
    ));
    assert_eq!(braking.drive_acceleration(), Some(model));
    // a measured curve replaces it, and serializes with the route
    let points = json!([[0.8, 7.0], [2.0, 5.5], [3.0, 3.0], [3.4, 0.0]]);
    let measured = read(&config(
        json!({"maxAccelerationMps2": 7.0, "acceleration": points}),
        CAPS,
        [0.0, 0.0],
    ));
    let curve = measured.drive_acceleration().unwrap();
    assert_eq!(curve.at(0.0), 7.0);
    assert!((curve.at(2.5) - 4.25).abs() < 1e-12);
    assert_eq!(curve.at(3.5), 0.0);
    assert!(!measured.same_route(&plain));
    let template = RouteTemplate::from_json(&route().to_string()).unwrap();
    let (_, _, legs) = resolve(&template, &measured, None, None).unwrap();
    assert!(legs.iter().all(|leg| leg.constraints.drive == Some(curve)));
    let text = route_json(&template, &measured).unwrap();
    let reread = route_from_json(&text).unwrap();
    assert_eq!(format!("{:?}", reread.2), format!("{legs:?}"));
    // the curve alone gives the acceleration from rest
    let alone = read(&config(json!({"acceleration": points}), CAPS, [0.0, 0.0]));
    assert_eq!(alone.speed(0).unwrap()[1], 7.0);
    // and without a motor model a measured acceleration is a flat limit
    let mut bare = config(json!({"maxAccelerationMps2": 6.6}), CAPS, [0.0, 0.0]);
    bare.as_object_mut().unwrap().remove("physics");
    let bare = read(&bare);
    assert_eq!(bare.drive_acceleration(), None);
    assert_eq!(bare.speed(0).unwrap()[1], 6.6);
}

/// A calibrated steering lag reaches a route through its configuration, and
/// the serialized route names it, so the route read back leads the
/// direction of its feedforward the same way.
#[test]
fn a_serialized_route_carries_the_calibrated_steering_lag() {
    let mut blob = config(
        json!({"lagS": 0.0466, "steeringLagS": 0.0342}),
        CAPS,
        [0.0, 0.0],
    );
    blob["route"]["followerLatencyS"] = json!(0.0466);
    blob["route"]["followerLatencyCalibrated"] = json!(true);
    let calibrated = read(&blob);
    let template = RouteTemplate::from_json(&route().to_string()).unwrap();
    let (runtime, _, _) = resolve(&template, &calibrated, None, None).unwrap();
    assert_eq!(runtime.follower_latency_s, 0.0466);
    assert_eq!(runtime.follower_steering_latency_s, Some(0.0342));
    let text = tempo_core::auto_runtime::route_json(&template, &calibrated).unwrap();
    let written: Value = serde_json::from_str(&text).unwrap();
    assert_eq!(written["config"]["followerSteeringLatencyS"], json!(0.0342));
    // the serialized route names the lag it leads by, not where a binding
    // took its latency from
    assert!(written["config"].get("followerLatencyCalibrated").is_none());
    let (read_back, _, _) = tempo_core::auto_runtime::route_from_json(&text).unwrap();
    assert_eq!(read_back.follower_steering_latency_s, Some(0.0342));
    // a steering lag of zero is a lag: the direction leads by none, not by
    // the drive's lag, and the serialized route says so
    blob["measured"] = json!({"lagS": 0.0466, "steeringLagS": 0.0});
    let at_once = read(&blob);
    assert_eq!(at_once.steering_latency(), Some(0.0));
    let (runtime, _, _) = resolve(&template, &at_once, None, None).unwrap();
    assert_eq!(runtime.follower_steering_latency_s, Some(0.0));
    let text = tempo_core::auto_runtime::route_json(&template, &at_once).unwrap();
    let written: Value = serde_json::from_str(&text).unwrap();
    assert_eq!(written["config"]["followerSteeringLatencyS"], json!(0.0));
    let (read_back, _, _) = tempo_core::auto_runtime::route_from_json(&text).unwrap();
    assert_eq!(read_back.follower_steering_latency_s, Some(0.0));
    assert!(!at_once.same_route(&calibrated));
    // one lag for both writes nothing
    blob["measured"] = json!({"lagS": 0.0466});
    let one = read(&blob);
    let text = tempo_core::auto_runtime::route_json(&template, &one).unwrap();
    let written: Value = serde_json::from_str(&text).unwrap();
    assert!(written["config"].get("followerSteeringLatencyS").is_none());
    // a steering latency that is not a time is refused as the route is read
    let mut bad: Value = serde_json::from_str(&text).unwrap();
    bad["config"]["followerSteeringLatencyS"] = json!(-0.01);
    assert!(tempo_core::auto_runtime::route_from_json(&bad.to_string()).is_err());
}

#[path = "support/swerve_plant.rs"]
mod swerve_plant;

/// Every command of a corner route (east 3 m, north 3 m, through the corner
/// at speed) under `blob`, as bits, on a swerve whose wheel speed trails
/// its commands by 45 ms and whose direction of travel by 30 ms. With
/// `serialized` the route is written by [`route_json`] and read back
/// first.
fn corner_commands(blob: &Value, serialized: bool) -> Vec<[u64; 3]> {
    use tempo_core::auto_runtime::{
        AutoPhase, AutoRuntime, AutoTick, AutoTickInputs, PlanningMode,
    };
    use tempo_core::field::{parse_game_pack, Alliance};
    let toml = std::fs::read_to_string(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../tests/fixtures/planning/fields/rebuilt2026Legacy.toml"
    ))
    .expect("read rebuilt2026Legacy.toml");
    let pack = std::sync::Arc::new(parse_game_pack(&toml).expect("pack parses"));
    let leg = |target: [f64; 2]| {
        json!({
            "target": target,
            "constraints": {"level": 0},
            "rotation": {"startHeadingRad": 0.0, "faceTravel": false, "keyframes": []},
            "runBefore": [], "runDuring": [], "runAfter": [], "triggers": [],
            "junction": {"type": "smooth", "fraction": 1.0},
            "hasUntil": false, "followBase": "TRAJECTORY", "followScalar": 0.0,
            "curveStyle": "SMOOTH"
        })
    };
    let mut legs = vec![leg([9.0, 2.0]), leg([9.0, 5.0])];
    legs[0].as_object_mut().unwrap().remove("junction");
    let authored = json!({
        "schema": tempo_core::auto_runtime::AUTHORED_ROUTE_SCHEMA,
        "route": "corner",
        "language": "java",
        "startPose": [6.0, 2.0, 0.0],
        "originAlliance": "BLUE",
        "preplanAhead": 2,
        "segments": legs
    });
    let template = RouteTemplate::from_json(&authored.to_string()).unwrap();
    let config = read(blob);
    let (mut runtime, start, segments) = if serialized {
        route_from_json(&route_json(&template, &config).unwrap()).unwrap()
    } else {
        resolve(&template, &config, None, None).unwrap()
    };
    runtime.planning_mode = PlanningMode::Replay;
    let mut rt = AutoRuntime::new(pack, runtime, start, segments, Alliance::Blue);
    let mut plant = swerve_plant::SwervePlant::new(rt.runtime_start_pose(), 0.045, 0.030);
    let mut pose = rt.runtime_start_pose();
    let mut commands = Vec::new();
    let mut t = 0.0;
    while t < 20.0 && !rt.is_complete() {
        let command = loop {
            match rt.tick(pose, t, AutoTickInputs::default()) {
                AutoTick::Command(command) => break command,
                AutoTick::NeedsFreshInputs => continue,
            }
        };
        commands.push([
            command.vx_mps.to_bits(),
            command.vy_mps.to_bits(),
            command.omega_rad_ps.to_bits(),
        ]);
        if rt.phase() == AutoPhase::Driving {
            if let Some(target) = rt.current_segment_target() {
                if (pose.x_m - target.x_m).hypot(pose.y_m - target.y_m) <= 0.05 {
                    rt.notify_segment_arrived_by_tolerance(t);
                }
            }
        } else if matches!(rt.phase(), AutoPhase::PreBlocking | AutoPhase::PostBlocking) {
            rt.notify_blocking_done(t);
        }
        pose = plant.step(command, 0.02);
        t += 0.02;
    }
    assert!(rt.is_complete(), "the route completes");
    assert!(commands.len() > 50);
    commands
}

/// Where a binding took the follower latency from decides what a route
/// leads by, not the latency's value. A latency the team stated, equal to
/// the calibrated lag, sends the commands of a configuration with no
/// steering lag, bit for bit. The calibrated lag sends those of the two
/// lags, which the serialized route names. An estimate starts on one lag
/// whatever the measured block holds.
#[test]
fn where_the_latency_came_from_decides_the_commands_not_its_value() {
    let with = |measured: Value, flag: Option<&str>| {
        let mut blob = config(measured, CAPS, [0.0, 0.0]);
        blob["route"]["followerLatencyS"] = json!(0.045);
        if let Some(flag) = flag {
            blob["route"][flag] = json!(true);
        }
        blob
    };
    let both = json!({"lagS": 0.045, "steeringLagS": 0.030});
    let one = json!({"lagS": 0.045});
    let calibrated = corner_commands(
        &with(both.clone(), Some("followerLatencyCalibrated")),
        false,
    );
    let stated = corner_commands(&with(both.clone(), None), false);
    let one_lag = corner_commands(&with(one.clone(), None), false);
    assert_eq!(stated, one_lag, "a stated latency leads both by itself");
    assert_ne!(calibrated, stated, "the calibrated lags lead apart");
    let written = corner_commands(&with(both.clone(), Some("followerLatencyCalibrated")), true);
    assert_eq!(
        calibrated, written,
        "the serialized route leads the same way"
    );
    let calibrated_one =
        corner_commands(&with(one.clone(), Some("followerLatencyCalibrated")), false);
    assert_eq!(calibrated_one, one_lag, "one calibrated lag leads both");
    // a calibrated steering lag of zero leads the direction by none
    let at_once = json!({"lagS": 0.045, "steeringLagS": 0.0});
    let zero = corner_commands(&with(at_once, Some("followerLatencyCalibrated")), false);
    assert_ne!(
        zero, one_lag,
        "a steering lag of zero is not the drive's lag"
    );
    assert_ne!(zero, calibrated);
    let estimated = corner_commands(&with(both, Some("followerLatencyEstimated")), false);
    let estimated_one = corner_commands(&with(one, Some("followerLatencyEstimated")), false);
    assert_eq!(estimated, estimated_one, "an estimate reads its own lags");
}
