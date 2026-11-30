//! A runtime built from a configuration handle and an authored route
//! (`tempo_auto_new_v2`) is the runtime `tempo_auto_new` builds from the
//! serialized route the pair stands for (`tempo_route_json_v1`).
//!
//! - Every recorded sequencing route, split into its authored half and its
//!   `config` block, resolves field for field to what `route_from_json`
//!   reads from the whole, and `route_json` gives the recorded route back.
//! - Speed levels, angular caps, track widths and terrain caps resolve as
//!   the bindings resolve them through the authoring queries, and the routes
//!   the Python binding serialized for the slow-pick bench robot come back
//!   unchanged.
//! - A level the drive model cannot give refuses where it is read, with the
//!   `speed` query's text and the `argument` code.
//! - The ROUTE-CONFIG entry points keep the C ABI contract.

#![allow(clippy::disallowed_methods)]

use std::path::PathBuf;

use serde_json::{json, Value};
use tempo_core::auto_runtime::{
    resolve, route_from_json, route_json, PlanningMode, RouteTemplate, AUTHORED_ROUTE_SCHEMA,
};
use tempo_core::drive_model::{ResolvedConfig, ROUTE_CONFIG_SCHEMA};
use tempo_core::ffi::{
    tempo_auto_free, tempo_auto_new, tempo_auto_new_v2, tempo_auto_warm, tempo_config_angular_v1,
    tempo_config_free_v1, tempo_config_new_v1, tempo_config_same_route_v1, tempo_config_speed_v1,
    tempo_free_pack, tempo_last_error, tempo_load_pack, tempo_route_free_v1, tempo_route_json_v1,
    tempo_route_new_v1,
};
use tempo_core::field::Pose2d;

fn repo_path(relative: &str) -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../..")
        .join(relative)
}

fn query(request: Value) -> Value {
    tempo_core::authoring::query(&request, None).expect("authoring query")
}

/// what a parse or a build gives, spelled so two compare field by field
fn outcome<T: std::fmt::Debug>(result: Result<T, String>) -> String {
    match result {
        Ok(value) => format!("{value:?}"),
        Err(message) => format!("Err({message})"),
    }
}

/// `route`'s keys in the route-config blob's `route` block: a serialized
/// block without what a route, a runtime or the angular caps own
fn route_block(block: &Value) -> Value {
    let mut block = block.clone();
    let fields = block.as_object_mut().expect("config block");
    for key in [
        "preplanAhead",
        "planningMode",
        "planWaitS",
        "maxAngularVelocityRadS",
        "outputAngularAccelerationRadS2",
        "moduleSpeed",
        "commandCeilings",
    ] {
        fields.remove(key);
    }
    block
}

/// a serialized route split into an authored route and a route-config blob
/// whose stated angular caps are the ones the block names, with the block's
/// planning mode and wait
fn split(route: &Value) -> (Value, Value, Option<PlanningMode>, Option<f64>) {
    let mut authored = route.clone();
    let block = authored
        .as_object_mut()
        .expect("route object")
        .remove("config")
        .expect("config block");
    authored["schema"] = AUTHORED_ROUTE_SCHEMA.into();
    authored["preplanAhead"] = block["preplanAhead"].clone();
    // a cap the block names is kept as stated; "inf" leaves it unset
    let stated = |key: &str| match block.get(key).and_then(Value::as_f64) {
        Some(cap) if cap.is_finite() && cap > 0.0 => json!(cap),
        _ => json!("inf"),
    };
    let config = json!({
        "schema": ROUTE_CONFIG_SCHEMA,
        "route": route_block(&block),
        // no FULL limit, so the split lowers no leg's limits
        "constraints": ["inf", "inf", "inf", 0.0, 0.0, 0.0, 0.0, 0.0],
        "angular": [stated("maxAngularVelocityRadS"), stated("outputAngularAccelerationRadS2")],
        "drivetrain": "swerve",
    });
    let mode = match block["planningMode"].as_str() {
        Some("replay") => Some(PlanningMode::Replay),
        Some("robot") => Some(PlanningMode::Robot),
        _ => None,
    };
    (authored, config, mode, block["planWaitS"].as_f64())
}

fn resolved(
    authored: &Value,
    config: &Value,
    mode: Option<PlanningMode>,
    wait: Option<f64>,
) -> Result<
    (
        tempo_core::auto_runtime::AutoRuntimeConfig,
        tempo_core::field::Pose2d,
        Vec<tempo_core::auto_runtime::AutoSegment>,
    ),
    String,
> {
    let config = ResolvedConfig::from_json(&config.to_string())?;
    let template = RouteTemplate::from_json(&authored.to_string())?;
    resolve(&template, &config, mode, wait).map_err(|problem| problem.message)
}

#[test]
fn every_recorded_route_resolves_split_as_it_parses_whole() {
    let mut routes = std::fs::read_dir(repo_path("tests/fixtures/sequencing"))
        .expect("sequencing fixtures")
        .map(|entry| entry.expect("entry").path())
        .filter(|path| path.to_string_lossy().ends_with(".route.json"))
        .collect::<Vec<_>>();
    routes.sort();
    assert!(routes.len() >= 22, "{} route fixtures", routes.len());
    let mut built = 0;
    for path in &routes {
        let text = std::fs::read_to_string(path).expect("route fixture");
        let route: Value = serde_json::from_str(&text).expect("route json");
        let (authored, config, mode, wait) = split(&route);
        let whole = route_from_json(&text);
        let name = path.file_name().unwrap().to_string_lossy();
        assert_eq!(
            outcome(resolved(&authored, &config, mode, wait)),
            outcome(whole.clone()),
            "{name}"
        );
        if whole.is_err() {
            continue;
        }
        built += 1;
        let config = ResolvedConfig::from_json(&config.to_string()).unwrap();
        let template = RouteTemplate::from_json(&authored.to_string()).unwrap();
        let text = route_json(&template, &config).expect("route json");
        let mut recorded = route.clone();
        for key in ["planningMode", "planWaitS"] {
            recorded["config"].as_object_mut().unwrap().remove(key);
        }
        assert_eq!(
            serde_json::from_str::<Value>(&text).unwrap(),
            recorded,
            "{name}"
        );
        assert_eq!(outcome(route_from_json(&text)), outcome(whole), "{name}");
    }
    // the two DECOUPLED and REGULATED_PURSUIT recordings refuse either way
    assert_eq!(built, routes.len() - 2);
}

/// a config blob for a swerve robot with the slow-pick bench robot's
/// hardware: SDS MK4i L2 with one Kraken X60 FOC per module at 60 A, 55 kg,
/// a 0.7 m frame with 0.05 m bumpers, as the Python binding reads it
fn bench_config() -> Value {
    json!({
        "schema": ROUTE_CONFIG_SCHEMA,
        "route": route_block(&bench_block()),
        "constraints": [4.571056096067638, 10.791000000000002, 10.791000000000002, 0.0, 0.0, 0.0, 0.0, 0.0],
        "angular": [0.0, 0.0],
        "drivetrain": "swerve",
        "physics": {
            "speedMps": 4.571056096067638,
            "wheelCof": 1.1,
            "massKg": 55.0,
            "groups": [{
                "radius": 0.0508,
                "wheels": 4,
                "current": 60.0,
                "count": 1,
                "motor": {
                    "nominalVoltage": 12.0,
                    "stallTorque": 63.247499999999995,
                    "stallCurrent": 483.0,
                    "freeCurrent": 2.0,
                    "freeSpeed": 89.98141921392988
                }
            }]
        },
        "wheelOffsets": [[0.3, 0.3], [0.3, -0.3], [-0.3, 0.3], [-0.3, -0.3]],
        "frame": [0.7, 0.7],
        "bumpers": [0.05, 0.05, 0.05, 0.05]
    })
}

/// the `config` block the Python binding wrote for the bench robot's routes
/// (robotpy 2026, release 1.0.0-rc.1.post15, 2026-10-28)
fn bench_block() -> Value {
    json!({
        "robotRadiusM": 0.565685424949238,
        "obstacleMarginM": 0.1,
        "gains": [8.0, 0.0, 0.0, 6.0, 0.0, 0.0],
        "replan": {"enabled": true, "trackingErrorThresholdM": 0.2262741699796952,
                   "minIntervalS": 0.1, "blendDurationS": 0.25, "asyncReplan": false},
        "translationTolM": 0.05,
        "rotationTolRad": 0.05235987755982989,
        "preplanAhead": 2,
        "maxAngularVelocityRadS": 10.774082542378444,
        "followerLatencyS": 0.02019294159043912,
        "outputAngularAccelerationRadS2": 42.92093967628521,
        "footprint": [[0.39999999999999997, -0.39999999999999997],
                      [0.39999999999999997, 0.39999999999999997],
                      [-0.39999999999999997, 0.39999999999999997],
                      [-0.39999999999999997, -0.39999999999999997]],
        "footprintPlainCircle": false
    })
}

/// one bench auto as the Python binding serialized it: legs from `start`
/// through `targets`, smooth junctions, each leg at the limits it wrote
fn bench_route(start: [f64; 3], legs: &[([f64; 2], [f64; 6])]) -> Value {
    let segments: Vec<Value> = legs
        .iter()
        .enumerate()
        .map(|(i, (target, limits))| {
            let mut leg = json!({
                "target": target,
                "constraints": limits,
                "rotation": {"startHeadingRad": 0.0, "faceTravel": false, "freeHeading": true,
                             "keyframes": []},
                "runBefore": [], "runDuring": [], "runAfter": [], "triggers": [],
                "hasUntil": false, "followBase": "TRAJECTORY", "followScalar": 0.0,
                "curveStyle": "SMOOTH"
            });
            if i > 0 {
                leg["junction"] = json!({"type": "smooth", "fraction": 1.0});
            }
            leg
        })
        .collect();
    json!({
        "schema": "tempo.sequencing-route/v1",
        "route": "runtime",
        "startPose": start,
        "originAlliance": "BLUE",
        "config": bench_block(),
        "avoidZoneMask": "0",
        "segments": segments
    })
}

const FULL: [f64; 6] = [
    4.571056096067638,
    10.791000000000002,
    10.791000000000002,
    0.0,
    0.0,
    0.0,
];

/// the bench robot's autos: `Hub Rush`, `Long Way`, and the long way at
/// CAREFUL, HALF and CRAWL, with the speed level of each leg
fn bench_autos() -> Vec<(&'static str, Value, Vec<u8>)> {
    vec![
        (
            "hubRush",
            bench_route([1.6, 6.5, 0.0], &[([3.3, 4.0], FULL), ([2.0, 5.5], FULL)]),
            vec![0, 0],
        ),
        (
            "longWay",
            bench_route(
                [1.6, 1.0, 0.0],
                &[([5.0, 1.0], FULL), ([6.5, 4.0], FULL), ([3.0, 7.0], FULL)],
            ),
            vec![0, 0, 0],
        ),
        (
            "mixed",
            bench_route(
                [1.6, 1.0, 0.0],
                &[
                    (
                        [5.0, 1.0],
                        [
                            4.342503291264256,
                            9.504686173121645,
                            9.711900000000002,
                            0.0,
                            0.0,
                            0.0,
                        ],
                    ),
                    (
                        [6.5, 4.0],
                        [
                            2.285528048033819,
                            5.395500000000001,
                            5.395500000000001,
                            0.0,
                            0.0,
                            0.0,
                        ],
                    ),
                    (
                        [3.0, 7.0],
                        [
                            1.1427640240169095,
                            2.6977500000000005,
                            2.6977500000000005,
                            0.0,
                            0.0,
                            0.0,
                        ],
                    ),
                ],
            ),
            vec![1, 2, 3],
        ),
    ]
}

/// `route` as an authored route whose legs run at `levels`
fn leveled(route: &Value, levels: &[u8]) -> Value {
    let mut authored = split(route).0;
    for (leg, level) in authored["segments"]
        .as_array_mut()
        .unwrap()
        .iter_mut()
        .zip(levels)
    {
        leg["constraints"] = json!({"level": level});
    }
    authored
}

#[test]
fn the_python_bench_routes_come_back_from_their_levels() {
    let config = ResolvedConfig::from_json(&bench_config().to_string()).expect("config");
    let drive = queried_drive(&bench_config()).expect("the bench robot has a motor model");
    for (name, mut route, levels) in bench_autos() {
        route["config"]["driveAcceleration"] = drive.clone();
        let template =
            RouteTemplate::from_json(&leveled(&route, &levels).to_string()).expect("template");
        let text = route_json(&template, &config).expect("route json");
        let mut route = route;
        if let Some(module) = config.module_speed() {
            route["config"]["moduleSpeed"] = tempo_core::auto_runtime::module_speed_json(module);
        }
        if let Some(ceilings) = config.command_ceilings() {
            route["config"]["commandCeilings"] =
                tempo_core::auto_runtime::command_ceilings_json(ceilings);
        }
        assert_eq!(
            serde_json::from_str::<Value>(&text).unwrap(),
            route,
            "{name}"
        );
        assert_eq!(
            outcome(resolve(&template, &config, None, None).map_err(|p| p.message)),
            outcome(route_from_json(&route.to_string())),
            "{name}"
        );
    }
}

/// a configuration's levels as a binding works them out through the `drive`
/// and `speed` queries (Python `Speed.of`)
/// the drive acceleration curve a configuration's motor groups give at full
/// current, summed from each group's `drive` query: none where a group states
/// its net torque or the blob has no physics
fn queried_drive(config: &Value) -> Option<Value> {
    let physics = &config["physics"];
    if physics.is_null() {
        return None;
    }
    let speed = physics["speedMps"].as_f64().unwrap();
    let mass = physics["massKg"].as_f64().unwrap();
    let mut curve = [0.0; 3];
    for group in physics["groups"].as_array().unwrap() {
        group.get("motor")?;
        let mut request = json!({
            "op": "drive", "group": "", "current": group["current"],
            "count": group["count"], "speed": speed,
            "radius": group["radius"], "fraction": 1.0, "motor": group["motor"]
        });
        for key in ["stallSample", "speedSample"] {
            if let Some(sample) = group.get(key) {
                request[key] = sample.clone();
            }
        }
        let model = query(request);
        let per_torque =
            group["wheels"].as_f64().unwrap_or(1.0) / group["radius"].as_f64().unwrap() / mass;
        for (term, key) in curve
            .iter_mut()
            .zip(["netTorque", "torqueFade", "voltageTorqueSlope"])
        {
            *term += model[key].as_f64().unwrap() * per_torque;
        }
    }
    (curve[0] > 0.0 && curve[2] > 0.0 && speed > 0.0).then(|| {
        json!({
            "restMps2": curve[0], "currentSlope": curve[1],
            "voltageSlope": curve[2], "topMps": speed
        })
    })
}

/// the acceleration curve routes plan along: the model's, or, where FULL's
/// speed or acceleration was stated above the model's estimate, simple
/// physics with no loss: the current limit's force from rest, falling with
/// back EMF from the 12 V stall force to zero at the free speed
fn queried_planning_drive(config: &Value) -> Option<Value> {
    let model = queried_drive(config)?;
    let physics = &config["physics"];
    let speed = physics["speedMps"].as_f64().unwrap();
    let mass = physics["massKg"].as_f64().unwrap();
    let grip = physics["wheelCof"].as_f64().unwrap() * 9.81;
    let full = queried_levels(config).remove(0).ok()?;
    let mut net = 0.0;
    let mut stall = 0.0;
    for group in physics["groups"].as_array().unwrap() {
        let radius = group["radius"].as_f64().unwrap();
        let wheels = group["wheels"].as_f64().unwrap_or(1.0);
        let motor = &group["motor"];
        let mut request = json!({
            "op": "drive", "group": "", "current": group["current"],
            "count": group["count"], "speed": speed, "radius": radius,
            "fraction": 1.0, "motor": motor
        });
        for key in ["stallSample", "speedSample"] {
            if let Some(sample) = group.get(key) {
                request[key] = sample.clone();
            }
        }
        net += query(request)["netTorque"].as_f64().unwrap() / radius * wheels;
        let current = group
            .get("stallSample")
            .and_then(Value::as_f64)
            .unwrap_or(
                12.0 * motor["stallCurrent"].as_f64().unwrap()
                    / motor["nominalVoltage"].as_f64().unwrap(),
            )
            .max(0.0);
        let torque = current
            * (motor["stallTorque"].as_f64().unwrap() / motor["stallCurrent"].as_f64().unwrap())
            * group["count"].as_f64().unwrap();
        stall += torque / radius * wheels;
    }
    let above = full[0] > speed * (1.0 + 1e-9) || full[1] > (net / mass).min(grip) * (1.0 + 1e-9);
    if !above {
        return Some(model);
    }
    let ceilings = queried_ceilings(config);
    let mut rest = 0.0;
    for group in physics["groups"].as_array().unwrap() {
        let radius = group["radius"].as_f64().unwrap();
        let mut request = json!({
            "op": "drive", "group": "", "current": group["current"],
            "count": group["count"], "speed": speed, "radius": radius,
            "fraction": 1.0, "motor": group["motor"]
        });
        for key in ["stallSample", "speedSample"] {
            if let Some(sample) = group.get(key) {
                request[key] = sample.clone();
            }
        }
        rest += query(request)["grossTorque"].as_f64().unwrap() / radius
            * group["wheels"].as_f64().unwrap_or(1.0);
    }
    Some(json!({
        "restMps2": rest / mass, "currentSlope": 0.0,
        "voltageSlope": stall / mass / ceilings[0], "topMps": ceilings[0]
    }))
}

fn queried_levels(config: &Value) -> Vec<Result<[f64; 8], String>> {
    let ceilings = queried_ceilings(config);
    queried_levels_under(&within_queried_ceilings(config), ceilings)
}

/// the drivetrain's velocity, acceleration and centripetal ceilings from
/// simple physics as the queries give them: the slowest group's motor free
/// speed at the wheel (the 12 V speed where that is faster), the force at
/// the current limit from rest over the mass within grip, and grip; infinite
/// without a drive model
fn queried_ceilings(config: &Value) -> [f64; 3] {
    let physics = &config["physics"];
    if physics.is_null() {
        return [f64::INFINITY; 3];
    }
    let speed = physics["speedMps"].as_f64().unwrap();
    let (mut free, mut force) = (f64::INFINITY, 0.0);
    for group in physics["groups"].as_array().unwrap() {
        let radius = group["radius"].as_f64().unwrap();
        let torque = match group.get("netTorque") {
            Some(net) => net[0].as_f64().unwrap(),
            None => {
                free = free.min(group["motor"]["freeSpeed"].as_f64().unwrap() * radius);
                let mut request = json!({
                    "op": "drive", "group": "", "current": group["current"],
                    "count": group["count"], "speed": speed, "radius": radius,
                    "fraction": 1.0, "motor": group["motor"]
                });
                for key in ["stallSample", "speedSample"] {
                    if let Some(sample) = group.get(key) {
                        request[key] = sample.clone();
                    }
                }
                query(request)["grossTorque"].as_f64().unwrap()
            }
        };
        force += torque / radius * group["wheels"].as_f64().unwrap_or(1.0);
    }
    let grip = physics["wheelCof"].as_f64().unwrap() * 9.81;
    let mass = physics["massKg"].as_f64().unwrap();
    [free.max(speed), (force / mass).min(grip), grip]
}

/// the drivetrain's turn rate and angular acceleration ceilings as the
/// queries give them, from the linear ceilings; none for a differential drive
fn queried_angular_ceilings(config: &Value) -> Option<[f64; 2]> {
    let linear = queried_ceilings(config);
    if config["drivetrain"] == "differential" || !linear[0].is_finite() {
        return None;
    }
    let mut physical = config.clone();
    physical["constraints"] = json!([linear[0], linear[1], linear[2], 0.0, 0.0, 0.0, 0.0, 0.0]);
    physical["angular"] = json!([0.0, 0.0]);
    let full = queried_levels_under(&physical, linear).remove(0).ok()?;
    physical["constraints"] = json!(full);
    queried_angular_as_stated(&physical).ok()
}

/// `config` with a stated angular cap above the drivetrain's ceiling, an
/// infinite one included, and a finite angular limit in its constraints
/// above it lowered to it, as the core lowers them
fn within_queried_ceilings(config: &Value) -> Value {
    let Some(ceilings) = queried_angular_ceilings(config) else {
        return config.clone();
    };
    let mut out = config.clone();
    for (i, ceiling) in ceilings.into_iter().enumerate() {
        let stated = match &config["angular"][i] {
            Value::String(text) if text == "inf" => f64::INFINITY,
            value => value.as_f64().unwrap_or(0.0),
        };
        if stated > ceiling {
            out["angular"][i] = json!(ceiling);
        }
        let limit = config["constraints"][6 + i].as_f64().unwrap_or(0.0);
        if limit.is_finite() && limit > ceiling {
            out["constraints"][6 + i] = json!(ceiling);
        }
    }
    out
}

fn queried_levels_under(config: &Value, ceilings: [f64; 3]) -> Vec<Result<[f64; 8], String>> {
    (0..4u64)
        .map(|level| {
            let fraction = if level == 1 { 0.85 } else { 1.0 };
            let physics = &config["physics"];
            let physics = if physics.is_null() {
                Value::Null
            } else {
                let speed = physics["speedMps"].clone();
                let mut force = 0.0;
                for group in physics["groups"].as_array().unwrap() {
                    let torque = match group.get("netTorque") {
                        Some(net) => net[if fraction == 1.0 { 0 } else { 1 }].as_f64().unwrap(),
                        None => {
                            let mut request = json!({
                                "op": "drive", "group": "", "current": group["current"],
                                "count": group["count"], "speed": speed,
                                "radius": group["radius"], "fraction": fraction,
                                "motor": group["motor"]
                            });
                            for key in ["stallSample", "speedSample"] {
                                if let Some(sample) = group.get(key) {
                                    request[key] = sample.clone();
                                }
                            }
                            query(request)["netTorque"].as_f64().unwrap()
                        }
                    };
                    force += torque / group["radius"].as_f64().unwrap()
                        * group["wheels"].as_f64().unwrap_or(1.0);
                }
                json!([
                    speed,
                    force,
                    physics["wheelCof"].as_f64().unwrap() * 9.81,
                    physics["massKg"]
                ])
            };
            let answer = query(json!({
                "op": "speed", "level": level, "constraints": config["constraints"],
                "physics": physics, "ceilings": ceilings,
                "angular": if level >= 2 { config["angular"].clone() } else { Value::Null }
            }));
            match answer.get("limits") {
                Some(limits) => Ok(std::array::from_fn(|i| limits[i].as_f64().unwrap())),
                None => Err(answer["problems"][0]["message"]
                    .as_str()
                    .unwrap()
                    .to_string()),
            }
        })
        .collect()
}

/// a configuration's angular caps as a binding works them out through the
/// `radius`, `angularCaps`, `angularAcceleration` and `effectiveAngular`
/// queries (Python `_angular_defaults`)
fn queried_angular(config: &Value) -> Result<[f64; 2], String> {
    queried_angular_as_stated(&within_queried_ceilings(config))
}

fn queried_angular_as_stated(config: &Value) -> Result<[f64; 2], String> {
    let kind = config["drivetrain"].as_str().unwrap();
    let derived = if kind == "differential" {
        [0.0, 0.0]
    } else {
        let full = queried_levels_under(config, queried_ceilings(config)).remove(0)?;
        let block = &config["route"];
        let vertices = block.get("footprint").cloned().unwrap_or(json!([]));
        let stated_mecanum = block["mecanum"]["turnRadiusM"].clone();
        let offsets = config.get("wheelOffsets").cloned().unwrap_or(json!([]));
        let radius = if kind == "mecanum" {
            query(
                json!({"op": "radius", "kind": "mecanum", "vertices": vertices,
                         "mecanumTurnRadius": stated_mecanum, "robotRadius": block["robotRadiusM"]}),
            )
        } else {
            query(
                json!({"op": "radius", "kind": "swerve", "moduleOffsets": offsets,
                         "robotRadius": block["robotRadiusM"]}),
            )
        };
        let velocity = query(json!({"op": "angularCaps", "radius": radius,
                                    "velocity": full[0], "acceleration": 0.0}))[0]
            .as_f64()
            .unwrap();
        let acceleration = query(json!({
            "op": "angularAcceleration", "kind": kind, "moduleOffsets": offsets,
            "vertices": vertices, "frame": config.get("frame").cloned().unwrap_or(Value::Null),
            "bumpers": config.get("bumpers").cloned().unwrap_or(Value::Null),
            "mecanumTurnRadius": stated_mecanum, "robotRadius": block["robotRadiusM"],
            "acceleration": full[1]
        }))
        .as_f64()
        .unwrap();
        [velocity, acceleration]
    };
    Ok(std::array::from_fn(|i| {
        query(
            json!({"op": "effectiveAngular", "stated": config["angular"][i],
                     "derived": derived[i]}),
        )
        .as_f64()
        .unwrap()
    }))
}

fn base_block() -> Value {
    json!({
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
    })
}

fn kraken(current: f64, count: f64, radius: f64, wheels: f64) -> Value {
    json!({
        "radius": radius, "wheels": wheels, "current": current, "count": count,
        "motor": {"nominalVoltage": 12.0, "stallTorque": 63.247499999999995,
                  "stallCurrent": 483.0, "freeCurrent": 2.0, "freeSpeed": 89.98141921392988}
    })
}

/// configurations across the drivetrains and drive models a binding writes
fn configurations() -> Vec<(&'static str, Value)> {
    let config = |drivetrain: &str, physics: Value, extra: Value| {
        let mut config = json!({
            "schema": ROUTE_CONFIG_SCHEMA,
            "route": base_block(),
            "constraints": [4.5, 9.0, 8.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            "angular": [0.0, 0.0],
            "drivetrain": drivetrain,
            "physics": physics,
        });
        for (key, value) in extra.as_object().unwrap() {
            config[key] = value.clone();
        }
        config
    };
    let swerve_physics = json!({"speedMps": 4.5, "wheelCof": 1.2, "massKg": 60.0,
                                "groups": [kraken(60.0, 1.0, 0.0508, 4.0)]});
    let offsets = json!([[0.3, 0.25], [0.3, -0.25], [-0.3, 0.25], [-0.3, -0.25]]);
    let mut mecanum = config(
        "mecanum",
        json!({"speedMps": 6.6, "wheelCof": 1.0, "massKg": 50.0,
               "groups": [kraken(40.0, 1.0, 0.0762, 4.0)]}),
        json!({"wheelOffsets": offsets, "angular": ["inf", 4.0]}),
    );
    mecanum["route"]["mecanum"] =
        json!({"strafeEfficiency": 0.8, "mecanumMargin": 0.0, "turnRadiusM": 0.55});
    vec![
        (
            "swerve",
            config(
                "swerve",
                swerve_physics.clone(),
                json!({"wheelOffsets": offsets, "frame": [0.7, 0.6],
                       "bumpers": [0.08, 0.08, 0.06, 0.06]}),
            ),
        ),
        (
            "swerveStated",
            config(
                "swerve",
                swerve_physics,
                json!({"wheelOffsets": offsets, "angular": [5.0, 0.0],
                       "constraints": [4.5, 9.0, 8.0, 0.0, 0.0, 0.0, 0.0, 12.0]}),
            ),
        ),
        (
            "swerveWithoutOffsets",
            config(
                "swerve",
                json!({"speedMps": 4.5, "wheelCof": 1.2, "massKg": 60.0,
                       "groups": [kraken(60.0, 1.0, 0.0508, 4.0)]}),
                json!({}),
            ),
        ),
        ("mecanum", mecanum),
        (
            "differential",
            config(
                "differential",
                json!({"speedMps": 6.5, "wheelCof": 1.0, "massKg": 50.0,
                       "groups": [kraken(50.0, 2.0, 0.0762, 1.0), kraken(45.0, 2.0, 0.0762, 1.0)]}),
                json!({"trackWidthM": 0.6, "angular": [6.0, 0.0]}),
            ),
        ),
        (
            "constraintsOnly",
            config(
                "swerve",
                Value::Null,
                json!({"angular": [3.0, 6.0], "wheelOffsets": offsets}),
            ),
        ),
        (
            "hostMotors",
            config(
                "swerve",
                json!({"speedMps": 4.0, "wheelCof": 1.1, "massKg": 55.0, "groups": [
                    {"radius": 0.0508, "wheels": 2, "current": 60.0, "count": 1,
                     "stallSample": 300.0, "speedSample": 12.5,
                     "motor": {"nominalVoltage": 12.0, "stallCurrent": 1.0, "stallTorque": 0.02,
                               "freeCurrent": 0.0, "freeSpeed": 1e100}},
                    {"radius": 0.0508, "wheels": 2, "netTorque": [1.9, 1.6]}
                ]}),
                json!({"wheelOffsets": offsets}),
            ),
        ),
        (
            "underpowered",
            config(
                "swerve",
                json!({"speedMps": 0.4, "wheelCof": 1.2, "massKg": 60.0,
                       "groups": [kraken(20.0, 1.0, 0.0508, 4.0)]}),
                json!({"wheelOffsets": offsets}),
            ),
        ),
        (
            "underpoweredDifferential",
            config(
                "differential",
                json!({"speedMps": 0.3, "wheelCof": 1.0, "massKg": 50.0,
                       "groups": [kraken(20.0, 2.0, 0.0762, 1.0), kraken(20.0, 2.0, 0.0762, 1.0)]}),
                json!({"trackWidthM": 0.6}),
            ),
        ),
    ]
}

fn bits<const N: usize>(result: Result<[f64; N], String>) -> Result<[u64; N], String> {
    result.map(|values| values.map(f64::to_bits))
}

#[test]
fn levels_and_angular_caps_resolve_as_the_queries_give_them() {
    for (name, config) in configurations() {
        if !name.starts_with("underpowered") {
            assert!(queried_levels(&config).iter().all(Result::is_ok), "{name}");
        }
        let resolved = ResolvedConfig::from_json(&config.to_string())
            .unwrap_or_else(|e| panic!("{name}: {e}"));
        for (level, expected) in queried_levels(&config).into_iter().enumerate() {
            assert_eq!(
                bits(resolved.speed(level as u8).map_err(str::to_string)),
                bits(expected),
                "{name} level {level}"
            );
        }
        assert_eq!(
            bits(resolved.angular().map_err(str::to_string)),
            bits(queried_angular(&config)),
            "{name}"
        );
    }
    // the speed query refuses a drive that cannot overcome its losses
    let underpowered = ResolvedConfig::from_json(
        &configurations()
            .into_iter()
            .find(|(n, _)| *n == "underpowered")
            .unwrap()
            .1
            .to_string(),
    )
    .unwrap();
    assert_eq!(
        underpowered.speed(0),
        Err("Drive current budget cannot overcome calibrated drivetrain losses at 12 V")
    );
}

/// an authored route through every level, one leg at stated limits, a
/// differential or holonomic leg as `differential` says, and a crossing
/// whose cap the configuration names
fn authored_route(differential: bool, language: &str) -> Value {
    let base = if differential {
        "DIFFERENTIAL"
    } else {
        "TRAJECTORY"
    };
    let leg = |target: [f64; 2], constraints: Value| {
        json!({
            "target": target,
            "constraints": constraints,
            "rotation": {"startHeadingRad": 0.0, "faceTravel": differential, "keyframes": []},
            "runBefore": [], "runDuring": [], "runAfter": [], "triggers": [],
            "junction": {"type": "smooth", "fraction": 0.5},
            "hasUntil": false, "followBase": base, "followScalar": 0.0, "curveStyle": "SMOOTH"
        })
    };
    let mut legs = vec![
        leg([2.0, 1.0], json!({"level": 0})),
        leg([3.0, 2.0], json!({"level": 1})),
        leg([4.0, 2.0], json!({"level": 2})),
        leg([5.0, 3.0], json!({"level": 3})),
        leg([6.0, 3.0], json!([2.0, 3.0, 4.0, 0.0, 0.0, 0.0, 1.5, 0.0])),
    ];
    legs[0].as_object_mut().unwrap().remove("junction");
    legs[2]["crossings"] = json!([{"id": "bump", "allowanceM": 0.1},
                                  {"id": "ramp", "allowanceM": 0.2},
                                  {"id": "bump", "allowanceM": 0.1, "capMps": 0.7}]);
    if differential {
        legs[4]["followTrackM"] = json!(0.55);
    }
    json!({
        "schema": AUTHORED_ROUTE_SCHEMA,
        "route": "levels",
        "language": language,
        "startPose": [1.0, 1.0, 0.0],
        "originAlliance": "RED",
        "preplanAhead": 3,
        "avoidZoneMask": "5",
        "segments": legs
    })
}

/// the serialized route a binding writes for `authored` under `config`, from
/// the queried levels and caps
fn serialized_by_queries(authored: &Value, config: &Value) -> Value {
    let levels = queried_levels(config);
    let caps = queried_angular(config).unwrap();
    let mut block = config["route"].clone();
    block["preplanAhead"] = authored["preplanAhead"].clone();
    block["maxAngularVelocityRadS"] = json!(caps[0]);
    if let Some(drive) = queried_planning_drive(config) {
        block["driveAcceleration"] = drive;
    }
    if caps[1] > 0.0 {
        block["outputAngularAccelerationRadS2"] = json!(caps[1]);
    }
    if let Some(module) = ResolvedConfig::from_json(&config.to_string())
        .unwrap()
        .module_speed()
    {
        block["moduleSpeed"] = tempo_core::auto_runtime::module_speed_json(module);
    }
    if let Some(ceilings) = ResolvedConfig::from_json(&config.to_string())
        .unwrap()
        .command_ceilings()
    {
        block["commandCeilings"] = tempo_core::auto_runtime::command_ceilings_json(ceilings);
    }
    let mut route = authored.clone();
    let fields = route.as_object_mut().unwrap();
    fields.remove("preplanAhead");
    fields.remove("language");
    fields.insert("schema".into(), "tempo.sequencing-route/v1".into());
    fields.insert("config".into(), block);
    let caps_by_id = config.get("terrainCaps").cloned().unwrap_or(json!({}));
    for leg in route["segments"].as_array_mut().unwrap() {
        if let Some(level) = leg["constraints"]["level"].as_u64() {
            let limits = levels[level as usize].clone().unwrap();
            let count = if limits[6] != 0.0 || limits[7] != 0.0 {
                8
            } else {
                6
            };
            leg["constraints"] = json!(limits[..count]);
        }
        // a leg's translational limits only lower FULL's
        if let Ok(full) = &levels[0] {
            for (i, ceiling) in full.iter().take(3).enumerate() {
                if leg["constraints"][i].as_f64().unwrap() > *ceiling {
                    leg["constraints"][i] = json!(ceiling);
                }
            }
        }
        if leg["followBase"] == "DIFFERENTIAL" && leg.get("followTrackM").is_none() {
            leg["followTrackM"] = config["trackWidthM"].clone();
        }
        if let Some(crossings) = leg.get_mut("crossings").and_then(Value::as_array_mut) {
            for crossing in crossings {
                if crossing.get("capMps").is_none() {
                    if let Some(cap) = caps_by_id[crossing["id"].as_str().unwrap()].as_f64() {
                        if cap.is_finite() && cap > 0.0 {
                            crossing["capMps"] = json!(cap);
                        }
                    }
                }
            }
        }
    }
    route
}

#[test]
fn leveled_routes_resolve_as_a_binding_serializes_them() {
    for (name, mut config) in configurations() {
        if name.starts_with("underpowered") {
            continue;
        }
        config["terrainCaps"] = json!({"bump": 1.5, "ramp": "inf"});
        let differential = config["drivetrain"] == "differential";
        let authored = authored_route(differential, "java");
        let expected = serialized_by_queries(&authored, &config);
        let resolved_config = ResolvedConfig::from_json(&config.to_string()).unwrap();
        let template = RouteTemplate::from_json(&authored.to_string()).unwrap();
        assert_eq!(
            serde_json::from_str::<Value>(&route_json(&template, &resolved_config).unwrap())
                .unwrap(),
            expected,
            "{name}"
        );
        assert_eq!(
            outcome(resolve(&template, &resolved_config, None, None).map_err(|p| p.message)),
            outcome(route_from_json(&expected.to_string())),
            "{name}"
        );
        let crossings = &expected["segments"][2]["crossings"];
        assert_eq!(crossings[0]["capMps"], json!(1.5), "{name}");
        assert!(crossings[1].get("capMps").is_none(), "{name}");
        assert_eq!(crossings[2]["capMps"], json!(0.7), "{name}");
    }
}

/// `startFromLive` marks a route whose start a binding read from the robot's
/// pose. It travels from the authored route into the serialized one and into
/// the runtime's configuration, is false where absent, and refuses anything
/// but a boolean in either form.
#[test]
fn a_start_from_the_robots_pose_reaches_the_runtime_configuration() {
    let (_, config) = configurations().into_iter().next().unwrap();
    let resolved_config = ResolvedConfig::from_json(&config.to_string()).unwrap();
    for flag in [None, Some(false), Some(true)] {
        let mut authored = authored_route(false, "java");
        if let Some(flag) = flag {
            authored["startFromLive"] = json!(flag);
        }
        let template = RouteTemplate::from_json(&authored.to_string()).unwrap();
        let (runtime, _, _) = resolve(&template, &resolved_config, None, None).unwrap();
        assert_eq!(runtime.start_from_live, flag == Some(true), "{flag:?}");
        let text = route_json(&template, &resolved_config).unwrap();
        let (whole, _, _) = route_from_json(&text).unwrap();
        assert_eq!(whole.start_from_live, flag == Some(true), "{flag:?}");
    }
    let mut authored = authored_route(false, "java");
    authored["startFromLive"] = json!(1);
    assert_eq!(
        RouteTemplate::from_json(&authored.to_string()).unwrap_err(),
        "startFromLive: expected true or false"
    );
    authored["startFromLive"] = json!(true);
    let template = RouteTemplate::from_json(&authored.to_string()).unwrap();
    let mut whole: Value =
        serde_json::from_str(&route_json(&template, &resolved_config).unwrap()).unwrap();
    whole["startFromLive"] = json!("yes");
    assert_eq!(
        route_from_json(&whole.to_string()).unwrap_err(),
        "startFromLive: expected true or false"
    );
}

#[test]
fn a_level_the_drive_cannot_give_refuses_where_it_is_read() {
    let configs = configurations();
    let underpowered = &configs
        .iter()
        .find(|(n, _)| *n == "underpowered")
        .unwrap()
        .1;
    let speed_problem = query(json!({
        "op": "speed", "level": 0, "constraints": underpowered["constraints"],
        "physics": [0.4, 0.0, 11.772, 60.0], "angular": null
    }));
    let text = speed_problem["problems"][0]["message"].as_str().unwrap();
    assert_eq!(speed_problem["problems"][0]["code"], "argument");

    // the configuration reads; every level and the default caps refuse
    let config = ResolvedConfig::from_json(&underpowered.to_string()).expect("config reads");
    for level in 0..4 {
        assert_eq!(config.speed(level), Err(text));
    }
    assert_eq!(config.angular(), Err(text));
    // a leveled route refuses with the argument code; so does one at stated
    // limits, whose angular caps need Speed.FULL, as a binding's serializer
    // asked for them
    for constraints in [json!({"level": 2}), json!([1.0, 1.0, 1.0, 0.0, 0.0, 0.0])] {
        let mut authored = authored_route(false, "python");
        authored["segments"] = json!([authored["segments"][0].clone()]);
        authored["segments"][0]["constraints"] = constraints;
        let template = RouteTemplate::from_json(&authored.to_string()).unwrap();
        let problem = resolve(&template, &config, None, None).unwrap_err();
        assert_eq!(problem.code, Some("argument"));
        assert_eq!(problem.message, text);
    }
    // a differential drive takes no default caps, so stated limits still build
    let differential = &configs
        .iter()
        .find(|(n, _)| *n == "underpoweredDifferential")
        .unwrap()
        .1;
    let config = ResolvedConfig::from_json(&differential.to_string()).unwrap();
    assert_eq!(config.speed(0), Err(text));
    assert_eq!(config.angular(), Ok([0.0, 0.0]));
    let mut authored = authored_route(true, "cpp");
    authored["segments"] = json!([authored["segments"][4].clone()]);
    authored["segments"][0]
        .as_object_mut()
        .unwrap()
        .remove("junction");
    let template = RouteTemplate::from_json(&authored.to_string()).unwrap();
    assert!(resolve(&template, &config, None, None).is_ok());
}

#[test]
fn a_differential_leg_without_a_track_width_refuses_in_its_language() {
    let configs = configurations();
    let mut config = configs
        .iter()
        .find(|(n, _)| *n == "differential")
        .unwrap()
        .1
        .clone();
    config["trackWidthM"] = json!(0.0);
    let config = ResolvedConfig::from_json(&config.to_string()).unwrap();
    for language in ["java", "python", "cpp"] {
        let template =
            RouteTemplate::from_json(&authored_route(true, language).to_string()).unwrap();
        let problem = resolve(&template, &config, None, None).unwrap_err();
        let expected = query(json!({
            "op": "route", "language": language,
            "start": [1.0, 1.0, 0.0], "trackM": 0.0,
            "legs": [{"differential": true, "trackM": 0.0,
                      "rotation": {"startHeadingRad": 0.0, "faceTravel": true, "keyframes": []}}]
        }));
        let refusal = expected["problems"]
            .as_array()
            .unwrap()
            .iter()
            .find(|p| p["code"] == "missing_track_width")
            .unwrap_or_else(|| panic!("{language}: {expected}"));
        assert_eq!(problem.code, Some("missing_track_width"), "{language}");
        assert_eq!(problem.message, refusal["message"], "{language}");
    }
}

#[test]
fn malformed_blobs_and_templates_refuse() {
    let config = |patch: Value| {
        let mut config = configurations().remove(0).1;
        for (key, value) in patch.as_object().unwrap() {
            config[key] = value.clone();
        }
        ResolvedConfig::from_json(&config.to_string()).map(|_| ())
    };
    assert_eq!(config(json!({})), Ok(()));
    assert_eq!(
        config(json!({"schema": "tempo.sequencing-route/v1"})),
        Err("schema: expected \"tempo.route-config/v1\"".into())
    );
    assert_eq!(
        config(json!({"drivetrain": "tank"})),
        Err("drivetrain: expected \"swerve\", \"mecanum\" or \"differential\"".into())
    );
    assert_eq!(
        config(json!({"constraints": [1.0]})),
        Err("constraints: expected 8 numbers".into())
    );
    let mut block = base_block();
    block["preplanAhead"] = json!(2);
    assert_eq!(
        config(json!({"route": block})),
        Err(
            "route.preplanAhead: is a route's; it travels in its tempo.authored-route/v1 blob"
                .into()
        )
    );
    let mut block = base_block();
    block["maxAngularVelocityRadS"] = json!(4.0);
    assert_eq!(
        config(json!({"route": block})),
        Err("route.maxAngularVelocityRadS: comes from the angular caps".into())
    );
    let mut block = base_block();
    block["gains"] = json!([1.0]);
    assert_eq!(
        config(json!({"route": block})),
        Err("config.gains: expected 6 values".into())
    );

    let template = |patch: &dyn Fn(&mut Value)| {
        let mut route = authored_route(false, "java");
        patch(&mut route);
        RouteTemplate::from_json(&route.to_string()).map(|_| ())
    };
    assert_eq!(template(&|_| {}), Ok(()));
    assert_eq!(
        template(&|r| r["config"] = json!({})),
        Err(
            "config: an authored route carries no configuration; it travels in a \
             tempo.route-config/v1 blob"
                .into()
        )
    );
    assert_eq!(
        template(&|r| r["language"] = json!("rust")),
        Err("unknown authoring language".into())
    );
    assert_eq!(
        template(&|r| r["segments"][1]["constraints"] = json!({"level": 4})),
        Err("segments[1].constraints.level: expected a speed level from 0 to 3".into())
    );
    assert_eq!(
        template(&|r| r["segments"][1]["constraints"] = json!({"level": 1, "share": 0.5})),
        Err("segments[1].constraints: unknown field 'share'".into())
    );
    assert_eq!(
        template(&|r| r
            .as_object_mut()
            .unwrap()
            .remove("preplanAhead")
            .map(|_| ())
            .unwrap()),
        Err("preplanAhead: expected a count".into())
    );
    // a serialized route reads no level
    let mut serialized = serialized_by_queries(
        &authored_route(false, "java"),
        &configurations().remove(0).1,
    );
    serialized["segments"][0]["constraints"] = json!({"level": 0});
    assert_eq!(
        route_from_json(&serialized.to_string()).map(|_| ()),
        Err("segments[0].constraints".into())
    );
}

#[test]
fn configurations_and_templates_may_be_shared_between_threads() {
    fn shared<T: Send + Sync>() {}
    shared::<ResolvedConfig>();
    shared::<RouteTemplate>();
}

#[test]
fn a_terrain_without_its_own_cap_takes_the_default_and_a_track_must_be_a_number() {
    let mut swerve = configs_named("swerve");
    swerve["terrainCaps"] = json!({"bump": 1.5, "ramp": "inf"});
    swerve["terrainDefaultCapMps"] = json!(0.9);
    let config = ResolvedConfig::from_json(&swerve.to_string()).unwrap();
    // the Python binding's TerrainConfigs.cap_for: its own cap where it
    // is finite and positive, else the default
    assert_eq!(config.terrain_cap_mps("bump"), Some(1.5));
    assert_eq!(config.terrain_cap_mps("ramp"), Some(0.9));
    assert_eq!(config.terrain_cap_mps("pit"), Some(0.9));
    let template = RouteTemplate::from_json(&authored_route(false, "java").to_string()).unwrap();
    let route: Value = serde_json::from_str(&route_json(&template, &config).unwrap()).unwrap();
    let crossings = &route["segments"][2]["crossings"];
    assert_eq!(
        [
            &crossings[0]["capMps"],
            &crossings[1]["capMps"],
            &crossings[2]["capMps"]
        ],
        [&json!(1.5), &json!(0.9), &json!(0.7)]
    );
    swerve["terrainDefaultCapMps"] = json!("nan");
    let config = ResolvedConfig::from_json(&swerve.to_string()).unwrap();
    assert_eq!(config.terrain_cap_mps("ramp"), None);

    for track in [json!("nan"), json!("inf")] {
        let mut differential = configs_named("differential");
        differential["trackWidthM"] = track;
        let config = ResolvedConfig::from_json(&differential.to_string()).unwrap();
        let template = RouteTemplate::from_json(&authored_route(true, "java").to_string()).unwrap();
        let problem = resolve(&template, &config, None, None).unwrap_err();
        assert_eq!(problem.code, None);
        assert_eq!(
            problem.message,
            "segments[0].followTrackM: the configured track width is not a finite number"
        );
    }
}

#[test]
fn a_terrain_whose_cap_is_null_runs_uncapped_whatever_the_default() {
    let mut swerve = configs_named("swerve");
    swerve["terrainCaps"] = json!({"bump": null, "ramp": 1.5});
    swerve["terrainDefaultCapMps"] = json!(0.9);
    let config = ResolvedConfig::from_json(&swerve.to_string()).unwrap();
    // the Java binding's TerrainConfigs.capFor: a terrain's own entry
    // wins, and one that is not a finite positive cap leaves it uncapped
    assert_eq!(config.terrain_cap_mps("bump"), None);
    assert_eq!(config.terrain_cap_mps("ramp"), Some(1.5));
    assert_eq!(config.terrain_cap_mps("pit"), Some(0.9));
    let template = RouteTemplate::from_json(&authored_route(false, "java").to_string()).unwrap();
    let route: Value = serde_json::from_str(&route_json(&template, &config).unwrap()).unwrap();
    let crossings = &route["segments"][2]["crossings"];
    assert!(crossings[0].get("capMps").is_none(), "{crossings}");
    assert_eq!(crossings[1]["capMps"], json!(1.5));

    swerve["terrainCaps"] = json!({"bump": "nan", "ramp": 1.5});
    let defaulted = ResolvedConfig::from_json(&swerve.to_string()).unwrap();
    assert_eq!(defaulted.terrain_cap_mps("bump"), Some(0.9));
    assert!(!config.same_route(&defaulted));
    assert!(config.same_route(&config.clone()));
}

const PACK: &str = "[meta]\nname = \"RouteConfig\"\nyear = 2026\nversion = 1\n\
tempoVersion = \"^1.0\"\n[field]\nlengthM = 20.0\nwidthM = 20.0\norigin = \"alwaysBlue\"\n\
symmetry = \"rotational\"\nfieldCenterM = [10.0, 10.0]\n";

fn last_error() -> String {
    let error = tempo_last_error();
    assert!(!error.is_null());
    unsafe { std::ffi::CStr::from_ptr(error) }
        .to_string_lossy()
        .into_owned()
}

fn config_handle(config: &Value) -> *mut std::ffi::c_void {
    let text = config.to_string();
    unsafe { tempo_config_new_v1(text.as_ptr(), text.len() as u32) }
}

fn route_handle(route: &Value) -> *mut std::ffi::c_void {
    let text = route.to_string();
    unsafe { tempo_route_new_v1(text.as_ptr(), text.len() as u32) }
}

#[test]
fn the_route_config_entry_points_keep_the_abi_contract() {
    unsafe {
        let pack = tempo_load_pack(PACK.as_ptr(), PACK.len() as u32);
        assert!(!pack.is_null());
        let swerve = configurations().remove(0).1;
        let config = config_handle(&swerve);
        let route = route_handle(&authored_route(false, "java"));
        assert!(!config.is_null() && !route.is_null());

        // levels and caps through the boundary
        let mut limits = [f64::NAN; 8];
        assert_eq!(tempo_config_speed_v1(config, 2, limits.as_mut_ptr()), 0);
        assert_eq!(
            limits.map(f64::to_bits),
            queried_levels(&swerve)[2]
                .clone()
                .unwrap()
                .map(f64::to_bits)
        );
        assert_eq!(tempo_config_speed_v1(config, 4, limits.as_mut_ptr()), 1);
        assert_eq!(last_error(), "unknown speed preset");
        assert_eq!(tempo_config_speed_v1(config, 0, std::ptr::null_mut()), -1);
        let mut caps = [f64::NAN; 2];
        assert_eq!(tempo_config_angular_v1(config, caps.as_mut_ptr()), 0);
        assert_eq!(caps, queried_angular(&swerve).unwrap());
        assert_eq!(
            tempo_config_angular_v1(std::ptr::null(), caps.as_mut_ptr()),
            -1
        );

        // one value read twice resolves the same; another does not
        let again = config_handle(&swerve);
        let mut other = swerve.clone();
        other["route"]["gains"][0] = json!(3.5);
        let other = config_handle(&other);
        assert_eq!(tempo_config_same_route_v1(config, again), 1);
        assert_eq!(tempo_config_same_route_v1(config, other), 0);
        assert_eq!(tempo_config_same_route_v1(config, std::ptr::null()), -1);

        // the route text, measured first and then written
        let needed = tempo_route_json_v1(route, config, std::ptr::null_mut(), 0);
        assert!(needed > 0);
        let mut short = vec![0u8; needed as usize - 1];
        assert_eq!(
            tempo_route_json_v1(route, config, short.as_mut_ptr(), short.len() as u32),
            needed
        );
        assert!(
            short.iter().all(|&b| b == 0),
            "a short buffer stays unwritten"
        );
        let mut text = vec![0u8; needed as usize];
        assert_eq!(
            tempo_route_json_v1(route, config, text.as_mut_ptr(), text.len() as u32),
            needed
        );
        let resolved = ResolvedConfig::from_json(&swerve.to_string()).unwrap();
        let template =
            RouteTemplate::from_json(&authored_route(false, "java").to_string()).unwrap();
        assert_eq!(
            String::from_utf8(text.clone()).unwrap(),
            route_json(&template, &resolved).unwrap()
        );
        assert_eq!(
            tempo_route_json_v1(route, std::ptr::null(), std::ptr::null_mut(), 0),
            -1
        );

        // the runtime from the handles, and the one from the text
        let mut code = 9u8;
        let auto = tempo_auto_new_v2(pack, config, route, 1, 1, f64::NAN, &mut code);
        assert!(!auto.is_null(), "{}", last_error());
        assert_eq!(code, 0);
        let from_text = tempo_auto_new(pack, text.as_ptr(), text.len() as u32, 1);
        assert!(!from_text.is_null());
        tempo_auto_free(from_text);

        // the runtime keeps what it needs once the handles are gone
        tempo_config_free_v1(config);
        tempo_route_free_v1(route);
        assert!(tempo_auto_warm(auto) >= 0);
        tempo_auto_free(auto);
        tempo_config_free_v1(std::ptr::null_mut());
        tempo_route_free_v1(std::ptr::null_mut());

        // refusals: the core's carry code 0, an authoring refusal its code
        let route = route_handle(&authored_route(false, "java"));
        let config = config_handle(&swerve);
        let mut code = 9u8;
        assert!(tempo_auto_new_v2(pack, config, route, 0, 3, f64::NAN, &mut code).is_null());
        assert_eq!(
            (code, last_error().as_str()),
            (0, "invalid planning mode 3; expected 0-2")
        );
        assert!(tempo_auto_new_v2(pack, config, route, 0, 2, 0.5, &mut code).is_null());
        assert_eq!(
            (code, last_error().as_str()),
            (0, "config.planWaitS: expected seconds from 0 to 0.0015")
        );
        assert!(tempo_auto_new_v2(pack, config, route, 7, 0, f64::NAN, &mut code).is_null());
        assert_eq!(code, 0);
        assert!(
            tempo_auto_new_v2(pack, std::ptr::null(), route, 0, 0, f64::NAN, &mut code).is_null()
        );
        assert_eq!(
            (code, last_error().as_str()),
            (0, "config or route handle is null")
        );
        let underpowered = configs_named("underpowered");
        let weak = config_handle(&underpowered);
        assert!(tempo_auto_new_v2(pack, weak, route, 0, 0, f64::NAN, &mut code).is_null());
        assert_eq!(code, 5, "argument");
        assert_eq!(
            last_error(),
            "Drive current budget cannot overcome calibrated drivetrain losses at 12 V"
        );
        assert!(
            tempo_auto_new_v2(pack, weak, route, 0, 0, f64::NAN, std::ptr::null_mut()).is_null()
        );
        assert_eq!(tempo_config_speed_v1(weak, 1, limits.as_mut_ptr()), 1);
        assert_eq!(
            last_error(),
            "Drive current budget cannot overcome calibrated drivetrain losses at 12 V"
        );
        assert_eq!(
            tempo_route_json_v1(route, weak, std::ptr::null_mut(), 0),
            -1
        );
        let mut trackless = configs_named("differential");
        trackless["trackWidthM"] = json!(0.0);
        let trackless = config_handle(&trackless);
        let differential = route_handle(&authored_route(true, "python"));
        assert!(
            tempo_auto_new_v2(pack, trackless, differential, 0, 0, f64::NAN, &mut code).is_null()
        );
        assert_eq!(code, 3, "missing_track_width");

        // malformed blobs refuse with the reason in the error slot
        let bad = b"{\"schema\": \"tempo.route-config/v1\"}";
        assert!(tempo_config_new_v1(bad.as_ptr(), bad.len() as u32).is_null());
        assert_eq!(last_error(), "route: expected an object");
        assert!(tempo_config_new_v1(std::ptr::null(), 0).is_null());
        assert_eq!(last_error(), "route config json is null");
        let bad = b"{\"schema\": \"tempo.authored-route/v1\"}";
        assert!(tempo_route_new_v1(bad.as_ptr(), bad.len() as u32).is_null());
        assert_eq!(last_error(), "startPose: expected an array");
        let bad = [0xffu8, 0xfe];
        assert!(tempo_route_new_v1(bad.as_ptr(), bad.len() as u32).is_null());
        assert!(last_error().starts_with("authored route json utf-8"));

        for handle in [weak, trackless, again, other, config] {
            tempo_config_free_v1(handle);
        }
        tempo_route_free_v1(route);
        tempo_route_free_v1(differential);
        tempo_free_pack(pack);
    }
}

fn configs_named(name: &str) -> Value {
    configurations()
        .into_iter()
        .find(|(n, _)| *n == name)
        .unwrap()
        .1
}

/// `tempo_auto_new` from each bench auto's text against
/// `tempo_auto_new_v2` from its handles, and the handles' one-time cost.
/// `cargo test --release -p tempo-core --test route_config -- --ignored --nocapture`
#[test]
#[ignore]
fn bench_auto_construction() {
    let toml = std::fs::read_to_string(repo_path("website/public/examples/reefscape-2025.toml"))
        .expect("REEFSCAPE 2025 pack");
    let rounds = 2000;
    unsafe {
        let pack = tempo_load_pack(toml.as_ptr(), toml.len() as u32);
        assert!(!pack.is_null());
        let config_text = bench_config().to_string();
        for (name, route, levels) in bench_autos() {
            let text = route.to_string();
            let authored = leveled(&route, &levels).to_string();
            let median = |samples: &mut Vec<f64>| {
                samples.sort_by(f64::total_cmp);
                samples[samples.len() / 2]
            };
            let time = |build: &mut dyn FnMut()| {
                let mut samples = Vec::with_capacity(rounds);
                for _ in 0..rounds {
                    let start = std::time::Instant::now();
                    build();
                    samples.push(start.elapsed().as_secs_f64() * 1e6);
                }
                median(&mut samples)
            };
            let json_us = time(&mut || {
                let auto = tempo_auto_new(pack, text.as_ptr(), text.len() as u32, 0);
                assert!(!auto.is_null());
                tempo_auto_free(auto);
            });
            let config = tempo_config_new_v1(config_text.as_ptr(), config_text.len() as u32);
            let route_ptr = tempo_route_new_v1(authored.as_ptr(), authored.len() as u32);
            let handles_us = time(&mut || {
                let auto = tempo_auto_new_v2(
                    pack,
                    config,
                    route_ptr,
                    0,
                    0,
                    f64::NAN,
                    std::ptr::null_mut(),
                );
                assert!(!auto.is_null());
                tempo_auto_free(auto);
            });
            let config_us = time(&mut || {
                tempo_config_free_v1(tempo_config_new_v1(
                    config_text.as_ptr(),
                    config_text.len() as u32,
                ))
            });
            let route_us = time(&mut || {
                tempo_route_free_v1(tempo_route_new_v1(authored.as_ptr(), authored.len() as u32))
            });
            println!(
                "{name}: {} legs, {} B route json; tempo_auto_new {json_us:.1} us, \
                 tempo_auto_new_v2 {handles_us:.1} us; once per value: config {config_us:.1} us \
                 ({} B), route {route_us:.1} us ({} B)",
                levels.len(),
                text.len(),
                config_text.len(),
                authored.len()
            );
            tempo_config_free_v1(config);
            tempo_route_free_v1(route_ptr);
        }
        tempo_free_pack(pack);
    }
}

/// the drive to `next`'s start a binding wrote from the `connector` query:
/// the serialized route under `config` without its legs, start pose and
/// start bias, filled with the query's one leg at Speed.FULL
fn queried_connector(
    next: &RouteTemplate,
    config: &ResolvedConfig,
    start: [f64; 3],
    free: bool,
) -> Value {
    let mut head: Value = serde_json::from_str(&route_json(next, config).unwrap()).unwrap();
    for key in ["segments", "startPose", "startBias"] {
        head.as_object_mut().unwrap().remove(key);
    }
    let entry = next.start_pose();
    let mut request = json!({
        "op": "connector",
        "route": head,
        "start": start,
        "entry": [entry.x_m, entry.y_m, entry.theta_rad],
        "constraints": config.speed(0).unwrap().to_vec(),
        "freeHeading": free,
        "differential": config.is_differential(),
        "trackM": config.track_width_m(),
    });
    request["language"] = json!("java");
    query(request)
}

#[test]
fn a_connecting_drive_resolves_to_the_route_the_connector_query_writes() {
    for (name, config) in configurations() {
        if name.starts_with("underpowered") {
            continue;
        }
        let differential = config["drivetrain"] == "differential";
        let resolved_config = ResolvedConfig::from_json(&config.to_string()).unwrap();
        for language in ["java", "python", "cpp"] {
            let mut authored = authored_route(differential, language);
            authored["startBias"] = json!([0.3, 0.1]);
            let next = RouteTemplate::from_json(&authored.to_string()).unwrap();
            for free in [false, true] {
                for start in [[4.0, 6.0, 1.2], [1.0, 1.0, 0.0], [-0.2, 3.5, -2.9]] {
                    let connector = next
                        .connector(
                            &resolved_config,
                            Pose2d::new(start[0], start[1], start[2]),
                            free,
                            false,
                        )
                        .unwrap();
                    let expected = queried_connector(&next, &resolved_config, start, free);
                    let made: Value =
                        serde_json::from_str(&route_json(&connector, &resolved_config).unwrap())
                            .unwrap();
                    assert_eq!(made, expected, "{name} {language} {free} {start:?}");
                    assert_eq!(
                        outcome(
                            resolve(&connector, &resolved_config, None, None)
                                .map_err(|p| p.message)
                        ),
                        outcome(route_from_json(&expected.to_string())),
                        "{name} {language} {free} {start:?}"
                    );
                    let leg = &expected["segments"][0];
                    let mut values = vec![leg["target"][0].clone(), leg["target"][1].clone()];
                    values.extend(leg["constraints"].as_array().unwrap().iter().cloned());
                    values.push(leg["rotation"]["startHeadingRad"].clone());
                    values.push(
                        leg["rotation"]["keyframes"]
                            .get(0)
                            .map_or(json!(null), |key| key[1].clone()),
                    );
                    let held = connector.connector_leg().unwrap();
                    let held: Vec<Value> = held
                        .iter()
                        .map(|v| if v.is_nan() { json!(null) } else { json!(v) })
                        .collect();
                    assert_eq!(held, values, "{name} {language} {free} {start:?}");
                    assert_eq!(
                        leg["rotation"].get("freeHeading").is_some(),
                        free && differential
                    );
                }
            }
        }
    }
}

#[test]
fn the_connector_entry_points_keep_the_abi_contract() {
    use tempo_core::ffi::{tempo_auto_flow_into_v2, tempo_route_connector_v1};
    unsafe {
        let pack = tempo_load_pack(PACK.as_ptr(), PACK.len() as u32);
        let swerve = configurations().remove(0).1;
        let config = config_handle(&swerve);
        let next = route_handle(&authored_route(false, "cpp"));
        let mut leg = [0.0; 12];
        let mut code = 9u8;
        let start = [4.0, 6.0, 1.2];
        let connector = tempo_route_connector_v1(
            next,
            config,
            pack,
            start.as_ptr(),
            0.5,
            0,
            leg.as_mut_ptr(),
            &mut code,
        );
        assert!(!connector.is_null(), "{}", last_error());
        assert_eq!(code, 0);
        assert_eq!(&leg[..2], &[1.0, 1.0]);
        assert_eq!((leg[10], leg[11]), (1.2, 0.0));

        // a start off the field refuses with the connector query's text
        let off = [-30.0, 6.0, 0.0];
        let refused = tempo_route_connector_v1(
            next,
            config,
            pack,
            off.as_ptr(),
            0.5,
            0,
            std::ptr::null_mut(),
            &mut code,
        );
        assert!(refused.is_null());
        assert_eq!(code, 7);
        let mut request = json!({"op": "connector", "language": "cpp", "route": {},
            "start": off, "entry": [1.0, 1.0, 0.0], "radius": 0.5,
            "constraints": [1.0, 1.0, 1.0, 0.0, 0.0, 0.0]});
        let pack_value = tempo_core::field::parse_game_pack(PACK).expect("the test pack parses");
        let answer = tempo_core::authoring::query(&request, Some(&pack_value)).unwrap();
        assert_eq!(answer["problems"][0]["message"], json!(last_error()));
        // without a pack nothing is checked against the field
        let unchecked = tempo_route_connector_v1(
            next,
            config,
            std::ptr::null(),
            off.as_ptr(),
            0.5,
            0,
            std::ptr::null_mut(),
            &mut code,
        );
        assert!(!unchecked.is_null(), "{}", last_error());
        tempo_route_free_v1(unchecked);
        request["start"] = json!([f64::NAN, 1.0, 0.0]);
        let nan = [f64::NAN, 1.0, 0.0];
        assert!(tempo_route_connector_v1(
            next,
            config,
            pack,
            nan.as_ptr(),
            0.5,
            0,
            std::ptr::null_mut(),
            &mut code
        )
        .is_null());
        assert_eq!(code, 7);

        // a Speed.FULL the drive model cannot give refuses as an argument
        let weak = config_handle(&configs_named("underpowered"));
        assert!(tempo_route_connector_v1(
            next,
            weak,
            pack,
            start.as_ptr(),
            0.5,
            0,
            std::ptr::null_mut(),
            &mut code
        )
        .is_null());
        assert_eq!(code, 5);
        let mut full = [0.0; 8];
        assert_eq!(tempo_config_speed_v1(weak, 0, full.as_mut_ptr()), 1);
        let full_refusal = last_error();
        assert!(tempo_route_connector_v1(
            next,
            weak,
            pack,
            start.as_ptr(),
            0.5,
            0,
            std::ptr::null_mut(),
            &mut code
        )
        .is_null());
        assert_eq!(last_error(), full_refusal);
        for null in [
            tempo_route_connector_v1(
                std::ptr::null(),
                config,
                pack,
                start.as_ptr(),
                0.5,
                0,
                std::ptr::null_mut(),
                &mut code,
            ),
            tempo_route_connector_v1(
                next,
                std::ptr::null(),
                pack,
                start.as_ptr(),
                0.5,
                0,
                std::ptr::null_mut(),
                &mut code,
            ),
            tempo_route_connector_v1(
                next,
                config,
                pack,
                std::ptr::null(),
                0.5,
                0,
                std::ptr::null_mut(),
                std::ptr::null_mut(),
            ),
        ] {
            assert!(null.is_null());
            assert!(last_error().contains("null"));
        }

        // the drive builds a runtime as any route does
        let mut problem = 9u8;
        let runtime = tempo_auto_new_v2(pack, config, connector, 0, 1, f64::NAN, &mut problem);
        assert!(!runtime.is_null(), "{}", last_error());

        // flowing into the next route by handle
        let flows = tempo_auto_flow_into_v2(
            runtime,
            next,
            config,
            1.0,
            0,
            1,
            f64::NAN,
            f64::NAN,
            &mut code,
        );
        assert!(flows == 0 || flows == 1, "{}", last_error());
        assert_eq!(code, 0);
        assert_eq!(
            tempo_auto_flow_into_v2(
                runtime,
                next,
                weak,
                1.0,
                0,
                1,
                f64::NAN,
                f64::NAN,
                &mut code
            ),
            -1
        );
        assert_eq!(code, 5);
        assert_eq!(last_error(), full_refusal);
        assert_eq!(
            tempo_auto_flow_into_v2(
                runtime,
                std::ptr::null(),
                config,
                1.0,
                0,
                1,
                f64::NAN,
                f64::NAN,
                &mut code
            ),
            -1
        );
        assert!(last_error().contains("null"));
        assert_eq!(
            tempo_auto_flow_into_v2(
                std::ptr::null_mut(),
                next,
                config,
                1.0,
                0,
                1,
                f64::NAN,
                f64::NAN,
                std::ptr::null_mut()
            ),
            -1
        );
        assert!(last_error().contains("null"));
        tempo_auto_free(runtime);
        tempo_route_free_v1(connector);
        tempo_route_free_v1(next);
        tempo_config_free_v1(weak);
        tempo_config_free_v1(config);
        tempo_free_pack(pack);
    }
}

/// A Setlist join's core work from text (the `connector` query, then
/// `tempo_auto_new` of the route it writes; a flow request carrying the next
/// route's text) against the same work from handles
/// (`tempo_route_connector_v1`, `tempo_auto_new_v2`,
/// `tempo_auto_flow_into_v2`), for each bench auto as the next route.
/// `cargo test --release -p tempo-core --test route_config -- --ignored --nocapture bench_join`
#[test]
#[ignore]
fn bench_join_construction() {
    use tempo_core::ffi::{
        tempo_authoring_free_v1, tempo_authoring_query_v1, tempo_auto_flow_into_v1,
        tempo_auto_flow_into_v2, tempo_route_connector_v1,
    };
    let toml = std::fs::read_to_string(repo_path("website/public/examples/reefscape-2025.toml"))
        .expect("REEFSCAPE 2025 pack");
    let rounds: usize = std::env::var("TEMPO_JOIN_BENCH_ROUNDS")
        .ok()
        .and_then(|r| r.parse().ok())
        .unwrap_or(400);
    let median = |samples: &mut Vec<f64>| {
        samples.sort_by(f64::total_cmp);
        samples[samples.len() / 2]
    };
    unsafe {
        let pack = tempo_load_pack(toml.as_ptr(), toml.len() as u32);
        assert!(!pack.is_null());
        let config_text = bench_config().to_string();
        let config = tempo_config_new_v1(config_text.as_ptr(), config_text.len() as u32);
        let resolved = ResolvedConfig::from_json(&config_text).unwrap();
        let full = resolved.speed(0).unwrap();
        let radius = 0.565685424949238;
        for (name, route, levels) in bench_autos() {
            let authored = leveled(&route, &levels).to_string();
            let next = tempo_route_new_v1(authored.as_ptr(), authored.len() as u32);
            let template = RouteTemplate::from_json(&authored).unwrap();
            let next_text = route_json(&template, &resolved).unwrap();
            let entry = template.start_pose();
            let start = [entry.x_m + 0.9, entry.y_m + 0.4, 0.3];
            let mut head: Value = serde_json::from_str(&next_text).unwrap();
            for key in ["segments", "startPose", "startBias"] {
                head.as_object_mut().unwrap().remove(key);
            }
            let connector_request = json!({
                "op": "connector", "language": "python", "route": head,
                "start": start, "entry": [entry.x_m, entry.y_m, entry.theta_rad],
                "radius": radius, "constraints": full.to_vec(), "freeHeading": true,
                "differential": false, "trackM": 0.0,
            })
            .to_string();
            let mut samples = Vec::with_capacity(rounds);
            for _ in 0..rounds {
                let t = std::time::Instant::now();
                let answer = tempo_authoring_query_v1(
                    pack,
                    connector_request.as_ptr(),
                    connector_request.len() as u32,
                );
                assert!(!answer.is_null());
                let text = std::ffi::CStr::from_ptr(answer).to_bytes();
                let auto = tempo_auto_new(pack, text.as_ptr(), text.len() as u32, 0);
                assert!(!auto.is_null(), "{}", last_error());
                samples.push(t.elapsed().as_secs_f64() * 1e6);
                tempo_auto_free(auto);
                tempo_authoring_free_v1(answer);
            }
            let connector_json_us = median(&mut samples);
            samples.clear();
            for _ in 0..rounds {
                let t = std::time::Instant::now();
                let mut leg = [0.0; 12];
                let drive = tempo_route_connector_v1(
                    next,
                    config,
                    pack,
                    start.as_ptr(),
                    radius,
                    1,
                    leg.as_mut_ptr(),
                    std::ptr::null_mut(),
                );
                assert!(!drive.is_null(), "{}", last_error());
                let auto =
                    tempo_auto_new_v2(pack, config, drive, 0, 0, f64::NAN, std::ptr::null_mut());
                assert!(!auto.is_null(), "{}", last_error());
                samples.push(t.elapsed().as_secs_f64() * 1e6);
                tempo_auto_free(auto);
                tempo_route_free_v1(drive);
            }
            let connector_handles_us = median(&mut samples);

            // the route before ends on the next route's start (`joins`) or
            // 0.9 m short of it (a drive to the start comes between)
            for (case, end) in [
                ("joins", [entry.x_m, entry.y_m]),
                ("away", [start[0], start[1]]),
            ] {
                let before = bench_route([end[0] + 2.0, end[1] + 2.5, 0.0], &[(end, FULL)]);
                let before = before.to_string();
                let request = json!({
                    "fraction": 1.0,
                    "next": serde_json::from_str::<Value>(&next_text).unwrap(),
                    "connector": {"constraints": full.to_vec(), "freeHeading": true,
                        "differential": false, "trackM": 0.0},
                    "compareHeading": false,
                    "tolerance": [0.05, 0.05],
                })
                .to_string();
                let mut text_us = Vec::with_capacity(rounds);
                let mut handles_us = Vec::with_capacity(rounds);
                let mut flows = [0, 0];
                for _ in 0..rounds {
                    let a = tempo_auto_new(pack, before.as_ptr(), before.len() as u32, 0);
                    let b = tempo_auto_new(pack, before.as_ptr(), before.len() as u32, 0);
                    assert!(!a.is_null() && !b.is_null(), "{}", last_error());
                    let t = std::time::Instant::now();
                    let fa = tempo_auto_flow_into_v1(a, request.as_ptr(), request.len() as u32);
                    text_us.push(t.elapsed().as_secs_f64() * 1e6);
                    let t = std::time::Instant::now();
                    let fb = tempo_auto_flow_into_v2(
                        b,
                        next,
                        config,
                        1.0,
                        1,
                        0,
                        0.05,
                        0.05,
                        std::ptr::null_mut(),
                    );
                    handles_us.push(t.elapsed().as_secs_f64() * 1e6);
                    assert_eq!(fa, fb, "{}", last_error());
                    flows[usize::from(fa == 1)] += 1;
                    tempo_auto_free(a);
                    tempo_auto_free(b);
                }
                println!(
                    "{name} flow {case}: text {:.1} us, handles {:.1} us ({} flowed)",
                    median(&mut text_us),
                    median(&mut handles_us),
                    flows[1]
                );
            }
            println!(
                "{name} connector: text {connector_json_us:.1} us, handles \
                 {connector_handles_us:.1} us ({} B next route)",
                next_text.len()
            );
            tempo_route_free_v1(next);
        }
        tempo_config_free_v1(config);
        tempo_free_pack(pack);
    }
}

/// A leg's translational limits only lower the drivetrain's: a velocity,
/// acceleration or centripetal limit above Speed.FULL resolves to FULL's,
/// one below it is kept, and the serialized route says the same.
#[test]
fn a_leg_above_full_resolves_to_full_and_one_below_keeps_its_own() {
    for (name, config) in configurations() {
        if name.starts_with("underpowered") || config["drivetrain"] == "differential" {
            continue;
        }
        let resolved_config = ResolvedConfig::from_json(&config.to_string()).unwrap();
        let full = resolved_config.speed(0).unwrap();
        let mut authored = authored_route(false, "java");
        authored["segments"][4]["constraints"] = json!([100.0, 100.0, 100.0, 0.0, 0.0, 0.0]);
        authored["segments"][3]["constraints"] = json!([0.5, 0.25, 0.125, 0.0, 0.0, 0.0]);
        let template = RouteTemplate::from_json(&authored.to_string()).unwrap();
        let (_, _, segments) = resolve(&template, &resolved_config, None, None).unwrap();
        let above = segments[4].constraints;
        assert_eq!(
            [
                above.max_velocity_mps,
                above.max_acceleration_mps2,
                above.max_centripetal_mps2
            ],
            [full[0], full[1], full[2]],
            "{name}"
        );
        let below = segments[3].constraints;
        assert_eq!(
            [
                below.max_velocity_mps,
                below.max_acceleration_mps2,
                below.max_centripetal_mps2
            ],
            [0.5, 0.25, 0.125],
            "{name}"
        );
        let text = route_json(&template, &resolved_config).unwrap();
        let parsed = route_from_json(&text).unwrap();
        assert_eq!(
            parsed.2[4].constraints.max_acceleration_mps2, full[1],
            "{name}"
        );
    }
}

/// 2910's swerve (Kraken X60 behind 6.027:1 on a 0.0508 m wheel, 57 A, a
/// measured 12 V speed of 4.8 m/s, 63.5 kg) from WPILib's DC motor model: the
/// motor draws 36.1 A at 4.8 m/s, which is the loss there. A launch from rest
/// pays its static share alone, so FULL accelerates at 7.47 m/s^2, where a
/// model charging the whole loss at standstill gives 3.03 m/s^2. At 4 m/s
/// the current limit still binds (back EMF reaches 57 A at 4.49 m/s) and the
/// loss has grown to 31 A, leaving 3.77 m/s^2; at 4.8 m/s nothing is left.
#[test]
fn a_launch_from_rest_pays_only_the_static_share_of_the_loss() {
    let (stall_torque, stall_current, free_current, free_speed) =
        (7.09, 366.0, 2.0, 6000.0 * std::f64::consts::TAU / 60.0);
    let (gearing, radius, current, speed, mass) = (6.027, 0.0508, 57.0, 4.8, 63.5);
    // I = (V - w / Kv) / R, with Kv = w_free / (V - R I_free)
    let resistance = 12.0 / stall_current;
    let kv = free_speed / (12.0 - resistance * free_current);
    let current_at = |v: f64| (12.0 - v / radius * gearing / kv) / resistance;
    let loss = current_at(speed);
    assert!((loss - 36.1).abs() < 0.05, "{loss} A");
    let newtons_per_amp = stall_torque / stall_current * gearing / radius * 4.0;
    let accel = |amps: f64| amps * newtons_per_amp / mass;
    // the estimates a binding writes for limits nobody stated
    let config = json!({
        "schema": ROUTE_CONFIG_SCHEMA,
        "route": base_block(),
        "constraints": [speed, accel(current - 0.15 * loss), 15.696, 0.0, 0.0, 0.0, 0.0, 0.0],
        "angular": [0.0, 0.0],
        "drivetrain": "swerve",
        "physics": {"speedMps": speed, "wheelCof": 1.6, "massKg": mass, "groups": [{
            "radius": radius, "wheels": 4, "current": current, "count": 1,
            "motor": {"nominalVoltage": 12.0, "stallTorque": stall_torque * gearing,
                      "stallCurrent": stall_current, "freeCurrent": free_current,
                      "freeSpeed": free_speed / gearing}}]},
        "wheelOffsets": [[0.283, 0.276], [0.283, -0.276], [-0.283, 0.276], [-0.283, -0.276]],
    });
    let config = ResolvedConfig::from_json(&config.to_string()).unwrap();
    let full = config.speed(0).unwrap();
    assert!((full[1] - accel(current - 0.15 * loss)).abs() < 1e-9);
    assert!((full[1] - 7.47).abs() < 0.01, "{}", full[1]);
    assert!((accel(current - loss) - 3.03).abs() < 0.01);
    let drive = config.drive_acceleration().unwrap();
    assert!((drive.at(0.0) - full[1]).abs() < 1e-9);
    let at = 4.0;
    assert!(current_at(at) > current);
    let expected = accel(current - loss * (0.15 + 0.85 * at / speed));
    assert!((drive.at(at) - expected).abs() < 1e-9);
    assert!((expected - 3.77).abs() < 0.01, "{expected}");
    // above the knee the back EMF bounds the current
    let fast = 4.7;
    assert!(current_at(fast) < current);
    let expected = accel(current_at(fast) - loss * (0.15 + 0.85 * fast / speed));
    assert!(
        (drive.at(fast) - expected).abs() < 1e-9,
        "{} {expected}",
        drive.at(fast)
    );
    assert_eq!(drive.at(speed), 0.0);
}

/// A route block names no drive curve of its own; the configuration's
/// physics gives it, and a serialized route spells it back.
#[test]
fn the_drive_curve_comes_from_physics_and_round_trips() {
    let mut swerve = configs_named("swerve");
    swerve["route"]["driveAcceleration"] = json!({"restMps2": 1.0});
    assert_eq!(
        ResolvedConfig::from_json(&swerve.to_string()).map(|_| ()),
        Err("route.driveAcceleration: comes from physics".into())
    );
    let swerve = configs_named("swerve");
    let config = ResolvedConfig::from_json(&swerve.to_string()).unwrap();
    let drive = config
        .drive_acceleration()
        .expect("a motor model gives a curve");
    let template = RouteTemplate::from_json(&authored_route(false, "java").to_string()).unwrap();
    let text = route_json(&template, &config).unwrap();
    let (_, _, segments) = route_from_json(&text).unwrap();
    assert!(segments.iter().all(|s| s.constraints.drive == Some(drive)));
    let mut route: Value = serde_json::from_str(&text).unwrap();
    route["config"]["driveAcceleration"]["voltageSlope"] = json!(0.0);
    assert!(route_from_json(&route.to_string())
        .unwrap_err()
        .starts_with("config.driveAcceleration:"));
}

/// A swerve robot of four Kraken X60 FOC modules behind 7.03:1 on a 2 in
/// wheel (4.389 m/s free), 68 kg, a 120 A stator limit and a 4.2 m/s 12 V
/// speed, with
/// `supply` as each motor's supply current limit where it is a number and
/// `constraints` as its stated limits.
fn supplied_swerve(supply: Value, constraints: [f64; 8]) -> Value {
    let (gearing, radius) = (7.03, 0.0508);
    let free_speed = 5800.0 * std::f64::consts::TAU / 60.0;
    let mut group = json!({
        "radius": radius, "wheels": 4, "current": 120.0, "count": 1,
        "motor": {"nominalVoltage": 12.0, "stallTorque": 9.37 * gearing,
                  "stallCurrent": 483.0, "freeCurrent": 2.0,
                  "freeSpeed": free_speed / gearing}
    });
    if !supply.is_null() {
        group["supplyCurrent"] = supply;
    }
    json!({
        "schema": ROUTE_CONFIG_SCHEMA,
        "route": base_block(),
        "constraints": constraints,
        "angular": [0.0, 0.0],
        "drivetrain": "swerve",
        "physics": {"speedMps": 4.2, "wheelCof": 1.5, "massKg": 68.0, "groups": [group]},
        "wheelOffsets": [[0.283, 0.276], [0.283, -0.276], [-0.283, 0.276], [-0.283, -0.276]],
    })
}

/// The motor current a supply limit of `supply` amps allows the robot of
/// [`supplied_swerve`] at wheel speed `v`, from `I_supply 12 V = I (I R + e v)`,
/// and the acceleration one amp of every motor's current gives.
fn supplied_current(supply: f64, v: f64) -> (f64, f64) {
    let (gearing, radius, mass) = (7.03, 0.0508, 68.0);
    let (stall_torque, stall_current, free_current) = (9.37, 483.0, 2.0);
    let free_speed = 5800.0 * std::f64::consts::TAU / 60.0;
    let resistance = 12.0 / stall_current;
    let kv = free_speed / (12.0 - resistance * free_current);
    let emf = v / radius * gearing / kv;
    // the quadratic's positive root, written as a plain quadratic formula
    let current =
        (-emf + (emf * emf + 4.0 * resistance * supply * 12.0).sqrt()) / (2.0 * resistance);
    let per_amp = stall_torque / stall_current * gearing / radius * 4.0 / mass;
    (current, per_amp)
}

/// Without a supply limit the curve and every limit are what they were
/// before the field existed: no supply term, an identity of its four terms
/// and two words saying it has no supply limit and no measured points, and
/// the same accelerations bit for bit.
#[test]
fn a_drive_without_a_supply_limit_plans_as_before() {
    let caps = [4.2, 30.0, 30.0, 0.0, 0.0, 0.0, 0.0, 0.0];
    let none = ResolvedConfig::from_json(&supplied_swerve(Value::Null, caps).to_string()).unwrap();
    let drive = none.drive_acceleration().unwrap();
    assert_eq!(drive.supply, None);
    assert_eq!(drive.identity().len(), 6);
    assert_eq!(drive.identity()[4..], [0, 0]);
    let expected = |v: f64| {
        (drive.rest_mps2 - drive.current_slope * v)
            .min(drive.voltage_slope * (drive.top_mps - v))
            .max(0.0)
    };
    for i in 0..=50 {
        let v = 4.2 * f64::from(i) / 50.0;
        assert_eq!(drive.at(v).to_bits(), expected(v).to_bits(), "{v}");
    }
    let null = {
        let mut config = supplied_swerve(Value::Null, caps);
        config["physics"]["groups"][0]["supplyCurrent"] = Value::Null;
        ResolvedConfig::from_json(&config.to_string()).unwrap()
    };
    assert_eq!(null.drive_acceleration(), Some(drive));
    for level in 0..4 {
        assert_eq!(
            bits(null.speed(level).map_err(String::from)),
            bits(none.speed(level).map_err(String::from))
        );
    }
}

/// At a 50 A supply limit the curve keeps its launch, and from the speed
/// where the supply current the stator limit would draw passes 50 A it
/// follows the motor current the supply limit allows, less the loss. The
/// speed levels, which are limits from rest, do not move.
#[test]
fn a_supply_limit_lowers_the_acceleration_at_speed_as_physics_gives() {
    let caps = [4.2, 30.0, 30.0, 0.0, 0.0, 0.0, 0.0, 0.0];
    let none = ResolvedConfig::from_json(&supplied_swerve(Value::Null, caps).to_string()).unwrap();
    let supplied =
        ResolvedConfig::from_json(&supplied_swerve(json!(50.0), caps).to_string()).unwrap();
    let (base, drive) = (
        none.drive_acceleration().unwrap(),
        supplied.drive_acceleration().unwrap(),
    );
    for level in 0..4 {
        assert_eq!(
            bits(supplied.speed(level).map_err(String::from)),
            bits(none.speed(level).map_err(String::from))
        );
    }
    assert_eq!(drive.at(0.0).to_bits(), base.at(0.0).to_bits());
    // 120 A at standstill draws 120^2 R / 12 = 29.8 A from the bus
    let (at_rest, _) = supplied_current(50.0, 0.0);
    assert!(at_rest > 120.0, "{at_rest}");
    let mut binding_from = None;
    for i in 0..=40 {
        let v = 4.2 * f64::from(i) / 40.0;
        let (current, per_amp) = supplied_current(50.0, v);
        let expected = (base.rest_mps2 - base.current_slope * v
            + per_amp * (current - 120.0).min(0.0))
        .min(base.voltage_slope * (base.top_mps - v))
        .max(0.0);
        assert!(
            (drive.at(v) - expected).abs() < 1e-9,
            "{v}: {} {expected}",
            drive.at(v)
        );
        assert!(drive.at(v) <= base.at(v));
        if drive.at(v) < base.at(v) && binding_from.is_none() {
            binding_from = Some(v);
        }
    }
    // it binds from the speed where 120 A draws 50 A from the bus,
    // 120 (120 R + e v) = 50 * 12, and leaves about two fifths of the
    // acceleration at three quarters of the 12 V speed (0.41)
    let resistance = 12.0 / 483.0;
    let emf_per_mps = {
        let kv = 5800.0 * std::f64::consts::TAU / 60.0 / (12.0 - resistance * 2.0);
        7.03 / 0.0508 / kv
    };
    let knee = (50.0 * 12.0 / 120.0 - 120.0 * resistance) / emf_per_mps;
    let from = binding_from.unwrap();
    assert!(from > knee && from <= knee + 4.2 / 40.0, "{from} {knee}");
    let v = 0.75 * 4.2;
    let share = drive.at(v) / base.at(v);
    assert!(share > 0.38 && share < 0.44, "{share}");
    // a lower limit takes more at every speed where it binds
    let lower = ResolvedConfig::from_json(&supplied_swerve(json!(40.0), caps).to_string())
        .unwrap()
        .drive_acceleration()
        .unwrap();
    assert!(lower.at(v) < drive.at(v));
    assert_ne!(drive.identity(), base.identity());
    assert_ne!(lower.identity(), drive.identity());
}

/// A stated speed above the model's estimate plans along the
/// simple-physics ceiling's curve, and that curve keeps the supply limit:
/// at speed it gives the torque of the motor current the supply limit
/// allows, with no loss.
#[test]
fn the_simple_physics_ceiling_keeps_the_supply_limit_at_speed() {
    // a stated speed above the 12 V speed, within the free speed
    let stated = [4.389, 30.0, 30.0, 0.0, 0.0, 0.0, 0.0, 0.0];
    let drive = ResolvedConfig::from_json(&supplied_swerve(json!(50.0), stated).to_string())
        .unwrap()
        .drive_acceleration()
        .unwrap();
    let plain = ResolvedConfig::from_json(&supplied_swerve(Value::Null, stated).to_string())
        .unwrap()
        .drive_acceleration()
        .unwrap();
    assert_eq!(drive.current_slope, 0.0);
    assert_eq!(drive.rest_mps2.to_bits(), plain.rest_mps2.to_bits());
    let v = 0.75 * 4.2;
    let (current, per_amp) = supplied_current(50.0, v);
    let expected = (per_amp * current).min(drive.voltage_slope * (drive.top_mps - v));
    assert!(
        (drive.at(v) - expected).abs() < 1e-9,
        "{} {expected}",
        drive.at(v)
    );
    assert!(drive.at(v) < plain.at(v) - 1.0);
}

/// A curve measured on the robot was measured under its supply limit, so it
/// replaces the model's whole, supply term and all.
#[test]
fn a_measured_curve_replaces_a_supply_limited_model() {
    let caps = [4.2, 30.0, 30.0, 0.0, 0.0, 0.0, 0.0, 0.0];
    let points = [[0.5, 12.0], [2.0, 10.0], [3.5, 6.0]];
    let mut config = supplied_swerve(json!(50.0), caps);
    config["measured"] = json!({"acceleration": points});
    let drive = ResolvedConfig::from_json(&config.to_string())
        .unwrap()
        .drive_acceleration()
        .unwrap();
    assert_eq!(drive.supply, None);
    assert_eq!(
        Some(drive),
        tempo_core::trajectory::DriveAcceleration::measured(&points)
    );
}

/// A route serialized under a supply-limited drive spells the supply term
/// and reads it back.
#[test]
fn a_supply_limited_curve_round_trips_through_a_serialized_route() {
    let caps = [4.2, 30.0, 30.0, 0.0, 0.0, 0.0, 0.0, 0.0];
    let config =
        ResolvedConfig::from_json(&supplied_swerve(json!(50.0), caps).to_string()).unwrap();
    let drive = config.drive_acceleration().unwrap();
    assert!(drive.supply.is_some());
    let template = RouteTemplate::from_json(&authored_route(false, "java").to_string()).unwrap();
    let text = route_json(&template, &config).unwrap();
    let (_, _, segments) = route_from_json(&text).unwrap();
    assert!(segments.iter().all(|s| s.constraints.drive == Some(drive)));
    let mut route: Value = serde_json::from_str(&text).unwrap();
    route["config"]["driveAcceleration"]["supply"]["resistanceOhm"] = json!(0.0);
    assert!(route_from_json(&route.to_string())
        .unwrap_err()
        .starts_with("config.driveAcceleration.supply:"));
}

/// A supply limit must be a positive number, and groups that state one
/// share it with their motor.
#[test]
fn a_malformed_supply_limit_refuses() {
    let caps = [4.2, 30.0, 30.0, 0.0, 0.0, 0.0, 0.0, 0.0];
    for amps in [json!(0.0), json!(-40.0), json!("inf")] {
        assert_eq!(
            ResolvedConfig::from_json(&supplied_swerve(amps, caps).to_string()).map(|_| ()),
            Err("physics.groups[0].supplyCurrent: expected a finite number above 0".into())
        );
    }
    let mut two = supplied_swerve(json!(50.0), caps);
    let mut other = two["physics"]["groups"][0].clone();
    other["supplyCurrent"] = json!(40.0);
    two["physics"]["groups"]
        .as_array_mut()
        .unwrap()
        .push(other.clone());
    assert!(ResolvedConfig::from_json(&two.to_string())
        .unwrap_err()
        .starts_with("physics.groups: groups with a supplyCurrent must share"));
    other["supplyCurrent"] = json!(50.0);
    two["physics"]["groups"][1] = other;
    let doubled = ResolvedConfig::from_json(&two.to_string())
        .unwrap()
        .drive_acceleration()
        .unwrap()
        .supply
        .unwrap();
    let single = ResolvedConfig::from_json(&supplied_swerve(json!(50.0), caps).to_string())
        .unwrap()
        .drive_acceleration()
        .unwrap()
        .supply
        .unwrap();
    assert!((doubled.per_amp_mps2 - 2.0 * single.per_amp_mps2).abs() < 1e-12);
}

/// a swerve config on 0.2 m frame-offset modules whose stated limits sit
/// under the drivetrain's, so the grip moves only the angular ceilings
fn low_limit_config(wheel_cof: f64) -> Value {
    json!({
        "schema": ROUTE_CONFIG_SCHEMA,
        "route": {"robotRadiusM": 0.57, "obstacleMarginM": 0.0, "gains": [8.0, 0.0, 0.0, 6.0, 0.0, 0.0],
            "replan": {"enabled": true, "trackingErrorThresholdM": 0.25, "minIntervalS": 0.1,
                "blendDurationS": 0.25, "asyncReplan": false},
            "translationTolM": 0.05, "rotationTolRad": 0.05, "followerLatencyS": 0.0},
        "constraints": [1.0, 1.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        "angular": [0.0, 0.0],
        "drivetrain": "swerve",
        "wheelOffsets": [[0.3, 0.3], [0.3, -0.3], [-0.3, 0.3], [-0.3, -0.3]],
        "outline": [[0.4, 0.4], [0.4, -0.4], [-0.4, -0.4], [-0.4, 0.4]],
        "physics": {"speedMps": 2.0, "wheelCof": wheel_cof, "massKg": 10.0,
            "groups": [{"radius": 0.1, "wheels": 4, "current": 80.0, "count": 1,
                "motor": {"nominalVoltage": 12.0, "stallCurrent": 100.0, "stallTorque": 10.0,
                    "freeCurrent": 1.0, "freeSpeed": 30.0}}]},
    })
}

/// one leg whose own angular acceleration limit is `angular_accel`
fn one_leg_route(angular_accel: f64) -> Value {
    json!({
        "schema": AUTHORED_ROUTE_SCHEMA, "route": "ceilings", "language": "python",
        "startPose": [1.0, 1.0, 0.0], "originAlliance": "BLUE", "preplanAhead": 2,
        "avoidZoneMask": "0",
        "segments": [{"target": [3.0, 1.0],
            "constraints": [1.0, 1.0, 1.0, 0.0, 0.0, 0.0, 0.0, angular_accel],
            "rotation": {"startHeadingRad": 0.0, "faceTravel": false, "keyframes": []},
            "runBefore": [], "runDuring": [], "runAfter": [], "triggers": [], "hasUntil": false,
            "followBase": "TRAJECTORY", "followScalar": 0.0, "curveStyle": "SMOOTH"}]
    })
}

#[test]
fn configurations_whose_angular_ceilings_differ_resolve_routes_differently() {
    let weak = ResolvedConfig::from_json(&low_limit_config(0.5).to_string()).unwrap();
    let strong = ResolvedConfig::from_json(&low_limit_config(1.0).to_string()).unwrap();
    assert_ne!(
        weak.angular_ceilings()[1].to_bits(),
        strong.angular_ceilings()[1].to_bits()
    );
    let template = RouteTemplate::from_json(&one_leg_route(100.0).to_string()).unwrap();
    let (_, _, under_weak) = resolve(&template, &weak, None, None).unwrap();
    let (_, _, under_strong) = resolve(&template, &strong, None, None).unwrap();
    assert_ne!(
        under_weak[0].rotation.max_angular_acceleration_rad_s2,
        under_strong[0].rotation.max_angular_acceleration_rad_s2
    );
    assert!(!weak.same_route(&strong));
    assert!(weak.same_route(&weak.clone()));
}

#[test]
fn a_leg_angular_limit_above_the_ceiling_is_written_as_resolved() {
    let config = ResolvedConfig::from_json(&low_limit_config(0.5).to_string()).unwrap();
    let ceiling = config.angular_ceilings()[1];
    assert!(ceiling.is_finite() && ceiling < 100.0, "{ceiling}");
    for limit in [100.0, ceiling / 2.0, 0.0] {
        let template = RouteTemplate::from_json(&one_leg_route(limit).to_string()).unwrap();
        let text = route_json(&template, &config).unwrap();
        let (_, _, written) = route_from_json(&text).unwrap();
        let (_, _, resolved) = resolve(&template, &config, None, None).unwrap();
        assert_eq!(
            format!("{:?}", written[0].rotation),
            format!("{:?}", resolved[0].rotation),
            "leg limit {limit}"
        );
        assert_eq!(
            format!("{:?}", written[0].constraints),
            format!("{:?}", resolved[0].constraints),
            "leg limit {limit}"
        );
    }
}

#[test]
fn a_route_angular_acceleration_above_the_ceiling_is_written_as_resolved() {
    let mut blob = low_limit_config(0.5);
    blob["route"]["maxAngularAccelerationRadS2"] = json!(100.0);
    let config = ResolvedConfig::from_json(&blob.to_string()).unwrap();
    let template = RouteTemplate::from_json(&one_leg_route(0.0).to_string()).unwrap();
    let (mut written, ..) = route_from_json(&route_json(&template, &config).unwrap()).unwrap();
    let (resolved, ..) = resolve(&template, &config, None, None).unwrap();
    assert_eq!(
        resolved.max_angular_acceleration_rad_s2,
        config.angular_ceilings()[1]
    );
    written.planning_mode = resolved.planning_mode;
    assert_eq!(format!("{written:?}"), format!("{resolved:?}"));
}
