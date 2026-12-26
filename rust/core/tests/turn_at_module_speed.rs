//! A route drives whatever a drivetrain's module offset and ratio.
//!
//! A turning leg shares the module speed between translation and turning, and
//! at the turn rate `speed / radius` nothing is left to translate with. For
//! about one drivetrain in sixteen, among them modules at 0.273 m behind a
//! 4.1:1 ratio, `speed - speed / radius * radius` rounds below zero there.
//! Two turning routes finish on that drivetrain in the time they take on one
//! whose modules sit 10 um further out.
//!
//! A hit that spins the robot has its leg planned again from that spin, at
//! up to `speed / radius`. The new plan slows the spin and drives on.

#![allow(clippy::disallowed_methods)]

use std::sync::Arc;

use serde_json::{json, Value};
use tempo_core::auto_runtime::{
    route_from_json, AutoPhase, AutoRuntime, AutoTick, AutoTickInputs, PlanningMode,
};
use tempo_core::field::{parse_game_pack, Alliance, GamePack};
use tempo_core::sim_physics::{SimPhysics, SimPhysicsConfig};

const TICK_S: f64 = 0.02;
const MODULE_SPEED_MPS: f64 = 7.7850198440176355;
const MODULE_OFFSET_M: f64 = 0.273;
const HIT_S: f64 = 0.1;

/// A swerve with modules `offset_m` forward and left of its center.
#[derive(Clone, Copy)]
struct Drivetrain {
    module_speed_mps: f64,
    offset_m: f64,
    leg_speed_mps: f64,
    /// `[speed, angular acceleration]`
    turn_acceleration: [[f64; 2]; 4],
}

/// A hit over [`HIT_S`], on top of what the robot drives meanwhile.
#[derive(Clone, Copy)]
struct Hit {
    at_s: f64,
    spin_rad: f64,
    sideways_m: f64,
}

fn pack() -> Arc<GamePack> {
    let toml = r#"
[meta]
name = "Open field"
year = 2026
schemaVersion = 1
tempoVersion = "^1.0"

[field]
lengthM = 16.541
widthM = 8.069
origin = "alwaysBlue"

[mirroring.alliance]
strategy = "centerRotate"
fieldCenterM = [8.2705, 4.0345]

[mirroring.naming]
allianceSwaps = []
symmetrySwaps = []
"#;
    Arc::new(parse_game_pack(toml).expect("pack parses"))
}

/// A route from `start` through `targets`, its last leg turning to `heading`.
fn route(start: [f64; 2], targets: &[[f64; 2]], heading: f64, drivetrain: Drivetrain) -> Value {
    let radius = tempo_core::portable_math::hypot(drivetrain.offset_m, drivetrain.offset_m);
    let rate = drivetrain.module_speed_mps / radius;
    let segments: Vec<Value> = targets
        .iter()
        .enumerate()
        .map(|(i, target)| {
            let last = i + 1 == targets.len();
            let mut leg = json!({
                "target": target,
                "constraints": [drivetrain.leg_speed_mps, 7.0, 7.0, 0.0, 0.0, 0.0],
                "rotation": {
                    "startHeadingRad": 0.0, "faceTravel": false, "freeHeading": !last,
                    "keyframes": if last { json!([[1.0, heading, null]]) } else { json!([]) }
                },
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
        "route": "turning",
        "startPose": [start[0], start[1], 0.0],
        "originAlliance": "BLUE",
        "avoidZoneMask": "0",
        "config": {
            "footprint": [[0.43, -0.43], [0.43, 0.43], [-0.43, 0.43], [-0.43, -0.43]],
            "footprintPlainCircle": false,
            "robotRadiusM": 0.6081118318204308,
            "obstacleMarginM": 0.1,
            "gains": [8.0, 0.0, 0.0, 6.0, 0.0, 0.0],
            "maxAngularVelocityRadS": rate,
            "outputAngularAccelerationRadS2": 25.6,
            "moduleSpeed": [drivetrain.module_speed_mps, radius, drivetrain.turn_acceleration],
            "followerLatencyS": 0.0,
            "preplanAhead": 2,
            "replan": {"enabled": true, "asyncReplan": false, "blendDurationS": 0.25,
                       "minIntervalS": 0.1, "trackingErrorThresholdM": 0.25},
            "translationTolM": 0.05,
            "rotationTolRad": 0.05235987755982989
        },
        "segments": segments
    })
}

/// When the route completes on an ideal drivetrain (s), or `None` past 20 s.
fn completes_at(route: &Value, hit: Option<Hit>) -> Option<f64> {
    let (mut config, start, segments) = route_from_json(&route.to_string()).expect("route parses");
    config.planning_mode = PlanningMode::Replay;
    let mut rt = AutoRuntime::new(pack(), config, start, segments, Alliance::Blue);
    let mut pose = rt.runtime_start_pose();
    let mut sim = SimPhysics::new(
        pose,
        SimPhysicsConfig {
            tick_s: TICK_S,
            motor_lag_tau_s: 0.0,
            accel_limit_mps2: 0.0,
            odom_sigma_xy_m: 0.0,
            odom_sigma_theta_rad: 0.0,
            loop_jitter_sigma_s: 0.0,
            seed: 0,
        },
    );
    let mut t = 0.0;
    while t < 20.0 {
        let mut command = loop {
            if let AutoTick::Command(command) = rt.tick(pose, t, AutoTickInputs::default()) {
                break command;
            }
        };
        if rt.is_complete() {
            return Some(t);
        }
        if rt.phase() == AutoPhase::Driving {
            if let Some(target) = rt.current_segment_target() {
                if (pose.x_m - target.x_m).hypot(pose.y_m - target.y_m) <= 0.05 {
                    rt.notify_segment_arrived_by_tolerance(t);
                }
            }
        }
        if let Some(hit) = hit.filter(|hit| (hit.at_s..hit.at_s + HIT_S).contains(&(t + 1e-9))) {
            command.omega_rad_ps += hit.spin_rad / HIT_S;
            command.vy_mps += hit.sideways_m / HIT_S;
        }
        let step = sim.step(command);
        pose = step.reported_pose;
        t = step.t_s;
    }
    None
}

#[test]
fn turning_routes_finish_where_the_module_speed_left_rounds_below_zero() {
    let radius = tempo_core::portable_math::hypot(MODULE_OFFSET_M, MODULE_OFFSET_M);
    assert!(MODULE_SPEED_MPS - MODULE_SPEED_MPS / radius * radius < 0.0);
    let hairpin: &[[f64; 2]] = &[[9.0, 6.5], [9.0, 4.0], [3.0, 4.0]];
    let slalom: &[[f64; 2]] = &[[5.0, 5.5], [9.0, 2.5], [13.0, 6.0]];
    for (name, start, targets, heading) in [
        ("hairpin", [2.0, 6.5], hairpin, std::f64::consts::PI),
        ("slalom", [1.5, 2.0], slalom, std::f64::consts::FRAC_PI_2),
    ] {
        let drivetrain = |offset_m| Drivetrain {
            module_speed_mps: MODULE_SPEED_MPS,
            offset_m,
            leg_speed_mps: 5.5,
            turn_acceleration: [[0.0, 25.6], [5.8, 25.2], [6.9, 13.0], [7.7, 0.8]],
        };
        let finish =
            |offset_m| completes_at(&route(start, targets, heading, drivetrain(offset_m)), None);
        let (below, beside) = (finish(MODULE_OFFSET_M), finish(MODULE_OFFSET_M + 1e-5));
        let (below, beside) = (
            below.unwrap_or_else(|| panic!("{name} never finishes")),
            beside.unwrap_or_else(|| panic!("{name} never finishes 10 um further out")),
        );
        assert!(
            (below - beside).abs() <= 2.0 * TICK_S,
            "{name}: {below} s against {beside} s"
        );
    }
}

/// Hits that turn the robot up to 3 rad and shove it 0.6 m, at eight times
/// along a slalom whose legs drive at the module speed, cost it no more than
/// 1.5 s.
#[test]
fn a_route_finishes_after_a_hit_that_spins_the_robot() {
    let slalom = route(
        [1.5, 2.0],
        &[[5.0, 5.5], [9.0, 2.5], [13.0, 6.0]],
        std::f64::consts::FRAC_PI_2,
        Drivetrain {
            module_speed_mps: 4.0,
            offset_m: 0.3,
            leg_speed_mps: 4.0,
            turn_acceleration: [[0.0, 25.6], [2.9, 25.2], [3.5, 13.0], [3.95, 0.8]],
        },
    );
    let undisturbed = completes_at(&slalom, None).expect("the slalom finishes");
    for fifths in 1..=8 {
        for spin_rad in [-3.0, -2.0, 2.0, 3.0] {
            for sideways_m in [-0.6, 0.0, 0.6] {
                let hit = Hit {
                    at_s: 0.4 * f64::from(fifths),
                    spin_rad,
                    sideways_m,
                };
                let finished = completes_at(&slalom, Some(hit));
                assert!(
                    finished.is_some_and(|t| t < undisturbed + 1.5),
                    "{spin_rad} rad and {sideways_m} m at {} s: {finished:?} against {undisturbed} s",
                    hit.at_s
                );
            }
        }
    }
}
