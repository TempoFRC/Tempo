//! A leg with rotation targets and a Rotation Lock, entered through the
//! junction after a leg that crosses terrain. The route runs on the REBUILT
//! pack as the Python binding serializes it for the guides' swerve (MK4i L2,
//! Kraken X60 FOC, 55 kg, 0.71 m frame with 0.09 m bumpers): from
//! (1.935, 4.73) over `bumpLeft` at (4.626, 5.559) to (7.644, 3.059), then
//! around the far hub to (13.585, 4.875) facing 0.7127 rad, the second leg
//! turning to -2.3603 rad by `first` of its path and to 0 rad by 46.69%,
//! with a Lock from 50.37% to 83.04%.
//!
//! The junction's first speed, 3.82 m/s on the chord between the waypoints,
//! leaves 0.39 s to the first target at 16.95%, where the turn takes 0.58 s.
//! The robot keeps moving through the waypoint and brakes on the second leg
//! for the turn. With the target at 5% of the path, 0.5 m in, nearer than
//! the robot brakes in, it stops at the waypoint and turns there.

#![allow(clippy::disallowed_methods)]

use std::sync::Arc;

use serde_json::{json, Value};
use tempo_core::auto_log::{item, LogEvent};
use tempo_core::auto_runtime::{route_from_json, AutoPhase, AutoRuntime, AutoTick, AutoTickInputs};
use tempo_core::field::{parse_game_pack, wrap_pi, Alliance, GamePack, Pose2d};
use tempo_core::sim_physics::{SimPhysics, SimPhysicsConfig};

const TICK_S: f64 = 0.02;

/// The waypoint between the two legs.
const WAYPOINT: [f64; 2] = [7.644, 3.059];

fn pack() -> Arc<GamePack> {
    let toml = std::fs::read_to_string(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../assets/fields/rebuilt-2026.toml"
    ))
    .expect("read rebuilt-2026.toml");
    Arc::new(parse_game_pack(&toml).expect("pack parses"))
}

fn route(first: f64) -> String {
    let leg = |target: [f64; 2], rotation: Value| {
        json!({
            "target": target,
            "constraints": [4.571056096067638, 8.81919, 8.81919, 0.0, 0.0, 0.0],
            "rotation": rotation,
            "runBefore": [], "runDuring": [], "runAfter": [], "triggers": [],
            "hasUntil": false,
            "followBase": "TRAJECTORY",
            "followScalar": 0.0,
            "curveStyle": "SMOOTH"
        })
    };
    let mut over_the_bump = leg(
        WAYPOINT,
        json!({"startHeadingRad": 0.0, "faceTravel": false, "freeHeading": true,
               "keyframes": []}),
    );
    over_the_bump["crossings"] = json!([{
        "id": "bumpLeft", "allowanceM": 0.0, "target": {"xM": 4.626, "yM": 5.559}
    }]);
    let mut locked = leg(
        [13.585, 4.875],
        json!({"startHeadingRad": 0.0, "faceTravel": false, "keyframes": [
            [first, -2.3603, null], [0.4669, 0.0, null], [1.0, 0.7127, null]
        ]}),
    );
    locked["junction"] = json!({"type": "smooth", "fraction": 1.0});
    locked["rotationLocks"] =
        json!([{"at": 0.5037, "kind": "lock"}, {"at": 0.8304, "kind": "key"}]);
    json!({
        "schema": "tempo.sequencing-route/v1",
        "route": "runtime",
        "startPose": [1.935, 4.73, 0.0],
        "originAlliance": "BLUE",
        "config": serde_json::from_str::<Value>(CONFIG).expect("config parses"),
        "avoidZoneMask": "0",
        "segments": [over_the_bump, locked]
    })
    .to_string()
}

/// The route's config block as the binding writes it.
const CONFIG: &str = r#"{"commandCeilings": [4.571056096067638, 8.81919, 8.81919, 10.774082542378444, 28.34237166123131], "driveAcceleration": {"currentSlope": 0.06972077290069163, "restMps2": 11.191908570717201, "topMps": 4.571056096067638, "voltageSlope": 19.796598281862217}, "followerLatencyEstimated": true, "followerLatencyS": 0.02019294159043912, "footprint": [[0.44499999999999995, -0.44499999999999995], [0.44499999999999995, 0.44499999999999995], [-0.44499999999999995, 0.44499999999999995], [-0.44499999999999995, -0.44499999999999995]], "footprintPlainCircle": false, "gains": [8.0, 0.0, 0.0, 6.0, 0.0, 0.0], "maxAngularVelocityRadS": 10.774082542378444, "moduleSpeed": [4.571056096067638, 0.4242640687119285, [[0.0, 28.34237166123131], [0.7300992375663593, 28.34237166123131], [1.3967115849095557, 28.34237166123131], [1.9998370420295917, 28.34237166123131], [2.539475608926465, 28.34237166123131], [3.015627285600178, 28.34237166123131], [3.4282920720507284, 28.34237166123131], [3.7774699682781177, 28.34237166123131], [4.0631609742823445, 28.34237166123131], [4.285365090063411, 18.175845747290275], [4.444082315621315, 8.078153665462338], [4.539312650956057, 2.0195384163655983]]], "obstacleMarginM": 0.1, "outputAngularAccelerationRadS2": 28.34237166123131, "preplanAhead": 2, "replan": {"asyncReplan": false, "blendDurationS": 0.25, "enabled": true, "minIntervalS": 0.1, "trackingErrorThresholdM": 0.2517300141024109}, "robotRadiusM": 0.6293250352560272, "rotationTolRad": 0.05235987755982989, "translationTolM": 0.05}"#;

/// One driven route: every tick's time, pose and speed.
struct Drive {
    ticks: Vec<(f64, Pose2d, f64)>,
}

/// Drive the route on a lag-free sim until it completes. Each leg arrives
/// within 5 cm, no leg fails and nothing is warned of.
fn drive(json: &str) -> Drive {
    let (mut config, start, segments) = route_from_json(json).expect("route parses");
    config.planning_mode = tempo_core::auto_runtime::PlanningMode::Replay;
    let mut rt = AutoRuntime::new(pack(), config, start, segments, Alliance::Blue);
    rt.set_log_mask((1 << item::COUNT) - 1);
    let mut sim = SimPhysics::new(
        rt.runtime_start_pose(),
        SimPhysicsConfig {
            tick_s: TICK_S,
            motor_lag_tau_s: 0.0,
            accel_limit_mps2: 0.0,
            odom_sigma_xy_m: 0.0,
            odom_sigma_theta_rad: 0.0,
            loop_jitter_sigma_s: 0.0,
            seed: 7,
        },
    );
    let mut pose = rt.runtime_start_pose();
    let mut ticks = Vec::new();
    let mut trouble = Vec::new();
    let mut t = 0.0;
    while t < 15.0 && !rt.is_complete() {
        let cmd = loop {
            match rt.tick(pose, t, AutoTickInputs::default()) {
                AutoTick::Command(cmd) => break cmd,
                AutoTick::NeedsFreshInputs => continue,
            }
        };
        if rt.phase() == AutoPhase::Driving {
            if let Some(target) = rt.current_segment_target() {
                if (pose.x_m - target.x_m).hypot(pose.y_m - target.y_m) <= 0.05 {
                    rt.notify_segment_arrived_by_tolerance(t);
                }
            }
        } else if matches!(rt.phase(), AutoPhase::PreBlocking | AutoPhase::PostBlocking) {
            rt.notify_blocking_done(t);
        }
        let log = rt.log_events();
        while let Some(event) = log.pop() {
            match event {
                LogEvent::Warning { text, .. } => trouble.push(text),
                LogEvent::GiveUp { leg, cause, .. } => {
                    trouble.push(format!("leg {leg} gave up: {cause:?}"));
                }
                _ => {}
            }
        }
        let next = sim.step(cmd).reported_pose;
        let speed = (next.x_m - pose.x_m).hypot(next.y_m - pose.y_m) / TICK_S;
        ticks.push((t, pose, speed));
        pose = next;
        t += TICK_S;
    }
    assert!(rt.is_complete(), "the route finishes");
    assert!(rt.failed_segments().is_empty(), "no leg fails");
    assert!(rt.skipped_segments().is_empty(), "no leg is skipped");
    assert!(trouble.is_empty(), "{trouble:#?}");
    assert!((pose.x_m - 13.585).hypot(pose.y_m - 4.875) < 0.06);
    assert!(wrap_pi(pose.theta_rad - 0.7127).abs() < 0.06);
    Drive { ticks }
}

impl Drive {
    /// The slowest the robot drives within 0.3 m of the waypoint between
    /// the legs.
    fn speed_through_the_waypoint(&self) -> f64 {
        self.ticks
            .iter()
            .filter(|(_, pose, _)| (pose.x_m - WAYPOINT[0]).hypot(pose.y_m - WAYPOINT[1]) < 0.3)
            .map(|&(_, _, speed)| speed)
            .fold(f64::INFINITY, f64::min)
    }

    fn duration_s(&self) -> f64 {
        self.ticks.last().unwrap().0 + TICK_S
    }
}

/// The reported route flows through its waypoint: the robot is never slower
/// than 1.5 m/s within 0.3 m of it, and the route takes under 5.7 s.
#[test]
fn a_locked_leg_is_entered_at_speed_where_it_has_a_plan_at_speed() {
    let driven = drive(&route(0.1695));
    let through = driven.speed_through_the_waypoint();
    assert!(through > 1.5, "passes the waypoint at {through} m/s");
    assert!(driven.duration_s() < 5.7, "takes {} s", driven.duration_s());
}

/// A first target 0.5 m into the leg leaves no room to brake for its turn:
/// the robot comes to rest at the waypoint, turns there and drives on, with
/// no leg failed and no warning.
#[test]
fn a_locked_leg_is_entered_from_rest_where_its_first_turn_is_too_near() {
    let driven = drive(&route(0.05));
    let through = driven.speed_through_the_waypoint();
    assert!(through < 0.3, "passes the waypoint at {through} m/s");
    assert!(driven.duration_s() < 6.1, "takes {} s", driven.duration_s());
}
