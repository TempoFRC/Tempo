//! A connecting drive ends on the next route's authored start pose, heading
//! included, on a holonomic drive: it replans from where the robot is to the
//! start the route authors, whether or not the route's first waypoint names a
//! heading. A tank drive's heading follows its path, so its drive requires the
//! start heading only when the route names one.
//!
//! The drive case is the keep-in page's Setlist: a robot leaving the barge
//! route facing 0 deg drives to the reef route's start at (5.8, 3.0) facing
//! 90 deg, then drives the reef route, whose first waypoint names no heading,
//! inside the reef zone grown by 1.0 m. Starting that route turned 90 deg
//! from its start, the 0.89 m robot would have to turn where its corners leave
//! the keep-in, and the leg would have no route under the robot's angular
//! acceleration limit.

#![allow(clippy::disallowed_methods)]

use std::f64::consts::FRAC_PI_2;
use std::sync::Arc;

use serde_json::{json, Value};
use tempo_core::auto_runtime::{route_from_json, AutoPhase, AutoRuntime, AutoTick, AutoTickInputs};
use tempo_core::field::{parse_game_pack, wrap_pi, Alliance, GamePack, Pose2d};
use tempo_core::sim_physics::{SimPhysics, SimPhysicsConfig};

/// the guides' robot's limits: 4.57 m/s and 10.79 m/s^2
const LIMITS: [f64; 6] = [4.571056096067638, 10.791, 10.791, 0.0, 0.0, 0.0];

fn teaching_pack() -> Arc<GamePack> {
    let toml = std::fs::read_to_string(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../website/public/examples/reefscape-2025.toml"
    ))
    .expect("read the REEFSCAPE 2025 pack");
    Arc::new(parse_game_pack(&toml).expect("pack parses"))
}

/// the route template the bindings hand the connector op: the guides' swerve
/// with its derived angular limits
fn template() -> Value {
    json!({
        "schema": "tempo.sequencing-route/v1",
        "route": "runtime",
        "originAlliance": "BLUE",
        "config": {
            "robotRadiusM": 0.6293250352560272,
            "obstacleMarginM": 0.1,
            "gains": [8.0, 0.0, 0.0, 6.0, 0.0, 0.0],
            "replan": {
                "enabled": true,
                "trackingErrorThresholdM": 0.2517300141024109,
                "minIntervalS": 0.1,
                "blendDurationS": 0.25,
                "asyncReplan": false
            },
            "translationTolM": 0.05,
            "rotationTolRad": 0.05235987755982989,
            "preplanAhead": 2,
            "maxAngularVelocityRadS": 10.774082542378444,
            "followerLatencyS": 0.02019294159043912,
            "outputAngularAccelerationRadS2": 34.67920892920406,
            "footprint": [
                [0.445, -0.445], [0.445, 0.445], [-0.445, 0.445], [-0.445, -0.445]
            ],
            "footprintPlainCircle": false
        },
        "avoidZoneMask": "0"
    })
}

fn connector(start: [f64; 3], entry: [f64; 3], free: bool, differential: bool) -> Value {
    tempo_core::authoring::query(
        &json!({"op": "connector", "route": template(), "start": start, "entry": entry,
            "freeHeading": free, "differential": differential, "trackM": 0.6,
            "constraints": LIMITS}),
        None,
    )
    .expect("the connector builds")
}

/// the pose at every tick of `route` driven on a lag-free sim from `from`
/// until it completes or 10 s pass, and the legs it skipped
fn drive(route: &Value, from: Pose2d) -> (Pose2d, Vec<u32>) {
    let (mut config, start, segments) = route_from_json(&route.to_string()).expect("route parses");
    config.planning_mode = tempo_core::auto_runtime::PlanningMode::Replay;
    let tolerance = config.default_rotation_tolerance_rad;
    let mut rt = AutoRuntime::new(teaching_pack(), config, start, segments, Alliance::Blue);
    let mut sim = SimPhysics::new(
        from,
        SimPhysicsConfig {
            tick_s: 0.02,
            motor_lag_tau_s: 0.0,
            accel_limit_mps2: 0.0,
            odom_sigma_xy_m: 0.0,
            odom_sigma_theta_rad: 0.0,
            loop_jitter_sigma_s: 0.0,
            seed: 3,
        },
    );
    let mut pose = from;
    let mut t = 0.0;
    while t < 10.0 && !rt.is_complete() {
        let cmd = loop {
            match rt.tick(pose, t, AutoTickInputs::default()) {
                AutoTick::Command(cmd) => break cmd,
                AutoTick::NeedsFreshInputs => continue,
            }
        };
        if rt.phase() == AutoPhase::Driving {
            if let (Some(target), heading) =
                (rt.current_segment_target(), rt.current_target_heading_rad())
            {
                let turned =
                    heading.map_or(true, |h| wrap_pi(pose.theta_rad - h).abs() <= tolerance);
                if (pose.x_m - target.x_m).hypot(pose.y_m - target.y_m) <= 0.05 && turned {
                    rt.notify_segment_arrived_by_tolerance(t);
                }
            }
        } else if matches!(rt.phase(), AutoPhase::PreBlocking | AutoPhase::PostBlocking) {
            rt.notify_blocking_done(t);
        }
        pose = sim.step(cmd).reported_pose;
        t += 0.02;
    }
    assert!(rt.is_complete(), "the route finishes");
    (pose, rt.skipped_segments().to_vec())
}

#[test]
fn a_holonomic_connector_requires_the_start_heading_of_a_free_heading_route() {
    let route = connector([9.25, 5.0, 0.0], [5.8, 3.0, FRAC_PI_2], true, false);
    let rotation = &route["segments"][0]["rotation"];
    assert_eq!(rotation["keyframes"], json!([[1.0, FRAC_PI_2, null]]));
    assert!(rotation.get("freeHeading").is_none());
}

#[test]
fn a_tank_connector_to_a_free_heading_route_requires_no_heading() {
    let route = connector([9.25, 5.0, 0.0], [5.8, 3.0, FRAC_PI_2], true, true);
    let rotation = &route["segments"][0]["rotation"];
    assert_eq!(rotation["keyframes"], json!([]));
    assert_eq!(rotation["freeHeading"], json!(true));
    let named = connector([9.25, 5.0, 0.0], [5.8, 3.0, FRAC_PI_2], false, true);
    assert_eq!(
        named["segments"][0]["rotation"]["keyframes"],
        json!([[1.0, FRAC_PI_2, null]])
    );
}

#[test]
fn the_connector_arrives_facing_the_route_start_and_the_keep_in_route_then_drives() {
    let from = Pose2d::new(9.25, 5.0, 0.0);
    let (end, skipped) = drive(
        &connector(
            [from.x_m, from.y_m, from.theta_rad],
            [5.8, 3.0, FRAC_PI_2],
            true,
            false,
        ),
        from,
    );
    assert!(skipped.is_empty(), "the connecting drive plans");
    assert!(
        (end.x_m - 5.8).hypot(end.y_m - 3.0) <= 0.06,
        "ends at ({}, {})",
        end.x_m,
        end.y_m
    );
    assert!(
        wrap_pi(end.theta_rad - FRAC_PI_2).abs() <= 3f64.to_radians(),
        "ends facing {} deg",
        end.theta_rad.to_degrees()
    );

    let mut reef = template();
    reef["startPose"] = json!([5.8, 3.0, FRAC_PI_2]);
    reef["segments"] = json!([{
        "target": [3.2, 4.03],
        "constraints": LIMITS,
        "rotation": {"startHeadingRad": FRAC_PI_2, "faceTravel": false,
            "freeHeading": true, "keyframes": []},
        "runBefore": [], "runDuring": [], "runAfter": [], "triggers": [],
        "keepIn": [{"type": "rect", "minX": 2.657, "minY": 2.065, "maxX": 6.321, "maxY": 5.987}],
        "hasUntil": false, "followBase": "TRAJECTORY", "followScalar": 0.0,
        "curveStyle": "SMOOTH"
    }]);
    let (end, skipped) = drive(&reef, end);
    assert!(
        skipped.is_empty(),
        "the keep-in route plans from where the drive left the robot"
    );
    assert!(
        (end.x_m - 3.2).hypot(end.y_m - 4.03) <= 0.06,
        "ends at ({}, {})",
        end.x_m,
        end.y_m
    );
}
