//! A rotation target on a leg that crosses terrain at a target point is
//! reached at its fraction of the leg's path. The leg runs on the REBUILT
//! pack from (1.524, 6.72) facing 0 deg to (10.099, 4.37), which names no
//! heading, over `bumpLeft` at (4.626, 5.559), for the guides' 0.89 m square
//! swerve. The crossing names no heading, so the robot holds one heading
//! from where it meets the crossing's line until its body clears the bump,
//! between about 21% and 55% of the path. The turn toward a rotation target
//! due after the bump is made before and after it, and a rotation target due
//! on the bump is reached before the robot enters.

#![allow(clippy::disallowed_methods)]

use std::sync::Arc;

use tempo_core::auto_log::{item, LogEvent};
use tempo_core::auto_runtime::{route_from_json, AutoPhase, AutoRuntime, AutoTick, AutoTickInputs};
use tempo_core::field::{parse_game_pack, wrap_pi, Alliance, GamePack, Pose2d};
use tempo_core::sim_physics::{SimPhysics, SimPhysicsConfig};

const TICK_S: f64 = 0.02;

/// The heading the reported route's rotation target names, -89.966 deg.
const TARGET_RAD: f64 = -1.5702029148476443;

/// `bumpLeft` on the REBUILT pack, as `[min, max]` corners.
const BUMP: [[f64; 2]; 2] = [[4.061, 4.633], [5.19, 6.485]];

fn pack() -> Arc<GamePack> {
    let toml = std::fs::read_to_string(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../assets/fields/rebuilt-2026.toml"
    ))
    .expect("read rebuilt-2026.toml");
    Arc::new(parse_game_pack(&toml).expect("pack parses"))
}

/// The leg as the Python binding serializes it for the guides' swerve
/// (MK4i L2, Kraken X60 FOC, 55 kg, 0.71 m frame with 0.09 m bumpers), with
/// its rotation target at `fraction` of the path.
fn route(fraction: f64) -> String {
    serde_json::json!({
        "schema": "tempo.sequencing-route/v1",
        "route": "runtime",
        "startPose": [1.524, 6.72, 0.0],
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
        "avoidZoneMask": "0",
        "segments": [{
            "target": [10.099, 4.37],
            "constraints": [4.571056096067638, 10.791, 10.791, 0.0, 0.0, 0.0],
            "rotation": {
                "startHeadingRad": 0.0,
                "faceTravel": false,
                "keyframes": [[fraction, TARGET_RAD, null]]
            },
            "crossings": [{
                "id": "bumpLeft", "allowanceM": 0.0,
                "target": {"xM": 4.626, "yM": 5.559}
            }],
            "runBefore": [], "runDuring": [], "runAfter": [], "triggers": [],
            "hasUntil": false,
            "followBase": "TRAJECTORY",
            "followScalar": 0.0,
            "curveStyle": "SMOOTH"
        }]
    })
    .to_string()
}

/// One driven route: the pose at every tick with the fraction of the driven
/// distance covered there.
struct Drive {
    poses: Vec<(f64, Pose2d)>,
}

/// Drive the route on a lag-free sim until it completes. The leg arrives
/// within 5 cm; it completes with no leg failed and no warning logged.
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
    let mut poses = Vec::new();
    let mut warnings = Vec::new();
    let mut t = 0.0;
    while t < 10.0 && !rt.is_complete() {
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
            if let LogEvent::Warning { text, .. } = event {
                warnings.push(text);
            }
        }
        poses.push(pose);
        pose = sim.step(cmd).reported_pose;
        t += TICK_S;
    }
    poses.push(pose);
    assert!(rt.is_complete(), "the route finishes");
    assert!(rt.failed_segments().is_empty(), "no leg fails");
    assert!(warnings.is_empty(), "{warnings:#?}");
    let step = |pair: &[Pose2d]| (pair[1].x_m - pair[0].x_m).hypot(pair[1].y_m - pair[0].y_m);
    let total: f64 = poses.windows(2).map(step).sum();
    let mut run = 0.0;
    let mut fractions = vec![0.0];
    for pair in poses.windows(2) {
        run += step(pair);
        fractions.push(run / total);
    }
    Drive {
        poses: fractions.into_iter().zip(poses).collect(),
    }
}

impl Drive {
    /// The robot's center passes within 5 cm of the crossing's target point
    /// and drives the bump from its near edge to its far one.
    fn assert_crosses_at_the_target(&self) {
        let nearest = self
            .poses
            .iter()
            .map(|(_, pose)| (pose.x_m - 4.626).hypot(pose.y_m - 5.559))
            .fold(f64::INFINITY, f64::min);
        assert!(
            nearest < 0.05,
            "passes {nearest} m from the crossing target"
        );
        let on_bump = |pose: &Pose2d| pose.y_m > BUMP[0][1] && pose.y_m < BUMP[1][1];
        assert!(self
            .poses
            .iter()
            .filter(|(_, pose)| pose.x_m > BUMP[0][0] && pose.x_m < BUMP[1][0])
            .all(|(_, pose)| on_bump(pose)));
        let end = self.poses.last().unwrap().1;
        assert!((end.x_m - 10.099).hypot(end.y_m - 4.37) < 0.06);
    }

    /// The heading the robot keeps while its center is over the bump, held
    /// within 0.5 deg.
    fn heading_on_the_bump(&self) -> f64 {
        let on_bump: Vec<_> = self
            .poses
            .iter()
            .filter(|(_, pose)| pose.x_m > BUMP[0][0] && pose.x_m < BUMP[1][0])
            .map(|(_, pose)| pose.theta_rad)
            .collect();
        assert!(on_bump.len() > 5);
        for heading in &on_bump {
            assert!(
                wrap_pi(heading - on_bump[0]).abs() < 0.5f64.to_radians(),
                "turns from {} deg to {} deg on the bump",
                on_bump[0].to_degrees(),
                heading.to_degrees()
            );
        }
        on_bump[0]
    }

    /// Every pose from `fraction` of the driven distance on faces the
    /// rotation target within `within_deg`.
    fn assert_faces_the_target_from(&self, fraction: f64, within_deg: f64) {
        for (at, pose) in self.poses.iter().filter(|(at, _)| *at >= fraction) {
            assert!(
                wrap_pi(pose.theta_rad - TARGET_RAD).abs() < within_deg.to_radians(),
                "faces {} deg at {at} of the path",
                pose.theta_rad.to_degrees()
            );
        }
    }
}

#[test]
fn a_rotation_target_past_the_crossing_is_reached_at_its_fraction() {
    let driven = drive(&route(0.7523));
    driven.assert_crosses_at_the_target();
    // part of the turn is made before the bump and the rest after it
    let held = driven.heading_on_the_bump().to_degrees();
    assert!(held < -30.0 && held > -80.0, "holds {held} deg on the bump");
    driven.assert_faces_the_target_from(0.7523, 2.5);
    driven.assert_faces_the_target_from(0.85, 1.0);
}

#[test]
fn a_rotation_target_near_the_end_of_a_crossing_leg_is_reached_at_its_fraction() {
    let driven = drive(&route(0.95));
    driven.assert_crosses_at_the_target();
    driven.heading_on_the_bump();
    driven.assert_faces_the_target_from(0.95, 2.5);
}

#[test]
fn a_rotation_target_due_on_the_bump_is_reached_before_the_robot_enters() {
    let driven = drive(&route(0.35));
    driven.assert_crosses_at_the_target();
    let held = driven.heading_on_the_bump();
    assert!(
        wrap_pi(held - TARGET_RAD).abs() < 3f64.to_radians(),
        "holds {} deg on the bump",
        held.to_degrees()
    );
    driven.assert_faces_the_target_from(0.35, 3.0);
}
