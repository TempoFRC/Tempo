//! The rotation-targeting reference page's first leg plans and drives under
//! the angular acceleration its robot's drivetrain gives. It runs from
//! (7.58, 5.85) facing 180 deg to the reef branch pose (5.13, 5.03) facing
//! -120 deg, facing -135 deg at half its path, for the guides' 0.89 m square
//! robot on the REEFSCAPE 2025 pack. The robot config states no angular
//! acceleration limit, so the leg plans its turns within the one its commands
//! obey (`outputAngularAccelerationRadS2`, 34.7 rad/s^2 for this robot: its
//! grip-limited 10.79 m/s^2 through the 0.424 m module offset against a
//! uniform plate over the 0.89 m bumper outline), and the robot keeps up with the
//! planned heading. At the goal the robot's front presses into the reef face;
//! the outline along the way presses no deeper than there.

#![allow(clippy::disallowed_methods)]

use std::sync::Arc;

use tempo_core::auto_runtime::{route_from_json, AutoPhase, AutoRuntime, AutoTick, AutoTickInputs};
use tempo_core::field::{parse_game_pack, wrap_pi, Alliance, GamePack, Pose2d};
use tempo_core::sim_physics::{SimPhysics, SimPhysicsConfig};

const TICK_S: f64 = 0.02;

/// The branch pose's heading, -120 deg.
const BRANCH_HEADING_RAD: f64 = -2.0943951023931953;

fn teaching_pack() -> Arc<GamePack> {
    let toml = std::fs::read_to_string(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../website/public/examples/reefscape-2025.toml"
    ))
    .expect("read the REEFSCAPE 2025 pack");
    Arc::new(parse_game_pack(&toml).expect("pack parses"))
}

/// The leg as the Python binding serializes the page's route for the guides'
/// swerve (MK4i L2, Kraken X60 FOC, 55 kg, 0.71 m frame with 0.09 m bumpers).
/// `keyframes` is the leg's rotation, as `[fraction, heading, cap]` rows.
fn route(keyframes: serde_json::Value) -> String {
    serde_json::json!({
        "schema": "tempo.sequencing-route/v1",
        "route": "runtime",
        "startPose": [7.58, 5.85, std::f64::consts::PI],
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
            "target": [5.13, 5.03],
            "constraints": [4.571056096067638, 10.791, 10.791, 0.0, 0.0, 0.0],
            "rotation": {
                "startHeadingRad": std::f64::consts::PI,
                "faceTravel": false,
                "keyframes": keyframes
            },
            "runBefore": [], "runDuring": [], "runAfter": [], "triggers": [],
            "hasUntil": false,
            "followBase": "TRAJECTORY",
            "followScalar": 0.0,
            "curveStyle": "SMOOTH"
        }]
    })
    .to_string()
}

/// The pose at every tick of the route driven on a lag-free sim until it
/// completes or 10 s pass, whether it completed, and the most the heading
/// trailed the planned heading while the leg drove. The leg arrives within
/// 5 cm and 3 deg, the route's tolerances.
fn drive(json: &str) -> (Vec<Pose2d>, bool, f64) {
    let (mut config, start, segments) = route_from_json(json).expect("route parses");
    config.planning_mode = tempo_core::auto_runtime::PlanningMode::Replay;
    let mut rt = AutoRuntime::new(teaching_pack(), config, start, segments, Alliance::Blue);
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
    let mut t = 0.0;
    let mut trailed: f64 = 0.0;
    while t < 10.0 && !rt.is_complete() {
        let cmd = loop {
            match rt.tick(pose, t, AutoTickInputs::default()) {
                AutoTick::Command(cmd) => break cmd,
                AutoTick::NeedsFreshInputs => continue,
            }
        };
        if rt.phase() == AutoPhase::Driving {
            if let Some(planned) = rt.current_target_state(t) {
                trailed = trailed.max(wrap_pi(pose.theta_rad - planned.target_heading_rad).abs());
            }
            if let Some(target) = rt.current_segment_target() {
                if (pose.x_m - target.x_m).hypot(pose.y_m - target.y_m) <= 0.05
                    && wrap_pi(pose.theta_rad - BRANCH_HEADING_RAD).abs() <= 3f64.to_radians()
                {
                    rt.notify_segment_arrived_by_tolerance(t);
                }
            }
        } else if matches!(rt.phase(), AutoPhase::PreBlocking | AutoPhase::PostBlocking) {
            rt.notify_blocking_done(t);
        }
        poses.push(pose);
        pose = sim.step(cmd).reported_pose;
        t += TICK_S;
    }
    poses.push(pose);
    (poses, rt.is_complete(), trailed)
}

/// The heading at half the distance driven along `poses`.
fn heading_at_half_distance(poses: &[Pose2d]) -> f64 {
    let step = |pair: &[Pose2d]| (pair[1].x_m - pair[0].x_m).hypot(pair[1].y_m - pair[0].y_m);
    let total: f64 = poses.windows(2).map(step).sum();
    let mut run = 0.0;
    for (i, pair) in poses.windows(2).enumerate() {
        run += step(pair);
        if run >= total / 2.0 {
            return poses[i + 1].theta_rad;
        }
    }
    poses.last().unwrap().theta_rad
}

/// The REEFSCAPE 2025 pack's reef hexagon.
const REEF: [[f64; 2]; 6] = [
    [5.321, 4.506],
    [4.489, 4.987],
    [3.657, 4.506],
    [3.657, 3.546],
    [4.489, 3.065],
    [5.321, 3.546],
];

/// How deep the robot's 0.89 m square outline at `pose` overlaps the reef:
/// the shortest move that parts them, by separating axes, 0 when apart.
fn reef_depth(pose: &Pose2d) -> f64 {
    let (sin, cos) = pose.theta_rad.sin_cos();
    let robot: Vec<[f64; 2]> = [
        [0.445, -0.445],
        [0.445, 0.445],
        [-0.445, 0.445],
        [-0.445, -0.445],
    ]
    .iter()
    .map(|[x, y]| [pose.x_m + x * cos - y * sin, pose.y_m + x * sin + y * cos])
    .collect();
    let axes = |shape: &[[f64; 2]]| -> Vec<[f64; 2]> {
        (0..shape.len())
            .map(|i| {
                let (a, b) = (shape[i], shape[(i + 1) % shape.len()]);
                let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
                let length = dx.hypot(dy);
                [-dy / length, dx / length]
            })
            .collect()
    };
    let span = |shape: &[[f64; 2]], axis: [f64; 2]| {
        shape
            .iter()
            .map(|p| p[0] * axis[0] + p[1] * axis[1])
            .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), d| {
                (lo.min(d), hi.max(d))
            })
    };
    axes(&robot)
        .into_iter()
        .chain(axes(&REEF))
        .map(|axis| {
            let (a, b) = (span(&robot, axis), span(&REEF, axis));
            (a.1.min(b.1) - a.0.max(b.0)).max(0.0)
        })
        .fold(f64::INFINITY, f64::min)
}

fn assert_arrives_at_the_branch(poses: &[Pose2d], completed: bool) {
    assert!(completed, "the route finishes");
    let end = poses.last().unwrap();
    assert!(
        (end.x_m - 5.13).hypot(end.y_m - 5.03) < 0.06,
        "ends at ({}, {})",
        end.x_m,
        end.y_m
    );
    assert!(
        wrap_pi(end.theta_rad - BRANCH_HEADING_RAD).abs() < 0.06,
        "ends facing {} deg",
        end.theta_rad.to_degrees()
    );
}

/// The deepest the robot's outline presses into the reef along `poses`, no
/// deeper than where it stops.
fn assert_no_deeper_than_at_the_goal(poses: &[Pose2d]) {
    let goal = reef_depth(poses.last().unwrap());
    let deepest = poses.iter().map(reef_depth).fold(0.0, f64::max);
    assert!(
        deepest <= goal + 0.005,
        "presses {deepest} m into the reef on the way, {goal} m at the goal"
    );
}

#[test]
fn the_page_leg_with_its_rotation_target_drives() {
    let target = (-135f64).to_radians();
    let (poses, completed, trailed) = drive(&route(serde_json::json!([
        [0.5, target, null],
        [1.0, BRANCH_HEADING_RAD, null]
    ])));
    assert!(
        trailed < 5f64.to_radians(),
        "trails the planned heading by {} deg",
        trailed.to_degrees()
    );
    assert_arrives_at_the_branch(&poses, completed);
    assert_no_deeper_than_at_the_goal(&poses);
    let half = heading_at_half_distance(&poses);
    assert!(
        wrap_pi(half - target).abs() < 0.1,
        "faces {} deg at half the path",
        half.to_degrees()
    );
}

#[test]
fn the_same_leg_without_its_rotation_target_drives() {
    let (poses, completed, _) = drive(&route(serde_json::json!([[1.0, BRANCH_HEADING_RAD, null]])));
    assert_arrives_at_the_branch(&poses, completed);
    assert_no_deeper_than_at_the_goal(&poses);
}
