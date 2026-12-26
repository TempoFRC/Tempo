//! A robot shoved across its path just before a waypoint, inside a drivetrain
//! that takes time to answer its commands, comes back toward the waypoint.

#![allow(clippy::disallowed_methods)]

use std::sync::Arc;
use std::time::{Duration, Instant};

use serde_json::json;
use tempo_core::auto_runtime::{route_from_json, AutoPhase, AutoRuntime, AutoTick, AutoTickInputs};
use tempo_core::field::{parse_game_pack, Alliance, Pose2d};
use tempo_core::portable_math::PortableMath;

#[path = "support/swerve_plant.rs"]
mod swerve_plant;

const PACK: &str = r#"
[meta]
name = "Open"
year = 2026
version = 1

[field]
lengthM = 16.0
widthM = 8.0
origin = "alwaysBlue"
symmetry = "none"
"#;
const LOOP_S: f64 = 0.02;
/// a shove of 3 m/s across the robot's way for a quarter second, as from a
/// robot that drives into its side
const SHOVE_MPS: f64 = 3.0;
const SHOVE_S: f64 = 0.25;
/// how long before the robot would reach the waypoint the shove starts, so it
/// ends with 0.2 s left
const BEFORE_S: f64 = 0.45;
/// a robot this close (m) to a waypoint has passed it
const PASSED_M: f64 = 0.05;

struct Drive {
    time_s: f64,
    /// how near the robot came to each waypoint, and when
    nearest: Vec<(f64, f64)>,
    poses: Vec<Pose2d>,
}

fn route(points: &[(f64, f64)]) -> String {
    let segments: Vec<_> = points[1..]
        .iter()
        .enumerate()
        .map(|(i, &(x, y))| {
            let mut leg = json!({
                "target": [x, y], "constraints": [4.5, 6.0, 8.0, 0.0, 0.0, 0.0],
                "rotation": {"startHeadingRad": 0.0, "faceTravel": false, "keyframes": []},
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
        "originAlliance": "BLUE", "startPose": [points[0].0, points[0].1, 0.0],
        "config": {
            "planningMode": "replay", "robotRadiusM": 0.45,
            "gains": [8.0, 0.0, 0.0, 6.0, 0.0, 0.0],
            "replan": {"enabled": true, "trackingErrorThresholdM": 0.25,
                "minIntervalS": 0.1, "blendDurationS": 0.25, "asyncReplan": false,
                "mode": "NEW_PATH"},
            "translationTolM": 0.05, "rotationTolRad": 0.0523, "preplanAhead": 2,
            "maxAngularVelocityRadS": 10.0, "maxAngularAccelerationRadS2": 28.0,
            "followerLatencyS": 0.045, "followerSteeringLatencyS": 0.030,
            "moduleSpeed": [5.0, 0.5], "commandCeilings": [5.0, 10.8, 10.8, 10.0, 28.0]
        },
        "avoidZoneMask": "0", "segments": segments
    })
    .to_string()
}

fn workers_finish() {
    let deadline = Instant::now() + Duration::from_secs(60);
    while tempo_core::worker_pool::outstanding() > 0 {
        assert!(Instant::now() < deadline, "planning workers finish");
        std::thread::yield_now();
    }
}

/// Drive `points`, shoved from `shove`'s first loop on along its field
/// direction.
fn drive(points: &[(f64, f64)], shove: Option<(usize, (f64, f64))>) -> Drive {
    let pack = Arc::new(parse_game_pack(PACK).unwrap());
    let (config, start, segments) = route_from_json(&route(points)).unwrap();
    let mut runtime = AutoRuntime::new(pack, config, start, segments, Alliance::Blue);
    runtime.warm();
    workers_finish();
    let mut pose = runtime.runtime_start_pose();
    let mut plant = swerve_plant::SwervePlant::new(pose, 0.045, 0.030);
    let mut run = Drive {
        time_s: 0.0,
        nearest: vec![(f64::INFINITY, 0.0); points.len() - 1],
        poses: Vec::new(),
    };
    while run.time_s < 20.0 && !runtime.is_complete() {
        let command = loop {
            if let AutoTick::Command(command) =
                runtime.tick(pose, run.time_s, AutoTickInputs::default())
            {
                break command;
            }
        };
        match runtime.phase() {
            AutoPhase::PreBlocking | AutoPhase::PostBlocking => {
                runtime.notify_blocking_done(run.time_s);
            }
            AutoPhase::Driving
                if runtime.current_segment_target().is_some_and(|target| {
                    (pose.x_m - target.x_m).hypot_p(pose.y_m - target.y_m) <= PASSED_M
                }) =>
            {
                runtime.notify_segment_arrived_by_tolerance(run.time_s);
            }
            _ => {}
        }
        runtime.drain_fired();
        workers_finish();
        let tick = run.poses.len();
        run.poses.push(pose);
        for _ in 0..4 {
            pose = plant.step(command, LOOP_S / 4.0);
            if let Some((from, (x, y))) = shove {
                let lasts = (SHOVE_S / LOOP_S).round() as usize;
                if (from..from + lasts).contains(&tick) {
                    pose.x_m += x * SHOVE_MPS * LOOP_S / 4.0;
                    pose.y_m += y * SHOVE_MPS * LOOP_S / 4.0;
                    plant.set_pose(pose);
                }
            }
            for (near, &(x, y)) in run.nearest.iter_mut().zip(&points[1..]) {
                let off = (pose.x_m - x).hypot_p(pose.y_m - y);
                if off < near.0 {
                    *near = (off, run.time_s);
                }
            }
        }
        run.time_s += LOOP_S;
    }
    assert!(runtime.is_complete(), "the auto finishes");
    assert!(runtime.skipped_segments().is_empty());
    run
}

/// The path planned after a shove once spent all of the leg's acceleration.
/// The robot, which ran on past the start of that path while its drivetrain
/// turned, stayed as wide of it as it had overshot and passed the waypoint
/// there: 9.8 cm wide on average over these shoves, where a path that leaves
/// the follower a share of the acceleration passes 7.1 cm wide. Each replan
/// plans a fresh path, the one a robot this close to its waypoint gets.
#[test]
fn a_robot_shoved_just_before_a_waypoint_comes_back_toward_it() {
    let routes: [&[(f64, f64)]; 4] = [
        &[(1.5, 2.0), (5.0, 5.5), (8.5, 2.5), (12.5, 5.5), (14.5, 2.0)],
        &[(1.5, 6.0), (6.0, 6.0), (7.5, 3.0), (11.0, 2.5), (14.0, 5.5)],
        &[(14.0, 4.0), (10.0, 6.5), (6.5, 5.0), (7.5, 2.0), (2.0, 2.0)],
        &[(2.0, 1.5), (4.5, 4.0), (8.0, 4.5), (9.5, 7.0), (14.0, 5.0)],
    ];
    let mut wide = 0.0;
    let mut shoves = 0;
    for points in routes {
        let clear = drive(points, None);
        for leg in 0..points.len() - 2 {
            let from = ((clear.nearest[leg].1 - BEFORE_S) / LOOP_S).round() as usize;
            let (a, b) = (clear.poses[from], clear.poses[from + 1]);
            let (dx, dy) = (b.x_m - a.x_m, b.y_m - a.y_m);
            let step = dx.hypot_p(dy);
            for side in [1.0, -1.0] {
                let across = (-side * dy / step, side * dx / step);
                let run = drive(points, Some((from, across)));
                shoves += 1;
                wide += run.nearest[leg].0;
            }
        }
    }
    let mean = wide / f64::from(shoves);
    assert!(mean < 0.08, "passed {mean} m wide on average");
}
