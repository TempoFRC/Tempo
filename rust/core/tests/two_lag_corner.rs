//! A corner at the drivetrain's limits on a swerve whose steering answers
//! sooner than its drive.
//!
//! A swerve module reaches a commanded speed through its drive motor and a
//! commanded direction through its steering, and the two lags differ: on
//! CTRE's simulated swerve (2026-11-13) the wheel speed trails its command
//! by 46 ms and the direction of travel by 32 to 35 ms. A follower that
//! leads its whole feedforward by the drive's lag turns 15 ms early and runs
//! inside every bend, by about the centripetal acceleration times those
//! 15 ms over its gain.
//!
//! The route is two legs that meet at 90 degrees and flow through the
//! corner, planned at the drivetrain's ceilings (4.5 m/s, 10 m/s^2 along and
//! across), so the plan uses the whole of them and feedback has the tenth
//! the commands may change faster than it. The plant
//! ([`support::swerve_plant`]) holds each command for a 20 ms loop.

#![allow(clippy::disallowed_methods)]

use std::sync::Arc;

use serde_json::Value;
use tempo_core::auto_runtime::{
    route_from_json, AutoPhase, AutoRuntime, AutoTick, AutoTickInputs, PlanningMode,
};
use tempo_core::field::{parse_game_pack, Alliance, GamePack, Pose2d};

#[path = "support/swerve_plant.rs"]
mod swerve_plant;
use swerve_plant::SwervePlant;

const TICK_S: f64 = 0.02;
/// The drivetrain's ceilings and every leg's limits: speed, acceleration and
/// centripetal acceleration.
const LIMITS: [f64; 3] = [4.5, 10.0, 10.0];

fn pack() -> Arc<GamePack> {
    let toml = std::fs::read_to_string(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../tests/fixtures/planning/fields/rebuilt2026Legacy.toml"
    ))
    .expect("read rebuilt2026Legacy.toml");
    Arc::new(parse_game_pack(&toml).expect("pack parses"))
}

/// How the route's configuration names the drivetrain's lags.
#[derive(Clone, Copy)]
enum Latency {
    /// one stated latency
    Stated(f64),
    /// a calibrated lag of the drive and of the steering
    Calibrated(f64, f64),
    /// the drive model's estimate, which the route replaces with the lags
    /// it reads on the way
    Estimated(f64),
}

/// From (6, 2) east to (9, 2), then north to (9, 5) through the corner at
/// speed, every leg planned at [`LIMITS`], which are the drivetrain's
/// ceilings as well, with the bindings' default gains.
fn runtime(latency: Latency) -> AutoRuntime {
    runtime_through(latency, &[[9.0, 2.0], [9.0, 5.0]])
}

/// [`runtime`] through `targets`, flowing through every one but the last.
fn runtime_through(latency: Latency, targets: &[[f64; 2]]) -> AutoRuntime {
    let path = concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../tests/fixtures/sequencing/aim.route.json"
    );
    let mut route: Value =
        serde_json::from_str(&std::fs::read_to_string(path).expect("aim route")).unwrap();
    route["startPose"] = serde_json::json!([6.0, 2.0, 0.0]);
    match latency {
        Latency::Stated(lag) => route["config"]["followerLatencyS"] = Value::from(lag),
        Latency::Calibrated(drive, steer) => {
            route["config"]["followerLatencyS"] = Value::from(drive);
            route["config"]["followerSteeringLatencyS"] = Value::from(steer);
        }
        Latency::Estimated(lag) => {
            route["config"]["followerLatencyS"] = Value::from(lag);
            route["config"]["followerLatencyEstimated"] = Value::from(true);
        }
    }
    route["config"]["gains"] = serde_json::json!([8.0, 0.0, 0.0, 6.0, 0.0, 0.0]);
    route["config"]["commandCeilings"] =
        serde_json::json!([LIMITS[0], LIMITS[1], LIMITS[2], "inf", "inf"]);
    let mut first = route["segments"][0].clone();
    first["constraints"] = serde_json::json!([LIMITS[0], LIMITS[1], LIMITS[2], 0.0, 0.0, 0.0]);
    first["aims"] = serde_json::json!([]);
    let legs: Vec<Value> = targets
        .iter()
        .enumerate()
        .map(|(index, target)| {
            let mut leg = first.clone();
            leg["target"] = serde_json::json!(target);
            if index > 0 {
                leg["junction"] = serde_json::json!({"type": "smooth", "fraction": 1.0});
            }
            leg
        })
        .collect();
    route["segments"] = Value::from(legs);
    let (mut config, start, segments) = route_from_json(&route.to_string()).expect("route parses");
    config.planning_mode = PlanningMode::Replay;
    AutoRuntime::new(pack(), config, start, segments, Alliance::Blue)
}

/// What a drive of the route showed: the farthest the robot stood from the
/// path it was following (m), over the whole route and from 0.6 m past the
/// first corner on, how far from the last target it came to rest (m), and
/// when the route completed (s).
#[derive(Debug, Clone, Copy)]
struct Drive {
    cross_track_m: f64,
    later_cross_track_m: f64,
    rest_error_m: f64,
    done_s: f64,
}

/// The distance from `(x, y)` to the polyline `path`.
fn distance_to(path: &[Pose2d], x: f64, y: f64) -> f64 {
    let mut best = f64::INFINITY;
    for pair in path.windows(2) {
        let (ax, ay) = (pair[0].x_m, pair[0].y_m);
        let (dx, dy) = (pair[1].x_m - ax, pair[1].y_m - ay);
        let len2 = dx * dx + dy * dy;
        let u = if len2 > 0.0 {
            (((x - ax) * dx + (y - ay) * dy) / len2).clamp(0.0, 1.0)
        } else {
            0.0
        };
        best = best.min((x - ax - u * dx).hypot(y - ay - u * dy));
    }
    best
}

/// Drive `rt` on a swerve whose wheel speed trails its commands by
/// `drive_lag_s` and whose direction of travel by `steer_lag_s`.
fn drive(rt: &mut AutoRuntime, drive_lag_s: f64, steer_lag_s: f64) -> Drive {
    drive_to(rt, [9.0, 5.0], drive_lag_s, steer_lag_s)
}

/// [`drive`] for a route that ends at `end`.
fn drive_to(rt: &mut AutoRuntime, end: [f64; 2], drive_lag_s: f64, steer_lag_s: f64) -> Drive {
    let mut plant = SwervePlant::new(rt.runtime_start_pose(), drive_lag_s, steer_lag_s);
    let mut pose = rt.runtime_start_pose();
    let mut t = 0.0;
    let (mut cross_track_m, mut later_cross_track_m) = (0.0_f64, 0.0_f64);
    let (mut key, mut path) = ((u32::MAX, u32::MAX), Vec::new());
    while t < 20.0 && !rt.is_complete() {
        let command = loop {
            match rt.tick(pose, t, AutoTickInputs::default()) {
                AutoTick::Command(command) => break command,
                AutoTick::NeedsFreshInputs => continue,
            }
        };
        if rt.phase() == AutoPhase::Driving {
            if rt.path_key() != key {
                key = rt.path_key();
                path = rt.planned_poses(400);
            }
            if path.len() >= 2 {
                let off = distance_to(&path, pose.x_m, pose.y_m);
                cross_track_m = cross_track_m.max(off);
                if pose.y_m > 2.6 {
                    later_cross_track_m = later_cross_track_m.max(off);
                }
            }
            if let Some(target) = rt.current_segment_target() {
                if (pose.x_m - target.x_m).hypot(pose.y_m - target.y_m) <= 0.05 {
                    rt.notify_segment_arrived_by_tolerance(t);
                }
            }
        } else if matches!(rt.phase(), AutoPhase::PreBlocking | AutoPhase::PostBlocking) {
            rt.notify_blocking_done(t);
        }
        pose = plant.step(command, TICK_S);
        t += TICK_S;
    }
    assert!(rt.is_complete(), "the route completes");
    let done_s = t;
    // the stop the route commands after its end brings the robot to rest
    for _ in 0..50 {
        let command = loop {
            match rt.tick(pose, t, AutoTickInputs::default()) {
                AutoTick::Command(command) => break command,
                AutoTick::NeedsFreshInputs => continue,
            }
        };
        pose = plant.step(command, TICK_S);
        t += TICK_S;
    }
    assert!(
        plant.speed_mps() < 0.02,
        "at rest: {} m/s",
        plant.speed_mps()
    );
    Drive {
        cross_track_m,
        later_cross_track_m,
        rest_error_m: (pose.x_m - end[0]).hypot(pose.y_m - end[1]),
        done_s,
    }
}

/// The drive's lag and the steering's on the swerve the corner is driven on.
const DRIVE_LAG_S: f64 = 0.045;
const STEER_LAG_S: f64 = 0.030;

/// Led by its two lags, with the motion in flight replayed on both, the
/// swerve holds the corner within 0.51 cm (measured 2026-11-14; 0.73 cm
/// with that motion replayed on the drive's lag alone), and led by the
/// drive's lag alone it turns 15 ms early and runs 1.89 cm inside it. The
/// stop and the drive time are the same.
#[test]
fn a_swerve_led_by_its_two_lags_holds_the_corner() {
    let two = drive(
        &mut runtime(Latency::Calibrated(DRIVE_LAG_S, STEER_LAG_S)),
        DRIVE_LAG_S,
        STEER_LAG_S,
    );
    let one = drive(
        &mut runtime(Latency::Stated(DRIVE_LAG_S)),
        DRIVE_LAG_S,
        STEER_LAG_S,
    );
    assert!(
        two.cross_track_m <= 0.0065,
        "led by both lags: {:.2} cm off the path",
        100.0 * two.cross_track_m
    );
    assert!(
        two.cross_track_m < 0.5 * one.cross_track_m,
        "{:.2} cm led by both lags against {:.2} cm led by the drive's alone",
        100.0 * two.cross_track_m,
        100.0 * one.cross_track_m
    );
    assert!(
        two.rest_error_m <= one.rest_error_m + 0.003,
        "at rest {:.2} cm against {:.2} cm",
        100.0 * two.rest_error_m,
        100.0 * one.rest_error_m
    );
    assert!(
        two.done_s <= one.done_s + 1e-9,
        "{} s against {} s",
        two.done_s,
        one.done_s
    );
}

/// A steering that answers at once has a lag of zero, which is a lag the
/// direction leads by: the feedforward's direction is the reference's at
/// the middle of the loop the command is held for. Led by the drive's lag
/// instead, the swerve turns 45 ms early and runs 4.54 cm inside the
/// corner; led by zero, 0.48 cm off it (measured 2026-11-14).
#[test]
fn a_steering_lag_of_zero_leads_the_direction_by_none() {
    let zero = drive(
        &mut runtime(Latency::Calibrated(DRIVE_LAG_S, 0.0)),
        DRIVE_LAG_S,
        0.0,
    );
    let one = drive(&mut runtime(Latency::Stated(DRIVE_LAG_S)), DRIVE_LAG_S, 0.0);
    assert!(
        zero.cross_track_m <= 0.008,
        "led by no steering lag: {:.2} cm off the path",
        100.0 * zero.cross_track_m
    );
    assert!(
        zero.cross_track_m < 0.5 * one.cross_track_m,
        "{:.2} cm led by no steering lag against {:.2} cm led by the drive's",
        100.0 * zero.cross_track_m,
        100.0 * one.cross_track_m
    );
    assert!(
        zero.rest_error_m <= one.rest_error_m + 0.003,
        "at rest {:.2} cm against {:.2} cm",
        100.0 * zero.rest_error_m,
        100.0 * one.rest_error_m
    );
}

/// A drivetrain with one lag is led by it for its speed and its direction
/// alike: a steering lag equal to the drive's changes no command.
#[test]
fn a_swerve_with_one_lag_is_led_by_it() {
    let stated = drive(
        &mut runtime(Latency::Stated(DRIVE_LAG_S)),
        DRIVE_LAG_S,
        DRIVE_LAG_S,
    );
    let both = drive(
        &mut runtime(Latency::Calibrated(DRIVE_LAG_S, DRIVE_LAG_S)),
        DRIVE_LAG_S,
        DRIVE_LAG_S,
    );
    assert_eq!(stated.cross_track_m.to_bits(), both.cross_track_m.to_bits());
    assert_eq!(stated.rest_error_m.to_bits(), both.rest_error_m.to_bits());
    // 1.04 cm, measured 2026-11-14
    assert!(
        stated.cross_track_m <= 0.013,
        "{:.2} cm off the path",
        100.0 * stated.cross_track_m
    );
}

/// East 3 m, north 3 m and west 3 m, through two corners at speed.
const TWO_CORNERS: [[f64; 2]; 3] = [[9.0, 2.0], [9.0, 5.0], [6.0, 5.0]];

/// The default configuration, a latency estimated from the drive model that
/// the route replaces with the lags it reads on the way, holds corners at
/// the drivetrain's limits.
///
/// The first corner is taken on the drive's lag alone, since nothing has
/// turned yet to read the steering's from: 1.68 cm. By the second the route
/// leads its direction by the steering lag it read in the first, and holds
/// it within 0.56 cm, as a calibrated robot does, and it comes to rest
/// 1.14 cm from its last target. With commands bounded at the plan's own
/// limits and the whole feedforward led by one lag, the two corners ran
/// 1.71 and 1.26 cm off (measured 2026-11-14 on both).
#[test]
fn the_default_configuration_holds_corners_at_the_limits() {
    let read = drive_to(
        &mut runtime_through(Latency::Estimated(0.02), &TWO_CORNERS),
        [6.0, 5.0],
        DRIVE_LAG_S,
        STEER_LAG_S,
    );
    assert!(
        read.cross_track_m <= 0.020,
        "the first corner: {:.2} cm off the path",
        100.0 * read.cross_track_m
    );
    assert!(
        read.later_cross_track_m <= 0.008,
        "the second corner: {:.2} cm off the path",
        100.0 * read.later_cross_track_m
    );
    assert!(
        read.rest_error_m <= 0.013,
        "at rest {:.2} cm from the target",
        100.0 * read.rest_error_m
    );
}

/// The same on a swerve whose steering answers as late as its drive: both
/// corners within 1.10 cm, against 1.91 cm with commands bounded at the
/// plan's own limits (measured 2026-11-14).
#[test]
fn the_default_configuration_holds_corners_on_equal_lags() {
    let read = drive_to(
        &mut runtime_through(Latency::Estimated(0.02), &TWO_CORNERS),
        [6.0, 5.0],
        DRIVE_LAG_S,
        DRIVE_LAG_S,
    );
    assert!(
        read.cross_track_m <= 0.014,
        "{:.2} cm off the path",
        100.0 * read.cross_track_m
    );
    assert!(
        read.rest_error_m <= 0.012,
        "at rest {:.2} cm from the target",
        100.0 * read.rest_error_m
    );
}
