//! A leg a host controller paces ends as missed once the robot makes no
//! progress toward its target or its heading, whatever it is commanded.
//!
//! Such a leg has no reference clock, so the settle and heading-stall
//! watchdogs never open on it, and the stall watchdog judges only a robot
//! commanded faster than 0.15 m/s. A host follower whose heading correction
//! cannot beat static friction left the robot at its target 3.1 deg short of
//! a 3 deg tolerance, sending 0.05 rad/s, until the auto period ended.

#![allow(clippy::disallowed_methods)]

use std::sync::Arc;

use serde_json::Value;
use tempo_core::auto_runtime::{route_from_json, AutoPhase, AutoRuntime, AutoTick, AutoTickInputs};
use tempo_core::field::{parse_game_pack, Alliance, GamePack, Pose2d};

const TICK_S: f64 = 0.02;
const TARGET: (f64, f64) = (8.0, 2.0);
const TOLERANCE_RAD: f64 = 3.0 * std::f64::consts::PI / 180.0;

fn pack() -> Arc<GamePack> {
    let toml = std::fs::read_to_string(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../tests/fixtures/planning/fields/rebuilt2026Legacy.toml"
    ))
    .expect("read rebuilt2026Legacy.toml");
    Arc::new(parse_game_pack(&toml).expect("pack parses"))
}

/// One host-paced leg to [`TARGET`], arriving at a heading of 90 degrees
/// within [`TOLERANCE_RAD`].
fn runtime() -> AutoRuntime {
    let path = concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../tests/fixtures/sequencing/aim.route.json"
    );
    let mut route: Value =
        serde_json::from_str(&std::fs::read_to_string(path).expect("aim route")).unwrap();
    route["startPose"] = serde_json::json!([6.0, 2.0, 0.0]);
    let mut leg = route["segments"][0].clone();
    leg["target"] = serde_json::json!([TARGET.0, TARGET.1]);
    leg["aims"] = serde_json::json!([]);
    leg["hookPaced"] = Value::from(true);
    leg["rotationToleranceRad"] = Value::from(TOLERANCE_RAD);
    leg["rotation"] = serde_json::json!({
        "startHeadingRad": 0.0, "faceTravel": false,
        "keyframes": [[1.0, std::f64::consts::FRAC_PI_2, null]]
    });
    route["segments"] = serde_json::json!([leg]);
    let (mut config, start, segments) = route_from_json(&route.to_string()).expect("route parses");
    config.planning_mode = tempo_core::auto_runtime::PlanningMode::Replay;
    AutoRuntime::new(pack(), config, start, segments, Alliance::Blue)
}

/// Tick the leg with the robot reported at its target, at the heading
/// `heading_at(t)`, arriving as the host does by the leg's tolerance. Returns
/// when the leg left DRIVING, or None if it was still driving at `until_s`.
fn hold(rt: &mut AutoRuntime, until_s: f64, heading_at: impl Fn(f64) -> f64) -> Option<f64> {
    let mut t = 0.0;
    while t < until_s {
        let pose = Pose2d {
            x_m: TARGET.0,
            y_m: TARGET.1,
            theta_rad: heading_at(t),
        };
        loop {
            match rt.tick(pose, t, AutoTickInputs::default()) {
                AutoTick::Command(_) => break,
                AutoTick::NeedsFreshInputs => continue,
            }
        }
        match rt.phase() {
            AutoPhase::PreBlocking => rt.notify_blocking_done(t),
            AutoPhase::Driving => {
                if (pose.theta_rad - std::f64::consts::FRAC_PI_2).abs() <= TOLERANCE_RAD {
                    rt.notify_segment_arrived_by_tolerance(t);
                }
            }
            _ => return Some(t),
        }
        if rt.phase() != AutoPhase::Driving && rt.phase() != AutoPhase::NotStarted {
            return Some(t);
        }
        t += TICK_S;
    }
    None
}

#[test]
fn a_host_paced_leg_short_of_its_heading_with_no_progress_is_missed() {
    let mut rt = runtime();
    let short = std::f64::consts::FRAC_PI_2 - 3.1 * std::f64::consts::PI / 180.0;
    let ended = hold(&mut rt, 10.0, |_| short).expect("the leg ends");
    assert!(ended <= 2.5, "the leg ends {ended} s in");
    assert_eq!(rt.missed_segments(), &[0]);
    assert_eq!(rt.failed_segments(), &[0]);
}

#[test]
fn a_host_paced_heading_still_closing_slowly_is_not_cut_short() {
    let mut rt = runtime();
    // 12 deg short, closing at 0.6 deg/s: 15 s to the tolerance, never
    // 2 s without a degree of progress
    let rate = 0.6 * std::f64::consts::PI / 180.0;
    let start = 12.0 * std::f64::consts::PI / 180.0;
    let ended = hold(&mut rt, 20.0, |t| {
        std::f64::consts::FRAC_PI_2 - (start - rate * t).max(0.0)
    })
    .expect("the leg ends");
    assert!(
        ended >= 14.0,
        "the leg ends {ended} s in, as the heading arrives"
    );
    assert!(rt.missed_segments().is_empty(), "the leg arrives");
}
