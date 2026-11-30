//! a leg with no rotation of its own holds the heading it starts at. After a
//! leg whose end heading a reactive aim decided, that is the heading the robot
//! arrives with, while the authored chain still carries the heading from before
//! the aim. On the recorded aim route the robot hands off facing 0.8088 rad
//! against the 0.0 the chain carries. The carry stops after
//! the first leg that turns the robot on its own, through a keyframe, face
//! travel or a differential base; the legs after that one keep their authored
//! headings.

#![allow(clippy::disallowed_methods)]

use std::sync::Arc;

use serde_json::Value;
use tempo_core::auto_runtime::{route_from_json, AutoPhase, AutoRuntime, AutoTick, AutoTickInputs};
use tempo_core::field::{parse_game_pack, wrap_pi, Alliance, GamePack, Pose2d};
use tempo_core::sim_physics::{SimPhysics, SimPhysicsConfig};

const TICK_S: f64 = 0.02;

fn pack() -> Arc<GamePack> {
    let toml = std::fs::read_to_string(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../tests/fixtures/planning/fields/rebuilt2026Legacy.toml"
    ))
    .expect("read rebuilt2026Legacy.toml");
    Arc::new(parse_game_pack(&toml).expect("pack parses"))
}

/// the recorded aim route (a leg aiming at (4, 4) from 40 % of the way), then
/// a hold leg, and a leg that turns to an authored heading after it.
fn route(alliance: &str) -> String {
    let path = concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../tests/fixtures/sequencing/aim.route.json"
    );
    let mut route: Value =
        serde_json::from_str(&std::fs::read_to_string(path).expect("aim route")).unwrap();
    route["runtimeAllianceForTrace"] = Value::from(alliance);
    let aimed = route["segments"][0].clone();
    let mut hold = aimed.clone();
    hold["target"] = serde_json::json!([1.8, 1.5]);
    hold["aims"] = serde_json::json!([]);
    // a leg that holds: one whose waypoint names no heading turns early
    // toward the next leg's heading instead
    hold["rotation"]
        .as_object_mut()
        .unwrap()
        .remove("freeHeading");
    let mut turn = hold.clone();
    turn["target"] = serde_json::json!([1.4, 3.2]);
    turn["rotation"]["keyframes"] = serde_json::json!([[1.0, 1.2, null]]);
    route["segments"] = serde_json::json!([aimed, hold, turn]);
    route.to_string()
}

fn runtime(json: &str, alliance: &str) -> AutoRuntime {
    let (mut config, start, segments) = route_from_json(json).expect("route parses");
    config.planning_mode = tempo_core::auto_runtime::PlanningMode::Replay;
    let runtime_alliance = if alliance == "RED" {
        Alliance::Red
    } else {
        Alliance::Blue
    };
    AutoRuntime::new(pack(), config, start, segments, runtime_alliance)
}

fn lag_free_sim(start: Pose2d) -> SimPhysics {
    SimPhysics::new(
        start,
        SimPhysicsConfig {
            tick_s: TICK_S,
            motor_lag_tau_s: 0.0,
            accel_limit_mps2: 0.0,
            odom_sigma_xy_m: 0.0,
            odom_sigma_theta_rad: 0.0,
            loop_jitter_sigma_s: 0.0,
            seed: 7,
        },
    )
}

/// Drives the route on a lag-free sim until it completes or 20 s pass,
/// arriving by a 0.05 m tolerance. `shove` may move the robot before a tick
/// reads its pose, and the sim carries on from there. `watch` sees the
/// runtime after every tick, with the pose that tick read and its time.
/// Returns the final pose.
fn drive(
    rt: &mut AutoRuntime,
    mut shove: impl FnMut(Pose2d, f64) -> Option<Pose2d>,
    mut watch: impl FnMut(&AutoRuntime, Pose2d, f64),
) -> Pose2d {
    let mut sim = lag_free_sim(rt.runtime_start_pose());
    let mut pose = rt.runtime_start_pose();
    let mut t = 0.0;
    while t < 20.0 && !rt.is_complete() {
        if let Some(moved) = shove(pose, t) {
            pose = moved;
            sim = lag_free_sim(moved);
        }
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
        watch(rt, pose, t);
        pose = sim.step(cmd).reported_pose;
        t += TICK_S;
    }
    pose
}

/// The authored heading `rad` in the runtime frame of `alliance`.
fn runtime_heading(alliance: &str, rad: f64) -> f64 {
    if alliance == "RED" {
        wrap_pi(std::f64::consts::PI + rad)
    } else {
        rad
    }
}

#[test]
fn a_hold_leg_after_an_aim_holds_the_heading_the_aim_left() {
    for alliance in ["BLUE", "RED"] {
        let mut rt = runtime(&route(alliance), alliance);
        let mut aim_end_heading = None;
        let mut worst_hold_swing: f64 = 0.0;
        let mut last_leg = 0;
        let pose = drive(
            &mut rt,
            |_, _| None,
            |rt, pose, _| {
                let leg = rt.current_segment_index();
                if last_leg == 0 && leg == 1 {
                    aim_end_heading = Some(pose.theta_rad);
                }
                last_leg = leg;
                if leg == 1 {
                    let held = aim_end_heading.expect("the hold leg starts after the aim leg");
                    worst_hold_swing = worst_hold_swing.max(wrap_pi(pose.theta_rad - held).abs());
                    // the core reports the heading the hold leg holds.
                    let reported = rt.current_target_heading_rad().expect("a hold leg has one");
                    assert!(
                        wrap_pi(reported - held).abs() < 1e-9,
                        "{alliance}: reports {reported}, holds {held}"
                    );
                }
            },
        );
        assert!(rt.is_complete(), "{alliance}: the route finishes");
        let held = aim_end_heading.expect("the route reached the hold leg");
        let turned = wrap_pi(held - runtime_heading(alliance, 0.0));
        assert!(
            (turned - 0.8088).abs() < 5e-5,
            "{alliance}: the aim turned the robot {turned} rad"
        );
        assert!(
            worst_hold_swing < 0.05,
            "{alliance}: the hold leg swung {worst_hold_swing} rad away from the aim's heading"
        );
        // the leg after it still ends at its own authored heading.
        let expected_end = runtime_heading(alliance, 1.2);
        assert!(
            wrap_pi(pose.theta_rad - expected_end).abs() < 0.06,
            "{alliance}: ended at {} rad",
            pose.theta_rad
        );
    }
}

/// The aim route, a leg whose heading follows its path (face travel, or a
/// differential base), then a hold leg authored to hold the route's 0.0.
fn route_through(alliance: &str, turning: &str) -> String {
    let mut route: Value = serde_json::from_str(&route(alliance)).unwrap();
    let travel = &mut route["segments"][1];
    match turning {
        "face travel" => travel["rotation"]["faceTravel"] = Value::from(true),
        "a differential base" => {
            travel["followBase"] = Value::from("DIFFERENTIAL");
            travel["followTrackM"] = Value::from(0.6);
            // RAMSETE's feedback scales with the follower gains, measured against
            // the defaults; the route's swerve-tuned 3 and 4 would leave the tank
            // leg at under half its position correction.
            travel["gains"] = serde_json::json!([8.0, 0.0, 0.0, 6.0, 0.0, 0.0]);
        }
        other => panic!("unknown leg kind {other}"),
    }
    route["segments"][2]["rotation"]["keyframes"] = serde_json::json!([]);
    route.to_string()
}

/// A leg that turns the robot on its own ends the aim's carry. The hold leg
/// after it holds the heading its route was authored with, as it would with no
/// aim before it.
#[test]
fn a_leg_turned_by_its_path_ends_the_aim_carry() {
    aim_carry_ends_at_a_turning_leg(None);
}

/// Under an angular acceleration limit the hold leg's plan starts from the
/// robot's heading, which a travel-facing leg leaves 125 degrees off the
/// authored one; the plan turns back to the authored heading by the leg's
/// end. The limit is the route's command limit
/// (`outputAngularAccelerationRadS2`).
#[test]
fn a_leg_turned_by_its_path_ends_the_aim_carry_under_an_angular_limit() {
    aim_carry_ends_at_a_turning_leg(Some(13.043478260869565));
}

fn aim_carry_ends_at_a_turning_leg(limit: Option<f64>) {
    for turning in ["face travel", "a differential base"] {
        for alliance in ["BLUE", "RED"] {
            let mut route: Value = serde_json::from_str(&route_through(alliance, turning)).unwrap();
            if let Some(alpha) = limit {
                route["config"]["maxAngularAccelerationRadS2"] = Value::from(alpha);
            }
            let mut rt = runtime(&route.to_string(), alliance);
            let authored = runtime_heading(alliance, 0.0);
            let mut hold_ticks = 0;
            let pose = drive(
                &mut rt,
                |_, _| None,
                |rt, _, _| {
                    if rt.current_segment_index() == 2 {
                        hold_ticks += 1;
                        let reported = rt.current_target_heading_rad().expect("a hold leg has one");
                        assert!(
                            wrap_pi(reported - authored).abs() < 1e-12,
                            "{turning}, {alliance}: the hold leg reports {reported}, not the \
                             authored {authored}"
                        );
                    }
                },
            );
            assert!(
                rt.is_complete(),
                "{turning}, {alliance}: the route finishes"
            );
            assert!(hold_ticks > 0, "{turning}, {alliance}: the hold leg ran");
            // this drive arrives on position alone, so the heading has not
            // fully settled; the aim's heading is 0.7966 rad away.
            assert!(
                wrap_pi(pose.theta_rad - authored).abs() < 0.1,
                "{turning}, {alliance}: ended at {} rad, authored {authored}",
                pose.theta_rad
            );
        }
    }
}

/// A replan on an aim leg keeps the heading the robot points at, even on a
/// tick no override steers: the shove lands before the aim arms at 40 % of
/// the leg, and the replacement's way back onto the planned line plans no
/// turn back to the authored heading.
#[test]
fn a_replan_on_an_aim_leg_keeps_the_live_heading() {
    for alliance in ["BLUE", "RED"] {
        let mut route: Value = serde_json::from_str(&route(alliance)).unwrap();
        route["segments"] = serde_json::json!([route["segments"][0].clone()]);
        let mut rt = runtime(&route.to_string(), alliance);
        let knocked = wrap_pi(runtime_heading(alliance, 0.0) + 0.5);
        let mut checked = false;
        drive(
            &mut rt,
            |pose, t| {
                ((t - 0.2).abs() < 1e-9).then(|| Pose2d::new(pose.x_m + 0.6, pose.y_m, knocked))
            },
            |rt, _, t| {
                if (t - 0.2).abs() < 1e-9 {
                    let (replans, _, failed) = rt.replan_stats();
                    assert_eq!(replans, 1, "{alliance}: the shove replans");
                    assert!(!failed, "{alliance}: the replan succeeds");
                    let back = rt
                        .current_target_state(t + 0.06)
                        .expect("a driving leg has a reference")
                        .target_heading_rad;
                    assert!(
                        wrap_pi(back - knocked).abs() < 1e-9,
                        "{alliance}: the way back turns to {back}, not the live {knocked}"
                    );
                    checked = true;
                }
            },
        );
        assert!(checked, "{alliance}: the shove landed");
        assert!(rt.is_complete(), "{alliance}: the route finishes");
    }
}
