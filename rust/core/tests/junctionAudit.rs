#![allow(non_snake_case)]
#![allow(clippy::disallowed_methods)]

use std::sync::Arc;

use serde_json::{json, Value};
use tempo_core::auto_runtime::{route_from_json, AutoPhase, AutoRuntime, AutoTick, AutoTickInputs};
use tempo_core::field::{parse_game_pack, Alliance, Point2d, Pose2d};
use tempo_core::trajectory::TrajectoryState;

fn empty_pack() -> Arc<tempo_core::field::GamePack> {
    Arc::new(
        parse_game_pack(
            r#"
[meta]
name = "Junction audit"
year = 2026
version = 1
[field]
lengthM = 30.0
widthM = 20.0
origin = "alwaysBlue"
symmetry = "rotational"
"#,
        )
        .unwrap(),
    )
}

fn two_leg_route(length: f64, outgoing_length: f64, angle_deg: f64, preplan: usize) -> Value {
    let corner = Point2d::new(5.0 + length, 8.0);
    let angle = angle_deg.to_radians();
    let target = Point2d::new(
        corner.x_m + outgoing_length * angle.cos(),
        corner.y_m + outgoing_length * angle.sin(),
    );
    json!({
        "schema": "tempo.sequencing-route/v1",
        "originAlliance": "BLUE",
        "startPose": [5.0, 8.0, 0.0],
        "config": {
            "robotRadiusM": 0.2,
            "gains": [3.0, 0.0, 0.1, 4.0, 0.0, 0.1],
            "replan": { "enabled": false, "trackingErrorThresholdM": 0.25,
                "minIntervalS": 0.1, "blendDurationS": 0.25, "asyncReplan": false },
            "translationTolM": 0.0001,
            "rotationTolRad": 0.05,
            "preplanAhead": preplan,
            "maxAngularVelocityRadS": 0.0,
            "followerLatencyS": 0.0
        },
        "segments": [
            { "target": [corner.x_m, corner.y_m], "constraints": [4.0, 1.0, 10.0, 0.0, 0.0, 0.0],
              "rotation": { "startHeadingRad": 0.0, "faceTravel": false, "keyframes": [] },
              "runBefore": [], "runDuring": [], "runAfter": [], "triggers": [],
              "hasUntil": false, "followBase": "TRAJECTORY", "followScalar": 0.0, "curveStyle": "SMOOTH" },
            { "target": [target.x_m, target.y_m], "constraints": [4.0, 1.1, 10.0, 0.0, 0.0, 0.0],
              "rotation": { "startHeadingRad": 0.0, "faceTravel": false, "keyframes": [] },
              "runBefore": [], "runDuring": [], "runAfter": [], "triggers": [],
              "junction": { "type": "smooth", "fraction": 1.0 },
              "hasUntil": false, "followBase": "TRAJECTORY", "followScalar": 0.0, "curveStyle": "SMOOTH" }
        ]
    })
}

fn runtime(value: &Value) -> AutoRuntime {
    let (mut config, start, segments) = route_from_json(&value.to_string()).unwrap();
    config.planning_mode = tempo_core::auto_runtime::PlanningMode::Replay;
    AutoRuntime::new(empty_pack(), config, start, segments, Alliance::Blue)
}

fn tick(runtime: &mut AutoRuntime, pose: Pose2d, now: f64) {
    loop {
        match runtime.tick(pose, now, AutoTickInputs::default()) {
            AutoTick::Command(_) => break,
            AutoTick::NeedsFreshInputs => continue,
        }
    }
    runtime.notify_blocking_done(now);
}

thread_local! {
    /// the clock of the route [`handoff`] started, which [`next_handoff`]
    /// carries on from
    static HANDOFF_CLOCK: std::cell::Cell<f64> = const { std::cell::Cell::new(0.0) };
}

fn handoff(runtime: &mut AutoRuntime) -> (TrajectoryState, TrajectoryState) {
    let start = runtime.runtime_start_pose();
    tick(runtime, start, 0.0);
    HANDOFF_CLOCK.with(|clock| clock.set(0.0));
    assert_eq!(runtime.current_segment_index(), 0);
    next_handoff(runtime)
}

fn turning_handoff_route(preplan: usize) -> Value {
    let mut route = two_leg_route(2.5, 2.8, 80.0, preplan);
    route["startPose"] = json!([6.5, 2.0, 0.0]);
    route["config"]["translationTolM"] = json!(0.05);
    route["config"]["maxAngularVelocityRadS"] = json!(4.0);
    for (index, (x, y, heading)) in [(9.0, 2.2, 1.4), (9.5, 5.0, 2.8)].into_iter().enumerate() {
        route["segments"][index]["target"] = json!([x, y]);
        route["segments"][index]["constraints"] = json!([2.0, 2.0, 3.0, 0.0, 0.0, 0.0]);
        route["segments"][index]["rotation"]["keyframes"] = json!([[1.0, heading]]);
    }
    route["segments"][1]["junction"]["fraction"] = json!(0.7);
    route["segments"][1]["rotation"]["startHeadingRad"] = json!(1.4);
    route
}

fn command_tick(
    runtime: &mut AutoRuntime,
    pose: Pose2d,
    now: f64,
) -> tempo_core::follower::ChassisSpeeds {
    let command = loop {
        if let AutoTick::Command(command) = runtime.tick(pose, now, AutoTickInputs::default()) {
            break command;
        }
    };
    runtime.notify_blocking_done(now);
    command
}

#[test]
fn missed_flow_handoff_cannot_balance_feedforward_outside_arrival_tolerance() {
    for preplan in [0, 2] {
        let mut runtime = runtime(&turning_handoff_route(preplan));
        let start = runtime.runtime_start_pose();
        command_tick(&mut runtime, start, 0.0);
        command_tick(&mut runtime, start, 0.02);
        let end = runtime.current_target_state(1000.0).unwrap();
        assert!(end.velocity.magnitude() > 1.0, "{end:?}");
        let pose = Pose2d::new(
            end.position.x_m + end.velocity.dx_m / 3.0,
            end.position.y_m + end.velocity.dy_m / 3.0,
            end.target_heading_rad,
        );
        let mut command = tempo_core::follower::ChassisSpeeds::ZERO;
        for step in 1..200 {
            command = command_tick(&mut runtime, pose, step as f64 * 0.02);
        }
        assert_eq!(runtime.current_segment_index(), 0);
        assert!(!runtime.is_complete());
        let target = runtime.current_target_state(3.98).unwrap();
        assert_eq!(target.position, end.position);
        assert_eq!(target.velocity.magnitude(), 0.0);
        assert_eq!(target.acceleration.magnitude(), 0.0);
        let (sin, cos) = pose.theta_rad.sin_cos();
        let vx = command.vx_mps * cos - command.vy_mps * sin;
        let vy = command.vx_mps * sin + command.vy_mps * cos;
        assert!(vx * end.velocity.dx_m + vy * end.velocity.dy_m < -1.0);
    }
}

/// A drive slowed to a quarter of its commands for 1.5 s trails the first
/// leg's reference, which runs out before the robot reaches the junction.
/// The robot keeps closing on it, so the leg keeps its moving endpoint and
/// hands over at speed inside the 0.25 m replan threshold, as an on-time
/// robot does, rather than braking to rest on the junction point; the route
/// still arrives with no leg missed.
#[test]
fn delayed_turning_drive_hands_over_moving_without_missed_arrival() {
    for preplan in [0, 2] {
        let mut runtime = runtime(&turning_handoff_route(preplan));
        let mut pose = runtime.runtime_start_pose();
        let mut held = false;
        let mut entered_second_leg = false;
        for step in 0..750 {
            let now = step as f64 * 0.02;
            let previous = runtime.current_segment_index();
            let command = command_tick(&mut runtime, pose, now);
            if runtime.is_complete() {
                break;
            }
            if let Some(state) = runtime.current_target_state(now) {
                if runtime.current_segment_index() == 0 && state.position == Point2d::new(9.0, 2.2)
                {
                    held |= state.velocity.magnitude() == 0.0;
                }
                if previous == 0 && runtime.current_segment_index() == 1 {
                    entered_second_leg = true;
                    assert!((pose.x_m - 9.0).hypot(pose.y_m - 2.2) <= 0.25);
                    assert!(state.velocity.magnitude() > 0.5, "{state:?}");
                }
            }
            assert!(command.vx_mps.hypot(command.vy_mps) <= 2.0 + 1e-9);
            assert!(command.omega_rad_ps.abs() <= 4.0 + 1e-9);
            let scale = if (20..95).contains(&step) { 0.25 } else { 1.0 };
            let (sin, cos) = pose.theta_rad.sin_cos();
            pose.x_m += (command.vx_mps * cos - command.vy_mps * sin) * 0.02 * scale;
            pose.y_m += (command.vx_mps * sin + command.vy_mps * cos) * 0.02 * scale;
            pose.theta_rad += command.omega_rad_ps * 0.02 * scale;
        }
        assert!(!held, "the first leg's endpoint is never held");
        assert!(entered_second_leg);
        assert!(runtime.is_complete(), "{pose:?}");
        assert!(runtime.missed_segments().is_empty());
        assert!(runtime.skipped_segments().is_empty());
        assert!((pose.x_m - 9.5).hypot(pose.y_m - 5.0) <= 0.05);
    }
}

#[test]
fn on_time_turning_handoff_retains_its_planned_velocity() {
    for preplan in [0, 2] {
        let mut runtime = runtime(&turning_handoff_route(preplan));
        let (arrival, departure) = handoff(&mut runtime);
        assert!(arrival.velocity.magnitude() > 1.0);
        assert!((arrival.velocity.dx_m - departure.velocity.dx_m).abs() < 1e-9);
        assert!((arrival.velocity.dy_m - departure.velocity.dy_m).abs() < 1e-9);
    }
}

#[test]
fn missed_flow_handoff_does_not_mark_an_off_path_robot_arrived() {
    for (dx, dy) in [(2.0, 0.0), (0.0, 1.0), (-1.0, -1.0)] {
        let mut runtime = runtime(&turning_handoff_route(2));
        let start = runtime.runtime_start_pose();
        command_tick(&mut runtime, start, 0.0);
        let end = runtime.current_target_state(1000.0).unwrap();
        let pose = Pose2d::new(
            end.position.x_m + dx,
            end.position.y_m + dy,
            end.target_heading_rad,
        );
        for step in 1..200 {
            let command = command_tick(&mut runtime, pose, step as f64 * 0.02);
            assert!(command.vx_mps.hypot(command.vy_mps) <= 2.0 + 1e-9);
            assert_eq!(runtime.current_segment_index(), 0);
            assert!(!runtime.is_complete());
        }
        assert_eq!(
            runtime
                .current_target_state(3.98)
                .unwrap()
                .velocity
                .magnitude(),
            0.0
        );
        assert!(runtime.missed_segments().is_empty());
    }
}

fn next_handoff(runtime: &mut AutoRuntime) -> (TrajectoryState, TrajectoryState) {
    let next = runtime.current_segment_index() + 1;
    let arrival = runtime.current_target_state(1000.0).unwrap();
    let pose = Pose2d::new(
        arrival.position.x_m,
        arrival.position.y_m,
        arrival.target_heading_rad,
    );
    // the robot stands at the leg's end and reports arriving each loop: a
    // leg that ends at rest arrives once its reference has slowed to one loop
    // of the leg's acceleration
    let mut now = HANDOFF_CLOCK.with(std::cell::Cell::get);
    let give_up = now + 60.0;
    loop {
        tick(runtime, pose, now);
        runtime.notify_segment_arrived_by_tolerance(now);
        runtime.notify_blocking_done(now);
        runtime.notify_blocking_done(now);
        if runtime.current_segment_index() >= next || now >= give_up {
            break;
        }
        now += 0.02;
    }
    HANDOFF_CLOCK.with(|clock| clock.set(now));
    assert_eq!(runtime.current_segment_index(), next);
    let departure = runtime.current_target_state(now).unwrap();
    (arrival, departure)
}

#[test]
fn split_leg_velocity_is_continuous_across_short_and_long_junctions() {
    let mut failures = Vec::new();
    let mut cases = 0;
    for incoming in [0.01, 0.05, 0.2, 1.0, 3.0] {
        for outgoing in [0.05, 1.0, 8.0] {
            for angle in [0.0, 5.0, 30.0, 60.0, 89.0, 90.0, 120.0] {
                for preplan in [0, 2] {
                    cases += 1;
                    let (before, after) = handoff(&mut runtime(&two_leg_route(
                        incoming, outgoing, angle, preplan,
                    )));
                    let jump = (before.velocity.dx_m - after.velocity.dx_m)
                        .hypot(before.velocity.dy_m - after.velocity.dy_m);
                    if angle < 90.0 {
                        assert!(before.velocity.magnitude() > 1e-6, "unnecessary stop: incoming={incoming}, outgoing={outgoing}, angle={angle}, preplan={preplan}");
                    }
                    if jump > 1e-6 {
                        failures.push(format!("incoming={incoming}, outgoing={outgoing}, angle={angle}, preplan={preplan}: v_in={:?}, v_out={:?}, jump={jump}", before.velocity, after.velocity));
                    }
                }
            }
        }
    }
    assert!(
        failures.is_empty(),
        "{} failures in {cases} cases:\n{}",
        failures.len(),
        failures.into_iter().take(3).collect::<Vec<_>>().join("\n")
    );
}

#[test]
fn adjacent_short_blends_share_one_attainable_velocity_at_each_boundary() {
    let mut failures = Vec::new();
    for length in [0.01, 0.1, 1.0] {
        for middle in [0.01, 0.1, 1.0] {
            for preplan in [0, 2] {
                let mut route = two_leg_route(length, middle, 30.0, preplan);
                let mut third = route["segments"][1].clone();
                third["constraints"][1] = json!(1.2);
                third["target"] = json!([
                    third["target"][0].as_f64().unwrap() + 4.0,
                    third["target"][1].as_f64().unwrap() + 4.0 * 3.0_f64.sqrt()
                ]);
                route["segments"].as_array_mut().unwrap().push(third);
                let mut runtime = runtime(&route);
                for (index, (before, after)) in [handoff(&mut runtime), next_handoff(&mut runtime)]
                    .into_iter()
                    .enumerate()
                {
                    let jump = (before.velocity.dx_m - after.velocity.dx_m)
                        .hypot(before.velocity.dy_m - after.velocity.dy_m);
                    assert!(before.velocity.magnitude() > 1e-6, "unnecessary stop: length={length}, middle={middle}, preplan={preplan}, boundary={index}");
                    if jump > 1e-6 {
                        failures.push(format!("length={length}, middle={middle}, preplan={preplan}, boundary={index}: v_in={:?}, v_out={:?}, jump={jump}", before.velocity, after.velocity));
                    }
                }
            }
        }
    }
    assert!(
        failures.is_empty(),
        "{} failures in 36 boundaries:\n{}",
        failures.len(),
        failures.into_iter().take(3).collect::<Vec<_>>().join("\n")
    );
}

#[test]
fn straight_curve_boundaries_do_not_jump_velocity_direction() {
    let mut failures = Vec::new();
    for first in ["STRAIGHT", "SMOOTH"] {
        for second in ["STRAIGHT", "SMOOTH"] {
            for angle in [5.0, 30.0, 60.0] {
                let mut route = two_leg_route(8.0, 8.0, angle, 0);
                route["segments"][0]["curveStyle"] = json!(first);
                route["segments"][1]["curveStyle"] = json!(second);
                let (before, after) = handoff(&mut runtime(&route));
                let jump = (before.velocity.dx_m - after.velocity.dx_m)
                    .hypot(before.velocity.dy_m - after.velocity.dy_m);
                if jump > 1e-6 {
                    failures.push(format!("first={first}, second={second}, angle={angle}: v_in={:?}, v_out={:?}, jump={jump}", before.velocity, after.velocity));
                }
            }
        }
    }
    assert!(
        failures.is_empty(),
        "{} failures in 12 cases:\n{}",
        failures.len(),
        failures.into_iter().take(3).collect::<Vec<_>>().join("\n")
    );
}

#[test]
fn explicit_stops_and_waits_have_zero_speed_on_both_sides() {
    for incoming in [0.01, 1.0, 8.0] {
        for angle in [0.0, 30.0, 90.0, 120.0] {
            for kind in ["stop", "wait"] {
                let mut route = two_leg_route(incoming, 1.0, angle, 2);
                route["segments"][1]["junction"] = json!({"type": kind, "durationS": 0.2});
                let mut runtime = runtime(&route);
                let start = runtime.runtime_start_pose();
                tick(&mut runtime, start, 0.0);
                let arrival = runtime.current_target_state(1000.0).unwrap();
                assert_eq!(arrival.velocity.magnitude(), 0.0);
                let pose = Pose2d::new(arrival.position.x_m, arrival.position.y_m, 0.0);
                tick(&mut runtime, pose, 0.0);
                runtime.notify_segment_arrived_by_tolerance(0.0);
                runtime.notify_blocking_done(0.0);
                runtime.notify_blocking_done(0.0);
                tick(&mut runtime, pose, if kind == "wait" { 0.2 } else { 0.0 });
                let departure = runtime
                    .current_target_state(if kind == "wait" { 0.2 } else { 0.0 })
                    .unwrap();
                assert_eq!(departure.velocity.magnitude(), 0.0);
            }
        }
    }
}

#[test]
fn capped_rotation_remains_continuous_at_flowing_boundaries() {
    let mut failures = Vec::new();
    for length in [0.1, 1.0, 8.0] {
        for angle in [0.0, 30.0] {
            for rate in [0.1, 1.0, 4.0] {
                let mut route = two_leg_route(length, 8.0, angle, 2);
                route["config"]["maxAngularVelocityRadS"] = json!(rate);
                route["segments"][0]["rotation"]["keyframes"] = json!([[1.0, 3.0]]);
                route["segments"][1]["rotation"]["startHeadingRad"] = json!(3.0);
                let (before, after) = handoff(&mut runtime(&route));
                let jump = (before.target_heading_rad - after.target_heading_rad).abs();
                if jump > 1e-6 {
                    failures.push(format!("length={length}, angle={angle}, rate={rate}: heading_in={}, heading_out={}", before.target_heading_rad, after.target_heading_rad));
                }
            }
        }
    }
    assert!(
        failures.is_empty(),
        "{} failures in 18 cases:\n{}",
        failures.len(),
        failures.into_iter().take(3).collect::<Vec<_>>().join("\n")
    );
}

#[test]
fn early_timeout_handoff_uses_attainable_start_velocity() {
    let mut failures = Vec::new();
    for angle in [0.0, 30.0] {
        for preplan in [0, 2] {
            let mut route = two_leg_route(8.0, 8.0, angle, preplan);
            route["segments"][0]["timeoutS"] = json!(0.01);
            let mut runtime = runtime(&route);
            let start = runtime.runtime_start_pose();
            tick(&mut runtime, start, 0.0);
            let before = runtime.current_target_state(0.02).unwrap();
            let pose = Pose2d::new(
                before.position.x_m,
                before.position.y_m,
                before.target_heading_rad,
            );
            tick(&mut runtime, pose, 0.02);
            runtime.notify_blocking_done(0.02);
            assert_eq!(runtime.current_segment_index(), 1);
            let after = runtime.current_target_state(0.02).unwrap();
            let jump = (before.velocity.dx_m - after.velocity.dx_m)
                .hypot(before.velocity.dy_m - after.velocity.dy_m);
            if jump > 1e-6 {
                failures.push(format!(
                    "angle={angle}, preplan={preplan}: v_in={:?}, v_out={:?}, jump={jump}",
                    before.velocity, after.velocity
                ));
            }
        }
    }
    assert!(
        failures.is_empty(),
        "{} failures in 4 cases:\n{}",
        failures.len(),
        failures.join("\n")
    );
}

#[test]
fn zero_length_boundaries_preserve_finite_reference_states() {
    for (incoming, outgoing) in [(0.0, 1.0), (1.0, 0.0), (0.0, 0.0)] {
        for heading in [0.0, 1.0] {
            for preplan in [0, 2] {
                let mut route = two_leg_route(incoming, outgoing, 0.0, preplan);
                route["segments"][0]["rotation"]["keyframes"] = json!([[1.0, heading]]);
                route["segments"][1]["rotation"]["startHeadingRad"] = json!(heading);
                let mut runtime = runtime(&route);
                let start = runtime.runtime_start_pose();
                tick(&mut runtime, start, 0.0);
                assert!(runtime.skipped_segments().is_empty());
                if runtime.is_complete() {
                    assert_eq!(incoming + outgoing, 0.0);
                    continue;
                }
                if runtime.current_segment_index() == 1 {
                    assert_eq!(incoming, 0.0);
                    let state = runtime.current_target_state(0.0).unwrap();
                    assert_eq!(state.velocity.magnitude(), 0.0);
                    assert!((state.target_heading_rad - heading).abs() < 1e-6);
                    continue;
                }
                let (before, after) = next_handoff(&mut runtime);
                for state in [before, after] {
                    assert!(state.position.x_m.is_finite() && state.position.y_m.is_finite());
                    assert!(state.target_heading_rad.is_finite());
                    assert!(state.velocity.magnitude().is_finite());
                }
                assert_eq!(before.velocity.magnitude(), after.velocity.magnitude());
                assert!((before.target_heading_rad - after.target_heading_rad).abs() < 1e-6);
            }
        }
    }
}

#[test]
fn natural_completion_preserves_capped_heading_reference() {
    let mut route = two_leg_route(0.1, 8.0, 0.0, 0);
    route["config"]["maxAngularVelocityRadS"] = json!(0.1);
    route["segments"][0]["rotation"]["keyframes"] = json!([[1.0, 3.0]]);
    route["segments"][1]["rotation"]["startHeadingRad"] = json!(3.0);
    let mut runtime = runtime(&route);
    let start = runtime.runtime_start_pose();
    tick(&mut runtime, start, 0.0);
    for step in 1..2000 {
        let now = f64::from(step) * 0.02;
        let before = runtime.current_target_state(now).unwrap();
        let pose = Pose2d::new(
            before.position.x_m,
            before.position.y_m,
            before.target_heading_rad,
        );
        tick(&mut runtime, pose, now);
        runtime.notify_blocking_done(now);
        if runtime.current_segment_index() == 1 {
            let after = runtime.current_target_state(now).unwrap();
            assert!(
                (before.target_heading_rad - after.target_heading_rad).abs() <= 0.1 * 0.02 + 1e-6,
                "at {now}s: heading {} -> {}",
                before.target_heading_rad,
                after.target_heading_rad
            );
            return;
        }
    }
    panic!("first leg did not complete in 40 seconds");
}

#[test]
fn blocking_commands_require_stopped_handoffs() {
    let mut failures = Vec::new();
    for side in ["runBefore", "runAfter"] {
        for angle in [0.0, 30.0] {
            for preplan in [0, 2] {
                let mut route = two_leg_route(8.0, 8.0, angle, preplan);
                let index = usize::from(side == "runBefore");
                route["segments"][index][side] = json!(["block"]);
                let (before, after) = handoff(&mut runtime(&route));
                if before.velocity.magnitude() > 1e-6 || after.velocity.magnitude() > 1e-6 {
                    failures.push(format!(
                        "side={side}, angle={angle}, preplan={preplan}: arrival={}, departure={}",
                        before.velocity.magnitude(),
                        after.velocity.magnitude()
                    ));
                }
            }
        }
    }
    assert!(
        failures.is_empty(),
        "{} failures in 8 cases:\n{}",
        failures.len(),
        failures.join("\n")
    );
}

fn random_unit(seed: &mut u64) -> f64 {
    *seed = seed
        .wrapping_mul(6364136223846793005)
        .wrapping_add(1442695040888963407);
    (*seed >> 11) as f64 / ((1_u64 << 53) as f64)
}

#[test]
fn seeded_split_groups_preserve_reference_handoffs() {
    for initial_seed in [0x6328_2026_u64, 0x5afe_2026_u64] {
        let mut seed = initial_seed;
        for case in 0..128 {
            let mut route = two_leg_route(1.0, 1.0, 0.0, case % 2 * 2);
            let prototype = route["segments"][1].clone();
            route["segments"] = json!([]);
            route["config"]["maxAngularVelocityRadS"] = json!(0.1 + 7.9 * random_unit(&mut seed));
            let count = 2 + (random_unit(&mut seed) * 3.0) as usize;
            let mut x = 5.0;
            let mut y = 8.0;
            let mut heading = 0.0;
            for index in 0..count {
                let length = 0.01 * 200_f64.powf(random_unit(&mut seed));
                let angle = if index == 0 {
                    0.0
                } else {
                    (random_unit(&mut seed) - 0.5) * 2.8
                };
                x += length * angle.cos();
                y += length * angle.sin();
                let mut leg = prototype.clone();
                leg["target"] = json!([x, y]);
                leg["constraints"] = json!([
                    0.5 + 4.5 * random_unit(&mut seed),
                    0.3 + 11.7 * random_unit(&mut seed),
                    0.2 + 14.8 * random_unit(&mut seed),
                    0.0,
                    0.0,
                    0.0
                ]);
                leg["curveStyle"] = json!(if random_unit(&mut seed) < 0.25 {
                    "STRAIGHT"
                } else {
                    "SMOOTH"
                });
                leg["junction"] = if random_unit(&mut seed) < 0.1 {
                    json!({"type": "stop"})
                } else {
                    json!({"type": "smooth", "fraction": 0.2 + 0.8 * random_unit(&mut seed)})
                };
                leg["rotation"]["startHeadingRad"] = json!(heading);
                if random_unit(&mut seed) < 0.3 {
                    heading = (random_unit(&mut seed) - 0.5) * 6.0;
                    leg["rotation"]["keyframes"] = json!([[1.0, heading]]);
                }
                route["segments"].as_array_mut().unwrap().push(leg);
            }
            let mut runtime = runtime(&route);
            for boundary in 1..count {
                let (before, after) = if boundary == 1 {
                    handoff(&mut runtime)
                } else {
                    next_handoff(&mut runtime)
                };
                let jump = (before.velocity.dx_m - after.velocity.dx_m)
                    .hypot(before.velocity.dy_m - after.velocity.dy_m);
                let yaw_jump = (before.target_heading_rad - after.target_heading_rad).abs();
                assert!(jump < 1e-6 && yaw_jump < 1e-6,
                    "seed={initial_seed:x}, case={case}, boundary={boundary}, speed jump={jump}, heading jump={yaw_jump}, route={route}");
            }
        }
    }
}

#[test]
fn seeded_timeout_handoffs_preserve_the_live_reference() {
    for initial_seed in [0x6328_7110_u64, 0x5afe_7110_u64] {
        let mut seed = initial_seed;
        for case in 0..48 {
            let angle = (random_unit(&mut seed) - 0.5) * 150.0;
            let mut route = two_leg_route(8.0, 8.0, angle, case % 2 * 2);
            let now = 0.02 + 0.5 * random_unit(&mut seed);
            route["segments"][0]["timeoutS"] = json!(now - 0.01);
            route["config"]["maxAngularVelocityRadS"] = json!(0.5);
            route["segments"][0]["rotation"]["keyframes"] = json!([[1.0, 1.0]]);
            route["segments"][1]["rotation"]["startHeadingRad"] = json!(1.0);
            let mut runtime = runtime(&route);
            let start = runtime.runtime_start_pose();
            tick(&mut runtime, start, 0.0);
            let before = runtime.current_target_state(now).unwrap();
            let pose = Pose2d::new(
                before.position.x_m,
                before.position.y_m,
                before.target_heading_rad,
            );
            tick(&mut runtime, pose, now);
            runtime.notify_blocking_done(now);
            assert_eq!(runtime.current_segment_index(), 1);
            let after = runtime.current_target_state(now).unwrap();
            let jump = (before.velocity.dx_m - after.velocity.dx_m)
                .hypot(before.velocity.dy_m - after.velocity.dy_m);
            let yaw_jump = (before.target_heading_rad - after.target_heading_rad).abs();
            assert!(jump < 1e-6 && yaw_jump < 1e-6,
                "seed={initial_seed:x}, case={case}, angle={angle}, now={now}, speed jump={jump}, heading jump={yaw_jump}");
        }
    }
}

#[test]
fn interrupted_straight_turn_uses_a_stopped_fallback() {
    for now in [0.02, 0.5, 2.0] {
        for preplan in [0, 2] {
            let mut route = two_leg_route(8.0, 8.0, 60.0, preplan);
            route["segments"][0]["timeoutS"] = json!(now - 0.01);
            route["segments"][1]["curveStyle"] = json!("STRAIGHT");
            let mut runtime = runtime(&route);
            let start = runtime.runtime_start_pose();
            tick(&mut runtime, start, 0.0);
            let before = runtime.current_target_state(now).unwrap();
            let pose = Pose2d::new(
                before.position.x_m,
                before.position.y_m,
                before.target_heading_rad,
            );
            tick(&mut runtime, pose, now);
            runtime.notify_blocking_done(now);
            assert_eq!(runtime.current_segment_index(), 1);
            assert!(runtime.skipped_segments().is_empty());
            assert_eq!(
                runtime
                    .current_target_state(now)
                    .unwrap()
                    .velocity
                    .magnitude(),
                0.0
            );
            assert!(
                runtime
                    .current_target_state(now + 0.02)
                    .unwrap()
                    .velocity
                    .magnitude()
                    <= 1.1 * 0.02 + 1e-6
            );
            let command = loop {
                match runtime.tick(pose, now, AutoTickInputs::default()) {
                    AutoTick::Command(command) => break command,
                    AutoTick::NeedsFreshInputs => continue,
                }
            };
            assert!(command.vx_mps.hypot(command.vy_mps) <= 0.03);
        }
    }
}

#[test]
fn a_replanned_exit_replaces_the_cached_junction_speed() {
    for preplan in [0, 2] {
        let mut route = two_leg_route(8.0, 8.0, 0.0, preplan);
        route["config"]["replan"]["enabled"] = json!(true);
        let mut runtime = runtime(&route);
        let start = runtime.runtime_start_pose();
        tick(&mut runtime, start, 0.0);
        let original = runtime.current_target_state(1000.0).unwrap();
        assert!(original.velocity.magnitude() > 3.0);
        let arrived = Pose2d::new(
            original.position.x_m,
            original.position.y_m,
            original.target_heading_rad,
        );
        tick(
            &mut runtime,
            Pose2d::new(arrived.x_m - 0.01, arrived.y_m, arrived.theta_rad),
            0.2,
        );
        let revised = runtime.current_target_state(1000.0).unwrap();
        assert!(revised.velocity.magnitude() > 0.0 && revised.velocity.magnitude() < 0.2);
        tick(&mut runtime, arrived, 0.2);
        runtime.notify_segment_arrived_by_tolerance(0.2);
        runtime.notify_blocking_done(0.2);
        runtime.notify_blocking_done(0.2);
        assert_eq!(runtime.current_segment_index(), 1);
        assert!(
            (runtime
                .current_target_state(0.2)
                .unwrap()
                .velocity
                .magnitude()
                - revised.velocity.magnitude())
            .abs()
                < 1e-8
        );
    }
}

#[test]
fn a_failed_leg_does_not_resume_at_its_nominal_junction_speed() {
    for preplan in [0, 2] {
        let mut runtime = runtime(&two_leg_route(8.0, 8.0, 0.0, preplan));
        let start = runtime.runtime_start_pose();
        tick(&mut runtime, start, 0.0);
        runtime.notify_segment_failed(0.2);
        runtime.notify_blocking_done(0.2);
        runtime.notify_blocking_done(0.2);
        assert_eq!(runtime.current_segment_index(), 1);
        assert_eq!(
            runtime
                .current_target_state(0.2)
                .unwrap()
                .velocity
                .magnitude(),
            0.0
        );
        assert!(runtime.missed_segments().contains(&0));
    }
}

#[test]
fn displaced_replans_keep_a_collinear_handoff_direction() {
    for preplan in [0, 2] {
        let mut route = two_leg_route(8.0, 8.0, 0.0, preplan);
        route["config"]["replan"]["enabled"] = json!(true);
        let mut runtime = runtime(&route);
        let start = runtime.runtime_start_pose();
        tick(&mut runtime, start, 0.0);
        tick(&mut runtime, Pose2d::new(7.0, 9.0, 0.0), 0.2);
        let arrival = runtime.current_target_state(1000.0).unwrap();
        assert!(arrival.velocity.dx_m > 1.0);
        assert!(arrival.velocity.dy_m.abs() < 1e-8);
        assert!(runtime.replan_stats().0 > 0);
    }
}

/// the first time on the active leg's clock at which `done` holds for its
/// reference state, by bisection between the last tick and 100 s on
fn first_reference_time(
    runtime: &AutoRuntime,
    from: f64,
    done: impl Fn(&TrajectoryState) -> bool,
) -> f64 {
    let (mut lo, mut hi) = (from, from + 100.0);
    for _ in 0..80 {
        let mid = 0.5 * (lo + hi);
        if done(&runtime.current_target_state(mid).unwrap()) {
            hi = mid;
        } else {
            lo = mid;
        }
    }
    hi
}

#[test]
fn a_robot_behind_its_reference_arrives_with_it_and_one_level_with_it_as_it_stops() {
    for robot_behind_m in [0.04, 0.0] {
        let mut route = two_leg_route(2.0, 2.0, 0.0, 2);
        route["config"]["translationTolM"] = json!(0.05);
        route["segments"][1]["junction"] = json!({"type": "stop"});
        let mut runtime = runtime(&route);
        let start = runtime.runtime_start_pose();
        tick(&mut runtime, start, 0.0);
        let end = runtime.current_target_state(1000.0).unwrap().position;
        // the reference 2 cm short of the leg's end, still moving
        let near = first_reference_time(&runtime, 0.0, |state| {
            (state.position.x_m - end.x_m).hypot(state.position.y_m - end.y_m) <= 0.02
        });
        let reference = runtime.current_target_state(near).unwrap();
        assert!(reference.velocity.magnitude() > 0.0);
        // the leg runs along +x, so behind is toward -x
        let robot = Pose2d::new(end.x_m - robot_behind_m, end.y_m, 0.0);
        tick(&mut runtime, robot, near);
        runtime.notify_segment_arrived_by_tolerance(near);
        runtime.notify_blocking_done(near);
        runtime.notify_blocking_done(near);
        if robot_behind_m > 0.0 {
            // inside the 5 cm tolerance, but 2 cm behind the reference
            assert_eq!(runtime.current_segment_index(), 0);
            assert_eq!(runtime.phase(), AutoPhase::Driving);
            let done = first_reference_time(&runtime, near, |state| {
                state.velocity.magnitude() == 0.0 && state.position == end
            });
            tick(&mut runtime, robot, done);
            runtime.notify_segment_arrived_by_tolerance(done);
            runtime.notify_blocking_done(done);
            runtime.notify_blocking_done(done);
        } else {
            // level with it, on a leg that ends at rest: the leg waits while
            // its reference moves faster than one loop of acceleration takes
            // away, the loop before the reference stops
            let done = first_reference_time(&runtime, near, |state| {
                state.velocity.magnitude() == 0.0 && state.position == end
            });
            let mut now = near;
            while runtime.current_segment_index() == 0 && now < done {
                now += 0.02;
                tick(&mut runtime, robot, now);
                runtime.notify_segment_arrived_by_tolerance(now);
                runtime.notify_blocking_done(now);
                runtime.notify_blocking_done(now);
            }
        }
        assert_eq!(runtime.current_segment_index(), 1);
        assert!(runtime.missed_segments().is_empty());
    }
}

#[test]
fn a_leg_that_hands_over_moving_ends_with_its_reference_within_the_replan_threshold() {
    let mut route = two_leg_route(2.0, 2.0, 30.0, 2);
    route["config"]["translationTolM"] = json!(0.05);
    let mut runtime = runtime(&route);
    let start = runtime.runtime_start_pose();
    tick(&mut runtime, start, 0.0);
    let end = runtime.current_target_state(1000.0).unwrap();
    assert!(end.velocity.magnitude() > 0.5, "the junction carries speed");
    let ends = first_reference_time(&runtime, 0.0, |state| *state == end);
    // the robot rides 10 cm to the side of its reference: outside the 5 cm
    // arrival tolerance, inside the 0.25 m replan threshold. The leg hands
    // over on the first tick its reference has ended, with no hold at the
    // junction point to pull the robot back to it.
    let mut now = 0.0;
    while runtime.current_segment_index() == 0 && now < ends + 0.04 {
        now += 0.02;
        let state = runtime.current_target_state(now).unwrap();
        let pose = Pose2d::new(state.position.x_m, state.position.y_m + 0.1, 0.0);
        command_tick(&mut runtime, pose, now);
    }
    assert_eq!(
        runtime.current_segment_index(),
        1,
        "still on the first leg at {now}"
    );
    assert!(runtime.missed_segments().is_empty());
}

#[test]
fn a_moving_leg_that_times_out_short_of_its_target_is_missed() {
    // 20 cm short is inside the 0.25 m replan threshold a moving handover
    // ends within, but a deadline is no handover: the leg is judged on its
    // 5 cm arrival tolerance
    let mut route = two_leg_route(2.0, 2.0, 30.0, 2);
    route["config"]["translationTolM"] = json!(0.05);
    route["segments"][0]["timeoutS"] = json!(0.3);
    let mut runtime = runtime(&route);
    let start = runtime.runtime_start_pose();
    tick(&mut runtime, start, 0.0);
    let end = runtime.current_target_state(1000.0).unwrap();
    assert!(end.velocity.magnitude() > 0.5, "the junction carries speed");
    let short = Pose2d::new(end.position.x_m - 0.2, end.position.y_m, 0.0);
    let mut now = 0.0;
    while runtime.current_segment_index() == 0 && now < 1.0 {
        now += 0.02;
        command_tick(&mut runtime, short, now);
    }
    assert!(now < 0.5, "the leg outlived its 0.3 s deadline: {now}");
    assert_eq!(runtime.missed_segments(), &[0]);
}

/// A leg of a route between the REEFSCAPE reefs: its end, whether the robot
/// faces its travel, and the heading it starts at.
type ReefLeg = ([f64; 2], bool, f64);

/// The time each leg of a smooth route from `start` through `legs` is planned
/// to take and the speed it ends at, a 0.88 m square robot planning them all
/// ahead.
fn reef_plans(start: [f64; 2], legs: &[ReefLeg]) -> Vec<(f64, f64)> {
    let toml = std::fs::read_to_string(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../website/public/examples/reefscape-2025.toml"
    ))
    .expect("read the REEFSCAPE 2025 pack");
    let segments: Vec<Value> = legs
        .iter()
        .enumerate()
        .map(|(i, (target, faces_travel, heading))| {
            let mut segment = json!({
                "target": target, "constraints": [4.5, 6.0, 8.0, 0.0, 0.0, 0.0],
                "rotation": { "startHeadingRad": heading, "faceTravel": faces_travel,
                    "keyframes": [] },
                "runBefore": [], "runDuring": [], "runAfter": [], "triggers": [],
                "hasUntil": false, "followBase": "TRAJECTORY", "followScalar": 0.0,
                "curveStyle": "SMOOTH"
            });
            if i > 0 {
                segment["junction"] = json!({ "type": "smooth", "fraction": 1.0 });
            }
            segment
        })
        .collect();
    let route = json!({
        "schema": "tempo.sequencing-route/v1",
        "originAlliance": "BLUE",
        "startPose": [start[0], start[1], legs[0].2],
        "config": {
            "robotRadiusM": 0.6222539674441618,
            "footprint": [[-0.44, -0.44], [0.44, -0.44], [0.44, 0.44], [-0.44, 0.44]],
            "gains": [8.0, 0.0, 0.0, 6.0, 0.0, 0.0],
            "replan": { "enabled": true, "trackingErrorThresholdM": 0.25,
                "minIntervalS": 0.1, "blendDurationS": 0.25, "asyncReplan": false },
            "translationTolM": 0.05,
            "rotationTolRad": 0.0523,
            "preplanAhead": legs.len(),
            "maxAngularVelocityRadS": 10.774082542378444,
            "outputAngularAccelerationRadS2": 28.34237166123131,
            "moduleSpeed": [5.0, 0.4640766376471643],
            "followerLatencyS": 0.0
        },
        "avoidZoneMask": "0",
        "segments": segments
    });
    let (mut config, start, segments) = route_from_json(&route.to_string()).unwrap();
    config.planning_mode = tempo_core::auto_runtime::PlanningMode::Replay;
    let pack = Arc::new(parse_game_pack(&toml).unwrap());
    let mut runtime = AutoRuntime::new(pack, config, start, segments, Alliance::Blue);
    let start = runtime.runtime_start_pose();
    for k in 0..10 {
        tick(&mut runtime, start, f64::from(k) * 1e-4);
    }
    let plans = runtime.planned_trajectories();
    assert_eq!(plans.len(), legs.len());
    plans
        .iter()
        .map(|plan| {
            let end = plan.sample(plan.duration_s());
            (plan.duration_s(), end.velocity.magnitude())
        })
        .collect()
}

/// Two waypoints whose speeds each hold the other's down settle in steps that
/// shrink. A negotiation that ran out of passes on them stopped the robot at
/// every waypoint of the route.
#[test]
fn waypoints_that_settle_slowly_do_not_stop_the_route() {
    let plans = reef_plans(
        [11.86456170776196, 6.893826246013432],
        &[
            (
                [10.285703000271758, 1.415713062643907],
                true,
                -0.7798338147625401,
            ),
            (
                [9.071850547478121, 6.952689611289884],
                true,
                -1.8514037932247718,
            ),
            (
                [7.685703330388743, 6.16126057837012],
                false,
                1.786608801075204,
            ),
            (
                [6.635854274640397, 2.087520741751559],
                true,
                1.786608801075204,
            ),
        ],
    );
    assert!(plans.iter().any(|&(_, end_mps)| end_mps > 1.0), "{plans:?}");
}

/// A leg whose first waypoint gives up its place on the fastest curve still
/// ends on that curve, as the negotiation planned it. Ending on the tangent
/// of the leg after it, whose handle is a third as long, took 5 s in place
/// of 2.2 s.
#[test]
fn a_leg_off_the_fastest_curve_ends_on_the_tangent_it_was_negotiated_with() {
    let plans = reef_plans(
        [12.329977439999546, 0.8540391582197395],
        &[
            (
                [11.86456170776196, 6.893826246013432],
                false,
                -0.7798338147625401,
            ),
            (
                [10.285703000271758, 1.415713062643907],
                true,
                -0.7798338147625401,
            ),
            (
                [9.071850547478121, 6.952689611289884],
                true,
                -1.8514037932247718,
            ),
        ],
    );
    assert!(plans.iter().all(|&(time_s, _)| time_s < 3.0), "{plans:?}");
}
