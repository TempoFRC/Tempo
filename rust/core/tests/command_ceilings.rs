//! The bound on the commands a route sends: the drivetrain's ceilings, not
//! the limits its legs plan with.
//!
//! A plan keeps to its leg's limits. The command a tick returns is that plan
//! plus feedback, and it is bounded by what the drivetrain can do
//! (`config.commandCeilings`: the wheel free speed, the motor force at the
//! current limit within traction, traction, and the turn those give), so
//! feedback may ask for more acceleration than the leg states while it makes
//! up a lag or a drift.
//!
//! The route here is two legs that meet at 90 degrees and flow through the
//! corner, planned at 2 m/s and 3 m/s^2 with the bindings' default gains, on
//! a drivetrain good for 4.5 m/s and 10 m/s^2 whose speed trails its
//! commands by a first-order lag. With 90 ms of lag and 20 ms of follower
//! latency stated, the robot runs 3.8 cm wide of the path a drivetrain
//! without lag drives; with commands bounded by the legs' limits it runs
//! 15.0 cm wide (measured 2026-11-13). With the lag stated as the latency it
//! stays within 1.0 cm either way.
//!
//! The ceilings bound a driving leg's command, its plan plus feedback. The
//! commands Tempo sends outside a follower, a hold, the stop after the route
//! ends and a loop with no pose, keep to the leg's limits.
//!
//! The follower's own shaping is unchanged: the speed it commands stays
//! within the leg's velocity limit, and a correction closes no faster than
//! the plan's acceleration can stop from.

#![allow(clippy::disallowed_methods)]

use std::sync::Arc;

use serde_json::Value;
use tempo_core::auto_runtime::{
    route_from_json, AutoPhase, AutoRuntime, AutoTick, AutoTickInputs, PlanningMode,
};
use tempo_core::field::{parse_game_pack, Alliance, GamePack, Pose2d};
use tempo_core::follower::ChassisSpeeds;
use tempo_core::output_limit::{FieldCommand, OutputLimits};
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

/// The legs' velocity, acceleration and centripetal acceleration limits.
const LEG: [f64; 3] = [2.0, 3.0, 3.0];
/// The drivetrain's ceilings, which leave the turn rate unbounded.
const CEILINGS: [f64; 3] = [4.5, 10.0, 10.0];

/// From (6, 2) east to (8, 2), then north to (8, 6) through the corner at
/// speed, every leg planned at [`LEG`]. Commands are bounded by
/// [`CEILINGS`], or with `ceilings` false by the legs' limits.
fn runtime(latency_s: f64, ceilings: bool) -> AutoRuntime {
    runtime_planning(latency_s, ceilings, PlanningMode::Replay)
}

/// [`runtime`], making its plans as `planning` says: a robot's replans are
/// made off the loop, and a relocalized leg holds until one lands.
fn runtime_planning(latency_s: f64, ceilings: bool, planning: PlanningMode) -> AutoRuntime {
    runtime_with(latency_s, ceilings, planning, LEG)
}

/// [`runtime_planning`] with every leg planned at `leg`: its velocity,
/// acceleration and centripetal acceleration limits.
fn runtime_with(
    latency_s: f64,
    ceilings: bool,
    planning: PlanningMode,
    leg: [f64; 3],
) -> AutoRuntime {
    let path = concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../tests/fixtures/sequencing/aim.route.json"
    );
    let mut route: Value =
        serde_json::from_str(&std::fs::read_to_string(path).expect("aim route")).unwrap();
    route["startPose"] = serde_json::json!([6.0, 2.0, 0.0]);
    route["config"]["followerLatencyS"] = Value::from(latency_s);
    // the bindings' default gains
    route["config"]["gains"] = serde_json::json!([8.0, 0.0, 0.0, 6.0, 0.0, 0.0]);
    if ceilings {
        route["config"]["commandCeilings"] =
            serde_json::json!([CEILINGS[0], CEILINGS[1], CEILINGS[2], "inf", "inf"]);
    }
    let mut first = route["segments"][0].clone();
    first["constraints"] = serde_json::json!([leg[0], leg[1], leg[2], 0.0, 0.0, 0.0]);
    first["aims"] = serde_json::json!([]);
    first["target"] = serde_json::json!([8.0, 2.0]);
    let mut second = first.clone();
    second["target"] = serde_json::json!([8.0, 6.0]);
    second["junction"] = serde_json::json!({"type": "smooth", "fraction": 1.0});
    route["segments"] = serde_json::json!([first, second]);
    let (mut config, start, segments) = route_from_json(&route.to_string()).expect("route parses");
    config.planning_mode = planning;
    AutoRuntime::new(pack(), config, start, segments, Alliance::Blue)
}

/// One loop of a drive: where the robot stood and the field command sent.
struct Loop {
    at: (f64, f64),
    command: FieldCommand,
    limits: OutputLimits,
}

/// Drive the route on a drivetrain whose speed trails its commands by a
/// first-order lag of `lag_s` and changes by at most [`CEILINGS`]'
/// acceleration.
fn drive(rt: &mut AutoRuntime, lag_s: f64) -> Vec<Loop> {
    let mut sim = SimPhysics::new(
        rt.runtime_start_pose(),
        SimPhysicsConfig {
            tick_s: TICK_S,
            motor_lag_tau_s: lag_s,
            accel_limit_mps2: CEILINGS[1],
            odom_sigma_xy_m: 0.0,
            odom_sigma_theta_rad: 0.0,
            loop_jitter_sigma_s: 0.0,
            seed: 7,
        },
    );
    let mut pose: Pose2d = rt.runtime_start_pose();
    let mut t = 0.0;
    let mut loops = Vec::new();
    while t < 30.0 && !rt.is_complete() {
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
        loops.push(Loop {
            at: (pose.x_m, pose.y_m),
            command: rt.last_field_command(),
            limits: rt
                .leg_command_limits(rt.current_segment_index())
                .or(rt.leg_command_limits(1))
                .expect("a leg's limits"),
        });
        let step = sim.step(cmd);
        pose = step.reported_pose;
        t = step.t_s;
    }
    assert!(rt.is_complete(), "the route completes");
    loops
}

/// The farthest any loop of `path` stood from the polyline `ideal` drove (m).
fn deviation(path: &[Loop], ideal: &[Loop]) -> f64 {
    let ideal: Vec<(f64, f64)> = ideal.iter().map(|l| l.at).collect();
    let mut worst: f64 = 0.0;
    for &(x, y) in path.iter().map(|l| &l.at) {
        let mut best = f64::INFINITY;
        for pair in ideal.windows(2) {
            let (ax, ay) = pair[0];
            let (bx, by) = pair[1];
            let (dx, dy) = (bx - ax, by - ay);
            let len2 = dx * dx + dy * dy;
            let u = if len2 > 0.0 {
                (((x - ax) * dx + (y - ay) * dy) / len2).clamp(0.0, 1.0)
            } else {
                0.0
            };
            best = best.min((x - ax - u * dx).hypot(y - ay - u * dy));
        }
        worst = worst.max(best);
    }
    worst
}

/// The farthest a drivetrain lagging `lag_s`, with `latency_s` stated, leaves
/// the path a drivetrain without lag drives (m). The drive without lag
/// states one loop of latency.
fn farthest(ceilings: bool, lag_s: f64, latency_s: f64) -> f64 {
    let ideal = drive(&mut runtime(TICK_S, ceilings), 0.0);
    let path = drive(&mut runtime(latency_s, ceilings), lag_s);
    deviation(&path, &ideal)
}

/// The largest acceleration (m/s^2) any command of `path` asks for over the
/// one before it. The legs' acceleration and centripetal limits are equal,
/// so a step the legs' limits allow is at most that limit.
fn hardest_step(path: &[Loop]) -> f64 {
    path.windows(2).fold(0.0, |most: f64, pair| {
        let (a, b) = (pair[0].command, pair[1].command);
        most.max((b.vx_mps - a.vx_mps).hypot(b.vy_mps - a.vy_mps) / TICK_S)
    })
}

#[test]
fn a_lag_the_latency_states_keeps_the_corner() {
    for lag in [0.02, 0.05, 0.09] {
        for ceilings in [false, true] {
            let worst = farthest(ceilings, lag, lag);
            assert!(
                worst <= 0.015,
                "lag and latency {lag} s, ceilings {ceilings}: {:.1} cm off the ideal path",
                100.0 * worst
            );
        }
    }
}

#[test]
fn feedback_within_the_ceilings_holds_the_corner_under_an_unstated_lag() {
    let by_legs = farthest(false, 0.09, 0.02);
    let by_ceilings = farthest(true, 0.09, 0.02);
    assert!(
        by_ceilings <= 0.045,
        "90 ms of lag with 20 ms stated: {:.1} cm off the ideal path",
        100.0 * by_ceilings
    );
    assert!(
        by_ceilings < 0.5 * by_legs,
        "{:.1} cm against {:.1} cm with commands bounded by the legs' limits",
        100.0 * by_ceilings,
        100.0 * by_legs
    );
}

#[test]
fn a_command_exceeds_a_stated_limit_while_catching_up() {
    let by_legs = hardest_step(&drive(&mut runtime(0.02, false), 0.09));
    assert!(
        by_legs <= LEG[1] * (1.0 + 1e-6),
        "bounded by the legs' limits, the hardest step asks {by_legs} m/s^2"
    );
    let by_ceilings = hardest_step(&drive(&mut runtime(0.02, true), 0.09));
    assert!(
        by_ceilings > 1.2 * LEG[1],
        "the hardest step asks {by_ceilings:.2} m/s^2 against the legs' {} m/s^2",
        LEG[1]
    );
}

/// A plan at the drivetrain's ceilings uses the whole of them, and its
/// commands may change a tenth faster than it, so feedback still has room:
/// under a lag the latency does not state, the hardest step asks more than
/// the plan's limit and no more than a tenth above it.
#[test]
fn feedback_has_a_tenth_above_a_plan_at_the_ceilings() {
    let at_ceilings = || runtime_with(0.02, true, PlanningMode::Replay, CEILINGS);
    for limits in [0, 1].map(|leg| at_ceilings().leg_command_limits(leg).expect("limits")) {
        assert_eq!(limits.max_speed_mps, CEILINGS[0]);
        assert_eq!(limits.max_acceleration_mps2, 1.1 * CEILINGS[1]);
        assert_eq!(limits.max_centripetal_mps2, 1.1 * CEILINGS[2]);
    }
    let path = drive(&mut at_ceilings(), 0.09);
    let hardest = hardest_step(&path);
    assert!(
        hardest > 1.02 * CEILINGS[1],
        "the hardest step asks {hardest:.2} m/s^2 of a plan at {} m/s^2",
        CEILINGS[1]
    );
    assert!(
        hardest <= 1.1 * CEILINGS[1] * (1.0 + 1e-6),
        "the hardest step asks {hardest:.2} m/s^2"
    );
    let fastest = path.iter().fold(0.0, |most: f64, l| {
        most.max(l.command.vx_mps.hypot(l.command.vy_mps))
    });
    assert!(fastest <= CEILINGS[0] * (1.0 + 1e-9), "{fastest} m/s");
    // a leg planned under the ceilings already has the room between them,
    // and its bound stays the ceilings
    let under = runtime(0.02, true).leg_command_limits(0).expect("limits");
    assert_eq!(under.max_acceleration_mps2, CEILINGS[1]);
    // without ceilings a command keeps to its leg's limits
    let unknown = runtime(0.02, false).leg_command_limits(0).expect("limits");
    assert_eq!(unknown.max_acceleration_mps2, LEG[1]);
}

/// The tenth is a swerve's. A tank and a mecanum drive were not measured
/// under it, and a leg of theirs planned at the ceilings keeps the ceilings
/// as the bounds on its commands' change.
#[test]
fn a_tank_and_a_mecanum_leg_at_the_ceilings_keep_the_ceilings() {
    let path = concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../tests/fixtures/sequencing/aim.route.json"
    );
    for kind in ["differential", "mecanum"] {
        let mut route: Value =
            serde_json::from_str(&std::fs::read_to_string(path).expect("aim route")).unwrap();
        route["startPose"] = serde_json::json!([6.0, 2.0, 0.0]);
        route["config"]["followerLatencyS"] = Value::from(0.02);
        route["config"]["gains"] = serde_json::json!([8.0, 0.0, 0.0, 6.0, 0.0, 0.0]);
        route["config"]["commandCeilings"] =
            serde_json::json!([CEILINGS[0], CEILINGS[1], CEILINGS[2], 6.0, 40.0]);
        let mut leg = route["segments"][0].clone();
        leg["constraints"] =
            serde_json::json!([CEILINGS[0], CEILINGS[1], CEILINGS[2], 0.0, 0.0, 0.0]);
        leg["aims"] = serde_json::json!([]);
        leg["target"] = serde_json::json!([9.0, 2.0]);
        if kind == "differential" {
            leg["followBase"] = Value::from("DIFFERENTIAL");
            leg["followTrackM"] = Value::from(0.6);
            leg["rotation"] =
                serde_json::json!({"startHeadingRad": 0.0, "faceTravel": true, "keyframes": []});
        } else {
            route["config"]["mecanum"] =
                serde_json::json!({"strafeEfficiency": 0.8, "turnRadiusM": 0.5});
        }
        route["segments"] = serde_json::json!([leg]);
        let (mut config, start, segments) =
            route_from_json(&route.to_string()).expect("route parses");
        config.planning_mode = PlanningMode::Replay;
        let rt = AutoRuntime::new(pack(), config, start, segments, Alliance::Blue);
        let limits = rt.leg_command_limits(0).expect("limits");
        assert_eq!(
            [
                limits.max_speed_mps,
                limits.max_acceleration_mps2,
                limits.max_centripetal_mps2
            ],
            CEILINGS,
            "{kind}"
        );
    }
}

/// The stop of a loop with no pose is Tempo's own, and keeps to the leg's
/// limits where the follower's commands have a tenth more.
#[test]
fn a_stop_of_tempos_own_keeps_to_the_limits_of_a_plan_at_the_ceilings() {
    let mut rt = runtime_with(0.02, true, PlanningMode::Replay, CEILINGS);
    let mut sim = lagging(&rt);
    let mut pose: Pose2d = rt.runtime_start_pose();
    let mut t = 0.0;
    while t < 0.3 {
        (pose, t) = step(&mut rt, &mut sim, pose, t);
    }
    let mut before = rt.last_field_command();
    assert!(before.vx_mps.hypot(before.vy_mps) > 1.0);
    let lost = Pose2d {
        x_m: f64::NAN,
        ..pose
    };
    for _ in 0..5 {
        let _ = rt.tick(lost, t, AutoTickInputs::default());
        t += TICK_S;
        let after = rt.last_field_command();
        assert!(
            asked(before, after) <= CEILINGS[1] * (1.0 + 1e-6),
            "a loop with no pose slows at {} m/s^2 against the leg's {} m/s^2",
            asked(before, after),
            CEILINGS[1]
        );
        before = after;
    }
}

#[test]
fn no_command_exceeds_the_ceilings() {
    // a drivetrain 200 ms behind its commands is pushed the hardest
    for lag in [0.0, 0.09, 0.2] {
        let path = drive(&mut runtime(0.02, true), lag);
        for limits in path.iter().map(|l| l.limits) {
            assert_eq!(
                [
                    limits.max_speed_mps,
                    limits.max_acceleration_mps2,
                    limits.max_centripetal_mps2
                ],
                CEILINGS
            );
        }
        let fastest = path.iter().fold(0.0, |most: f64, l| {
            most.max(l.command.vx_mps.hypot(l.command.vy_mps))
        });
        let hardest = hardest_step(&path);
        assert!(
            fastest <= CEILINGS[0] * (1.0 + 1e-9),
            "lag {lag}: {fastest} m/s"
        );
        assert!(
            hardest <= CEILINGS[1] * (1.0 + 1e-6),
            "lag {lag}: a step of {hardest} m/s^2"
        );
    }
}

#[test]
fn a_loop_with_no_pose_slows_within_the_legs_limits() {
    let mut rt = runtime(0.02, true);
    let mut sim = SimPhysics::new(
        rt.runtime_start_pose(),
        SimPhysicsConfig {
            tick_s: TICK_S,
            motor_lag_tau_s: 0.09,
            accel_limit_mps2: CEILINGS[1],
            odom_sigma_xy_m: 0.0,
            odom_sigma_theta_rad: 0.0,
            loop_jitter_sigma_s: 0.0,
            seed: 7,
        },
    );
    let mut pose: Pose2d = rt.runtime_start_pose();
    let mut t = 0.0;
    // half a second in, the first leg is at speed
    while t < 0.5 {
        let cmd = loop {
            match rt.tick(pose, t, AutoTickInputs::default()) {
                AutoTick::Command(cmd) => break cmd,
                AutoTick::NeedsFreshInputs => continue,
            }
        };
        if matches!(rt.phase(), AutoPhase::PreBlocking | AutoPhase::PostBlocking) {
            rt.notify_blocking_done(t);
        }
        let step = sim.step(cmd);
        pose = step.reported_pose;
        t = step.t_s;
    }
    let before = rt.last_field_command();
    let speed_before = before.vx_mps.hypot(before.vy_mps);
    assert!(
        speed_before > 1.0,
        "the leg is at speed: {speed_before} m/s"
    );
    let lost = Pose2d {
        x_m: f64::NAN,
        ..pose
    };
    let _ = rt.tick(lost, t, AutoTickInputs::default());
    let after = rt.last_field_command();
    let speed_after = after.vx_mps.hypot(after.vy_mps);
    let step = (after.vx_mps - before.vx_mps).hypot(after.vy_mps - before.vy_mps) / TICK_S;
    assert!(
        speed_after < speed_before,
        "{speed_before} -> {speed_after}"
    );
    assert!(
        step <= LEG[1] * (1.0 + 1e-6),
        "a loop with no pose slows at {step} m/s^2 against the leg's {} m/s^2",
        LEG[1]
    );
}

/// One loop of `rt` on `sim` from `pose` at `t`: the command sent, the pose
/// the drivetrain reports next and its clock.
fn step(rt: &mut AutoRuntime, sim: &mut SimPhysics, pose: Pose2d, t: f64) -> (Pose2d, f64) {
    let cmd = loop {
        match rt.tick(pose, t, AutoTickInputs::default()) {
            AutoTick::Command(cmd) => break cmd,
            AutoTick::NeedsFreshInputs => continue,
        }
    };
    if matches!(rt.phase(), AutoPhase::PreBlocking | AutoPhase::PostBlocking) {
        rt.notify_blocking_done(t);
    }
    let next = sim.step(cmd);
    (next.reported_pose, next.t_s)
}

fn lagging(rt: &AutoRuntime) -> SimPhysics {
    SimPhysics::new(
        rt.runtime_start_pose(),
        SimPhysicsConfig {
            tick_s: TICK_S,
            motor_lag_tau_s: 0.09,
            accel_limit_mps2: CEILINGS[1],
            odom_sigma_xy_m: 0.0,
            odom_sigma_theta_rad: 0.0,
            loop_jitter_sigma_s: 0.0,
            seed: 7,
        },
    )
}

/// The acceleration (m/s^2) the step from `before` to `after` asks for.
fn asked(before: FieldCommand, after: FieldCommand) -> f64 {
    (after.vx_mps - before.vx_mps).hypot(after.vy_mps - before.vy_mps) / TICK_S
}

#[test]
fn a_relocalized_leg_holds_within_the_legs_limits() {
    let mut rt = runtime_planning(0.02, true, PlanningMode::Robot);
    let mut sim = lagging(&rt);
    let mut pose: Pose2d = rt.runtime_start_pose();
    let mut t = 0.0;
    // a robot's first plan is made off the loop; drive until the leg is at
    // speed
    let mut speed = 0.0;
    while t < 5.0 && speed < 1.5 {
        (pose, t) = step(&mut rt, &mut sim, pose, t);
        let command = rt.last_field_command();
        speed = command.vx_mps.hypot(command.vy_mps);
        if speed == 0.0 {
            std::thread::sleep(std::time::Duration::from_millis(1));
        }
    }
    assert!(speed >= 1.5, "the leg reached {speed} m/s");
    // the estimate jumps a meter across the path, farther than a robot
    // moves in a loop: the leg holds while a plan is made from where the
    // robot now reads
    let jumped = Pose2d {
        y_m: pose.y_m + 1.0,
        ..pose
    };
    let mut before = rt.last_field_command();
    let mut slowed = 0;
    let mut reported = jumped;
    for _ in 0..4 {
        (reported, t) = step(&mut rt, &mut sim, reported, t);
        reported.y_m += 1.0;
        let after = rt.last_field_command();
        let slower = after.vx_mps.hypot(after.vy_mps) < before.vx_mps.hypot(before.vy_mps);
        if slower {
            slowed += 1;
            assert!(
                asked(before, after) <= LEG[1] * (1.0 + 1e-6),
                "the hold slows at {} m/s^2 against the leg's {} m/s^2",
                asked(before, after),
                LEG[1]
            );
        }
        before = after;
    }
    assert!(slowed >= 1, "the relocalized leg held");
}

#[test]
fn a_route_entered_moving_slows_within_the_legs_limits() {
    let mut rt = runtime(0.02, true);
    let mut sim = lagging(&rt);
    let mut pose: Pose2d = rt.runtime_start_pose();
    let mut t = 0.0;
    // the robot crosses the first leg at 1.5 m/s as the route starts, and
    // its plan starts from rest
    rt.set_measured_motion(ChassisSpeeds {
        vx_mps: 0.0,
        vy_mps: 1.5,
        omega_rad_ps: 0.0,
    });
    let mut before = FieldCommand {
        vx_mps: 0.0,
        vy_mps: 1.5,
        omega_rad_s: 0.0,
    };
    let mut slowing = 0;
    for _ in 0..50 {
        (pose, t) = step(&mut rt, &mut sim, pose, t);
        let after = rt.last_field_command();
        if after.vy_mps.abs() < 1e-9 {
            break;
        }
        slowing += 1;
        assert!(
            asked(before, after) <= LEG[1] * (1.0 + 1e-6),
            "loop {slowing}: the entry slows at {} m/s^2 against the leg's {} m/s^2",
            asked(before, after),
            LEG[1]
        );
        before = after;
    }
    // 1.5 m/s at 3 m/s^2 takes 25 loops
    assert!(slowing >= 20, "the entry slowed over {slowing} loops");
}

/// One leg east from (6, 2) to (9, 2) that turns half a radian on the way,
/// planned at [`LEG`], with `ceilings` as `config.commandCeilings`,
/// `differential` a tank leg and `turn_rate` the turn rate the config
/// states (rad/s), the fixture's 10.87 without one.
fn turning_route(
    ceilings: Value,
    differential: bool,
    turn_rate: Option<f64>,
) -> Result<AutoRuntime, String> {
    let path = concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../tests/fixtures/sequencing/aim.route.json"
    );
    let mut route: Value =
        serde_json::from_str(&std::fs::read_to_string(path).expect("aim route")).unwrap();
    route["startPose"] = serde_json::json!([6.0, 2.0, 0.0]);
    route["config"]["followerLatencyS"] = Value::from(0.02);
    route["config"]["gains"] = serde_json::json!([8.0, 0.0, 0.0, 6.0, 0.0, 0.0]);
    route["config"]["commandCeilings"] = ceilings;
    if let Some(turn_rate) = turn_rate {
        route["config"]["maxAngularVelocityRadS"] = Value::from(turn_rate);
    }
    let mut leg = route["segments"][0].clone();
    leg["constraints"] = serde_json::json!([LEG[0], LEG[1], LEG[2], 0.0, 0.0, 0.0]);
    leg["aims"] = serde_json::json!([]);
    leg["target"] = serde_json::json!([9.0, 2.0]);
    if differential {
        leg["followBase"] = Value::from("DIFFERENTIAL");
        leg["followTrackM"] = Value::from(0.6);
        leg["rotation"] =
            serde_json::json!({"startHeadingRad": 0.0, "faceTravel": true, "keyframes": []});
    } else {
        leg["rotation"] = serde_json::json!({
            "startHeadingRad": 0.0,
            "faceTravel": false,
            "keyframes": [[1.0, 0.5, null]],
        });
    }
    route["segments"] = serde_json::json!([leg]);
    let (mut config, start, segments) = route_from_json(&route.to_string())?;
    config.planning_mode = PlanningMode::Replay;
    Ok(AutoRuntime::new(
        pack(),
        config,
        start,
        segments,
        Alliance::Blue,
    ))
}

#[test]
fn ceilings_are_five_positive_numbers() {
    for bad in [
        serde_json::json!([5.0, 0.0, 10.0, 10.0, 4.0, 8.0]),
        serde_json::json!([5.0, 10.0, 10.0, 4.0]),
        serde_json::json!([5.0, 10.0, 10.0, 4.0, 0.0]),
        serde_json::json!([5.0, -1.0, 10.0, 4.0, 8.0]),
        serde_json::json!([5.0, "nan", 10.0, 4.0, 8.0]),
        serde_json::json!([5.0, null, 10.0, 4.0, 8.0]),
        serde_json::json!(5.0),
    ] {
        let refusal = turning_route(bad.clone(), false, None).err();
        assert!(
            refusal
                .as_deref()
                .is_some_and(|text| text.contains("commandCeilings")),
            "{bad}: {refusal:?}"
        );
    }
    assert!(turning_route(
        serde_json::json!([5.0, 10.0, 10.0, "inf", "inf"]),
        false,
        None
    )
    .is_ok());
}

#[test]
fn a_holonomic_leg_takes_the_angular_ceilings_and_a_differential_leg_none() {
    let ceilings = serde_json::json!([4.5, 10.0, 10.0, 6.0, 40.0]);
    // the fixture's route states a turn rate above the ceiling and no
    // angular acceleration
    let swerve = turning_route(ceilings.clone(), false, None).unwrap();
    let limits = swerve.leg_command_limits(0).unwrap();
    assert!(
        limits.max_angular_velocity_rad_s >= 6.0 && limits.max_angular_velocity_rad_s.is_finite()
    );
    assert!(limits.max_angular_acceleration_rad_s2 == 40.0);
    // with no angular limit stated at all the ceilings still hold
    let path = concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../tests/fixtures/sequencing/aim.route.json"
    );
    let mut route: Value = serde_json::from_str(&std::fs::read_to_string(path).unwrap()).unwrap();
    route["config"]["commandCeilings"] = ceilings.clone();
    let block = route["config"].as_object_mut().unwrap();
    block.remove("maxAngularVelocityRadS");
    block.remove("outputAngularAccelerationRadS2");
    route["segments"][0]["aims"] = serde_json::json!([]);
    route["segments"][0]["rotation"] =
        serde_json::json!({"startHeadingRad": 0.0, "faceTravel": false, "keyframes": []});
    let (config, start, segments) = route_from_json(&route.to_string()).expect("route parses");
    let unset = AutoRuntime::new(pack(), config, start, segments, Alliance::Blue);
    assert!(unset
        .leg_output_limits(0)
        .unwrap()
        .max_angular_velocity_rad_s
        .is_infinite());
    let limits = unset.leg_command_limits(0).unwrap();
    assert_eq!(
        [
            limits.max_angular_velocity_rad_s,
            limits.max_angular_acceleration_rad_s2
        ],
        [6.0, 40.0]
    );
    let tank = turning_route(ceilings, true, None).unwrap();
    let limits = tank.leg_command_limits(0).unwrap();
    assert!(limits.max_angular_velocity_rad_s.is_infinite());
    assert!(limits.max_angular_acceleration_rad_s2.is_infinite());
}

#[test]
fn translation_and_turn_share_the_module_speed() {
    // modules 0.5 m out: 2.2 m/s of wheel speed is 4.4 rad/s in place. The
    // leg plans 2 m/s and states 0.4 rad/s of turn, which together ask the
    // modules for the whole 2.2 m/s, and heading feedback may turn faster
    // than the 0.4 rad/s up to the 4.4 rad/s ceiling
    let ceilings = [2.2, 10.0, 10.0, 4.4, 100.0];
    let mut rt = turning_route(serde_json::json!(ceilings), false, Some(0.4)).unwrap();
    let mut sim = lagging(&rt);
    let mut pose: Pose2d = rt.runtime_start_pose();
    let mut t = 0.0;
    let mut most: f64 = 0.0;
    let mut turned: f64 = 0.0;
    while t < 30.0 && !rt.is_complete() {
        // at speed, the heading reads 0.3 rad off for half a second, and
        // heading feedback turns the robot to make it up
        let off = if (0.8..1.3).contains(&t) { 0.3 } else { 0.0 };
        let reported = Pose2d {
            theta_rad: pose.theta_rad + off,
            ..pose
        };
        (pose, t) = step(&mut rt, &mut sim, reported, t);
        if rt.phase() == AutoPhase::Driving {
            if let Some(target) = rt.current_segment_target() {
                if (pose.x_m - target.x_m).hypot(pose.y_m - target.y_m) <= 0.05 {
                    rt.notify_segment_arrived_by_tolerance(t);
                }
            }
        }
        let command = rt.last_field_command();
        let module = command.vx_mps.hypot(command.vy_mps)
            + command.omega_rad_s.abs() * ceilings[0] / ceilings[3];
        most = most.max(module);
        turned = turned.max(command.omega_rad_s.abs());
        assert!(
            module <= ceilings[0] * (1.0 + 1e-9),
            "t {t:.2}: an outer module is asked for {module} m/s"
        );
    }
    // the bound was reached, by a turn faster than the leg states
    assert!(most > 0.999 * ceilings[0], "the modules reached {most} m/s");
    assert!(turned > 0.45, "the robot turned at {turned} rad/s");
}

#[test]
fn the_module_bound_keeps_the_step_from_the_last_command() {
    use tempo_core::auto_runtime::limit_within_modules;
    use tempo_core::output_limit::OutputLimiter;
    // modules 0.5 m out, a leg at 2 m/s that states 1 rad/s: the last
    // command already asks the modules for the whole speed ceiling, and the
    // next asks for more turn
    let ceilings = [5.0, 3.0, 3.0, 10.0, 40.0];
    let limits = OutputLimits {
        max_speed_mps: 5.0,
        max_acceleration_mps2: 3.0,
        max_centripetal_mps2: 3.0,
        max_angular_velocity_rad_s: 10.0,
        max_angular_acceleration_rad_s2: 40.0,
    };
    let mut output = OutputLimiter::default();
    let last = FieldCommand {
        vx_mps: 2.0,
        vy_mps: 0.0,
        omega_rad_s: 6.0,
    };
    output.limit(1.0, last, OutputLimits::NONE);
    let (_, sent) = limit_within_modules(
        &mut output,
        1.0 + TICK_S,
        FieldCommand {
            vx_mps: 2.0,
            vy_mps: 0.0,
            omega_rad_s: 6.8,
        },
        Some(FieldCommand::ZERO),
        limits,
        Some((ceilings, 1.0)),
    );
    assert!(
        asked(last, sent) <= 3.0 * (1.0 + 1e-9),
        "the module bound moves the translation at {} m/s^2: {sent:?}",
        asked(last, sent)
    );
    let module = sent.vx_mps.hypot(sent.vy_mps) / 5.0 + sent.omega_rad_s.abs() / 10.0;
    assert!(
        module <= 1.0 + 1e-9,
        "{sent:?} asks {module} of the modules"
    );
    assert_eq!(output.last(), sent);
}
