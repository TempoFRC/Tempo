//! Routes a Setlist drives back to back flow through the join: the first ends
//! moving into the second, at the speed a junction inside one route carries,
//! and the second starts from that motion on the loop the first ends, on a
//! plan made ahead from where the first planned to hand the robot over. The
//! join stops where something is authored to happen at rest there.
//!
//! The routes run in the REEFSCAPE 2025 pack's open lane beside the blue
//! reef, on a lag-free sim, each runtime on its own clock from the loop it
//! starts on, as a binding runs them.

#![allow(clippy::disallowed_methods)]

use std::sync::Arc;

use serde_json::{json, Value};
use tempo_core::auto_runtime::{
    route_from_json, AutoPhase, AutoRuntime, AutoTick, AutoTickInputs, FlowTarget, PlannedExit,
    PlanningMode,
};
use tempo_core::field::{parse_game_pack, Alliance, GamePack, Pose2d};
use tempo_core::follower::ChassisSpeeds;
use tempo_core::sim_physics::{SimPhysics, SimPhysicsConfig};
use tempo_core::spline::Vector2d;

/// the guides' robot's limits: 4.57 m/s and 10.79 m/s^2
const LIMITS: [f64; 6] = [4.571056096067638, 10.791, 10.791, 0.0, 0.0, 0.0];
const TICK_S: f64 = 0.02;

fn teaching_pack() -> Arc<GamePack> {
    let toml = std::fs::read_to_string(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../website/public/examples/reefscape-2025.toml"
    ))
    .expect("read the REEFSCAPE 2025 pack");
    Arc::new(parse_game_pack(&toml).expect("pack parses"))
}

/// a route from `start` through `targets`, each leg at `limits` and holding
/// heading 0, with `run_after` on its last leg
fn route(start: [f64; 3], targets: &[[f64; 2]], limits: [f64; 6], run_after: &[&str]) -> Value {
    let last = targets.len() - 1;
    let segments: Vec<Value> = targets
        .iter()
        .enumerate()
        .map(|(index, target)| {
            let mut segment = json!({
                "target": target,
                "constraints": limits,
                "rotation": {"startHeadingRad": 0.0, "faceTravel": false,
                    "keyframes": [[1.0, 0.0, null]]},
                "runBefore": [], "runDuring": [],
                "runAfter": if index == last { json!(run_after) } else { json!([]) },
                "triggers": [],
                "hasUntil": false, "followBase": "TRAJECTORY", "followScalar": 0.0,
                "curveStyle": "SMOOTH"
            });
            if index > 0 {
                segment["junction"] = json!({"type": "smooth", "fraction": 1.0});
            }
            segment
        })
        .collect();
    json!({
        "schema": "tempo.sequencing-route/v1",
        "route": "runtime",
        "originAlliance": "BLUE",
        "startPose": start,
        "config": {
            "robotRadiusM": 0.6293250352560272,
            "obstacleMarginM": 0.1,
            "gains": [8.0, 0.0, 0.0, 6.0, 0.0, 0.0],
            "replan": {
                "enabled": true,
                "trackingErrorThresholdM": 0.25,
                "minIntervalS": 0.1,
                "blendDurationS": 0.25,
                "asyncReplan": false
            },
            "translationTolM": 0.05,
            "rotationTolRad": 0.05235987755982989,
            "preplanAhead": 2,
            "maxAngularVelocityRadS": 10.774082542378444,
            "followerLatencyS": 0.0,
            "outputAngularAccelerationRadS2": 34.67920892920406
        },
        "avoidZoneMask": "0",
        "segments": segments
    })
}

fn runtime(route: &Value, mode: PlanningMode) -> AutoRuntime {
    let (mut config, start, segments) = route_from_json(&route.to_string()).expect("route parses");
    config.planning_mode = mode;
    if mode == PlanningMode::Robot {
        config.plan_wait_s = 0.0;
    }
    AutoRuntime::new(teaching_pack(), config, start, segments, Alliance::Blue)
}

/// what `next` hands the runtime before it, joined at the arrival
/// `fraction`, with a drive to its start at the robot's own limits
fn target_of(next: &Value, fraction: f64) -> FlowTarget {
    FlowTarget {
        fraction,
        next: next.clone(),
        connector: json!({"constraints": LIMITS, "freeHeading": false,
            "differential": false, "trackM": 0.0}),
        compare_heading: None,
        tolerances: None,
    }
}

/// One loop of the drive: what the runtimes commanded and how fast the robot
/// moved.
#[derive(Clone, Copy)]
struct Loop {
    route: usize,
    pose: Pose2d,
    command: ChassisSpeeds,
    speed_mps: f64,
    phase: AutoPhase,
    holding: bool,
}

impl std::fmt::Debug for Loop {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(
            f,
            "route {} {:?}{} command {:.3} m/s, robot {:.3} m/s",
            self.route,
            self.phase,
            if self.holding { " holding" } else { "" },
            planar(self.command),
            self.speed_mps
        )
    }
}

fn command_of(rt: &mut AutoRuntime, pose: Pose2d, now_s: f64) -> ChassisSpeeds {
    loop {
        match rt.tick(pose, now_s, AutoTickInputs::default()) {
            AutoTick::Command(command) => break command,
            AutoTick::NeedsFreshInputs => continue,
        }
    }
}

/// the host's signals after a tick: an arrival inside 5 cm, and the
/// blocking phases, whose hooks the test runs as done at once
fn signal(rt: &mut AutoRuntime, pose: Pose2d, now_s: f64) {
    if rt.phase() == AutoPhase::Driving {
        if let Some(target) = rt.current_segment_target() {
            if (pose.x_m - target.x_m).hypot(pose.y_m - target.y_m) <= 0.05 {
                rt.notify_segment_arrived_by_tolerance(now_s);
            }
        }
    } else if matches!(rt.phase(), AutoPhase::PreBlocking | AutoPhase::PostBlocking) {
        rt.notify_blocking_done(now_s);
    }
}

/// Drive `routes` in turn on one sim, as a Setlist's chained steps do: a
/// route that ends moving hands the next its last command on the loop it
/// ends, and the next ticks on that same loop; a route that ends at rest
/// ends its loop. `expect` has each next route plan its first leg ahead from
/// the route before's planned exit.
fn drive_chain(routes: &mut [AutoRuntime], expect: bool) -> Vec<Loop> {
    drive_chain_exits(routes, expect, false).0
}

/// [`drive_chain`] for robot runtimes, whose workers plan on the wall clock
fn drive_robot_chain(routes: &mut [AutoRuntime], expect: bool) -> Vec<Loop> {
    drive_chain_exits(routes, expect, true).0
}

/// [`drive_chain`], with where each route first planned to hand over
fn drive_chain_exits(
    routes: &mut [AutoRuntime],
    expect: bool,
    robot: bool,
) -> (Vec<Loop>, Vec<Option<PlannedExit>>) {
    drive_lagging_chain(routes, expect, robot, 0.0)
}

/// [`drive_chain_exits`] on a drivetrain whose speed follows each command
/// with the first-order time constant `lag_s`
fn drive_lagging_chain(
    routes: &mut [AutoRuntime],
    expect: bool,
    robot: bool,
    lag_s: f64,
) -> (Vec<Loop>, Vec<Option<PlannedExit>>) {
    let start = routes[0].runtime_start_pose();
    let mut sim = SimPhysics::new(
        start,
        SimPhysicsConfig {
            tick_s: TICK_S,
            motor_lag_tau_s: lag_s,
            accel_limit_mps2: 0.0,
            odom_sigma_xy_m: 0.0,
            odom_sigma_theta_rad: 0.0,
            loop_jitter_sigma_s: 0.0,
            seed: 3,
        },
    );
    let mut pose = start;
    let mut speed = 0.0;
    let mut loops = Vec::new();
    let mut current = 0;
    let mut began = 0.0;
    let mut t = 0.0;
    let mut expected = vec![false; routes.len()];
    let mut exits = vec![None; routes.len()];
    while t < 20.0 && current < routes.len() {
        let mut command = command_of(&mut routes[current], pose, t - began);
        signal(&mut routes[current], pose, t - began);
        if exits[current].is_none() {
            exits[current] = routes[current].planned_exit();
        }
        if expect && current + 1 < routes.len() && !expected[current + 1] {
            if let Some(exit) = routes[current].planned_exit() {
                expected[current + 1] =
                    routes[current + 1].expect_entry(exit.pose, exit.velocity, exit.omega);
            }
        }
        let mut route = current;
        if routes[current].is_complete() {
            let flowed = routes[current].flowed_out();
            current += 1;
            began = t;
            if current < routes.len() {
                if let Some(left) = flowed {
                    assert!(routes[current].flow_in(left.velocity, left.omega));
                    command = command_of(&mut routes[current], pose, 0.0);
                    signal(&mut routes[current], pose, 0.0);
                    route = current;
                }
            }
        }
        loops.push(Loop {
            route,
            pose,
            command,
            speed_mps: speed,
            phase: routes[route].phase(),
            holding: routes[route].holding_for_plan(),
        });
        pose = sim.step(command).reported_pose;
        speed = (command.vx_mps).hypot(command.vy_mps);
        t += TICK_S;
        if robot {
            // a robot's workers plan on the wall clock
            std::thread::sleep(std::time::Duration::from_millis(4));
        }
    }
    assert_eq!(current, routes.len(), "every route finishes");
    (loops, exits)
}

fn planar(command: ChassisSpeeds) -> f64 {
    command.vx_mps.hypot(command.vy_mps)
}

/// the loops either side of the join into route `next`
fn around_join(loops: &[Loop], next: usize) -> (&[Loop], usize) {
    let join = loops
        .iter()
        .position(|l| l.route == next)
        .expect("the next route runs");
    (loops, join)
}

fn lane_routes() -> (Value, Value) {
    let first = route([2.2, 1.5, 0.0], &[[2.2, 3.2]], LIMITS, &[]);
    let second = route([2.2, 3.2, 0.0], &[[2.8, 5.2]], LIMITS, &[]);
    (first, second)
}

#[test]
fn a_route_that_ends_on_the_next_routes_start_flows_through_the_join() {
    let (first, second) = lane_routes();
    let mut routes = [
        runtime(&first, PlanningMode::Replay),
        runtime(&second, PlanningMode::Replay),
    ];
    assert!(routes[0].flow_into(&target_of(&second, 1.0)).unwrap());
    let loops = drive_chain(&mut routes, true);
    let (loops, join) = around_join(&loops, 1);
    // no loop between the first route's driving and the second's commands
    // zero, and the robot keeps most of its speed through the join
    let window = &loops[join.saturating_sub(10)..(join + 10).min(loops.len())];
    for l in window {
        assert!(
            planar(l.command) > 0.5,
            "the command stays moving through the join: {window:#?}"
        );
    }
    assert_eq!(
        loops[join].phase,
        AutoPhase::Driving,
        "the second drives at once"
    );
    assert!(!loops[join].holding, "the second route waits for no plan");
    let carried = loops[join - 1].speed_mps;
    assert!(
        carried > 1.0,
        "the robot meets the join moving at {carried} m/s"
    );
}

/// A drivetrain that lags its commands trails the first route's reference,
/// which runs out while the robot is still short of the join: the robot
/// keeps closing on it and hands over moving, so the second route flows in
/// on the plan made ahead with no loop at rest. A team's REBUILT auto, in
/// one simulated run of 13, braked to rest 4 cm short of such a join and started
/// the next route a loop later (2026-10-27).
#[test]
fn a_robot_that_trails_its_reference_still_flows_through_the_join() {
    let (first, second) = lane_routes();
    let mut routes = [
        runtime(&first, PlanningMode::Replay),
        runtime(&second, PlanningMode::Replay),
    ];
    assert!(routes[0].flow_into(&target_of(&second, 1.0)).unwrap());
    let (loops, _) = drive_lagging_chain(&mut routes, true, false, 0.15);
    let (loops, join) = around_join(&loops, 1);
    let window = &loops[join.saturating_sub(10)..(join + 10).min(loops.len())];
    for l in window {
        assert!(
            planar(l.command) > 0.5,
            "the command stays moving through the join: {window:#?}"
        );
    }
    assert_eq!(loops[join].phase, AutoPhase::Driving);
    assert!(!loops[join].holding, "the second route waits for no plan");
}

#[test]
fn a_robot_planned_join_takes_the_plan_made_ahead_on_its_first_loop() {
    let (first, second) = lane_routes();
    let mut routes = [
        runtime(&first, PlanningMode::Robot),
        runtime(&second, PlanningMode::Robot),
    ];
    assert!(routes[0].flow_into(&target_of(&second, 1.0)).unwrap());
    for rt in routes.iter_mut() {
        // the plans a robot makes ahead of the auto
        while !rt.warm() {
            std::thread::sleep(std::time::Duration::from_millis(1));
        }
    }
    let loops = drive_robot_chain(&mut routes, true);
    let (loops, join) = around_join(&loops, 1);
    // nothing in the robot's loops holds at the join: the first route's last
    // plan landed ahead of its leg, and the second's first plan was made ahead
    // from where the first planned to hand over
    assert!(
        !loops[join].holding,
        "the second route holds for no plan: {:#?}",
        &loops[join - 3..join + 3]
    );
    assert_eq!(loops[join].phase, AutoPhase::Driving);
    assert!(planar(loops[join].command) > 0.5);
}

#[test]
fn without_a_plan_made_ahead_the_join_coasts_rather_than_stops() {
    let (first, second) = lane_routes();
    let mut routes = [
        runtime(&first, PlanningMode::Robot),
        runtime(&second, PlanningMode::Robot),
    ];
    assert!(routes[0].flow_into(&target_of(&second, 1.0)).unwrap());
    while !routes[0].warm() {
        std::thread::sleep(std::time::Duration::from_millis(1));
    }
    let loops = drive_robot_chain(&mut routes, false);
    let (loops, join) = around_join(&loops, 1);
    for l in &loops[join..(join + 5).min(loops.len())] {
        assert!(
            planar(l.command) > 0.5,
            "a held leg coasts on the motion it flowed in with: {l:?}"
        );
    }
}

#[test]
fn an_authored_stop_at_the_end_of_the_route_still_stops() {
    let (first, second) = lane_routes();
    let mut routes = [
        runtime(&first, PlanningMode::Replay),
        runtime(&second, PlanningMode::Replay),
    ];
    assert!(!routes[0].flow_into(&target_of(&second, 0.0)).unwrap());
    let loops = drive_chain(&mut routes, true);
    let (loops, join) = around_join(&loops, 1);
    assert!(
        loops[join - 1].speed_mps < 1e-6 || planar(loops[join - 1].command) < 1e-6,
        "the first route ends at rest: {:?}",
        &loops[join - 3..=join]
    );
}

#[test]
fn a_last_leg_with_run_after_hooks_ends_at_rest() {
    let first = route([2.2, 1.5, 0.0], &[[2.2, 3.2]], LIMITS, &["intake"]);
    let (_, second) = lane_routes();
    let mut rt = runtime(&first, PlanningMode::Replay);
    assert!(!rt.flow_into(&target_of(&second, 1.0)).unwrap());
}

#[test]
fn the_exit_speed_is_the_junction_turn_cap_of_the_lower_top_speed() {
    let (first, _) = lane_routes();
    // straight on at a lower top speed: the slower route's top
    let slow = route(
        [2.2, 3.2, 0.0],
        &[[2.2, 5.2]],
        [0.5, 10.791, 10.791, 0.0, 0.0, 0.0],
        &[],
    );
    let mut rt = runtime(&first, PlanningMode::Replay);
    assert!(rt.flow_into(&target_of(&slow, 1.0)).unwrap());
    let mut routes = [rt, runtime(&slow, PlanningMode::Replay)];
    let (_, exits) = drive_chain_exits(&mut routes, true, false);
    let carried = exits[0]
        .expect("the first route plans to flow out")
        .velocity
        .magnitude();
    assert!(
        (carried - 0.5).abs() < 1e-6,
        "the first route plans to leave at the second's 0.5 m/s: {carried}"
    );
    // a turn that reverses the robot's travel carries nothing
    let (first, _) = lane_routes();
    let back = route([2.2, 3.2, 0.0], &[[2.2, 1.9]], LIMITS, &[]);
    let mut rt = runtime(&first, PlanningMode::Replay);
    assert!(!rt.flow_into(&target_of(&back, 1.0)).unwrap());
    // a turn of 108 degrees is rounded at the speed its curve allows
    let sharp = route([2.2, 3.2, 0.0], &[[3.7, 2.7]], LIMITS, &[]);
    let mut rt = runtime(&first, PlanningMode::Replay);
    assert!(rt.flow_into(&target_of(&sharp, 1.0)).unwrap());
    let mut routes = [rt, runtime(&sharp, PlanningMode::Replay)];
    let (_, exits) = drive_chain_exits(&mut routes, true, false);
    let carried = exits[0]
        .expect("the first route plans to flow out")
        .velocity
        .magnitude();
    assert!(
        carried > 0.3 && carried < LIMITS[0],
        "rounds the corner at {carried} m/s"
    );
}

#[test]
fn a_next_route_that_cannot_leave_along_the_arrival_turns_onto_its_own_way() {
    let (first, _) = lane_routes();
    // a straight route leaves along its chord, 19 degrees off the arrival:
    // the join carries what keeps the step between the two directions
    // within two loops of the acceleration limit
    let mut straight = route([2.2, 3.2, 0.0], &[[2.7, 4.6]], LIMITS, &[]);
    straight["segments"][0]["curveStyle"] = json!("STRAIGHT");
    let mut rt = runtime(&first, PlanningMode::Replay);
    assert!(rt.flow_into(&target_of(&straight, 1.0)).unwrap());
    let mut routes = [rt, runtime(&straight, PlanningMode::Replay)];
    let (loops, exits) = drive_chain_exits(&mut routes, true, false);
    let carried = exits[0]
        .expect("the first route plans to flow out")
        .velocity
        .magnitude();
    let turn = (0.5_f64).atan2(1.4);
    let step = 2.0 * TICK_S * LIMITS[1];
    let bound = step / (2.0 * (turn / 2.0).sin());
    assert!(
        carried > 0.5 && carried <= bound + 1e-6,
        "carries {carried} m/s, within {bound}"
    );
    let (loops, join) = around_join(&loops, 1);
    for l in &loops[join.saturating_sub(3)..join + 3] {
        assert!(planar(l.command) > 0.3, "no stop at the join: {l:?}");
    }
}

#[test]
fn a_route_ending_away_from_the_next_start_flows_toward_it_at_the_robots_top_speed() {
    let (first, _) = lane_routes();
    // the next route starts 0.6 m on and slow; the drive to its start comes
    // between at the robot's own top speed
    let slow = route(
        [2.2, 3.8, 0.0],
        &[[2.2, 5.2]],
        [0.5, 10.791, 10.791, 0.0, 0.0, 0.0],
        &[],
    );
    let mut rt = runtime(&first, PlanningMode::Replay);
    assert!(rt.flow_into(&target_of(&slow, 1.0)).unwrap());
    let mut routes = [rt];
    let loops = drive_chain(&mut routes, false);
    let last = loops.last().unwrap();
    assert!(
        planar(last.command) > 1.0 || last.speed_mps > 1.0,
        "the route ends moving toward the next start: {last:?}"
    );
    assert!(routes[0].flowed_out().is_some());
}

#[test]
fn a_route_entered_at_rest_drops_the_plan_made_for_a_moving_entry() {
    let (_, second) = lane_routes();
    let mut rt = runtime(&second, PlanningMode::Replay);
    assert!(rt.expect_entry(Pose2d::new(2.2, 3.2, 0.0), Vector2d::new(0.0, 2.0), 0.0));
    let start = rt.runtime_start_pose();
    let command = command_of(&mut rt, start, 0.0);
    // from rest, the first command steps from zero within the leg's limits
    assert!(planar(command) <= LIMITS[1] * TICK_S + 1e-6, "{command:?}");
}

#[test]
fn flow_settings_are_refused_once_the_auto_runs() {
    let (first, second) = lane_routes();
    let mut rt = runtime(&first, PlanningMode::Replay);
    let start = rt.runtime_start_pose();
    command_of(&mut rt, start, 0.0);
    assert!(!rt.flow_into(&target_of(&second, 1.0)).unwrap());
    assert!(!rt.flow_in(Vector2d::new(1.0, 0.0), 0.0));
    assert!(!rt.expect_entry(start, Vector2d::new(1.0, 0.0), 0.0));
}

#[test]
fn a_route_flows_into_the_next_and_reports_its_exit_through_the_c_boundary() {
    use tempo_core::ffi::{
        tempo_auto_expect_entry_v1, tempo_auto_flow_in_v1, tempo_auto_flow_into_v1,
        tempo_auto_flowed_out_v1, tempo_auto_free, tempo_auto_new, tempo_auto_notify_arrived,
        tempo_auto_phase, tempo_auto_planned_exit_v1, tempo_auto_tick, tempo_free_pack,
        tempo_last_error, tempo_load_pack,
    };
    let error = || unsafe {
        std::ffi::CStr::from_ptr(tempo_last_error())
            .to_string_lossy()
            .into_owned()
    };
    let toml = std::fs::read(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../website/public/examples/reefscape-2025.toml"
    ))
    .expect("read the REEFSCAPE 2025 pack");
    let pack = unsafe { tempo_load_pack(toml.as_ptr(), toml.len() as u32) };
    let (mut first, mut second) = lane_routes();
    for route in [&mut first, &mut second] {
        route["config"]["planningMode"] = json!("replay");
    }
    let request = json!({
        "fraction": 1.0,
        "next": second,
        "connector": {"constraints": LIMITS, "freeHeading": false,
            "differential": false, "trackM": 0.0}
    })
    .to_string();
    let (first, second) = (first.to_string(), second.to_string());
    let handle = unsafe { tempo_auto_new(pack, first.as_ptr(), first.len() as u32, 0) };
    let after = unsafe { tempo_auto_new(pack, second.as_ptr(), second.len() as u32, 0) };
    assert!(!handle.is_null() && !after.is_null(), "{}", error());
    let mut exit = [f64::NAN; 8];
    let mut left = [f64::NAN; 5];
    unsafe {
        assert_eq!(
            tempo_auto_flow_into_v1(handle, request.as_ptr(), request.len() as u32),
            1,
            "the join carries speed: {}",
            error()
        );
        assert_eq!(tempo_auto_planned_exit_v1(handle, exit.as_mut_ptr()), 0);
        assert_eq!(tempo_auto_flowed_out_v1(handle, left.as_mut_ptr()), 0);
        // the first route, driven on a robot that follows its commands
        let mut pose = Pose2d::new(2.2, 1.5, 0.0);
        let mut now = 0.0;
        let mut planned = None;
        let mut speeds = [0.0; 3];
        let mut fired = [0u32; 3 * 8];
        while now < 10.0 && tempo_auto_flowed_out_v1(handle, left.as_mut_ptr()) == 0 {
            let fired_count = tempo_auto_tick(
                handle,
                pose.x_m,
                pose.y_m,
                pose.theta_rad,
                now,
                0,
                0,
                0,
                std::ptr::null(),
                0,
                speeds.as_mut_ptr(),
                fired.as_mut_ptr(),
                8,
            );
            assert!(fired_count >= 0, "{}", error());
            if planned.is_none() && tempo_auto_planned_exit_v1(handle, exit.as_mut_ptr()) == 1 {
                planned = Some(exit);
            }
            if tempo_auto_phase(handle) == 2 && (pose.y_m - 3.2).abs() <= 0.05 {
                tempo_auto_notify_arrived(handle, now);
            }
            pose.x_m += speeds[0] * TICK_S;
            pose.y_m += speeds[1] * TICK_S;
            now += TICK_S;
        }
        let planned = planned.expect("the last plan reports where it hands over");
        assert!(
            (planned[0] - 2.2).abs() < 1e-9 && (planned[1] - 3.2).abs() < 1e-9,
            "it hands over at the last target: {planned:?}"
        );
        assert!(planned[4] > 0.1, "moving on: {planned:?}");
        assert!(
            planned[6] == 0.25 && planned[7] == 1.0,
            "the handover distance, and the next route itself next: {planned:?}"
        );
        assert!(
            left[1] > 0.1 && left[3] == 0.25 && left[4] == 1.0,
            "what the route left: {left:?}"
        );
        assert_eq!(tempo_auto_expect_entry_v1(after, planned.as_ptr()), 1);
        assert_eq!(tempo_auto_flow_in_v1(after, f64::NAN, 0.0, 0.0), 0);
        assert_eq!(tempo_auto_flow_in_v1(after, left[0], left[1], left[2]), 1);
        // a route that has run keeps how it ended
        assert_eq!(
            tempo_auto_flow_into_v1(handle, request.as_ptr(), request.len() as u32),
            1
        );
        assert_eq!(tempo_auto_flow_into_v1(handle, std::ptr::null(), 0), -1);
        assert!(error().contains("null"));
        assert_eq!(
            tempo_auto_flow_into_v1(std::ptr::null_mut(), request.as_ptr(), 1),
            -1
        );
        assert_eq!(tempo_auto_flow_into_v1(after, b"{".as_ptr(), 1), -1);
        assert!(error().contains("flow request"), "{}", error());
        assert_eq!(tempo_auto_planned_exit_v1(handle, std::ptr::null_mut()), -1);
        assert_eq!(tempo_auto_flowed_out_v1(handle, std::ptr::null_mut()), -1);
        assert_eq!(tempo_auto_expect_entry_v1(after, std::ptr::null()), -1);
        tempo_auto_free(handle);
        tempo_auto_free(after);
        tempo_free_pack(pack);
    }
}

#[test]
fn a_drive_into_a_route_held_inside_keep_ins_ends_at_rest_on_its_start() {
    // a drive to the start of a route inside two keep-ins: flowing in, the
    // robot reached the start 2 cm short, from where the square footprint
    // left no route inside the circle (cpp_docs
    // DocsSnippets.StayWithinKeepIns, 2026-10-26)
    let mut next = route([6.5, 3.5, 0.0], &[[7.5, 4.5]], LIMITS, &[]);
    next["segments"][0]["keepIn"] = json!([
        {"type": "rect", "minX": 6.0, "minY": 2.0, "maxX": 8.0, "maxY": 6.0},
        {"type": "circle", "centerX": 7.0, "centerY": 4.0, "radiusM": 1.2}
    ]);
    next["config"]["footprint"] = json!([
        [0.445, -0.445],
        [0.445, 0.445],
        [-0.445, 0.445],
        [-0.445, -0.445]
    ]);
    next["config"]["footprintPlainCircle"] = json!(false);
    next["segments"][0]["rotation"] =
        json!({"startHeadingRad": 0.0, "faceTravel": false, "keyframes": [], "freeHeading": true});
    let mut target = target_of(&next, 1.0);
    target.connector["freeHeading"] = json!(true);
    let mut request = target.connector.clone();
    request["route"] = next.clone();
    request["start"] = json!([3.2, 4.03, std::f64::consts::FRAC_PI_2]);
    request["entry"] = json!([6.5, 3.5, 0.0]);
    let connector = tempo_core::authoring::connector(&request).expect("connector builds");
    let mut first = runtime(&connector, PlanningMode::Replay);
    assert!(!first.flow_into(&target).expect("flow request reads"));
    let mut routes = [first, runtime(&next, PlanningMode::Replay)];
    drive_chain(&mut routes, true);
    assert!(
        routes[1].skipped_segments().is_empty(),
        "the route's leg was skipped"
    );

    // the same route after one that ends on its start
    let before = route([6.5, 1.0, 0.0], &[[6.5, 3.5]], LIMITS, &[]);
    assert!(!runtime(&before, PlanningMode::Replay)
        .flow_into(&target_of(&next, 1.0))
        .expect("flow request reads"));
}

/// `segment` driven on a differential base with a 0.6 m track, facing its
/// travel
fn differential(mut route: Value) -> Value {
    for segment in route["segments"].as_array_mut().unwrap() {
        segment["followBase"] = json!("DIFFERENTIAL");
        segment["followTrackM"] = json!(0.6);
        segment["rotation"] = json!({"startHeadingRad": std::f64::consts::FRAC_PI_2,
            "faceTravel": true, "keyframes": []});
    }
    route["startPose"][2] = json!(std::f64::consts::FRAC_PI_2);
    route
}

#[test]
fn a_heading_the_next_route_starts_off_from_ends_the_route_at_rest() {
    let (first, mut second) = lane_routes();
    second["startPose"][2] = json!(1.0);
    second["segments"][0]["rotation"] = json!({"startHeadingRad": 1.0, "faceTravel": false,
        "keyframes": [[1.0, 1.0, null]]});
    let mut rt = runtime(&first, PlanningMode::Replay);
    assert!(
        !rt.flow_into(&target_of(&second, 1.0)).unwrap(),
        "a turn of 1 rad at the start needs the drive that turns the robot"
    );
    let mut routes = [rt];
    let loops = drive_chain(&mut routes, false);
    assert!(routes[0].flowed_out().is_none());
    assert_eq!(
        planar(loops.last().unwrap().command),
        0.0,
        "the route ends at rest"
    );
    let furthest = loops.iter().map(|l| l.pose.y_m).fold(f64::MIN, f64::max);
    assert!(
        furthest <= 3.2 + 0.05,
        "the robot stops at the start, {furthest} m on"
    );

    // the binding's join compares no heading (the next route's first
    // waypoint names none): the route flows
    let mut rt = runtime(&first, PlanningMode::Replay);
    let mut target = target_of(&second, 1.0);
    target.compare_heading = Some(false);
    assert!(rt.flow_into(&target).unwrap());
}

#[test]
fn a_handover_beside_the_next_start_at_speed_flows_with_no_drive_to_it() {
    let (first, _) = lane_routes();
    // 8 cm across the travel, inside the moving handover distance
    let second = route([2.28, 3.2, 0.0], &[[2.8, 5.2]], LIMITS, &[]);
    let mut rt = runtime(&first, PlanningMode::Replay);
    assert!(rt.flow_into(&target_of(&second, 1.0)).unwrap());
    let mut routes = [rt, runtime(&second, PlanningMode::Replay)];
    let (loops, exits) = drive_chain_exits(&mut routes, true, false);
    let exit = exits[0].expect("the first route plans to flow out");
    // the binding's join test agrees: no drive to the start
    let handover = loops.iter().rev().find(|l| l.route == 0).unwrap().pose;
    let flow = tempo_core::route_join::JoinFlow {
        travel: exit.velocity,
        reach_m: 0.25,
    };
    let start = routes[1].runtime_start_pose();
    assert!(!tempo_core::route_join::needs_connector(
        handover,
        start,
        true,
        false,
        (0.05, 0.05235987755982989),
        Some(flow)
    ));
    let (loops, join) = around_join(&loops, 1);
    for l in &loops[join.saturating_sub(5)..join + 5] {
        assert!(planar(l.command) > 0.5, "no stop at the join: {l:?}");
    }
}

#[test]
fn a_route_ending_short_of_a_slower_next_start_enters_it_at_its_top_speed() {
    // the first route's target is 0.2 m short of the next start, inside the
    // moving handover distance; the next route's top speed is 1 m/s
    let first = route([2.2, 1.5, 0.0], &[[2.2, 3.0]], LIMITS, &[]);
    let slow = route(
        [2.2, 3.2, 0.0],
        &[[2.2, 5.2]],
        [1.0, 10.791, 10.791, 0.0, 0.0, 0.0],
        &[],
    );
    let mut rt = runtime(&first, PlanningMode::Replay);
    assert!(rt.flow_into(&target_of(&slow, 1.0)).unwrap());
    let mut routes = [rt, runtime(&slow, PlanningMode::Replay)];
    let (loops, exits) = drive_chain_exits(&mut routes, true, false);
    assert!(
        exits[0].is_some_and(|exit| exit.joins),
        "the next route itself follows"
    );
    let (loops, join) = around_join(&loops, 1);
    assert!(planar(loops[join - 1].command) > 0.5, "the join flows");
    for l in &loops[join..] {
        assert!(
            planar(l.command) <= 1.0 + 1e-6,
            "the next route never runs above its 1 m/s: {l:?}"
        );
    }
}

#[test]
fn a_faster_entry_than_the_first_leg_takes_starts_at_its_top_speed() {
    let slow = route(
        [2.2, 3.2, 0.0],
        &[[2.2, 5.2]],
        [1.0, 10.791, 10.791, 0.0, 0.0, 0.0],
        &[],
    );
    let mut rt = runtime(&slow, PlanningMode::Replay);
    assert!(rt.flow_in(Vector2d::new(0.0, 3.0), 0.0));
    let start = rt.runtime_start_pose();
    let command = command_of(&mut rt, start, 0.0);
    assert!(planar(command) <= 1.0 + 1e-6, "{command:?}");
    assert!(planar(command) > 0.5, "still moving: {command:?}");
}

#[test]
fn a_differential_route_flows_straight_through_a_join() {
    let (first, second) = lane_routes();
    let (first, second) = (differential(first), differential(second));
    let mut rt = runtime(&first, PlanningMode::Replay);
    let mut target = target_of(&second, 1.0);
    target.connector["differential"] = json!(true);
    target.connector["trackM"] = json!(0.6);
    assert!(rt.flow_into(&target).unwrap());
    let mut routes = [rt, runtime(&second, PlanningMode::Replay)];
    let loops = drive_chain(&mut routes, true);
    let (loops, join) = around_join(&loops, 1);
    for l in &loops[join.saturating_sub(5)..join + 5] {
        assert!(planar(l.command) > 0.5, "no stop at the join: {l:?}");
        assert!(
            l.command.vy_mps.abs() < 1e-9,
            "a differential base never steps sideways: {l:?}"
        );
    }
}

#[test]
fn a_differential_route_that_cannot_leave_along_the_arrival_starts_from_rest() {
    let (first, _) = lane_routes();
    let mut straight = route([2.2, 3.2, 0.0], &[[2.7, 4.6]], LIMITS, &[]);
    straight["segments"][0]["curveStyle"] = json!("STRAIGHT");
    let (first, straight) = (differential(first), differential(straight));
    let mut rt = runtime(&first, PlanningMode::Replay);
    let mut target = target_of(&straight, 1.0);
    target.connector["differential"] = json!(true);
    target.connector["trackM"] = json!(0.6);
    // the swerve robot turns onto the straight leg's way at speed; a
    // differential one cannot step its velocity sideways, so the join stops
    rt.flow_into(&target).unwrap();
    let mut routes = [rt, runtime(&straight, PlanningMode::Replay)];
    let (_, exits) = drive_chain_exits(&mut routes, true, false);
    assert!(
        exits[0].is_none() && routes[0].flowed_out().is_none(),
        "the first route ends at rest"
    );
}

#[test]
fn a_mecanum_route_flows_through_a_join() {
    let (mut first, mut second) = lane_routes();
    for route in [&mut first, &mut second] {
        route["config"]["mecanum"] = json!({"strafeEfficiency": 0.8});
    }
    let mut rt = runtime(&first, PlanningMode::Replay);
    assert!(rt.flow_into(&target_of(&second, 1.0)).unwrap());
    let mut routes = [rt, runtime(&second, PlanningMode::Replay)];
    let loops = drive_chain(&mut routes, true);
    let (loops, join) = around_join(&loops, 1);
    for l in &loops[join.saturating_sub(5)..join + 5] {
        assert!(planar(l.command) > 0.5, "no stop at the join: {l:?}");
    }
    // the command never steps more than the join allows
    let step = 2.0 * TICK_S * LIMITS[1];
    for pair in loops[join.saturating_sub(5)..join + 5].windows(2) {
        let (a, b) = (pair[0].command, pair[1].command);
        let jump = (b.vx_mps - a.vx_mps).hypot(b.vy_mps - a.vy_mps);
        assert!(jump <= step + 1e-6, "a {jump} m/s step: {pair:?}");
    }
}

#[test]
fn a_measured_entry_faster_than_the_first_leg_takes_steps_from_its_limit() {
    let slow = route(
        [2.2, 3.2, 0.0],
        &[[2.2, 5.2]],
        [1.0, 10.791, 10.791, 0.0, 0.0, 0.0],
        &[],
    );
    let mut rt = runtime(&slow, PlanningMode::Replay);
    assert!(rt.flow_in(Vector2d::new(0.0, 3.0), 0.0));
    // the robot reports itself still at 3 m/s along +y (robot-relative at
    // heading 0)
    rt.set_measured_motion(ChassisSpeeds {
        vx_mps: 0.0,
        vy_mps: 3.0,
        omega_rad_ps: 0.0,
    });
    let start = rt.runtime_start_pose();
    let command = command_of(&mut rt, start, 0.0);
    assert!(planar(command) <= 1.0 + 1e-6, "{command:?}");
}

#[test]
fn a_collinear_differential_join_into_a_straight_leg_flows() {
    let (first, _) = lane_routes();
    let mut straight = route([2.2, 3.2, 0.0], &[[2.2, 5.2]], LIMITS, &[]);
    straight["segments"][0]["curveStyle"] = json!("STRAIGHT");
    let (first, straight) = (differential(first), differential(straight));
    let mut rt = runtime(&first, PlanningMode::Replay);
    let mut target = target_of(&straight, 1.0);
    target.connector["differential"] = json!(true);
    target.connector["trackM"] = json!(0.6);
    assert!(rt.flow_into(&target).unwrap());
    let mut routes = [rt, runtime(&straight, PlanningMode::Replay)];
    let loops = drive_chain(&mut routes, true);
    let (loops, join) = around_join(&loops, 1);
    for l in &loops[join.saturating_sub(5)..join + 5] {
        assert!(planar(l.command) > 0.5, "no stop at the join: {l:?}");
    }
}

#[test]
fn a_hand_back_after_a_flowing_entry_steps_from_the_measured_motion() {
    // flowed in at 1 m/s; the first leg's arriveWith command hands the robot
    // back at 3 m/s on the second leg, which steps from that motion
    let mut route = route([2.2, 1.5, 0.0], &[[2.2, 3.0], [2.2, 5.5]], LIMITS, &[]);
    route["segments"][0]["arriveWith"] = json!({"atFraction": 0.5});
    let mut rt = runtime(&route, PlanningMode::Replay);
    assert!(rt.flow_in(Vector2d::new(0.0, 1.0), 0.0));
    let mut pose = rt.runtime_start_pose();
    let mut t = 0.0;
    let mut handed_back = None;
    for _ in 0..400 {
        if rt.phase() == AutoPhase::HandedOff {
            // the command drives the robot on at 3 m/s, then hands it back
            for _ in 0..10 {
                pose.y_m += 3.0 * TICK_S;
                t += TICK_S;
                command_of(&mut rt, pose, t);
            }
            rt.notify_handoff_done(t);
            rt.set_measured_motion(ChassisSpeeds {
                vx_mps: 0.0,
                vy_mps: 3.0,
                omega_rad_ps: 0.0,
            });
            t += TICK_S;
            pose.y_m += 3.0 * TICK_S;
            handed_back = Some(command_of(&mut rt, pose, t));
            break;
        }
        let command = command_of(&mut rt, pose, t);
        signal(&mut rt, pose, t);
        pose.x_m += command.vx_mps * TICK_S;
        pose.y_m += command.vy_mps * TICK_S;
        t += TICK_S;
    }
    let command = handed_back.expect("the arriveWith command took the robot over");
    assert!(
        planar(command) >= 3.0 - LIMITS[1] * TICK_S - 1e-6,
        "the hand-back steps from the measured 3 m/s: {command:?}"
    );
}

/// Each `exitStops` case of `tests/fixtures/sequencing/routeJoins.json`: a
/// route that ends on the next route's start flows into it unless the next
/// route's first leg stops to turn for a crossing's heading, which plans that
/// leg from rest. The bindings read the same cases.
#[test]
fn a_next_route_whose_first_leg_stops_for_a_crossing_heading_ends_the_route_before_at_rest() {
    let fixture: Value = serde_json::from_str(
        &std::fs::read_to_string(concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/../../tests/fixtures/sequencing/routeJoins.json"
        ))
        .expect("read routeJoins.json"),
    )
    .expect("routeJoins.json parses");
    let stops = &fixture["exitStops"];
    let terrain = &stops["terrain"];
    let pack = Arc::new(
        parse_game_pack(&format!(
            "[meta]\nname = \"exit stops\"\nyear = 2026\nversion = 1\n[field]\nlengthM = 20.0\n\
             widthM = 20.0\norigin = \"alwaysBlue\"\nsymmetry = \"none\"\n[[terrain]]\nid = {}\n\
             shape = \"rectangle\"\nminM = {}\nmaxM = {}\n",
            terrain["id"], terrain["minM"], terrain["maxM"]
        ))
        .expect("pack parses"),
    );
    let point = |value: &Value| [value[0].as_f64().unwrap(), value[1].as_f64().unwrap()];
    let pose = |value: &Value| {
        [
            value[0].as_f64().unwrap(),
            value[1].as_f64().unwrap(),
            value[2].as_f64().unwrap(),
        ]
    };
    let first = route(
        pose(&stops["first"]["start"]),
        &[point(&stops["first"]["target"])],
        LIMITS,
        &[],
    );
    let cases = stops["cases"].as_array().expect("cases");
    assert!(cases.len() >= 4);
    for case in cases {
        let mut next = route(
            pose(&stops["next"]["start"]),
            &[point(&stops["next"]["target"])],
            LIMITS,
            &[],
        );
        let leg = &mut next["segments"][0];
        leg["rotation"] = match case["legHeading"].as_f64() {
            Some(heading) => json!({"startHeadingRad": 0.0, "faceTravel": false,
                "keyframes": [[1.0, heading, null]]}),
            None => json!({"startHeadingRad": 0.0, "faceTravel": false, "keyframes": [],
                "freeHeading": true}),
        };
        let crossing = &case["crossing"];
        if !crossing.is_null() {
            let mut authored = json!({"id": terrain["id"], "allowanceM": 0.0});
            if !crossing["target"].is_null() {
                authored["target"] =
                    json!({"xM": crossing["target"][0], "yM": crossing["target"][1]});
                if !crossing["heading"].is_null() {
                    authored["target"]["headingRad"] = crossing["heading"].clone();
                }
            }
            leg["crossings"] = json!([authored]);
        }
        let (mut config, start, segments) =
            route_from_json(&first.to_string()).expect("route parses");
        config.planning_mode = PlanningMode::Replay;
        let mut before =
            AutoRuntime::new(Arc::clone(&pack), config, start, segments, Alliance::Blue);
        let flows = before
            .flow_into(&target_of(&next, 1.0))
            .expect("flow request reads");
        assert_eq!(
            flows,
            case["flows"].as_bool().expect("flows"),
            "{}",
            case["name"]
        );
    }
}

/// `route` split into the authored route and the configuration it was
/// serialized under, as the core holds a binding's route
fn held(
    route: &Value,
    drivetrain: &str,
) -> (
    tempo_core::auto_runtime::RouteTemplate,
    tempo_core::drive_model::ResolvedConfig,
) {
    let mut authored = route.clone();
    authored.as_object_mut().unwrap().remove("config");
    authored["schema"] = json!(tempo_core::auto_runtime::AUTHORED_ROUTE_SCHEMA);
    authored["preplanAhead"] = route["config"]["preplanAhead"].clone();
    let block = &route["config"];
    let angular = [
        block["maxAngularVelocityRadS"].clone(),
        block
            .get("outputAngularAccelerationRadS2")
            .cloned()
            .unwrap_or(json!("inf")),
    ];
    let mut limits = LIMITS.to_vec();
    limits.extend([0.0, 0.0]);
    let config = json!({
        "schema": tempo_core::drive_model::ROUTE_CONFIG_SCHEMA,
        "route": route_settings_of(route),
        "constraints": limits,
        "angular": angular,
        "drivetrain": drivetrain,
        "trackWidthM": 0.6,
    });
    (
        tempo_core::auto_runtime::RouteTemplate::from_json(&authored.to_string())
            .expect("authored route reads"),
        tempo_core::drive_model::ResolvedConfig::from_json(&config.to_string())
            .expect("configuration reads"),
    )
}

/// the route block of a serialized route's `config`, as a route-config blob
/// carries it
fn route_settings_of(route: &Value) -> Value {
    let mut block = route["config"].clone();
    for key in [
        "preplanAhead",
        "planningMode",
        "planWaitS",
        "maxAngularVelocityRadS",
        "outputAngularAccelerationRadS2",
    ] {
        block.as_object_mut().unwrap().remove(key);
    }
    block
}

#[test]
fn a_flow_by_route_handle_ends_as_the_flow_request_for_the_same_pair() {
    use tempo_core::auto_runtime::{route_json, FlowRoute};
    let (first, second) = lane_routes();
    let slow_away = route(
        [2.2, 3.8, 0.0],
        &[[2.2, 5.2]],
        [0.5, 10.791, 10.791, 0.0, 0.0, 0.0],
        &[],
    );
    let back = route([2.2, 3.2, 0.0], &[[1.0, 3.2]], LIMITS, &[]);
    let mut turned = second.clone();
    turned["startPose"][2] = json!(1.0);
    turned["segments"][0]["rotation"] =
        json!({"startHeadingRad": 1.0, "faceTravel": false, "keyframes": [[1.0, 1.0, null]]});
    let mut biased = slow_away.clone();
    biased["startBias"] = json!([0.0, 0.4]);
    let mut red = slow_away.clone();
    red["originAlliance"] = json!("RED");
    let cases = [
        ("joins", first.clone(), second.clone(), "swerve", false),
        ("away", first.clone(), slow_away.clone(), "swerve", false),
        ("back", first.clone(), back, "swerve", false),
        ("turned", first.clone(), turned, "swerve", false),
        ("biased", first.clone(), biased, "swerve", false),
        ("red", first.clone(), red, "swerve", false),
        (
            "differential",
            differential(first.clone()),
            differential(slow_away.clone()),
            "differential",
            true,
        ),
        (
            "differential named heading",
            differential(first),
            differential(slow_away),
            "differential",
            false,
        ),
    ];
    let mut moving = 0;
    for (name, before, next, drivetrain, free) in cases {
        let (template, config) = held(&next, drivetrain);
        let limits = config.speed(0).unwrap();
        let request = FlowTarget {
            fraction: 0.8,
            next: serde_json::from_str(&route_json(&template, &config).unwrap()).unwrap(),
            connector: json!({"constraints": limits.to_vec(), "freeHeading": free,
                "differential": config.is_differential(), "trackM": config.track_width_m()}),
            compare_heading: Some(!free),
            tolerances: Some((0.05, 0.05)),
        };
        let by_route = FlowRoute {
            fraction: 0.8,
            route: &template,
            config: &config,
            free_heading: free,
            compare_heading: Some(!free),
            tolerances: Some((0.05, 0.05)),
        };
        let mut a = runtime(&before, PlanningMode::Replay);
        let mut b = runtime(&before, PlanningMode::Replay);
        let flows = a.flow_into(&request).expect("request reads");
        moving += usize::from(flows);
        assert_eq!(
            b.flow_into_route(&by_route).expect("pair resolves"),
            flows,
            "{name}"
        );
        let mut routes = [a];
        let (_, exits_a) = drive_chain_exits(&mut routes, false, false);
        let mut routes = [b];
        let (_, exits_b) = drive_chain_exits(&mut routes, false, false);
        assert_eq!(exits_a, exits_b, "{name}");
    }
    assert!(
        moving >= 3,
        "the cases flow on at joins and drives: {moving}"
    );
}

#[test]
fn a_flow_by_route_handle_refuses_what_its_request_would() {
    use tempo_core::auto_runtime::FlowRoute;
    let (first, second) = lane_routes();
    let (template, config) = held(&second, "swerve");
    let mut rt = runtime(&first, PlanningMode::Replay);
    // a differential leg with no track width under a configuration with none
    let mut untracked = differential(second);
    untracked["segments"][0]
        .as_object_mut()
        .unwrap()
        .remove("followTrackM");
    let (untracked, _) = held(&untracked, "swerve");
    let no_track = tempo_core::drive_model::ResolvedConfig::from_json(
        &json!({
            "schema": tempo_core::drive_model::ROUTE_CONFIG_SCHEMA,
            "route": route_settings_of(&first),
            "constraints": [4.5, 10.0, 10.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            "angular": [0.0, 0.0],
            "drivetrain": "swerve",
        })
        .to_string(),
    )
    .unwrap();
    let problem = rt
        .flow_into_route(&FlowRoute {
            fraction: 1.0,
            route: &untracked,
            config: &no_track,
            free_heading: false,
            compare_heading: Some(true),
            tolerances: None,
        })
        .expect_err("the next route does not resolve");
    assert_eq!(problem.code, Some("missing_track_width"));
    // a pair that resolves flows
    assert!(rt
        .flow_into_route(&FlowRoute {
            fraction: 1.0,
            route: &template,
            config: &config,
            free_heading: false,
            compare_heading: Some(true),
            tolerances: None,
        })
        .expect("pair resolves"));
}
