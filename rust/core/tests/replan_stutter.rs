//! A noisy two-leg drive around the shipped field's trench bars.

use std::sync::Arc;
use std::time::{Duration, Instant};

use serde_json::json;
use tempo_core::auto_runtime::{route_from_json, AutoPhase, AutoRuntime, AutoTick, AutoTickInputs};
use tempo_core::field::{parse_game_pack, Alliance, GamePack, Point2d, Pose2d};
use tempo_core::geometry::{outline_box_clearance, outline_shape_clearance};
use tempo_core::pathfinding::plan_cache_for_pack;
use tempo_core::portable_math::PortableMath;
use tempo_core::sim_physics::{SimPhysics, SimPhysicsConfig};

const HALF_M: f64 = 0.41275;
/// the simulated drivetrain's motor lag, which the route leads its
/// feedforward by: Tempo's commands stay within each leg's limits, so
/// feedback cannot make up a lag the route leaves out
const MOTOR_LAG_S: f64 = 0.04;
/// the share of each leg's acceleration limits the plan leaves to feedback,
/// which holds the robot on its path against the simulated odometry's drift
const PLANNING_MARGIN: f64 = 0.15;

fn route(rotation_tolerance: f64, plan_wait_s: f64) -> String {
    let leg = |x, y, start, end, junction| {
        let mut leg = json!({
            "target": [x, y], "constraints": [4.5, 3.0, 8.1, 0.0, 0.0, 0.0],
            "rotation": {"startHeadingRad": start, "faceTravel": false,
                "keyframes": [[1.0, end, null]]},
            "runBefore": [], "runDuring": [], "runAfter": [], "triggers": [],
            "hasUntil": false, "followBase": "TRAJECTORY", "followScalar": 0.0,
            "curveStyle": "SMOOTH"
        });
        if junction {
            leg["junction"] = json!({"type": "smooth", "fraction": 1.0});
        }
        leg
    };
    json!({
        "originAlliance": "BLUE", "startPose": [2.638, 6.286, 0.0],
        "config": {
            "planWaitS": plan_wait_s,
            "planningMode": "robot", "robotRadiusM": HALF_M * std::f64::consts::SQRT_2,
            "gains": [8.0, 0.0, 0.0, 6.0, 0.0, 0.0],
            "replan": {"enabled": true, "trackingErrorThresholdM": 0.25,
                "minIntervalS": 0.1, "blendDurationS": 0.25, "asyncReplan": false},
            "translationTolM": 0.05, "rotationTolRad": rotation_tolerance,
            "preplanAhead": 2, "maxAngularVelocityRadS": 12.759319192572057,
            "maxAngularAccelerationRadS2": 58.6597507573203, "followerLatencyS": MOTOR_LAG_S, "planningMargin": PLANNING_MARGIN,
            "footprint": [[-HALF_M, -HALF_M], [HALF_M, -HALF_M],
                [HALF_M, HALF_M], [-HALF_M, HALF_M]], "footprintPlainCircle": false
        },
        "avoidZoneMask": "0",
        "segments": [leg(6.673, 4.414, 0.0, -0.208, false),
            leg(2.638, 1.554, -0.208, -2.111, true)]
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

fn clearance(pack: &GamePack, pose: Pose2d) -> f64 {
    let (s, c) = pose.theta_rad.sin_cos_p();
    let outline = [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)].map(|(x, y)| {
        Point2d::new(
            pose.x_m + HALF_M * (x * c - y * s),
            pose.y_m + HALF_M * (x * s + y * c),
        )
    });
    let (lo, hi) = pack.coordinate_bounds();
    pack.obstacles_for(Alliance::Blue)
        .chain(pack.terrain.iter().map(|t| &t.obstacle))
        .map(|o| outline_shape_clearance(&outline, &o.shape))
        .fold(outline_box_clearance(&outline, lo, hi), f64::min)
}

#[derive(Debug)]
struct Run {
    time_s: f64,
    late_plans: usize,
    held_ticks: usize,
    peak_omega: f64,
    corner_min: [f64; 2],
    reference_clearance: f64,
    actual_clearance: f64,
    /// the farthest the robot reads itself off its reference while it drives
    tracking_error_m: f64,
}

fn drive(noise: f64, rotation_tolerance: f64) -> Run {
    drive_with_wait(noise, rotation_tolerance, 0.0015)
}

fn drive_with_wait(noise: f64, rotation_tolerance: f64, plan_wait_s: f64) -> Run {
    drive_with_margin(noise, rotation_tolerance, plan_wait_s, 0.0, true)
}

fn drive_with_margin(
    noise: f64,
    rotation_tolerance: f64,
    plan_wait_s: f64,
    obstacle_margin_m: f64,
    fastest_curves: bool,
) -> Run {
    drive_with_seed(
        noise,
        rotation_tolerance,
        plan_wait_s,
        obstacle_margin_m,
        fastest_curves,
        42,
    )
}

fn drive_with_seed(
    noise: f64,
    rotation_tolerance: f64,
    plan_wait_s: f64,
    obstacle_margin_m: f64,
    fastest_curves: bool,
    seed: u64,
) -> Run {
    let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    let pack = Arc::new(
        parse_game_pack(
            &std::fs::read_to_string(root.join("assets/fields/rebuilt-2026.toml")).unwrap(),
        )
        .unwrap(),
    );
    let cache = plan_cache_for_pack(&pack);
    let (mut config, start, segments) =
        route_from_json(&route(rotation_tolerance, plan_wait_s)).unwrap();
    config.obstacle_margin_m = obstacle_margin_m;
    config.fastest_curves = fastest_curves;
    let mut runtime = AutoRuntime::new(pack.clone(), config, start, segments, Alliance::Blue);
    runtime.warm();
    workers_finish();
    runtime.warm();
    workers_finish();
    // the second leg's warmed plan starts where the first leg's ends, so the
    // warm-up asks for it once that plan has landed
    let _ = runtime.warm_progress();
    workers_finish();
    assert_eq!(runtime.warm_progress(), (2, 2));
    cache.time_plans(true);
    let mut sim = SimPhysics::new(
        start,
        SimPhysicsConfig {
            tick_s: 0.02,
            motor_lag_tau_s: MOTOR_LAG_S,
            accel_limit_mps2: 0.0,
            odom_sigma_xy_m: noise,
            odom_sigma_theta_rad: noise,
            loop_jitter_sigma_s: 0.0,
            seed,
        },
    );
    let mut run = Run {
        time_s: 0.0,
        late_plans: 0,
        held_ticks: 0,
        peak_omega: 0.0,
        corner_min: [f64::INFINITY; 2],
        reference_clearance: f64::INFINITY,
        actual_clearance: f64::INFINITY,
        tracking_error_m: 0.0,
    };
    let mut reported = start;
    while run.time_s < 12.0 && !runtime.is_complete() {
        let command = loop {
            match runtime.tick(reported, run.time_s, AutoTickInputs::default()) {
                AutoTick::Command(command) => break command,
                AutoTick::NeedsFreshInputs => continue,
            }
        };
        match runtime.phase() {
            AutoPhase::PreBlocking | AutoPhase::PostBlocking => {
                runtime.notify_blocking_done(run.time_s);
            }
            AutoPhase::Driving
                if runtime.current_segment_target().is_some_and(|target| {
                    (reported.x_m - target.x_m).hypot_p(reported.y_m - target.y_m)
                        <= runtime.current_translation_tolerance_m()
                }) =>
            {
                runtime.notify_segment_arrived_by_tolerance(run.time_s);
            }
            _ => {}
        }
        run.held_ticks += usize::from(runtime.holding_for_plan());
        runtime.drain_fired();
        workers_finish();
        if let Some(state) = runtime.current_target_state(run.time_s) {
            let p = state.position;
            run.reference_clearance = run.reference_clearance.min(clearance(
                &pack,
                Pose2d::new(p.x_m, p.y_m, state.target_heading_rad),
            ));
            if p.y_m < 1.0 {
                for (i, range) in [(5.2..6.5), (3.25..4.0)].iter().enumerate() {
                    if range.contains(&p.x_m) {
                        run.corner_min[i] = run.corner_min[i].min(state.velocity.magnitude());
                    }
                }
            }
        }
        run.peak_omega = run.peak_omega.max(command.omega_rad_ps.abs());
        let step = sim.step(command);
        run.actual_clearance = run.actual_clearance.min(clearance(&pack, step.true_pose));
        if let Some(state) = runtime
            .current_target_state(run.time_s)
            .filter(|_| !runtime.holding_for_plan())
        {
            let off =
                (state.position.x_m - reported.x_m).hypot_p(state.position.y_m - reported.y_m);
            run.tracking_error_m = run.tracking_error_m.max(off);
        }
        reported = step.reported_pose;
        run.time_s = step.t_s;
    }
    run.late_plans = cache.take_plan_records().len();
    cache.time_plans(false);
    assert!(runtime.is_complete(), "{run:?}");
    assert!(runtime.skipped_segments().is_empty(), "{run:?}");
    assert!(runtime.missed_segments().is_empty(), "{run:?}");
    assert_eq!(runtime.replan_stats().0, 0, "{run:?}");
    println!("noise {noise}, rotation tolerance {rotation_tolerance}, wait {plan_wait_s}, margin {obstacle_margin_m}: {run:?}");
    run
}

#[test]
fn noisy_handoff_keeps_the_preplan_and_corner_speed() {
    for noise in [0.0, 0.005] {
        let run = drive(noise, 0.0523);
        // the warm-up planned the second leg from the first leg's plan, and
        // the look-ahead takes that plan
        assert_eq!(run.late_plans, 0, "{run:?}");
        assert!(run.time_s < 6.3, "{run:?}");
        assert!(run.peak_omega < 1.5, "{run:?}");
        assert!(run.corner_min.iter().all(|&v| v > 1.95), "{run:?}");
        assert!(run.reference_clearance >= -1e-6, "{run:?}");
        assert!(run.actual_clearance >= -1e-6, "{run:?}");
    }
}

#[test]
fn a_live_pose_replacement_keeps_the_trench_corners_fast() {
    for wait in [0.0015, 0.0] {
        // A zero wait forces the worker result onto a later tick. Draining
        // workers between ticks makes that interleaving independent of load.
        // With the 1.5 ms wait the second leg's plan from the live pose lands
        // on the tick that asks for it when the host makes it in time, as an
        // optimized build does. Measured at 3.40 and 2.08 m/s through the two
        // corners and 5.44 s, whichever tick the plan lands on. The noise
        // turns the robot 1.6 mrad off by the first leg's end, past the
        // tolerance, so the plan warmed from that leg's planned heading is
        // not taken.
        let run = drive_with_wait(0.005, 0.001, wait);
        assert!((1..=3).contains(&run.late_plans), "{run:?}");
        assert!(run.held_ticks <= 2, "{run:?}");
        assert!(run.time_s < 5.6, "{run:?}");
        assert!(
            run.corner_min[0] > 3.1 && run.corner_min[1] > 1.95,
            "{run:?}"
        );
        assert!(run.reference_clearance >= -1e-6, "{run:?}");
        assert!(run.actual_clearance >= -1e-6, "{run:?}");
    }
}

#[test]
fn the_default_gap_keeps_the_noisy_trench_route_fast_without_contact_or_holds() {
    for noise in [0.0, 0.005] {
        // the curves the graph's corners give, without the gap and with it:
        // the gap costs them no more than its allowance, and the fastest
        // curves drive the gap's route sooner than either
        let physical = drive_with_margin(noise, 0.0523, 0.0015, 0.0, false);
        let cornered = drive_with_margin(noise, 0.0523, 0.0015, 0.10, false);
        assert!(
            cornered.time_s <= physical.time_s + (physical.time_s * 0.05).max(0.3),
            "{physical:?} -> {cornered:?}"
        );
        let run = drive_with_margin(noise, 0.0523, 0.0015, 0.10, true);
        assert!(
            run.time_s < physical.time_s.min(cornered.time_s),
            "{physical:?}, {cornered:?} -> {run:?}"
        );
        assert!(run.late_plans <= 3 && run.held_ticks <= 2, "{run:?}");
        assert!(run.corner_min.iter().all(|&v| v > 1.95), "{run:?}");
        assert!(run.reference_clearance > 0.03, "{run:?}");
        if noise == 0.0 {
            // the robot runs wide of the turns, so the room it has for drift
            // is what it keeps itself, not its reference. Measured at 7.5 cm,
            // and 7.1 cm on the corners' curves
            assert!(run.actual_clearance > 0.065, "{run:?}");
        }
    }
    // the odometry's drift decides whether one drive touches a bar: of 4000
    // drives at 5 mm and 5 mrad a tick 1322 did, and at 2 mm and 2 mrad 58,
    // against 1136 and 57 for the planner before the search. So
    // contact is counted over many drives, at the drift most of them clear
    let clearances: Vec<f64> = (1000..1100)
        .map(|seed| drive_with_seed(0.002, 0.0523, 0.0015, 0.10, true, seed).actual_clearance)
        .collect();
    let touches = clearances.iter().filter(|&&c| c < -1e-6).count();
    let deepest = clearances.iter().copied().fold(f64::INFINITY, f64::min);
    assert!(touches <= 3, "{touches} drives touch a bar");
    assert!(deepest > -0.03, "a drive touches a bar by {deepest} m");
}

/// A robot that held a loop for its plan keeps to its line through the
/// trench: the follower corrects its position in full from the first command
/// after the hold, where the turns leave the command no acceleration to spare.
#[test]
fn a_leg_that_held_for_its_plan_keeps_to_its_line() {
    for seed in [17, 120, 180] {
        // a worker quick enough to land the plan on the tick that asked for
        // it holds nothing, so a seed is driven until a drive held
        let held = (0..50).any(|_| {
            let run = drive_with_seed(0.002, 0.001, 0.0, 0.10, false, seed);
            assert!(run.tracking_error_m < 0.08, "seed {seed}: {run:?}");
            assert!(run.actual_clearance >= -1e-6, "seed {seed}: {run:?}");
            run.held_ticks >= 1
        });
        assert!(held, "seed {seed}: no drive held for its plan");
    }
}

fn corridor_drive(preplan_ahead: usize, offset: f64, trial: bool) -> (f64, f64, usize) {
    let pack = Arc::new(
        parse_game_pack(
            r#"
[meta]
name = "Heading reuse corridor"
year = 2026
version = 1
[field]
lengthM = 8.0
widthM = 4.0
origin = "alwaysBlue"
symmetry = "none"
[[obstacles]]
id = "lower"
shape = "rectangle"
minM = [3.0, 0.0]
maxM = [7.0, 1.582]
[[obstacles]]
id = "upper"
shape = "rectangle"
minM = [3.0, 2.418]
maxM = [7.0, 4.0]
"#,
        )
        .unwrap(),
    );
    let mut json: serde_json::Value = serde_json::from_str(&route(0.0523, 0.0015)).unwrap();
    json["startPose"] = json!([1.0, 2.0, 0.0]);
    json["config"]["preplanAhead"] = json!(preplan_ahead);
    json["config"]["maxAngularVelocityRadS"] = json!(12.0);
    json["config"]["maxAngularAccelerationRadS2"] = json!(60.0);
    for (i, x) in [2.565, 6.0].into_iter().enumerate() {
        json["segments"][i]["target"] = json!([x, 2.0]);
        json["segments"][i]["rotation"] = json!({"startHeadingRad": 0.0,
            "faceTravel": false, "keyframes": [[0.0, 0.0, null]]});
        json["segments"][i]["junction"] = json!({"type": "stop"});
    }
    if trial {
        json["segments"][1]["runBefore"] = json!(["arrival"]);
    } else {
        json["segments"][0]["runAfter"] = json!(["arrival"]);
    }
    let (config, start, segments) = route_from_json(&json.to_string()).unwrap();
    let cache = plan_cache_for_pack(&pack);
    let mut runtime = AutoRuntime::new(pack.clone(), config, start, segments, Alliance::Blue);
    runtime.warm();
    workers_finish();
    runtime.warm();
    workers_finish();
    cache.time_plans(true);
    let physics = SimPhysicsConfig {
        tick_s: 0.02,
        motor_lag_tau_s: 0.0,
        accel_limit_mps2: 0.0,
        odom_sigma_xy_m: 0.0,
        odom_sigma_theta_rad: 0.0,
        loop_jitter_sigma_s: 0.0,
        seed: 42,
    };
    let mut sim = SimPhysics::new(start, physics);
    let mut pose = start;
    let mut time = 0.0;
    let mut injected = false;
    let mut minimum = f64::INFINITY;
    while time < 10.0 && !runtime.is_complete() {
        let injection_phase = if trial {
            AutoPhase::PreBlocking
        } else {
            AutoPhase::PostBlocking
        };
        if runtime.phase() == injection_phase
            && runtime.current_segment_index() == usize::from(trial)
            && !injected
        {
            // Both runs inject the same pose at the stopped waypoint.
            pose = Pose2d::new(2.565, 2.0, offset);
            sim = SimPhysics::new(pose, physics);
            injected = true;
        }
        let command = loop {
            match runtime.tick(pose, time, AutoTickInputs::default()) {
                AutoTick::Command(command) => break command,
                AutoTick::NeedsFreshInputs => continue,
            }
        };
        match runtime.phase() {
            phase
                if phase == injection_phase
                    && runtime.current_segment_index() == usize::from(trial)
                    && !injected => {}
            AutoPhase::PreBlocking | AutoPhase::PostBlocking => runtime.notify_blocking_done(time),
            AutoPhase::Driving
                if runtime.current_segment_target().is_some_and(|target| {
                    (pose.x_m - target.x_m).hypot_p(pose.y_m - target.y_m)
                        <= runtime.current_translation_tolerance_m()
                }) =>
            {
                runtime.notify_segment_arrived_by_tolerance(time);
            }
            _ => {}
        }
        runtime.drain_fired();
        workers_finish();
        pose = sim.step(command).true_pose;
        minimum = minimum.min(clearance(&pack, pose));
        time += 0.02;
    }
    let plans = cache.take_plan_records().len();
    cache.time_plans(false);
    assert!(injected && runtime.is_complete());
    assert!(runtime.skipped_segments().is_empty());
    assert!(runtime.missed_segments().is_empty());
    println!("corridor preplan={preplan_ahead} offset={offset} trial={trial}: time={time:.2} clearance={minimum:.9} plans={plans}");
    (time, minimum, plans)
}

#[test]
fn heading_offset_reuse_keeps_the_footprint_out_of_corridor_walls() {
    for offset in [0.05, -0.05] {
        let cold = corridor_drive(0, offset, false);
        assert!(cold.1 >= -1e-9, "live-pose plan: {cold:?}");
        let warm = corridor_drive(2, offset, false);
        assert!(warm.1 >= -1e-9, "look-ahead plan: {warm:?}");
    }
}

#[test]
fn a_trial_plan_checks_heading_clearance_after_blocking_hooks() {
    for offset in [0.05, -0.05] {
        let run = corridor_drive(0, offset, true);
        assert!(run.1 >= -1e-9, "trial plan: {run:?}");
        assert!(run.2 >= 2, "the unsafe trial plan is replaced: {run:?}");
    }
}
