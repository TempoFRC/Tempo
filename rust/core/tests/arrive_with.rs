//! `arriveWith`: a host command performs a leg's arrival.
//!
//! The leg drives until its authored fraction of progress, or until it would
//! end by arriving, then enters `HandedOff`: the core commands zero, fires the
//! leg's `ArriveWith` reference once, keeps its triggers and give-up time
//! running, and waits for the host's `notify_handoff_done`, which counts as
//! the leg arriving. The leg after it starts from the live pose, on its
//! look-ahead plan when the robot stands within the reuse distance of the
//! waypoint and planned afresh otherwise.

use std::sync::Arc;

use tempo_core::portable_math::PortableMath;

use tempo_core::auto_runtime::{
    route_from_json, ArriveWith, AutoCrossing, AutoFired, AutoFiredKind, AutoJunction, AutoPhase,
    AutoRuntime, AutoRuntimeConfig, AutoSegment, AutoTick, AutoTickInputs, AutoTrigger,
    PlanningMode, TriggerCondition, TriggerMode,
};
use tempo_core::field::{parse_game_pack, Alliance, GamePack, Point2d, Pose2d};
use tempo_core::follower::{ChassisSpeeds, FollowerGains, FollowerKind};
use tempo_core::replanner::ReplanSettings;
use tempo_core::rotation::HeadingSpec;
use tempo_core::spline::SegmentMode;
use tempo_core::trajectory::TrajectoryConstraints;

const TICK_S: f64 = 0.02;
const START: Pose2d = Pose2d {
    x_m: 2.60,
    y_m: 5.50,
    theta_rad: 0.0,
};
const WAYPOINT: Point2d = Point2d {
    x_m: 6.60,
    y_m: 5.50,
};
const NEXT: Point2d = Point2d {
    x_m: 6.60,
    y_m: 3.50,
};

fn pack() -> Arc<GamePack> {
    let toml = std::fs::read_to_string(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../tests/fixtures/planning/fields/rebuilt2026Derived.toml"
    ))
    .expect("read rebuilt2026Derived.toml");
    Arc::new(parse_game_pack(&toml).expect("pack parses"))
}

fn leg(target: Point2d, arrive_with: Option<ArriveWith>) -> AutoSegment {
    AutoSegment {
        target,
        constraints: TrajectoryConstraints {
            max_velocity_mps: 3.0,
            max_acceleration_mps2: 3.0,
            max_centripetal_mps2: 6.0,
            start_velocity_mps: 0.0,
            end_velocity_mps: 0.0,
            max_steer_rate_radps: 0.0,
            mecanum: None,
            drive: None,
        },
        rotation: HeadingSpec::hold(0.0),
        timeout_s: None,
        fail_case_timeout_s: None,
        fail_case_label: None,
        translation_tolerance_m: None,
        rotation_tolerance_rad: None,
        run_before: Vec::new(),
        run_during: Vec::new(),
        run_after: Vec::new(),
        triggers: Vec::new(),
        junction_from_previous: None,
        follower_kind: FollowerKind::Trajectory,
        follow_track_m: 0.6,
        curve_mode: SegmentMode::Smooth,
        has_until: false,
        keep_in: Vec::new(),
        extension: Default::default(),
        crossings: Vec::new(),
        gains_override: None,
        replan_override: None,
        aims: Vec::new(),
        hook_paced: false,
        arrive_with,
        bias: None,
        rotation_markers: Vec::new(),
    }
}

fn config(planning_mode: PlanningMode) -> AutoRuntimeConfig {
    AutoRuntimeConfig {
        origin_alliance: Alliance::Blue,
        robot_radius_m: 0.46,
        obstacle_margin_m: 0.0,
        gains: FollowerGains::defaults(),
        settings: ReplanSettings::default(),
        default_translation_tolerance_m: 0.05,
        default_rotation_tolerance_rad: 0.05,
        preplan_ahead: 2,
        follower_latency_s: 0.0,
        follower_steering_latency_s: None,
        measured_lead: Default::default(),
        max_angular_velocity_rad_s: f64::INFINITY,
        max_angular_acceleration_rad_s2: f64::INFINITY,
        footprint_vertices: Vec::new(),
        footprint_plain_circle: true,
        avoid_zone_mask: None,
        custom_obstacles: Vec::new(),
        planning_mode,
        plan_wait_s: tempo_core::auto_runtime::PLAN_WAIT_BUDGET.as_secs_f64(),
        warmup: false,
        start_from_live: false,
        fastest_curves: true,
        planning_margin: 0.0,
        output_angular_acceleration_rad_s2: f64::INFINITY,
        command_ceilings: None,
        start_bias: None,
    }
}

fn runtime(segments: Vec<AutoSegment>) -> AutoRuntime {
    AutoRuntime::new(
        pack(),
        config(PlanningMode::Replay),
        START,
        segments,
        Alliance::Blue,
    )
}

fn at_fraction(fraction: f64) -> Option<ArriveWith> {
    Some(ArriveWith {
        at_fraction: Some(fraction),
    })
}

fn at_gate() -> Option<ArriveWith> {
    Some(ArriveWith { at_fraction: None })
}

fn tick(rt: &mut AutoRuntime, pose: Pose2d, t: f64, inputs: &AutoTickInputs) -> ChassisSpeeds {
    loop {
        match rt.tick(pose, t, inputs.clone()) {
            AutoTick::Command(speeds) => return speeds,
            AutoTick::NeedsFreshInputs => continue,
        }
    }
}

fn handoffs(fired: &[AutoFired]) -> usize {
    fired
        .iter()
        .filter(|f| f.kind == AutoFiredKind::ArriveWith)
        .count()
}

/// Drive with a perfect follower, reporting arrival the way a host does,
/// until the leg hands over. Returns the pose, the time and every firing.
fn drive_to_handoff(rt: &mut AutoRuntime) -> (Pose2d, f64, Vec<AutoFired>) {
    let mut pose = START;
    let mut t = 0.0;
    let mut fired = Vec::new();
    while t <= 20.0 {
        tick(rt, pose, t, &AutoTickInputs::default());
        fired.extend(rt.drain_fired());
        if rt.phase() == AutoPhase::HandedOff {
            return (pose, t, fired);
        }
        rt.notify_blocking_done(t);
        if rt.phase() == AutoPhase::Driving {
            let target = rt
                .current_segment_target()
                .expect("a driving leg has a target");
            if (pose.x_m - target.x_m).hypot_p(pose.y_m - target.y_m) <= 0.05 {
                rt.notify_segment_arrived_by_tolerance(t);
                fired.extend(rt.drain_fired());
                if rt.phase() == AutoPhase::HandedOff {
                    return (pose, t, fired);
                }
            }
        }
        if let Some(p) = rt.expected_pose(t) {
            pose = p;
        }
        t += TICK_S;
    }
    panic!("the leg never handed over");
}

/// The distance a perfect follower travels along the leg's plan: to the
/// handover when `to_handoff`, else to the target.
fn path_driven(rt: &mut AutoRuntime, to_handoff: bool) -> f64 {
    let mut pose = START;
    let mut t = 0.0;
    let mut travelled = 0.0;
    while t <= 20.0 {
        tick(rt, pose, t, &AutoTickInputs::default());
        if rt.phase() == AutoPhase::HandedOff {
            assert!(to_handoff, "a leg with no arriveWith handed over");
            return travelled;
        }
        rt.notify_blocking_done(t);
        let left = (pose.x_m - WAYPOINT.x_m).hypot_p(pose.y_m - WAYPOINT.y_m);
        if !to_handoff && left <= 0.05 {
            return travelled + left;
        }
        if let Some(p) = rt.expected_pose(t) {
            travelled += (p.x_m - pose.x_m).hypot_p(p.y_m - pose.y_m);
            pose = p;
        }
        t += TICK_S;
    }
    panic!("the leg never ended");
}

/// A command handed off slows to rest at the leg's acceleration limit, 3 m/s^2
/// over a 20 ms loop, never speeding up: the command the core still returns is
/// its own, though the host's command drives the robot.
fn assert_slowing(previous: ChassisSpeeds, speeds: ChassisSpeeds, what: &str) {
    let before = previous.vx_mps.hypot_p(previous.vy_mps);
    let after = speeds.vx_mps.hypot_p(speeds.vy_mps);
    assert!(
        after <= before + 1e-12 && before - after <= 3.0 * TICK_S + 1e-9,
        "{what}: {previous:?} -> {speeds:?}"
    );
    assert!(
        speeds.omega_rad_ps.abs() <= previous.omega_rad_ps.abs() + 1e-12,
        "{what}"
    );
}

#[test]
fn a_fraction_hands_the_leg_over_partway_and_slows_to_rest_after() {
    let mut rt = runtime(vec![leg(WAYPOINT, at_fraction(0.5))]);

    let (pose, mut t, fired) = drive_to_handoff(&mut rt);

    // `Condition.progress`'s measure: the fraction of the planned path's
    // distance. The follower is perfect, so the path is the one it traced.
    let progress = path_driven(&mut runtime(vec![leg(WAYPOINT, at_fraction(0.5))]), true)
        / path_driven(&mut runtime(vec![leg(WAYPOINT, None)]), false);
    assert!(
        (0.5..0.6).contains(&progress),
        "handed over at {progress} of the way"
    );
    assert_eq!(handoffs(&fired), 1);
    assert_eq!(
        fired.iter().find(|f| f.kind == AutoFiredKind::ArriveWith),
        Some(&AutoFired {
            segment: 0,
            kind: AutoFiredKind::ArriveWith,
            index: 0
        })
    );
    // the host's command moves the robot; the core's own command slows to
    // rest, fires nothing again and waits for the command to end
    let mut robot = pose;
    let mut previous = tick(&mut rt, robot, t, &AutoTickInputs::default());
    for _ in 0..100 {
        t += TICK_S;
        robot.x_m = (robot.x_m + 0.03).min(WAYPOINT.x_m + 0.12);
        robot.theta_rad += 0.01;
        let speeds = tick(&mut rt, robot, t, &AutoTickInputs::default());
        assert_slowing(previous, speeds, "handed off");
        previous = speeds;
        assert_eq!(handoffs(&rt.drain_fired()), 0, "fired once");
        assert_eq!(rt.phase(), AutoPhase::HandedOff);
        assert!(!rt.wedged(), "the stall watchdog is off while handed off");
    }
    rt.notify_handoff_done(t);
    assert_eq!(rt.phase(), AutoPhase::PostBlocking);
    tick(&mut rt, robot, t + TICK_S, &AutoTickInputs::default());
    assert!(rt.is_complete());
    assert!(
        rt.missed_segments().is_empty(),
        "the command's end is the leg's arrival, 0.12 m off its waypoint or not"
    );
}

#[test]
fn without_a_fraction_the_leg_hands_over_where_it_would_arrive() {
    let mut rt = runtime(vec![leg(WAYPOINT, at_gate())]);

    let (pose, t, fired) = drive_to_handoff(&mut rt);

    let error_m = (pose.x_m - WAYPOINT.x_m).hypot_p(pose.y_m - WAYPOINT.y_m);
    assert!(error_m <= 0.05, "handed over {error_m} m from the waypoint");
    assert_eq!(handoffs(&fired), 1);
    assert!(!rt.is_complete(), "the command still has the arrival");
    // a host arrival signal while handed off changes nothing
    rt.notify_segment_arrived_by_tolerance(t);
    rt.notify_blocking_done(t);
    assert_eq!(rt.phase(), AutoPhase::HandedOff);
}

#[test]
fn run_after_waits_for_the_command_to_end() {
    let mut first = leg(WAYPOINT, at_gate());
    first.run_after = vec!["score".into()];
    let mut rt = runtime(vec![first]);

    let (pose, t, _) = drive_to_handoff(&mut rt);
    for i in 1..=10 {
        tick(
            &mut rt,
            pose,
            t + i as f64 * TICK_S,
            &AutoTickInputs::default(),
        );
        assert_eq!(rt.phase(), AutoPhase::HandedOff, "runAfter waits");
    }
    rt.notify_handoff_done(t + 0.3);
    tick(&mut rt, pose, t + 0.32, &AutoTickInputs::default());
    assert_eq!(rt.phase(), AutoPhase::PostBlocking, "runAfter runs");
    rt.notify_blocking_done(t + 0.34);
    assert!(rt.is_complete());
}

/// Hand back at `back`, then drive the next leg's first tick. Returns the
/// first pose of the plan the next leg drives.
fn next_leg_start_after_hand_back(back: Pose2d) -> Pose2d {
    let mut next = leg(NEXT, None);
    next.junction_from_previous = Some(AutoJunction::Smooth { fraction: 1.0 });
    let mut rt = runtime(vec![leg(WAYPOINT, at_gate()), next]);
    let (_, mut t, _) = drive_to_handoff(&mut rt);
    for _ in 0..25 {
        t += TICK_S;
        tick(&mut rt, back, t, &AutoTickInputs::default());
    }
    rt.notify_handoff_done(t);
    for _ in 0..5 {
        t += TICK_S;
        tick(&mut rt, back, t, &AutoTickInputs::default());
        rt.notify_blocking_done(t);
        if rt.phase() == AutoPhase::Driving && rt.current_segment_index() == 1 {
            return rt.planned_poses(2)[0];
        }
    }
    panic!("the next leg did not start: {:?}", rt.phase());
}

#[test]
fn a_hand_back_near_the_waypoint_drives_the_planned_next_leg() {
    let back = Pose2d {
        x_m: WAYPOINT.x_m + 0.10,
        y_m: WAYPOINT.y_m,
        theta_rad: 0.0,
    };
    let start = next_leg_start_after_hand_back(back);
    assert!(
        (start.x_m - WAYPOINT.x_m).abs() < 1e-9 && (start.y_m - WAYPOINT.y_m).abs() < 1e-9,
        "the look-ahead plan from the waypoint drives the next leg: {start:?}"
    );
}

#[test]
fn a_hand_back_far_from_the_waypoint_plans_the_next_leg_from_the_live_pose() {
    let back = Pose2d {
        x_m: WAYPOINT.x_m - 0.20,
        y_m: WAYPOINT.y_m - 0.60,
        theta_rad: 0.0,
    };
    let start = next_leg_start_after_hand_back(back);
    assert!(
        (start.x_m - back.x_m).abs() < 1e-9 && (start.y_m - back.y_m).abs() < 1e-9,
        "the next leg plans from where the command left the robot: {start:?}"
    );
}

#[test]
fn the_leg_after_a_handoff_starts_from_rest_and_never_merges_into_it() {
    let mut next = leg(NEXT, None);
    next.junction_from_previous = Some(AutoJunction::Smooth { fraction: 1.0 });
    let mut rt = runtime(vec![leg(WAYPOINT, at_gate()), next]);
    let (pose, _, _) = drive_to_handoff(&mut rt);
    assert_eq!(
        rt.current_segment_index(),
        0,
        "the handoff leg drives alone"
    );
    let error_m = (pose.x_m - WAYPOINT.x_m).hypot_p(pose.y_m - WAYPOINT.y_m);
    assert!(
        error_m <= 0.05,
        "the leg stops at its waypoint: {error_m} m"
    );
}

#[test]
fn a_final_arrival_brakes_from_measured_motion_before_completing() {
    let mut last = leg(WAYPOINT, at_fraction(0.0));
    last.constraints.max_acceleration_mps2 = 1.0;
    let mut rt = runtime(vec![last]);
    let (pose, now, _) = drive_to_handoff(&mut rt);
    rt.notify_handoff_done(now);
    rt.notify_blocking_done(now);
    assert_eq!(rt.phase(), AutoPhase::Done);
    assert!(!rt.is_complete(), "no braking command has been sent");

    rt.set_measured_motion(ChassisSpeeds {
        vx_mps: 2.0,
        vy_mps: 0.0,
        omega_rad_ps: 0.0,
    });
    let mut previous = 2.0;
    let mut first = 0.0;
    let mut ticks = 0;
    while !rt.is_complete() && ticks < 101 {
        ticks += 1;
        let out = tick(
            &mut rt,
            pose,
            now + ticks as f64 * TICK_S,
            &AutoTickInputs::default(),
        );
        if ticks == 1 {
            first = out.vx_mps;
            assert!((first - 1.98).abs() < 1e-12, "{out:?}");
        }
        assert!(previous - out.vx_mps <= TICK_S + 1e-12, "{out:?}");
        assert!(out.vx_mps >= 0.0 && out.vx_mps <= previous);
        previous = out.vx_mps;
    }
    assert!(rt.is_complete());
    assert_eq!(previous, 0.0);
    eprintln!("final arrival: first command {first} m/s, {ticks} braking ticks");
}

#[test]
fn a_final_arrival_without_measured_motion_completes_on_one_zero_tick() {
    let mut rt = runtime(vec![leg(WAYPOINT, at_fraction(0.5))]);
    let (pose, now, _) = drive_to_handoff(&mut rt);
    rt.notify_handoff_done(now);
    assert!(!rt.is_complete());
    let out = tick(&mut rt, pose, now + TICK_S, &AutoTickInputs::default());
    assert_eq!(out, ChassisSpeeds::ZERO);
    assert!(rt.is_complete());
}

#[test]
fn a_refused_handoff_restores_the_command_still_on_the_drivetrain() {
    let mut rt = runtime(vec![leg(WAYPOINT, at_fraction(0.5))]);
    let mut pose = START;
    let mut now = 0.0;
    let previous = loop {
        assert!(now < 10.0);
        let previous = rt.last_field_command();
        tick(&mut rt, pose, now, &AutoTickInputs::default());
        if rt.phase() == AutoPhase::HandedOff {
            break previous;
        }
        pose = rt.expected_pose(now).unwrap_or(pose);
        now += TICK_S;
    };
    assert!(previous.vx_mps.hypot_p(previous.vy_mps) > 0.5);
    rt.notify_handoff_refused(now);
    assert_eq!(rt.phase(), AutoPhase::Driving);
    assert_eq!(rt.last_field_command(), previous);
    tick(&mut rt, pose, now, &AutoTickInputs::default());
    let next = rt.last_field_command();
    let load = tempo_core::output_limit::step_load(
        previous,
        next,
        TICK_S,
        rt.leg_output_limits(0).unwrap(),
    );
    assert!(load <= 1.0 + 1e-9, "{previous:?} -> {next:?}: {load}");
}

#[test]
fn the_give_up_time_ends_a_handed_off_leg_as_missed_with_its_fail_case() {
    let mut first = leg(WAYPOINT, at_fraction(0.0));
    first.timeout_s = Some(1.0);
    first.fail_case_label = Some("fallback".into());
    let mut rt = runtime(vec![first, leg(NEXT, None)]);

    let (pose, mut t, _) = drive_to_handoff(&mut rt);
    let mut fired = Vec::new();
    while rt.phase() == AutoPhase::HandedOff {
        assert!(t < 2.0, "the give-up time ends the handoff");
        t += TICK_S;
        tick(&mut rt, pose, t, &AutoTickInputs::default());
        fired.extend(rt.drain_fired());
    }
    assert!(t >= 1.0 - 1e-9, "gave up at {t} s, before its 1 s");
    assert_eq!(rt.missed_segments(), &[0]);
    assert!(fired
        .iter()
        .any(|f| f.kind == AutoFiredKind::FailCase && f.segment == 0));
    // a late report from the host changes nothing
    let phase = rt.phase();
    rt.notify_handoff_done(t);
    assert_eq!(rt.phase(), phase);
}

#[test]
fn the_give_up_time_runs_through_a_pose_loss() {
    let mut first = leg(WAYPOINT, at_fraction(0.0));
    first.timeout_s = Some(1.0);
    let mut rt = runtime(vec![first]);

    let (_, mut t, _) = drive_to_handoff(&mut rt);
    let lost = Pose2d {
        x_m: f64::NAN,
        y_m: f64::NAN,
        theta_rad: f64::NAN,
    };
    while rt.phase() == AutoPhase::HandedOff {
        assert!(t < 2.0, "the give-up time ends the handoff without a pose");
        t += TICK_S;
        tick(&mut rt, lost, t, &AutoTickInputs::default());
    }
    assert_eq!(rt.missed_segments(), &[0]);
}

#[test]
fn end_when_ends_a_handed_off_leg() {
    let mut first = leg(WAYPOINT, at_fraction(0.0));
    first.has_until = true;
    let mut rt = runtime(vec![first]);

    let (pose, t, _) = drive_to_handoff(&mut rt);
    tick(&mut rt, pose, t + TICK_S, &AutoTickInputs::default());
    assert_eq!(rt.phase(), AutoPhase::HandedOff);
    let ended = AutoTickInputs {
        until: true,
        ..AutoTickInputs::default()
    };
    tick(&mut rt, pose, t + 2.0 * TICK_S, &ended);
    assert!(rt.is_complete());
    assert!(rt.missed_segments().is_empty());
}

/// The recorded single-leg route with `arrive_with` set on its leg, or the key
/// left out for `None`.
fn route_json(arrive_with: Option<serde_json::Value>) -> String {
    let text = std::fs::read_to_string(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../tests/fixtures/sequencing/singleLeg.route.json"
    ))
    .expect("read singleLeg.route.json");
    let mut route: serde_json::Value = serde_json::from_str(&text).expect("route parses");
    if let Some(value) = arrive_with {
        route["segments"][0]["arriveWith"] = value;
    }
    route.to_string()
}

#[test]
fn route_json_carries_the_handoff_point() {
    let parse = |value: Option<serde_json::Value>| {
        route_from_json(&route_json(value)).map(|(_, _, s)| s[0].arrive_with)
    };
    assert_eq!(parse(None), Ok(None));
    assert_eq!(parse(Some(serde_json::json!(null))), Ok(None));
    assert_eq!(parse(Some(serde_json::json!({}))), Ok(at_gate()));
    assert_eq!(
        parse(Some(serde_json::json!({"atFraction": 0.85}))),
        Ok(at_fraction(0.85))
    );
    for bad in [
        serde_json::json!(true),
        serde_json::json!({"atFraction": 1.5}),
        serde_json::json!({"atFraction": -0.1}),
        serde_json::json!({"atFraction": "half"}),
        serde_json::json!({"at": 0.5}),
    ] {
        assert!(parse(Some(bad.clone())).is_err(), "{bad} is refused");
    }
}

#[test]
fn the_phase_has_its_wrapper_spelling() {
    assert_eq!(AutoPhase::HandedOff.wrapper_name(), "HANDED_OFF");
}

/// The handoff across the C ABI: phase 7 in the query and the status block,
/// fired kind 3, and the host's signal moving the leg on.
#[test]
fn the_c_abi_reports_the_handoff_and_takes_the_signal() {
    use std::ffi::c_void;
    use tempo_core::ffi::{
        tempo_auto_free, tempo_auto_new, tempo_auto_notify_handoff_done,
        tempo_auto_notify_handoff_refused, tempo_auto_phase, tempo_auto_status, tempo_auto_tick,
        tempo_free_pack, tempo_load_pack, TEMPO_AUTO_STATUS_LEN,
    };
    let toml = std::fs::read_to_string(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../tests/fixtures/planning/fields/rebuilt2026Legacy.toml"
    ))
    .expect("read rebuilt2026Legacy.toml");
    let mut route: serde_json::Value =
        serde_json::from_str(&route_json(Some(serde_json::json!({"atFraction": 0.0}))))
            .expect("route parses");
    route["config"]["planningMode"] = serde_json::json!("replay");
    let route = route.to_string();
    let start = route_from_json(&route).expect("route parses").1;
    unsafe {
        let pack = tempo_load_pack(toml.as_ptr(), toml.len() as u32);
        assert!(!pack.is_null());
        let auto = tempo_auto_new(pack, route.as_ptr(), route.len() as u32, 0);
        assert!(!auto.is_null());
        let tick = |auto: *mut c_void, now_s: f64, fired: &mut [u32; 30]| -> (i32, [f64; 3]) {
            let mut speeds = [f64::NAN; 3];
            let n = tempo_auto_tick(
                auto,
                start.x_m,
                start.y_m,
                start.theta_rad,
                now_s,
                0,
                0,
                0,
                std::ptr::null(),
                0,
                speeds.as_mut_ptr(),
                fired.as_mut_ptr(),
                10,
            );
            (n, speeds)
        };
        let mut fired = [u32::MAX; 30];
        let mut t = 0.0;
        let mut kinds = Vec::new();
        while tempo_auto_phase(auto) != 7 {
            assert!(t < 1.0, "the leg hands over on its first driving tick");
            let (n, _) = tick(auto, t, &mut fired);
            for i in 0..n.max(0) as usize {
                kinds.push((fired[3 * i], fired[3 * i + 1], fired[3 * i + 2]));
            }
            t += TICK_S;
        }
        assert_eq!(kinds, vec![(0, 3, 0)], "one arriveWith firing");
        let mut status = [f64::NAN; TEMPO_AUTO_STATUS_LEN as usize];
        assert_eq!(
            tempo_auto_status(auto, t, status.as_mut_ptr(), TEMPO_AUTO_STATUS_LEN),
            TEMPO_AUTO_STATUS_LEN as i32
        );
        assert_eq!(status[0], 7.0, "the status block names the phase");
        let (n, speeds) = tick(auto, t, &mut fired);
        assert_eq!(n, 0);
        assert_eq!(speeds, [0.0; 3], "the core commands nothing");
        tempo_auto_notify_handoff_done(std::ptr::null_mut(), t);
        tempo_auto_notify_handoff_refused(std::ptr::null_mut(), t);
        tempo_auto_notify_handoff_done(auto, t);
        assert_eq!(tempo_auto_phase(auto), 3, "the command's end is an arrival");
        tempo_auto_free(auto);
        tempo_free_pack(pack);
    }
}

/// The pause a far hand-back costs under robot planning: the leg after the
/// handoff plans from the live pose on a worker while the robot holds. Ticks
/// on a 20 ms wall clock and prints the loops and milliseconds from the
/// host's signal to the next leg's first driving tick, over hand-backs 0.5 to
/// 1.5 m from the waypoint. Run with `--ignored --nocapture`.
#[test]
#[ignore]
fn replan_pause_after_a_far_hand_back() {
    let mut pauses = Vec::new();
    for (i, offset_m) in [0.5, 0.8, 1.0, 1.2, 1.5].iter().enumerate() {
        let mut next = leg(NEXT, None);
        next.junction_from_previous = Some(AutoJunction::Smooth { fraction: 1.0 });
        let mut rt = AutoRuntime::new(
            pack(),
            config(PlanningMode::Robot),
            START,
            vec![leg(WAYPOINT, at_gate()), next],
            Alliance::Blue,
        );
        let clock = std::time::Instant::now();
        let now = || clock.elapsed().as_secs_f64();
        let mut pose = START;
        while rt.phase() != AutoPhase::HandedOff {
            assert!(now() < 20.0, "the leg hands over");
            let t = now();
            tick(&mut rt, pose, t, &AutoTickInputs::default());
            rt.notify_blocking_done(t);
            if let Some(p) = rt.expected_pose(t) {
                pose = p;
            }
            if rt.phase() == AutoPhase::Driving
                && (pose.x_m - WAYPOINT.x_m).hypot_p(pose.y_m - WAYPOINT.y_m) <= 0.05
            {
                rt.notify_segment_arrived_by_tolerance(t);
            }
            std::thread::sleep(std::time::Duration::from_millis(20));
        }
        let back = Pose2d {
            x_m: WAYPOINT.x_m - 0.3 * offset_m,
            y_m: WAYPOINT.y_m - offset_m,
            theta_rad: 0.4 * (i as f64 - 2.0),
        };
        rt.notify_handoff_done(now());
        let signalled = now();
        let mut loops = 0;
        while !(rt.phase() == AutoPhase::Driving && rt.current_segment_index() == 1) {
            assert!(now() - signalled < 5.0, "the next leg starts");
            let t = now();
            tick(&mut rt, back, t, &AutoTickInputs::default());
            rt.notify_blocking_done(t);
            loops += 1;
            if rt.phase() == AutoPhase::Driving {
                break;
            }
            std::thread::sleep(std::time::Duration::from_millis(20));
        }
        let pause_ms = 1000.0 * (now() - signalled);
        println!("hand-back {offset_m:.1} m off: {loops} loops, {pause_ms:.1} ms to drive");
        pauses.push(pause_ms);
    }
    pauses.sort_by(f64::total_cmp);
    println!(
        "median {:.1} ms, max {:.1} ms",
        pauses[pauses.len() / 2],
        pauses[pauses.len() - 1]
    );
}

/// A differential leg hands over and back the same way: the core's command
/// slows to rest while handed off, and the command's end is the arrival.
#[test]
fn a_tank_drive_hands_over_the_same_way() {
    let mut first = leg(WAYPOINT, at_fraction(0.5));
    first.follower_kind = FollowerKind::Differential;
    let mut rt = runtime(vec![first]);

    let (pose, mut t, fired) = drive_to_handoff(&mut rt);
    assert_eq!(handoffs(&fired), 1);
    let mut previous = tick(&mut rt, pose, t, &AutoTickInputs::default());
    t += TICK_S;
    let speeds = tick(&mut rt, pose, t, &AutoTickInputs::default());
    assert_slowing(previous, speeds, "handed off");
    previous = speeds;
    rt.notify_handoff_done(t);
    // the route ends once its own command has slowed to rest
    while !rt.is_complete() {
        assert!(t < 20.0, "the command slows to rest");
        t += TICK_S;
        let speeds = tick(&mut rt, pose, t, &AutoTickInputs::default());
        assert_slowing(previous, speeds, "after the handoff");
        previous = speeds;
    }
    assert!(rt.missed_segments().is_empty());
}

/// A refused command hands the leg back: it drives again on its plan, Tempo
/// performs the arrival, and the leg never hands over a second time.
#[test]
fn a_refused_handoff_drives_the_arrival_itself() {
    let mut rt = runtime(vec![leg(WAYPOINT, at_fraction(0.5))]);
    let (mut pose, mut t, _) = drive_to_handoff(&mut rt);
    rt.notify_handoff_refused(t);
    assert_eq!(rt.phase(), AutoPhase::Driving);
    let mut fired = Vec::new();
    while !rt.is_complete() {
        assert!(t < 20.0, "Tempo finishes the leg");
        t += TICK_S;
        tick(&mut rt, pose, t, &AutoTickInputs::default());
        fired.extend(rt.drain_fired());
        rt.notify_blocking_done(t);
        if let Some(p) = rt.expected_pose(t) {
            pose = p;
        }
        if rt.phase() == AutoPhase::Driving
            && (pose.x_m - WAYPOINT.x_m).hypot_p(pose.y_m - WAYPOINT.y_m) <= 0.05
        {
            rt.notify_segment_arrived_by_tolerance(t);
        }
        assert_ne!(rt.phase(), AutoPhase::HandedOff, "handed over twice");
    }
    assert_eq!(handoffs(&fired), 0);
    assert!(rt.missed_segments().is_empty());
    // the signal does nothing outside a handoff
    let mut idle = runtime(vec![leg(WAYPOINT, None)]);
    idle.notify_handoff_refused(0.0);
    assert_eq!(idle.phase(), AutoPhase::NotStarted);
}

/// A leg handed over at once, with a required `entered` trigger on
/// neutralZone, which starts at x = 5.2 between the leg's start and its
/// target, and a fail case.
fn zone_leg() -> AutoSegment {
    let mut first = leg(WAYPOINT, at_fraction(0.0));
    first.triggers = vec![AutoTrigger {
        label: "into the neutral zone".into(),
        value: 0.0,
        mode: TriggerMode::Condition,
        declaration_id: 1,
        end_fraction: None,
        condition: Some(TriggerCondition::Entered("neutralZone".into())),
    }];
    first.fail_case_label = Some("fallback".into());
    first
}

/// Arrival does not synthesize a zone entry that the robot never made.
#[test]
fn a_handoff_end_does_not_require_a_zone_trigger() {
    let mut rt = runtime(vec![zone_leg()]);
    let (pose, t, _) = drive_to_handoff(&mut rt);
    assert!(pose.x_m < 5.2, "handed over outside neutralZone");
    tick(&mut rt, pose, t + TICK_S, &AutoTickInputs::default());
    rt.notify_handoff_done(t + 2.0 * TICK_S);
    assert!(rt.missed_segments().is_empty());
    assert_eq!(fail_cases(&rt.drain_fired()), 0);

    // Carrying the robot into the zone fires its entry trigger.
    let mut rt = runtime(vec![zone_leg()]);
    let (mut robot, mut t, _) = drive_to_handoff(&mut rt);
    let mut fired = Vec::new();
    while robot.x_m < 5.6 {
        t += TICK_S;
        robot.x_m += 0.05;
        tick(&mut rt, robot, t, &AutoTickInputs::default());
        fired.extend(rt.drain_fired());
    }
    rt.notify_handoff_done(t + TICK_S);
    fired.extend(rt.drain_fired());
    assert!(rt.missed_segments().is_empty());
    assert_eq!(fail_cases(&fired), 0);
}

/// The command's end reaches fraction 1, as a driving arrival does: a
/// `progress(1.0)` trigger fires on it and the leg is not missed.
#[test]
fn a_handoff_end_reaches_a_progress_trigger() {
    let mut first = leg(WAYPOINT, at_fraction(0.0));
    first.triggers = vec![AutoTrigger {
        label: "late".into(),
        value: 1.0,
        mode: TriggerMode::SpatialProgress,
        declaration_id: 1,
        end_fraction: None,
        condition: None,
    }];
    first.fail_case_label = Some("fallback".into());
    let mut rt = runtime(vec![first]);
    let (pose, t, mut fired) = drive_to_handoff(&mut rt);
    tick(&mut rt, pose, t + TICK_S, &AutoTickInputs::default());
    fired.extend(rt.drain_fired());
    assert!(
        !fired.iter().any(|f| f.kind == AutoFiredKind::Trigger),
        "the trigger waits for the command's end"
    );
    rt.notify_handoff_done(t + 2.0 * TICK_S);
    let fired = rt.drain_fired();
    assert!(fired
        .iter()
        .any(|f| f.kind == AutoFiredKind::Trigger && f.segment == 0 && f.index == 0));
    assert!(rt.missed_segments().is_empty());
    assert_eq!(fail_cases(&fired), 0);
}

/// A leg through bumpLeft whose crossing is required, handed over at once so
/// the command stops short of the bump.
fn crossing_leg() -> AutoSegment {
    let mut first = leg(WAYPOINT, at_fraction(0.0));
    first.crossings = vec![AutoCrossing {
        id: "bumpLeft".into(),
        allowance_m: 0.0,
        cap_mps: f64::INFINITY,
        target: Some(tempo_core::traversal::CrossingTarget::new(
            Point2d::new(4.6, 5.5),
            None,
        )),
    }];
    first.fail_case_label = Some("fallback".into());
    first
}

fn fail_cases(fired: &[AutoFired]) -> usize {
    fired
        .iter()
        .filter(|f| f.kind == AutoFiredKind::FailCase && f.segment == 0)
        .count()
}

/// An align that ends short of a required crossing misses the leg and runs
/// its fail case, as a driving leg that ends owing the crossing does.
#[test]
fn a_command_that_ends_short_of_a_required_crossing_runs_the_fail_case() {
    let mut rt = runtime(vec![crossing_leg()]);
    let (pose, t, _) = drive_to_handoff(&mut rt);
    tick(&mut rt, pose, t + TICK_S, &AutoTickInputs::default());
    rt.notify_handoff_done(t + 2.0 * TICK_S);
    assert_eq!(rt.missed_segments(), &[0]);
    assert_eq!(fail_cases(&rt.drain_fired()), 1);
}

/// A handed-off leg that ends owing a required crossing failed, so its end is
/// no arrival: the `remaining`, progress and `passed` triggers the robot had
/// not reached stay unfired, as on a driving leg that ends owing the crossing.
#[test]
fn a_handoff_that_ends_owing_a_crossing_reaches_no_position_trigger() {
    let position = |label: &str, value: f64, mode, condition| AutoTrigger {
        label: label.into(),
        value,
        mode,
        declaration_id: 1,
        end_fraction: None,
        condition,
    };
    let mut first = crossing_leg();
    first.triggers = vec![
        position(
            "close",
            0.01,
            TriggerMode::Condition,
            Some(TriggerCondition::Remaining),
        ),
        position("late", 1.0, TriggerMode::SpatialProgress, None),
        position(
            "over the bump",
            0.0,
            TriggerMode::Condition,
            Some(TriggerCondition::Passed("bumpLeft".into())),
        ),
    ];
    let mut rt = runtime(vec![first]);
    let (pose, t, mut fired) = drive_to_handoff(&mut rt);
    tick(&mut rt, pose, t + TICK_S, &AutoTickInputs::default());
    rt.notify_handoff_done(t + 2.0 * TICK_S);
    fired.extend(rt.drain_fired());
    assert!(
        !fired.iter().any(|f| f.kind == AutoFiredKind::Trigger),
        "a failed leg fired {fired:?}"
    );
    assert_eq!(rt.missed_segments(), &[0]);
    assert_eq!(fail_cases(&fired), 1);
}

/// `endWhen` on a handed-off leg owing a required crossing ends it the same
/// way: missed, with the fail case.
#[test]
fn end_when_short_of_a_required_crossing_runs_the_fail_case() {
    let mut first = crossing_leg();
    first.has_until = true;
    let mut rt = runtime(vec![first]);
    let (pose, t, _) = drive_to_handoff(&mut rt);
    let ended = AutoTickInputs {
        until: true,
        ..AutoTickInputs::default()
    };
    tick(&mut rt, pose, t + TICK_S, &ended);
    assert_ne!(rt.phase(), AutoPhase::HandedOff);
    assert_eq!(rt.missed_segments(), &[0]);
    assert_eq!(fail_cases(&rt.drain_fired()), 1);
}

/// `endWhen` ends a handed-off leg without reaching its pending positions.
#[test]
fn end_when_leaves_a_position_trigger_unfired() {
    let mut first = leg(WAYPOINT, at_fraction(0.0));
    first.has_until = true;
    first.triggers = vec![AutoTrigger {
        label: "late".into(),
        value: 1.0,
        mode: TriggerMode::SpatialProgress,
        declaration_id: 1,
        end_fraction: None,
        condition: None,
    }];
    let mut rt = runtime(vec![first]);
    let (pose, t, _) = drive_to_handoff(&mut rt);
    let ended = AutoTickInputs {
        until: true,
        ..AutoTickInputs::default()
    };
    tick(&mut rt, pose, t + TICK_S, &ended);
    assert_ne!(rt.phase(), AutoPhase::HandedOff);
    assert!(rt
        .drain_fired()
        .iter()
        .all(|event| event.kind != AutoFiredKind::Trigger));
}
