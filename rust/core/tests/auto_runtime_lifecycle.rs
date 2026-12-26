//! route lifecycle outside the driving path: the whole-route clock after the
//! route ends, cancel from each phase, replan statistics folded across legs,
//! and live gains reaching every follower the route builds.

use std::sync::Arc;

use tempo_core::auto_runtime::{
    AutoFiredKind, AutoJunction, AutoPhase, AutoRuntime, AutoRuntimeConfig, AutoSegment, AutoTick,
    AutoTickInputs, AutoTrigger, TriggerMode,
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

fn pack() -> Arc<GamePack> {
    let toml = std::fs::read_to_string(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../tests/fixtures/planning/fields/rebuilt2026Derived.toml"
    ))
    .expect("read rebuilt2026Derived.toml");
    Arc::new(parse_game_pack(&toml).expect("pack parses"))
}

fn match_time(label: &str, at_s: f64) -> AutoTrigger {
    AutoTrigger {
        label: label.to_string(),
        value: at_s,
        mode: TriggerMode::AutoSeconds,
        declaration_id: 0,
        end_fraction: None,
        condition: None,
    }
}

fn leg(x_m: f64, triggers: Vec<AutoTrigger>) -> AutoSegment {
    AutoSegment {
        target: Point2d::new(x_m, START.y_m),
        constraints: TrajectoryConstraints {
            max_velocity_mps: 4.0,
            max_acceleration_mps2: 4.0,
            max_centripetal_mps2: 8.0,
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
        triggers,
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
        arrive_with: None,
        bias: None,
        rotation_markers: Vec::new(),
    }
}

fn runtime(segments: Vec<AutoSegment>, replanning: bool) -> AutoRuntime {
    let config = AutoRuntimeConfig {
        origin_alliance: Alliance::Blue,
        robot_radius_m: 0.46,
        obstacle_margin_m: 0.0,
        gains: FollowerGains::defaults(),
        settings: ReplanSettings {
            enabled: replanning,
            ..ReplanSettings::default()
        },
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
        planning_mode: tempo_core::auto_runtime::PlanningMode::Replay,
        plan_wait_s: tempo_core::auto_runtime::PLAN_WAIT_BUDGET.as_secs_f64(),
        warmup: false,
        start_from_live: false,
        fastest_curves: true,
        planning_margin: 0.0,
        output_angular_acceleration_rad_s2: f64::INFINITY,
        command_ceilings: None,
        start_bias: None,
    };
    AutoRuntime::new(pack(), config, START, segments, Alliance::Blue)
}

/// One tick with the shell's re-entry loop and instant blocking phases.
fn tick(rt: &mut AutoRuntime, pose: Pose2d, t: f64) -> ChassisSpeeds {
    let command = loop {
        match rt.tick(pose, t, AutoTickInputs::default()) {
            AutoTick::Command(command) => break command,
            AutoTick::NeedsFreshInputs => continue,
        }
    };
    rt.notify_blocking_done(t);
    command
}

/// Drive along the follower's own reference until `stop` holds or `limit_s`
/// passes; returns the pose and time reached.
fn drive_until(
    rt: &mut AutoRuntime,
    mut pose: Pose2d,
    mut t: f64,
    limit_s: f64,
    stop: impl Fn(&AutoRuntime) -> bool,
) -> (Pose2d, f64) {
    while t <= limit_s && !stop(rt) {
        tick(rt, pose, t);
        if let Some(p) = rt.expected_pose(t) {
            pose = p;
        }
        t += TICK_S;
    }
    (pose, t)
}

fn triggers_fired(rt: &mut AutoRuntime) -> Vec<u32> {
    rt.drain_fired()
        .into_iter()
        .filter(|f| f.kind == AutoFiredKind::Trigger)
        .map(|f| f.index)
        .collect()
}

// the whole-route clock ends with the route

#[test]
fn a_match_time_past_the_route_end_does_not_fire_after_done() {
    let mut rt = runtime(vec![leg(4.60, vec![match_time("late", 5.0)])], false);
    let (pose, t) = drive_until(&mut rt, START, 0.0, 10.0, AutoRuntime::is_complete);
    assert_eq!(rt.phase(), AutoPhase::Done);
    assert!(t < 5.0, "the leg must end before the moment, ended at {t}");
    rt.drain_fired();

    let mut t = t;
    while t <= 6.0 {
        assert_eq!(tick(&mut rt, pose, t), ChassisSpeeds::ZERO);
        t += TICK_S;
    }
    assert_eq!(rt.phase(), AutoPhase::Done);
    assert!(
        triggers_fired(&mut rt).is_empty(),
        "a matchTime moment reached after DONE has no command to fire"
    );
}

#[test]
fn a_match_time_does_not_fire_after_cancel() {
    let mut rt = runtime(vec![leg(7.60, vec![match_time("late", 3.0)])], false);
    let (pose, t) = drive_until(&mut rt, START, 0.0, 0.5, |_| false);
    assert_eq!(rt.phase(), AutoPhase::Driving);
    rt.cancel();
    assert_eq!(rt.phase(), AutoPhase::Cancelled);
    rt.drain_fired();

    assert_eq!(tick(&mut rt, pose, t + 3.0), ChassisSpeeds::ZERO);
    assert_eq!(rt.phase(), AutoPhase::Cancelled);
    assert!(triggers_fired(&mut rt).is_empty());
}

#[test]
fn a_match_time_reached_on_the_finishing_tick_still_fires() {
    let mut rt = runtime(vec![leg(4.60, vec![match_time("m", 0.0)])], false);
    let mut t = 0.0;
    let mut fired = Vec::new();
    let mut pose = START;
    while t <= 10.0 && !rt.is_complete() {
        tick(&mut rt, pose, t);
        fired.extend(triggers_fired(&mut rt).into_iter().map(|index| (t, index)));
        if let Some(p) = rt.expected_pose(t) {
            pose = p;
        }
        t += TICK_S;
    }
    assert_eq!(fired, vec![(0.0, 0)]);
}

// cancel from each phase

#[test]
fn cancel_from_a_blocking_phase_ends_the_route() {
    let mut first = leg(4.60, Vec::new());
    first.run_before = vec!["deploy".to_string()];
    let mut rt = runtime(vec![first, leg(7.60, Vec::new())], false);
    rt.tick(START, 0.0, AutoTickInputs::default());
    assert_eq!(rt.phase(), AutoPhase::PreBlocking);
    rt.cancel();
    assert_eq!(rt.phase(), AutoPhase::Cancelled);
    assert!(rt.is_complete());
    // the wrapper's late answer to the blocking phase changes nothing.
    rt.notify_blocking_done(0.5);
    assert_eq!(tick(&mut rt, START, 0.5), ChassisSpeeds::ZERO);
    assert_eq!(rt.phase(), AutoPhase::Cancelled);
    assert_eq!(rt.current_segment_index(), 0);
    assert!(rt.drain_fired().is_empty());
    assert!(rt.planned_poses(10).is_empty());
    assert!(rt.planned_poses_ahead(10).is_empty());
}

#[test]
fn cancel_while_waiting_at_a_junction_never_starts_the_next_leg() {
    let mut second = leg(7.60, Vec::new());
    second.junction_from_previous = Some(AutoJunction::Wait { duration_s: 1.0 });
    let mut rt = runtime(vec![leg(4.60, Vec::new()), second], false);
    let (pose, t) = drive_until(&mut rt, START, 0.0, 10.0, |rt| {
        rt.phase() == AutoPhase::Waiting
    });
    assert_eq!(rt.phase(), AutoPhase::Waiting);
    assert_eq!(rt.current_segment_index(), 1);
    rt.cancel();
    assert_eq!(rt.phase(), AutoPhase::Cancelled);

    assert_eq!(tick(&mut rt, pose, t + 2.0), ChassisSpeeds::ZERO);
    assert_eq!(rt.phase(), AutoPhase::Cancelled);
    assert!(rt.expected_pose(t + 2.0).is_none());
    assert!(rt.drain_fired().is_empty());
}

#[test]
fn cancel_while_driving_keeps_the_replan_count() {
    let mut rt = runtime(vec![leg(7.60, Vec::new())], true);
    let (mut pose, t) = drive_until(&mut rt, START, 0.0, 0.3, |_| false);
    pose.y_m += 0.6;
    tick(&mut rt, pose, t);
    let (before_count, before_at, before_failed) = rt.replan_stats();
    assert_eq!(before_count, 1, "the shove must force one replan");
    assert!((before_at - t).abs() <= 1e-9);
    assert!(!before_failed);

    rt.cancel();
    assert_eq!(rt.phase(), AutoPhase::Cancelled);
    assert_eq!(rt.replan_stats(), (before_count, before_at, before_failed));
    assert_eq!(tick(&mut rt, pose, t + TICK_S), ChassisSpeeds::ZERO);
    assert_eq!(rt.replan_stats(), (before_count, before_at, before_failed));
}

// replan statistics fold across legs

#[test]
fn replan_stats_accumulate_across_legs() {
    let mut rt = runtime(vec![leg(4.60, Vec::new()), leg(6.60, Vec::new())], true);
    let mut shoved_at = Vec::new();
    let mut pose = START;
    let mut t = 0.0;
    let mut shoved_on_leg = usize::MAX;
    while t <= 12.0 && !rt.is_complete() {
        let leg = rt.current_segment_index();
        if rt.phase() == AutoPhase::Driving && leg != shoved_on_leg && rt.segment_elapsed_s(t) > 0.3
        {
            pose.y_m += 0.6;
            shoved_on_leg = leg;
            shoved_at.push(t);
        }
        tick(&mut rt, pose, t);
        if let Some(p) = rt.expected_pose(t) {
            pose = p;
        }
        t += TICK_S;
    }
    assert!(rt.is_complete());
    assert_eq!(shoved_at.len(), 2, "one shove per leg");
    let (count, at, failed) = rt.replan_stats();
    assert_eq!(count, 2);
    assert!(
        (at - shoved_at[1]).abs() <= 1e-9,
        "last replan {at} must be the second leg's shove at {}",
        shoved_at[1]
    );
    assert!(!failed);
}

// live gains

fn zeroed() -> FollowerGains {
    FollowerGains {
        kp_xy: 0.0,
        ki_xy: 0.0,
        kd_xy: 0.0,
        kp_theta: 0.0,
        ki_theta: 0.0,
        kd_theta: 0.0,
    }
}

#[derive(Debug, Clone, Copy)]
enum Measure {
    /// the leg that was driving when the gains were applied.
    RunningLeg,
    /// the same leg after a shove forced a replan and the blend ran out.
    AfterReplan,
    /// the next leg, whose follower installs later.
    NextLeg,
}

/// the command one tick after the measurement point, with the robot on its
/// reference or 0.15 m beside it (below the replan threshold). Two runs of
/// this differ only by that offset, so their commands differ by exactly the
/// PID's share. The legs' acceleration limits sit far above that share's
/// one-loop step, so the bound on each command's change leaves it whole.
fn command_at(gains: Option<FollowerGains>, measure: Measure, beside: bool) -> ChassisSpeeds {
    let mut legs = vec![leg(6.60, Vec::new()), leg(9.60, Vec::new())];
    for leg in &mut legs {
        leg.constraints.max_acceleration_mps2 = 1000.0;
        leg.constraints.max_centripetal_mps2 = 1000.0;
    }
    let mut rt = runtime(legs, true);
    let (_, mut t) = drive_until(&mut rt, START, 0.0, 0.3, |_| false);
    if let Some(gains) = gains {
        rt.apply_gains(gains);
    }
    match measure {
        Measure::RunningLeg => {}
        Measure::AfterReplan => {
            let mut shoved = rt.expected_pose(t).unwrap();
            shoved.y_m += 0.6;
            tick(&mut rt, shoved, t);
            assert_eq!(rt.replan_stats().0, 1, "the shove must force a replan");
            t += TICK_S;
            let pose = rt.expected_pose(t).unwrap();
            t = drive_until(&mut rt, pose, t, t + 0.5, |_| false).1;
        }
        Measure::NextLeg => {
            let pose = rt.expected_pose(t).unwrap();
            t = drive_until(&mut rt, pose, t, 12.0, |rt| {
                rt.current_segment_index() == 1 && rt.phase() == AutoPhase::Driving
            })
            .1;
            assert_eq!(rt.current_segment_index(), 1);
        }
    }
    assert_eq!(rt.phase(), AutoPhase::Driving);
    let reference = rt.expected_pose(t).unwrap();
    let pose = Pose2d {
        y_m: reference.y_m + if beside { 0.15 } else { 0.0 },
        ..reference
    };
    tick(&mut rt, pose, t)
}

#[test]
fn apply_gains_reaches_the_running_leg_its_replans_and_later_legs() {
    for measure in [Measure::RunningLeg, Measure::AfterReplan, Measure::NextLeg] {
        let on = command_at(None, measure, false);
        let beside = command_at(None, measure, true);
        assert!(
            (on.vy_mps - beside.vy_mps).abs() > 0.1,
            "{measure:?}: the default gains pull the robot back ({on:?} vs {beside:?})"
        );
        let on = command_at(Some(zeroed()), measure, false);
        let beside = command_at(Some(zeroed()), measure, true);
        assert_eq!(
            on, beside,
            "{measure:?}: with the gains zeroed live, the command no longer depends on the pose"
        );
    }
}
