//! a leg ends when everything attached to it has done.
//!
//! the trajectory clock alone expires anywhere inside the replan
//! tracking-error threshold, about 0.7 m for a robot-sized footprint against
//! a 0.05 m arrival tolerance, a 14x gap. `arriveWithin(...)` can only make a
//! leg finish *sooner*, so a settle hold is what keeps a leg open until the
//! robot gets there. On a bump descent that gap shows up as legs reporting DONE
//! 1.7 m past their targets.
//!
//! the routes here carry the crossing-stress coordinates (`crossBumpLeft`,
//! `perLegScope`, `crossOnLastLegOfTwo`), driven against a chassis with
//! momentum: it accepts a commanded velocity through a first-order lag, so a
//! profile that ends at rest hands back a robot that is still rolling and
//! coasts past the target: the shape of the bump-crest overshoot, in a form
//! the core can drive deterministically.
//!
//! the two halves that have to hold together: a leg that can recover drives
//! back and arrives rather than reporting a miss (`note_leg_end` stays quiet),
//! and a leg that cannot still ends, bounded, and says it missed, because the
//! settle hold is bounded by progress and a wedged robot can never hang the
//! auto.

#![allow(clippy::disallowed_methods)]

use std::sync::Arc;

use tempo_core::auto_runtime::{
    AutoCrossing, AutoJunction, AutoPhase, AutoRuntime, AutoRuntimeConfig, AutoSegment, AutoTick,
    AutoTickInputs,
};
use tempo_core::field::{parse_game_pack, Alliance, GamePack, Point2d, Pose2d};
use tempo_core::follower::{ChassisSpeeds, FollowerGains, FollowerKind};
use tempo_core::replanner::ReplanSettings;
use tempo_core::rotation::HeadingSpec;
use tempo_core::spline::SegmentMode;
use tempo_core::trajectory::TrajectoryConstraints;

const TICK_S: f64 = 0.02;
const TOLERANCE_M: f64 = 0.05;

/// `CrossingStressTest`'s start pose for every crossing route.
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

fn constraints() -> TrajectoryConstraints {
    TrajectoryConstraints {
        max_velocity_mps: 4.0,
        max_acceleration_mps2: 4.0,
        max_centripetal_mps2: 8.0,
        start_velocity_mps: 0.0,
        end_velocity_mps: 0.0,
        max_steer_rate_radps: 0.0,
        mecanum: None,
        drive: None,
    }
}

fn leg(x: f64, y: f64, first: bool) -> AutoSegment {
    AutoSegment {
        target: Point2d::new(x, y),
        constraints: constraints(),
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
        junction_from_previous: if first {
            None
        } else {
            Some(AutoJunction::Smooth { fraction: 1.0 })
        },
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

fn crossing(id: &str) -> AutoCrossing {
    AutoCrossing {
        id: id.to_string(),
        allowance_m: 0.0,
        cap_mps: f64::INFINITY,
        target: None,
    }
}

fn runtime(segments: Vec<AutoSegment>) -> AutoRuntime {
    runtime_with(segments, ReplanSettings::default())
}

#[test]
fn rotation_only_composer_leg_waits_for_its_authored_heading() {
    rotation_only_composer_leg_with(FollowerKind::Trajectory);
}

fn rotation_only_composer_leg_with(kind: FollowerKind) {
    let mut segment = leg(START.x_m, START.y_m, true);
    segment.follower_kind = kind;
    let target_heading = std::f64::consts::FRAC_PI_2;
    segment
        .rotation
        .keyframes
        .push(tempo_core::rotation::RotationKeyframe {
            at_fraction: 1.0,
            angle_rad: target_heading,
            max_turn_rate_rad_s: None,
            max_turn_acceleration_rad_s2: None,
        });
    let mut rt = runtime(vec![segment]);
    let mut pose = START;
    let mut complete = false;
    for i in 0..500 {
        let t = i as f64 * TICK_S;
        let cmd = loop {
            match rt.tick(pose, t, AutoTickInputs::default()) {
                AutoTick::Command(cmd) => break cmd,
                AutoTick::NeedsFreshInputs => continue,
            }
        };
        rt.notify_blocking_done(t);
        assert!(cmd.vx_mps.abs() < 1e-9 && cmd.vy_mps.abs() < 1e-9);
        if rt.is_complete() {
            assert!(
                (pose.theta_rad - target_heading).abs() <= 0.05,
                "completed at {}",
                pose.theta_rad
            );
            complete = true;
            break;
        }
        // the robot holds still for 2 s before it turns: 1.90 s of that comes
        // after the reference clock is done, inside the 2 s the heading-stall
        // watchdog allows without heading progress
        if i > 100 {
            pose.theta_rad += cmd.omega_rad_ps * TICK_S;
        }
    }
    assert!(complete, "rotation never completed at its authored heading");
}

/// A turn in place at `START`, then a stop at a point 1 m ahead holding 0,
/// on a robot whose heading cannot pass `max_heading_rad` and turns no faster
/// than `max_rate_rad_s`.
#[derive(Clone, Copy)]
struct Turn {
    target_rad: f64,
    max_heading_rad: f64,
    max_rate_rad_s: f64,
    give_up_after_s: Option<f64>,
    /// The clock from which the first leg's `until` answers true.
    until_from_s: Option<f64>,
    hook_paced: bool,
    mecanum: bool,
    /// The pose the robot reports, from the clock and its true pose.
    reported: fn(f64, Pose2d) -> Pose2d,
    /// An outside push applied to the true pose after each tick.
    shove: fn(f64, &mut Pose2d),
    budget_s: f64,
}

impl Turn {
    /// A 90 deg turn held at 30 deg by an obstruction.
    fn blocked() -> Turn {
        Turn {
            target_rad: std::f64::consts::FRAC_PI_2,
            max_heading_rad: 30f64.to_radians(),
            max_rate_rad_s: f64::INFINITY,
            give_up_after_s: None,
            until_from_s: None,
            hook_paced: false,
            mecanum: false,
            reported: |_, pose| pose,
            shove: |_, _| {},
            budget_s: 20.0,
        }
    }
}

struct TurnRun {
    /// The clock of the tick on which leg 0 left DRIVING, if it did.
    first_leg_ended_s: Option<f64>,
    /// The clock at which the robot's heading last changed during leg 0.
    last_turned_s: f64,
    events: Vec<tempo_core::auto_log::LogEvent>,
    fired: Vec<tempo_core::auto_runtime::AutoFired>,
    missed: Vec<u32>,
    failed: Vec<u32>,
    complete: bool,
}

fn turn_then_stop(turn: Turn) -> TurnRun {
    let mut first = leg(START.x_m, START.y_m, true);
    first.timeout_s = turn.give_up_after_s;
    first.has_until = turn.until_from_s.is_some();
    first.hook_paced = turn.hook_paced;
    first.fail_case_label = Some("fallback".into());
    first
        .rotation
        .keyframes
        .push(tempo_core::rotation::RotationKeyframe {
            at_fraction: 1.0,
            angle_rad: turn.target_rad,
            max_turn_rate_rad_s: None,
            max_turn_acceleration_rad_s2: None,
        });
    let mut second = leg(START.x_m + 1.0, START.y_m, false);
    second.junction_from_previous = Some(AutoJunction::Stop);
    if turn.mecanum {
        for segment in [&mut first, &mut second] {
            segment.constraints.mecanum = Some(tempo_core::trajectory::MecanumLimits {
                strafe_efficiency: 0.8,
                turn_radius_m: 0.5,
                reactive_heading: false,
                margin: 0.0,
            });
        }
    }
    let mut rt = runtime(vec![first, second]);
    rt.set_log_mask((1 << tempo_core::auto_log::item::COUNT) - 1);
    let mut run = TurnRun {
        first_leg_ended_s: None,
        last_turned_s: 0.0,
        events: Vec::new(),
        fired: Vec::new(),
        missed: Vec::new(),
        failed: Vec::new(),
        complete: false,
    };
    let mut pose = START;
    let mut i = 0u32;
    while (i as f64) * TICK_S < turn.budget_s && !rt.is_complete() {
        let t = i as f64 * TICK_S;
        let inputs = AutoTickInputs {
            until: turn.until_from_s.is_some_and(|from| t >= from - 1e-9),
            ..AutoTickInputs::default()
        };
        let cmd = loop {
            match rt.tick((turn.reported)(t, pose), t, inputs.clone()) {
                AutoTick::Command(cmd) => break cmd,
                AutoTick::NeedsFreshInputs => continue,
            }
        };
        rt.notify_blocking_done(t);
        run.fired.extend(rt.drain_fired());
        let log = rt.log_events();
        run.events.extend(std::iter::from_fn(|| log.pop()));
        if run.first_leg_ended_s.is_none() && rt.current_segment_index() > 0 {
            run.first_leg_ended_s = Some(t);
        }
        let step = (cmd.omega_rad_ps * TICK_S)
            .clamp(-turn.max_rate_rad_s * TICK_S, turn.max_rate_rad_s * TICK_S);
        let heading = (pose.theta_rad + step).min(turn.max_heading_rad);
        if run.first_leg_ended_s.is_none() && (heading - pose.theta_rad).abs() > 1e-12 {
            run.last_turned_s = t;
        }
        pose.x_m +=
            (cmd.vx_mps * pose.theta_rad.cos() - cmd.vy_mps * pose.theta_rad.sin()) * TICK_S;
        pose.y_m +=
            (cmd.vx_mps * pose.theta_rad.sin() + cmd.vy_mps * pose.theta_rad.cos()) * TICK_S;
        pose.theta_rad = heading;
        (turn.shove)(t, &mut pose);
        i += 1;
    }
    run.complete = rt.is_complete();
    run.missed = rt.missed_segments().to_vec();
    run.failed = rt.failed_segments().to_vec();
    run
}

fn give_up_causes(run: &TurnRun) -> Vec<(u32, tempo_core::auto_log::GiveUpCause)> {
    run.events
        .iter()
        .filter_map(|event| match event {
            tempo_core::auto_log::LogEvent::GiveUp { leg, cause, .. } => Some((*leg, *cause)),
            _ => None,
        })
        .collect()
}

fn gave_up_on_heading(run: &TurnRun) {
    assert!(run.complete, "the second leg runs and the route ends");
    assert_eq!(run.missed, vec![0]);
    assert_eq!(run.failed, vec![0]);
    assert_eq!(
        give_up_causes(run),
        vec![(0, tempo_core::auto_log::GiveUpCause::Stalled)]
    );
}

#[test]
fn a_leg_stopped_short_of_its_heading_gives_up_and_the_next_leg_runs() {
    let run = turn_then_stop(Turn::blocked());
    let ended_s = run.first_leg_ended_s.expect("the first leg ends");
    let rested_s = ended_s - run.last_turned_s;
    assert!(
        (2.0..2.2).contains(&rested_s),
        "the leg ended {rested_s:.2} s after the robot stopped turning"
    );
    gave_up_on_heading(&run);
    let warnings: Vec<_> = run
        .events
        .iter()
        .filter_map(|event| match event {
            tempo_core::auto_log::LogEvent::Warning { code, text }
                if *code == tempo_core::auto_log::WarningCode::LegGaveUp =>
            {
                Some(text.clone())
            }
            _ => None,
        })
        .collect();
    assert_eq!(
        warnings,
        [
            "[Tempo] leg 1 (target 2.60, 5.50) stopped 60.0 deg short of its heading and \
             0.0 cm from its target, with no heading progress for 2.0 s; the leg is missed"
        ]
    );
    assert!(run.fired.iter().any(|fired| fired.segment == 0
        && fired.kind == tempo_core::auto_runtime::AutoFiredKind::FailCase));
    let reached: Vec<_> = run
        .events
        .iter()
        .filter_map(|event| match event {
            tempo_core::auto_log::LogEvent::Arrival { leg, reached, .. } => Some((*leg, *reached)),
            _ => None,
        })
        .collect();
    assert_eq!(reached, vec![(0, false), (1, true)]);
}

#[test]
fn a_mecanum_leg_stopped_short_of_its_heading_gives_up() {
    let run = turn_then_stop(Turn {
        mecanum: true,
        ..Turn::blocked()
    });
    // the mecanum turn's reference runs on past the moment the robot meets
    // the obstruction, and the watchdog opens only once it is done
    let ended_s = run.first_leg_ended_s.expect("the first leg ends");
    assert!(ended_s - run.last_turned_s >= 2.0, "{ended_s}");
    assert!(ended_s < 5.0, "{ended_s}");
    gave_up_on_heading(&run);
}

#[test]
fn a_heading_reading_that_jitters_still_gives_up() {
    // the reading jumps 1.2 deg toward the heading every other half second
    let run = turn_then_stop(Turn {
        reported: |t, pose| Pose2d {
            theta_rad: pose.theta_rad
                + if (t / 0.5) as u32 % 2 == 1 {
                    1.2f64.to_radians()
                } else {
                    0.0
                },
            ..pose
        },
        ..Turn::blocked()
    });
    let ended_s = run.first_leg_ended_s.expect("the first leg ends");
    assert!(ended_s < 5.0, "{ended_s}");
    gave_up_on_heading(&run);
}

#[test]
fn a_pose_that_jumps_on_vision_still_gives_up() {
    // a vision correction moves the reported pose 2.5 cm for 0.75 s of every
    // 1.5 s
    let run = turn_then_stop(Turn {
        reported: |t, pose| Pose2d {
            x_m: pose.x_m
                + if (t / 0.75) as u32 % 2 == 1 {
                    0.025
                } else {
                    0.0
                },
            ..pose
        },
        ..Turn::blocked()
    });
    let ended_s = run.first_leg_ended_s.expect("the first leg ends");
    assert!(ended_s < 5.0, "{ended_s}");
    gave_up_on_heading(&run);
}

#[test]
fn a_robot_shoved_off_its_target_still_gives_up() {
    // pushed 0.3 m sideways, out of the arrival radius, every 2.5 s
    let run = turn_then_stop(Turn {
        shove: |t, pose| {
            if t > 0.0 && ((t / TICK_S).round() as u32) % 125 == 0 {
                pose.y_m += 0.3;
            }
        },
        ..Turn::blocked()
    });
    let ended_s = run.first_leg_ended_s.expect("the first leg ends");
    assert!(ended_s < 8.0, "{ended_s}");
    gave_up_on_heading(&run);
}

#[test]
fn a_slow_turn_toward_the_heading_is_not_cut_short() {
    // 1.5 deg/s takes about 13 s to turn 20 deg, more than six heading-stall
    // windows, and turns 3 deg in each
    let run = turn_then_stop(Turn {
        target_rad: 20f64.to_radians(),
        max_heading_rad: f64::INFINITY,
        max_rate_rad_s: 1.5f64.to_radians(),
        budget_s: 30.0,
        ..Turn::blocked()
    });
    let ended_s = run.first_leg_ended_s.expect("the first leg ends");
    assert!(ended_s > 10.0, "{ended_s}");
    assert!(run.complete);
    assert!(run.missed.is_empty(), "{:?}", run.missed);
    assert!(run.failed.is_empty(), "{:?}", run.failed);
    assert!(give_up_causes(&run).is_empty());
}

#[test]
fn give_up_after_still_ends_a_leg_stopped_short_of_its_heading() {
    let stalled_s = turn_then_stop(Turn::blocked())
        .first_leg_ended_s
        .expect("the first leg ends");

    // a time limit shorter than the heading-stall window ends the leg first,
    // on its own cause
    let run = turn_then_stop(Turn {
        give_up_after_s: Some(1.0),
        ..Turn::blocked()
    });
    let ended_s = run.first_leg_ended_s.expect("the first leg ends");
    assert!((1.0..1.1).contains(&ended_s), "{ended_s}");
    assert!(run.complete);
    assert_eq!(run.failed, vec![0]);
    assert_eq!(
        give_up_causes(&run),
        vec![(0, tempo_core::auto_log::GiveUpCause::Timeout)]
    );

    // one that runs out on the tick the stall ends it wins the tie
    let run = turn_then_stop(Turn {
        give_up_after_s: Some(stalled_s),
        ..Turn::blocked()
    });
    assert_eq!(run.first_leg_ended_s, Some(stalled_s));
    assert_eq!(
        give_up_causes(&run),
        vec![(0, tempo_core::auto_log::GiveUpCause::Timeout)]
    );

    // one a tick longer leaves the heading stall to end it
    let run = turn_then_stop(Turn {
        give_up_after_s: Some(stalled_s + TICK_S),
        ..Turn::blocked()
    });
    assert_eq!(run.first_leg_ended_s, Some(stalled_s));
    gave_up_on_heading(&run);
}

#[test]
fn an_until_on_the_stall_tick_ends_the_leg_without_failing_it() {
    let stalled_s = turn_then_stop(Turn::blocked())
        .first_leg_ended_s
        .expect("the first leg ends");

    let run = turn_then_stop(Turn {
        until_from_s: Some(stalled_s),
        ..Turn::blocked()
    });
    assert_eq!(run.first_leg_ended_s, Some(stalled_s));
    assert!(run.complete);
    assert!(run.missed.is_empty(), "{:?}", run.missed);
    assert!(run.failed.is_empty(), "{:?}", run.failed);
    assert!(give_up_causes(&run).is_empty());

    let run = turn_then_stop(Turn {
        until_from_s: Some(stalled_s + TICK_S),
        ..Turn::blocked()
    });
    assert_eq!(run.first_leg_ended_s, Some(stalled_s));
    gave_up_on_heading(&run);
}

#[test]
fn a_hook_paced_leg_with_no_progress_gives_up_unless_its_give_up_time_comes_first() {
    // a hook-paced leg never completes on its reference clock, so the heading
    // stall does not judge it; its own progress watchdog does, once neither
    // its distance nor its heading has progressed for 2 s
    let run = turn_then_stop(Turn {
        hook_paced: true,
        budget_s: 8.0,
        ..Turn::blocked()
    });
    let ended_s = run.first_leg_ended_s.expect("the first leg ends");
    let rested_s = ended_s - run.last_turned_s;
    assert!(
        (2.0..2.2).contains(&rested_s),
        "the leg ended {rested_s:.2} s after the robot stopped turning"
    );
    gave_up_on_heading(&run);

    let run = turn_then_stop(Turn {
        hook_paced: true,
        give_up_after_s: Some(1.0),
        ..Turn::blocked()
    });
    let ended_s = run.first_leg_ended_s.expect("the first leg ends");
    assert!((1.0..1.1).contains(&ended_s), "{ended_s}");
    assert_eq!(
        give_up_causes(&run),
        vec![(0, tempo_core::auto_log::GiveUpCause::Timeout)]
    );
}

#[test]
fn a_short_composer_pose_keeps_driving_until_the_capped_final_turn_arrives() {
    let mut segment = leg(START.x_m + 0.01, START.y_m, true);
    segment.rotation_tolerance_rad = Some(0.01);
    segment
        .rotation
        .keyframes
        .push(tempo_core::rotation::RotationKeyframe {
            at_fraction: 1.0,
            angle_rad: std::f64::consts::FRAC_PI_2,
            max_turn_rate_rad_s: Some(0.2),
            max_turn_acceleration_rad_s2: None,
        });
    let mut rt = runtime(vec![segment]);
    let mut pose = START;
    let mut complete = false;
    for i in 0..1000 {
        let t = i as f64 * TICK_S;
        let cmd = loop {
            match rt.tick(pose, t, AutoTickInputs::default()) {
                AutoTick::Command(cmd) => break cmd,
                AutoTick::NeedsFreshInputs => continue,
            }
        };
        rt.notify_blocking_done(t);
        if rt.is_complete() {
            assert!(t >= std::f64::consts::FRAC_PI_2 / 0.2);
            assert!((pose.theta_rad - std::f64::consts::FRAC_PI_2).abs() <= 0.01);
            complete = true;
            break;
        }
        pose.x_m +=
            (cmd.vx_mps * pose.theta_rad.cos() - cmd.vy_mps * pose.theta_rad.sin()) * TICK_S;
        pose.y_m +=
            (cmd.vx_mps * pose.theta_rad.sin() + cmd.vy_mps * pose.theta_rad.cos()) * TICK_S;
        pose.theta_rad += cmd.omega_rad_ps * TICK_S;
    }
    assert!(complete, "short pose never completed its capped turn");
}

#[test]
fn differential_completes_without_waiting_for_ignored_rotation_keyframes() {
    heading_coupled_completes_without_waiting_for_ignored_rotation(FollowerKind::Differential);
}

fn heading_coupled_completes_without_waiting_for_ignored_rotation(kind: FollowerKind) {
    let mut segment = leg(START.x_m + 0.4, START.y_m, true);
    segment.follower_kind = kind;
    segment
        .rotation
        .keyframes
        .push(tempo_core::rotation::RotationKeyframe {
            at_fraction: 1.0,
            angle_rad: std::f64::consts::FRAC_PI_2,
            max_turn_rate_rad_s: None,
            max_turn_acceleration_rad_s2: None,
        });
    let mut rt = runtime(vec![segment]);
    let mut pose = START;
    for i in 0..500 {
        let t = i as f64 * TICK_S;
        let cmd = loop {
            match rt.tick(pose, t, AutoTickInputs::default()) {
                AutoTick::Command(cmd) => break cmd,
                AutoTick::NeedsFreshInputs => continue,
            }
        };
        rt.notify_blocking_done(t);
        if rt.is_complete() {
            assert!((pose.x_m - (START.x_m + 0.4)).abs() <= TOLERANCE_M);
            assert!((pose.y_m - START.y_m).abs() <= TOLERANCE_M);
            assert!(
                pose.theta_rad.abs() <= 0.05,
                "tank follower must face travel"
            );
            return;
        }
        pose.x_m +=
            (cmd.vx_mps * pose.theta_rad.cos() - cmd.vy_mps * pose.theta_rad.sin()) * TICK_S;
        pose.y_m +=
            (cmd.vx_mps * pose.theta_rad.sin() + cmd.vy_mps * pose.theta_rad.cos()) * TICK_S;
        pose.theta_rad += cmd.omega_rad_ps * TICK_S;
    }
    assert!((pose.x_m - (START.x_m + 0.4)).abs() <= TOLERANCE_M);
    panic!("tank follower reached {pose:?} but waited for its ignored rotation keyframe");
}

#[test]
fn a_live_aim_does_not_wait_for_the_overridden_static_arrival_heading() {
    let mut segment = leg(START.x_m + 0.4, START.y_m, true);
    segment
        .rotation
        .keyframes
        .push(tempo_core::rotation::RotationKeyframe {
            at_fraction: 1.0,
            angle_rad: std::f64::consts::FRAC_PI_2,
            max_turn_rate_rad_s: None,
            max_turn_acceleration_rad_s2: None,
        });
    segment.aims.push(tempo_core::auto_runtime::AutoAim {
        kind: tempo_core::auto_runtime::AimKind::Heading,
        angle_rad: 0.0,
        point: Point2d::new(0.0, 0.0),
        at_fraction: Some(0.0),
        until_fraction: None,
        condition: None,
        turn_rate_rad_s: None,
    });
    let mut rt = runtime(vec![segment]);
    let mut pose = START;
    for i in 0..500 {
        let t = i as f64 * TICK_S;
        loop {
            match rt.tick(pose, t, AutoTickInputs::default()) {
                AutoTick::Command(_) => break,
                AutoTick::NeedsFreshInputs => continue,
            }
        }
        rt.notify_blocking_done(t);
        if rt.is_complete() {
            return;
        }
        if let Some(expected) = rt.expected_pose(t) {
            pose = Pose2d::new(expected.x_m, expected.y_m, 0.0);
        }
    }
    panic!("live aim was held open by the overridden static yaw");
}

/// Replanning off and a wide arrival radius, so the trajectory clock is the
/// only thing that can end the leg and it CAN end it while the robot is still
/// outside its 0.05 m tolerance. That gap isolates the settle bound from the
/// re-route loop.
fn runtime_clock_only(segments: Vec<AutoSegment>) -> AutoRuntime {
    runtime_with(
        segments,
        ReplanSettings {
            enabled: false,
            tracking_error_threshold_m: 1.0,
            ..ReplanSettings::default()
        },
    )
}

fn runtime_with(segments: Vec<AutoSegment>, settings: ReplanSettings) -> AutoRuntime {
    runtime_configured(segments, settings, |_, _| {})
}

fn runtime_configured(
    segments: Vec<AutoSegment>,
    settings: ReplanSettings,
    configure: impl FnOnce(&mut AutoRuntimeConfig, &mut GamePack),
) -> AutoRuntime {
    let mut config = AutoRuntimeConfig {
        origin_alliance: Alliance::Blue,
        robot_radius_m: 0.46,
        obstacle_margin_m: 0.0,
        gains: FollowerGains::defaults(),
        settings,
        default_translation_tolerance_m: TOLERANCE_M,
        default_rotation_tolerance_rad: 0.05,
        preplan_ahead: 2,
        // the coaster's speed trails its command by about 0.2 s; the follower
        // leads its feedforward by the most it takes, 0.1 s. Tempo's commands
        // stay within the leg's limits, so feedback cannot make up a lag the
        // route leaves out.
        follower_latency_s: 0.1,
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
    let mut field = (*pack()).clone();
    configure(&mut config, &mut field);
    AutoRuntime::new(Arc::new(field), config, START, segments, Alliance::Blue)
}

/// a chassis with momentum. Commanded velocity arrives through a first-order
/// lag, so the robot is still rolling when a profile that ends at rest runs
/// out: it coasts past the target instead of stopping on it. Heading is held
/// at zero throughout these routes, so robot-frame speeds are field-frame.
struct Coaster {
    pose: Pose2d,
    vx_mps: f64,
    vy_mps: f64,
}

impl Coaster {
    /// ~0.2 s velocity time constant: enough momentum to overshoot by tens of
    /// centimetres at 4 m/s, which lands inside the ~0.7 m replan threshold and
    /// far outside the 0.05 m tolerance.
    const LAG: f64 = 0.10;

    fn new() -> Self {
        Coaster {
            pose: START,
            vx_mps: 0.0,
            vy_mps: 0.0,
        }
    }

    fn step(&mut self, cmd: ChassisSpeeds) {
        self.vx_mps += (cmd.vx_mps - self.vx_mps) * Self::LAG;
        self.vy_mps += (cmd.vy_mps - self.vy_mps) * Self::LAG;
        self.pose.x_m += self.vx_mps * TICK_S;
        self.pose.y_m += self.vy_mps * TICK_S;
    }
}

struct Outcome {
    final_error_m: f64,
    worst_error_m: f64,
    missed: Vec<u32>,
    complete: bool,
}

/// Drive the route to completion (or to `budget_s`) against a coaster, and
/// report where it finished relative to the last leg's target.
fn drive(rt: &mut AutoRuntime, goal: Point2d, budget_s: f64) -> Outcome {
    drive_paced(rt, goal, budget_s, |_, _, _| {})
}

/// [`drive`] with a hook that runs after every tick, for routes whose plan
/// lands on a real background thread. See [`await_head_upgrade`].
fn drive_paced(
    rt: &mut AutoRuntime,
    goal: Point2d,
    budget_s: f64,
    mut pace: impl FnMut(&mut AutoRuntime, Pose2d, f64),
) -> Outcome {
    let mut robot = Coaster::new();
    let mut t = 0.0;
    let mut worst = 0.0f64;
    let mut past_goal_seen = false;
    while t <= budget_s && !rt.is_complete() {
        let cmd = loop {
            match rt.tick(robot.pose, t, AutoTickInputs::default()) {
                AutoTick::Command(c) => break c,
                AutoTick::NeedsFreshInputs => continue,
            }
        };
        rt.notify_blocking_done(t);
        pace(rt, robot.pose, t);
        robot.step(cmd);
        let error = distance(robot.pose, goal);
        // only interested in how far past/short of the FINAL goal the route
        // ever got once it was in that neighbourhood; the start is trivially
        // far away.
        if error < 1.0 {
            past_goal_seen = true;
        }
        if past_goal_seen {
            worst = worst.max(error);
        }
        t += TICK_S;
    }
    Outcome {
        final_error_m: distance(robot.pose, goal),
        worst_error_m: worst,
        missed: rt.missed_segments().to_vec(),
        complete: rt.is_complete(),
    }
}

fn distance(pose: Pose2d, target: Point2d) -> f64 {
    ((pose.x_m - target.x_m).powi(2) + (pose.y_m - target.y_m).powi(2)).sqrt()
}

/// `CrossingStressTest.crossBumpLeft`: one leg, (2.60, 5.50) -> (8.00, 5.50),
/// crossing bumpLeft. On the clock exit alone this route coasts through to
/// `maxX = 9.698`, 1.698 m past its target.
#[test]
fn a_leg_that_coasts_past_its_target_drives_back_and_arrives() {
    let mut first = leg(8.00, 5.50, true);
    first.crossings = vec![crossing("bumpLeft")];
    let mut rt = runtime(vec![first]);

    let out = drive(&mut rt, Point2d::new(8.00, 5.50), 30.0);

    assert!(out.complete, "the route must end");
    // the plant reproduces the overshoot, so the arrival assertion below is
    // measuring a real recovery rather than a robot that never left tolerance.
    assert!(
        out.worst_error_m > 0.20,
        "the coaster must actually overshoot for this test to mean anything, \
         worst error was {:.3} m",
        out.worst_error_m
    );
    assert!(
        out.final_error_m < TOLERANCE_M,
        "the leg must drive back and arrive, not report done {:.3} m out",
        out.final_error_m
    );
    assert!(
        out.missed.is_empty(),
        "a leg that arrived must not be reported missed: {:?}",
        out.missed
    );
}

/// `CrossingStressTest.perLegScope`: (2.60, 5.50) -> (8.00, 5.50) crossing
/// bumpLeft, then on to (8.00, 2.50) with no crossing of its own. Every leg of
/// a multi-leg route has to hold to its own target, not only the last one.
#[test]
fn every_leg_of_the_per_leg_scope_route_reaches_its_own_target() {
    let mut first = leg(8.00, 5.50, true);
    first.crossings = vec![crossing("bumpLeft")];
    let second = leg(8.00, 2.50, false);
    let mut rt = runtime(vec![first, second]);

    let out = drive(&mut rt, Point2d::new(8.00, 2.50), 30.0);

    assert!(out.complete, "the route must end");
    assert!(
        out.final_error_m < TOLERANCE_M,
        "perLegScope finished {:.3} m from (8.00, 2.50)",
        out.final_error_m
    );
    assert!(
        out.missed.is_empty(),
        "neither leg should report a miss: {:?}",
        out.missed
    );
}

/// `CrossingStressTest.crossOnLastLegOfTwo`: (2.60, 5.50) -> (2.60, 7.00) ->
/// (8.00, 5.50) with the crossing on the LAST leg. The clock exit alone leaves
/// the robot 1.761 m out.
#[test]
fn the_crossing_on_the_last_leg_of_two_still_arrives() {
    let first = leg(2.60, 7.00, true);
    let mut second = leg(8.00, 5.50, false);
    second.crossings = vec![crossing("bumpLeft")];
    let mut rt = runtime(vec![first, second]);

    let out = drive(&mut rt, Point2d::new(8.00, 5.50), 30.0);

    assert!(out.complete, "the route must end");
    assert!(
        out.final_error_m < TOLERANCE_M,
        "crossOnLastLegOfTwo finished {:.3} m from (8.00, 5.50)",
        out.final_error_m
    );
    assert!(
        out.missed.is_empty(),
        "neither leg should report a miss: {:?}",
        out.missed
    );
}

/// a leg the robot tracks cleanly costs nothing. Driven twice, once with the
/// real 0.05 m tolerance and once with a tolerance so wide the arrival gate is
/// trivially satisfied, the two take exactly the same number of ticks.
#[test]
fn a_leg_that_tracks_its_profile_is_not_held_open() {
    /// a perfect follower: the robot IS the reference every tick. Returns the
    /// tick count the route took.
    fn run(tolerance_m: Option<f64>) -> usize {
        let mut only = leg(8.00, 5.50, true);
        only.translation_tolerance_m = tolerance_m;
        let mut rt = runtime(vec![only]);
        let mut pose = START;
        let mut t = 0.0;
        let mut ticks = 0usize;
        while t <= 30.0 && !rt.is_complete() {
            loop {
                match rt.tick(pose, t, AutoTickInputs::default()) {
                    AutoTick::Command(_) => break,
                    AutoTick::NeedsFreshInputs => continue,
                }
            }
            rt.notify_blocking_done(t);
            if let Some(p) = rt.expected_pose(t) {
                pose = p;
            }
            t += TICK_S;
            ticks += 1;
        }
        assert!(rt.is_complete(), "the route must end");
        assert!(
            rt.missed_segments().is_empty(),
            "a perfectly tracked leg reports nothing: {:?}",
            rt.missed_segments()
        );
        ticks
    }

    let gated = run(None);
    let ungated = run(Some(10.0));
    assert_eq!(
        gated, ungated,
        "a leg that tracks its profile must not pay settle time: {gated} ticks \
         gated on the real tolerance vs {ungated} with the gate satisfied"
    );
}

/// a robot that stops short of the target and cannot close the gap must not
/// hang the auto: the hold is bounded by progress, so the leg still ends, and
/// it reports the miss. 0.30 m out against a 0.05 m tolerance is inside the
/// ~0.7 m replan threshold, the window a clock-only exit treats as arrival.
#[test]
fn a_leg_that_stops_short_ends_on_the_settle_bound_and_reports_the_miss() {
    /// Follower that trails the reference by `lag_m` in +y forever.
    fn run(lag_m: f64) -> (bool, Vec<u32>, f64) {
        let mut rt = runtime_clock_only(vec![leg(8.00, 5.50, true)]);
        rt.set_log_mask(1 << tempo_core::auto_log::item::WARNINGS);
        let mut pose = START;
        let mut t = 0.0;
        while t <= 30.0 && !rt.is_complete() {
            loop {
                match rt.tick(pose, t, AutoTickInputs::default()) {
                    AutoTick::Command(_) => break,
                    AutoTick::NeedsFreshInputs => continue,
                }
            }
            rt.notify_blocking_done(t);
            if let Some(p) = rt.expected_pose(t) {
                pose = Pose2d {
                    y_m: p.y_m + lag_m,
                    ..p
                };
            }
            t += TICK_S;
        }
        assert!(rt.failed_segments().is_empty());
        let warnings = arrival_warnings(&mut rt);
        if lag_m == 0.0 {
            assert!(warnings.is_empty());
        } else {
            assert_eq!(warnings, ["[Tempo] leg 1 (target 8.00, 5.50) ended 0.30 m from its target, outside its 0.05 m arrival tolerance; the arrival is missed"]);
        }
        for i in 0..10 {
            rt.tick(pose, t + i as f64 * TICK_S, AutoTickInputs::default());
            rt.notify_blocking_done(t + i as f64 * TICK_S);
        }
        assert!(arrival_warnings(&mut rt).is_empty());
        (rt.is_complete(), rt.missed_segments().to_vec(), t)
    }

    let (arrived_complete, arrived_missed, arrived_s) = run(0.0);
    let (short_complete, short_missed, short_s) = run(0.30);

    assert!(arrived_complete && short_complete, "both routes must end");
    assert!(
        arrived_missed.is_empty(),
        "the on-target run is not a miss: {arrived_missed:?}"
    );
    assert_eq!(
        short_missed,
        vec![0],
        "a leg abandoned 0.30 m from a 0.05 m tolerance must say so"
    );
    // Bounded: the hold costs the no-improvement window and no more.
    let held_s = short_s - arrived_s;
    assert!(
        held_s > 0.5 && held_s < 1.5,
        "the settle hold must be bounded by the no-improvement window, was \
         {held_s:.2} s"
    );
}

/// a give-up time that runs out while the leg is settling short of its target
/// fails the leg like one that runs out mid-drive: the fail case starts with
/// the failure, which skips `runAfter`.
#[test]
fn a_give_up_time_that_expires_during_the_settle_starts_the_fail_case() {
    /// Follower that trails the reference by 0.30 m in +y forever.
    fn run(give_up_after_s: Option<f64>) -> (AutoRuntime, bool, f64) {
        let mut first = leg(8.00, 5.50, true);
        first.timeout_s = give_up_after_s;
        first.fail_case_label = Some("fallback".into());
        let mut rt = runtime_clock_only(vec![first]);
        let mut pose = START;
        let mut t = 0.0;
        let mut fail_case = false;
        while t <= 30.0 && !rt.is_complete() {
            loop {
                match rt.tick(pose, t, AutoTickInputs::default()) {
                    AutoTick::Command(_) => break,
                    AutoTick::NeedsFreshInputs => continue,
                }
            }
            rt.notify_blocking_done(t);
            fail_case |= rt.drain_fired().iter().any(|fired| {
                fired.segment == 0
                    && fired.kind == tempo_core::auto_runtime::AutoFiredKind::FailCase
            });
            if let Some(p) = rt.expected_pose(t) {
                pose = Pose2d {
                    y_m: p.y_m + 0.30,
                    ..p
                };
            }
            t += TICK_S;
        }
        (rt, fail_case, t)
    }

    // with no give-up time the settle hold ends the leg as a miss that did not
    // fail
    let (settled, settled_fail_case, settled_s) = run(None);
    assert!(settled.is_complete());
    assert_eq!(settled.missed_segments(), [0]);
    assert!(settled.failed_segments().is_empty());
    assert!(!settled_fail_case);

    // half a second before the settle hold would end is inside the hold
    let (gave_up, fail_case, gave_up_s) = run(Some(settled_s - 0.5));
    assert!(gave_up.is_complete());
    assert!(gave_up_s < settled_s, "{gave_up_s} against {settled_s}");
    assert_eq!(gave_up.failed_segments(), [0]);
    assert!(
        fail_case,
        "a leg that failed on its give-up time starts its fail case"
    );
}

/// a wedged robot is ended by the wrapper's stall watchdog. The settle
/// watchdog is not the escape on this path and does not swallow it.
#[test]
fn a_wedged_leg_is_still_ended_by_the_stall_watchdog() {
    let mut rt = runtime(vec![leg(8.00, 5.50, true)]);
    let mut t = 0.0;
    while t <= 3.0 && !rt.wedged() {
        loop {
            match rt.tick(START, t, AutoTickInputs::default()) {
                AutoTick::Command(_) => break,
                AutoTick::NeedsFreshInputs => continue,
            }
        }
        rt.notify_blocking_done(t);
        t += TICK_S;
    }
    assert!(rt.wedged(), "a robot that never moved is wedged");
    rt.notify_segment_failed(t);
    while t <= 6.0 && !rt.is_complete() {
        loop {
            match rt.tick(START, t, AutoTickInputs::default()) {
                AutoTick::Command(_) => break,
                AutoTick::NeedsFreshInputs => continue,
            }
        }
        rt.notify_blocking_done(t);
        t += TICK_S;
    }
    assert!(rt.is_complete(), "the watchdog must still end the auto");
    assert_eq!(rt.missed_segments(), &[0], "and it must report the miss");
}

/// an authored `.cross(id)` constrains where the robot goes, not only how the
/// planner routes. A robot sitting on the leg's target that never went through
/// the terrain has not finished the leg: neither the tolerance seam nor the
/// trajectory clock ends it, and when the settle bound does, the leg reports
/// the miss.
#[test]
fn a_leg_that_never_crossed_its_terrain_is_not_finished_by_sitting_on_the_target() {
    let mut only = leg(8.00, 5.50, true);
    only.crossings = vec![crossing("bumpLeft")];
    let mut rt = runtime_clock_only(vec![only]);

    // the robot teleports to the target on tick one and stays there: inside the
    // arrival tolerance from the start, never anywhere near bumpLeft.
    let parked = Pose2d {
        x_m: 8.00,
        y_m: 5.50,
        theta_rad: 0.0,
    };
    let mut t = 0.0;
    let mut driving_at = Vec::new();
    while t <= 10.0 && !rt.is_complete() {
        loop {
            match rt.tick(parked, t, AutoTickInputs::default()) {
                AutoTick::Command(_) => break,
                AutoTick::NeedsFreshInputs => continue,
            }
        }
        rt.notify_blocking_done(t);
        // what the wrapper does every tick the robot is inside its tolerance.
        rt.notify_segment_arrived_by_tolerance(t);
        if rt.phase() == AutoPhase::Driving {
            driving_at.push(t);
        }
        t += TICK_S;
    }

    assert!(
        rt.is_complete(),
        "the leg must still end - bounded, not hung"
    );
    assert_eq!(
        rt.missed_segments(),
        &[0],
        "a leg that never crossed the terrain it named must say so"
    );
    // the tolerance seam fired from tick one and was refused every time: the
    // leg stayed in DRIVING well past the point a bare tolerance arrival would
    // have ended it.
    let held_s = driving_at.last().copied().unwrap_or(0.0);
    assert!(
        held_s > 1.0,
        "the tolerance seam ended the leg at {held_s:.2} s despite the \
         untravelled crossing"
    );
}

/// hold the simulated clock still until the full-route plan has landed.
///
/// the upgrade is planned on a real thread doing real work, while this harness
/// runs a simulated 20 ms clock as fast as the CPU allows: the whole 40 s
/// budget is under a millisecond of wall time here, so the simulated robot can
/// burn its entire route waiting on a plan that takes a few hundred
/// microseconds. A real tick loop is paced by the roboRIO's 20 ms period,
/// inside which a whole plan finishes.
///
/// the wait keys on the observable state (`replan_stats`) rather than on the
/// wall clock. The product consumes the worker's result only inside a tick, so
/// this re-ticks at the same simulated instant (the repeat the
/// `NeedsFreshInputs` retry already makes), which costs the route no simulated
/// time. `advanced_leg_conformance::pace_the_compile` sizes the same hazard
/// the other way round, with a fixed pause per compiling tick.
///
/// the deadline is a hang guard, not a tolerance: past it the wait gives up
/// and the assertions report whatever happened.
fn await_head_upgrade(rt: &mut AutoRuntime, pose: Pose2d, t: f64) {
    const DEADLINE: std::time::Duration = std::time::Duration::from_secs(10);
    if rt.replan_stats().0 > 0 {
        return;
    }
    let started = std::time::Instant::now();
    while rt.replan_stats().0 == 0 && started.elapsed() < DEADLINE {
        std::thread::sleep(std::time::Duration::from_millis(1));
        loop {
            match rt.tick(pose, t, AutoTickInputs::default()) {
                AutoTick::Command(_) => break,
                AutoTick::NeedsFreshInputs => continue,
            }
        }
    }
}

/// Rate-limit the simulated clock to [`MAX_SIM_SPEEDUP`]x real time.
///
/// the head upgrade is not the only plan this route runs on a worker thread:
/// with `async_replan` on, so is every tracking-error replan the coaster's
/// overshoot triggers later. The harness can only observe that a replan has
/// *landed*, never that one is in flight, so those cannot be waited on the way
/// the upgrade can. The guard here is a rate limit instead: the simulated clock
/// may run fast, but not fast enough to outrun a worker.
///
/// at 10x, each simulated 20 ms tick is worth 2 ms of real time, several times
/// the sub-millisecond a full-route plan takes here, so a replan lands within
/// a tick or two of the one that triggered it, which is what a 50 Hz robot loop
/// sees. Ticks that are already slower than their budget (a loaded runner)
/// sleep for nothing: the limit only ever holds the simulation back.
///
/// without the limit the route still finishes, but through the settle band
/// rather than strict arrival: 0.052 m against the 0.05 m tolerance, once in
/// 256 runs at 128-way oversubscription.
fn hold_sim_to_real_time(started: std::time::Instant, sim_elapsed_s: f64) {
    const MAX_SIM_SPEEDUP: f64 = 10.0;
    let owed = std::time::Duration::from_secs_f64(sim_elapsed_s / MAX_SIM_SPEEDUP);
    if let Some(remaining) = owed.checked_sub(started.elapsed()) {
        std::thread::sleep(remaining);
    }
}

/// A progressive head trajectory ends at rest and lets a long route move on
/// tick one while the full route is planned. Settling at the head's endpoint
/// would stop that motion before the full plan is ready. `Replanner::is_complete`
/// measures against the full route's end position, so a head is never
/// `trajectory_done` and the settle watchdog never arms on one.
///
/// A 3-leg merged route whose straight-line chain is 14.4 m, well past
/// `HEAD_TRIGGER_M`, with async replan on so the head path is taken.
#[test]
fn a_progressive_head_route_still_arrives_at_its_real_end() {
    let settings = ReplanSettings {
        async_replan: true,
        ..ReplanSettings::default()
    };
    let segments = vec![
        leg(7.60, 5.50, true),
        leg(7.60, 2.50, false),
        leg(2.60, 2.50, false),
    ];
    let mut rt = runtime_with(segments, settings);

    // This is the only route in the file that plans on a background thread.
    // Pace its simulated time against elapsed real time while planning runs.
    let started = std::time::Instant::now();
    let out = drive_paced(&mut rt, Point2d::new(2.60, 2.50), 40.0, |rt, pose, t| {
        await_head_upgrade(rt, pose, t);
        hold_sim_to_real_time(started, t);
    });

    // without the upgrade the route drives the 3 m head, parks at rest and
    // never reaches its real end, which would make the assertions below
    // measure the head instead of the route.
    let (replans, _, failed) = rt.replan_stats();
    assert!(
        replans >= 1 && !failed,
        "the full-route plan never landed ({replans} replans, failed={failed}) \
         - the route below was never upgraded off its head"
    );
    assert!(out.complete, "the long route must end");
    assert!(
        out.final_error_m < TOLERANCE_M,
        "the head-planned route finished {:.3} m from its real end",
        out.final_error_m
    );
    assert!(
        out.missed.is_empty(),
        "no leg of a head-planned route should report a miss: {:?}",
        out.missed
    );
}

/// Settling inside the slack band counts as arrived. 0.08 m out against a
/// 0.05 m tolerance is outside strict arrival but inside `SETTLE_ARRIVED_SLACK`
/// (2x), so the settle ending is not recorded as a miss. The 0.30 m run above
/// stays a miss, pinning the band's outer edge.
#[test]
fn a_leg_that_settles_inside_the_slack_band_counts_as_arrived() {
    let mut rt = runtime_clock_only(vec![leg(8.00, 5.50, true)]);
    rt.set_log_mask(1 << tempo_core::auto_log::item::WARNINGS);
    let mut pose = START;
    let mut t = 0.0;
    while t <= 30.0 && !rt.is_complete() {
        loop {
            match rt.tick(pose, t, AutoTickInputs::default()) {
                AutoTick::Command(_) => break,
                AutoTick::NeedsFreshInputs => continue,
            }
        }
        rt.notify_blocking_done(t);
        if let Some(p) = rt.expected_pose(t) {
            pose = Pose2d {
                y_m: p.y_m + 0.08,
                ..p
            };
        }
        t += TICK_S;
    }
    assert!(rt.is_complete(), "the settle bound must still end the leg");
    assert!(arrival_warnings(&mut rt).is_empty());
    assert!(
        rt.missed_segments().is_empty(),
        "settled within the slack band is an arrival, not a miss: {:?}",
        rt.missed_segments()
    );
}

#[derive(Clone, Copy, Debug)]
enum FailureWarning {
    Translation,
    SecondLegTranslation,
    Stranded,
    DrivingTimeout,
    HandoffTimeout,
    DrivingTimeoutWithoutPose,
    HandoffTimeoutWithoutPose,
}

fn failure_warning_run(cause: FailureWarning, warmup: bool) -> Vec<String> {
    use tempo_core::auto_log::{item, LogEvent, WarningCode};
    let mut segment = leg(8.00, 5.50, true);
    let timeout = !matches!(
        cause,
        FailureWarning::Translation
            | FailureWarning::SecondLegTranslation
            | FailureWarning::Stranded
    );
    if timeout {
        segment.timeout_s = Some(0.50);
    }
    if matches!(
        cause,
        FailureWarning::HandoffTimeout | FailureWarning::HandoffTimeoutWithoutPose
    ) {
        segment.arrive_with = Some(tempo_core::auto_runtime::ArriveWith {
            at_fraction: Some(0.0),
        });
    }
    let failed_leg = usize::from(matches!(cause, FailureWarning::SecondLegTranslation));
    let segments = if failed_leg == 1 {
        segment.junction_from_previous = Some(AutoJunction::Stop);
        vec![leg(START.x_m, START.y_m, true), segment]
    } else {
        vec![segment]
    };
    let mut rt = runtime_configured(segments, ReplanSettings::default(), |config, field| {
        config.warmup = warmup;
        if matches!(cause, FailureWarning::Stranded) {
            field.obstacles.push(tempo_core::field::Obstacle {
                id: "box".into(),
                shape: tempo_core::field::Shape::Rectangle {
                    min: Point2d::new(5.0, 1.0),
                    max: Point2d::new(7.0, 2.5),
                },
                alliance: Alliance::Neutral,
                note: None,
            });
        }
    });
    rt.set_log_mask(1 << item::WARNINGS);
    let mut handed_off = false;
    let mut replan_failed = false;
    for i in 0..300 {
        let t = i as f64 * TICK_S;
        let pose = if i >= 5 {
            match cause {
                FailureWarning::Stranded => Pose2d::new(6.00, 1.75, 0.0),
                FailureWarning::DrivingTimeoutWithoutPose
                | FailureWarning::HandoffTimeoutWithoutPose => {
                    Pose2d::new(f64::NAN, f64::NAN, f64::NAN)
                }
                _ => START,
            }
        } else {
            START
        };
        loop {
            match rt.tick(pose, t, AutoTickInputs::default()) {
                AutoTick::Command(_) => break,
                AutoTick::NeedsFreshInputs => continue,
            }
        }
        handed_off |= rt.phase() == AutoPhase::HandedOff;
        replan_failed |= rt.replan_stats().2;

        if rt.wedged() {
            rt.notify_segment_failed(t);
            rt.notify_segment_failed(t);
        }
        rt.notify_blocking_done(t);
    }
    assert!(rt.is_complete(), "{cause:?}");
    assert_eq!(rt.failed_segments(), [failed_leg as u32], "{cause:?}");
    if matches!(cause, FailureWarning::Stranded) {
        assert!(replan_failed, "the replan failed");
    }
    if matches!(
        cause,
        FailureWarning::HandoffTimeout | FailureWarning::HandoffTimeoutWithoutPose
    ) {
        assert!(handed_off, "the command was running when its leg timed out");
    }
    let log = rt.log_events();
    std::iter::from_fn(|| log.pop())
        .filter_map(|event| match event {
            LogEvent::Warning {
                code: WarningCode::LegGaveUp,
                text,
            } => Some(text),
            _ => None,
        })
        .collect()
}

fn assert_failure_warning(cause: FailureWarning, expected: &str) {
    assert_eq!(failure_warning_run(cause, false), [expected]);
    assert!(failure_warning_run(cause, true).is_empty());
}

#[test]
fn a_translation_stall_warns_once_and_a_warm_up_is_quiet() {
    assert_failure_warning(
        FailureWarning::Translation,
        "[Tempo] leg 1 (target 8.00, 5.50) stalled 5.40 m from its target: commanded above 0.15 m/s with no more than 5 cm of progress along or toward the path for 0.75 s; the leg failed",
    );
}

#[test]
fn a_stranded_stall_warns_once_and_a_warm_up_is_quiet() {
    assert_failure_warning(
        FailureWarning::Stranded,
        "[Tempo] leg 1 (target 8.00, 5.50) stopped 4.25 m from its target with no path for 0.75 s after a failed replan; the leg failed",
    );
}

#[test]
fn a_driving_timeout_warns_once_and_a_warm_up_is_quiet() {
    assert_failure_warning(
        FailureWarning::DrivingTimeout,
        "[Tempo] leg 1 (target 8.00, 5.50) gave up after 0.50 s, 5.40 m from its target; the leg failed",
    );
}

#[test]
fn a_handoff_timeout_warns_once_and_a_warm_up_is_quiet() {
    assert_failure_warning(
        FailureWarning::HandoffTimeout,
        "[Tempo] leg 1 (target 8.00, 5.50) gave up after 0.50 s while its arriveWith command was running, 5.40 m from its target; the leg failed",
    );
}

#[test]
fn a_driving_timeout_without_pose_warns_once_and_a_warm_up_is_quiet() {
    assert_failure_warning(
        FailureWarning::DrivingTimeoutWithoutPose,
        "[Tempo] leg 1 (target 8.00, 5.50) gave up after 0.50 s with no current pose; the leg failed",
    );
}

#[test]
fn a_handoff_timeout_without_pose_warns_once_and_a_warm_up_is_quiet() {
    assert_failure_warning(
        FailureWarning::HandoffTimeoutWithoutPose,
        "[Tempo] leg 1 (target 8.00, 5.50) gave up after 0.50 s while its arriveWith command was running with no current pose; the leg failed",
    );
}

#[test]
fn a_stalled_second_leg_uses_its_drive_order_number() {
    assert_failure_warning(
        FailureWarning::SecondLegTranslation,
        "[Tempo] leg 2 (target 8.00, 5.50) stalled 5.40 m from its target: commanded above 0.15 m/s with no more than 5 cm of progress along or toward the path for 0.75 s; the leg failed",
    );
}

fn arrival_warnings(rt: &mut AutoRuntime) -> Vec<String> {
    use tempo_core::auto_log::{LogEvent, WarningCode};
    std::iter::from_fn(|| rt.log_events().pop())
        .filter_map(|event| match event {
            LogEvent::Warning {
                code: WarningCode::Arrival,
                text,
            } => Some(text),
            _ => None,
        })
        .collect()
}
