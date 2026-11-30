//! Every command an auto returns obeys the limits of the leg it drives.
//!
//! The routes run on the 2026 competition robot's config (Kraken X60 FOC
//! swerve at 6.03:1 on 2 in wheels, modules 10.625 in from center, 60.6 kg,
//! 20 ms follower latency) with the default chassis caps the bindings derive
//! for it: 12.618 rad/s and 32.501 rad/s^2 (`defaultAngularLimits.json`).
//! Each runs on a drivetrain that does exactly what it was told one loop
//! earlier, or one that is held still, shoved, started off its start or
//! slowed by a first-order lag, and every tick's field command
//! (`AutoRuntime::last_field_command`) is checked against the active leg's
//! limits (`AutoRuntime::leg_output_limits`) and the command before it:
//!
//! - speed at most the velocity limit, or no faster than the command before;
//! - the step from the command before inside the ellipse of half-axes
//!   `a dt` along the mean velocity and `c dt` across it;
//! - turn rate at most the angular velocity limit, changing by at most the
//!   angular acceleration limit times `dt`.
//!
//! Bounds compare to a relative 1e-9.

#![allow(clippy::disallowed_methods)]

use std::sync::Arc;

use serde_json::{json, Value};
use tempo_core::auto_runtime::{route_from_json, AutoPhase, AutoRuntime, AutoTick, AutoTickInputs};
use tempo_core::field::{parse_game_pack, wrap_pi, Alliance, Pose2d};
use tempo_core::follower::{ChassisSpeeds, FollowerKind};
use tempo_core::output_limit::FieldCommand;
use tempo_core::portable_math::PortableMath;

const DT: f64 = 0.02;
const DEFAULT_OMEGA: f64 = 12.618112537691239;
const DEFAULT_ALPHA: f64 = 32.50098555530304;
const ROUTE_LIMITS: [f64; 3] = [2.0, 6.0, 8.0];
const HALF: [f64; 3] = [2.40792, 5.295386206678396, 9.81];
const FULL: [f64; 3] = [4.81584, 10.590772413356792, 19.62];
const HUB_START: [f64; 3] = [3.58, 4.03, 0.0];

/// a leg: its target, its end heading (none to keep the start's) and junction.
struct Leg {
    target: [f64; 2],
    heading: Option<f64>,
    stop: bool,
}

fn leg(x: f64, y: f64, heading: Option<f64>, stop: bool) -> Leg {
    Leg {
        target: [x, y],
        heading,
        stop,
    }
}

fn route(start: [f64; 3], legs: &[Leg], limits: [f64; 3], angular: Option<[f64; 2]>) -> String {
    let mut heading = start[2];
    let segments: Vec<Value> = legs
        .iter()
        .enumerate()
        .map(|(index, leg)| {
            let mut constraints = vec![limits[0], limits[1], limits[2], 0.0, 0.0, 0.0];
            if let Some([omega, alpha]) = angular {
                constraints.extend([omega, alpha]);
            }
            let keyframes = leg.heading.map_or(json!([]), |end| json!([[1.0, end, null]]));
            let mut segment = json!({
                "target": leg.target,
                "constraints": constraints,
                "rotation": {"startHeadingRad": heading, "faceTravel": false, "keyframes": keyframes},
                "runBefore": [], "runDuring": [], "runAfter": [], "triggers": [],
                "hasUntil": false, "followBase": "TRAJECTORY", "followScalar": 0.0,
                "curveStyle": "SMOOTH",
            });
            if leg.stop && index > 0 {
                segment["junction"] = json!({"type": "stop"});
            }
            heading = leg.heading.unwrap_or(heading);
            segment
        })
        .collect();
    json!({
        "schema": "tempo.sequencing-route/v1",
        "route": "runtime",
        "startPose": start,
        "originAlliance": "BLUE",
        "config": {
            "robotRadiusM": 0.6151639314036543,
            "obstacleMarginM": 0.1,
            "gains": [8.0, 0.0, 0.0, 6.0, 0.0, 0.0],
            "replan": {"enabled": true, "trackingErrorThresholdM": 0.24606557256146175,
                "minIntervalS": 0.1, "blendDurationS": 0.25, "asyncReplan": false},
            "translationTolM": 0.05,
            "rotationTolRad": 0.05235987755982989,
            "preplanAhead": 2,
            "maxAngularVelocityRadS": DEFAULT_OMEGA,
            "outputAngularAccelerationRadS2": DEFAULT_ALPHA,
            "followerLatencyS": 0.02,
            "footprint": [[0.4318, -0.43815], [0.4318, 0.43815], [-0.4191, 0.43815],
                [-0.4191, -0.43815]],
            "footprintPlainCircle": false,
            "planningMode": "replay",
        },
        "avoidZoneMask": "0",
        "segments": segments,
    })
    .to_string()
}

fn with_arrive_with(json: &str, leg: usize, at_fraction: f64) -> String {
    let mut value: Value = serde_json::from_str(json).unwrap();
    value["segments"][leg]["arriveWith"] = json!({"atFraction": at_fraction});
    value.to_string()
}

fn box_route(limits: [f64; 3], angular: Option<[f64; 2]>) -> String {
    use std::f64::consts::{FRAC_PI_2, PI};
    route(
        HUB_START,
        &[
            leg(3.0, 4.03, Some(0.0), true),
            leg(3.0, 5.0, Some(FRAC_PI_2), true),
            leg(2.4, 5.0, Some(PI), true),
            leg(2.4, 4.03, Some(-FRAC_PI_2), true),
            leg(3.3, 4.03, Some(0.0), true),
        ],
        limits,
        angular,
    )
}

fn loop_route(limits: [f64; 3]) -> String {
    route(
        HUB_START,
        &[
            leg(2.9, 4.2, None, false),
            leg(2.5, 4.9, None, false),
            leg(3.1, 5.1, None, false),
            leg(3.3, 4.03, Some(0.0), false),
        ],
        limits,
        None,
    )
}

fn long_route(limits: [f64; 3]) -> String {
    route(
        [2.0, 1.0, 0.0],
        &[leg(2.0, 7.0, Some(std::f64::consts::FRAC_PI_2), true)],
        limits,
        None,
    )
}

/// what the drivetrain does with a field command over one loop
#[derive(Clone, Copy)]
enum Drivetrain {
    /// moves as commanded, one loop after the command
    Exact,
    /// as `Exact`, but stands still over these ticks
    Held(usize, usize),
    /// as `Exact`, but is pushed by this much after this tick
    Shoved(usize, f64, f64),
    /// as `Exact`, but is turned by this much after this tick
    Turned(usize, f64),
    /// velocity follows the command with this time constant, within this
    /// acceleration
    Lagged(f64, f64),
}

struct Plant {
    kind: Drivetrain,
    pose: Pose2d,
    velocity: [f64; 3],
}

impl Plant {
    /// one loop with the robot keeping its motion, as a command the route
    /// does not send drives it
    fn coast(&mut self) {
        self.pose = Pose2d {
            x_m: self.pose.x_m + self.velocity[0] * DT,
            y_m: self.pose.y_m + self.velocity[1] * DT,
            theta_rad: self.pose.theta_rad + self.velocity[2] * DT,
        };
    }

    fn step(&mut self, tick: usize, command: FieldCommand) {
        let before = self.pose;
        if let Drivetrain::Lagged(tau, cap) = self.kind {
            let k = 1.0 - (-DT / tau).exp();
            let (mut dx, mut dy) = (
                (command.vx_mps - self.velocity[0]) * k,
                (command.vy_mps - self.velocity[1]) * k,
            );
            let step = dx.hypot_p(dy);
            if step > cap * DT {
                dx *= cap * DT / step;
                dy *= cap * DT / step;
            }
            self.velocity[0] += dx;
            self.velocity[1] += dy;
            self.velocity[2] += (command.omega_rad_s - self.velocity[2]) * k;
        }
        self.pose = Pose2d {
            x_m: before.x_m + self.velocity[0] * DT,
            y_m: before.y_m + self.velocity[1] * DT,
            theta_rad: before.theta_rad + self.velocity[2] * DT,
        };
        match self.kind {
            Drivetrain::Held(from, to) if tick >= from && tick < to => self.pose = before,
            Drivetrain::Shoved(at, dx, dy) if tick == at => {
                self.pose.x_m += dx;
                self.pose.y_m += dy;
            }
            Drivetrain::Turned(at, angle) if tick == at => self.pose.theta_rad += angle,
            _ => {}
        }
        if !matches!(self.kind, Drivetrain::Lagged(..)) {
            self.velocity = [command.vx_mps, command.vy_mps, command.omega_rad_s];
        }
    }
}

/// the worst use of each bound over a run, as a share of the bound
#[derive(Debug, Default, Clone, Copy)]
struct Usage {
    speed: f64,
    ellipse: f64,
    omega: f64,
    alpha: f64,
    wheel: f64,
    max_heading: f64,
    handed_off_ticks: usize,
    moving_after_handoff: usize,
    ticks: usize,
    end_s: f64,
    final_pose: Option<Pose2d>,
    complete: bool,
}

/// a host's handling of a phase: blocking work done at once, an `arriveWith`
/// command that ends `handoff_s` after it starts
fn run(json: &str, drivetrain: Drivetrain, handoff_s: f64) -> (AutoRuntime, Usage) {
    run_with(json, drivetrain, handoff_s, false, None)
}

/// [`run`] with an `arriveWith` command that keeps the robot's motion while
/// it runs and, when `host_stops`, stops the robot as it ends
fn run_with(
    json: &str,
    drivetrain: Drivetrain,
    handoff_s: f64,
    host_stops: bool,
    pack_toml: Option<&str>,
) -> (AutoRuntime, Usage) {
    let (config, start, segments) = route_from_json(json).expect("route parses");
    let toml = match pack_toml {
        Some(toml) => toml.to_owned(),
        None => std::fs::read_to_string(concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/../../assets/fields/rebuilt-2026.toml"
        ))
        .unwrap(),
    };
    let pack = Arc::new(parse_game_pack(&toml).unwrap());
    let half_track = segments
        .first()
        .filter(|segment| matches!(segment.follower_kind, FollowerKind::Differential))
        .map(|segment| 0.5 * segment.follow_track_m);
    let tolerance = config.default_translation_tolerance_m;
    let rotation_tolerance = config.default_rotation_tolerance_rad;
    let mut runtime = AutoRuntime::new(pack, config, start, segments, Alliance::Blue);
    let mut plant = Plant {
        kind: drivetrain,
        pose: runtime.runtime_start_pose(),
        velocity: [0.0; 3],
    };
    let mut usage = Usage::default();
    let mut previous = FieldCommand::default();
    let mut handed_off_at = None;
    let mut t = 0.0;
    let mut tick = 0;
    while t <= 20.0 && !runtime.is_complete() {
        let pose = plant.pose;
        // the drivetrain reports its motion, robot-relative
        let (sin_p, cos_p) = pose.theta_rad.sin_cos();
        runtime.set_measured_motion(ChassisSpeeds {
            vx_mps: plant.velocity[0] * cos_p + plant.velocity[1] * sin_p,
            vy_mps: -plant.velocity[0] * sin_p + plant.velocity[1] * cos_p,
            omega_rad_ps: plant.velocity[2],
        });
        loop {
            match runtime.tick(pose, t, AutoTickInputs::default()) {
                AutoTick::Command(_) => break,
                AutoTick::NeedsFreshInputs => continue,
            }
        }
        if runtime.phase() == AutoPhase::HandedOff {
            // the arriveWith command drives, and the route sends nothing: it
            // keeps the robot's motion here
            assert_eq!(runtime.last_field_command(), FieldCommand::default());
            let since = *handed_off_at.get_or_insert(t);
            if t - since >= handoff_s {
                runtime.notify_handoff_done(t);
                if host_stops {
                    plant.velocity = [0.0; 3];
                }
            }
            runtime.drain_fired();
            usage.handed_off_ticks += 1;
            previous = FieldCommand {
                vx_mps: plant.velocity[0],
                vy_mps: plant.velocity[1],
                omega_rad_s: plant.velocity[2],
            };
            plant.coast();
            t += DT;
            tick += 1;
            continue;
        }
        if handed_off_at.is_some() {
            let command = runtime.last_field_command();
            if command.vx_mps.hypot_p(command.vy_mps) > 1e-12 {
                usage.moving_after_handoff += 1;
            }
        }
        let command = runtime.last_field_command();
        let index = runtime
            .current_segment_index()
            .min(runtime.segment_count() - 1);
        let limits = runtime.leg_output_limits(index).expect("a leg's limits");
        let what = format!(
            "tick {tick} (t = {t:.2} s, leg {index}, {:?})",
            runtime.phase()
        );

        let speed = command.vx_mps.hypot_p(command.vy_mps);
        let before = previous.vx_mps.hypot_p(previous.vy_mps);
        assert!(
            speed <= limits.max_speed_mps * (1.0 + 1e-9) || speed <= before * (1.0 + 1e-9),
            "{what}: speed {speed} over {} from {before}",
            limits.max_speed_mps
        );
        usage.speed = usage.speed.max(speed / limits.max_speed_mps);

        let (dx, dy) = (
            command.vx_mps - previous.vx_mps,
            command.vy_mps - previous.vy_mps,
        );
        let (mx, my) = (
            command.vx_mps + previous.vx_mps,
            command.vy_mps + previous.vy_mps,
        );
        let mean = mx.hypot_p(my);
        let (along, across) = if mean > 1e-12 {
            ((dx * mx + dy * my) / mean, (-dx * my + dy * mx) / mean)
        } else {
            (dx.hypot_p(dy), 0.0)
        };
        let load = (along / (limits.max_acceleration_mps2 * DT))
            .hypot_p(across / (limits.max_centripetal_mps2 * DT));
        assert!(
            load <= 1.0 + 1e-9,
            "{what}: step ({dx}, {dy}) loads the acceleration ellipse to {load}"
        );
        usage.ellipse = usage.ellipse.max(load);

        let omega = command.omega_rad_s.abs();
        assert!(
            omega <= limits.max_angular_velocity_rad_s * (1.0 + 1e-9)
                || omega <= previous.omega_rad_s.abs() * (1.0 + 1e-9),
            "{what}: turn rate {omega} over {}",
            limits.max_angular_velocity_rad_s
        );
        usage.omega = usage.omega.max(omega / limits.max_angular_velocity_rad_s);
        let alpha = (command.omega_rad_s - previous.omega_rad_s).abs() / DT;
        assert!(
            alpha <= limits.max_angular_acceleration_rad_s2 * (1.0 + 1e-9) + 1e-9,
            "{what}: turn rate changes at {alpha} rad/s^2 over {}",
            limits.max_angular_acceleration_rad_s2
        );
        usage.alpha = usage
            .alpha
            .max(alpha / limits.max_angular_acceleration_rad_s2);

        // a differential drive's wheels, `v +- w b / 2`
        if let Some(half_track) = half_track {
            let ahead = |c: FieldCommand| {
                let norm = c.vx_mps.hypot_p(c.vy_mps);
                if norm <= 1e-12 {
                    0.0
                } else {
                    let along = c.vx_mps * pose.theta_rad.cos() + c.vy_mps * pose.theta_rad.sin();
                    norm.copysign(along)
                }
            };
            let v = ahead(command);
            let wheel = v.abs() + command.omega_rad_s.abs() * half_track;
            assert!(
                wheel <= limits.max_speed_mps * (1.0 + 1e-9),
                "{what}: a wheel at {wheel} m/s"
            );
            usage.wheel = usage.wheel.max(wheel / limits.max_speed_mps);
        }

        match runtime.phase() {
            AutoPhase::PreBlocking | AutoPhase::PostBlocking => runtime.notify_blocking_done(t),
            AutoPhase::Driving => {
                if let Some(target) = runtime.current_segment_target() {
                    let heading_ok = runtime.current_target_heading_rad().map_or(true, |h| {
                        wrap_pi(pose.theta_rad - h).abs() <= rotation_tolerance
                    });
                    if (pose.x_m - target.x_m).hypot_p(pose.y_m - target.y_m) <= tolerance
                        && heading_ok
                    {
                        runtime.notify_segment_arrived_by_tolerance(t);
                    }
                }
            }
            _ => {}
        }
        runtime.drain_fired();
        previous = command;
        plant.step(tick, command);
        usage.max_heading = usage.max_heading.max(plant.pose.theta_rad);
        t += DT;
        tick += 1;
    }
    usage.ticks = tick;
    usage.end_s = t;
    usage.final_pose = Some(plant.pose);
    usage.complete = runtime.is_complete();
    (runtime, usage)
}

/// where a route may end: within the 5 cm arrival tolerance, plus the
/// coast of a lagged drivetrain the 20 ms follower latency does not model,
/// which runs on past the arrival
fn end_tolerance(drivetrain: Drivetrain) -> f64 {
    match drivetrain {
        Drivetrain::Lagged(..) => 0.1,
        _ => 0.06,
    }
}

fn assert_ends_at(usage: &Usage, x: f64, y: f64, tolerance: f64) {
    assert!(usage.complete, "the route never completed: {usage:?}");
    let pose = usage.final_pose.unwrap();
    let miss = (pose.x_m - x).hypot_p(pose.y_m - y);
    assert!(
        miss <= tolerance,
        "ended {miss} m from ({x}, {y}): {usage:?}"
    );
}

#[test]
fn a_box_of_stops_stays_within_its_limits() {
    for (name, drivetrain) in [
        ("exact", Drivetrain::Exact),
        ("held 0.6-1.0 s", Drivetrain::Held(30, 50)),
        ("lagged", Drivetrain::Lagged(0.08, 12.0)),
    ] {
        let (_, usage) = run(&box_route(ROUTE_LIMITS, None), drivetrain, 0.0);
        assert_ends_at(&usage, 3.3, 4.03, end_tolerance(drivetrain));
        println!("box (2, 6, 8) {name}: {usage:?}");
    }
    let (_, usage) = run(
        &box_route(ROUTE_LIMITS, Some([3.0, 6.0])),
        Drivetrain::Exact,
        0.0,
    );
    assert_ends_at(&usage, 3.3, 4.03, 0.06);
    assert!(
        usage.alpha > 0.5,
        "the stated 6 rad/s^2 was never approached: {usage:?}"
    );
    let (_, usage) = run(
        &box_route(ROUTE_LIMITS, Some([3.0, 6.0])),
        Drivetrain::Held(30, 50),
        0.0,
    );
    assert_ends_at(&usage, 3.3, 4.03, 0.06);
}

#[test]
fn a_flowing_loop_at_half_speed_stays_within_its_limits() {
    let (_, usage) = run(&loop_route(HALF), Drivetrain::Exact, 0.0);
    assert_ends_at(&usage, 3.3, 4.03, 0.06);
    assert!(usage.ellipse > 0.5, "the loop never accelerated: {usage:?}");
}

#[test]
fn a_long_drive_stays_within_its_limits_through_disturbances() {
    for (name, drivetrain) in [
        ("exact", Drivetrain::Exact),
        ("held at enable", Drivetrain::Held(0, 50)),
        ("held 1-2 s", Drivetrain::Held(50, 100)),
        ("held 1-1.3 s", Drivetrain::Held(50, 65)),
        ("stalled 1-4 s", Drivetrain::Held(50, 200)),
        (
            "shoved 0.5 m across (replan)",
            Drivetrain::Shoved(50, 0.5, 0.0),
        ),
        (
            "shoved 1 m across (relocalize)",
            Drivetrain::Shoved(50, 1.0, 0.0),
        ),
        ("shoved 0.4 m back", Drivetrain::Shoved(50, 0.0, -0.4)),
        ("started 0.3 m off", Drivetrain::Shoved(0, 0.3, 0.0)),
        ("lagged", Drivetrain::Lagged(0.08, 12.0)),
    ] {
        let (_, usage) = run(&long_route(ROUTE_LIMITS), drivetrain, 0.0);
        assert_ends_at(&usage, 2.0, 7.0, end_tolerance(drivetrain));
        assert!(
            usage.speed > 0.99,
            "{name} never reached its speed: {usage:?}"
        );
        println!("long (2, 6, 8) {name}: {usage:?}");
    }
    let (_, usage) = run(&long_route(FULL), Drivetrain::Exact, 0.0);
    assert_ends_at(&usage, 2.0, 7.0, 0.06);
}

#[test]
fn a_heading_knocked_off_turns_back_within_the_angular_limits() {
    // heading feedback on a 2.5 rad error asks for 15 rad/s against the stated
    // 3, and a turn back at 6 rad/s^2 would pass 3 rad/s by halfway
    let json = route(
        [2.0, 1.0, 0.0],
        &[leg(2.0, 7.0, Some(0.0), true)],
        ROUTE_LIMITS,
        Some([3.0, 6.0]),
    );
    let (_, usage) = run(&json, Drivetrain::Turned(40, 2.5), 0.0);
    assert_ends_at(&usage, 2.0, 7.0, 0.06);
    assert!(
        usage.omega > 0.99,
        "the turn back never reached 3 rad/s: {usage:?}"
    );
}

#[test]
fn an_arrive_with_hand_off_ends_the_route_from_the_robots_motion() {
    // the hand-off at 70% catches the robot at speed and the arriveWith
    // command drives from there. One that stops the robot leaves the route
    // nothing to send; one that leaves it moving has the route slow it
    // within the leg's limits (checked every tick by `run`)
    let json = with_arrive_with(&long_route(ROUTE_LIMITS), 0, 0.7);
    for handoff_s in [0.02, 0.5] {
        let (_, usage) = run_with(&json, Drivetrain::Exact, handoff_s, true, None);
        assert!(usage.complete, "{usage:?}");
        assert!(usage.handed_off_ticks >= 1, "{usage:?}");
        assert_eq!(usage.moving_after_handoff, 0, "{usage:?}");
        let (_, usage) = run_with(&json, Drivetrain::Exact, handoff_s, false, None);
        assert!(usage.complete, "{usage:?}");
        assert!(usage.moving_after_handoff > 0, "{usage:?}");
    }
}

#[test]
fn a_leg_after_a_hand_off_starts_from_the_robots_motion() {
    // the first leg hands off at speed and its command ends one loop later
    // with the robot still moving; the second leg's commands step from that
    // motion within its limits (checked every tick by `run`)
    let json = route(
        [2.0, 1.0, 0.0],
        &[leg(2.0, 4.0, None, true), leg(2.0, 7.0, None, true)],
        ROUTE_LIMITS,
        None,
    );
    let json = with_arrive_with(&json, 0, 0.6);
    let (_, usage) = run(&json, Drivetrain::Exact, 0.02);
    assert!(usage.handed_off_ticks >= 1, "{usage:?}");
    assert_ends_at(&usage, 2.0, 7.0, 0.06);
}

#[test]
fn a_route_started_on_a_moving_robot_slows_it_within_the_limits() {
    // the robot is still moving 1.5 m/s across the field when the route
    // starts; the first command steps from that motion, not from rest
    let json = long_route(ROUTE_LIMITS);
    let (config, start, segments) = route_from_json(&json).unwrap();
    let toml = std::fs::read_to_string(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../assets/fields/rebuilt-2026.toml"
    ))
    .unwrap();
    let pack = Arc::new(parse_game_pack(&toml).unwrap());
    let mut runtime = AutoRuntime::new(pack, config, start, segments, Alliance::Blue);
    let pose = runtime.runtime_start_pose();
    runtime.set_measured_motion(ChassisSpeeds {
        vx_mps: 1.5,
        vy_mps: 0.0,
        omega_rad_ps: 0.0,
    });
    loop {
        match runtime.tick(pose, 0.0, AutoTickInputs::default()) {
            AutoTick::Command(_) => break,
            AutoTick::NeedsFreshInputs => continue,
        }
    }
    let first = runtime.last_field_command();
    let step = (first.vx_mps - 1.5).hypot_p(first.vy_mps);
    assert!(
        step <= 8.0 * DT * (1.0 + 1e-6),
        "first command {first:?} steps {step} from 1.5 m/s"
    );
}

#[test]
fn a_turn_in_place_stays_within_its_angular_limits() {
    let turn = route(
        [2.0, 2.0, 0.0],
        &[leg(2.0, 2.0, Some(std::f64::consts::PI), true)],
        ROUTE_LIMITS,
        Some([3.0, 6.0]),
    );
    let (_, usage) = run(&turn, Drivetrain::Exact, 0.0);
    assert!(usage.complete, "{usage:?}");
    assert!(
        usage.omega > 0.8,
        "the turn never neared 3 rad/s: {usage:?}"
    );
    let pose = usage.final_pose.unwrap();
    assert!(
        wrap_pi(pose.theta_rad - std::f64::consts::PI).abs() < 0.06,
        "{usage:?}"
    );
}

#[test]
fn a_turn_in_place_against_the_hub_has_no_route() {
    // the robot's 0.615 m circumradius at the hub start overlaps the hub once
    // it turns, so the leg is skipped rather than driven
    let turn = route(
        HUB_START,
        &[leg(3.58, 4.03, Some(std::f64::consts::PI), true)],
        ROUTE_LIMITS,
        Some([3.0, 6.0]),
    );
    let (runtime, usage) = run(&turn, Drivetrain::Exact, 0.0);
    assert!(usage.complete, "{usage:?}");
    assert_eq!(runtime.skipped_segments(), &[0]);
}

#[test]
fn a_tank_pivoting_at_a_stop_keeps_its_wheels_within_the_limits() {
    // the second leg leaves the stop at a right angle to the tank's heading,
    // so the tank pivots on the spot before it drives north
    let json = route(
        [2.0, 2.0, 0.0],
        &[leg(3.0, 2.0, None, true), leg(3.0, 3.0, None, true)],
        ROUTE_LIMITS,
        None,
    );
    let mut value: Value = serde_json::from_str(&json).unwrap();
    for segment in value["segments"].as_array_mut().unwrap() {
        segment["followBase"] = json!("DIFFERENTIAL");
        segment["followTrackM"] = json!(0.6);
    }
    let (_, usage) = run(&value.to_string(), Drivetrain::Exact, 0.0);
    assert!(usage.complete, "{usage:?}");
    assert!(usage.wheel > 0.5, "the wheels never worked: {usage:?}");
    let pose = usage.final_pose.unwrap();
    assert!(
        wrap_pi(pose.theta_rad - std::f64::consts::FRAC_PI_2).abs() < 0.3,
        "the tank never turned north: {usage:?}"
    );
}

#[test]
fn a_turn_under_the_default_angular_acceleration_lands_on_its_heading() {
    // the plan turns as fast as the rate cap allows and stops at once; the
    // commands brake for the heading within the robot's angular
    // acceleration, so the turn lands inside the tolerance without passing it
    for alpha in [2.0, 5.0, 7.5] {
        let json = route(
            [2.0, 2.0, 0.0],
            &[leg(2.0, 2.0, Some(3.0), true)],
            ROUTE_LIMITS,
            None,
        );
        let mut value: Value = serde_json::from_str(&json).unwrap();
        value["config"]["outputAngularAccelerationRadS2"] = json!(alpha);
        let (_, usage) = run(&value.to_string(), Drivetrain::Exact, 0.0);
        assert!(usage.complete, "{alpha}: {usage:?}");
        let heading = usage.final_pose.unwrap().theta_rad;
        assert!(
            (heading - 3.0).abs() <= 0.05,
            "{alpha} rad/s^2: ended at {heading}: {usage:?}"
        );
        assert!(
            usage.max_heading <= 3.0 + 0.05,
            "{alpha} rad/s^2: {usage:?}"
        );
    }
}

/// A clock sample that is not a number returns zero through the C ABI, as
/// `AutoRuntime::tick` does, and the command after it steps from rest, or
/// from the robot's measured motion where the host reports it.
#[test]
fn a_dropped_clock_through_the_c_abi_restarts_the_bound() {
    use tempo_core::ffi::{
        tempo_auto_free, tempo_auto_new, tempo_auto_notify_blocking_done, tempo_auto_phase,
        tempo_auto_set_measured_motion_v1, tempo_auto_tick, tempo_free_pack, tempo_load_pack,
    };
    let toml = std::fs::read_to_string(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../assets/fields/rebuilt-2026.toml"
    ))
    .unwrap();
    let json = long_route(ROUTE_LIMITS);
    for measured in [None, Some(1.9)] {
        unsafe {
            let pack = tempo_load_pack(toml.as_ptr(), toml.len() as u32);
            let auto = tempo_auto_new(pack, json.as_ptr(), json.len() as u32, 0);
            assert!(!auto.is_null());
            let mut speeds = [0.0_f64; 3];
            let mut fired = [0_u32; 96];
            let mut pose = [2.0_f64, 1.0, 0.0];
            let mut tick = |pose: [f64; 3], now: f64, speeds: &mut [f64; 3]| {
                tempo_auto_tick(
                    auto,
                    pose[0],
                    pose[1],
                    pose[2],
                    now,
                    0,
                    0,
                    0,
                    std::ptr::null(),
                    0,
                    speeds.as_mut_ptr(),
                    fired.as_mut_ptr(),
                    32,
                )
            };
            let mut t = 0.0;
            for _ in 0..60 {
                assert!(tick(pose, t, &mut speeds) >= 0);
                if matches!(tempo_auto_phase(auto), 1 | 3) {
                    tempo_auto_notify_blocking_done(auto, t);
                }
                // robot-relative at heading 0: field x, y
                pose[0] += speeds[0] * DT;
                pose[1] += speeds[1] * DT;
                t += DT;
            }
            let moving = speeds[0].hypot(speeds[1]);
            assert!(moving > 1.5, "{speeds:?}");
            assert_eq!(tempo_auto_set_measured_motion_v1(auto, 0.0, 1.9, 0.0), 0);
            assert_eq!(tick(pose, f64::NAN, &mut speeds), 0);
            assert_eq!(speeds, [0.0; 3]);
            if let Some(motion) = measured {
                assert_eq!(tempo_auto_set_measured_motion_v1(auto, 0.0, motion, 0.0), 0);
            }
            assert!(tick(pose, t, &mut speeds) >= 0);
            let from = measured.unwrap_or(0.0);
            let step = speeds[0].hypot(speeds[1] - from);
            assert!(
                step <= 8.0 * DT * (1.0 + 1e-6),
                "{measured:?}: {speeds:?} steps {step} from {from} m/s"
            );
            tempo_auto_free(auto);
            tempo_free_pack(pack);
        }
    }
}

/// an open 20 m field with no obstacles
const OPEN_FIELD: &str = "[meta]\nname = \"Open\"\nyear = 2026\nschemaVersion = 1\n\
    tempoVersion = \"^1.0\"\n[field]\nlengthM = 20.0\nwidthM = 20.0\norigin = \"alwaysBlue\"\n\
    [mirroring.alliance]\nstrategy = \"centerRotate\"\nfieldCenterM = [10.0, 10.0]\n\
    [mirroring.naming]\nallianceSwaps = []\nsymmetrySwaps = []\n";

#[test]
fn a_tank_lands_each_leg_within_its_tolerance() {
    // a tank decelerating at the leg's limit has the commands in flight
    // still to cover, and a stopped reference leaves RAMSETE no gain of its
    // own: both legs land within the 5 cm tolerance and the route ends
    let json = route(
        [5.0, 10.0, 0.0],
        &[leg(9.0, 10.0, None, false), leg(12.0, 8.9, None, false)],
        [5.0, 6.0, 8.1],
        None,
    );
    let mut value: Value = serde_json::from_str(&json).unwrap();
    for segment in value["segments"].as_array_mut().unwrap() {
        segment["followBase"] = json!("DIFFERENTIAL");
        segment["followTrackM"] = json!(0.6);
    }
    let (runtime, usage) = run_with(
        &value.to_string(),
        Drivetrain::Exact,
        0.0,
        false,
        Some(OPEN_FIELD),
    );
    assert_ends_at(&usage, 12.0, 8.9, 0.05);
    assert!(usage.end_s < 4.0, "{usage:?}");
    assert!(runtime.missed_segments().is_empty(), "{usage:?}");
}

fn long_runtime() -> AutoRuntime {
    let (config, start, segments) = route_from_json(&long_route(ROUTE_LIMITS)).unwrap();
    let toml = std::fs::read_to_string(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../assets/fields/rebuilt-2026.toml"
    ))
    .unwrap();
    let pack = Arc::new(parse_game_pack(&toml).unwrap());
    AutoRuntime::new(pack, config, start, segments, Alliance::Blue)
}

fn tick_once(runtime: &mut AutoRuntime, pose: Pose2d, now: f64) -> FieldCommand {
    loop {
        match runtime.tick(pose, now, AutoTickInputs::default()) {
            AutoTick::Command(_) => break,
            AutoTick::NeedsFreshInputs => continue,
        }
    }
    runtime.last_field_command()
}

#[test]
fn host_output_becomes_the_next_ticks_reference_without_being_limited() {
    let mut runtime = long_runtime();
    let pose = runtime.runtime_start_pose();
    tick_once(&mut runtime, pose, 0.0);
    let sent = ChassisSpeeds {
        vx_mps: 3.0,
        vy_mps: 0.0,
        omega_rad_ps: 0.5,
    };
    assert!(runtime.record_sent_command(0.0, sent));
    let recorded = runtime.last_field_command();
    assert_eq!(recorded.vx_mps, 3.0);
    assert_eq!(recorded.vy_mps, 0.0);
    assert_eq!(recorded.omega_rad_s, 0.5);
    assert!(!runtime.record_sent_command(0.01, ChassisSpeeds::ZERO));
    assert!(!runtime.record_sent_command(
        0.0,
        ChassisSpeeds {
            vx_mps: f64::NAN,
            ..sent
        }
    ));
    assert_eq!(runtime.last_field_command(), recorded);
    let next = tick_once(&mut runtime, pose, DT);
    assert!(
        (next.vx_mps - recorded.vx_mps).hypot_p(next.vy_mps - recorded.vy_mps)
            <= ROUTE_LIMITS[2] * DT + 1e-9
    );
    assert!(next.vx_mps > ROUTE_LIMITS[0]);
}

#[test]
fn attenuated_suggestions_accelerate_and_native_braking_uses_actual_output() {
    for drive in ["swerve", "mecanum", "differential"] {
        let mut value: Value = serde_json::from_str(&route(
            [2.0, 2.0, 0.0],
            &[leg(9.0, 2.0, None, true)],
            [5.0, 6.0, 8.1],
            None,
        ))
        .unwrap();
        value["config"]["followerLatencyS"] = json!(0.0);
        value["segments"][0]["hookPaced"] = json!(true);
        value["segments"][0]["hasUntil"] = json!(true);
        if drive == "mecanum" {
            value["config"]["mecanum"] =
                json!({"strafeEfficiency": 0.8, "turnRadiusM": 0.5, "mecanumMargin": 0.0});
        } else if drive == "differential" {
            value["segments"][0]["followBase"] = json!("DIFFERENTIAL");
            value["segments"][0]["followTrackM"] = json!(0.6);
        }
        let (config, start, segments) = route_from_json(&value.to_string()).unwrap();
        let mut runtime = AutoRuntime::new(
            Arc::new(parse_game_pack(OPEN_FIELD).unwrap()),
            config,
            start,
            segments,
            Alliance::Blue,
        );
        let mut pose = start;
        let mut sent = ChassisSpeeds::ZERO;
        for tick in 0..50 {
            let now = tick as f64 * DT;
            let AutoTick::Command(suggested) = runtime.tick(pose, now, AutoTickInputs::default())
            else {
                panic!("a driving leg needs no fresh inputs");
            };
            sent = ChassisSpeeds {
                vx_mps: 0.85 * suggested.vx_mps,
                vy_mps: 0.85 * suggested.vy_mps,
                omega_rad_ps: 0.85 * suggested.omega_rad_ps,
            };
            assert!(runtime.record_sent_command(now, sent));
            assert!((runtime.last_field_command().vx_mps - sent.vx_mps).abs() < 1e-12);
            pose.x_m += sent.vx_mps * DT;
        }
        assert!(sent.vx_mps > 3.5, "{drive}: {sent:?}");
        let AutoTick::Command(braking) = runtime.tick(
            pose,
            1.0,
            AutoTickInputs {
                until: true,
                ..Default::default()
            },
        ) else {
            panic!("the final leg needs no fresh inputs");
        };
        assert!(
            (braking.vx_mps - (sent.vx_mps - 6.0 * DT)).abs() < 1e-9,
            "{drive}: {sent:?} -> {braking:?}"
        );
        assert!(!runtime.is_complete());
    }
}

fn host_controlled_runtime(robot: bool) -> AutoRuntime {
    let mut value: Value = serde_json::from_str(&route(
        [2.0, 2.0, 0.0],
        &[leg(6.0, 2.0, None, true), leg(12.0, 2.0, None, true)],
        [5.0, 6.0, 8.1],
        None,
    ))
    .unwrap();
    value["config"]["followerLatencyS"] = json!(0.0);
    if robot {
        value["config"]["planningMode"] = json!("robot");
    }
    for segment in value["segments"].as_array_mut().unwrap() {
        segment["hookPaced"] = json!(true);
        segment["hasUntil"] = json!(true);
    }
    let (config, start, segments) = route_from_json(&value.to_string()).unwrap();
    AutoRuntime::new(
        Arc::new(parse_game_pack(OPEN_FIELD).unwrap()),
        config,
        start,
        segments,
        Alliance::Blue,
    )
}

fn scaled_tick(
    runtime: &mut AutoRuntime,
    pose: &mut Pose2d,
    now: f64,
    until: bool,
) -> ChassisSpeeds {
    let mut inputs = AutoTickInputs {
        until,
        ..Default::default()
    };
    let suggested = loop {
        match runtime.tick(*pose, now, inputs) {
            AutoTick::Command(command) => break command,
            AutoTick::NeedsFreshInputs => inputs = AutoTickInputs::default(),
        }
    };
    let sent = ChassisSpeeds {
        vx_mps: 0.68 * suggested.vx_mps,
        vy_mps: 0.68 * suggested.vy_mps,
        omega_rad_ps: 0.68 * suggested.omega_rad_ps,
    };
    assert!(runtime.record_sent_command(now, sent));
    pose.x_m += sent.vx_mps * DT;
    suggested
}

#[test]
fn scaled_suggestions_keep_history_across_two_host_controlled_legs() {
    let mut runtime = host_controlled_runtime(false);
    let mut pose = runtime.runtime_start_pose();
    let mut previous = ChassisSpeeds::ZERO;
    for tick in 0..20 {
        let suggested = scaled_tick(&mut runtime, &mut pose, tick as f64 * DT, tick == 10);
        assert!(
            (suggested.vx_mps - previous.vx_mps).abs() <= 6.0 * DT + 1e-9,
            "tick {tick}: {previous:?} -> {suggested:?}"
        );
        previous = suggested;
    }
    assert_eq!(runtime.current_segment_index(), 1);
    assert!(previous.vx_mps > 1.0, "{previous:?}");
}

#[test]
fn scaled_suggestions_keep_history_across_a_lost_reference_tick() {
    for relocalize in [false, true] {
        let mut runtime = host_controlled_runtime(relocalize);
        let deadline = std::time::Instant::now() + std::time::Duration::from_secs(5);
        while !runtime.warm() {
            assert!(
                std::time::Instant::now() < deadline,
                "the warm-up did not settle"
            );
            std::thread::sleep(std::time::Duration::from_millis(1));
        }
        // a leg that starts before its plan lands holds for it, and the ten
        // ticks below would then suggest nothing to scale
        while !runtime.warm_landed() {
            assert!(
                std::time::Instant::now() < deadline,
                "the first plan did not land"
            );
            std::thread::sleep(std::time::Duration::from_millis(1));
        }
        let mut pose = runtime.runtime_start_pose();
        let mut previous = ChassisSpeeds::ZERO;
        for tick in 0..10 {
            previous = scaled_tick(&mut runtime, &mut pose, tick as f64 * DT, false);
        }
        struct Gate;
        impl Drop for Gate {
            fn drop(&mut self) {
                tempo_core::ffi::tempo_test_plan_gate_v1(3);
            }
        }
        let _gate = Gate;
        assert_eq!(tempo_core::ffi::tempo_test_plan_gate_v1(0), 0);
        let missing = if relocalize {
            pose.x_m += 1.0;
            pose
        } else {
            Pose2d {
                x_m: f64::NAN,
                ..pose
            }
        };
        let AutoTick::Command(held) = runtime.tick(missing, 10.0 * DT, AutoTickInputs::default())
        else {
            panic!("a held leg needs no fresh inputs");
        };
        assert!(held.vx_mps < previous.vx_mps * 0.68, "{held:?}");
        assert_eq!(tempo_core::ffi::tempo_test_plan_gate_v1(2), 0);
        let next = scaled_tick(&mut runtime, &mut pose, 11.0 * DT, false);
        assert!(
            (next.vx_mps - previous.vx_mps).abs() <= 6.0 * 2.0 * DT + 1e-9,
            "relocalize={relocalize}: {previous:?} -> {held:?} -> {next:?}"
        );
    }
}

#[test]
fn mecanum_after_a_nonfinite_clock_steps_from_the_output_limiters_reset() {
    let mut value: Value = serde_json::from_str(&route(
        [2.0, 2.0, 0.0],
        &[leg(6.0, 2.0, None, true)],
        [3.0, 1.0, 4.0],
        None,
    ))
    .unwrap();
    value["config"]["followerLatencyS"] = json!(0.0);
    value["config"]["mecanum"] =
        json!({"strafeEfficiency": 0.8, "turnRadiusM": 0.5, "mecanumMargin": 0.0});
    value["segments"][0]["runBefore"] = json!(["wait"]);
    let (config, start, segments) = route_from_json(&value.to_string()).unwrap();
    for measured in [
        None,
        Some(ChassisSpeeds {
            vx_mps: 1.0,
            vy_mps: 0.0,
            omega_rad_ps: 0.0,
        }),
    ] {
        let mut runtime = AutoRuntime::new(
            Arc::new(parse_game_pack(OPEN_FIELD).unwrap()),
            config.clone(),
            start,
            segments.clone(),
            Alliance::Blue,
        );
        runtime.set_measured_motion(ChassisSpeeds {
            vx_mps: 2.0,
            vy_mps: 0.0,
            omega_rad_ps: 0.0,
        });
        assert!((tick_once(&mut runtime, start, 0.0).vx_mps - 1.98).abs() < 1e-9);
        assert_eq!(tick_once(&mut runtime, start, f64::NAN), FieldCommand::ZERO);
        if let Some(motion) = measured {
            runtime.set_measured_motion(motion);
        }
        let next = tick_once(&mut runtime, start, DT);
        let expected = if measured.is_some() { 0.98 } else { 0.0 };
        assert!(
            (next.vx_mps - expected).abs() < 1e-9,
            "{next:?}, expected {expected}"
        );
    }
}

#[test]
fn build_braking_c_abi_bounds_each_wheel_and_clears_invalid_clocks() {
    use tempo_core::ffi::tempo_brake_output_v1;
    for wheel in [[0.0, 0.0, 0.0], [0.8, 0.5, 0.0], [0.0, 0.0, 0.6]] {
        let limits = [1.0, 0.7, wheel[0], wheel[1], wheel[2]];
        let initial = [2.0, if wheel[2] > 0.0 { 0.0 } else { 0.4 }, 0.2];
        let wheel_speeds = |v: [f64; 3]| {
            let sideways = if wheel[0] > 0.0 { v[1] / wheel[0] } else { 0.0 };
            let turn = if wheel[0] > 0.0 {
                wheel[1]
            } else {
                wheel[2] * 0.5
            } * v[2];
            [
                v[0] - sideways - turn,
                v[0] + sideways + turn,
                v[0] + sideways - turn,
                v[0] - sideways + turn,
            ]
        };
        let mut history = [f64::NAN; 10];
        let mut previous = initial;
        let mut out = [0.0; 3];
        for tick in 0..200 {
            assert_eq!(
                unsafe {
                    tempo_brake_output_v1(
                        tick as f64 * DT,
                        0.0,
                        initial.as_ptr(),
                        limits.as_ptr(),
                        history.as_mut_ptr(),
                        out.as_mut_ptr(),
                    )
                },
                0
            );
            assert!((out[0] - previous[0]).hypot_p(out[1] - previous[1]) <= DT + 1e-9);
            assert!((out[2] - previous[2]).abs() <= 0.7 * DT + 1e-9);
            for (was, next) in wheel_speeds(previous).into_iter().zip(wheel_speeds(out)) {
                assert!((was - next).abs() <= DT + 1e-9);
            }
            previous = out;
        }
        assert_eq!(out, [0.0; 3]);
        assert_eq!(
            unsafe {
                tempo_brake_output_v1(
                    f64::NAN,
                    0.0,
                    initial.as_ptr(),
                    limits.as_ptr(),
                    history.as_mut_ptr(),
                    out.as_mut_ptr(),
                )
            },
            0
        );
        assert!(history.iter().all(|v| v.is_nan()));
        assert_eq!(out, [0.0; 3]);
    }
}

#[test]
fn measured_motion_above_the_caps_slows_within_acceleration_bounds() {
    let mut runtime = long_runtime();
    let limits = runtime.leg_output_limits(0).unwrap();
    let pose = runtime.runtime_start_pose();
    let mut previous = FieldCommand {
        vx_mps: 3.0,
        vy_mps: 0.0,
        omega_rad_s: limits.max_angular_velocity_rad_s + 2.0,
    };
    runtime.set_measured_motion(ChassisSpeeds {
        vx_mps: previous.vx_mps,
        vy_mps: previous.vy_mps,
        omega_rad_ps: previous.omega_rad_s,
    });
    for tick in 0..100 {
        let command = tick_once(&mut runtime, pose, tick as f64 * DT);
        let step = (command.vx_mps - previous.vx_mps).hypot_p(command.vy_mps - previous.vy_mps);
        assert!(
            step <= limits
                .max_acceleration_mps2
                .max(limits.max_centripetal_mps2)
                * DT
                + 1e-9,
            "{tick}: {previous:?} -> {command:?}"
        );
        assert!(
            (command.omega_rad_s - previous.omega_rad_s).abs()
                <= limits.max_angular_acceleration_rad_s2 * DT + 1e-9
        );
        if tick == 0 {
            assert!(command.vx_mps > limits.max_speed_mps);
            assert!(command.omega_rad_s > limits.max_angular_velocity_rad_s);
        }
        previous = command;
    }
    assert!(previous.vx_mps.hypot_p(previous.vy_mps) <= limits.max_speed_mps + 1e-9);
    assert!(previous.omega_rad_s.abs() <= limits.max_angular_velocity_rad_s + 1e-9);
}

#[test]
fn a_measured_motion_speaks_for_its_own_loop_and_needs_a_pose() {
    let step = ROUTE_LIMITS[2] * DT * (1.0 + 1e-6);
    // a reading consumed by a dropped clock does not seed the next start
    let mut runtime = long_runtime();
    let pose = runtime.runtime_start_pose();
    runtime.set_measured_motion(ChassisSpeeds {
        vx_mps: 1.5,
        vy_mps: 0.0,
        omega_rad_ps: 0.0,
    });
    tick_once(&mut runtime, pose, f64::NAN);
    let first = tick_once(&mut runtime, pose, 0.0);
    assert!(first.vx_mps.hypot_p(first.vy_mps) <= step, "{first:?}");
    // a reading on a loop without a pose cannot be placed in the field
    let mut runtime = long_runtime();
    runtime.set_measured_motion(ChassisSpeeds {
        vx_mps: 1.5,
        vy_mps: 0.0,
        omega_rad_ps: 0.0,
    });
    let unplaced = Pose2d {
        x_m: f64::NAN,
        y_m: f64::NAN,
        theta_rad: f64::NAN,
    };
    let lost = tick_once(&mut runtime, unplaced, 0.0);
    assert_eq!(lost, FieldCommand::default());
    let next = tick_once(&mut runtime, pose, DT);
    assert!(next.vx_mps.hypot_p(next.vy_mps) <= step, "{next:?}");
}

#[test]
fn mecanum_braking_uses_the_measured_seed_and_records_the_sent_command() {
    let json = route(
        [2.0, 2.0, 0.0],
        &[leg(6.0, 2.0, None, true)],
        [3.0, 1.0, 4.0],
        None,
    );
    let mut value: Value = serde_json::from_str(&json).unwrap();
    value["config"]["followerLatencyS"] = json!(0.0);
    value["config"]["mecanum"] =
        json!({"strafeEfficiency": 0.8, "turnRadiusM": 0.5, "mecanumMargin": 0.0});
    value["segments"][0]["runBefore"] = json!(["wait"]);
    let (config, start, segments) = route_from_json(&value.to_string()).unwrap();
    let wheels = segments[0].constraints.mecanum.unwrap();
    for motion in [
        ChassisSpeeds {
            vx_mps: 2.0,
            vy_mps: 0.0,
            omega_rad_ps: 0.0,
        },
        ChassisSpeeds {
            vx_mps: 2.0,
            vy_mps: 0.4,
            omega_rad_ps: 0.2,
        },
    ] {
        let pack = Arc::new(parse_game_pack(OPEN_FIELD).unwrap());
        let mut runtime = AutoRuntime::new(
            pack,
            config.clone(),
            start,
            segments.clone(),
            Alliance::Blue,
        );
        runtime.set_measured_motion(motion);
        let mut previous = motion;
        for index in 0..5 {
            let now = index as f64 * DT;
            let AutoTick::Command(out) = runtime.tick(start, now, AutoTickInputs::default()) else {
                panic!("a blocking leg needs no host inputs");
            };
            let AutoTick::Command(repeated) = runtime.tick(start, now, AutoTickInputs::default())
            else {
                panic!("a blocking leg needs no host inputs");
            };
            assert_eq!(repeated, out);
            assert_eq!(runtime.phase(), AutoPhase::PreBlocking);
            let recorded = runtime.last_field_command();
            assert_eq!(recorded.vx_mps, out.vx_mps);
            assert_eq!(recorded.vy_mps, out.vy_mps);
            assert_eq!(recorded.omega_rad_s, out.omega_rad_ps);
            for (was, sent) in wheels
                .wheel_speeds(previous)
                .into_iter()
                .zip(wheels.wheel_speeds(out))
            {
                assert!((sent - was).abs() <= DT + 1e-12, "{previous:?} -> {out:?}");
            }
            if index == 0 && motion.vy_mps == 0.0 {
                assert!((out.vx_mps - 1.98).abs() < 1e-12, "{out:?}");
                eprintln!(
                    "mecanum measured 2 m/s: first braking command {} m/s",
                    out.vx_mps
                );
            }
            previous = out;
        }
    }
}

#[test]
fn a_reversing_tank_keeps_its_wheels_within_the_limits() {
    // the target lies behind the tank, which backs and turns toward it
    let json = route(
        [5.0, 10.0, 0.0],
        &[leg(1.0, 10.0, None, true)],
        [2.0, 6.0, 8.0],
        None,
    );
    let mut value: Value = serde_json::from_str(&json).unwrap();
    for segment in value["segments"].as_array_mut().unwrap() {
        segment["followBase"] = json!("DIFFERENTIAL");
        segment["followTrackM"] = json!(0.6);
    }
    let (_, usage) = run_with(
        &value.to_string(),
        Drivetrain::Exact,
        0.0,
        false,
        Some(OPEN_FIELD),
    );
    assert!(usage.complete, "{usage:?}");
    assert!(usage.wheel > 0.9, "the wheels never worked: {usage:?}");
}

#[test]
fn a_host_filtered_leg_arrives_only_where_the_robot_can_still_stop() {
    // the host slews its output at 3 m/s^2 against the leg's 6 m/s^2, so the
    // robot reaches the target faster than the leg's stop can take away inside
    // the tolerance; the leg goes on until the recorded output can stop there
    let mut value: Value = serde_json::from_str(&route(
        [2.0, 2.0, 0.0],
        &[leg(6.0, 2.0, None, true)],
        [5.0, 6.0, 8.1],
        None,
    ))
    .unwrap();
    value["config"]["followerLatencyS"] = json!(0.0);
    value["segments"][0]["hookPaced"] = json!(true);
    let (config, start, segments) = route_from_json(&value.to_string()).unwrap();
    let mut runtime = AutoRuntime::new(
        Arc::new(parse_game_pack(OPEN_FIELD).unwrap()),
        config,
        start,
        segments,
        Alliance::Blue,
    );
    let slew = 3.0 * DT;
    let mut pose = start;
    let mut filtered = 0.0_f64;
    let mut arrival_speed = 0.0_f64;
    let mut passed_target = false;
    let mut complete = false;
    for tick in 0..1000 {
        let now = tick as f64 * DT;
        let command = loop {
            match runtime.tick(pose, now, AutoTickInputs::default()) {
                AutoTick::Command(command) => break command,
                AutoTick::NeedsFreshInputs => continue,
            }
        };
        let driving = runtime.phase() == AutoPhase::Driving;
        let sent = if driving {
            filtered += (command.vx_mps - filtered).clamp(-slew, slew);
            let sent = ChassisSpeeds {
                vx_mps: filtered,
                vy_mps: 0.0,
                omega_rad_ps: 0.0,
            };
            assert!(runtime.record_sent_command(now, sent));
            sent
        } else {
            command
        };
        if driving && (pose.x_m - 6.0).abs().hypot_p(pose.y_m - 2.0) <= 0.05 {
            runtime.notify_segment_arrived_by_tolerance(now);
            if runtime.phase() != AutoPhase::Driving {
                arrival_speed = sent.vx_mps.abs();
            }
        }
        runtime.notify_blocking_done(now);
        if runtime.is_complete() {
            complete = true;
            break;
        }
        pose.x_m += sent.vx_mps * DT;
        passed_target |= pose.x_m > 6.05;
    }
    assert!(complete);
    assert!(
        passed_target,
        "the filter carries the robot past the target"
    );
    assert!(runtime.missed_segments().is_empty());
    assert!(
        (pose.x_m - 6.0).abs() <= 0.05,
        "stopped at {} after arriving at {arrival_speed} m/s",
        pose.x_m
    );
}

#[test]
fn a_host_leg_pushing_inside_its_tolerance_arrives_after_a_second() {
    // the host keeps commanding 1.5 m/s into something that holds the robot
    // inside the tolerance, as when squaring up against a wall: too fast to
    // stop there, so the leg arrives through the inside-tolerance bound
    let mut value: Value = serde_json::from_str(&route(
        [2.0, 2.0, 0.0],
        &[leg(6.0, 2.0, None, true)],
        [5.0, 6.0, 8.1],
        None,
    ))
    .unwrap();
    value["config"]["followerLatencyS"] = json!(0.0);
    value["segments"][0]["hookPaced"] = json!(true);
    let (config, start, segments) = route_from_json(&value.to_string()).unwrap();
    let mut runtime = AutoRuntime::new(
        Arc::new(parse_game_pack(OPEN_FIELD).unwrap()),
        config,
        start,
        segments,
        Alliance::Blue,
    );
    let blocked = Pose2d::new(5.98, 2.0, 0.0);
    let push = ChassisSpeeds {
        vx_mps: 1.5,
        vy_mps: 0.0,
        omega_rad_ps: 0.0,
    };
    let mut first_inside_s = None;
    let mut arrived_s = None;
    let mut complete_s = None;
    for tick in 0..500 {
        let now = tick as f64 * DT;
        let pose = if first_inside_s.is_some() {
            blocked
        } else {
            Pose2d::new(2.0 + 1.5 * now, 2.0, 0.0)
        };
        while let AutoTick::NeedsFreshInputs = runtime.tick(pose, now, AutoTickInputs::default()) {}
        if runtime.phase() == AutoPhase::Driving {
            assert!(runtime.record_sent_command(now, push));
            if (pose.x_m - 6.0).abs() <= 0.05 {
                first_inside_s.get_or_insert(now);
                runtime.notify_segment_arrived_by_tolerance(now);
                if runtime.phase() != AutoPhase::Driving {
                    arrived_s.get_or_insert(now);
                }
            }
        }
        runtime.notify_blocking_done(now);
        if runtime.is_complete() {
            complete_s = Some(now);
            break;
        }
    }
    let inside_s = first_inside_s.expect("the robot reached the tolerance");
    let arrived_s = arrived_s.expect("the leg arrived");
    assert!(
        (1.0..1.0 + 2.0 * DT).contains(&(arrived_s - inside_s)),
        "arrived {} s after entering the tolerance",
        arrived_s - inside_s
    );
    assert!(runtime.missed_segments().is_empty());
    let complete_s = complete_s.expect("the route completed");
    assert!(complete_s - inside_s < 1.5, "completed at {complete_s}");
}
