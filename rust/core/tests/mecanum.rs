//! Mecanum drive limits: speed and acceleration by direction relative to the
//! robot, and wheel speed shared with turning ([`MecanumLimits`]). Swerve
//! profiles never read the limits, so a forward drive with no turn keeps the
//! swerve profile's bits.

use serde_json::Value;
use std::sync::Arc;
use tempo_core::auto_runtime::{
    route_from_json, AutoPhase, AutoRuntime, AutoTick, AutoTickInputs, PlanningMode,
};
use tempo_core::field::{
    parse_game_pack, Alliance, GamePack, Point2d, Pose2d, RobotExtension, RobotFootprint,
};
use tempo_core::follower::{FollowerGains, FollowerKind};
use tempo_core::portable_math::PortableMath;
use tempo_core::replanner::{ReplanSettings, Replanner, ReplannerConfig};
use tempo_core::rotation::{HeadingSpec, RotationKeyframe};
use tempo_core::sim_physics::{SimPhysics, SimPhysicsConfig};
use tempo_core::spline::SegmentMode;
use tempo_core::spline::Spline;
use tempo_core::trajectory::{MecanumLimits, Trajectory, TrajectoryConstraints};
use tempo_core::traversal::{Crossing, CrossingTarget};

const MAX_V: f64 = 4.0;
const MAX_A: f64 = 6.0;

#[test]
fn planned_point_aim_turns_ninety_degrees_at_cruise_within_one_second() {
    let limits = MecanumLimits {
        strafe_efficiency: 0.8,
        turn_radius_m: 0.5,
        reactive_heading: false,
        margin: 0.0,
    };
    let mut caps = constraints(Some(limits));
    caps.max_acceleration_mps2 = 12.0;
    caps.start_velocity_mps = 2.0;
    let mut heading = HeadingSpec::hold(0.0)
        .with_max_angular_velocity(8.0)
        .with_max_angular_acceleration(24.0);
    heading.planned_aims.push(tempo_core::rotation::PlannedAim {
        freeze_radius_m: 0.05,
        point: Some(Point2d::new(1.0, 1000.0)),
        angle_rad: 0.0,
        from_fraction: 0.0,
        until_fraction: None,
        turn_rate_rad_s: None,
    });
    let plan = Trajectory::build(&straight(0.0, 12.0), caps, 100, &heading);
    let reached = sampled(&plan)
        .find(|&t| (plan.heading_at(t) - std::f64::consts::FRAC_PI_2).abs() < 0.03)
        .expect("the aim reaches the point bearing");
    eprintln!(
        "point aim: reached {reached:.4} s, drive {:.4} s",
        plan.duration_s()
    );
    assert!(reached < 0.9, "ninety degree aim took {reached} s");
    assert_within(&plan, limits, 4.0, 12.0);
}

#[test]
fn a_short_stopped_leg_finishes_its_planned_aim_within_the_turn_cap() {
    let limits = mecanum(0.8, 0.5).unwrap();
    let mut heading = HeadingSpec::hold(0.0)
        .with_max_angular_velocity(4.0)
        .with_max_angular_acceleration(3.0);
    heading.planned_aims.push(tempo_core::rotation::PlannedAim {
        freeze_radius_m: 0.05,
        point: None,
        angle_rad: 1.5,
        from_fraction: 0.0,
        until_fraction: None,
        turn_rate_rad_s: Some(0.7),
    });
    let plan = build(&straight(0.1, 0.0), Some(limits), &heading);
    assert!((plan.heading_at(plan.duration_s()) - 1.5).abs() < 1e-7);
    assert!(plan.duration_s() >= 1.5 / 0.7);
    for time in sampled(&plan) {
        assert!(plan.angular_velocity_at(time).abs() <= 0.7 + 1e-8);
    }
    assert_within(&plan, limits, MAX_V, MAX_A);
}

#[test]
fn a_zero_distance_planned_aim_turns_in_place() {
    let limits = mecanum(0.8, 0.5).unwrap();
    let mut heading = HeadingSpec::hold(0.0);
    heading.planned_aims.push(tempo_core::rotation::PlannedAim {
        freeze_radius_m: 0.05,
        point: None,
        angle_rad: 1.2,
        from_fraction: 0.0,
        until_fraction: None,
        turn_rate_rad_s: Some(0.7),
    });
    let plan = build(&straight(0.0, 0.0), Some(limits), &heading);
    assert!(plan.duration_s() >= 1.2 / 0.7);
    assert!((plan.heading_at(plan.duration_s()) - 1.2).abs() < 1e-9);
    for time in sampled(&plan) {
        assert_eq!(plan.sample(time).position, Point2d::new(1.0, 1.0));
        assert_eq!(plan.sample(time).velocity.magnitude(), 0.0);
        assert!(plan.angular_velocity_at(time).abs() <= 0.7 + 1e-9);
    }
    assert_within(&plan, limits, MAX_V, MAX_A);
}

#[test]
fn forward_mecanum_uses_the_full_speed_after_margin() {
    let mut limits = mecanum(0.8, 0.5).unwrap();
    limits.margin = 0.10;
    limits.reactive_heading = true;
    let plan = build(&straight(10.0, 0.0), Some(limits), &HeadingSpec::hold(0.0));
    assert!((peak_speed(&plan) - MAX_V * 0.90).abs() < 1e-8);
    assert_within(
        &plan,
        MecanumLimits {
            reactive_heading: false,
            ..limits
        },
        MAX_V * 0.90,
        MAX_A * 0.90,
    );
}

#[test]
fn planned_point_aim_matches_reactive_geometry_with_loose_wheel_limits() {
    let mut caps = constraints(mecanum(0.8, 0.5));
    caps.max_velocity_mps = 1000.0;
    caps.max_acceleration_mps2 = 1e9;
    caps.start_velocity_mps = 1.0;
    caps.end_velocity_mps = 1.0;
    let point = Point2d::new(3.0, 8.0);
    let mut heading = HeadingSpec::hold(0.0).with_max_angular_velocity(1000.0);
    heading.planned_aims.push(tempo_core::rotation::PlannedAim {
        freeze_radius_m: 0.05,
        point: Some(point),
        angle_rad: 0.0,
        from_fraction: 0.1,
        until_fraction: Some(0.8),
        turn_rate_rad_s: None,
    });
    let zone = tempo_core::field::Shape::Circle {
        center: Point2d::new(5.0, 1.0),
        radius_m: 100.0,
    };
    let plan = Trajectory::build_with_speed_zones(
        &straight(8.0, 0.0),
        caps,
        200,
        &[(zone, 1.0)],
        &heading,
    );
    let mut state = tempo_core::aim::AimState::default();
    state.reset(1);
    for i in 0..=(plan.duration_s() / 0.02) as usize {
        let time = i as f64 * 0.02;
        let sample = plan.sample(time);
        let fraction = plan.arc_at(time) / plan.arc_length_m();
        state.arm_when(|_| fraction >= 0.1);
        state.retire_when(|_| fraction >= 0.8);
        let expected = state
            .command(time, 0.0, 1000.0, |_| {
                (
                    Some(tempo_core::aim::point_heading(sample.position, point)),
                    None,
                )
            })
            .unwrap_or(0.0);
        // The continuous profile starts its slew at the activation boundary;
        // the reactive evaluator's command represents the following control interval.
        if (fraction - 0.1).abs() < 1e-9 || (fraction - 0.8).abs() < 1e-9 {
            continue;
        }
        assert!(
            (tempo_core::field::wrap_pi(sample.target_heading_rad - expected)).abs() < 0.045,
            "at {time}: planned {}, reactive {expected}",
            sample.target_heading_rad
        );
    }
}

#[test]
fn planned_aim_obeys_its_turn_cap_and_the_leg_angular_limit() {
    for (aim_cap, leg_cap) in [(0.7_f64, 4.0_f64), (4.0, 0.7)] {
        let mut heading = HeadingSpec::hold(0.0)
            .with_max_angular_velocity(leg_cap)
            .with_max_angular_acceleration(3.0);
        heading.planned_aims.push(tempo_core::rotation::PlannedAim {
            freeze_radius_m: 0.05,
            point: None,
            angle_rad: 1.5,
            from_fraction: 0.1,
            until_fraction: None,
            turn_rate_rad_s: Some(aim_cap),
        });
        let plan = build(&straight(12.0, 0.0), mecanum(0.8, 0.5), &heading);
        assert_eq!(plan.heading_at(0.0), 0.0);
        let mut previous_rate = 0.0;
        for time in sampled(&plan).take_while(|t| *t + 0.001 <= plan.duration_s()) {
            let rate =
                tempo_core::field::wrap_pi(plan.heading_at(time + 0.001) - plan.heading_at(time))
                    / 0.001;
            assert!(rate.abs() <= aim_cap.min(leg_cap) + 1e-4);
            assert!((rate - previous_rate).abs() <= 3.0 * 0.002 + 1e-3);
            previous_rate = rate;
        }
    }
}

#[test]
fn planned_aim_sampling_preserves_authored_spline_knot_times() {
    let points = [
        Point2d::new(1.0, 2.0),
        Point2d::new(4.0, 3.0),
        Point2d::new(8.0, 2.0),
    ];
    let spline = Spline::fit_catmull_rom(&points).unwrap();
    let mut heading = HeadingSpec::hold(0.0);
    heading.planned_aims.push(tempo_core::rotation::PlannedAim {
        freeze_radius_m: 0.05,
        point: Some(Point2d::new(4.0, 20.0)),
        angle_rad: 0.0,
        from_fraction: 0.2,
        until_fraction: None,
        turn_rate_rad_s: Some(2.0),
    });
    for density in [50, 64] {
        let plan = Trajectory::build(&spline, constraints(mecanum(0.8, 0.5)), density, &heading);
        let times = plan.spline_knot_times_s(&[0, 1, 2], density).unwrap();
        for (time, point) in times.into_iter().zip(points) {
            let actual = plan.sample(time).position;
            assert!(
                (actual.x_m - point.x_m).hypot_p(actual.y_m - point.y_m) < 1e-8,
                "density {density}, time {time}: {actual:?} != {point:?}"
            );
        }
    }
}

#[test]
fn planned_aim_rate_caps_bind_when_wheels_have_spare_capacity() {
    for (aim_cap, leg_cap) in [(0.2_f64, 2.0_f64), (2.0, 0.2)] {
        let mut heading = HeadingSpec::hold(0.0)
            .with_max_angular_velocity(leg_cap)
            .with_max_angular_acceleration(100.0);
        heading.planned_aims.push(tempo_core::rotation::PlannedAim {
            freeze_radius_m: 0.05,
            point: None,
            angle_rad: 1.5,
            from_fraction: 0.0,
            until_fraction: None,
            turn_rate_rad_s: Some(aim_cap),
        });
        let mut caps = constraints(mecanum(0.8, 0.01));
        caps.max_velocity_mps = 1.0;
        caps.max_acceleration_mps2 = 1e6;
        let plan = Trajectory::build(&straight(10.0, 0.0), caps, 100, &heading);
        assert_eq!(plan.heading_at(0.0), 0.0);
        assert!((plan.heading_at(plan.duration_s()) - 1.5).abs() < 1e-7);
        for time in sampled(&plan) {
            let rate = plan.angular_velocity_at(time).abs();
            assert!(rate <= aim_cap.min(leg_cap) + 1e-8, "rate {rate}");
        }
    }
}

#[test]
fn planned_aim_handoffs_use_the_incoming_cap_or_inherit_the_outgoing_cap() {
    for incoming_cap in [None, Some(2.0)] {
        let mut heading = HeadingSpec::hold(0.0)
            .with_max_angular_velocity(4.0)
            .with_max_angular_acceleration(10.0);
        heading.planned_aims = vec![
            tempo_core::rotation::PlannedAim {
                freeze_radius_m: 0.05,
                point: None,
                angle_rad: 0.5,
                from_fraction: 0.0,
                until_fraction: None,
                turn_rate_rad_s: Some(0.3),
            },
            tempo_core::rotation::PlannedAim {
                freeze_radius_m: 0.05,
                point: None,
                angle_rad: 2.0,
                from_fraction: 0.5,
                until_fraction: None,
                turn_rate_rad_s: incoming_cap,
            },
        ];
        let plan = build(&straight(20.0, 0.0), mecanum(0.8, 0.5), &heading);
        let peak = sampled(&plan)
            .map(|t| plan.angular_velocity_at(t).abs())
            .fold(0.0_f64, f64::max);
        if incoming_cap.is_some() {
            assert!(peak > 0.5, "incoming cap was shadowed: {peak}");
        } else {
            assert!(peak <= 0.3 + 1e-8, "outgoing cap was lost: {peak}");
        }
        assert!((plan.heading_at(plan.duration_s()) - 2.0).abs() < 1e-7);
    }
}

#[test]
fn proportional_saturation_matches_the_shared_host_fixture() {
    use tempo_core::follower::ChassisSpeeds;
    let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../tests/fixtures/api/mecanumSaturation.json");
    let table: Value = serde_json::from_str(&std::fs::read_to_string(path).unwrap()).unwrap();
    for case in table["cases"].as_array().unwrap() {
        let number = |key: &str| case[key].as_f64().unwrap();
        let command = |key: &str| ChassisSpeeds {
            vx_mps: case[key][0].as_f64().unwrap(),
            vy_mps: case[key][1].as_f64().unwrap(),
            omega_rad_ps: case[key][2].as_f64().unwrap(),
        };
        let limits = MecanumLimits {
            strafe_efficiency: number("efficiency"),
            turn_radius_m: number("radius"),
            margin: number("margin"),
            reactive_heading: true,
        };
        let actual = limits.limit_command(
            command("command"),
            command("previous"),
            number("dt"),
            number("speed"),
            number("acceleration"),
        );
        let expected = command("expected");
        for (a, b) in [actual.vx_mps, actual.vy_mps, actual.omega_rad_ps]
            .into_iter()
            .zip([expected.vx_mps, expected.vy_mps, expected.omega_rad_ps])
        {
            assert!((a - b).abs() < 1e-12, "{}: {a} != {b}", case["name"]);
        }
    }
}

fn constraints(mecanum: Option<MecanumLimits>) -> TrajectoryConstraints {
    TrajectoryConstraints {
        max_velocity_mps: MAX_V,
        max_acceleration_mps2: MAX_A,
        max_centripetal_mps2: 8.1,
        start_velocity_mps: 0.0,
        end_velocity_mps: 0.0,
        max_steer_rate_radps: 0.0,
        mecanum,
        drive: None,
    }
}

fn mecanum(strafe_efficiency: f64, turn_radius_m: f64) -> Option<MecanumLimits> {
    Some(MecanumLimits {
        strafe_efficiency,
        turn_radius_m,
        margin: 0.0,
        reactive_heading: false,
    })
}

fn straight(dx: f64, dy: f64) -> Spline {
    Spline::fit_catmull_rom(&[Point2d::new(1.0, 1.0), Point2d::new(1.0 + dx, 1.0 + dy)])
        .expect("straight spline")
}

fn build(spline: &Spline, mecanum: Option<MecanumLimits>, heading: &HeadingSpec) -> Trajectory {
    Trajectory::build(spline, constraints(mecanum), 50, heading)
}

fn peak_speed(trajectory: &Trajectory) -> f64 {
    sampled(trajectory)
        .map(|t| trajectory.sample(t).velocity.magnitude())
        .fold(0.0, f64::max)
}

fn sampled(trajectory: &Trajectory) -> impl Iterator<Item = f64> + '_ {
    let steps = (trajectory.duration_s() / 0.002).ceil() as usize;
    (0..=steps).map(move |i| (i as f64 * 0.002).min(trajectory.duration_s()))
}

/// The fastest wheel's speed and acceleration over the trajectory, read as
/// a follower reads it every 2 ms: robot-relative wheel speeds
/// `vx +- vy / e +- k * omega` from the reference velocity, heading and
/// feedforward turn rate, and each wheel's change over one 20 ms loop.
fn wheel_peaks(trajectory: &Trajectory, limits: MecanumLimits) -> (f64, f64) {
    const LOOP: usize = 10;
    let wheels: Vec<(f64, [f64; 4])> = sampled(trajectory)
        .map(|t| {
            let state = trajectory.sample(t);
            let heading = trajectory.heading_at(t);
            let omega = trajectory.angular_velocity_at(t);
            let (sine, cosine) = heading.sin_cos_p();
            let (vx, vy) = (state.velocity.dx_m, state.velocity.dy_m);
            let forward = cosine * vx + sine * vy;
            let left = (-sine * vx + cosine * vy) / limits.strafe_efficiency;
            let turn = limits.turn_radius_m * omega;
            (
                t,
                [
                    forward - left - turn,
                    forward + left + turn,
                    forward + left - turn,
                    forward - left + turn,
                ],
            )
        })
        .collect();
    let mut speed = 0.0_f64;
    let mut acceleration = 0.0_f64;
    for (i, (t, now)) in wheels.iter().enumerate() {
        speed = now.iter().fold(speed, |peak, wheel| peak.max(wheel.abs()));
        if let Some((later, next)) = wheels.get(i + LOOP) {
            if later - t > 1e-12 {
                for (a, b) in now.iter().zip(next) {
                    acceleration = acceleration.max((b - a).abs() / (later - t));
                }
            }
        }
    }
    (speed, acceleration)
}

/// Asserts every wheel stays within the default speed and acceleration
/// limits.
fn assert_within_wheel_limits(trajectory: &Trajectory, limits: MecanumLimits) {
    assert_within(trajectory, limits, MAX_V, MAX_A);
}

/// Asserts every wheel stays within `max_v` and `max_a`, as sampled and as
/// the certification reads the trajectory.
fn assert_within(trajectory: &Trajectory, limits: MecanumLimits, max_v: f64, max_a: f64) {
    let (speed, acceleration) = wheel_peaks(trajectory, limits);
    let load = trajectory.mecanum_load(limits, max_v, max_a);
    assert!(
        load <= 1.0 + 1e-9,
        "the certification reads a load of {load}"
    );
    assert!(
        speed <= max_v * (1.0 + 1e-9),
        "the fastest wheel runs at {speed} m/s"
    );
    assert!(
        acceleration <= max_a * (1.0 + 1e-9),
        "a wheel accelerates at {acceleration} m/s^2"
    );
}

#[test]
fn a_forward_drive_with_no_turn_keeps_the_swerve_profile_to_the_bit() {
    let spline = straight(8.0, 0.0);
    let heading = HeadingSpec::hold(0.0);
    let swerve = build(&spline, None, &heading);
    let mecanum = build(&spline, mecanum(0.8, 0.5), &heading);
    assert_eq!(
        swerve.duration_s().to_bits(),
        mecanum.duration_s().to_bits()
    );
    for t in sampled(&swerve) {
        let (a, b) = (swerve.sample(t), mecanum.sample(t));
        assert_eq!(
            [
                a.position.x_m,
                a.position.y_m,
                a.velocity.dx_m,
                a.velocity.dy_m,
                a.target_heading_rad
            ]
            .map(f64::to_bits),
            [
                b.position.x_m,
                b.position.y_m,
                b.velocity.dx_m,
                b.velocity.dy_m,
                b.target_heading_rad
            ]
            .map(f64::to_bits),
            "at {t} s"
        );
    }
}

#[test]
fn strafing_is_slower_than_driving_forward() {
    let spline = straight(8.0, 0.0);
    let forward = build(&spline, mecanum(0.8, 0.0), &HeadingSpec::hold(0.0));
    let sideways = build(
        &spline,
        mecanum(0.8, 0.0),
        &HeadingSpec::hold(std::f64::consts::FRAC_PI_2),
    );
    let swerve_sideways = build(
        &spline,
        None,
        &HeadingSpec::hold(std::f64::consts::FRAC_PI_2),
    );
    assert!((peak_speed(&forward) - MAX_V).abs() < 1e-6);
    assert!(
        (peak_speed(&sideways) - 0.8 * MAX_V).abs() < 1e-6,
        "{}",
        peak_speed(&sideways)
    );
    assert!(sideways.duration_s() > forward.duration_s() + 0.1);
    assert!((peak_speed(&swerve_sideways) - MAX_V).abs() < 1e-6);
}

#[test]
fn strafing_accelerates_at_the_strafe_share_of_the_limit() {
    let spline = straight(8.0, 0.0);
    let sideways = build(
        &spline,
        mecanum(0.8, 0.0),
        &HeadingSpec::hold(std::f64::consts::FRAC_PI_2),
    );
    let peak = sampled(&sideways)
        .map(|t| sideways.sample(t).acceleration.magnitude())
        .fold(0.0, f64::max);
    assert!(peak <= 0.8 * MAX_A * 1.02, "peak acceleration {peak}");
    assert!(peak >= 0.8 * MAX_A * 0.9, "peak acceleration {peak}");
}

#[test]
fn a_diagonal_drive_costs_both_wheel_directions() {
    let spline = straight(6.0, 6.0);
    let diagonal = build(&spline, mecanum(1.0, 0.0), &HeadingSpec::hold(0.0));
    let expected = MAX_V / std::f64::consts::SQRT_2;
    assert!(
        (peak_speed(&diagonal) - expected).abs() < 1e-6,
        "{}",
        peak_speed(&diagonal)
    );
}

#[test]
fn turning_while_driving_leaves_less_wheel_speed_for_travel() {
    let spline = straight(8.0, 0.0);
    let mut turning = HeadingSpec::hold(0.0);
    turning.keyframes.push(RotationKeyframe {
        at_fraction: 1.0,
        angle_rad: std::f64::consts::PI * 0.99,
        max_turn_rate_rad_s: None,
        max_turn_acceleration_rad_s2: None,
    });
    let limits = MecanumLimits {
        strafe_efficiency: 0.8,
        turn_radius_m: 0.5,
        margin: 0.0,
        reactive_heading: false,
    };
    let swerve = build(&spline, None, &turning);
    let mecanum = build(&spline, Some(limits), &turning);
    assert!(mecanum.duration_s() > swerve.duration_s());
    assert!(
        wheel_peaks(&swerve, limits).0 > 1.1 * MAX_V,
        "the swerve profile saturates mecanum wheels"
    );
    assert_within_wheel_limits(&mecanum, limits);
}

/// A drive that turns most of a half turn under an angular acceleration
/// limit: retiming the stretch caps for the turn left the fastest wheel at
/// 4.157 m/s and a wheel accelerating at 7.45 m/s^2.
#[test]
fn a_turn_under_an_angular_acceleration_limit_keeps_every_wheel_within_its_limits() {
    let spline = straight(8.0, 0.0);
    let mut turning = HeadingSpec::hold(0.0).with_max_angular_acceleration(4.0);
    turning.keyframes.push(RotationKeyframe {
        at_fraction: 1.0,
        angle_rad: 3.1,
        max_turn_rate_rad_s: None,
        max_turn_acceleration_rad_s2: None,
    });
    let limits = MecanumLimits {
        strafe_efficiency: 0.8,
        turn_radius_m: 0.5,
        margin: 0.0,
        reactive_heading: false,
    };
    assert_within_wheel_limits(&build(&spline, Some(limits), &turning), limits);
}

#[test]
fn facing_travel_through_a_curve_slows_for_the_turn_alone() {
    let spline = Spline::fit_catmull_rom(&[
        Point2d::new(1.0, 1.0),
        Point2d::new(3.0, 1.5),
        Point2d::new(4.0, 3.5),
    ])
    .expect("curve");
    let limits = MecanumLimits {
        strafe_efficiency: 0.8,
        turn_radius_m: 0.5,
        margin: 0.0,
        reactive_heading: false,
    };
    let heading = HeadingSpec::face_travel(0.0);
    let swerve = build(&spline, None, &heading);
    let mecanum = build(&spline, Some(limits), &heading);
    assert!(mecanum.duration_s() >= swerve.duration_s());
    assert_within_wheel_limits(&mecanum, limits);
}

fn pack() -> Arc<GamePack> {
    let toml = std::fs::read_to_string(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../tests/fixtures/planning/fields/rebuilt2026Legacy.toml"
    ))
    .expect("read rebuilt2026Legacy.toml");
    Arc::new(parse_game_pack(&toml).expect("pack parses"))
}

/// One leg from (1.5, 6.5) facing +x to `target`, holding the heading, on
/// the recorded aim route's config. `mecanum` is the `config.mecanum`
/// object, if any.
fn route(target: [f64; 2], mecanum: Option<Value>) -> String {
    let path = concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../tests/fixtures/sequencing/aim.route.json"
    );
    let mut route: Value =
        serde_json::from_str(&std::fs::read_to_string(path).expect("aim route")).unwrap();
    let mut leg = route["segments"][0].clone();
    leg["target"] = serde_json::json!(target);
    leg["aims"] = serde_json::json!([]);
    route["segments"] = serde_json::json!([leg]);
    if let Some(mecanum) = mecanum {
        route["config"]["mecanum"] = mecanum;
    }
    route.to_string()
}

/// Drives `json` through completion and returns its first translation arrival time.
fn drive_time(json: &str) -> f64 {
    let (mut config, start, segments) = route_from_json(json).expect("route parses");
    config.planning_mode = PlanningMode::Replay;
    let mut rt = AutoRuntime::new(pack(), config, start, segments, Alliance::Blue);
    let start: Pose2d = rt.runtime_start_pose();
    let mut sim = SimPhysics::new(
        start,
        SimPhysicsConfig {
            tick_s: 0.02,
            motor_lag_tau_s: 0.0,
            accel_limit_mps2: 0.0,
            odom_sigma_xy_m: 0.0,
            odom_sigma_theta_rad: 0.0,
            loop_jitter_sigma_s: 0.0,
            seed: 7,
        },
    );
    let mut pose = start;
    let mut t = 0.0;
    let mut arrived = None;
    while t < 20.0 && !rt.is_complete() {
        let cmd = loop {
            match rt.tick(pose, t, AutoTickInputs::default()) {
                AutoTick::Command(cmd) => break cmd,
                AutoTick::NeedsFreshInputs => continue,
            }
        };
        if rt.phase() == AutoPhase::Driving {
            if let Some(target) = rt.current_segment_target() {
                if (pose.x_m - target.x_m).hypot_p(pose.y_m - target.y_m) <= 0.05 {
                    arrived.get_or_insert(t);
                    rt.notify_segment_arrived_by_tolerance(t);
                }
            }
        }
        pose = sim.step(cmd).reported_pose;
        t += 0.02;
    }
    assert!(rt.is_complete(), "the leg did not finish");
    arrived.expect("the leg reached its translation tolerance")
}

#[test]
fn a_mecanum_route_strafes_slower_and_drives_forward_as_swerve_does() {
    let limits =
        serde_json::json!({"strafeEfficiency": 0.6, "turnRadiusM": 0.5, "mecanumMargin": 0.0});
    let sideways = [1.5, 3.5];
    let ahead = [4.5, 6.5];
    let swerve_sideways = drive_time(&route(sideways, None));
    let mecanum_sideways = drive_time(&route(sideways, Some(limits.clone())));
    assert!(
        mecanum_sideways > swerve_sideways + 0.2,
        "strafing took {mecanum_sideways} s on mecanum and {swerve_sideways} s on swerve"
    );
    let swerve_ahead = drive_time(&route(ahead, None));
    let mecanum_ahead = drive_time(&route(ahead, Some(limits)));
    assert!(
        (mecanum_ahead - swerve_ahead).abs() < 0.03,
        "driving ahead took {mecanum_ahead} s on mecanum and {swerve_ahead} s on swerve"
    );
}

#[test]
fn a_route_reads_its_mecanum_limits_and_derives_the_turn_radius_from_the_footprint() {
    let (_, _, segments) = route_from_json(&route(
        [1.5, 3.5],
        Some(serde_json::json!({"strafeEfficiency": 0.7})),
    ))
    .expect("route parses");
    let limits = segments[0].constraints.mecanum.expect("mecanum limits");
    assert_eq!(limits.strafe_efficiency, 0.7);
    // the recorded footprint is a circle of radius 0.46 drawn as a polygon,
    // whose vertex at 45 degrees reaches the most |x| + |y|
    assert!(
        (limits.turn_radius_m - 0.46 * std::f64::consts::SQRT_2).abs() < 1e-12,
        "{}",
        limits.turn_radius_m
    );

    let (_, _, segments) = route_from_json(&route(
        [1.5, 3.5],
        Some(serde_json::json!({"strafeEfficiency": 1.0, "turnRadiusM": 0.4})),
    ))
    .expect("route parses");
    assert_eq!(
        segments[0].constraints.mecanum,
        Some(MecanumLimits {
            strafe_efficiency: 1.0,
            turn_radius_m: 0.4,
            margin: 0.0,
            reactive_heading: false
        })
    );

    let (_, _, segments) = route_from_json(&route([1.5, 3.5], None)).expect("route parses");
    assert_eq!(segments[0].constraints.mecanum, None);
}

#[test]
fn a_route_refuses_mecanum_limits_out_of_range() {
    for (mecanum, message) in [
        (
            serde_json::json!({"strafeEfficiency": 0.0}),
            "config.mecanum.strafeEfficiency: expected a number above 0 and at most 1",
        ),
        (
            serde_json::json!({"strafeEfficiency": 1.2}),
            "config.mecanum.strafeEfficiency: expected a number above 0 and at most 1",
        ),
        (
            serde_json::json!({}),
            "config.mecanum.strafeEfficiency: expected a number above 0 and at most 1",
        ),
        (
            serde_json::json!({"strafeEfficiency": 0.8, "turnRadiusM": -0.1}),
            "config.mecanum.turnRadiusM: expected a finite number at least 0",
        ),
    ] {
        let error = route_from_json(&route([1.5, 3.5], Some(mecanum))).unwrap_err();
        assert_eq!(error, message);
    }
}

fn rebuilt() -> Arc<GamePack> {
    let toml = std::fs::read_to_string(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../assets/fields/rebuilt-2026.toml"
    ))
    .unwrap();
    Arc::new(parse_game_pack(&toml).unwrap())
}

/// A 20 m square field with nothing on it.
fn open_field() -> Arc<GamePack> {
    Arc::new(
        parse_game_pack(
            "[meta]\nname = \"Open field\"\nyear = 2026\nversion = 1\n[field]\nlengthM = 20.0\nwidthM = 20.0\norigin = \"alwaysBlue\"\nsymmetry = \"none\"\n",
        )
        .unwrap(),
    )
}

fn square(half: f64) -> RobotFootprint {
    RobotFootprint::new(
        vec![
            Point2d::new(-half, -half),
            Point2d::new(half, -half),
            Point2d::new(half, half),
            Point2d::new(-half, half),
        ],
        RobotExtension::none(),
    )
    .unwrap()
}

/// A replanner config for a 0.92 m square robot driving to `goal`.
fn replanner_config(pack: Arc<GamePack>, goal: Point2d, mecanum: MecanumLimits) -> ReplannerConfig {
    let footprint = square(0.46);
    ReplannerConfig {
        avoid_zone_mask: pack.default_avoid_mask(),
        pack,
        alliance: Alliance::Blue,
        robot_radius_m: footprint.circumradius_m(),
        obstacle_margin_m: 0.0,
        robot_footprint: Some(footprint),
        constraints: TrajectoryConstraints {
            max_velocity_mps: 4.0,
            max_acceleration_mps2: 3.0,
            max_centripetal_mps2: 3.0,
            start_velocity_mps: 0.0,
            end_velocity_mps: 0.0,
            max_steer_rate_radps: 0.0,
            mecanum: Some(mecanum),
            drive: None,
        },
        gains: FollowerGains::defaults(),
        heading: HeadingSpec::hold(0.0),
        end_position: goal,
        settings: ReplanSettings::default(),
        custom_obstacles: Vec::new(),
        keep_in: Vec::new(),
        cross_order: Vec::new(),
        terrain_cross_speed_mps: Vec::new(),
        follower_kind: FollowerKind::Trajectory,
        track_m: 0.0,
        curve_mode: SegmentMode::Smooth,
        via_points: Vec::new(),
        via_speed_caps: Vec::new(),
        leg_curve_modes: Vec::new(),
        boundary_tangents: [None; 2],
        biased_boundaries: [false; 2],
        curve: None,
        follower_latency_s: 0.0,
    }
}

/// A crossing that requires a 90 degree heading turns the robot after the
/// profile, which left the fastest wheel at 10.14 m/s against 4 m/s with a
/// strafe efficiency of 0.4.
#[test]
fn a_required_crossing_heading_keeps_every_wheel_within_its_limits() {
    let pack = rebuilt();
    let limits = MecanumLimits {
        strafe_efficiency: 0.4,
        turn_radius_m: 0.5,
        margin: 0.0,
        reactive_heading: false,
    };
    let mut config = replanner_config(pack.clone(), Point2d::new(8.721, 3.801), limits);
    let index = pack.terrain_index_by_id("bumpLeft").unwrap();
    config.cross_order = vec![Crossing {
        terrain_index: index as u32,
        allowance_m: 0.0,
        anchor: true,
        target: Some(CrossingTarget::new(
            Point2d::new(11.901, 2.519),
            Some(std::f64::consts::FRAC_PI_2),
        )),
    }];
    let start = Point2d::new(15.477, 2.053);
    for planned in [
        Replanner::plan_route(&config, start),
        Replanner::plan_route_head_cached(&config, start, None),
    ] {
        assert_within(&planned.expect("the crossing plans"), limits, 4.0, 3.0);
    }
}

/// A drive that turns most of a half turn under an angular acceleration
/// limit, planned through the replanner: certification slows it, and the
/// slowed plan keeps its angular profile, which the replanner requires of an
/// acceleration-bounded heading. Dropping the profile on a retime made the
/// replanner refuse the plan.
#[test]
fn a_retimed_turning_drive_still_plans_through_the_replanner() {
    let pack = open_field();
    let limits = MecanumLimits {
        strafe_efficiency: 0.8,
        turn_radius_m: 0.5,
        margin: 0.0,
        reactive_heading: false,
    };
    let mut config = replanner_config(pack, Point2d::new(14.0, 10.0), limits);
    config.heading = HeadingSpec::hold(0.0).with_max_angular_acceleration(4.0);
    config.heading.keyframes.push(RotationKeyframe {
        at_fraction: 1.0,
        angle_rad: 3.1,
        max_turn_rate_rad_s: None,
        max_turn_acceleration_rad_s2: None,
    });
    let start = Point2d::new(6.0, 10.0);
    let plan = Replanner::plan_route(&config, start).expect("the turning drive plans");
    assert_within(&plan, limits, 4.0, 3.0);
    let end = plan.heading_at(plan.duration_s());
    assert!(
        tempo_core::field::wrap_pi(end - 3.1).abs() < 1e-6,
        "the drive ends at its heading, {end}"
    );
    let head = Replanner::plan_route_head_cached(&config, start, None).expect("the head plans");
    assert_within(&head, limits, 4.0, 3.0);
}

/// Narrow-turn braking and merged corners retime a plan after its profile.
#[test]
fn shipped_narrow_routes_keep_every_wheel_within_its_limits() {
    let pack = narrow_routes::pack();
    let mut planned = 0;
    for request in narrow_routes::requests().iter().take(8) {
        for leg in 0..request["targets"].as_array().unwrap().len() {
            let (start, mut config) = narrow_routes::config(&pack, request, leg);
            let limits = MecanumLimits {
                strafe_efficiency: 0.7,
                turn_radius_m: MecanumLimits::outline_turn_radius(
                    &config.robot_footprint.as_ref().unwrap().vertices,
                    config.robot_radius_m,
                ),
                margin: 0.0,
                reactive_heading: false,
            };
            config.constraints.mecanum = Some(limits);
            let (max_v, max_a) = (
                config.constraints.max_velocity_mps,
                config.constraints.max_acceleration_mps2,
            );
            if let Some(plan) = Replanner::plan_route(&config, start) {
                assert_within(&plan, limits, max_v, max_a);
                planned += 1;
            }
        }
    }
    assert!(planned > 0);
}

#[test]
fn saturation_scales_translation_and_turn_by_the_same_factor() {
    use tempo_core::follower::ChassisSpeeds;
    let limits = mecanum(0.8, 0.5).unwrap();
    for heading in [0.0_f64, 0.7, 1.57, 2.5] {
        let command = ChassisSpeeds {
            vx_mps: 2.0 * heading.cos_p(),
            vy_mps: -2.0 * heading.sin_p(),
            omega_rad_ps: 6.0,
        };
        let output = limits.limit_command(command, ChassisSpeeds::ZERO, 0.02, 4.0, 1000.0);
        let scale = output.omega_rad_ps / command.omega_rad_ps;
        assert!(scale < 1.0);
        assert!((output.vx_mps - scale * command.vx_mps).abs() < 1e-12);
        assert!((output.vy_mps - scale * command.vy_mps).abs() < 1e-12);
        assert!(limits
            .wheel_speeds(output)
            .iter()
            .all(|wheel| wheel.abs() <= 4.0 + 1e-12));
    }
}

#[test]
fn reactive_read_ahead_bounds_wheel_speed_and_acceleration_by_direction() {
    use tempo_core::follower::ChassisSpeeds;
    use tempo_core::trajectory::TrajectoryState;
    let limits = MecanumLimits {
        margin: 0.1,
        ..mecanum(0.8, 0.5).unwrap()
    };
    for (speed, acceleration) in [(4.0, 1000.0), (1000.0, 3.0)] {
        for heading in [0.0_f64, 0.7] {
            let omega = 4.0;
            let scale =
                limits.command_scale_ahead(heading, omega, 0.0, 0.0, speed, acceleration, |_| {
                    TrajectoryState {
                        position: Point2d::new(0.0, 0.0),
                        velocity: tempo_core::spline::Vector2d::new(2.0, 0.0),
                        acceleration: tempo_core::spline::Vector2d::new(0.0, 0.0),
                        arc_length_m: 0.0,
                        target_heading_rad: heading,
                    }
                });
            assert!(scale < 1.0);
            let mut previous: Option<[f64; 4]> = None;
            for index in 0..=5 {
                let angle = heading + omega * index as f64 * 0.02;
                let wheels = limits.wheel_speeds(ChassisSpeeds {
                    vx_mps: 2.0 * angle.cos_p() * scale,
                    vy_mps: -2.0 * angle.sin_p() * scale,
                    omega_rad_ps: omega * scale,
                });
                assert!(wheels.iter().all(|v| v.abs() <= speed + 1e-9));
                if let Some(before) = previous {
                    assert!(wheels
                        .iter()
                        .zip(before)
                        .all(|(a, b)| (a - b).abs() <= acceleration * 0.02 + 1e-9));
                }
                previous = Some(wheels);
            }
        }
    }
}

#[test]
fn wheel_acceleration_bounds_every_desaturated_command_step() {
    use tempo_core::follower::ChassisSpeeds;
    let limits = mecanum(0.8, 0.5).unwrap();
    let mut previous = ChassisSpeeds::ZERO;
    for i in 0..200 {
        let command = ChassisSpeeds {
            vx_mps: 2.0,
            vy_mps: 0.0,
            omega_rad_ps: if i < 100 { 6.0 } else { -6.0 },
        };
        let output = limits.limit_command(command, previous, 0.02, 4.0, 3.0);
        for (wheel, before) in limits
            .wheel_speeds(output)
            .into_iter()
            .zip(limits.wheel_speeds(previous))
        {
            assert!(wheel.abs() <= 4.0 + 1e-12);
            assert!((wheel - before).abs() <= 0.06 + 1e-12);
        }
        previous = output;
    }
}

/// The runtime steps an aim on the robot's 20 ms loop: every wheel stays
/// within its speed and acceleration limits on the plan's velocity and the
/// aim's heading, loop to loop. Here the acceleration share of the limit
/// binds.
#[test]
fn a_runtime_aim_keeps_every_wheel_within_its_limits_loop_to_loop() {
    for kind in ["TOWARD_POINT", "TOWARD_SUPPLIER", "GATED"] {
        drive_aim_leg(3.0, kind);
    }
}

/// Fixed, live and gated aims obey wheel-speed bounds at 20 m/s^2 acceleration.
#[test]
fn runtime_fixed_live_and_gated_aims_obey_wheel_speed() {
    for kind in ["TOWARD_POINT", "TOWARD_SUPPLIER", "GATED"] {
        drive_aim_leg(20.0, kind);
    }
}

/// Drives a 5 m leg aimed at a point to its side on a mecanum robot with
/// 4 m/s wheels, a strafe efficiency of 0.8, a 0.5 m turn radius and
/// `max_a` of wheel acceleration, checking the commanded wheels each 20 ms loop.
fn drive_aim_leg(max_a: f64, kind: &str) {
    let path = concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../tests/fixtures/sequencing/aim.route.json"
    );
    let mut route: Value =
        serde_json::from_str(&std::fs::read_to_string(path).expect("aim route")).unwrap();
    let mut leg = route["segments"][0].clone();
    leg["target"] = serde_json::json!([6.5, 6.5]);
    leg["constraints"] = serde_json::json!([4.0, max_a, 8.1, 2.0, 0.0, 0.0]);
    leg["aims"] = serde_json::json!([
        {"kind": "TOWARD_POINT", "x": 4.0, "y": 1.0, "atFraction": 0.2}
    ]);
    if kind == "TOWARD_SUPPLIER" {
        leg["aims"][0]["kind"] = serde_json::json!(kind);
    }
    if kind == "GATED" {
        leg["aims"][0].as_object_mut().unwrap().remove("atFraction");
        leg["aims"][0]["conditionKind"] = serde_json::json!("PREDICATE");
    }
    route["segments"] = serde_json::json!([leg]);
    route["config"]["mecanum"] = serde_json::json!({"strafeEfficiency": 0.8, "turnRadiusM": 0.5});
    let (mut config, start, segments) = route_from_json(&route.to_string()).unwrap();
    config.planning_mode = PlanningMode::Replay;
    let mut rt = AutoRuntime::new(pack(), config, start, segments, Alliance::Blue);
    let start = rt.runtime_start_pose();
    let mut sim = SimPhysics::new(
        start,
        SimPhysicsConfig {
            tick_s: 0.02,
            motor_lag_tau_s: 0.0,
            accel_limit_mps2: 0.0,
            odom_sigma_xy_m: 0.0,
            odom_sigma_theta_rad: 0.0,
            loop_jitter_sigma_s: 0.0,
            seed: 7,
        },
    );
    let limits = mecanum(0.8, 0.5).unwrap();
    let (mut pose, mut t) = (start, 0.0);
    let mut last_wheels: Option<[f64; 4]> = None;
    let mut aimed = 0;
    while t < 20.0 && !rt.is_complete() {
        let cmd = loop {
            match rt.tick(
                pose,
                t,
                AutoTickInputs {
                    aim_when_bits: if t > 0.5 { 1 } else { 0 },
                    aim_supplied: vec![4.0, 1.0],
                    ..Default::default()
                },
            ) {
                AutoTick::Command(cmd) => break cmd,
                AutoTick::NeedsFreshInputs => continue,
            }
        };
        if cmd.omega_rad_ps.abs() > 0.05 {
            aimed += 1;
        }
        let now = limits.wheel_speeds(cmd);
        for wheel in now {
            assert!(wheel.abs() <= 4.0 + 1e-9, "{kind} at {t}: speed {wheel}");
        }
        if let Some(before) = last_wheels {
            for (a, b) in before.iter().zip(now) {
                let acceleration = (b - a).abs() / 0.02;
                assert!(
                    acceleration <= max_a + 1e-9,
                    "{kind} at {t}: acceleration {acceleration}"
                );
            }
        }
        last_wheels = Some(now);
        if rt.phase() == AutoPhase::Driving {
            if let Some(target) = rt.current_segment_target() {
                if (pose.x_m - target.x_m).hypot_p(pose.y_m - target.y_m) <= 0.05 {
                    rt.notify_segment_arrived_by_tolerance(t);
                }
            }
        }
        pose = sim.step(cmd).reported_pose;
        t += 0.02;
    }
    assert!(rt.is_complete(), "{kind} did not finish: {pose:?}");
    assert!(
        last_wheels
            .unwrap()
            .iter()
            .all(|wheel| wheel.abs() <= max_a * 0.9 * 0.02 + 1e-9),
        "completion must permit a stopped next loop: {:?}",
        last_wheels
    );
    assert!(aimed > 20, "the aim steered for {aimed} loops");
}

/// A point-aim route completes while each commanded wheel stays below its speed limit.
#[test]
fn a_planned_aim_leg_finishes_with_directional_wheel_limits() {
    let path = concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../tests/fixtures/sequencing/aim.route.json"
    );
    let mut route: Value =
        serde_json::from_str(&std::fs::read_to_string(path).expect("aim route")).unwrap();
    route["segments"] = serde_json::json!([route["segments"][0].clone()]);
    route["config"]["mecanum"] = serde_json::json!({"strafeEfficiency": 0.6, "turnRadiusM": 0.5});
    let (mut config, start, segments) = route_from_json(&route.to_string()).unwrap();
    config.planning_mode = PlanningMode::Replay;
    let max_v = segments[0].constraints.max_velocity_mps;
    let mut rt = AutoRuntime::new(pack(), config, start, segments, Alliance::Blue);
    let start = rt.runtime_start_pose();
    let mut sim = SimPhysics::new(
        start,
        SimPhysicsConfig {
            tick_s: 0.02,
            motor_lag_tau_s: 0.0,
            accel_limit_mps2: 0.0,
            odom_sigma_xy_m: 0.0,
            odom_sigma_theta_rad: 0.0,
            loop_jitter_sigma_s: 0.0,
            seed: 7,
        },
    );
    let limits = mecanum(0.6, 0.5).unwrap();
    let (mut pose, mut t, mut fastest) = (start, 0.0, 0.0_f64);
    while t < 20.0 && !rt.is_complete() {
        let cmd = loop {
            match rt.tick(pose, t, AutoTickInputs::default()) {
                AutoTick::Command(cmd) => break cmd,
                AutoTick::NeedsFreshInputs => continue,
            }
        };
        assert!(limits
            .wheel_speeds(cmd)
            .iter()
            .all(|wheel| wheel.abs() <= max_v + 1e-9));
        if let Some(reference) = rt.current_target_state(t) {
            fastest = fastest.max(reference.velocity.magnitude());
        }
        if rt.phase() == AutoPhase::Driving {
            if let Some(target) = rt.current_segment_target() {
                if (pose.x_m - target.x_m).hypot_p(pose.y_m - target.y_m) <= 0.05 {
                    rt.notify_segment_arrived_by_tolerance(t);
                }
            }
        }
        pose = sim.step(cmd).reported_pose;
        t += 0.02;
    }
    assert!(
        rt.is_complete(),
        "{pose:?}, fastest {fastest}, reference {:?}",
        rt.current_target_state(t)
    );
    assert!(fastest > 0.5);
}

/// The standalone replanner applies the mecanum wheel limits.
#[test]
fn the_standalone_replanner_plans_under_mecanum_limits() {
    use tempo_core::ffi::{
        tempo_free_pack, tempo_load_pack, tempo_replanner_free, tempo_replanner_new_mecanum_v1,
        tempo_replanner_new_with_margin_v1, CPoint2d, CPose2d, CReplannerConfig,
    };
    const PACK: &str = r#"
[meta]
name = "Open field"
year = 2026
version = 1
[field]
lengthM = 20.0
widthM = 20.0
origin = "alwaysBlue"
symmetry = "none"
"#;
    unsafe {
        let pack = tempo_load_pack(PACK.as_ptr(), PACK.len() as u32);
        assert!(!pack.is_null());
        let mut config: CReplannerConfig = std::mem::zeroed();
        config.pack = pack;
        config.robot_radius_m = 0.4;
        config.constraints.max_velocity_mps = 4.0;
        config.constraints.max_acceleration_mps2 = 3.0;
        config.constraints.max_centripetal_mps2 = 3.0;
        config.gains.kp_xy = 1.0;
        config.gains.kp_theta = 1.0;
        config.start_pose = CPose2d {
            x_m: 5.0,
            y_m: 5.0,
            heading_rad: 0.0,
        };
        config.end_position = CPoint2d {
            x_m: 5.0,
            y_m: 11.0,
        };
        let null_vias = std::ptr::null();
        let swerve = tempo_replanner_new_with_margin_v1(
            &config,
            null_vias,
            std::ptr::null(),
            0,
            std::ptr::null(),
            0,
            0.0,
            0.0,
        );
        let mecanum = tempo_replanner_new_mecanum_v1(
            &config,
            null_vias,
            std::ptr::null(),
            0,
            std::ptr::null(),
            0,
            0.0,
            0.0,
            0.6,
            f64::NAN,
            0,
        );
        assert!(!swerve.is_null() && !mecanum.is_null());
        let swerve_plan = (*(swerve as *const Replanner))
            .follower_trajectory()
            .clone();
        let mecanum_plan = (*(mecanum as *const Replanner))
            .follower_trajectory()
            .clone();
        assert!(mecanum_plan.duration_s() > swerve_plan.duration_s() + 0.3);
        let limits = MecanumLimits {
            strafe_efficiency: 0.6,
            turn_radius_m: 0.4 * std::f64::consts::SQRT_2,
            margin: 0.0,
            reactive_heading: false,
        };
        assert_within(&mecanum_plan, limits, 4.0, 3.0);
        assert!(
            tempo_replanner_new_mecanum_v1(
                &config,
                null_vias,
                std::ptr::null(),
                0,
                std::ptr::null(),
                0,
                0.0,
                0.0,
                1.5,
                f64::NAN,
                0,
            )
            .is_null(),
            "a strafe efficiency above 1 is refused"
        );
        tempo_replanner_free(swerve);
        tempo_replanner_free(mecanum);
        tempo_free_pack(pack);
    }
}

#[path = "support/narrow_routes.rs"]
#[allow(dead_code)]
mod narrow_routes;

/// The aim limiter's decisions, which the Java, Python and C++ evaluators
/// replay from `tests/fixtures/api/mecanumAimLimit.json`. The core is the
/// source of the expected values; `TEMPO_REGEN_FIXTURES=1` rewrites them.
#[test]
fn the_aim_limiter_matches_its_parity_fixture() {
    use tempo_core::aim::{limited_step, AimState, TurnLimit};
    let path = concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../tests/fixtures/api/mecanumAimLimit.json"
    );
    let mut fixture: Value =
        serde_json::from_str(&std::fs::read_to_string(path).expect("aim limit fixture")).unwrap();
    let regen = std::env::var("TEMPO_REGEN_FIXTURES").is_ok_and(|value| value == "1");
    let number = |value: &Value| value.as_f64();
    for step in fixture["steps"].as_array_mut().unwrap() {
        let (heading, rate) = limited_step(
            step["from"].as_f64().unwrap(),
            step["target"].as_f64().unwrap(),
            step["lastRate"].as_f64().unwrap(),
            step["dt"].as_f64().unwrap(),
            TurnLimit {
                rate_rad_s: step["rate"].as_f64().unwrap(),
                acceleration_rad_s2: step["acceleration"].as_f64().unwrap(),
            },
        );
        if regen {
            step["expectedHeading"] = serde_json::json!(heading);
            step["expectedRate"] = serde_json::json!(rate);
        } else {
            assert!((heading - step["expectedHeading"].as_f64().unwrap()).abs() < 1e-12);
            assert!((rate - step["expectedRate"].as_f64().unwrap()).abs() < 1e-12);
        }
    }
    for scenario in fixture["scenarios"].as_array_mut().unwrap() {
        let max_rate = scenario["maxRateRadS"].as_f64().unwrap();
        let name = scenario["name"].as_str().unwrap().to_owned();
        let mut state = AimState::default();
        state.reset(1);
        for tick in scenario["ticks"].as_array_mut().unwrap() {
            let armed = tick["armed"].as_bool().unwrap();
            state.arm_when(|_| armed);
            state.release_when(|_| !armed);
            let limit = tick["limit"].as_array().map(|pair| TurnLimit {
                rate_rad_s: pair[0].as_f64().unwrap(),
                acceleration_rad_s2: pair[1].as_f64().unwrap(),
            });
            let target = number(&tick["target"]);
            let cap = number(&tick["cap"]);
            let commanded = state.command_limited(
                tick["t"].as_f64().unwrap(),
                tick["planned"].as_f64().unwrap(),
                max_rate,
                limit,
                |_| (target, cap),
            );
            if regen {
                tick["expected"] = serde_json::json!(commanded);
            } else {
                match (commanded, number(&tick["expected"])) {
                    (None, None) => {}
                    (Some(actual), Some(expected)) => assert!(
                        (actual - expected).abs() < 1e-12,
                        "{name} at {}: {actual} != {expected}",
                        tick["t"]
                    ),
                    other => panic!("{name} at {}: {other:?}", tick["t"]),
                }
            }
        }
    }
    if regen {
        std::fs::write(path, serde_json::to_string_pretty(&fixture).unwrap() + "\n").unwrap();
    }
}

#[test]
fn proportional_saturation_reaches_the_same_pose_and_aim_after_catching_up() {
    use tempo_core::follower::ChassisSpeeds;
    let limits = MecanumLimits {
        margin: 0.1,
        ..mecanum(0.8, 0.5).unwrap()
    };
    let request = ChassisSpeeds {
        vx_mps: 2.0,
        vy_mps: 0.7,
        omega_rad_ps: 6.0,
    };
    let command = limits.limit_command(request, ChassisSpeeds::ZERO, 0.02, 4.0, 1000.0);
    let scale = command.omega_rad_ps / request.omega_rad_ps;
    assert!(scale < 1.0);
    let integrate = |speed: ChassisSpeeds, duration: f64| {
        let angle = speed.omega_rad_ps * duration;
        let (sine, cosine) = angle.sin_cos_p();
        Pose2d::new(
            (speed.vx_mps * sine - speed.vy_mps * (1.0 - cosine)) / speed.omega_rad_ps,
            (speed.vx_mps * (1.0 - cosine) + speed.vy_mps * sine) / speed.omega_rad_ps,
            angle,
        )
    };
    let uncapped = integrate(request, 0.2);
    let caught_up = integrate(command, 0.2 / scale);
    assert!((uncapped.x_m - caught_up.x_m).abs() < 1e-12);
    assert!((uncapped.y_m - caught_up.y_m).abs() < 1e-12);
    let target = Point2d::new(3.0, 2.0);
    let error = |pose: Pose2d| {
        tempo_core::field::wrap_pi(
            tempo_core::aim::point_heading(Point2d::new(pose.x_m, pose.y_m), target)
                - pose.theta_rad,
        )
        .abs()
    };
    assert!(error(caught_up) <= error(uncapped) + 1e-12);
}

#[test]
#[ignore]
fn mecanum_aim_planning_time() {
    use std::time::Instant;
    let limits = mecanum(0.8, 0.5).unwrap();
    let mut config = replanner_config(open_field(), Point2d::new(16.0, 4.0), limits);
    config.constraints.max_acceleration_mps2 = 40.0;
    config.constraints.start_velocity_mps = 2.0;
    config.heading = HeadingSpec::hold(0.0)
        .with_max_angular_velocity(12.0)
        .with_max_angular_acceleration(80.0);
    for (name, point, from) in [
        ("no aim", None, 0.0),
        ("fixed point", Some(Point2d::new(4.0, 1004.0)), 0.0),
        ("progress point", Some(Point2d::new(4.0, 1004.0)), 0.2),
    ] {
        config.heading.planned_aims = point
            .map(|point| {
                vec![tempo_core::rotation::PlannedAim {
                    freeze_radius_m: 0.05,
                    point: Some(point),
                    angle_rad: 0.0,
                    from_fraction: from,
                    until_fraction: None,
                    turn_rate_rad_s: None,
                }]
            })
            .unwrap_or_default();
        let mut timings = Vec::new();
        let mut duration = 0.0;
        for _ in 0..210 {
            let started = Instant::now();
            let plan = Replanner::plan_route_cached(&config, Point2d::new(4.0, 4.0), None).unwrap();
            timings.push(started.elapsed().as_secs_f64() * 1000.0);
            duration = std::hint::black_box(plan.duration_s());
        }
        let mut ten: Vec<_> = timings[10..]
            .chunks(10)
            .map(|chunk| chunk.iter().sum::<f64>())
            .collect();
        timings.drain(..10);
        timings.sort_by(f64::total_cmp);
        ten.sort_by(f64::total_cmp);
        println!("{name}: plan p50={:.6}ms p95={:.6}ms ten-leg p50={:.6}ms p95={:.6}ms drive={duration:.6}s",
            timings[100],timings[190],ten[10],ten[19]);
    }
}

#[test]
fn standalone_replanner_accepts_empty_planned_aim_windows() {
    use tempo_core::ffi::{
        tempo_free_pack, tempo_load_pack, tempo_replanner_free, tempo_replanner_new_mecanum_v2,
        CPoint2d, CPose2d, CReplannerConfig,
    };
    const PACK: &str = r#"
[meta]
name = "Open field"
year = 2026
version = 1
[field]
lengthM = 20.0
widthM = 20.0
origin = "alwaysBlue"
symmetry = "none"
"#;
    unsafe {
        let pack = tempo_load_pack(PACK.as_ptr(), PACK.len() as u32);
        assert!(!pack.is_null());
        let mut config: CReplannerConfig = std::mem::zeroed();
        config.pack = pack;
        config.robot_radius_m = 0.4;
        config.constraints.max_velocity_mps = 4.0;
        config.constraints.max_acceleration_mps2 = 3.0;
        config.constraints.max_centripetal_mps2 = 3.0;
        config.gains.kp_xy = 1.0;
        config.gains.kp_theta = 1.0;
        config.start_pose = CPose2d {
            x_m: 5.0,
            y_m: 5.0,
            heading_rad: 0.0,
        };
        config.end_position = CPoint2d {
            x_m: 5.0,
            y_m: 11.0,
        };
        for until in [0.2, 0.5] {
            let aim = [f64::NAN, f64::NAN, 1.0, 0.5, until, f64::NAN];
            let replanner = tempo_replanner_new_mecanum_v2(
                &config,
                std::ptr::null(),
                std::ptr::null(),
                0,
                std::ptr::null(),
                0,
                6.0,
                0.0,
                0.8,
                0.5,
                0,
                0.0,
                aim.as_ptr(),
                1,
            );
            assert!(
                !replanner.is_null(),
                "empty window until={until} must build"
            );
            tempo_replanner_free(replanner);
        }
        tempo_free_pack(pack);
    }
}

#[test]
fn replanner_point_aim_at_goal_or_two_centimeters_away_keeps_finite_motion() {
    for point in [Point2d::new(4.0, 8.0), Point2d::new(4.02, 6.0)] {
        let limits = mecanum(0.8, 0.5).unwrap();
        let mut config = replanner_config(open_field(), Point2d::new(4.0, 8.0), limits);
        config.heading = HeadingSpec::hold(0.0)
            .with_max_angular_velocity(8.0)
            .with_max_angular_acceleration(12.0);
        config
            .heading
            .planned_aims
            .push(tempo_core::rotation::PlannedAim {
                freeze_radius_m: 0.05,
                point: Some(point),
                angle_rad: 0.0,
                from_fraction: 0.0,
                until_fraction: None,
                turn_rate_rad_s: None,
            });
        let plan = Replanner::plan_route_cached(&config, Point2d::new(4.0, 4.0), None)
            .expect("near-point aim has a route");
        assert!(plan.duration_s().is_finite() && plan.duration_s() > 1.0);
        let mut near = false;
        for time in sampled(&plan) {
            let state = plan.sample(time);
            if (state.position.x_m - point.x_m).hypot_p(state.position.y_m - point.y_m) < 0.2 {
                near = true;
                assert!((state.target_heading_rad - std::f64::consts::FRAC_PI_2).abs() < 0.15);
            }
        }
        assert!(near);
        assert_within(
            &plan,
            limits,
            config.constraints.max_velocity_mps,
            config.constraints.max_acceleration_mps2,
        );
    }
}

#[test]
fn runtime_face_travel_keeps_fixed_point_aims_reactive() {
    let mut source: Value = serde_json::from_str(&route(
        [7.0, 4.0],
        Some(serde_json::json!({"strafeEfficiency":0.8,"turnRadiusM":0.5})),
    ))
    .unwrap();
    source["startPose"] = serde_json::json!([4.0, 4.0, 0.0]);
    source["config"]["replan"]["enabled"] = serde_json::json!(false);
    source["config"]["maxAngularVelocityRadS"] = serde_json::json!(4.0);
    source["segments"][0]["rotation"]["faceTravel"] = serde_json::json!(true);
    source["segments"][0]["aims"] = serde_json::json!([
        {"kind":"TOWARD_POINT","x":4.0,"y":10.0,"atFraction":0.0}
    ]);
    let (mut config, start, segments) = route_from_json(&source.to_string()).unwrap();
    config.planning_mode = PlanningMode::Replay;
    let mut runtime = AutoRuntime::new(open_field(), config, start, segments, Alliance::Blue);
    assert!(runtime.warm());
    let pose = runtime.runtime_start_pose();
    for time in [0.0, 0.02] {
        let command = loop {
            if let AutoTick::Command(command) = runtime.tick(pose, time, AutoTickInputs::default())
            {
                break command;
            }
        };
        if time > 0.0 {
            assert!(command.omega_rad_ps > 0.0, "{command:?}");
        }
    }
}
