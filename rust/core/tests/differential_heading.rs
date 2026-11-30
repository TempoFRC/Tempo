//! Differential references follow geometric tangents independently of yaw targets.

use tempo_core::field::{wrap_pi, Point2d};
use tempo_core::rotation::{HeadingSpec, RotationKeyframe};
use tempo_core::spline::Spline;
use tempo_core::trajectory::{Trajectory, TrajectoryConstraints};

#[test]
fn tank_heading_ignores_holonomic_limits_and_keyframes_at_low_speed() {
    for speed in [0.001, 0.05, 0.5, 3.0] {
        for cap in [0.01, 1.0, f64::INFINITY] {
            for face_travel in [false, true] {
                let spline =
                    Spline::fit_catmull_rom(&[Point2d::new(1.0, 1.0), Point2d::new(1.0, 3.0)])
                        .unwrap();
                let mut heading = HeadingSpec::hold(0.0)
                    .with_max_angular_velocity(cap)
                    .with_max_angular_acceleration(0.2);
                heading.face_travel = face_travel;
                heading.keyframes.push(RotationKeyframe {
                    at_fraction: 1.0,
                    angle_rad: -1.0,
                    max_turn_rate_rad_s: Some(0.01),
                    max_turn_acceleration_rad_s2: None,
                });
                let constraints = TrajectoryConstraints {
                    max_velocity_mps: speed,
                    ..TrajectoryConstraints::defaults()
                };
                let plan =
                    Trajectory::build_differential(&spline, constraints, 50, &[], 0.6, &heading);
                for fraction in [0.0, 0.1, 0.5, 0.9, 1.0] {
                    let state = plan.sample(fraction * plan.duration_s());
                    assert!(
                        wrap_pi(state.target_heading_rad - std::f64::consts::FRAC_PI_2).abs() < 1e-12,
                        "speed={speed} cap={cap} face_travel={face_travel} fraction={fraction}: {state:?}"
                    );
                }
                let plain = Trajectory::build_differential(
                    &spline,
                    constraints,
                    50,
                    &[],
                    0.6,
                    &HeadingSpec::face_travel(0.0),
                );
                assert_eq!(plan.duration_s().to_bits(), plain.duration_s().to_bits());
            }
        }
    }
}
