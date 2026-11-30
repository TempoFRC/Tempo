use tempo_core::field::{wrap_pi, Point2d};
use tempo_core::rotation::{HeadingSpec, RotationKeyframe};
use tempo_core::spline::Spline;
use tempo_core::trajectory::{Trajectory, TrajectoryConstraints};

#[test]
fn rotation_envelope_covers_wrap_reversals_short_paths_and_moving_starts() {
    for alpha in [0.3, 2.0, 20.0] {
        for omega in [0.5, 3.0, f64::INFINITY] {
            for initial in [-2.0, 0.0, 2.0] {
                for length in [0.0, 0.2, 5.0] {
                    for first_fraction in [0.0, 0.2] {
                        let spline = Spline::fit_catmull_rom(&[
                            Point2d::new(2.0, 4.0),
                            Point2d::new(2.0 + length, 4.0),
                        ])
                        .unwrap();
                        let mut heading = HeadingSpec::hold(3.1)
                            .with_max_angular_velocity(omega)
                            .with_max_angular_acceleration(alpha);
                        heading.initial_angular_velocity_rad_s = initial;
                        heading.keyframes = vec![
                            RotationKeyframe {
                                at_fraction: first_fraction,
                                angle_rad: -3.1,
                                max_turn_rate_rad_s: None,
                                max_turn_acceleration_rad_s2: None,
                            },
                            RotationKeyframe {
                                at_fraction: 0.7,
                                angle_rad: 1.0,
                                max_turn_rate_rad_s: Some(0.7),
                                max_turn_acceleration_rad_s2: None,
                            },
                            RotationKeyframe {
                                at_fraction: 1.0,
                                angle_rad: 2.0,
                                max_turn_rate_rad_s: None,
                                max_turn_acceleration_rad_s2: None,
                            },
                        ];
                        let trajectory = Trajectory::build(
                            &spline,
                            TrajectoryConstraints::defaults(),
                            50,
                            &heading,
                        );
                        let duration = trajectory.duration_s();
                        let context = format!("alpha={alpha}, omega={omega}, initial={initial}, length={length}, first={first_fraction}");
                        assert!(duration.is_finite() && duration > 0.0, "{context}");
                        assert!(
                            (trajectory.angular_velocity_at(0.0) - initial).abs() < 1e-8,
                            "{context}"
                        );
                        let mut previous_time = 0.0;
                        let mut previous_omega = initial;
                        for i in 1..=2000 {
                            let t = duration * (i as f64 / 2000.0).powf(1.17);
                            let current_omega = trajectory.angular_velocity_at(t);
                            let measured_alpha =
                                (current_omega - previous_omega).abs() / (t - previous_time);
                            assert!(
                                measured_alpha <= alpha + 1e-7,
                                "{context}, t={t}, alpha={measured_alpha}"
                            );
                            assert!(
                                current_omega.abs() <= omega.max(initial.abs()) + 1e-8,
                                "{context}, t={t}, omega={current_omega}"
                            );
                            assert!(
                                (trajectory.sample(t).target_heading_rad
                                    - trajectory.heading_at(t))
                                .abs()
                                    < 1e-9,
                                "{context}"
                            );
                            previous_time = t;
                            previous_omega = current_omega;
                        }
                        assert!(
                            wrap_pi(trajectory.heading_at(duration) - 2.0).abs() < 1e-8,
                            "{context}"
                        );
                        assert!(
                            trajectory.angular_velocity_at(duration).abs() < 1e-8,
                            "{context}"
                        );
                    }
                }
            }
        }
    }
}
