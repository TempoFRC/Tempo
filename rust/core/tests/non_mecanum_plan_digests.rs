//! Stored swerve and tank plans and their sampled states retain their bits.

use tempo_core::field::Point2d;
use tempo_core::rotation::{HeadingSpec, RotationKeyframe};
use tempo_core::spline::Spline;
use tempo_core::trajectory::{Trajectory, TrajectoryConstraints};

#[test]
fn swerve_and_tank_plans_keep_the_master_digests() {
    for tank in [false, true] {
        let mut digest = 0xcbf2_9ce4_8422_2325u64;
        let mut fold = |bytes: &[u8]| {
            for byte in bytes {
                digest ^= u64::from(*byte);
                digest = digest.wrapping_mul(0x100_0000_01b3);
            }
        };
        for bend in [-2.0, -0.5, 0.0, 0.5, 2.0] {
            let spline = Spline::fit_catmull_rom(&[
                Point2d::new(1.0, 3.0),
                Point2d::new(3.0, 3.0 + bend),
                Point2d::new(7.0, 3.0),
            ])
            .unwrap();
            for speed in [1.0, 4.0] {
                for mode in 0..3 {
                    let mut heading = if mode == 2 {
                        HeadingSpec::face_travel(0.3)
                    } else {
                        HeadingSpec::hold(0.3)
                    }
                    .with_max_angular_velocity(2.0)
                    .with_max_angular_acceleration(3.0);
                    if mode == 1 {
                        heading.keyframes = vec![
                            RotationKeyframe {
                                at_fraction: 0.4,
                                angle_rad: 1.2,
                                max_turn_rate_rad_s: Some(1.0),
                                max_turn_acceleration_rad_s2: None,
                            },
                            RotationKeyframe {
                                at_fraction: 1.0,
                                angle_rad: -0.5,
                                max_turn_rate_rad_s: None,
                                max_turn_acceleration_rad_s2: None,
                            },
                        ];
                    }
                    let constraints = TrajectoryConstraints {
                        max_velocity_mps: speed,
                        max_acceleration_mps2: 3.0,
                        max_centripetal_mps2: 4.0,
                        start_velocity_mps: 0.5,
                        end_velocity_mps: 0.0,
                        max_steer_rate_radps: 0.0,
                        mecanum: None,
                        drive: None,
                    };
                    let plan = if tank {
                        Trajectory::build_differential(&spline, constraints, 50, &[], 0.6, &heading)
                    } else {
                        Trajectory::build(&spline, constraints, 50, &heading)
                    };
                    assert!(plan.duration_s().is_finite());
                    fold(format!("{plan:?}").as_bytes());
                    for index in 0..=500 {
                        let time = index as f64 / 500.0 * plan.duration_s();
                        let state = plan.sample(time);
                        for number in [
                            state.position.x_m,
                            state.position.y_m,
                            state.velocity.dx_m,
                            state.velocity.dy_m,
                            state.acceleration.dx_m,
                            state.acceleration.dy_m,
                            state.target_heading_rad,
                            plan.angular_velocity_at(time),
                        ] {
                            fold(&number.to_bits().to_le_bytes());
                        }
                    }
                }
            }
        }
        let expected = if tank {
            0xf5fd_3d6d_b996_3e96
        } else {
            0xdbe7_f165_8ff1_bfea
        };
        assert_eq!(
            digest,
            expected,
            "{} plan digest",
            if tank { "tank" } else { "swerve" }
        );
    }
}
