#![allow(clippy::disallowed_methods)]

use tempo_core::ffi::{
    self, CChassisSpeeds, CPoint2d, CPose2d, CReplannerConfig, CRotationKeyframe,
};
use tempo_core::field::{Point2d, Pose2d};
use tempo_core::follower::{FollowerGains, PathFollower, TrajectoryFollower};
use tempo_core::rotation::{HeadingSpec, RotationKeyframe};
use tempo_core::spline::Spline;
use tempo_core::trajectory::{Trajectory, TrajectoryConstraints};

fn trajectory() -> Trajectory {
    turning_trajectory(0.0)
}

fn turning_trajectory(end_heading: f64) -> Trajectory {
    let spline =
        Spline::fit_catmull_rom(&[Point2d::new(0.0, 0.0), Point2d::new(2.0, 0.0)]).unwrap();
    Trajectory::build(
        &spline,
        TrajectoryConstraints {
            max_velocity_mps: 1.0,
            max_acceleration_mps2: 1.0,
            ..TrajectoryConstraints::defaults()
        },
        80,
        &HeadingSpec {
            keyframes: vec![RotationKeyframe {
                at_fraction: 1.0,
                angle_rad: end_heading,
                max_turn_rate_rad_s: None,
                max_turn_acceleration_rad_s2: None,
            }],
            ..HeadingSpec::hold(0.0)
        },
    )
}

fn pid() -> FollowerGains {
    FollowerGains {
        kp_xy: 3.0,
        ki_xy: 1.0,
        kd_xy: 0.0,
        kp_theta: 4.0,
        ki_theta: 1.0,
        kd_theta: 0.0,
    }
}

#[test]
fn standard_bounds_the_integral_a_blocked_robot_winds_up() {
    for (dx, dy) in [(2.0, 0.0), (0.0, 2.0), (1.5, 1.5), (-1.5, 1.5)] {
        let traj = trajectory();
        let start = traj.duration_s();
        let mut follower = TrajectoryFollower::new(traj, pid(), 0.0);
        follower.set_max_angular_velocity(2.0);
        let blocked = Pose2d::new(2.0 - dx, -dy, -1.0);
        for tick in 0..100 {
            let output = follower.tick(blocked, start + tick as f64 * 0.02);
            assert!(output.vx_mps.hypot(output.vy_mps) <= 1.0 + 1e-12);
        }
        let output = follower.tick(Pose2d::new(2.0, 0.0, 0.0), start + 2.0);
        assert!(
            output.vx_mps.hypot(output.vy_mps) < 1e-12,
            "stored translation windup: {output:?}"
        );
        // heading feedback is not saturated, so its integral winds up like
        // any PID's, to at most the turn-rate ceiling's worth of output
        assert!(
            output.omega_rad_ps.abs() <= 2.0 + 1e-12,
            "heading windup past the ceiling: {output:?}"
        );
    }
}

#[test]
fn standard_enabling_integral_does_not_replay_disabled_error() {
    let traj = trajectory();
    let start = traj.duration_s();
    let mut follower = TrajectoryFollower::new(
        traj,
        FollowerGains {
            ki_xy: 0.0,
            ki_theta: 0.0,
            ..pid()
        },
        0.0,
    );
    for tick in 0..100 {
        follower.tick(Pose2d::new(1.9, -0.1, -0.1), start + tick as f64 * 0.02);
    }
    follower.set_gains(pid());
    // the pose on the reference arrives after a 0.2 s gap, so the follower
    // reads it as measured rather than taking in a 14 cm step over a few
    // loops (`SentHistory::observe`)
    let output = follower.tick(Pose2d::new(2.0, 0.0, 0.0), start + 2.2);
    assert!(
        output.vx_mps.hypot(output.vy_mps) < 1e-12,
        "disabled XY integral accumulated: {output:?}"
    );
    assert!(
        output.omega_rad_ps.abs() < 1e-12,
        "disabled heading integral accumulated: {output:?}"
    );
}

#[test]
fn standard_integral_only_can_reach_output_limits() {
    let traj = trajectory();
    let start = traj.duration_s();
    let mut follower = TrajectoryFollower::new(
        traj,
        FollowerGains {
            kp_xy: 0.0,
            ki_xy: 1.0,
            kd_xy: 0.0,
            kp_theta: 0.0,
            ki_theta: 100.0,
            kd_theta: 0.0,
        },
        0.0,
    );
    follower.set_max_angular_velocity(2.0);
    let pose = Pose2d::new(-100.0, 0.0, -1.0);
    follower.tick(pose, start);
    let output = follower.tick(pose, start + 0.02);
    assert!((output.vx_mps.hypot(output.vy_mps) - 1.0).abs() < 1e-12);
    assert!((output.omega_rad_ps - 2.0).abs() < 1e-12);
}

#[test]
fn standard_integral_cancels_a_persistent_velocity_bias() {
    let traj = trajectory();
    let start = traj.duration_s();
    let mut follower = TrajectoryFollower::new(traj, pid(), 0.0);
    let mut pose = Pose2d::new(2.0, 0.0, 0.0);
    for tick in 0..1500 {
        let output = follower.tick(pose, start + tick as f64 * 0.02);
        pose.x_m += (output.vx_mps + 0.12) * 0.02;
        pose.y_m += (output.vy_mps - 0.08) * 0.02;
    }
    assert!(
        (pose.x_m - 2.0).hypot(pose.y_m) < 1e-5,
        "steady bias was not canceled: {pose:?}"
    );
}

#[test]
fn standard_integral_unwinds_when_error_reverses() {
    let traj = trajectory();
    let start = traj.duration_s();
    let mut follower = TrajectoryFollower::new(
        traj,
        FollowerGains {
            kp_xy: 0.0,
            ki_xy: 1.0,
            kd_xy: 0.0,
            kp_theta: 0.0,
            ki_theta: 1.0,
            kd_theta: 0.0,
        },
        0.0,
    );
    follower.set_max_angular_velocity(1.0);
    for tick in 0..100 {
        follower.tick(Pose2d::new(0.0, 0.0, -1.0), start + tick as f64 * 0.02);
    }
    for tick in 100..151 {
        follower.tick(Pose2d::new(4.0, 0.0, 1.0), start + tick as f64 * 0.02);
    }
    let output = follower.tick(Pose2d::new(4.0, 0.0, 1.0), start + 3.04);
    assert!(
        output.vx_mps < 0.0,
        "translation integral retained the old sign: {output:?}"
    );
    assert!(
        output.omega_rad_ps < 0.0,
        "heading integral retained the old sign: {output:?}"
    );
}

#[test]
fn standard_disabling_integral_clears_stored_error_without_rebasing_the_clock() {
    let traj = trajectory();
    let start = traj.duration_s();
    let mut follower = TrajectoryFollower::new(traj, pid(), 0.0);
    for tick in 0..50 {
        follower.tick(Pose2d::new(1.99, 0.01, 0.01), start + tick as f64 * 0.02);
    }
    follower.set_gains(FollowerGains {
        ki_xy: 0.0,
        ki_theta: 0.0,
        ..pid()
    });
    follower.set_gains(pid());
    // read as measured after a 0.2 s gap, as above
    let output = follower.tick(Pose2d::new(2.0, 0.0, 0.0), start + 1.2);
    assert!(output.vx_mps.hypot(output.vy_mps) < 1e-12);
    assert!(output.omega_rad_ps.abs() < 1e-12);
    assert!(follower.is_complete(start + 1.2));
}

#[test]
fn standard_live_integral_gain_changes_preserve_the_output_bound() {
    let traj = trajectory();
    let start = traj.duration_s();
    let mut follower = TrajectoryFollower::new(
        traj,
        FollowerGains {
            kp_xy: 0.0,
            kp_theta: 0.0,
            ..pid()
        },
        0.0,
    );
    follower.set_max_angular_velocity(1.0);
    for tick in 0..11 {
        follower.tick(Pose2d::new(1.0, 0.0, -1.0), start + tick as f64 * 0.02);
    }
    follower.set_gains(FollowerGains {
        kp_xy: 30.0,
        ki_xy: 10.0,
        kp_theta: 30.0,
        ki_theta: 10.0,
        ..pid()
    });
    follower.tick(Pose2d::new(3.0, 0.0, 1.0), start + 0.22);
    follower.set_gains(pid());
    let output = follower.tick(Pose2d::new(2.0, 0.0, 0.0), start + 0.24);
    assert!(
        output.vx_mps.hypot(output.vy_mps) <= 0.1 + 1e-12,
        "gain change restored an oversized translation integral: {output:?}"
    );
    assert!(
        output.omega_rad_ps.abs() <= 0.1 + 1e-12,
        "gain change restored an oversized heading integral: {output:?}"
    );
}

#[test]
fn standard_lowered_heading_limit_bounds_the_integral_rollback() {
    let traj = trajectory();
    let start = traj.duration_s();
    let mut follower = TrajectoryFollower::new(
        traj,
        FollowerGains {
            kp_theta: 0.0,
            ..pid()
        },
        0.0,
    );
    follower.set_max_angular_velocity(1.0);
    for tick in 0..11 {
        follower.tick(Pose2d::new(2.0, 0.0, -1.0), start + tick as f64 * 0.02);
    }
    follower.set_max_angular_velocity(0.1);
    follower.set_gains(FollowerGains {
        kp_theta: 30.0,
        ..pid()
    });
    follower.tick(Pose2d::new(2.0, 0.0, 1.0), start + 0.22);
    follower.set_max_angular_velocity(1.0);
    let output = follower.tick(Pose2d::new(2.0, 0.0, 0.0), start + 0.24);
    assert!(
        output.omega_rad_ps.abs() <= 0.1 + 1e-12,
        "speed-limit change restored an oversized heading integral: {output:?}"
    );
}

#[test]
fn standard_nonadvancing_sample_uses_position_feedback_without_a_derivative_kick() {
    for rewind in [0.0, 0.001, 0.05] {
        let traj = trajectory();
        let start = traj.duration_s() + 1.0;
        let mut follower = TrajectoryFollower::new(traj, FollowerGains::defaults(), 0.0);
        follower.tick(Pose2d::new(2.0, 0.0, 0.0), start);
        let pose = Pose2d::new(2.03, -0.02, 0.04);
        let output = follower.tick(pose, start - rewind);
        let (sin, cos) = pose.theta_rad.sin_cos();
        let field_x = output.vx_mps * cos - output.vy_mps * sin;
        let field_y = output.vx_mps * sin + output.vy_mps * cos;
        let gains = FollowerGains::defaults();
        assert!(
            (field_x + 0.03 * gains.kp_xy).abs() < 1e-12,
            "XY derivative from a nonadvancing sample: {output:?}"
        );
        assert!((field_y - 0.02 * gains.kp_xy).abs() < 1e-12);
        assert!(
            (output.omega_rad_ps + 0.04 * gains.kp_theta).abs() < 1e-12,
            "heading derivative from a nonadvancing sample: {output:?}"
        );
    }
}

#[test]
fn standard_nonadvancing_samples_preserve_the_next_valid_feedback_interval() {
    for rewind in [0.0, 0.001, 0.05] {
        let traj = trajectory();
        let start = traj.duration_s() + 1.0;
        let mut baseline = TrajectoryFollower::new(traj.clone(), pid(), 0.0);
        let mut injected = TrajectoryFollower::new(traj, pid(), 0.0);
        let gains = FollowerGains {
            kd_xy: 0.1,
            kd_theta: 0.1,
            ..pid()
        };
        baseline.set_gains(gains);
        injected.set_gains(gains);
        for tick in 0..20 {
            let time = start + tick as f64 * 0.02;
            let pose = Pose2d::new(1.95 + tick as f64 * 0.001, 0.01, -0.02);
            let expected = baseline.tick(pose, time);
            let actual = injected.tick(pose, time);
            assert_eq!(
                actual.vx_mps.to_bits(),
                expected.vx_mps.to_bits(),
                "next valid XY sample after rewind={rewind}"
            );
            assert_eq!(actual.vy_mps.to_bits(), expected.vy_mps.to_bits());
            assert_eq!(
                actual.omega_rad_ps.to_bits(),
                expected.omega_rad_ps.to_bits()
            );
            injected.tick(Pose2d::new(1.9, -0.02, 0.04), time - rewind);
        }
    }
}

struct NativeStandard(*mut std::ffi::c_void);

impl NativeStandard {
    fn new(latency: f64) -> Self {
        Self::configured(latency, 0.0, FollowerGains::defaults())
    }

    fn configured(latency: f64, end_heading: f64, gains: FollowerGains) -> Self {
        let pack = b"[meta]\nname=\"Timing\"\nyear=2026\nversion=1\n[field]\nlengthM=8.0\nwidthM=4.0\norigin=\"alwaysBlue\"\nsymmetry=\"none\"\n";
        let pack_handle = unsafe { ffi::tempo_load_pack(pack.as_ptr(), pack.len() as u32) };
        assert!(!pack_handle.is_null());
        // CReplannerConfig contains only numeric scalars, raw pointers, and their aggregates.
        let mut config: CReplannerConfig = unsafe { std::mem::zeroed() };
        config.pack = pack_handle;
        config.robot_radius_m = 0.2;
        config.constraints.max_velocity_mps = 1.0;
        config.constraints.max_acceleration_mps2 = 1.0;
        config.constraints.max_centripetal_mps2 = 1.0;
        config.follower_latency_s = latency;
        config.gains.kp_xy = gains.kp_xy;
        config.gains.ki_xy = gains.ki_xy;
        config.gains.kd_xy = gains.kd_xy;
        config.gains.kp_theta = gains.kp_theta;
        config.gains.ki_theta = gains.ki_theta;
        config.gains.kd_theta = gains.kd_theta;
        let keyframe = CRotationKeyframe {
            at_fraction: 1.0,
            angle_rad: end_heading,
            max_turn_rate_rad_s: f64::NAN,
        };
        config.rotation_keyframes_ptr = &keyframe;
        config.rotation_keyframe_count = 1;
        config.start_pose = CPose2d {
            x_m: 1.0,
            y_m: 1.0,
            heading_rad: 0.0,
        };
        config.end_position = CPoint2d { x_m: 3.0, y_m: 1.0 };
        let handle = unsafe { ffi::tempo_replanner_new(&config) };
        unsafe { ffi::tempo_free_pack(pack_handle) };
        assert!(!handle.is_null());
        Self(handle)
    }

    fn tick(&mut self, x: f64, y: f64, heading: f64, time: f64) -> CChassisSpeeds {
        unsafe {
            ffi::tempo_replanner_tick(
                self.0,
                CPose2d {
                    x_m: x,
                    y_m: y,
                    heading_rad: heading,
                },
                time,
                f64::NAN,
            )
        }
    }
}

impl Drop for NativeStandard {
    fn drop(&mut self) {
        unsafe { ffi::tempo_replanner_free(self.0) };
    }
}

#[test]
fn standard_nonadvancing_sample_is_guarded_through_the_c_abi() {
    for rewind in [0.0, 0.001, 0.05] {
        let mut baseline = NativeStandard::new(0.0);
        let mut injected = NativeStandard::new(0.0);
        baseline.tick(3.0, 1.0, 0.0, 4.0);
        injected.tick(3.0, 1.0, 0.0, 4.0);
        let changed = injected.tick(3.03, 0.98, 0.04, 4.0 - rewind);
        let (sin, cos) = 0.04_f64.sin_cos();
        let gains = FollowerGains::defaults();
        assert!((changed.vx_mps * cos - changed.vy_mps * sin + 0.03 * gains.kp_xy).abs() < 1e-12);
        assert!((changed.vx_mps * sin + changed.vy_mps * cos - 0.02 * gains.kp_xy).abs() < 1e-12);
        assert!((changed.omega_rad_ps + 0.04 * gains.kp_theta).abs() < 1e-12);
        let expected = baseline.tick(2.99, 1.0, 0.01, 4.02);
        let actual = injected.tick(2.99, 1.0, 0.01, 4.02);
        assert_eq!(actual.vx_mps.to_bits(), expected.vx_mps.to_bits());
        assert_eq!(actual.vy_mps.to_bits(), expected.vy_mps.to_bits());
        assert_eq!(
            actual.omega_rad_ps.to_bits(),
            expected.omega_rad_ps.to_bits()
        );
    }
}

fn no_feedback() -> FollowerGains {
    FollowerGains {
        kp_xy: 0.0,
        ki_xy: 0.0,
        kd_xy: 0.0,
        kp_theta: 0.0,
        ki_theta: 0.0,
        kd_theta: 0.0,
    }
}

fn feedforward_follower(latency: f64, end_heading: f64) -> TrajectoryFollower {
    let mut follower = TrajectoryFollower::new(turning_trajectory(end_heading), no_feedback(), 0.0);
    follower.set_latency(latency);
    follower
}

#[test]
fn standard_latency_rotates_output_into_the_predicted_body_frame() {
    for latency in [0.0, 0.02, 0.1] {
        for end_heading in [-2.8_f64, -0.5, 0.5, 2.8] {
            for heading in [-3.13, 0.0, 3.13] {
                let mut follower = feedforward_follower(latency, end_heading);
                let first = follower.tick(Pose2d::new(0.0, 0.0, heading), 1.0);
                let output = follower.tick(Pose2d::new(0.0, 0.0, heading), 1.02);
                assert!(output.omega_rad_ps * end_heading.signum() > 0.05);
                // the frame is the heading the robot has when this command acts,
                // `latency` from now: the first command turns it for as much of
                // that window as it is acting, from 1.0 + latency to 1.02 + latency
                let acting = (1.02 + latency) - (1.0 + latency).max(1.02);
                let frame = heading + first.omega_rad_ps * acting;
                let expected = follower.trajectory().sample(1.03 + latency).velocity.dx_m;
                assert!((output.vx_mps - expected * frame.cos()).abs() < 1e-12);
                assert!((output.vy_mps + expected * frame.sin()).abs() < 1e-12);
            }
        }
    }
}

#[test]
fn standard_frame_lead_is_zero_for_live_heading_overrides() {
    let mut follower = feedforward_follower(0.05, 2.8);
    let pose = Pose2d::new(0.0, 0.0, 0.3);
    follower.tick_with_override(pose, 1.0, Some(-2.9));
    let output = follower.tick_with_override(pose, 1.02, Some(2.9));
    let expected = follower.trajectory().sample(1.08).velocity.dx_m;
    assert!((output.vx_mps - expected * 0.3_f64.cos()).abs() < 1e-12);
    assert!((output.vy_mps + expected * 0.3_f64.sin()).abs() < 1e-12);
}

#[test]
fn standard_frame_lead_follows_heading_feedback_past_the_turn_rate_ceiling() {
    // the 0.1 rad/s ceiling shapes the plan, not the command: the first
    // command carries the whole feedback, and the next one's frame is the
    // heading that command turns the robot to over the 20 ms of the latency
    // window it still covers
    let mut follower = feedforward_follower(0.1, 2.8);
    follower.set_max_angular_velocity(0.1);
    let first = follower.tick(Pose2d::new(0.0, 0.0, 0.0), 1.0);
    assert!(first.omega_rad_ps > 0.1);
    let output = follower.tick(Pose2d::new(0.0, 0.0, 1.0), 1.02);
    let expected = follower.trajectory().sample(1.13).velocity.dx_m;
    let frame: f64 = 1.0 + first.omega_rad_ps * 0.02;
    assert!((output.vx_mps - expected * frame.cos()).abs() < 1e-12);
    assert!((output.vy_mps + expected * frame.sin()).abs() < 1e-12);
    assert!(output.vx_mps.hypot(output.vy_mps) <= 1.0 + 1e-12);
}

#[test]
fn standard_frame_lead_uses_the_rebased_trajectory_clock() {
    for rebase in [false, true] {
        let mut follower = feedforward_follower(0.05, 2.8);
        follower.tick(Pose2d::new(0.0, 0.0, 0.0), 1.0);
        follower.tick(Pose2d::new(0.0, 0.0, 0.1), 1.02);
        let mut fresh = feedforward_follower(0.05, 2.8);
        let start = if rebase { 3.0 } else { 0.0 };
        if rebase {
            follower.set_start_time(start);
            fresh.set_start_time(start);
        } else {
            follower.reset_transients();
        }
        let pose = Pose2d::new(0.0, 0.0, 0.7);
        let actual = follower.tick(pose, start + 1.04);
        let expected = fresh.tick(pose, start + 1.04);
        assert_eq!(actual.vx_mps.to_bits(), expected.vx_mps.to_bits());
        assert_eq!(actual.vy_mps.to_bits(), expected.vy_mps.to_bits());
    }
}

#[test]
fn standard_nonadvancing_sample_does_not_change_frame_prediction_history() {
    for rewind in [0.0, 0.001, 0.05] {
        let mut baseline = feedforward_follower(0.05, 0.0);
        let mut injected = feedforward_follower(0.05, 0.0);
        let pose = Pose2d::new(0.0, 0.0, 0.1);
        baseline.tick(pose, 1.0);
        injected.tick(pose, 1.0);
        let changed = injected.tick(Pose2d::new(0.0, 0.0, 0.2), 1.0 - rewind);
        assert!(((-changed.vy_mps).atan2(changed.vx_mps) - 0.2).abs() < 1e-12);
        let pose = Pose2d::new(0.0, 0.0, 0.11);
        let actual = injected.tick(pose, 1.02);
        let expected = baseline.tick(pose, 1.02);
        assert_eq!(actual.vx_mps.to_bits(), expected.vx_mps.to_bits());
        assert_eq!(actual.vy_mps.to_bits(), expected.vy_mps.to_bits());
    }
}

#[test]
fn standard_latency_frame_conversion_reaches_the_c_abi() {
    let mut follower = NativeStandard::configured(0.02, 2.8, no_feedback());
    let output = follower.tick(2.0, 1.0, 0.3, 1.5);
    assert!(output.omega_rad_ps > 0.1);
    let frame = 0.3 + output.omega_rad_ps * 0.02;
    assert!((output.vx_mps - frame.cos()).abs() < 1e-12);
    assert!((output.vy_mps + frame.sin()).abs() < 1e-12);
}

#[test]
fn standard_frame_lead_is_independent_of_heading_derivative() {
    let gains = FollowerGains {
        kd_theta: 0.4,
        ..no_feedback()
    };
    let mut baseline = feedforward_follower(0.05, 2.8);
    let mut shifted = feedforward_follower(0.05, 2.8);
    baseline.set_gains(gains);
    shifted.set_gains(gains);
    baseline.tick(Pose2d::new(0.0, 0.0, 0.0), 1.0);
    shifted.tick(Pose2d::new(0.0, 0.0, 0.2), 1.0);
    let pose = Pose2d::new(0.0, 0.0, 0.01);
    let a = baseline.tick(pose, 1.02);
    let b = shifted.tick(pose, 1.02);
    assert!((a.omega_rad_ps - b.omega_rad_ps).abs() > 0.1);
    assert_eq!(a.vx_mps.to_bits(), b.vx_mps.to_bits());
    assert_eq!(a.vy_mps.to_bits(), b.vy_mps.to_bits());
}

/// a robot that executes each command `delay_ticks` loops after it is sent,
/// held on a stationary reference, from 0.2 m off it.
fn settle_through_delay(latency: f64, delay_ticks: usize) -> Vec<f64> {
    let gains = FollowerGains {
        kp_xy: 8.0,
        ..no_feedback()
    };
    let trajectory = turning_trajectory(0.0);
    let end = trajectory.sample(1e9).position;
    // a clock far past the profile: the reference rests at its end
    let mut follower = TrajectoryFollower::new(trajectory, gains, -100.0);
    follower.set_latency(latency);
    let mut queue = std::collections::VecDeque::from(vec![0.0; delay_ticks]);
    let mut y = end.y_m + 0.2;
    let mut errors = Vec::new();
    for tick in 0..150 {
        let command = follower.tick(Pose2d::new(end.x_m, y, 0.0), tick as f64 * 0.02);
        queue.push_back(command.vy_mps);
        y += queue.pop_front().unwrap() * 0.02;
        errors.push(y - end.y_m);
    }
    errors
}

#[test]
fn feedback_on_the_predicted_pose_settles_a_delayed_robot_without_overshoot() {
    // 100 ms between a command and its motion. Correcting the measured error
    // keeps pushing for 100 ms after the earlier commands already closed it,
    // and at this gain the robot rings 4.7 cm past a 0.2 m step; predicting the pose
    // the commands in flight carry it to settles it from one side.
    let measured = settle_through_delay(0.0, 5);
    let predicted = settle_through_delay(0.1, 5);
    assert!(measured.iter().any(|e| *e < -0.04), "{measured:?}");
    assert!(predicted.iter().all(|e| *e > -1e-9), "{predicted:?}");
    assert!(predicted.last().unwrap().abs() < 1e-3, "{predicted:?}");
}

#[test]
fn commands_in_flight_replay_from_the_measured_heading() {
    use tempo_core::follower::{ChassisSpeeds, SentHistory};
    let mut sent = SentHistory::default();
    let forward = ChassisSpeeds {
        vx_mps: 1.0,
        vy_mps: 0.0,
        omega_rad_ps: 0.0,
    };
    sent.record(0.0, forward);
    sent.record(0.02, forward);
    // 40 ms of latency: at 0.02 the first command acts over [0.04, 0.06) and
    // the second only from 0.06, when a command sent now would take over
    let (dx, dy, dtheta) = sent.in_flight(0.02, 0.04, std::f64::consts::FRAC_PI_2);
    assert!(dx.abs() < 1e-12 && (dy - 0.02).abs() < 1e-12 && dtheta == 0.0);
    // a turning command turns the robot as it drives
    let mut turning = SentHistory::default();
    turning.record(
        0.0,
        ChassisSpeeds {
            vx_mps: 1.0,
            vy_mps: 0.0,
            omega_rad_ps: 1.0,
        },
    );
    let (dx, dy, dtheta) = turning.in_flight(0.0, 0.1, 0.0);
    assert!(
        (dtheta - 0.0).abs() < 1e-12,
        "the command only starts acting at 0.1"
    );
    assert!(dx == 0.0 && dy == 0.0);
    let (dx, dy, dtheta) = turning.in_flight(0.1, 0.1, 0.0);
    assert!((dtheta - 0.1).abs() < 1e-12);
    assert!((dx - 0.1 * 0.05_f64.cos()).abs() < 1e-12 && (dy - 0.1 * 0.05_f64.sin()).abs() < 1e-12);
}
