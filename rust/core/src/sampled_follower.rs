//! Tempo's trajectory follower driven along a recorded reference, with no
//! planner, replanner or auto runtime around it.
//!
//! Comparing followers means giving each the same reference on the same
//! clock. A route's own runtime replans, starts each leg from where the robot
//! stands, and steers live aims from the measured pose, so its reference
//! depends on the robot it drives. A sampled follower takes a reference recorded
//! once and runs only [`TrajectoryFollower`] against it, which is what the
//! follower benchmark in `tests/robot/java_sim` binds to through the
//! test-only `tempo_test_sampled_follower_*_v1` exports.

use crate::follower::{FollowerGains, PathFollower, TrajectoryFollower};
use crate::trajectory::Trajectory;

/// Values per recorded state: `[t_s, x_m, y_m, heading_rad, vx_mps, vy_mps]`.
pub(crate) const STATE_VALUES: usize = 6;

/// A follower over the recorded states in `states` (row-major,
/// [`STATE_VALUES`] values each, times rising from 0), with `gains` (kp, ki,
/// kd on translation, then on heading), the latency it leads by, the speed
/// ceiling its translation command keeps to and the turn-rate ceiling its
/// reference reads. The C ABI reaches it through
/// `tempo_test_sampled_follower_new_v1` in `ffi.rs`.
pub(crate) fn sampled_follower(
    states: &[f64],
    gains: &[f64; 6],
    latency_s: f64,
    max_velocity_mps: f64,
    max_angular_velocity_rad_s: f64,
) -> Result<TrajectoryFollower, String> {
    if states.is_empty() || states.len() % STATE_VALUES != 0 {
        return Err(format!(
            "recorded states hold {} values, not a positive multiple of {STATE_VALUES}",
            states.len()
        ));
    }
    if gains.iter().any(|v| !v.is_finite()) {
        return Err("follower gains must be finite".to_string());
    }
    let rows: Vec<[f64; STATE_VALUES]> = states
        .chunks_exact(STATE_VALUES)
        .map(|row| [row[0], row[1], row[2], row[3], row[4], row[5]])
        .collect();
    let trajectory = Trajectory::from_recorded(&rows, max_velocity_mps).ok_or_else(|| {
        "recorded states are not a finite reference with times rising from 0".to_string()
    })?;
    let gains = FollowerGains {
        kp_xy: gains[0],
        ki_xy: gains[1],
        kd_xy: gains[2],
        kp_theta: gains[3],
        ki_theta: gains[4],
        kd_theta: gains[5],
    };
    let mut follower = TrajectoryFollower::new(trajectory, gains, 0.0);
    follower.set_latency(latency_s);
    follower.set_max_angular_velocity(max_angular_velocity_rad_s);
    Ok(follower)
}
