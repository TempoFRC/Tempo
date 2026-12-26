//! A swerve drivetrain that answers its commands through two lags.
//!
//! A module's drive motor brings its wheel to the commanded speed and its
//! steering turns the wheel to the commanded direction, each through its own
//! loop. The plant here keeps one wheel speed and one direction of travel in
//! the robot's frame for the whole chassis, each a first-order lag behind
//! the command, and holds each command for the loop it was sent in. A
//! direction more than a quarter turn from the one the wheel faces is
//! reached by reversing the wheel, as a module optimizes its state. The turn
//! rate trails its command by the drive's lag, since the wheels' speeds
//! make it.

#![allow(dead_code)]

use tempo_core::field::Pose2d;
use tempo_core::follower::ChassisSpeeds;

/// The plant's integration step (s): 20 to a 20 ms loop.
const STEP_S: f64 = 0.001;

pub struct SwervePlant {
    pose: Pose2d,
    drive_lag_s: f64,
    steer_lag_s: f64,
    /// the wheel speed (m/s), negative while the wheel runs in reverse
    speed_mps: f64,
    /// the direction the wheel faces in the robot's frame (rad)
    facing_rad: f64,
    omega_rad_s: f64,
    t_s: f64,
}

impl SwervePlant {
    /// A drivetrain at rest at `pose` whose wheel speed trails its commands
    /// by `drive_lag_s` and whose direction of travel by `steer_lag_s`.
    pub fn new(pose: Pose2d, drive_lag_s: f64, steer_lag_s: f64) -> Self {
        Self {
            pose,
            drive_lag_s,
            steer_lag_s,
            speed_mps: 0.0,
            facing_rad: 0.0,
            omega_rad_s: 0.0,
            t_s: 0.0,
        }
    }

    pub fn pose(&self) -> Pose2d {
        self.pose
    }

    /// Move the drivetrain to `pose` without changing its motion.
    pub fn set_pose(&mut self, pose: Pose2d) {
        self.pose = pose;
    }

    pub fn t_s(&self) -> f64 {
        self.t_s
    }

    /// The speed the robot moves at (m/s).
    pub fn speed_mps(&self) -> f64 {
        self.speed_mps.abs()
    }

    /// Hold `command`, robot frame, for `dt_s` and return the pose after it.
    pub fn step(&mut self, command: ChassisSpeeds, dt_s: f64) -> Pose2d {
        let told_mps = command.vx_mps.hypot(command.vy_mps);
        let steps = (dt_s / STEP_S).round().max(1.0) as usize;
        let step = dt_s / steps as f64;
        let closes = |lag_s: f64| {
            if lag_s > 0.0 {
                1.0 - (-step / lag_s).exp()
            } else {
                1.0
            }
        };
        let (drive, steer) = (closes(self.drive_lag_s), closes(self.steer_lag_s));
        for _ in 0..steps {
            // a command with no direction leaves the wheel facing as it is
            let (speed, turn) = if told_mps > 1e-6 {
                let way = command.vy_mps.atan2(command.vx_mps);
                let turn = wrap(way - self.facing_rad);
                if turn.abs() > std::f64::consts::FRAC_PI_2 {
                    (-told_mps, wrap(turn + std::f64::consts::PI))
                } else {
                    (told_mps, turn)
                }
            } else {
                (0.0, 0.0)
            };
            self.speed_mps += (speed - self.speed_mps) * drive;
            self.facing_rad += turn * steer;
            self.omega_rad_s += (command.omega_rad_ps - self.omega_rad_s) * drive;
            let travel = self.pose.theta_rad + self.facing_rad;
            self.pose = Pose2d {
                x_m: self.pose.x_m + self.speed_mps * travel.cos() * step,
                y_m: self.pose.y_m + self.speed_mps * travel.sin() * step,
                theta_rad: self.pose.theta_rad + self.omega_rad_s * step,
            };
        }
        self.t_s += dt_s;
        self.pose
    }
}

fn wrap(angle: f64) -> f64 {
    let turn = std::f64::consts::TAU;
    let wrapped = (angle + std::f64::consts::PI).rem_euclid(turn) - std::f64::consts::PI;
    if wrapped.is_finite() {
        wrapped
    } else {
        0.0
    }
}
