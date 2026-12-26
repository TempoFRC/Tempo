// follower: the trajectory-tracking control loop.
//
// every 20ms during autonomous, this module runs. It reads the robot's
// current pose (supplied by the caller from odometry and vision fusion)
// and returns ChassisSpeeds, the velocity command the drivetrain should
// execute this cycle. The target budget is under 100 µs per call.
//
// Control strategy:
//
//   1. Feedforward. Look up where the trajectory expects the robot to be
//      at the current time. That gives a target pose, target velocity, and
//      target acceleration. Command the target velocity as a baseline;
//      this is what the trajectory model predicts should work.
//
//   2. Feedback (PID). The robot won't be exactly where predicted; it
//      drifts. Compare actual to target pose. Run each axis (x, y, theta)
//      through a PID controller to produce a correcting velocity.
//
//   3. Sum. commanded = feedforward + feedback.
//
//   4. Rotate. The trajectory is in the field frame ("+X is toward red
//      alliance"). ChassisSpeeds to the drivetrain is in the robot frame
//      ("+X is robot-forward"). Apply the inverse rotation by the robot's
//      current heading.
//
// Followers emit robot-frame ChassisSpeeds. Downstream drivetrain
// kinematics converts those speeds into wheel or module commands. Each
// follower's holonomic or differential constraints still apply.

use serde::{Deserialize, Serialize};

use crate::field::wrap_pi;
// single pose type for the crate (heading field is `theta_rad`). Re-exported so
// `crate::follower::Pose2d` keeps resolving for downstream modules.
pub use crate::field::Pose2d;
use crate::portable_math::PortableMath;
use crate::trajectory::{Trajectory, TrajectoryState, DEFAULT_CENTRIPETAL_MPS2};
// public types

/// Chassis velocity command in the robot frame.
///   vx_mps: linear velocity in robot's forward direction
///   vy_mps: linear velocity in robot's left direction (per WPILib convention)
///   omega_rad_ps: angular velocity, CCW positive
///
/// this is what the Java drivetrain ingests and applies.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ChassisSpeeds {
    pub vx_mps: f64,
    pub vy_mps: f64,
    pub omega_rad_ps: f64,
}

impl ChassisSpeeds {
    pub const ZERO: Self = Self {
        vx_mps: 0.0,
        vy_mps: 0.0,
        omega_rad_ps: 0.0,
    };
}

/// PID gains for the follower's three axes (two linear + one angular).
/// a position-P controller covers most FRC use; the I and D terms are here
/// for the rest. Ki is typically 0; Kd damps oscillation on a twitchy
/// drivetrain.
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct FollowerGains {
    pub kp_xy: f64,
    pub ki_xy: f64,
    pub kd_xy: f64,
    pub kp_theta: f64,
    pub ki_theta: f64,
    pub kd_theta: f64,
}

impl FollowerGains {
    pub fn is_finite(self) -> bool {
        [
            self.kp_xy,
            self.ki_xy,
            self.kd_xy,
            self.kp_theta,
            self.ki_theta,
            self.kd_theta,
        ]
        .iter()
        .all(|value| value.is_finite())
    }

    /// a starting point for a swerve drivetrain; teams tune from here. The
    /// proportional gains sit between PathPlanner's documented 5 and Choreo's
    /// 10 (7.5 on heading): on the example swerve's maple-sim drivetrain with
    /// its 20 ms `followerLatency`, 8 and 6 tracked tightest across nominal
    /// running, 60 and 100 ms of added command delay, pose noise, a push and
    /// a 9 V bus (tests/robot/java_sim FollowerBench). No derivative term: on
    /// a 20 ms loop it differentiates pose noise into the command, and the
    /// feedback on the predicted pose already damps the delay.
    pub fn defaults() -> Self {
        Self {
            kp_xy: 8.0,
            ki_xy: 0.0,
            kd_xy: 0.0,
            kp_theta: 6.0,
            ki_theta: 0.0,
            kd_theta: 0.0,
        }
    }
}

/// How long a drivetrain takes to answer a command (s): its wheel speed,
/// and the direction it travels in. A swerve module's drive motor and its
/// steering answer through separate loops, so the two differ; a drivetrain
/// with one known lag has it as both ([`Self::one`]).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Lags {
    /// how far the wheel speed trails the speed commanded
    pub drive_s: f64,
    /// how far the direction of travel trails the direction commanded
    pub steer_s: f64,
}

impl Lags {
    /// `lag_s` for the wheel speed and the direction of travel alike.
    pub const fn one(lag_s: f64) -> Self {
        Self {
            drive_s: lag_s,
            steer_s: lag_s,
        }
    }

    /// Whether the direction of travel answers a command after a different
    /// time than the wheel speed does.
    fn differ(self) -> bool {
        self.drive_s != self.steer_s
    }

    /// Each lag as a time a command can act after: finite and not negative.
    fn usable(self) -> Self {
        let usable = |lag_s: f64| {
            if lag_s.is_finite() {
                lag_s.max(0.0)
            } else {
                0.0
            }
        };
        Self {
            drive_s: usable(self.drive_s),
            steer_s: usable(self.steer_s),
        }
    }
}

impl From<f64> for Lags {
    fn from(lag_s: f64) -> Self {
        Self::one(lag_s)
    }
}

// the Follower

/// tracks timed position and heading with PID and velocity feedforward.
#[derive(Debug)]
pub struct TrajectoryFollower {
    trajectory: Trajectory,
    gains: FollowerGains,
    endpoint_hold: bool,

    /// wall-clock time at which this follower started. Subsequent ticks
    /// compute relative time as (now - start_time).
    start_time_s: f64,

    pause_started_s: Option<f64>,

    /// Integrator state for the I terms. Reset on construction.
    integrator_x_m_s: f64,
    integrator_y_m_s: f64,
    integrator_theta_rad_s: f64,

    /// last-tick error for computing the D term via finite difference.
    /// Some for the second tick onward; None on the first tick (D term
    /// skipped that cycle).
    last_error: Option<PoseError>,
    last_tick_time_s: Option<f64>,

    /// the drivetrain's max linear speed (m/s), the trajectory's configured
    /// `max_velocity_mps`. Linear commands, including PID catch-up, are clamped to
    /// this configured ceiling to limit downstream wheel desaturation that can
    /// distort heading. Actual drivetrain capability can be lower than the setting.
    max_speed_mps: f64,

    /// sensor + actuation latency (s) the follower leads its feedforward by, on top of
    /// the always-applied half-tick midpoint. The robot's measured pose is stale and the
    /// command takes effect a loop later, so the feedforward is sampled at
    /// `t + dt/2 + latency_s`, describing where the robot should be when the command
    /// lands. This cancels the residual along-track lag (~v·latency) left after the
    /// midpoint correction. 0 (default) = midpoint only (already sub-mm against an ideal
    /// drivetrain); set it to the robot's measured control latency (typically one or two
    /// loop periods). Position feedback compares the pose and the reference at
    /// `t + latency_s`, the instant this tick's command starts to act, with the
    /// measured pose carried forward by the commands already sent.
    /// standard control also uses the profile's angular feedforward to predict
    /// the body frame at actuation. A live heading override leads by its own
    /// recent rate.
    latency_s: f64,
    /// the lead (s) of the feedforward's direction, where the direction the
    /// drivetrain travels in answers a command sooner or later than its
    /// wheel speed does ([`PathFollower::lead_direction_by`]); `latency_s`
    /// otherwise
    steer_latency_s: f64,
    /// the latency the follower started under, which the clock of a plan
    /// from rest waits ([`Self::rest_lead_s`]), and whether a lead found on
    /// the way has set that clock back ([`PathFollower::lead_by`])
    rest_latency_s: f64,
    clock_set_back: bool,
    /// the drivetrain's lag behind the commands, measured on the way, that
    /// braking for the end allows for ([`PathFollower::brake_for_lag`])
    brake_lag_s: f64,

    /// heading target the previous tick tracked (override or baked profile),
    /// `None` before the first tick and after a clock rebase. The D term
    /// reads the step between it and this tick's target; see
    /// [`heading_error_rate`].
    last_target_heading_rad: Option<f64>,
    /// whether that heading came from a per-tick override. The override's
    /// feedforward differences two overridden headings, never an override
    /// against the baked profile it replaced.
    last_heading_overridden: bool,
    /// the override's recent turn rate, low-passed with a one-tick time
    /// constant: differencing a heading measured from a noisy pose amplifies
    /// the noise by 1/dt, and half of each tick's new rate keeps most of the
    /// lead while halving that.
    override_rate_rad_s: f64,
    /// the chassis turn-rate ceiling (rad/s) the planned heading keeps to; see
    /// [`PathFollower::set_max_angular_velocity`].
    max_omega_rad_s: f64,
    /// the commands sent to the drivetrain, newest last: the motion still in
    /// flight between a measurement and the moment this tick's command acts.
    /// The follower records its own output; a caller that changes the command
    /// after the follower (a blend, a ramp, a hold) hands over what it really
    /// sent through [`PathFollower::use_sent_history`].
    sent: SentHistory,
    /// whether the commands pass through a bound on their change
    /// ([`PathFollower::bound_output`])
    output_bounded: bool,
    /// the feedforward of the last tick and its time: the field-frame
    /// velocity and the turn rate the reference asks for where the command
    /// acts ([`PathFollower::feedforward`])
    fed_forward: Option<(f64, [f64; 3])>,
    /// whether the trajectory starts with zero speed ([`Self::rest_lead_s`])
    starts_still: bool,
    /// how long the clock has waited for a robot behind its reference (s)
    waited_s: f64,
    /// the trajectory's speed at its end, which the braking ceiling on the
    /// command slows to
    end_speed_mps: f64,
}

/// one command sent to the drivetrain, robot frame, with the time it was
/// issued.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
struct SentCommand {
    at_s: f64,
    vx_mps: f64,
    vy_mps: f64,
    omega_rad_s: f64,
}

/// commands kept for the in-flight prediction: enough to span the 0.1 s
/// latency ceiling at a 20 ms loop, plus the one acting at the window's start.
const SENT_HISTORY: usize = 8;

/// The fraction of the trajectory's speed ceiling the follower clamps its
/// field-frame command to. With unit roundoff `u = EPSILON / 2`, the clamp
/// (`sqrt` of a sum of squares, a quotient and two products) leaves a norm
/// within `(1 + 5u)` of its target, and each turn between the field and
/// robot frames (correctly rounded sine and cosine, two products and a sum
/// per component) within `(1 + 7u)`. The command reaches
/// `output_limit::bounded` after two turns, at most `s (1 - 32u) (1 + 19u)`
/// to first order for a ceiling `s`, below the `s (1 - 6.5u)` its squared
/// comparison certifies, so the limiter keeps the command's bits and skips
/// its `hypot`. The inset is 3.6e-15 of the ceiling.
const SPEED_CAP_INSET: f64 = 1.0 - 16.0 * f64::EPSILON;

/// how far behind its reference a robot is held to the plan's speed before a
/// tight bend (m). Tracking a plan with a healthy drivetrain stays about this
/// close.
const BEHIND_M: f64 = 0.02;
/// how far behind its reference the path clock starts to wait for a robot
/// before a tight bend (m)
const WAIT_BEHIND_M: f64 = 0.10;
/// a robot further behind its reference than this drives freely (m): the
/// route replans about here, and a drivetrain that never reaches the plan's
/// acceleration needs its full command to be measured
const LOST_M: f64 = 0.5;
/// the longest a plan's clock waits in all (s), so a robot that never closes
/// the gap still reaches the plan's end
const MOST_WAIT_S: f64 = 0.2;
/// a bend is tight where the plan takes it at this share of its acceleration
/// limit sideways
const TIGHT_BEND_SHARE: f64 = 0.8;

/// The last few commands sent to the drivetrain, oldest first, the motion
/// they still carry, and the pose they and the measurements agree on
/// ([`Self::observe`]). Fixed arrays, so recording allocates nothing.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct SentHistory {
    commands: [SentCommand; SENT_HISTORY],
    len: usize,
    observer: PoseObserver,
}

/// time constant (s) of the observer's running innovation statistics: 25
/// loops at 20 ms.
const OBSERVER_STATS_S: f64 = 0.5;
/// the longest time constant (s) the observed pose may trail the measurement
/// with. At a 20 ms loop each measurement moves the estimate at least 29% of
/// the way to it, so an error the commands did not cause is taken in within
/// a few loops however noisy the measurement is.
const OBSERVER_MAX_LAG_S: f64 = 0.05;
/// motion (m/s, and rad/s for heading) the commands are allowed to leave
/// unexplained before the measurement counts as noisy: 1 mm and 1 mrad per
/// 20 ms loop. Measurement jitter below this is passed through unfiltered.
const OBSERVER_MODEL_SPEED: f64 = 0.05;
/// a single-tick change of the measured position beyond this (m) is a jump
/// in the pose estimate, farther than the robot can move in one loop
/// ([`is_pose_jump`]).
pub(crate) const POSE_JUMP_THRESHOLD_M: f64 = 0.75;
/// the heading twin of [`POSE_JUMP_THRESHOLD_M`] (rad), for the observer.
const OBSERVER_JUMP_RAD: f64 = 0.5;

/// Whether the measured position moved from `from` to `to` by more than
/// [`POSE_JUMP_THRESHOLD_M`] in one tick: a jump in the pose estimate. The
/// replanner relocalizes on it, its achieved-speed filter skips it, and the
/// observed pose ([`SentHistory::observe`]) starts again from it, all from
/// this one test.
pub(crate) fn is_pose_jump(from: Pose2d, to: Pose2d) -> bool {
    let dx = to.x_m - from.x_m;
    let dy = to.y_m - from.y_m;
    (dx * dx + dy * dy).sqrt() > POSE_JUMP_THRESHOLD_M
}
/// a gap (s) between measurements after which the estimate starts again from
/// the measurement, the follower's own loop-time ceiling.
const OBSERVER_GAP_S: f64 = 0.1;

/// The pose estimate the follower feeds back on: the last estimate carried by
/// the commands sent, corrected toward each measurement by a gain set from how
/// noisy the measurements have been. See [`SentHistory::observe`].
#[derive(Debug, Clone, Copy, Default, PartialEq)]
struct PoseObserver {
    /// time of the last measurement taken in; `None` before the first and
    /// after a restart
    at_s: Option<f64>,
    /// that measurement, x, y and heading
    measured: [f64; 3],
    /// the estimate at that time
    estimate: [f64; 3],
    /// the last innovation: the step between two measurements less the
    /// motion the commands account for over it
    innovation: Option<[f64; 3]>,
    /// running mean square of the step from one innovation to the next, per
    /// translation axis, and its heading twin
    step_xy: f64,
    step_th: f64,
    /// running mean square of the innovation, per translation axis, and its
    /// heading twin
    power_xy: f64,
    power_th: f64,
}

/// the steady-state Kalman gain of a random walk with per-step variance
/// `q` seen through white noise of variance `r`: the positive root of
/// `r k^2 + q k - q = 0`, written so that `r = 0` gives exactly 1.
fn random_walk_gain(q: f64, r: f64) -> f64 {
    if r.is_nan() || r <= 0.0 {
        return 1.0;
    }
    if q.is_nan() || q <= 0.0 {
        return 0.0;
    }
    let gain = 2.0 * q / (q + (q * q + 4.0 * q * r).sqrt());
    if gain.is_finite() {
        gain.clamp(0.0, 1.0)
    } else {
        1.0
    }
}

impl PoseObserver {
    /// the gain for one axis group from its running statistics. An
    /// innovation is `d_k = n_k - n_(k-1) + m_k`, the step of white
    /// measurement noise `n` of variance `r` plus the motion `m` the commands
    /// leave unexplained, which is smooth. `E[(d_k - d_(k-1))^2]` is then
    /// `6 r` plus the far smaller square of `m`'s own step, and `E[d_k^2]` is
    /// `2 r + q`. Noise up to the unexplained-motion floor counts as none, so
    /// a clean measurement keeps a gain of exactly 1.
    fn gain(power: f64, step: f64, floor: f64, least: f64) -> f64 {
        let noise = step / 6.0;
        let r = (noise - floor).max(0.0);
        if r == 0.0 {
            return 1.0;
        }
        let q = (power - 2.0 * noise).max(floor);
        random_walk_gain(q, r).max(least)
    }
}

impl SentHistory {
    /// The last command constrains the wheel step over the actual elapsed time.
    pub(crate) fn recent_command(&self, now_s: f64) -> Option<(f64, ChassisSpeeds)> {
        self.latest().filter(|(at, _)| now_s > *at)
    }

    /// the command sent `back` commands before the newest, and when
    pub(crate) fn before_latest(&self, back: usize) -> Option<(f64, ChassisSpeeds)> {
        let index = self.len.checked_sub(1 + back)?;
        let sent = self.commands[index];
        Some((
            sent.at_s,
            ChassisSpeeds {
                vx_mps: sent.vx_mps,
                vy_mps: sent.vy_mps,
                omega_rad_ps: sent.omega_rad_s,
            },
        ))
    }

    pub(crate) fn latest(&self) -> Option<(f64, ChassisSpeeds)> {
        self.len.checked_sub(1).map(|index| {
            let sent = self.commands[index];
            (
                sent.at_s,
                ChassisSpeeds {
                    vx_mps: sent.vx_mps,
                    vy_mps: sent.vy_mps,
                    omega_rad_ps: sent.omega_rad_s,
                },
            )
        })
    }
    /// The pose the follower feeds back on at `now_s`, given the measured
    /// `pose`: the last estimate carried forward by the commands that acted
    /// since it ([`Self::moved`], each acting `lags` after it was sent),
    /// moved toward the measurement by a gain from 1 down to
    /// `dt / (dt + 0.05 s)`.
    ///
    /// The gain is the steady-state Kalman gain for the noise the
    /// measurements have shown over the last half second: the high-frequency
    /// part of the step between measurements that the commands do not
    /// explain, which white pose noise and a camera's corrections produce and
    /// a drivetrain lagging its commands, a push or an added delay do not. A
    /// measurement that agrees with the commands to within 1 mm per 20 ms
    /// loop is returned bit for bit, so a clean pose estimate reaches the
    /// follower untouched; 2 cm of white noise per loop is taken in at about
    /// 29% a loop, where a kp of 8 on the measurement makes 0.16 m/s of
    /// command noise.
    ///
    /// A measurement that jumped from the last one ([`is_pose_jump`], the
    /// test the replanner relocalizes on), one 0.75 m or 0.5 rad from where
    /// the commands carried the estimate, a gap of more than 0.1 s, a clock
    /// that stepped back, or a step the kept commands do not cover starts
    /// again from the measurement. A second call at the same time with the same pose
    /// returns the same estimate, so the auto runtime, a leg's replanner and
    /// its followers, which each hold a copy of this record, agree; a
    /// different pose at the same time is returned as measured.
    pub fn observe(&mut self, now_s: f64, pose: Pose2d, lags: impl Into<Lags>) -> Pose2d {
        let lags: Lags = lags.into();
        let lag_s = lags.drive_s;
        let measured = [pose.x_m, pose.y_m, pose.theta_rad];
        if !(now_s.is_finite() && measured.iter().all(|v| v.is_finite())) {
            return pose;
        }
        let observer = &mut self.observer;
        let restart = match observer.at_s {
            Some(at_s) if now_s == at_s => {
                return if measured == observer.measured {
                    Pose2d {
                        x_m: observer.estimate[0],
                        y_m: observer.estimate[1],
                        theta_rad: observer.estimate[2],
                    }
                } else {
                    pose
                };
            }
            Some(at_s) => now_s < at_s || now_s - at_s > OBSERVER_GAP_S,
            None => true,
        };
        let restarted = PoseObserver {
            at_s: Some(now_s),
            measured,
            estimate: measured,
            ..PoseObserver::default()
        };
        if restart {
            self.observer = restarted;
            return pose;
        }
        let at_s = observer.at_s.unwrap_or(now_s);
        let dt = now_s - at_s;
        // the commands explain the step only once the oldest kept one acted
        // by the previous measurement: before that, at a route's first loops,
        // the robot moved on commands this record never saw
        let lag = if lag_s.is_finite() {
            lag_s.max(0.0)
        } else {
            0.0
        };
        if self.len == 0 || self.commands[0].at_s + lag > at_s {
            self.observer = restarted;
            return pose;
        }
        let (mx, my, mth) = self.moved(at_s, now_s, lags, self.observer.estimate[2]);
        let observer = &mut self.observer;
        let innovation = [
            measured[0] - (observer.measured[0] + mx),
            measured[1] - (observer.measured[1] + my),
            wrap_pi(measured[2] - (observer.measured[2] + mth)),
        ];
        let predicted = [
            observer.estimate[0] + mx,
            observer.estimate[1] + my,
            observer.estimate[2] + mth,
        ];
        let correction = [
            measured[0] - predicted[0],
            measured[1] - predicted[1],
            wrap_pi(measured[2] - predicted[2]),
        ];
        let previous = Pose2d {
            x_m: observer.measured[0],
            y_m: observer.measured[1],
            theta_rad: observer.measured[2],
        };
        if is_pose_jump(previous, pose)
            || correction[0].hypot_p(correction[1]) > POSE_JUMP_THRESHOLD_M
            || correction[2].abs() > OBSERVER_JUMP_RAD
        {
            self.observer = restarted;
            return pose;
        }
        let weight = (dt / OBSERVER_STATS_S).min(1.0);
        if let Some(previous) = observer.innovation {
            let step = [
                innovation[0] - previous[0],
                innovation[1] - previous[1],
                innovation[2] - previous[2],
            ];
            let step_xy = 0.5 * (step[0] * step[0] + step[1] * step[1]);
            let power_xy = 0.5 * (innovation[0] * innovation[0] + innovation[1] * innovation[1]);
            observer.step_xy += weight * (step_xy - observer.step_xy);
            observer.power_xy += weight * (power_xy - observer.power_xy);
            observer.step_th += weight * (step[2] * step[2] - observer.step_th);
            observer.power_th += weight * (innovation[2] * innovation[2] - observer.power_th);
        }
        observer.innovation = Some(innovation);
        observer.measured = measured;
        observer.at_s = Some(now_s);
        let floor = (OBSERVER_MODEL_SPEED * dt).powi(2);
        let least = dt / (dt + OBSERVER_MAX_LAG_S);
        let gain_xy = PoseObserver::gain(observer.power_xy, observer.step_xy, floor, least);
        let gain_th = PoseObserver::gain(observer.power_th, observer.step_th, floor, least);
        observer.estimate = [
            if gain_xy == 1.0 {
                measured[0]
            } else {
                predicted[0] + gain_xy * correction[0]
            },
            if gain_xy == 1.0 {
                measured[1]
            } else {
                predicted[1] + gain_xy * correction[1]
            },
            if gain_th == 1.0 {
                measured[2]
            } else {
                wrap_pi(predicted[2] + gain_th * correction[2])
            },
        ];
        Pose2d {
            x_m: observer.estimate[0],
            y_m: observer.estimate[1],
            theta_rad: observer.estimate[2],
        }
    }

    /// record `command`, issued at `at_s`. A command at the time of the newest
    /// replaces it: the same loop sending a corrected command.
    pub fn record(&mut self, at_s: f64, command: ChassisSpeeds) {
        if !(at_s.is_finite()
            && command.vx_mps.is_finite()
            && command.vy_mps.is_finite()
            && command.omega_rad_ps.is_finite())
        {
            return;
        }
        let entry = SentCommand {
            at_s,
            vx_mps: command.vx_mps,
            vy_mps: command.vy_mps,
            omega_rad_s: command.omega_rad_ps,
        };
        if self.len > 0 && self.commands[self.len - 1].at_s == at_s {
            self.commands[self.len - 1] = entry;
            return;
        }
        if self.len > 0 && self.commands[self.len - 1].at_s > at_s {
            // a clock that stepped back starts a new history
            self.len = 0;
        }
        if self.len == SENT_HISTORY {
            self.commands.copy_within(1.., 0);
            self.len -= 1;
        }
        self.commands[self.len] = entry;
        self.len += 1;
    }

    /// start the observed pose again from `pose`, measured at `now_s`.
    pub(crate) fn restart_observer(&mut self, now_s: f64, pose: Pose2d) {
        self.observer = PoseObserver::default();
        self.observe(now_s, pose, 0.0);
    }

    /// forget the commands and start the observed pose again from the next
    /// measurement.
    pub fn clear(&mut self) {
        self.len = 0;
        self.observer = PoseObserver::default();
    }

    pub fn is_empty(&self) -> bool {
        self.len == 0
    }

    /// move every stored time by `offset_s` (a clock jump).
    pub fn shift(&mut self, offset_s: f64) {
        for command in &mut self.commands[..self.len] {
            command.at_s += offset_s;
        }
        self.observer.at_s = self.observer.at_s.map(|at_s| at_s + offset_s);
    }

    /// motion (dx, dy, dtheta), field frame, that the commands already sent
    /// still produce between `now_s` and `now_s + lag_s`, when a command sent
    /// now takes over, for a robot facing `heading_rad` at `now_s`. A command
    /// issued at `s` drives the robot over `[s + lag, s_next + lag)`; it is
    /// replayed from the measured heading, turning as it goes, since a robot-
    /// frame command moves the robot along its heading of the moment. Time
    /// before the oldest kept command adds nothing.
    ///
    /// Where the direction of travel answers after a different lag than the
    /// wheel speed ([`Lags`]), the motion runs to `now_s + lags.drive_s` at
    /// the speed of the command the wheels have reached, along the direction
    /// of the command the steering has reached ([`Self::in_flight_toward`]).
    pub fn in_flight(
        &self,
        now_s: f64,
        lags: impl Into<Lags>,
        heading_rad: f64,
    ) -> (f64, f64, f64) {
        self.in_flight_toward(now_s, lags, heading_rad, None)
    }

    /// [`Self::in_flight`] for a caller about to send a command along
    /// `next_way`, a field-frame direction of any length. A steering that
    /// answers sooner than the drive turns the travel toward the command
    /// being sent now before the wheels have reached its speed, so the last
    /// `lags.drive_s - lags.steer_s` of the motion in flight runs along that
    /// command's direction; without one it keeps the newest sent command's.
    pub fn in_flight_toward(
        &self,
        now_s: f64,
        lags: impl Into<Lags>,
        heading_rad: f64,
        next_way: Option<[f64; 2]>,
    ) -> (f64, f64, f64) {
        let lags: Lags = lags.into();
        if !lags.differ() {
            return self.in_flight_components::<true>(now_s, lags.drive_s, heading_rad);
        }
        if lags.drive_s.is_nan() || lags.drive_s <= 0.0 || self.len == 0 || !now_s.is_finite() {
            return (0.0, 0.0, 0.0);
        }
        self.replay(
            now_s,
            now_s + lags.drive_s,
            lags.usable(),
            heading_rad,
            now_s,
            next_way,
        )
    }

    /// The turn still carried by sent commands, independent of their translation.
    pub(crate) fn in_flight_rotation(&self, now_s: f64, lag_s: f64) -> f64 {
        self.in_flight_components::<false>(now_s, lag_s, 0.0).2
    }

    /// The motion (dx, dy, dtheta), field frame, over `[from_s, to_s]` of a
    /// robot facing `heading_rad` at `from_s` whose wheels reach a command's
    /// speed and turn rate `lags.drive_s` after it was sent and whose travel
    /// reaches its direction `lags.steer_s` after: at each instant the speed
    /// of one command along the direction of another. A direction more than
    /// a quarter turn from the travel is reached by reversing the wheels, so
    /// the robot keeps the way it moves until the speed of that command
    /// arrives. A command at rest names no direction and leaves the one
    /// before it. Commands stamped after `sent_by_s` have not been sent; the
    /// direction of the one about to be, `next_way` in the field frame,
    /// takes over `lags.steer_s` after `sent_by_s` where it is given. Time
    /// before the oldest kept command's speed arrives adds nothing.
    fn replay(
        &self,
        from_s: f64,
        to_s: f64,
        lags: Lags,
        heading_rad: f64,
        sent_by_s: f64,
        next_way: Option<[f64; 2]>,
    ) -> (f64, f64, f64) {
        let (mut dx, mut dy, mut dtheta) = (0.0, 0.0, 0.0);
        let sent = self.commands[..self.len].partition_point(|command| command.at_s <= sent_by_s);
        if sent == 0 || !(from_s.is_finite() && to_s.is_finite()) || to_s <= from_s {
            return (dx, dy, dtheta);
        }
        let commands = &self.commands[..sent];
        let next_way = next_way.and_then(|[x, y]| {
            let length = x.hypot_p(y);
            (length > 1e-9 && length.is_finite()).then(|| [x / length, y / length])
        });
        // the commands whose speed and whose direction have arrived by `at`:
        // how many, counted from the oldest
        let arrived =
            |at: f64, lag_s: f64| commands.partition_point(|command| command.at_s + lag_s <= at);
        let mut speeds = arrived(from_s, lags.drive_s);
        let mut ways = arrived(from_s, lags.steer_s);
        // whether the direction of the command about to be sent has arrived
        let mut next_arrived = next_way.is_some() && sent_by_s + lags.steer_s <= from_s;
        let mut at = from_s;
        loop {
            let next_speed = commands
                .get(speeds)
                .map_or(f64::INFINITY, |command| command.at_s + lags.drive_s);
            let next_direction = match commands.get(ways) {
                Some(command) => command.at_s + lags.steer_s,
                None if next_way.is_some() && !next_arrived => sent_by_s + lags.steer_s,
                None => f64::INFINITY,
            };
            let until = next_speed.min(next_direction).min(to_s);
            let span = until - at;
            if span > 0.0 && speeds > 0 {
                let command = commands[speeds - 1];
                let mid = heading_rad + dtheta + 0.5 * command.omega_rad_s * span;
                let (sin_h, cos_h) = mid.sin_cos_p();
                let speed = command.vx_mps.hypot_p(command.vy_mps);
                // the newest arrived command that names a direction, in the
                // robot's frame
                let way = commands[..ways].iter().rev().find_map(|told| {
                    let length = told.vx_mps.hypot_p(told.vy_mps);
                    (length > 1e-9).then(|| [told.vx_mps / length, told.vy_mps / length])
                });
                let (vx, vy) = match (next_arrived, next_way, way) {
                    (true, Some([wx, wy]), _) => {
                        let fx = command.vx_mps * cos_h - command.vy_mps * sin_h;
                        let fy = command.vx_mps * sin_h + command.vy_mps * cos_h;
                        let along = if fx * wx + fy * wy < 0.0 {
                            -speed
                        } else {
                            speed
                        };
                        (along * wx, along * wy)
                    }
                    (_, _, Some([wx, wy])) => {
                        let along = if command.vx_mps * wx + command.vy_mps * wy < 0.0 {
                            -speed
                        } else {
                            speed
                        };
                        (
                            along * (wx * cos_h - wy * sin_h),
                            along * (wx * sin_h + wy * cos_h),
                        )
                    }
                    _ => (
                        command.vx_mps * cos_h - command.vy_mps * sin_h,
                        command.vx_mps * sin_h + command.vy_mps * cos_h,
                    ),
                };
                dx += vx * span;
                dy += vy * span;
                dtheta += command.omega_rad_s * span;
            }
            if until >= to_s {
                break;
            }
            at = until;
            if next_speed <= until {
                speeds += 1;
            }
            if next_direction <= until {
                if ways < commands.len() {
                    ways += 1;
                } else {
                    next_arrived = true;
                }
            }
        }
        (dx, dy, dtheta)
    }

    fn in_flight_components<const TRANSLATION: bool>(
        &self,
        now_s: f64,
        lag_s: f64,
        heading_rad: f64,
    ) -> (f64, f64, f64) {
        if lag_s.is_nan() || lag_s <= 0.0 || self.len == 0 || !now_s.is_finite() {
            return (0.0, 0.0, 0.0);
        }
        // the oldest command still acting at `now_s`
        let mut first = self.len;
        while first > 0 && self.commands[first - 1].at_s + lag_s > now_s {
            first -= 1;
        }
        let first = first.saturating_sub(1);
        let (mut dx, mut dy, mut dtheta) = (0.0, 0.0, 0.0);
        for k in first..self.len {
            let command = self.commands[k];
            // a command stamped after `now_s` has not been sent yet
            if command.at_s > now_s {
                break;
            }
            let until = if k + 1 < self.len {
                (self.commands[k + 1].at_s + lag_s).min(now_s + lag_s)
            } else {
                now_s + lag_s
            };
            let from = (command.at_s + lag_s).max(now_s);
            let span = until - from;
            if span <= 0.0 {
                continue;
            }
            if TRANSLATION {
                // the heading at the middle of the span carries the translation
                let mid = heading_rad + dtheta + 0.5 * command.omega_rad_s * span;
                let (sin_h, cos_h) = mid.sin_cos_p();
                dx += (command.vx_mps * cos_h - command.vy_mps * sin_h) * span;
                dy += (command.vx_mps * sin_h + command.vy_mps * cos_h) * span;
            }
            dtheta += command.omega_rad_s * span;
        }
        (dx, dy, dtheta)
    }

    /// motion (dx, dy, dtheta), field frame, that the commands sent carried
    /// the robot through over `[from_s, to_s]`, for a robot facing
    /// `heading_rad` at `from_s`. A command issued at `s` drives the robot
    /// over `[s + lag, s_next + lag)`, or with two lags ([`Lags`]) gives its
    /// speed from `s + lags.drive_s` and its direction from
    /// `s + lags.steer_s`. Time before the oldest kept command adds nothing.
    pub fn moved(
        &self,
        from_s: f64,
        to_s: f64,
        lags: impl Into<Lags>,
        heading_rad: f64,
    ) -> (f64, f64, f64) {
        let lags: Lags = lags.into();
        if lags.differ() {
            return self.replay(
                from_s,
                to_s,
                lags.usable(),
                heading_rad,
                f64::INFINITY,
                None,
            );
        }
        let lag_s = lags.drive_s;
        let lag_s = if lag_s.is_finite() {
            lag_s.max(0.0)
        } else {
            0.0
        };
        let (mut dx, mut dy, mut dtheta) = (0.0, 0.0, 0.0);
        if !(from_s.is_finite() && to_s.is_finite()) || to_s <= from_s {
            return (dx, dy, dtheta);
        }
        for k in 0..self.len {
            let command = self.commands[k];
            let start = (command.at_s + lag_s).max(from_s);
            let end = if k + 1 < self.len {
                (self.commands[k + 1].at_s + lag_s).min(to_s)
            } else {
                to_s
            };
            let span = end - start;
            if span <= 0.0 {
                continue;
            }
            let mid = heading_rad + dtheta + 0.5 * command.omega_rad_s * span;
            let (sin_h, cos_h) = mid.sin_cos_p();
            dx += (command.vx_mps * cos_h - command.vy_mps * sin_h) * span;
            dy += (command.vx_mps * sin_h + command.vy_mps * cos_h) * span;
            dtheta += command.omega_rad_s * span;
        }
        (dx, dy, dtheta)
    }
}

#[derive(Debug, Clone, Copy)]
struct PoseError {
    dx_m: f64,
    dy_m: f64,
    d_theta_rad: f64,
}

/// Alias for [`TrajectoryFollower`].
pub type Follower = TrajectoryFollower;

impl TrajectoryFollower {
    /// construct a follower for the given trajectory.
    ///
    /// `start_time_s` is the wall-clock time at which the trajectory
    /// "starts", the Java side supplies this (usually `Timer.getFPGATimestamp()`).
    pub fn new(trajectory: Trajectory, gains: FollowerGains, start_time_s: f64) -> Self {
        trajectory.warm_nearest_point_queries();
        let max_speed_mps = trajectory.max_velocity_mps();
        let starts_still = trajectory.sample(0.0).velocity.magnitude() <= 1e-9;
        let end_speed_mps = trajectory
            .sample(trajectory.duration_s())
            .velocity
            .magnitude();
        Self {
            output_bounded: false,
            starts_still,
            waited_s: 0.0,
            end_speed_mps,
            trajectory,
            gains,
            endpoint_hold: false,
            start_time_s,
            pause_started_s: None,
            integrator_x_m_s: 0.0,
            integrator_y_m_s: 0.0,
            integrator_theta_rad_s: 0.0,
            last_error: None,
            last_tick_time_s: None,
            max_speed_mps,
            latency_s: 0.0,
            steer_latency_s: 0.0,
            rest_latency_s: 0.0,
            clock_set_back: false,
            brake_lag_s: 0.0,
            last_target_heading_rad: None,
            last_heading_overridden: false,
            override_rate_rad_s: 0.0,
            max_omega_rad_s: DEFAULT_MAX_OMEGA_RAD_S,
            sent: SentHistory::default(),
            fed_forward: None,
        }
    }

    /// Compute the chassis speed command for the current tick.
    ///
    /// `current_pose` is the robot's best-known pose in field coordinates.
    /// `now_s` is the current wall-clock time.
    ///
    /// returns `ChassisSpeeds` in the robot frame (ready to pass to the
    /// drivetrain's kinematics).
    pub fn tick(&mut self, current_pose: Pose2d, now_s: f64) -> ChassisSpeeds {
        self.tick_with_override(current_pose, now_s, None)
    }

    fn bound_field_integral_output(&mut self) {
        if self.gains.ki_xy != 0.0 {
            let ix = self.gains.ki_xy * self.integrator_x_m_s;
            let iy = self.gains.ki_xy * self.integrator_y_m_s;
            let magnitude = ix.hypot_p(iy);
            if magnitude > self.max_speed_mps {
                let scale = self.max_speed_mps / magnitude;
                self.integrator_x_m_s *= scale;
                self.integrator_y_m_s *= scale;
            }
        } else {
            self.integrator_x_m_s = 0.0;
            self.integrator_y_m_s = 0.0;
        }
        if self.gains.ki_theta != 0.0 {
            let limit = self.max_omega_rad_s / self.gains.ki_theta.abs();
            self.integrator_theta_rad_s = self.integrator_theta_rad_s.clamp(-limit, limit);
        } else {
            self.integrator_theta_rad_s = 0.0;
        }
    }

    /// same as `tick`, but lets the caller override the target heading for
    /// this single tick. Used by the FFI layer to implement dynamic heading
    /// modes like AimAtPoint, where Java computes the desired heading each
    /// tick (e.g., "face the hub, which is at this dynamic location") and
    /// passes it down.
    ///
    /// if `heading_override_rad` is `None`, falls back to the trajectory's
    /// baked per-sample heading profile (`target_state.target_heading_rad`).
    ///
    /// the FFI calls this method; `tick` serves Rust-side callers and tests
    /// that need no dynamic heading.
    pub fn tick_with_override(
        &mut self,
        current_pose: Pose2d,
        now_s: f64,
        heading_override_rad: Option<f64>,
    ) -> ChassisSpeeds {
        // reject a non-finite current_pose before any PID/RAMSETE math runs
        // or controller state is touched. See
        // `pose_is_finite`'s doc comment. `now_s` is equally untrusted (the
        // wrapper's clock crosses the FFI too): a NaN now_s survives the
        // dt_eff clamp (NaN.clamp is NaN) into ff_t and Trajectory::sample;
        // guarded there as well, but the tick's dt/integrator/derivative math
        // is meaningless without a real timestamp, so skip the tick outright.
        if !pose_is_finite(&current_pose) || !now_s.is_finite() {
            return ChassisSpeeds::ZERO;
        }

        // a plan that starts at rest keeps its first `latency` for the
        // commands already in flight (`rest_lead_s`), so the clock runs up
        // to that lead behind the start
        let t_into = self.elapsed_s(now_s).max(-self.rest_lead_s());

        // feedforward and feedback want the reference at different instants.
        // Feedforward at the control time `t + dt/2 + latency`: a discrete loop
        // computes one command and holds it across the next tick, so the velocity
        // it should command is the midpoint velocity of that interval,
        // v(t+dt/2) = v(t) + a·dt/2, which accounts for acceleration over half
        // a tick. `latency` leads it further so the FF describes where the robot
        // should be when the command lands (after sensor + actuation delay),
        // cancelling the residual along-track lag (~v·latency). A velocity-only
        // FF sampled at `t` lags by ~v·(dt/2 + latency) through every accel and
        // curve.
        //
        // Feedback compares pose and reference at `t + latency`, the instant this
        // tick's command starts to act. The pose there is the measured pose
        // carried forward by the commands already sent and not yet acting
        // (`in_flight`); the reference there is one `latency` ahead. A loop that
        // corrects the measured error instead keeps correcting, for `latency`,
        // an error its own earlier commands are already removing, and with a
        // delay of several loops that overshoots. With no latency configured both
        // instants are `t` and the error is the measured one.
        let dt_eff = match self.last_tick_time_s {
            Some(prev) => (now_s - prev).clamp(1e-3, 0.1),
            None => 0.02,
        };
        let ff_t = t_into + 0.5 * dt_eff + self.latency_s;
        let mut ff_state = self.reference_at(ff_t);
        // the wheels reach the commanded speed after the drive's lag and the
        // direction of travel after the steering's, so the feedforward is the
        // speed the reference has one lag ahead along the direction it has
        // the other lag ahead. Led by the drive's lag alone, a swerve whose
        // steering answers 15 ms sooner turns that much early and runs
        // inside every bend. Where the reference turns back on itself
        // between the two instants, at a stop, it has no one direction to
        // lead and keeps the velocity it has at the first
        if self.steer_latency_s != self.latency_s {
            let turned = self
                .reference_at(t_into + 0.5 * dt_eff + self.steer_latency_s)
                .velocity;
            let speed = ff_state.velocity.magnitude();
            let way = turned.magnitude();
            let along = ff_state.velocity.dx_m * turned.dx_m + ff_state.velocity.dy_m * turned.dy_m;
            if way > 1e-9 && along > 0.0 {
                ff_state.velocity.dx_m = turned.dx_m * (speed / way);
                ff_state.velocity.dy_m = turned.dy_m * (speed / way);
            }
        }
        let target_state = self.trajectory.sample(t_into + self.latency_s);
        // a per-tick reactive heading override wins; otherwise use
        // the trajectory's baked heading profile.
        let target_heading = heading_override_rad.unwrap_or(target_state.target_heading_rad);

        // standard feedback needs advancing timestamps for a finite difference.
        // Nonadvancing samples retain position feedback but supply no derivative
        // and cannot replace the last valid error/time pair.
        let advancing_sample = self.last_tick_time_s.map_or(true, |prev| now_s > prev);
        let target_step = self
            .last_target_heading_rad
            .map_or(0.0, |prev| wrap_pi(target_heading - prev));

        // heading feedforward: the rate of change of the baked heading profile.
        // Without it, pure-P heading control lags a moving rotation target by
        // omega/kp_theta for the whole turn. A finite difference of heading_at
        // over a small window (a per-sample omega field spikes at coarse
        // samples), clamped to the segment end so the last ticks of a turn are
        // not under-scaled. A per-tick override has no future value to
        // difference, so it feeds forward its own recent rate instead.
        let omega_ff = if heading_override_rad.is_some() {
            // an override has no profile to difference, but its own recent
            // motion predicts the next tick's: a tracked aim sweeps steadily
            // as the robot drives past it, and pure P lags it by
            // omega / kp_theta the whole time (35 degrees at the peak driving
            // 4 m/s past a point 1.5 m abeam; 2.6 with this lead). The step
            // since the last overridden tick counts when it is a rate the
            // chassis can turn at; a larger one is a snap (a new target, an
            // override just starting) and counts as zero.
            match self.last_tick_time_s {
                Some(prev_t) if advancing_sample && self.last_heading_overridden => {
                    let rate = target_step / (now_s - prev_t).max(1e-3);
                    let rate = if rate.abs() <= self.max_omega_rad_s {
                        rate
                    } else {
                        0.0
                    };
                    self.override_rate_rad_s += 0.5 * (rate - self.override_rate_rad_s);
                    self.override_rate_rad_s
                }
                Some(_) if !advancing_sample => self.override_rate_rad_s,
                // a first tick leads with the rate the follower this one
                // replaced handed over, 0 for a fresh one.
                None => self.override_rate_rad_s,
                Some(_) => {
                    self.override_rate_rad_s = 0.0;
                    0.0
                }
            }
        } else {
            const FF_WINDOW_S: f64 = 0.02;
            self.trajectory
                .heading_rate_from(ff_t, ff_state.target_heading_rad, FF_WINDOW_S)
        };

        // feedback reads the heading target at `t + latency`, where the baked
        // profile is already sampled. An override is a heading measured now:
        // its own rate carries it there, or a constant-rate aim settles
        // `rate * latency` behind (5.7 degrees at 1 rad/s and 100 ms).
        let feedback_heading = if heading_override_rad.is_some() {
            target_heading + omega_ff * self.latency_s
        } else {
            target_heading
        };
        // feedback and the turn into the robot frame read the observed pose
        // (`SentHistory::observe`), which is the measurement itself unless the
        // measurement jitters by more than the commands can explain; the
        // derivative keeps the measured pose.
        let raw_pose = current_pose;
        let lags = Lags {
            drive_s: self.latency_s,
            steer_s: self.steer_latency_s,
        };
        let current_pose = self.sent.observe(now_s, raw_pose, lags);
        // the commands in flight are replayed as the drivetrain answers
        // them, each one's speed after the drive's lag and its direction
        // after the steering's, to the moment this tick's speed arrives. The
        // steering reaches this tick's direction before then, and the
        // feedforward names it
        let (ahead_x, ahead_y, ahead_theta) = self.sent.in_flight_toward(
            now_s,
            lags,
            current_pose.theta_rad,
            Some([ff_state.velocity.dx_m, ff_state.velocity.dy_m]),
        );

        // Compute errors in the field frame
        let error = PoseError {
            dx_m: target_state.position.x_m - (current_pose.x_m + ahead_x),
            dy_m: target_state.position.y_m - (current_pose.y_m + ahead_y),
            d_theta_rad: wrap_pi(feedback_heading - (current_pose.theta_rad + ahead_theta)),
        };
        // the derivative term differences the measured error, without the
        // motion in flight: that motion is the follower's own earlier
        // commands, and differencing it feeds each command's change back into
        // the next. Against a noisy pose a derivative gain then amplifies its
        // own noise (0.4 doubled the command variation in the example's
        // StandardControlSimTest).
        let measured = PoseError {
            dx_m: target_state.position.x_m - raw_pose.x_m,
            dy_m: target_state.position.y_m - raw_pose.y_m,
            d_theta_rad: wrap_pi(feedback_heading - raw_pose.theta_rad),
        };

        let (d_error_x, d_error_y, d_error_theta) = match (self.last_error, self.last_tick_time_s) {
            (Some(prev), Some(prev_t)) if advancing_sample => {
                let dt = (now_s - prev_t).max(1e-3);
                (
                    (measured.dx_m - prev.dx_m) / dt,
                    (measured.dy_m - prev.dy_m) / dt,
                    heading_error_rate(
                        measured.d_theta_rad,
                        prev.d_theta_rad,
                        target_step,
                        dt,
                        self.max_omega_rad_s,
                    ),
                )
            }
            _ => (0.0, 0.0, 0.0),
        };

        self.bound_field_integral_output();
        let previous_integral = (
            self.integrator_x_m_s,
            self.integrator_y_m_s,
            self.integrator_theta_rad_s,
        );
        // the field-frame PID keeps no history for disabled I terms and bounds
        // active integral output at the chassis limits before testing saturation.
        if let Some(prev_t) = self.last_tick_time_s {
            // the same ceiling as `dt_eff`: a stalled loop (up to the 5 s the
            // replanner tolerates before it reads a clock jump) would
            // otherwise integrate the whole gap's error in one tick.
            let dt = (now_s - prev_t).clamp(0.0, 0.1);
            if self.gains.ki_theta != 0.0 {
                self.integrator_theta_rad_s += error.d_theta_rad * dt;
            }
            if self.gains.ki_xy != 0.0 {
                self.integrator_x_m_s += error.dx_m * dt;
                self.integrator_y_m_s += error.dy_m * dt;
            }
        }
        self.bound_field_integral_output();

        let ff_vx = ff_state.velocity.dx_m;
        let ff_vy = ff_state.velocity.dy_m;
        self.fed_forward = Some((now_s, [ff_vx, ff_vy, omega_ff]));
        let mut fb_vx = self.gains.kp_xy * error.dx_m
            + self.gains.ki_xy * self.integrator_x_m_s
            + self.gains.kd_xy * d_error_x;
        let mut fb_vy = self.gains.kp_xy * error.dy_m
            + self.gains.ki_xy * self.integrator_y_m_s
            + self.gains.kd_xy * d_error_y;
        // the command the auto runtime sends changes by at most the leg's
        // acceleration a loop (`output_limit`), so a correction toward the
        // reference closes no faster than the speed it can stop from within
        // the error, `sqrt(2 * a * error)`: faster, it overshoots by the
        // distance the acceleration limit needs to brake and swings back.
        // Below the error `2 * a / kp^2` the proportional term is the smaller,
        // so a robot near its reference is corrected as before.
        let correction = fb_vx.hypot_p(fb_vy);
        let braking = self.trajectory.artifact_max_acceleration_mps2();
        if self.output_bounded && braking.is_finite() && braking > 0.0 && correction > 0.0 {
            let stoppable = (2.0 * braking * error.dx_m.hypot_p(error.dy_m)).sqrt();
            if correction > stoppable {
                fb_vx *= stoppable / correction;
                fb_vy *= stoppable / correction;
            }
        }

        // Angular: profile feedforward + PID feedback on heading error.
        let omega_fb = self.gains.kp_theta * error.d_theta_rad
            + self.gains.ki_theta * self.integrator_theta_rad_s
            + self.gains.kd_theta * d_error_theta;
        // the turn-rate ceiling shapes the planned heading profile, not the
        // command: feedback adds to the feedforward without a bound of its
        // own, as PathPlanner's PPHolonomicDriveController and ChoreoLib's
        // follower add theirs. The drivetrain's wheel-speed desaturation
        // bounds what the modules can do.
        let omega = omega_ff + omega_fb;

        let mut field_vx = ff_vx + fb_vx;
        let mut field_vy = ff_vy + fb_vy;
        if self.gains.ki_xy != 0.0 {
            let delta_x = self.gains.ki_xy * (self.integrator_x_m_s - previous_integral.0);
            let delta_y = self.gains.ki_xy * (self.integrator_y_m_s - previous_integral.1);
            let previous_x = field_vx - delta_x;
            let previous_y = field_vy - delta_y;
            // Freeze integration only when it drives an already-saturated command
            // farther outward. Inward correction can still unwind the stored error.
            if field_vx.hypot_p(field_vy) > self.max_speed_mps
                && previous_x.hypot_p(previous_y) >= self.max_speed_mps
                && delta_x * field_vx + delta_y * field_vy > 0.0
            {
                self.integrator_x_m_s = previous_integral.0;
                self.integrator_y_m_s = previous_integral.1;
                field_vx = previous_x;
                field_vy = previous_y;
            }
        }

        // clamp the combined field-frame command to the trajectory's velocity
        // ceiling, inset by `SPEED_CAP_INSET` so the output limiter's speed
        // bound accepts it as is. Uniform scaling preserves its direction.
        let cap = self.max_speed_mps * SPEED_CAP_INSET;
        let cmd_speed = (field_vx * field_vx + field_vy * field_vy).sqrt();
        if cmd_speed > cap && cmd_speed > 1e-9 {
            let scale = cap / cmd_speed;
            field_vx *= scale;
            field_vy *= scale;
        }
        let braking = self.trajectory.artifact_max_acceleration_mps2();
        if self.output_bounded && braking.is_finite() && braking > 0.0 {
            let reference_speed = target_state.velocity.magnitude();
            let behind = if reference_speed > 1e-9 {
                (error.dx_m * target_state.velocity.dx_m + error.dy_m * target_state.velocity.dy_m)
                    / reference_speed
            } else {
                error.dx_m.hypot_p(error.dy_m)
            };
            // a robot behind its reference takes a tight bend at the speed the
            // plan takes it. A correction free to close the distance at full
            // speed meets the bend while the plan already brakes for it, and
            // runs past it. So where the path bends hard within the distance
            // the command needs to stop, the command stays within the speeds
            // of the stretch between the robot and its reference, or what the
            // trajectory's acceleration sheds over that stretch where it is
            // more, and the path clock waits a little for a robot further
            // back. On a straight the correction is free. So is a robot that
            // has not reached the plan's start, or is too far back for this
            // plan.
            let reached_m = target_state.arc_length_m - behind;
            let speed = field_vx.hypot_p(field_vy);
            if reference_speed > 1e-9
                && (BEHIND_M..=LOST_M).contains(&behind)
                && reached_m >= 0.0
                && self.trajectory.bends_harder_than(
                    TIGHT_BEND_SHARE * braking.min(DEFAULT_CENTRIPETAL_MPS2),
                    reached_m,
                    reached_m + 0.5 * speed * speed / braking,
                )
            {
                if advancing_sample && self.pause_started_s.is_none() {
                    // at most this loop's time, so the clock never runs back
                    let wait = ((behind - WAIT_BEHIND_M) / reference_speed)
                        .min(dt_eff)
                        .min(MOST_WAIT_S - self.waited_s)
                        .max(0.0);
                    self.waited_s += wait;
                    self.start_time_s += wait;
                }
                let here = self.trajectory.state_at_arc(reached_m).velocity;
                let ceiling = here
                    .magnitude()
                    .max(reference_speed)
                    .max(ff_vx.hypot_p(ff_vy))
                    .max((2.0 * braking * behind).sqrt());
                if speed > ceiling {
                    field_vx *= ceiling / speed;
                    field_vy *= ceiling / speed;
                }
            }
            // and within the speed the trajectory's acceleration can still
            // bring down to its end speed over the path the robot has left: a
            // correction that pushes a robot behind its reference past that
            // speed carries the surplus into the end, which the bounded
            // command cannot shed in time (`output_limit`). The robot stands
            // `behind` the reference along its direction, so it has that much
            // more path left. On its reference the plan's own speed is within
            // this ceiling, which its backward pass keeps.
            //
            // A drivetrain lagging its commands by more than the latency leads
            // runs on at its speed for the difference before a slowing
            // command reaches its wheels
            let speed = field_vx.hypot_p(field_vy);
            let unled = speed * (self.brake_lag_s - self.latency_s).max(0.0);
            let left = (self.trajectory.arc_length_m() - target_state.arc_length_m + behind
                - unled)
                .max(0.0);
            let ceiling = braking_ceiling_mps(self.end_speed_mps, braking, left, dt_eff);
            if speed > ceiling && speed > 1e-9 {
                let scale = ceiling / speed;
                field_vx *= scale;
                field_vy *= scale;
            }
        }

        // rotate field-frame velocity into the robot frame.
        // the robot's forward axis in the field is (cos(heading), sin(heading));
        // the robot's leftward axis is (-sin(heading), cos(heading)).
        // Inverse rotation: multiply field vector by rotation matrix of -heading.
        // the profile's angular feedforward predicts body-frame rotation over
        // the configured actuation delay.
        // the heading the robot will have when the command acts: the turn the
        // sent commands still carry, or before any was sent, the profile's.
        // That is the heading after the drive's lag on a swerve whose
        // steering answers sooner as well: on CTRE's simulated swerve
        // (2026-11-14, calibrated lags of 47 and 34 ms, 20 runs) a half turn
        // while driving ran 0.6 cm off its line at most turned at this
        // heading and 1.9 cm at the one the robot has after the steering's
        // lag.
        let output_heading = if self.latency_s <= 0.0 {
            current_pose.theta_rad
        } else if !self.sent.is_empty() {
            current_pose.theta_rad + ahead_theta
        } else {
            current_pose.theta_rad
                + omega_ff.clamp(-self.max_omega_rad_s, self.max_omega_rad_s) * self.latency_s
        };
        let cos_h = output_heading.cos_p();
        let sin_h = output_heading.sin_p();
        let robot_vx = field_vx * cos_h + field_vy * sin_h;
        let robot_vy = -field_vx * sin_h + field_vy * cos_h;

        if advancing_sample {
            self.last_error = Some(measured);
            self.last_target_heading_rad = Some(target_heading);
            self.last_heading_overridden = heading_override_rad.is_some();
            self.last_tick_time_s = Some(now_s);
            self.sent.record(
                now_s,
                ChassisSpeeds {
                    vx_mps: robot_vx,
                    vy_mps: robot_vy,
                    omega_rad_ps: omega,
                },
            );
        }

        ChassisSpeeds {
            vx_mps: robot_vx,
            vy_mps: robot_vy,
            omega_rad_ps: omega,
        }
    }

    /// True once the trajectory's planned duration has elapsed.
    pub fn is_complete(&self, now_s: f64) -> bool {
        self.elapsed_s(now_s) >= self.trajectory.duration_s()
    }

    /// Time into the trajectory at `now_s`: the time since the start, less
    /// any pause and the lead a plan from rest keeps ([`Self::rest_lead_s`]).
    fn elapsed_s(&self, now_s: f64) -> f64 {
        self.pause_started_s.unwrap_or(now_s) - self.start_time_s - self.rest_lead_s()
    }

    /// The time a plan that starts at rest waits, after its start, for its
    /// first command to act: the latency the follower started under
    /// (`rest_latency_s`), which a lead found once it is driving leaves as it
    /// is ([`PathFollower::lead_by`]). The commands sent
    /// before the start, at rest, are the ones still acting until then, so
    /// a reference that started moving at the start would have the robot
    /// behind it from the first loop, and its first feedforward,
    /// `v(dt / 2 + latency)`, would step the command from rest by more than
    /// one loop of acceleration. A plan that starts moving continues the
    /// motion in flight and keeps its clock.
    fn rest_lead_s(&self) -> f64 {
        self.rest_lead_s_under(self.rest_latency_s)
    }

    /// [`Self::rest_lead_s`] for a follower that started under `latency_s`.
    fn rest_lead_s_under(&self, latency_s: f64) -> f64 {
        if self.output_bounded && latency_s > 0.0 && self.starts_still {
            latency_s
        } else {
            0.0
        }
    }

    /// cross-track distance from the robot to the nearest point on the planned
    /// path. The replanner watches this value; if it exceeds a threshold,
    /// replan. The measure is *spatial*, not the distance to the clock-indexed
    /// pose: a robot dead-on the path but behind schedule reports ~0 here, so a
    /// slow controller falling behind the time profile does not trip a re-route.
    /// Error grows with spatial deviation, including an obstacle shove or a missed turn.
    pub fn tracking_error_m(&self, current_pose: Pose2d, _now_s: f64) -> f64 {
        let (_s, cross_track) = closest_arc(&self.trajectory, current_pose.x_m, current_pose.y_m);
        cross_track
    }

    /// timed reference for telemetry, custom followers, and temporal-drift checks.
    pub fn target_state(&self, now_s: f64) -> TrajectoryState {
        let t_into = self.elapsed_s(now_s).max(0.0);
        self.reference_at(t_into)
    }

    fn reference_at(&self, time_s: f64) -> TrajectoryState {
        let mut state = self.trajectory.sample(time_s);
        if self.endpoint_hold && time_s >= self.trajectory.duration_s() {
            state.velocity = crate::spline::Vector2d::new(0.0, 0.0);
            state.acceleration = crate::spline::Vector2d::new(0.0, 0.0);
        }
        state
    }

    /// borrow the underlying trajectory. Used by callers that want to
    /// extract a polyline of the planned path for visualization (e.g.,
    /// publishing to NetworkTables for an AdvantageScope overlay).
    pub fn trajectory(&self) -> &Trajectory {
        &self.trajectory
    }
}

// the PathFollower abstraction

/// runtime interface for standard control and caller-supplied followers.
pub trait PathFollower: std::fmt::Debug + Send {
    /// replace PID gains without rebasing the trajectory clock or clearing
    /// derivative history. Standard control preserves active integrals and
    /// clears an axis's integral when its I gain is zero. Followers without
    /// PID gains ignore the call.
    fn set_gains(&mut self, _gains: FollowerGains) {}

    /// Compute the chassis command for this tick (robot frame). `heading_override_rad`
    /// wins over the trajectory's baked heading profile when `Some`.
    fn tick(
        &mut self,
        current_pose: Pose2d,
        now_s: f64,
        heading_override_rad: Option<f64>,
    ) -> ChassisSpeeds;

    /// True once the follower considers the segment finished on its own terms.
    /// time-controlled followers return true when the planned duration has
    /// elapsed; time-insensitive followers always return false and rely on the
    /// wrapper's tolerance/timeout check.
    fn is_complete(&self, now_s: f64) -> bool;

    /// distance (m) the replanner watches to decide whether to re-route.
    fn tracking_error_m(&self, current_pose: Pose2d, now_s: f64) -> f64;

    /// tracking error and an optional closest arc on the active trajectory.
    /// built-in followers share their geometric projection with the replanner's
    /// progress watchdog. Custom followers retain their own error definition
    /// by default; returning an arc opts into reusing it for this pose until
    /// the active trajectory changes.
    fn tracking_error_with_arc(&self, current_pose: Pose2d, now_s: f64) -> (f64, Option<f64>) {
        (self.tracking_error_m(current_pose, now_s), None)
    }

    /// the reference state the follower is currently tracking (for telemetry
    /// and as the reference handed to a custom wrapper follower).
    fn target_state(&self, now_s: f64) -> TrajectoryState;

    /// Angular rate of the current reference, using the follower's clock.
    fn target_angular_velocity(&self, now_s: f64) -> f64 {
        let state = self.target_state(now_s);
        let next = self.target_state(now_s + 0.02);
        wrap_pi(next.target_heading_rad - state.target_heading_rad) / 0.02
    }

    /// the turn rate this follower feeds forward for a per-tick heading
    /// override, from the overridden headings it has tracked (0 for a
    /// follower that feeds none).
    fn heading_override_rate_rad_s(&self) -> f64 {
        0.0
    }

    /// Take over the turn rate the replaced follower was feeding forward for
    /// a heading override, so a sweeping aim keeps its lead across a replan.
    /// Applies only before the first tick; a follower that feeds none
    /// ignores it.
    fn inherit_heading_override_rate(&mut self, rate_rad_s: f64) {
        let _ = rate_rad_s;
    }

    /// Hold a missed flow-through endpoint after its profile expires. Returns
    /// true only when the follower enters stopped-pose regulation.
    fn hold_endpoint(&mut self, _now_s: f64) -> bool {
        false
    }

    /// The motion the plan asks for where the command of the tick at
    /// `now_s` acts: the field-frame velocity and the turn rate the follower
    /// fed forward on that tick, led by its latency. `None` for a follower
    /// that leads nothing, or one that has not ticked at `now_s`.
    fn feedforward(&self, now_s: f64) -> Option<(crate::spline::Vector2d, f64)> {
        let _ = now_s;
        None
    }

    /// borrow the underlying planned trajectory (for path visualization).
    fn trajectory(&self) -> &Trajectory;

    /// whether the reference follows the trajectory clock. The replanner uses
    /// temporal drift to detect a robot that remains on the route but falls
    /// behind its reference, then reanchors the trajectory at the live pose.
    fn is_time_indexed(&self) -> bool {
        false
    }

    /// rebase the trajectory clock to `now_s` and clear controller history.
    /// a cached follower starts at trajectory time zero when its leg begins.
    fn set_start_time(&mut self, now_s: f64) {
        let _ = now_s;
    }

    /// Move every stored timestamp by `offset_s`: the wrapper's clock jumped
    /// (a restarted FPGA clock, a simulation reset) while the robot and its
    /// reference stayed where they were. Progress along the trajectory,
    /// integrators and derivative history carry over. A follower without a
    /// clock ignores it.
    fn shift_clock(&mut self, offset_s: f64) {
        let _ = offset_s;
    }

    /// Pause the trajectory's progress clock without pausing the controller's
    /// wall-clock updates. Heading control can continue during an alignment hold.
    fn set_progress_paused(&mut self, paused: bool, now_s: f64) {
        let _ = (paused, now_s);
    }

    /// clear integrators, derivative history, and the heading slew origin
    /// without changing the active trajectory or its clock.
    fn reset_transients(&mut self) {}

    /// the commands this follower returns pass through a bound on each
    /// command's change ([`crate::output_limit`]), as an auto runtime's do:
    /// a plan from rest waits for its first command to act, and feedback
    /// asks for no more than the bound lets the robot stop from. Only
    /// [`TrajectoryFollower`] uses this setting.
    fn bound_output(&mut self) {}

    /// set the sensor+actuation latency (s) the follower compensates for by leading
    /// its feedforward. Only [`TrajectoryFollower`] uses this setting.
    fn set_latency(&mut self, latency_s: f64) {
        let _ = latency_s;
    }

    /// lead the feedforward by `latency_s`, a lag measured on the way, in
    /// place of the latency the follower started under. A follower that has
    /// not ticked starts under it. One driving a plan from rest sets its
    /// clock back by the difference the first time the lead grows, and
    /// otherwise keeps the clock it started on.
    fn lead_by(&mut self, latency_s: f64) {
        self.set_latency(latency_s);
    }

    /// lead the direction of the feedforward by `latency_s`, the lag of the
    /// direction the drivetrain travels in behind the direction commanded,
    /// in place of the latency its speed is led by. Setting the latency
    /// ([`Self::set_latency`], [`Self::lead_by`]) leads both by it again.
    /// Only [`TrajectoryFollower`] uses this setting.
    fn lead_direction_by(&mut self, latency_s: f64) {
        let _ = latency_s;
    }

    /// brake for the end of the plan as a drivetrain `lag_s` behind its
    /// commands needs, measured on the way ([`crate::auto_runtime`]): the
    /// robot runs on at its speed for the part of the lag the latency does
    /// not lead by, so a stop starts that much earlier. Only the bounded
    /// followers brake for their end.
    fn brake_for_lag(&mut self, lag_s: f64) {
        let _ = lag_s;
    }

    /// take `history` as the commands really sent: a caller that changes the
    /// follower's output (a blend, a ramp, a hold) or that replaces followers
    /// mid-motion hands it over before each tick. A follower that predicts no
    /// motion in flight ignores it.
    fn use_sent_history(&mut self, history: &SentHistory) {
        let _ = history;
    }

    /// set the chassis turn-rate ceiling (rad/s) the planned heading keeps to: the
    /// route's `maxAngularVelocityRadS`, or the [`DEFAULT_MAX_OMEGA_RAD_S`]
    /// backstop when that is zero, negative or non-finite. The holonomic θ-PID
    /// followers read it to tell a heading target's step from its motion and
    /// to bound the heading integral; their feedback is added to the
    /// feedforward without it. The tank followers bound their output at the
    /// backstop and ignore the call.
    fn set_max_angular_velocity(&mut self, max_angular_velocity_rad_s: f64) {
        let _ = max_angular_velocity_rad_s;
    }
}

/// reject non-finite odometry before PID or RAMSETE math. Rejected ticks return
/// zero speeds without changing clocks, integrators, derivative history, or slew state.
fn pose_is_finite(pose: &Pose2d) -> bool {
    pose.x_m.is_finite() && pose.y_m.is_finite() && pose.theta_rad.is_finite()
}

/// the turn-rate ceiling (rad/s) a holonomic follower reads when the route
/// names no `maxAngularVelocityRadS`: one chassis rotation per
/// second, the same backstop the tank followers use
/// ([`MAX_TANK_REF_HEADING_SLEW_RADPS`]).
pub(crate) const DEFAULT_MAX_OMEGA_RAD_S: f64 = MAX_TANK_REF_HEADING_SLEW_RADPS;

/// the ceiling a follower stores for a route's `maxAngularVelocityRadS`:
/// the value itself when it is a finite positive rate, otherwise the default.
fn omega_ceiling(max_angular_velocity_rad_s: f64) -> f64 {
    if max_angular_velocity_rad_s.is_finite() && max_angular_velocity_rad_s > 0.0 {
        max_angular_velocity_rad_s
    } else {
        DEFAULT_MAX_OMEGA_RAD_S
    }
}

fn set_progress_pause(start: &mut f64, since: &mut Option<f64>, paused: bool, now_s: f64) {
    if !now_s.is_finite() {
        return;
    }
    if paused {
        since.get_or_insert(now_s);
    } else if let Some(held_at) = since.take() {
        *start += (now_s - held_at).max(0.0);
    }
}

/// derivative input for a θ-PID: the rate of change of the heading error
/// over the last tick, with a stepped target factored out.
///
/// `theta_error` and `prev_error` are this tick's and last tick's heading
/// errors, `target_step_rad` how far the heading target moved between the
/// two ticks, `dt_s` the (floored) tick interval and `max_omega_rad_s` the
/// chassis ceiling. A target that moved farther in one tick than the chassis
/// can rotate is a step (an aim arming with no turn-rate cap, a supplier
/// changing its answer, a keyframe at fraction 0 after a replan), not motion
/// of the reference. Differentiating the error across it multiplies the step
/// by `kd/dt` (a π step at 20 ms is 157 rad/s into the D term); removing the
/// step leaves the robot's own heading motion, derivative on measurement for
/// that tick. A target moving within the ceiling is a profile the robot is
/// meant to track and keeps the plain error derivative.
fn heading_error_rate(
    theta_error: f64,
    prev_error: f64,
    target_step_rad: f64,
    dt_s: f64,
    max_omega_rad_s: f64,
) -> f64 {
    let raw = wrap_pi(theta_error - prev_error);
    if target_step_rad.abs() > max_omega_rad_s * dt_s {
        wrap_pi(raw - target_step_rad) / dt_s
    } else {
        raw / dt_s
    }
}

impl PathFollower for TrajectoryFollower {
    fn set_gains(&mut self, gains: FollowerGains) {
        if gains.ki_xy == 0.0 {
            self.integrator_x_m_s = 0.0;
            self.integrator_y_m_s = 0.0;
        }
        if gains.ki_theta == 0.0 {
            self.integrator_theta_rad_s = 0.0;
        }
        self.gains = gains;
    }

    fn tick(
        &mut self,
        current_pose: Pose2d,
        now_s: f64,
        heading_override_rad: Option<f64>,
    ) -> ChassisSpeeds {
        self.tick_with_override(current_pose, now_s, heading_override_rad)
    }
    fn is_complete(&self, now_s: f64) -> bool {
        TrajectoryFollower::is_complete(self, now_s)
    }
    fn is_time_indexed(&self) -> bool {
        true
    }
    fn tracking_error_m(&self, current_pose: Pose2d, now_s: f64) -> f64 {
        TrajectoryFollower::tracking_error_m(self, current_pose, now_s)
    }
    fn tracking_error_with_arc(&self, current_pose: Pose2d, _now_s: f64) -> (f64, Option<f64>) {
        geometric_tracking_error_with_arc(&self.trajectory, current_pose)
    }
    fn target_state(&self, now_s: f64) -> TrajectoryState {
        TrajectoryFollower::target_state(self, now_s)
    }
    fn target_angular_velocity(&self, now_s: f64) -> f64 {
        if self.pause_started_s.is_some() {
            return 0.0;
        }
        let time_s = self.elapsed_s(now_s).max(0.0);
        self.trajectory.angular_velocity_at(time_s)
    }
    fn heading_override_rate_rad_s(&self) -> f64 {
        if self.last_heading_overridden {
            self.override_rate_rad_s
        } else {
            0.0
        }
    }
    fn inherit_heading_override_rate(&mut self, rate_rad_s: f64) {
        if self.last_tick_time_s.is_none() && rate_rad_s.is_finite() {
            self.override_rate_rad_s = rate_rad_s;
        }
    }
    fn hold_endpoint(&mut self, now_s: f64) -> bool {
        if self.endpoint_hold
            || !self.is_complete(now_s)
            || self.target_state(now_s).velocity.magnitude() <= 1e-9
        {
            return false;
        }
        self.endpoint_hold = true;
        true
    }
    fn trajectory(&self) -> &Trajectory {
        TrajectoryFollower::trajectory(self)
    }
    fn feedforward(&self, now_s: f64) -> Option<(crate::spline::Vector2d, f64)> {
        self.fed_forward
            .filter(|(at_s, _)| *at_s == now_s)
            .map(|(_, [vx, vy, omega])| (crate::spline::Vector2d::new(vx, vy), omega))
    }
    fn set_start_time(&mut self, now_s: f64) {
        self.start_time_s = now_s;
        self.pause_started_s = None;
        self.last_tick_time_s = None;
        self.clock_set_back = false;
        self.waited_s = 0.0;
        self.integrator_x_m_s = 0.0;
        self.integrator_y_m_s = 0.0;
        self.integrator_theta_rad_s = 0.0;
        self.last_error = None;
        self.last_target_heading_rad = None;
        self.last_heading_overridden = false;
        self.override_rate_rad_s = 0.0;
        self.sent.clear();
    }

    fn shift_clock(&mut self, offset_s: f64) {
        self.start_time_s += offset_s;
        self.pause_started_s = self.pause_started_s.map(|t| t + offset_s);
        self.last_tick_time_s = self.last_tick_time_s.map(|t| t + offset_s);
        self.sent.shift(offset_s);
    }

    // every `set_start_time` here opens with `self.start_time_s = now_s`, so
    // re-running it against the clock it already holds is exactly the reset
    // half with the rebase half neutralized. Delegating keeps the two halves
    // from drifting apart.
    fn reset_transients(&mut self) {
        let paused = self.pause_started_s;
        self.set_start_time(self.start_time_s);
        self.pause_started_s = paused;
    }

    fn set_progress_paused(&mut self, paused: bool, now_s: f64) {
        set_progress_pause(
            &mut self.start_time_s,
            &mut self.pause_started_s,
            paused,
            now_s,
        );
    }

    fn set_latency(&mut self, latency_s: f64) {
        self.latency_s = if latency_s.is_finite() {
            latency_s.clamp(0.0, 0.1)
        } else {
            0.0
        };
        self.steer_latency_s = self.latency_s;
        self.rest_latency_s = self.latency_s;
    }

    fn lead_direction_by(&mut self, latency_s: f64) {
        self.steer_latency_s = if latency_s.is_finite() {
            latency_s.clamp(0.0, 0.1)
        } else {
            self.latency_s
        };
    }

    fn lead_by(&mut self, latency_s: f64) {
        let started = self.last_tick_time_s.is_some();
        let rest = self.rest_latency_s;
        self.set_latency(latency_s);
        if !started {
            return;
        }
        // a plan from rest that set off under too short a latency left as
        // late as the drivetrain answers, and at its limits it cannot make
        // the time up: the first longer lead found sets its clock back to
        // the start the robot made, once. Any other change of the lead
        // leaves the clock, and only the feedforward moves.
        let late = self.latency_s - rest;
        if self.output_bounded && self.starts_still && !self.clock_set_back && late > 0.0 {
            self.clock_set_back = true;
        } else {
            self.rest_latency_s = rest;
        }
    }

    fn brake_for_lag(&mut self, lag_s: f64) {
        self.brake_lag_s = if lag_s.is_finite() {
            lag_s.clamp(0.0, 0.1)
        } else {
            0.0
        };
    }

    fn bound_output(&mut self) {
        self.output_bounded = true;
    }

    fn set_max_angular_velocity(&mut self, max_angular_velocity_rad_s: f64) {
        self.max_omega_rad_s = omega_ceiling(max_angular_velocity_rad_s);
    }

    fn use_sent_history(&mut self, history: &SentHistory) {
        self.sent = *history;
    }
}

/// drivetrain-specific implementation of standard control.
#[derive(Debug, Clone, Copy, PartialEq, Default, Serialize, Deserialize)]
pub enum FollowerKind {
    #[default]
    Trajectory,
    Differential,
}

/// rebuild the same drivetrain-specific controller after replanning.
pub fn make_follower(
    kind: FollowerKind,
    trajectory: Trajectory,
    gains: FollowerGains,
    start_time_s: f64,
) -> Box<dyn PathFollower> {
    match kind {
        FollowerKind::Trajectory => {
            Box::new(TrajectoryFollower::new(trajectory, gains, start_time_s))
        }
        FollowerKind::Differential => Box::new(DifferentialFollower::with_gains(
            trajectory,
            gains,
            start_time_s,
        )),
    }
}

#[cfg(test)]
thread_local! {
    static PROJECTION_COUNT: std::cell::Cell<usize> = const { std::cell::Cell::new(0) };
}

#[cfg(test)]
pub(crate) fn reset_projection_count() {
    PROJECTION_COUNT.with(|count| count.set(0));
}

#[cfg(test)]
pub(crate) fn projection_count() -> usize {
    PROJECTION_COUNT.with(std::cell::Cell::get)
}

/// Arc length of the path point closest to `(x, y)` (the cross-track foot point);
/// returns `(arc_length, distance)`. Delegates to the trajectory, which scans its
/// stored samples directly instead of re-sampling the path per probe.
pub(crate) fn closest_arc(traj: &Trajectory, x: f64, y: f64) -> (f64, f64) {
    #[cfg(test)]
    PROJECTION_COUNT.with(|count| count.set(count.get() + 1));
    traj.closest_arc(x, y)
}

fn geometric_tracking_error_with_arc(traj: &Trajectory, pose: Pose2d) -> (f64, Option<f64>) {
    let (arc, error) = closest_arc(traj, pose.x_m, pose.y_m);
    (error, Some(arc))
}

// DifferentialFollower: non-holonomic (tank) RAMSETE tracking.

/// tracks a time-parameterized trajectory with a **differential / tank**
/// drivetrain using the RAMSETE controller. A tank can only drive forward and
/// turn, never strafe, so this emits a unicycle command, forward speed + turn
/// rate, with **`vy_mps = 0`**. The drivetrain converts that `ChassisSpeeds` to
/// left/right wheel speeds with its own `DifferentialDriveKinematics`; Tempo
/// stays kinematics-agnostic.
///
/// RAMSETE is a nonlinear, time-controlled tracker: it follows the trajectory's
/// timed reference pose with feedforward (the reference linear/angular velocity)
/// plus pose feedback, so it tracks accurately and converges from off-path
/// states. The trajectory it tracks must be built with
/// [`Trajectory::build_differential`] so the reference is itself executable by a
/// tank (the chassis slows through curves to keep the outer wheel within its
/// speed limit).
///
/// heading is *coupled to motion*, a tank faces the way it drives, so the
/// trajectory's baked heading profile is ignored. Being time-controlled, it
/// completes on the trajectory clock (like [`TrajectoryFollower`]).
#[derive(Debug)]
pub struct DifferentialFollower {
    trajectory: Trajectory,
    start_time_s: f64,
    pause_started_s: Option<f64>,
    /// the path's departure tangent ([`Trajectory::initial_travel_heading_rad`],
    /// falling back to the baked start heading on a zero-length path). This
    /// is what `last_ref_theta_rad` holds before the first tick and again
    /// after every clock rebase: a profile that starts from rest has zero
    /// reference velocity at `t = 0`, so the first tick can only take its
    /// reference heading from here. Seeded with anything else (field +X, or
    /// the previous leg's final heading) the RAMSETE law reads a heading
    /// error of up to π against a robot that is already lined up, and spends
    /// the first half second backing up (`v_ref·cos(e_θ) < 0`) and spinning
    /// while the reference slews round to the true tangent.
    departure_heading_rad: f64,
    /// last finite reference heading, held when the reference velocity is ~0
    /// (start/end of the profile) so the heading error stays well-defined.
    /// also the slew-limited state this follower's `ref_heading` tracks toward
    /// each tick (see [`MAX_TANK_REF_HEADING_SLEW_RADPS`]).
    last_ref_theta_rad: f64,
    /// wall-clock time of the previous `tick()` call, `None` before the first
    /// tick. Used only to compute `dt` for the reference-heading slew limit;
    /// the RAMSETE control law itself is time-insensitive to `dt` (it samples
    /// the trajectory directly at `now_s`).
    last_tick_time_s: Option<f64>,
    /// scale on RAMSETE's position feedback (the along-track `k·e_x` and the
    /// lateral `b·v·sinc(e_θ)·e_y` terms): translation kP over the default's.
    translation_scale: f64,
    /// scale on RAMSETE's heading feedback (`k·e_θ`): rotation kP over the
    /// default's.
    rotation_scale: f64,
    /// whether the commands pass through a bound on their change
    /// ([`PathFollower::bound_output`])
    output_bounded: bool,
    /// the trajectory's speed at its end, which the braking ceiling slows to
    end_speed_mps: f64,
    /// the delay before a command acts ([`PathFollower::set_latency`])
    latency_s: f64,
    /// the measured drivetrain lag braking allows for
    /// ([`PathFollower::brake_for_lag`])
    brake_lag_s: f64,
    /// the commands sent and still in flight
    /// ([`PathFollower::use_sent_history`])
    sent: SentHistory,
}

/// The fastest command, held for one loop of `dt` seconds and then slowed by
/// `braking * dt` each loop after, that comes down to `end_speed_mps` within
/// `left_m`: `sqrt(v_end^2 + 2 a L + (a dt / 2)^2) - a dt / 2`. A command
/// held for a loop covers `v dt` where the continuous profile covers
/// `(v - a dt / 2) dt`, so the continuous `sqrt(v_end^2 + 2 a L)` runs
/// `v dt / 2` past the end, about 5 cm from 4.6 m/s at a 20 ms loop.
fn braking_ceiling_mps(end_speed_mps: f64, braking: f64, left_m: f64, dt: f64) -> f64 {
    let half_step = 0.5 * braking * dt;
    (end_speed_mps * end_speed_mps + 2.0 * braking * left_m + half_step * half_step).sqrt()
        - half_step
}

/// Whether a planned heading faces against the travel direction `tangent`:
/// more than a quarter turn from it, as on a differential plan driven
/// backward.
fn faces_against(heading_rad: f64, tangent_rad: f64) -> bool {
    (heading_rad - tangent_rad).cos_p() < 0.0
}

/// maximum slew of the tank follower's velocity-derived reference heading (rad/s).
///
/// a steer-rate cap limits sustained curved travel but does not bound a direction
/// reversal at a near-stationary cusp. An unslewed tight U-turn measures ~32.7 rad/s
/// of commanded omega in `tank_followers_bounded_omega_through_tight_reversal`.
/// the 2π rad/s ceiling bounds the reference slew and final output to one chassis
/// rotation per second. Tank heading is derived from velocity, so the baked
/// holonomic `HeadingSpec` slew limit does not apply here.
const MAX_TANK_REF_HEADING_SLEW_RADPS: f64 = 2.0 * std::f64::consts::PI;

impl DifferentialFollower {
    /// RAMSETE convergence gain (larger => tighter tracking). WPILib default.
    const B: f64 = 2.0;
    /// RAMSETE damping ratio in (0, 1). WPILib default.
    const ZETA: f64 = 0.7;
    /// the reference speed RAMSETE's along-track gain is taken at once a
    /// bounded reference has ended at a moving end (m/s): 2 zeta sqrt(b) 0.5
    /// = 1 /s on the remaining along-track error
    const SETTLE_SPEED_MPS: f64 = 0.5;

    /// a tank follower on the WPILib RAMSETE response, the one
    /// [`FollowerGains::defaults`] gives.
    pub fn new(trajectory: Trajectory, start_time_s: f64) -> Self {
        Self::with_gains(trajectory, FollowerGains::defaults(), start_time_s)
    }

    /// a tank follower whose feedback the follower gains scale.
    ///
    /// Standard tank control is RAMSETE, which has no PID terms. The
    /// proportional gains scale its feedback instead, measured against
    /// [`FollowerGains::defaults`]: at kP 8 (translation) and 6 (rotation) the
    /// response is WPILib's `b = 2, ζ = 0.7`; doubling translation kP doubles
    /// the position correction, doubling rotation kP doubles the heading
    /// correction, and zero leaves that axis on feedforward alone. kI and kD
    /// have no RAMSETE counterpart and are not used.
    pub fn with_gains(trajectory: Trajectory, gains: FollowerGains, start_time_s: f64) -> Self {
        trajectory.warm_nearest_point_queries();
        let start_heading_rad = trajectory.sample(0.0).target_heading_rad;
        let departure_heading_rad = trajectory
            .initial_travel_heading_rad()
            .map(|tangent| {
                if faces_against(start_heading_rad, tangent) {
                    wrap_pi(tangent + std::f64::consts::PI)
                } else {
                    tangent
                }
            })
            .unwrap_or(start_heading_rad);
        let end_speed_mps = trajectory
            .sample(trajectory.duration_s())
            .velocity
            .magnitude();
        Self {
            trajectory,
            start_time_s,
            departure_heading_rad,
            pause_started_s: None,
            last_ref_theta_rad: departure_heading_rad,
            last_tick_time_s: None,
            translation_scale: 1.0,
            rotation_scale: 1.0,
            output_bounded: false,
            end_speed_mps,
            latency_s: 0.0,
            brake_lag_s: 0.0,
            sent: SentHistory::default(),
        }
        .gains_applied(gains)
    }

    fn gains_applied(mut self, gains: FollowerGains) -> Self {
        self.set_gains(gains);
        self
    }
}

impl PathFollower for DifferentialFollower {
    /// rescale the RAMSETE feedback without touching the clock or the
    /// reference-heading slew state ([`DifferentialFollower::with_gains`]).
    /// A non-finite or negative proportional gain leaves its axis as it was.
    fn bound_output(&mut self) {
        self.output_bounded = true;
    }

    fn set_latency(&mut self, latency_s: f64) {
        self.latency_s = if latency_s.is_finite() {
            latency_s.clamp(0.0, 0.1)
        } else {
            0.0
        };
    }

    fn brake_for_lag(&mut self, lag_s: f64) {
        self.brake_lag_s = if lag_s.is_finite() {
            lag_s.clamp(0.0, 0.1)
        } else {
            0.0
        };
    }

    fn use_sent_history(&mut self, history: &SentHistory) {
        self.sent = *history;
    }

    fn set_gains(&mut self, gains: FollowerGains) {
        let defaults = FollowerGains::defaults();
        if gains.kp_xy.is_finite() && gains.kp_xy >= 0.0 {
            self.translation_scale = gains.kp_xy / defaults.kp_xy;
        }
        if gains.kp_theta.is_finite() && gains.kp_theta >= 0.0 {
            self.rotation_scale = gains.kp_theta / defaults.kp_theta;
        }
    }

    fn tick(
        &mut self,
        current_pose: Pose2d,
        now_s: f64,
        _heading_override_rad: Option<f64>,
    ) -> ChassisSpeeds {
        // reject a non-finite current_pose before touching any state
        // (including last_ref_theta_rad / last_tick_time_s below).
        if !pose_is_finite(&current_pose) || !now_s.is_finite() {
            return ChassisSpeeds::ZERO;
        }
        let t = (self.pause_started_s.unwrap_or(now_s) - self.start_time_s).max(0.0);
        let st = self.trajectory.sample(t);
        let dt = match self.last_tick_time_s {
            Some(prev) => (now_s - prev).clamp(1e-3, 0.1),
            None => 0.02,
        };

        // reference linear speed and heading (the trajectory tangent). The raw
        // heading is recomputed fresh from the velocity vector every tick, held
        // at the last well-defined value when v_ref is ~0 (start/end of the
        // profile, or a reversal cusp where speed collapses toward zero). On
        // the first tick of a leg that last value is the path's departure
        // tangent (`departure_heading_rad`), so a from-rest start reads a
        // zero heading error against a robot already lined up with the path.
        //
        // A plan driven backward faces its tangent plus pi
        // ([`crate::replanner::drives_backward`]); there the reference
        // heading is the tangent turned around and the reference speed is
        // negative, RAMSETE's law for a reversed reference.
        let speed_ref = st.velocity.magnitude();
        let (raw_ref_heading, v_ref) = if speed_ref > 1e-6 {
            let tangent = st.velocity.dy_m.atan2_p(st.velocity.dx_m);
            if faces_against(st.target_heading_rad, tangent) {
                (wrap_pi(tangent + std::f64::consts::PI), -speed_ref)
            } else {
                (tangent, speed_ref)
            }
        } else {
            (self.last_ref_theta_rad, 0.0)
        };

        // slew-limit how fast the reference heading actually used by the RAMSETE
        // law may move per tick (see MAX_TANK_REF_HEADING_SLEW_RADPS doc). The
        // first tick has no prior timestamp to slew from and snaps to the raw
        // value. A repeated or backwards timestamp funds no slew at all, so the
        // held reference stands and the clock it is measured against keeps the
        // last advancing time, as TrajectoryFollower's nonadvancing samples do.
        let ref_heading = match self.last_tick_time_s {
            Some(previous) if now_s > previous => {
                let max_step = MAX_TANK_REF_HEADING_SLEW_RADPS * (now_s - previous);
                wrap_pi(
                    self.last_ref_theta_rad
                        + wrap_pi(raw_ref_heading - self.last_ref_theta_rad)
                            .clamp(-max_step, max_step),
                )
            }
            Some(_) => self.last_ref_theta_rad,
            None => raw_ref_heading,
        };
        if self
            .last_tick_time_s
            .map_or(true, |previous| now_s > previous)
        {
            self.last_ref_theta_rad = ref_heading;
            self.last_tick_time_s = Some(now_s);
        }
        // reference angular velocity ω = dθ/dt = (vx·ay − vy·ax) / |v|².
        let v2 = st.velocity.dx_m * st.velocity.dx_m + st.velocity.dy_m * st.velocity.dy_m;
        let omega_ref = if v2 > 1e-9 {
            (st.velocity.dx_m * st.acceleration.dy_m - st.velocity.dy_m * st.acceleration.dx_m) / v2
        } else {
            0.0
        };

        // Pose error in the robot frame.
        let dx = st.position.x_m - current_pose.x_m;
        let dy = st.position.y_m - current_pose.y_m;
        let cos_h = current_pose.theta_rad.cos_p();
        let sin_h = current_pose.theta_rad.sin_p();
        let e_x = cos_h * dx + sin_h * dy; // along robot forward
        let e_theta = wrap_pi(ref_heading - current_pose.theta_rad);

        // RAMSETE control law (Tempo's field convention has +Y to the robot's
        // left, so the lateral error feeds omega with v_ref directly).
        let e_y = -sin_h * dx + cos_h * dy; // along robot left
        let k = 2.0 * Self::ZETA * (omega_ref * omega_ref + Self::B * v_ref * v_ref).sqrt();
        let braking = self.trajectory.artifact_max_acceleration_mps2();
        // once a bounded reference has ended, RAMSETE's gain, which scales
        // with the reference's speed, no longer closes the gap along the
        // heading that the limits left the robot short of or past its end.
        // At a moving end the gain keeps a floor taken at `SETTLE_SPEED_MPS`.
        // At a rest end, where it is zero, the gap closes on the translation
        // kP, the holonomic follower's law on the same error, and no faster
        // than the speed the leg's acceleration stops from within it,
        // `sqrt(2 * a * e_x)`. A drivetrain lagging its commands by 150 ms
        // coasts about 8 cm past a 3 cm target; the floor's 1 /s, scaled by
        // kP 3 over 8, brings it back at 3 cm/s, and the settle watchdog
        // ends the leg 6.3 cm away. The turn keeps RAMSETE's own gain, so a
        // stopped robot does not spin toward a lateral offset.
        let ended = self.output_bounded && t >= self.trajectory.duration_s();
        let along = if ended && v_ref == 0.0 {
            let mut along = self.translation_scale * FollowerGains::defaults().kp_xy * e_x;
            if braking.is_finite() && braking > 0.0 {
                let stoppable = (2.0 * braking * e_x.abs()).sqrt();
                along = along.clamp(-stoppable, stoppable);
            }
            along
        } else if ended {
            let v_gain = v_ref.abs().max(Self::SETTLE_SPEED_MPS);
            let k_settle =
                2.0 * Self::ZETA * (omega_ref * omega_ref + Self::B * v_gain * v_gain).sqrt();
            self.translation_scale * (k_settle * e_x)
        } else {
            self.translation_scale * (k * e_x)
        };
        let mut v = v_ref * e_theta.cos_p() + along;
        let mut omega = omega_ref
            + self.rotation_scale * (k * e_theta)
            + self.translation_scale * (Self::B * v_ref * sinc(e_theta) * e_y);

        // clamp the commanded linear speed to the drivetrain's max speed, as
        // TrajectoryFollower does. The RAMSETE catch-up term (k*e_x) is otherwise
        // unbounded: on a representative mid-path shove the unclamped output
        // reaches ~9.7 m/s against a 5.0 m/s ceiling
        // (`differential_follower_output_bounded_under_shove`). WPILib's
        // RamseteController leaves it unbounded. Only v is clamped (sign
        // preserved); omega and vy=0.0 are left to the drivetrain's wheel-speed
        // desaturation.
        let cap = self.trajectory.max_velocity_mps();
        if v.abs() > cap && cap > 0.0 {
            v = v.signum() * cap;
        }
        // and to the speed the trajectory's acceleration can still bring down
        // to its end speed over the path the robot has left, as
        // TrajectoryFollower's command is when its output is bounded
        if self.output_bounded && braking.is_finite() && braking > 0.0 {
            // the robot's distance behind its reference along the reference's
            // travel, which a tank driving in reverse has opposite its nose
            let behind = if speed_ref > 1e-9 {
                (dx * st.velocity.dx_m + dy * st.velocity.dy_m) / speed_ref
            } else {
                dx.hypot_p(dy)
            };
            // and the robot still covers what the commands in flight carry
            let (fx, fy, _) = self
                .sent
                .in_flight(now_s, self.latency_s, current_pose.theta_rad);
            let carried = if speed_ref > 1e-9 {
                (fx * st.velocity.dx_m + fy * st.velocity.dy_m) / speed_ref
            } else {
                0.0
            };
            // and runs on at its speed for the part of a measured lag the
            // latency does not lead by
            let unled = v.abs() * (self.brake_lag_s - self.latency_s).max(0.0);
            let left =
                (self.trajectory.arc_length_m() - st.arc_length_m + behind - carried - unled)
                    .max(0.0);
            let ceiling = braking_ceiling_mps(self.end_speed_mps, braking, left, dt);
            if v.abs() > ceiling {
                v = v.signum() * ceiling;
            }
        }

        // clamp the commanded angular speed to the same chassis ceiling as the
        // ref_heading slew above. RAMSETE's e_theta is bounded to [-π, π] by
        // wrap_pi, but the gain k grows with v_ref, so a fast robot recovering
        // from a tight reversal can still combine a slew-smoothed e_theta with a
        // large k into a many-rad/s omega.
        if omega.abs() > MAX_TANK_REF_HEADING_SLEW_RADPS {
            omega = omega.signum() * MAX_TANK_REF_HEADING_SLEW_RADPS;
        }

        ChassisSpeeds {
            vx_mps: v,
            vy_mps: 0.0, // tank: no lateral motion
            omega_rad_ps: omega,
        }
    }

    /// time-controlled: done once the trajectory's planned duration has elapsed.
    fn is_complete(&self, now_s: f64) -> bool {
        (self.pause_started_s.unwrap_or(now_s) - self.start_time_s) >= self.trajectory.duration_s()
    }
    fn is_time_indexed(&self) -> bool {
        true
    }

    fn tracking_error_m(&self, current_pose: Pose2d, _now_s: f64) -> f64 {
        // Match the holonomic trajectory follower: cross-track displacement
        // triggers a re-route, while lag along the route does not.
        let (_s, cross_track) = closest_arc(&self.trajectory, current_pose.x_m, current_pose.y_m);
        cross_track
    }

    fn target_state(&self, now_s: f64) -> TrajectoryState {
        self.trajectory
            .sample((self.pause_started_s.unwrap_or(now_s) - self.start_time_s).max(0.0))
    }

    fn tracking_error_with_arc(&self, current_pose: Pose2d, _now_s: f64) -> (f64, Option<f64>) {
        geometric_tracking_error_with_arc(&self.trajectory, current_pose)
    }

    fn trajectory(&self) -> &Trajectory {
        &self.trajectory
    }
    fn set_start_time(&mut self, now_s: f64) {
        self.start_time_s = now_s;
        // a rebase is a segment transition (replanner.rs::rebase_time). Slew
        // state from the old segment (last_ref_theta_rad and its tick clock)
        // must not carry over, or the first post-rebase tick slews from a stale
        // heading toward the new segment-start tangent: up to π/2π ≈ 0.5 s of
        // wrong reference heading, up to 2π rad/s of spurious rotation, and a
        // sign-flipped v (v_ref·cos(e_theta) < 0 for |e_theta| > π/2). With the
        // tick clock cleared the next tick snaps to the raw reference heading
        // like a first tick, as TrajectoryFollower::set_start_time's
        // `last_tick_time_s = None` reset does. The held heading goes back to
        // the departure tangent because the rebased profile starts from rest:
        // that first tick has no reference velocity to read a heading from.
        self.last_tick_time_s = None;
        self.last_ref_theta_rad = self.departure_heading_rad;
        self.pause_started_s = None;
    }

    // unlike a rebase, the slew state stays: the leg and its heading carry on.
    fn shift_clock(&mut self, offset_s: f64) {
        self.start_time_s += offset_s;
        self.pause_started_s = self.pause_started_s.map(|t| t + offset_s);
        self.last_tick_time_s = self.last_tick_time_s.map(|t| t + offset_s);
    }

    fn reset_transients(&mut self) {
        let paused = self.pause_started_s;
        self.set_start_time(self.start_time_s);
        self.pause_started_s = paused;
    }

    fn set_progress_paused(&mut self, paused: bool, now_s: f64) {
        set_progress_pause(
            &mut self.start_time_s,
            &mut self.pause_started_s,
            paused,
            now_s,
        );
    }
}

/// `sin(x)/x` with the removable singularity at 0 handled (-> 1); the RAMSETE
/// lateral-error term.
fn sinc(x: f64) -> f64 {
    if x.abs() < 1e-9 {
        1.0
    } else {
        x.sin_p() / x
    }
}

/// Signed cross-track error of `(x, y)` relative to a path point `foot` whose
/// tangent heading is `tangent_rad`: the component along the path's left normal.
/// positive => the robot is to the **left** of the path direction.
#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn commands_stamped_after_now_add_no_motion_in_flight() {
        // eight 20 ms commands at 1 m/s, the last sent now, carry the robot
        // 2 cm over 20 ms of latency; a record whose stamps lie ahead of now
        // (a clock that moved twice) predicts none of its future
        let forward = ChassisSpeeds {
            vx_mps: 1.0,
            vy_mps: 0.0,
            omega_rad_ps: 0.0,
        };
        let mut history = SentHistory::default();
        for k in 0..8 {
            history.record(k as f64 * 0.02, forward);
        }
        let now = 7.0 * 0.02;
        let (dx, _, _) = history.in_flight(now, 0.02, 0.0);
        assert!((dx - 0.02).abs() < 1e-12, "{dx}");
        history.shift(10.0);
        let (dx, _, _) = history.in_flight(now, 0.02, 0.0);
        assert_eq!(dx, 0.0);
    }

    /// Eight commands 20 ms apart at `speed(k)` along `way(k)` (rad, robot
    /// frame), turning at `omega`.
    fn sent_commands(
        speed: impl Fn(usize) -> f64,
        way: impl Fn(usize) -> f64,
        omega: f64,
    ) -> SentHistory {
        let mut history = SentHistory::default();
        for k in 0..8 {
            history.record(
                k as f64 * 0.02,
                ChassisSpeeds {
                    vx_mps: speed(k) * way(k).cos(),
                    vy_mps: speed(k) * way(k).sin(),
                    omega_rad_ps: omega,
                },
            );
        }
        history
    }

    /// The motion over `[from, to]` of a robot that starts facing `heading`
    /// and moves at the speed of the command sent `lags.drive_s` before each
    /// instant along the direction of the one sent `lags.steer_s` before it,
    /// in steps of 10 microseconds.
    fn stepped(
        speed: impl Fn(usize) -> f64,
        way: impl Fn(usize) -> f64,
        omega: f64,
        lags: Lags,
        from: f64,
        to: f64,
        heading: f64,
    ) -> (f64, f64, f64) {
        let sent_at = |time: f64, lag: f64| ((time - lag) / 0.02 + 1e-9).floor();
        let (mut dx, mut dy, mut dtheta) = (0.0, 0.0, 0.0);
        let step = 1e-5;
        let steps = ((to - from) / step).round() as usize;
        for i in 0..steps {
            let time = from + (i as f64 + 0.5) * step;
            let by_speed = sent_at(time, lags.drive_s);
            if by_speed < 0.0 {
                continue;
            }
            let by_speed = (by_speed as usize).min(7);
            let by_way = (sent_at(time, lags.steer_s).max(0.0) as usize).min(7);
            let facing = heading + dtheta + way(by_way);
            dx += speed(by_speed) * facing.cos() * step;
            dy += speed(by_speed) * facing.sin() * step;
            dtheta += omega * step;
        }
        (dx, dy, dtheta)
    }

    /// A steering that answers after a different lag than the drive moves
    /// the robot at one command's speed along another's direction, also
    /// while the robot turns.
    #[test]
    fn a_replay_on_two_lags_takes_each_commands_speed_and_direction_as_they_arrive() {
        let speed = |k: usize| 1.0 + 0.3 * k as f64;
        let way = |k: usize| 0.2 + 0.1 * k as f64;
        for omega in [0.0, 2.0] {
            let history = sent_commands(speed, way, omega);
            for lags in [
                Lags {
                    drive_s: 0.045,
                    steer_s: 0.030,
                },
                Lags {
                    drive_s: 0.030,
                    steer_s: 0.050,
                },
                Lags {
                    drive_s: 0.045,
                    steer_s: 0.0,
                },
            ] {
                for (from, to) in [(0.06, 0.08), (0.05, 0.135), (0.0, 0.14)] {
                    let (dx, dy, dtheta) = history.moved(from, to, lags, 0.4);
                    let (ex, ey, etheta) = stepped(speed, way, omega, lags, from, to, 0.4);
                    assert!(
                        (dx - ex).abs() < 2e-5 && (dy - ey).abs() < 2e-5,
                        "{lags:?} over {from}..{to} turning {omega}: ({dx}, {dy}) against ({ex}, {ey})"
                    );
                    assert!((dtheta - etheta).abs() < 1e-9, "{dtheta} against {etheta}");
                }
            }
        }
    }

    /// One lag for both is the replay a single latency always had, to the
    /// bit.
    #[test]
    fn a_replay_on_equal_lags_is_the_replay_on_one() {
        let history = sent_commands(|k| 1.0 + 0.3 * k as f64, |k| 0.1 * k as f64, 1.5);
        for lag in [0.0, 0.02, 0.045, 0.1] {
            assert_eq!(
                history.moved(0.03, 0.14, Lags::one(lag), 0.4),
                history.moved(0.03, 0.14, lag, 0.4)
            );
            assert_eq!(
                history.in_flight_toward(0.14, Lags::one(lag), 0.4, Some([0.0, 1.0])),
                history.in_flight(0.14, lag, 0.4)
            );
        }
    }

    /// The steering reaches the command a tick is about to send before the
    /// wheels reach its speed: the motion in flight ends along that
    /// command's direction, or along the newest sent one's without it.
    #[test]
    fn the_motion_in_flight_ends_along_the_command_about_to_be_sent() {
        // 2 m/s along x, the newest command sent at 0.14 s
        let history = sent_commands(|_| 2.0, |_| 0.0, 0.0);
        let lags = Lags {
            drive_s: 0.045,
            steer_s: 0.030,
        };
        let (dx, dy, _) = history.in_flight(0.14, lags, 0.0);
        assert!(
            (dx - 0.09).abs() < 1e-12 && dy.abs() < 1e-12,
            "({dx}, {dy})"
        );
        // the command sent at 0.14 s points along y: its direction arrives
        // at 0.17 s, 15 ms before the 0.185 s the motion in flight runs to
        let (dx, dy, _) = history.in_flight_toward(0.14, lags, 0.0, Some([0.0, 3.0]));
        assert!(
            (dx - 0.06).abs() < 1e-12 && (dy - 0.03).abs() < 1e-12,
            "({dx}, {dy})"
        );
        // a steering slower than the drive has not reached it by then
        let slow = Lags {
            drive_s: 0.030,
            steer_s: 0.045,
        };
        let (dx, dy, _) = history.in_flight_toward(0.14, slow, 0.0, Some([0.0, 3.0]));
        assert!(
            (dx - 0.06).abs() < 1e-12 && dy.abs() < 1e-12,
            "({dx}, {dy})"
        );
    }

    /// A command that reverses the travel is reached by running the wheels
    /// the other way, not by steering half a turn: the robot keeps the way
    /// it moves until the reversed speed arrives.
    #[test]
    fn a_reversed_command_keeps_the_travel_until_its_speed_arrives() {
        // 2 m/s forward, then 1 m/s backward from the command at 0.08 s
        let history = sent_commands(
            |k| if k < 4 { 2.0 } else { 1.0 },
            |k| if k < 4 { 0.0 } else { std::f64::consts::PI },
            0.0,
        );
        let lags = Lags {
            drive_s: 0.045,
            steer_s: 0.030,
        };
        // the reversed direction arrives at 0.11 s, its speed at 0.125 s
        let (dx, dy, _) = history.moved(0.10, 0.12, lags, 0.0);
        assert!((dx - 0.04).abs() < 1e-12 && dy.abs() < 1e-9, "({dx}, {dy})");
        let (dx, _, _) = history.moved(0.13, 0.14, lags, 0.0);
        assert!((dx + 0.01).abs() < 1e-12, "{dx}");
    }

    use crate::field::Point2d;
    use crate::spline::Spline;
    use crate::trajectory::TrajectoryConstraints;
    use approx::assert_relative_eq;

    /// deterministic standard normal samples (xorshift64 and Box-Muller)
    struct Gauss(u64);

    impl Gauss {
        fn uniform(&mut self) -> f64 {
            self.0 ^= self.0 << 13;
            self.0 ^= self.0 >> 7;
            self.0 ^= self.0 << 17;
            ((self.0 >> 11) as f64 + 0.5) / (1u64 << 53) as f64
        }
        fn next(&mut self) -> f64 {
            let (u, v) = (self.uniform(), self.uniform());
            (-2.0 * u.ln()).sqrt() * (2.0 * std::f64::consts::PI * v).cos()
        }
    }

    /// a robot driving +x at 1 m/s through a drivetrain that acts `lag` after
    /// each command, the commands recorded as the follower records them, and
    /// the measured pose `truth + noise` observed every loop. Returns the
    /// observed and true x of every loop.
    fn observe_drive(
        lag: f64,
        sigma_m: f64,
        mut displace: impl FnMut(usize) -> f64,
    ) -> Vec<(f64, f64, Pose2d)> {
        let mut history = SentHistory::default();
        let mut gauss = Gauss(0x9e37_79b9_7f4a_7c15);
        let command = ChassisSpeeds {
            vx_mps: 1.0,
            vy_mps: 0.0,
            omega_rad_ps: 0.0,
        };
        let mut out = Vec::new();
        for k in 0..400 {
            let now = k as f64 * 0.02;
            // the drivetrain starts moving `lag` after the first command
            let truth = (now - lag).max(0.0) + displace(k);
            let measured = Pose2d::new(truth + sigma_m * gauss.next(), sigma_m * gauss.next(), 0.0);
            let observed = history.observe(now, measured, lag);
            out.push((truth, observed.x_m, measured));
            history.record(now, command);
        }
        out
    }

    #[test]
    fn a_measurement_the_commands_explain_is_observed_bit_for_bit() {
        for lag in [0.0, 0.02, 0.1] {
            for (_, observed, measured) in observe_drive(lag, 0.0, |_| 0.0) {
                assert_eq!(observed.to_bits(), measured.x_m.to_bits(), "lag {lag}");
            }
        }
        // odometry that runs 2% slow of the commands is model error, not noise
        let mut history = SentHistory::default();
        let command = ChassisSpeeds {
            vx_mps: 2.0,
            vy_mps: 0.5,
            omega_rad_ps: 0.3,
        };
        for k in 0..200 {
            let now = k as f64 * 0.02;
            let t = now * 0.98;
            let measured = Pose2d::new(2.0 * t, 0.5 * t, 0.3 * t);
            let observed = history.observe(now, measured, 0.02);
            assert_eq!(observed, measured, "loop {k}");
            history.record(now, command);
        }
    }

    #[test]
    fn white_pose_noise_is_observed_at_under_half_its_spread() {
        let run = observe_drive(0.02, 0.02, |_| 0.0);
        let spread = |f: &dyn Fn(&(f64, f64, Pose2d)) -> f64| {
            let tail = &run[100..];
            (tail.iter().map(|r| f(r).powi(2)).sum::<f64>() / tail.len() as f64).sqrt()
        };
        let measured = spread(&|(truth, _, m)| m.x_m - truth);
        let observed = spread(&|(truth, o, _)| o - truth);
        assert!(measured > 0.015, "{measured}");
        assert!(observed < 0.5 * measured, "{observed} against {measured}");
    }

    #[test]
    fn a_real_displacement_through_noise_is_taken_in_within_a_few_loops() {
        // a push the commands did not cause moves the robot 10 cm at loop
        // 200; the estimate follows it as fast as its 50 ms longest lag
        let run = observe_drive(0.02, 0.02, |k| if k >= 200 { 0.1 } else { 0.0 });
        let settled = &run[215..245];
        let mean = settled.iter().map(|(t, o, _)| o - t).sum::<f64>() / settled.len() as f64;
        assert!(mean.abs() < 0.01, "{mean}");
    }

    #[test]
    fn a_jump_a_gap_or_a_backward_clock_starts_the_observed_pose_again() {
        let mut history = SentHistory::default();
        let mut gauss = Gauss(7);
        let mut now = 0.0;
        let mut observe = |history: &mut SentHistory, now: f64, x: f64| {
            let measured = Pose2d::new(x + 0.02 * gauss.next(), 0.02 * gauss.next(), 0.0);
            (history.observe(now, measured, 0.0), measured)
        };
        for _ in 0..100 {
            observe(&mut history, now, 0.0);
            history.record(now, ChassisSpeeds::ZERO);
            now += 0.02;
        }
        let (observed, measured) = observe(&mut history, now, 0.0);
        assert_ne!(observed, measured, "noise is filtered by now");
        // relocalized a metre away
        now += 0.02;
        let (observed, measured) = observe(&mut history, now, 1.0);
        assert_eq!(observed, measured);
        // a loop 0.2 s late
        now += 0.2;
        let (observed, measured) = observe(&mut history, now, 1.0);
        assert_eq!(observed, measured);
        // a clock that stepped back
        let (observed, measured) = observe(&mut history, now - 0.5, 1.0);
        assert_eq!(observed, measured);
    }

    #[test]
    fn a_relocalization_jump_restarts_the_observed_pose_however_fast_the_robot_drives() {
        // 4 m/s on a 20 ms loop: a 0.78 m measured step is a relocalization
        // (`is_pose_jump`) though only 0.70 m of it is beyond the 8 cm the
        // commands carried the robot. The observed pose is the new
        // measurement on that loop and the next, with nothing carried over.
        let mut history = SentHistory::default();
        let command = ChassisSpeeds {
            vx_mps: 4.0,
            vy_mps: 0.0,
            omega_rad_ps: 0.0,
        };
        let mut x = 0.0;
        let mut now = 0.0;
        for _ in 0..50 {
            history.observe(now, Pose2d::new(x, 0.0, 0.0), 0.02);
            history.record(now, command);
            now += 0.02;
            x += 0.08;
        }
        let previous = x - 0.08;
        let jumped = Pose2d::new(previous + 0.78, 0.0, 0.0);
        assert!(is_pose_jump(Pose2d::new(previous, 0.0, 0.0), jumped));
        assert_eq!(history.observe(now, jumped, 0.02), jumped);
        history.record(now, ChassisSpeeds::ZERO);
        now += 0.02;
        let held = Pose2d::new(jumped.x_m + 0.08, 0.0, 0.0);
        assert_eq!(history.observe(now, held, 0.02), held);
    }

    #[test]
    fn every_copy_of_the_record_observes_one_pose_per_loop() {
        let mut runtime = SentHistory::default();
        let mut gauss = Gauss(11);
        for k in 0..100 {
            let now = k as f64 * 0.02;
            let measured = Pose2d::new(
                0.02 * gauss.next(),
                0.02 * gauss.next(),
                0.01 * gauss.next(),
            );
            let observed = runtime.observe(now, measured, 0.02);
            // a leg's follower holds a copy and observes the same loop again
            let mut follower = runtime;
            assert_eq!(follower.observe(now, measured, 0.02), observed);
            assert_eq!(runtime.observe(now, measured, 0.02), observed);
            // another pose at the same time is taken as measured, unrecorded
            let other = Pose2d::new(measured.x_m + 0.1, measured.y_m, measured.theta_rad);
            assert_eq!(follower.observe(now, other, 0.02), other);
            assert_eq!(follower, runtime);
            runtime.record(now, ChassisSpeeds::ZERO);
        }
    }

    #[test]
    fn rotation_prediction_matches_full_motion_bits() {
        let mut history = SentHistory::default();
        for i in 0..32 {
            let now = i as f64 * 0.02;
            history.record(
                now,
                ChassisSpeeds {
                    vx_mps: (i as f64 * 0.7).sin_p(),
                    vy_mps: (i as f64 * 0.3).cos_p(),
                    omega_rad_ps: (i as f64 * 1.3).sin_p(),
                },
            );
            for at in [now - 0.04, now, now + 0.02, f64::NAN] {
                for lag in [0.0, -0.02, 0.01, 0.02, 0.1, f64::INFINITY, f64::NAN] {
                    assert_eq!(
                        history.in_flight_rotation(at, lag).to_bits(),
                        history.in_flight(at, lag, 0.37).2.to_bits(),
                    );
                }
            }
        }
    }

    #[test]
    fn a_noisy_pose_moves_the_command_by_under_half_of_kp_times_its_noise() {
        // the follower holding a robot on its reference while the pose it
        // reads jitters by 2 cm a loop: the proportional term alone would
        // move the command by kp * 2 cm = 0.16 m/s a loop
        let mut follower =
            TrajectoryFollower::new(straight_trajectory(), FollowerGains::defaults(), 0.0);
        follower.set_latency(0.02);
        let mut gauss = Gauss(3);
        let mut commands = Vec::new();
        for i in 0..300 {
            let now = i as f64 * 0.02;
            let reference = follower.trajectory().sample(now);
            let pose = Pose2d::new(
                reference.position.x_m + 0.02 * gauss.next(),
                reference.position.y_m + 0.02 * gauss.next(),
                reference.target_heading_rad,
            );
            commands.push(follower.tick(pose, now).vy_mps);
        }
        let tail = &commands[100..];
        let rms = (tail.iter().map(|v| v * v).sum::<f64>() / tail.len() as f64).sqrt();
        assert!(rms < 0.5 * 8.0 * 0.02, "{rms}");
    }

    fn straight_trajectory() -> Trajectory {
        straight_trajectory_holding(0.0)
    }

    #[test]
    fn a_constant_rate_override_is_tracked_at_the_instant_the_command_acts() {
        // an aim sweeping at 1 rad/s through a drivetrain that acts 100 ms
        // after each command, with the follower told so: feedback reads the
        // aim where it will be when the command acts, so the robot settles on
        // it rather than rate * latency (5.7 degrees) behind
        let mut follower =
            TrajectoryFollower::new(straight_trajectory(), FollowerGains::defaults(), 0.0);
        follower.set_latency(0.1);
        let dt = 0.02;
        let delay = 5;
        let mut queue = std::collections::VecDeque::from(vec![0.0; delay]);
        let mut heading = 0.0;
        let mut error = 0.0;
        for i in 0..200 {
            let now = i as f64 * dt;
            let aim = 1.0 * now;
            let reference = follower.trajectory().sample(now);
            let pose = Pose2d::new(reference.position.x_m, reference.position.y_m, heading);
            let cmd = follower.tick_with_override(pose, now, Some(aim));
            queue.push_back(cmd.omega_rad_ps);
            heading += queue.pop_front().unwrap() * dt;
            error = wrap_pi(aim + dt - heading);
        }
        assert!(
            error.abs().to_degrees() < 0.5,
            "settled {:.2} degrees behind the aim",
            error.to_degrees()
        );
    }

    #[test]
    fn a_sweeping_override_is_fed_forward_and_a_snap_is_not() {
        // an aim sweeping at 1 rad/s with the robot already on it: feedback
        // sees no error, so only the override's own rate can turn the robot.
        let mut follower =
            TrajectoryFollower::new(straight_trajectory(), FollowerGains::defaults(), 0.0);
        let mut omega = 0.0;
        for i in 0..12 {
            let now = i as f64 * 0.02;
            let heading = now * 1.0;
            let state = follower.target_state(now);
            let pose = Pose2d::new(state.position.x_m, state.position.y_m, heading);
            omega = follower
                .tick_with_override(pose, now, Some(heading))
                .omega_rad_ps;
        }
        assert!((omega - 1.0).abs() < 0.01, "fed forward {omega} rad/s");

        // a jump to a new target is a snap: it adds nothing to the lead,
        // which decays. Differenced as a rate, the step reads 76 rad/s.
        let now = 12.0 * 0.02;
        let state = follower.target_state(now);
        let pose = Pose2d::new(state.position.x_m, state.position.y_m, 0.22);
        follower.tick_with_override(pose, now, Some(0.24 + 1.5));
        assert!(
            (follower.override_rate_rad_s - 0.5).abs() < 0.01,
            "a snap halves the lead, got {}",
            follower.override_rate_rad_s
        );
    }

    #[test]
    fn a_stalled_loop_integrates_at_most_one_capped_interval() {
        // a 3 s stall between two ticks with the same error integrates it over
        // the 0.1 s ceiling the feedforward interval uses, not the whole gap.
        let gains = FollowerGains {
            ki_xy: 1.0,
            ..FollowerGains::defaults()
        };
        let mut follower = TrajectoryFollower::new(straight_trajectory(), gains, 0.0);
        let off = |now: f64| {
            let state = follower_state(&straight_trajectory(), now);
            Pose2d::new(state.position.x_m, state.position.y_m - 0.1, 0.0)
        };
        follower.tick(off(0.0), 0.0);
        follower.tick(off(3.0), 3.0);
        assert!(
            (follower.integrator_y_m_s - 0.1 * 0.1).abs() < 1e-12,
            "integrated {} m·s",
            follower.integrator_y_m_s
        );
    }

    fn follower_state(trajectory: &Trajectory, now: f64) -> TrajectoryState {
        trajectory.sample(now)
    }

    #[test]
    fn paused_progress_preserves_reference_and_resumes_without_a_clock_jump() {
        for kind in [FollowerKind::Trajectory, FollowerKind::Differential] {
            let mut follower =
                make_follower(kind, straight_trajectory(), FollowerGains::defaults(), 0.0);
            let mut pose = Pose2d::new(0.0, 0.0, 0.0);
            for i in 0..25 {
                let now = i as f64 * 0.02;
                let state = follower.target_state(now);
                pose.x_m = state.position.x_m;
                follower.tick(pose, now, None);
            }
            follower.set_progress_paused(true, 0.5);
            let held = follower.target_state(0.5).position;
            for i in 25..50 {
                let now = i as f64 * 0.02;
                follower.set_progress_paused(true, now);
                let command = follower.tick(pose, now, Some(1.0));
                assert!(command.omega_rad_ps.is_finite());
                if matches!(kind, FollowerKind::Trajectory) {
                    assert!(command.omega_rad_ps > 0.0);
                }
                assert_eq!(follower.target_state(now).position, held, "{kind:?}");
            }
            assert!(
                !follower.is_complete(100.0),
                "{kind:?} advanced while paused"
            );
            follower.set_progress_paused(false, f64::NAN);
            assert!(!follower.is_complete(100.0));
            follower.set_progress_paused(false, 1.0);
            assert!(crate::geometry::distance(follower.target_state(1.0).position, held) < 1e-8);
            follower.set_progress_paused(true, 1.1);
            follower.set_start_time(2.0);
            assert!(!follower.is_complete(2.0));
            {
                assert_eq!(follower.target_state(2.0).position, Point2d::new(0.0, 0.0));
            }
        }
    }

    /// A +X straight-line trajectory whose baked heading profile holds
    /// `heading_rad` the whole way (the fixed-heading tests assert the robot
    /// faces this angle).
    fn straight_trajectory_holding(heading_rad: f64) -> Trajectory {
        let wps = [Point2d::new(0.0, 0.0), Point2d::new(10.0, 0.0)];
        let spline = Spline::fit_catmull_rom(&wps).unwrap();
        let constraints = TrajectoryConstraints {
            max_velocity_mps: 5.0,
            max_acceleration_mps2: 2.0,
            max_centripetal_mps2: 100.0,
            start_velocity_mps: 0.0,
            end_velocity_mps: 0.0,
            max_steer_rate_radps: 0.0,
            mecanum: None,
            drive: None,
        };
        Trajectory::build(
            &spline,
            constraints,
            50,
            &crate::rotation::HeadingSpec::hold(heading_rad),
        )
    }

    #[test]
    fn endpoint_hold_preserves_zero_end_profiles_and_active_flow() {
        for end_speed in [0.0, 1.4] {
            let spline =
                Spline::fit_catmull_rom(&[Point2d::new(0.0, 0.0), Point2d::new(4.0, 0.0)]).unwrap();
            let trajectory = Trajectory::build(
                &spline,
                TrajectoryConstraints {
                    max_velocity_mps: 2.0,
                    max_acceleration_mps2: 2.0,
                    max_centripetal_mps2: 3.0,
                    start_velocity_mps: 0.0,
                    end_velocity_mps: end_speed,
                    max_steer_rate_radps: 0.0,
                    mecanum: None,
                    drive: None,
                },
                80,
                &crate::rotation::HeadingSpec::hold(0.0),
            );
            let duration = trajectory.duration_s();
            let mut expected = Follower::new(trajectory.clone(), FollowerGains::defaults(), 0.0);
            let mut actual = Follower::new(trajectory, FollowerGains::defaults(), 0.0);
            for step in 0..100 {
                let now = duration * step as f64 / 100.0;
                assert!(!actual.hold_endpoint(now));
                let state = expected.target_state(now);
                let pose = Pose2d::new(state.position.x_m - 0.1, state.position.y_m + 0.02, 0.01);
                assert_eq!(actual.target_state(now), state);
                assert_eq!(actual.tick(pose, now), expected.tick(pose, now));
            }
            assert_eq!(actual.hold_endpoint(duration), end_speed > 0.0);
            assert!(!actual.hold_endpoint(duration + 1.0));
            if end_speed == 0.0 {
                let pose = Pose2d::new(4.1, 0.02, 0.01);
                assert_eq!(
                    actual.target_state(duration),
                    expected.target_state(duration)
                );
                assert_eq!(actual.tick(pose, duration), expected.tick(pose, duration));
            } else {
                let held = actual.target_state(duration);
                assert_eq!(held.velocity.magnitude(), 0.0);
                assert_eq!(held.acceleration.magnitude(), 0.0);
                assert_eq!(
                    actual.trajectory().sample(duration),
                    expected.trajectory().sample(duration)
                );
                actual.reset_transients();
                assert_eq!(actual.target_state(duration), held);
            }
        }
    }

    /// the tank-feasible tight U-turn/backtrack trajectory from
    /// `tank_followers_bounded_omega_through_tight_reversal`: waypoints fold
    /// back on themselves with a small lateral offset so the reversal isn't
    /// degenerately collinear. Tangent starts at ≈ 0 rad (+X) and ends at
    /// ≈ π (−X back toward the fold), stepping ~π across the cusp, the
    /// scenario that exercises the reference-heading slew limit.
    fn tight_uturn_differential_trajectory() -> Trajectory {
        let wps = [
            Point2d::new(0.0, 0.0),
            Point2d::new(2.0, 0.0),
            Point2d::new(1.0, 0.05),
        ];
        let spline = Spline::fit_catmull_rom(&wps).unwrap();
        let constraints = TrajectoryConstraints {
            max_velocity_mps: 5.0,
            max_acceleration_mps2: 2.0,
            max_centripetal_mps2: 100.0,
            start_velocity_mps: 0.0,
            end_velocity_mps: 0.0,
            max_steer_rate_radps: 0.0,
            mecanum: None,
            drive: None,
        };
        Trajectory::build_differential(
            &spline,
            constraints,
            200,
            &[],
            0.6, // track_m
            &crate::rotation::HeadingSpec::face_travel(0.0),
        )
    }

    /// a closed-loop trajectory whose start point equals its end point (a lap).
    fn closed_loop_trajectory() -> Trajectory {
        let wps = [
            Point2d::new(0.0, 0.0),
            Point2d::new(2.0, 0.0),
            Point2d::new(2.0, 2.0),
            Point2d::new(0.0, 2.0),
            Point2d::new(0.0, 0.0), // close the loop (end == start)
        ];
        let spline = Spline::fit_catmull_rom(&wps).unwrap();
        let constraints = TrajectoryConstraints {
            max_velocity_mps: 3.0,
            max_acceleration_mps2: 2.0,
            max_centripetal_mps2: 10.0,
            start_velocity_mps: 0.0,
            end_velocity_mps: 0.0,
            max_steer_rate_radps: 0.0,
            mecanum: None,
            drive: None,
        };
        Trajectory::build(
            &spline,
            constraints,
            80,
            &crate::rotation::HeadingSpec::hold(0.0),
        )
    }

    #[test]
    fn combined_tracking_projection_preserves_reference_bits_for_every_builtin() {
        for trajectory in [straight_trajectory(), closed_loop_trajectory()] {
            for kind in [FollowerKind::Trajectory, FollowerKind::Differential] {
                let follower =
                    make_follower(kind, trajectory.clone(), FollowerGains::defaults(), 0.0);
                for (x, y) in [
                    (0.0, 0.0),
                    (-0.0, 0.0),
                    (1.0, 0.25),
                    (2.0, -1.0),
                    (10.0, 0.0),
                    (1000.0, 1000.0),
                    (f64::NAN, 0.0),
                    (0.0, f64::INFINITY),
                    (f64::NEG_INFINITY, 0.0),
                ] {
                    let pose = Pose2d::new(x, y, 0.0);
                    let error = follower.tracking_error_m(pose, 0.5);
                    let (arc, _) = trajectory.closest_arc(x, y);
                    reset_projection_count();
                    let (combined_error, combined_arc) =
                        follower.tracking_error_with_arc(pose, 0.5);
                    assert_eq!(
                        combined_error.to_bits(),
                        error.to_bits(),
                        "{kind:?} ({x},{y})"
                    );
                    assert_eq!(
                        combined_arc.unwrap().to_bits(),
                        arc.to_bits(),
                        "{kind:?} ({x},{y})"
                    );
                    assert_eq!(projection_count(), 1);
                }
            }
        }
    }

    #[test]
    fn perfect_tracking_produces_only_feedforward() {
        // if the robot is exactly where the trajectory expects at time t (zero
        // position error), the PID contributes nothing and the only output is the
        // feedforward. The FF is sampled at the interval midpoint (t + dt/2) so it
        // carries acceleration anticipation, so compare against the midpoint velocity,
        // not v(t). (First tick => dt defaults to 0.02, so the midpoint is t + 0.01.)
        let traj = straight_trajectory();
        let duration = traj.duration_s();
        let mut follower = Follower::new(traj, FollowerGains::defaults(), 0.0);

        // sample at the middle where velocity is highest, robot matches exactly.
        let t = duration / 2.0;
        let expected = follower.target_state(t);
        let pose = Pose2d::new(expected.position.x_m, expected.position.y_m, 0.0);

        let cmd = follower.tick(pose, t);

        // no PID contribution (error zero), so robot-frame speeds ≈ the midpoint
        // feedforward (for a +X straight line at heading 0, robot frame = field frame).
        let ff_speed = follower.target_state(t + 0.01).velocity.magnitude();
        assert_relative_eq!(cmd.vx_mps, ff_speed, epsilon = 0.01);
        assert_relative_eq!(cmd.vy_mps, 0.0, epsilon = 0.01);
    }

    #[test]
    fn offset_robot_gets_corrective_velocity() {
        // Robot displaced +Y from where the trajectory wants it; the PID pushes
        // it back toward -Y.
        let traj = straight_trajectory();
        let duration = traj.duration_s();
        let mut follower = Follower::new(traj, FollowerGains::defaults(), 0.0);

        let t = duration / 2.0;
        let expected = follower.target_state(t);
        let pose = Pose2d::new(expected.position.x_m, expected.position.y_m + 0.2, 0.0);

        let cmd = follower.tick(pose, t);

        // target - current = expected - (expected + 0.2) = -0.2 in the field
        // frame, so the correction is -Y. With heading 0 the robot frame equals
        // the field frame, so vy is negative.
        assert!(
            cmd.vy_mps < -0.1,
            "expected negative vy correction, got {}",
            cmd.vy_mps
        );
    }

    #[test]
    fn trajectory_follower_output_is_bounded_when_lagging() {
        // a robot that has fallen far behind the time-indexed target must not be
        // commanded faster than the path's planned max speed. Unbounded, the PID
        // catch-up term (ff + kp·error) turns a few metres of lag into many m/s
        // over the drivetrain max, and downstream desaturation then distorts the
        // direction. Follower logic only, no sim.
        let traj = straight_trajectory();
        let cap = traj.max_velocity_mps(); // the drivetrain max this path was built under
        let mut f = Follower::new(traj, FollowerGains::defaults(), 0.0);
        let t = 2.236; // ~mid-path, target cruising in +X
        let target = f.target_state(t);
        // Place the robot 3 m behind on the line: position error alone is kp_xy·3 = 9 m/s.
        let pose = Pose2d::new(target.position.x_m - 3.0, 0.0, 0.0);
        let cmd = f.tick(pose, t);
        let speed = (cmd.vx_mps * cmd.vx_mps + cmd.vy_mps * cmd.vy_mps).sqrt();
        assert!(
            speed <= cap + 1e-6,
            "follower commanded {speed:.2} m/s, exceeding the drivetrain max {cap:.2} m/s (unbounded PID)"
        );
    }

    #[test]
    fn baked_profile_targets_held_heading() {
        // Trajectory's baked profile holds +Y (π/2) throughout.
        let traj = straight_trajectory_holding(std::f64::consts::PI / 2.0);
        let mut follower = Follower::new(traj, FollowerGains::defaults(), 0.0);

        let pose = Pose2d::new(5.0, 0.0, 0.0); // robot facing +X
        let cmd = follower.tick(pose, 1.0);

        // Robot is facing +X but wants to face +Y, needs CCW rotation.
        // Error = π/2, kp_theta > 0, so omega should be positive.
        assert!(
            cmd.omega_rad_ps > 0.1,
            "expected positive omega to rotate toward +Y, got {}",
            cmd.omega_rad_ps
        );
    }

    #[test]
    fn is_complete_respects_duration() {
        let traj = straight_trajectory();
        let duration = traj.duration_s();
        let follower = Follower::new(traj, FollowerGains::defaults(), 0.0);

        assert!(!follower.is_complete(0.0));
        assert!(!follower.is_complete(duration / 2.0));
        assert!(follower.is_complete(duration));
        assert!(follower.is_complete(duration + 1.0));
    }

    #[test]
    fn set_start_time_rebases_clock_for_all_time_controlled_kinds() {
        // cached followers must start at trajectory time zero when activated.
        let kinds = [FollowerKind::Trajectory, FollowerKind::Differential];

        for kind in kinds {
            let traj = straight_trajectory();
            let duration = traj.duration_s();
            let start_pos = traj.sample(0.0).position;

            // simulate "built ahead of time": constructed with a start_time_s
            // far in the past relative to when it will actually be driven.
            let mut f = make_follower(kind, traj, FollowerGains::defaults(), 100.0);

            let dt = 0.02;
            let mut pose = Pose2d::new(start_pos.x_m, start_pos.y_m, 0.0);
            let mut virtual_t = 0.0_f64;
            let mut now_s = 150.0_f64;
            let steps = (duration / dt).ceil() as usize + 20;
            for _ in 0..steps {
                let _ = f.tick(pose, now_s, None);
                virtual_t = (virtual_t + dt).min(duration);
                let target = f.trajectory().sample(virtual_t);
                pose = Pose2d::new(target.position.x_m, target.position.y_m, pose.theta_rad);
                now_s += dt;
            }

            // rebase to a fresh origin, exactly as replanner.rs::rebase_time
            // does at a segment transition.
            let now_s2 = 500.0;
            f.set_start_time(now_s2);

            assert!(
                !f.is_complete(now_s2),
                "{kind:?}: rebased follower reports complete at the rebase instant \
                 (stale clock: set_start_time did not reset it)"
            );

            {
                let rebased = f.target_state(now_s2);
                assert!(
                    (rebased.position.x_m - start_pos.x_m).abs() < 1e-6
                        && (rebased.position.y_m - start_pos.y_m).abs() < 1e-6,
                    "{kind:?}: rebased target_state ({:.6}, {:.6}) != trajectory start ({:.6}, {:.6})",
                    rebased.position.x_m,
                    rebased.position.y_m,
                    start_pos.x_m,
                    start_pos.y_m
                );
            }
        }
    }

    /// build a degenerate (zero-length) trajectory from two coincident
    /// waypoints.
    ///
    /// `Spline::fit_catmull_rom` rejects only fewer than two waypoints, so two
    /// coincident ones fit: one segment with `p0 == p1` and zero Catmull-Rom
    /// tangents, and Hermite evaluation involves no division, so nothing goes
    /// NaN. `Trajectory::build` stays finite too: zero curvature for a near-zero
    /// tangent, the `v_avg > 1e-9` guard before the time integration, a
    /// `duration_s` of exactly `0.0`, and the zero-duration guard in `sample()`
    /// answering every query with the held start state.
    fn degenerate_trajectory() -> Trajectory {
        let wps = [Point2d::new(1.0, 1.0), Point2d::new(1.0, 1.0)];
        let spline = Spline::fit_catmull_rom(&wps).expect(
            "fit_catmull_rom must accept 2 coincident waypoints; it only rejects fewer than 2",
        );
        let constraints = TrajectoryConstraints {
            max_velocity_mps: 5.0,
            max_acceleration_mps2: 2.0,
            max_centripetal_mps2: 100.0,
            start_velocity_mps: 0.0,
            end_velocity_mps: 0.0,
            max_steer_rate_radps: 0.0,
            mecanum: None,
            drive: None,
        };
        let traj = Trajectory::build(
            &spline,
            constraints,
            50,
            &crate::rotation::HeadingSpec::hold(0.0),
        );
        assert!(
            traj.duration_s() <= 1e-9,
            "degenerate_trajectory() should have ~zero duration, got {}",
            traj.duration_s()
        );
        traj
    }

    // zero-length / degenerate trajectory ticks cleanly across all kinds
    #[test]
    fn zero_length_trajectory_ticks_cleanly_for_all_kinds() {
        let gains = FollowerGains::defaults();
        let pose = Pose2d::new(1.0, 1.0, 0.0);

        let kinds = [FollowerKind::Trajectory, FollowerKind::Differential];

        for kind in kinds {
            // fresh degenerate trajectory per kind, `make_follower` takes it by value.
            let mut f = make_follower(kind, degenerate_trajectory(), gains, 0.0);

            // tick once at the start pose and a few times later.
            for (i, now_s) in [0.0_f64, 0.02, 0.5].into_iter().enumerate() {
                let cmd = f.tick(pose, now_s, None);
                assert!(
                    cmd.vx_mps.is_finite(),
                    "{kind:?} tick {i} (t={now_s}): non-finite vx_mps {} on a degenerate trajectory",
                    cmd.vx_mps
                );
                assert!(
                    cmd.vy_mps.is_finite(),
                    "{kind:?} tick {i} (t={now_s}): non-finite vy_mps {} on a degenerate trajectory",
                    cmd.vy_mps
                );
                assert!(
                    cmd.omega_rad_ps.is_finite(),
                    "{kind:?} tick {i} (t={now_s}): non-finite omega_rad_ps {} on a degenerate trajectory",
                    cmd.omega_rad_ps
                );
                let speed = (cmd.vx_mps * cmd.vx_mps + cmd.vy_mps * cmd.vy_mps).sqrt();
                assert!(
                    speed < 0.5,
                    "{kind:?} tick {i} (t={now_s}): degenerate trajectory commanded {speed:.3} m/s (expected ~0)"
                );
            }
        }
    }

    // start-at-goal (pose == start == end)
    #[test]
    fn start_at_goal_completes_and_commands_zero() {
        // "Start at goal" is a segment whose start pose already equals its goal
        // pose: the zero-length trajectory above, whose `sample()` returns the
        // single start == end state for every query.
        let gains = FollowerGains::defaults();
        let goal = degenerate_trajectory().sample(0.0).position;
        let pose = Pose2d::new(goal.x_m, goal.y_m, 0.0);

        let time_controlled = [FollowerKind::Trajectory, FollowerKind::Differential];
        for kind in time_controlled {
            let mut f = make_follower(kind, degenerate_trajectory(), gains, 0.0);

            let mut cmd = f.tick(pose, 0.0, None);
            let mut last_t = 0.0_f64;
            for i in 1..5 {
                last_t = i as f64 * 0.02;
                cmd = f.tick(pose, last_t, None);
            }
            assert!(
                f.is_complete(last_t),
                "{kind:?}: start-at-goal follower did not report complete \
                 (trajectory start == end, duration == 0)"
            );
            let speed = (cmd.vx_mps * cmd.vx_mps + cmd.vy_mps * cmd.vy_mps).sqrt();
            assert!(
                speed < 0.1,
                "{kind:?}: start-at-goal follower commanded {speed:.3} m/s at the goal (expected ~0)"
            );
        }
    }

    #[test]
    fn tracking_error_zero_when_on_path() {
        let traj = straight_trajectory();
        let duration = traj.duration_s();
        let follower = Follower::new(traj, FollowerGains::defaults(), 0.0);

        let t = duration / 2.0;
        let expected = follower.target_state(t);
        let pose = Pose2d::new(expected.position.x_m, expected.position.y_m, 0.0);

        let err = follower.tracking_error_m(pose, t);
        assert!(
            err < 0.001,
            "tracking error should be near zero, got {}",
            err
        );
    }

    #[test]
    fn tracking_error_is_cross_track_when_off_path() {
        let traj = straight_trajectory();
        let duration = traj.duration_s();
        let follower = Follower::new(traj, FollowerGains::defaults(), 0.0);

        let t = duration / 2.0;
        let expected = follower.target_state(t);
        // offset 0.3 m along the +X path (along-track) and 0.4 m across it (+Y).
        // the replan trigger is the CROSS-track distance, so the along-track 0.3 m
        // is ignored and only the 0.4 m perpendicular offset is reported.
        let pose = Pose2d::new(
            expected.position.x_m + 0.3,
            expected.position.y_m + 0.4,
            0.0,
        );

        let err = follower.tracking_error_m(pose, t);
        assert_relative_eq!(err, 0.4, epsilon = 0.01);
    }

    #[test]
    fn behind_schedule_but_on_path_reports_no_replan_error() {
        // the spatial trigger: a robot dead-on the path but behind the time schedule
        // must not look like a tracking failure. The clock is at t=2.0, but the robot
        // is back at the spot the trajectory expected at t=0.5 (on the line, just
        // slow). Cross-track error is ~0, so the replanner does not re-route; a
        // temporal error measure would report the full along-path gap and trip a
        // needless replan.
        let traj = straight_trajectory();
        let f = Follower::new(traj, FollowerGains::defaults(), 0.0);
        let behind = f.target_state(0.5); // where the robot actually is along the path
        let pose = Pose2d::new(behind.position.x_m, behind.position.y_m, 0.0);

        assert!(
            f.tracking_error_m(pose, 2.0) < 0.05,
            "behind-but-on-path should report ~0 cross-track error, got {}",
            f.tracking_error_m(pose, 2.0)
        );
    }

    #[test]
    fn field_to_robot_frame_rotation_is_correct() {
        // Robot at origin, facing +Y (heading = π/2). Target is +X at
        // 1 m/s in the field frame. In the robot frame, +X field = robot's
        // right = -Y robot. So vx_robot ≈ 0, vy_robot ≈ -1.
        let wps = [Point2d::new(0.0, 0.0), Point2d::new(10.0, 0.0)];
        let spline = Spline::fit_catmull_rom(&wps).unwrap();
        let constraints = TrajectoryConstraints {
            max_velocity_mps: 1.0, // cap at 1 m/s for predictable math
            max_acceleration_mps2: 0.5,
            max_centripetal_mps2: 100.0,
            start_velocity_mps: 1.0, // start at full speed
            end_velocity_mps: 0.0,
            max_steer_rate_radps: 0.0,
            mecanum: None,
            drive: None,
        };
        let traj = Trajectory::build(
            &spline,
            constraints,
            100,
            &crate::rotation::HeadingSpec::hold(std::f64::consts::PI / 2.0),
        );
        let mut follower = Follower::new(
            traj,
            FollowerGains {
                kp_xy: 0.0, // PID off: feedforward only
                ki_xy: 0.0,
                kd_xy: 0.0,
                kp_theta: 0.0,
                ki_theta: 0.0,
                kd_theta: 0.0,
            },
            0.0,
        );

        // sample at t=0, where speed is starting at 1 m/s in +X (field).
        let pose = Pose2d::new(0.0, 0.0, std::f64::consts::PI / 2.0); // robot facing +Y
        let cmd = follower.tick(pose, 0.0);

        // Field velocity (1, 0). Robot heading π/2.
        // Robot-frame vx = cos(π/2) * 1 + sin(π/2) * 0 = 0
        // Robot-frame vy = -sin(π/2) * 1 + cos(π/2) * 0 = -1
        assert_relative_eq!(cmd.vx_mps, 0.0, epsilon = 0.01);
        assert_relative_eq!(cmd.vy_mps, -1.0, epsilon = 0.1);
    }

    #[test]
    fn holding_current_heading_does_not_spin() {
        // when the baked heading profile holds the robot's current heading,
        // the follower commands ~no rotation (no spurious spin).
        let traj = straight_trajectory_holding(1.5);
        let mut follower = Follower::new(traj, FollowerGains::defaults(), 0.0);

        // Robot is at (0, 0) facing 1.5 rad, exactly the held heading.
        let pose = Pose2d::new(0.0, 0.0, 1.5);
        let cmd = follower.tick(pose, 0.0);

        assert!(
            cmd.omega_rad_ps.abs() < 0.5,
            "should not spin when already facing the held heading, got omega={}",
            cmd.omega_rad_ps
        );
    }

    #[test]
    fn stopped_robot_at_end_gets_no_command() {
        // after the trajectory completes, a perfectly-stopped robot at
        // the destination should get ~zero ChassisSpeeds.
        let traj = straight_trajectory();
        let duration = traj.duration_s();
        let mut follower = Follower::new(traj, FollowerGains::defaults(), 0.0);

        // warm up the follower by ticking at t=duration
        let end_state = follower.target_state(duration);
        let pose = Pose2d::new(end_state.position.x_m, end_state.position.y_m, 0.0);
        let cmd = follower.tick(pose, duration);

        // at end: velocity is 0, robot is on target -> command is ~0
        assert!(
            cmd.vx_mps.abs() < 0.1,
            "vx should be near zero at end, got {}",
            cmd.vx_mps
        );
        assert!(
            cmd.vy_mps.abs() < 0.1,
            "vy should be near zero at end, got {}",
            cmd.vy_mps
        );
    }

    #[test]
    fn heading_override_beats_stored_mode() {
        // with the baked profile holding 0, an override should still win.
        let traj = straight_trajectory();
        let mut follower = Follower::new(traj, FollowerGains::defaults(), 0.0);

        // Robot pose heading is 0. Target heading from override is π/2
        // (90°). The follower should command a positive omega (rotate CCW).
        let pose = Pose2d::new(0.5, 5.0, 0.0);
        let override_rad = std::f64::consts::FRAC_PI_2;
        let cmd = follower.tick_with_override(pose, 0.02, Some(override_rad));
        assert!(
            cmd.omega_rad_ps > 0.5,
            "expected strong CCW rotation toward π/2, got omega={}",
            cmd.omega_rad_ps
        );
    }

    #[test]
    fn heading_override_none_falls_back_to_stored_mode() {
        // when no override is provided (None), the baked heading profile
        // should take effect, proving the "no override" path is distinct
        // from the override path.
        let traj = straight_trajectory_holding(std::f64::consts::FRAC_PI_2);
        let mut follower = Follower::new(traj, FollowerGains::defaults(), 0.0);

        // Robot heading is 0. Stored mode wants π/2 -> expect CCW rotation.
        let pose = Pose2d::new(0.5, 5.0, 0.0);
        let cmd = follower.tick_with_override(pose, 0.02, None);
        assert!(
            cmd.omega_rad_ps > 0.5,
            "expected CCW rotation toward stored π/2, got omega={}",
            cmd.omega_rad_ps
        );
    }

    #[test]
    fn tick_and_tick_with_override_none_produce_same_result() {
        // the two should be interchangeable when no override is given.
        let traj = straight_trajectory();
        let gains = FollowerGains::defaults();
        let mut f1 = Follower::new(traj.clone(), gains, 0.0);
        let mut f2 = Follower::new(traj, gains, 0.0);

        let pose = Pose2d::new(0.5, 5.0, 0.0);
        let r1 = f1.tick(pose, 0.05);
        let r2 = f2.tick_with_override(pose, 0.05, None);

        assert!((r1.vx_mps - r2.vx_mps).abs() < 1e-9);
        assert!((r1.vy_mps - r2.vy_mps).abs() < 1e-9);
        assert!((r1.omega_rad_ps - r2.omega_rad_ps).abs() < 1e-9);
    }

    #[test]
    fn make_follower_picks_the_right_impl() {
        let t = || straight_trajectory();
        let traj_f = make_follower(
            FollowerKind::Trajectory,
            t(),
            FollowerGains::defaults(),
            0.0,
        );
        // time-controlled: completes on the clock.
        assert!(traj_f.is_complete(t().duration_s() + 1.0));
    }

    // DifferentialFollower (RAMSETE)

    #[test]
    fn make_follower_builds_differential_and_is_time_controlled() {
        let traj = straight_trajectory();
        let duration = traj.duration_s();
        let f = make_follower(
            FollowerKind::Differential,
            traj,
            FollowerGains::defaults(),
            0.0,
        );
        assert!(!f.is_complete(0.0));
        assert!(f.is_complete(duration + 1.0)); // time-controlled (clock)
    }

    fn tank_gains(kp_xy: f64, kp_theta: f64) -> FollowerGains {
        FollowerGains {
            kp_xy,
            kp_theta,
            ..FollowerGains::defaults()
        }
    }

    /// a pose behind, beside and turned off the straight path's reference at `t`.
    fn tank_off_path(f: &DifferentialFollower, t: f64) -> Pose2d {
        let r = f.target_state(t);
        Pose2d::new(r.position.x_m - 0.04, r.position.y_m + 0.03, 0.02)
    }

    #[test]
    fn differential_default_gains_keep_the_wpilib_ramsete_response() {
        let t = 1.5;
        let mut plain = DifferentialFollower::new(straight_trajectory(), 0.0);
        let mut gained =
            DifferentialFollower::with_gains(straight_trajectory(), FollowerGains::defaults(), 0.0);
        let pose = tank_off_path(&plain, t);
        let a = plain.tick(pose, t, None);
        let b = gained.tick(pose, t, None);
        assert_eq!(a.vx_mps.to_bits(), b.vx_mps.to_bits());
        assert_eq!(a.omega_rad_ps.to_bits(), b.omega_rad_ps.to_bits());
    }

    #[test]
    fn differential_gains_scale_the_ramsete_feedback() {
        let t = 1.5;
        let feedforward = |gains| {
            let mut f = DifferentialFollower::with_gains(straight_trajectory(), gains, 0.0);
            let pose = tank_off_path(&f, t);
            f.tick(pose, t, None)
        };
        let none = feedforward(tank_gains(0.0, 0.0));
        let base = feedforward(FollowerGains::defaults());
        let doubled = feedforward(tank_gains(16.0, 12.0));
        // translation scales the along-track correction in v.
        assert_relative_eq!(
            doubled.vx_mps - none.vx_mps,
            2.0 * (base.vx_mps - none.vx_mps),
            epsilon = 1e-9
        );
        assert!((base.vx_mps - none.vx_mps).abs() > 1e-3);
        // both axes feed omega; doubling both doubles its correction.
        assert_relative_eq!(
            doubled.omega_rad_ps - none.omega_rad_ps,
            2.0 * (base.omega_rad_ps - none.omega_rad_ps),
            epsilon = 1e-9
        );
        assert!((base.omega_rad_ps - none.omega_rad_ps).abs() > 1e-3);
    }

    #[test]
    fn differential_set_gains_retunes_a_running_leg() {
        let mut live = DifferentialFollower::new(straight_trajectory(), 0.0);
        let mut retuned_from_start =
            DifferentialFollower::with_gains(straight_trajectory(), tank_gains(3.0, 2.0), 0.0);
        for i in 0..50 {
            let t = i as f64 * 0.02;
            let pose = tank_off_path(&live, t);
            live.tick(pose, t, None);
            retuned_from_start.tick(pose, t, None);
        }
        live.set_gains(tank_gains(3.0, 2.0));
        let t = 1.0;
        let pose = tank_off_path(&live, t);
        let a = live.tick(pose, t, None);
        let b = retuned_from_start.tick(pose, t, None);
        assert_relative_eq!(a.vx_mps, b.vx_mps, epsilon = 1e-12);
        assert_relative_eq!(a.omega_rad_ps, b.omega_rad_ps, epsilon = 1e-12);
    }

    #[test]
    fn differential_set_gains_ignores_a_non_finite_or_negative_gain() {
        let t = 1.5;
        let mut f = DifferentialFollower::new(straight_trajectory(), 0.0);
        let mut reference = DifferentialFollower::new(straight_trajectory(), 0.0);
        f.set_gains(tank_gains(f64::NAN, -1.0));
        let pose = tank_off_path(&f, t);
        let a = f.tick(pose, t, None);
        let b = reference.tick(pose, t, None);
        assert_eq!(a.vx_mps.to_bits(), b.vx_mps.to_bits());
        assert_eq!(a.omega_rad_ps.to_bits(), b.omega_rad_ps.to_bits());
    }

    #[test]
    fn differential_perfect_tracking_is_feedforward_only() {
        // Robot exactly on the timed reference -> RAMSETE feedback is ~0, so it
        // commands the reference forward speed, no turn, never strafes.
        let mut f = DifferentialFollower::new(straight_trajectory(), 0.0);
        let t = 2.0;
        let r = f.target_state(t);
        let v_ref = r.velocity.magnitude();
        let pose = Pose2d::new(r.position.x_m, r.position.y_m, 0.0); // +X path -> heading 0
        let cmd = f.tick(pose, t, None);
        assert_relative_eq!(cmd.vx_mps, v_ref, epsilon = 1e-6);
        assert_eq!(cmd.vy_mps, 0.0, "tank never strafes");
        assert!(
            cmd.omega_rad_ps.abs() < 1e-6,
            "no turn when on the reference"
        );
    }

    #[test]
    fn differential_follows_a_plan_driven_backward_with_a_negative_speed() {
        // a -X path whose headings face +X: the robot backs along it. On the
        // reference the command is the reference speed, negated, with no
        // turn; the first tick from rest reads the reference heading as the
        // robot's own; and a robot left of the path (facing +X, backing
        // toward -X) turns clockwise so its back swings toward the path.
        let mut backward = straight_differential_trajectory_heading_minus_x();
        backward.turn_headings_around();
        let mut f = DifferentialFollower::new(backward.clone(), 0.0);
        let first = f.tick(Pose2d::new(10.0, 0.0, 0.0), 0.0, None);
        assert!(first.omega_rad_ps.abs() < 1e-9, "{first:?}");
        assert!(first.vx_mps <= 1e-9, "{first:?}");
        let t = 2.0;
        let r = f.target_state(t);
        let cmd = f.tick(Pose2d::new(r.position.x_m, r.position.y_m, 0.0), t, None);
        assert_relative_eq!(cmd.vx_mps, -r.velocity.magnitude(), epsilon = 1e-6);
        assert_eq!(cmd.vy_mps, 0.0);
        assert!(cmd.omega_rad_ps.abs() < 1e-6, "{cmd:?}");
        let mut off = DifferentialFollower::new(backward, 0.0);
        off.tick(Pose2d::new(10.0, 0.0, 0.0), 0.0, None);
        let cmd = off.tick(
            Pose2d::new(r.position.x_m, r.position.y_m + 0.2, 0.0),
            t,
            None,
        );
        assert!(cmd.vx_mps < 0.0 && cmd.omega_rad_ps > 0.0, "{cmd:?}");
    }

    #[test]
    fn differential_corrects_lateral_error_without_strafing() {
        // Robot offset +Y from the reference on a +X path: RAMSETE should turn
        // toward the path (negative omega = clockwise/right) and keep vy == 0.
        let mut f = DifferentialFollower::new(straight_trajectory(), 0.0);
        let t = 2.0;
        let r = f.target_state(t);
        let pose = Pose2d::new(r.position.x_m, r.position.y_m + 0.3, 0.0);
        let cmd = f.tick(pose, t, None);
        assert_eq!(cmd.vy_mps, 0.0, "tank never strafes");
        assert!(
            cmd.omega_rad_ps < -0.05,
            "should steer back toward the path, got {}",
            cmd.omega_rad_ps
        );
    }

    /// a tank-feasible +X straight trajectory built via `build_differential`,
    /// so the reference `DifferentialFollower` tracks is itself tank-executable.
    fn straight_differential_trajectory() -> Trajectory {
        let wps = [Point2d::new(0.0, 0.0), Point2d::new(10.0, 0.0)];
        let spline = Spline::fit_catmull_rom(&wps).unwrap();
        let constraints = TrajectoryConstraints {
            max_velocity_mps: 5.0,
            max_acceleration_mps2: 2.0,
            max_centripetal_mps2: 100.0,
            start_velocity_mps: 0.0,
            end_velocity_mps: 0.0,
            max_steer_rate_radps: 0.0,
            mecanum: None,
            drive: None,
        };
        Trajectory::build_differential(
            &spline,
            constraints,
            50,
            &[],
            0.6,
            &crate::rotation::HeadingSpec::face_travel(0.0),
        )
    }

    // DifferentialFollower speed clamp under shove
    #[test]
    fn differential_follower_output_bounded_under_shove() {
        // DifferentialFollower's RAMSETE law (v = v_ref*cos(e_theta) + k*e_x)
        // drives off e_x, the raw along-track position error, which a shove makes
        // large. Drive a bare DifferentialFollower (no Replanner) through a large
        // mid-path shove (the SHOVE_AT_S/SHOVE_DX shape of
        // tests/replanner_shove.rs, stripped to the plant loop) and measure the
        // post-shove max commanded speed against the tank trajectory's own
        // drivetrain ceiling (`max_velocity_mps`).
        let traj = straight_differential_trajectory();
        let duration = traj.duration_s();
        let cap = traj.max_velocity_mps();

        let mut f = make_follower(
            FollowerKind::Differential,
            traj,
            FollowerGains::defaults(),
            0.0,
        );

        const TICK_S: f64 = 0.02;
        const SHOVE_AT_S: f64 = 1.0;
        const SHOVE_DX: f64 = 0.0;
        const SHOVE_DY: f64 = 3.0; // large lateral shove -> large e_x/e_y in the RAMSETE law

        let mut pose = Pose2d::new(0.0, 0.0, 0.0);
        let mut t = 0.0;
        let mut shoved = false;
        let mut max_speed_after_shove = 0.0_f64;

        while t <= duration + 2.0 {
            let cmd = f.tick(pose, t, None);
            let speed = (cmd.vx_mps * cmd.vx_mps + cmd.vy_mps * cmd.vy_mps).sqrt();
            if shoved {
                max_speed_after_shove = max_speed_after_shove.max(speed);
            }

            // integrate the robot-frame command into the field frame (tank
            // heading rotates, unlike the heading-held-0 holonomic plant loops
            // elsewhere in this file, so the rotation uses the current theta).
            let cos_h = pose.theta_rad.cos();
            let sin_h = pose.theta_rad.sin();
            let field_vx = cmd.vx_mps * cos_h - cmd.vy_mps * sin_h;
            let field_vy = cmd.vx_mps * sin_h + cmd.vy_mps * cos_h;
            let mut nx = pose.x_m + field_vx * TICK_S;
            let mut ny = pose.y_m + field_vy * TICK_S;
            let nh = pose.theta_rad + cmd.omega_rad_ps * TICK_S;

            if !shoved && t >= SHOVE_AT_S {
                nx += SHOVE_DX;
                ny += SHOVE_DY;
                shoved = true;
            }
            pose = Pose2d::new(nx, ny, nh);
            t += TICK_S;
        }

        // Unclamped, the RAMSETE output reaches ~9.7 m/s against a 5.0 m/s
        // drivetrain ceiling for this shove. `DifferentialFollower::tick` clamps
        // the linear speed to `trajectory.max_velocity_mps()`, mirroring
        // TrajectoryFollower's clamp, and this assertion pins that bound.
        assert!(
            max_speed_after_shove <= cap + 1e-6,
            "DifferentialFollower commanded {max_speed_after_shove:.3} m/s after a \
             shove, exceeding the drivetrain max {cap:.3} m/s (unclamped RAMSETE output)"
        );
    }

    // mid-path disturbance recovery at the follower level
    #[test]
    fn mid_path_shove_recovers_at_follower_level() {
        // disturbance recovery one layer below the Replanner.
        // tests/replanner_shove.rs::shove_recovery_recovers_and_completes covers
        // the full replan stack; this isolates whether the bare Follower::tick()
        // control law, with no replan, steers back toward the original path.
        // For a holonomic kind (Trajectory) and a tank kind (Differential):
        // (a) the commanded speed never exceeds the trajectory's drivetrain
        // ceiling, and (b) cross-track error (`tracking_error_m`, the closest_arc
        // measure the Replanner watches) decreases between shortly after the
        // shove and the end of the run, so the follower re-converges rather
        // than merely not panicking.
        const TICK_S: f64 = 0.02;
        const SHOVE_AT_S: f64 = 1.0;
        const SHOVE_DY: f64 = 1.5;

        // drives `kind` through a bare-Follower plant loop with a one-time
        // lateral shove (mirrors replanner_shove.rs's SHOVE_AT_S/SHOVE_DY shape,
        // stripped of the Replanner). `rotates` selects whether the follower's
        // heading actually turns (Differential) or is held at 0 (Trajectory here,
        // so field frame == robot frame). Returns (max commanded speed after the
        // shove, drivetrain cap, tracking error shortly after the shove settles,
        // tracking error near the end of the run).
        fn run_shove_and_measure(
            kind: FollowerKind,
            traj: Trajectory,
            rotates: bool,
        ) -> (f64, f64, f64, f64) {
            let duration = traj.duration_s();
            let cap = traj.max_velocity_mps();
            let mut f = make_follower(kind, traj, FollowerGains::defaults(), 0.0);

            let mut pose = Pose2d::new(0.0, 0.0, 0.0);
            let mut t = 0.0;
            let mut shoved = false;
            let mut max_speed_after_shove = 0.0_f64;
            let mut err_after_settle: Option<f64> = None;
            let mut err_near_end = 0.0_f64;

            while t <= duration {
                let cmd = f.tick(pose, t, None);
                let err = f.tracking_error_m(pose, t);
                if shoved {
                    let speed = (cmd.vx_mps * cmd.vx_mps + cmd.vy_mps * cmd.vy_mps).sqrt();
                    max_speed_after_shove = max_speed_after_shove.max(speed);
                    // "Settled" mark: shortly after the shove, once the follower
                    // has started reacting; this is the "before recovery" error.
                    if err_after_settle.is_none() && t >= SHOVE_AT_S + 0.3 {
                        err_after_settle = Some(err);
                    }
                    err_near_end = err;
                }

                let (cos_h, sin_h) = if rotates {
                    (pose.theta_rad.cos(), pose.theta_rad.sin())
                } else {
                    (1.0, 0.0) // heading held 0: field frame == robot frame
                };
                let field_vx = cmd.vx_mps * cos_h - cmd.vy_mps * sin_h;
                let field_vy = cmd.vx_mps * sin_h + cmd.vy_mps * cos_h;
                let nx = pose.x_m + field_vx * TICK_S;
                let mut ny = pose.y_m + field_vy * TICK_S;
                let nh = pose.theta_rad + cmd.omega_rad_ps * TICK_S;

                if !shoved && t >= SHOVE_AT_S {
                    ny += SHOVE_DY;
                    shoved = true;
                }
                pose = Pose2d::new(nx, ny, nh);
                t += TICK_S;
            }

            (
                max_speed_after_shove,
                cap,
                err_after_settle.unwrap_or(0.0),
                err_near_end,
            )
        }

        // Holonomic: TrajectoryFollower.
        let (max_speed, cap, err_settle, err_end) =
            run_shove_and_measure(FollowerKind::Trajectory, straight_trajectory(), false);
        assert!(
            max_speed <= cap + 1e-6,
            "Trajectory follower commanded {max_speed:.2} m/s after a shove, exceeding cap {cap:.2} m/s"
        );
        assert!(
            err_end < err_settle,
            "Trajectory follower did not re-converge after the shove: error shortly \
             after shove {err_settle:.3} m, error near end of run {err_end:.3} m"
        );

        // Tank: DifferentialFollower.
        let (max_speed, cap, err_settle, err_end) = run_shove_and_measure(
            FollowerKind::Differential,
            straight_differential_trajectory(),
            true,
        );
        assert!(
            max_speed <= cap + 1e-6,
            "Differential follower commanded {max_speed:.2} m/s after a shove, exceeding cap {cap:.2} m/s"
        );
        assert!(
            err_end < err_settle,
            "Differential follower did not re-converge after the shove: error shortly \
             after shove {err_settle:.3} m, error near end of run {err_end:.3} m"
        );
    }

    #[test]
    fn trajectory_follower_tracks_to_sub_centimeter_on_an_ideal_drivetrain() {
        // the follower's own algorithm, fed back through a perfect drivetrain (the
        // command is achieved instantly), must track a curvy, accel-heavy path to
        // well under a centimetre. This is the midpoint/acceleration-feedforward
        // guarantee: a velocity-only FF sampled at `t` (no midpoint) lags by ~v·dt/2
        // through every accel and curve (cm-scale at 4-5 m/s). Any real-robot tracking
        // error beyond this floor is the drivetrain (its velocity/steer dynamics) or
        // an infeasible trajectory (constraints above what the chassis can do), not
        // the follower.
        let wps = [
            Point2d::new(0.0, 0.0),
            Point2d::new(3.0, 0.0),
            Point2d::new(5.0, 2.0),
            Point2d::new(5.0, 5.0),
            Point2d::new(2.0, 6.0),
            Point2d::new(0.0, 4.0),
        ];
        let spline = Spline::fit_catmull_rom(&wps).unwrap();
        let constraints = TrajectoryConstraints {
            max_velocity_mps: 4.5,
            max_acceleration_mps2: 4.0,
            max_centripetal_mps2: 8.0,
            start_velocity_mps: 0.0,
            end_velocity_mps: 0.0,
            max_steer_rate_radps: 0.0,
            mecanum: None,
            drive: None,
        };
        let traj = Trajectory::build(
            &spline,
            constraints,
            60,
            &crate::rotation::HeadingSpec::hold(0.0),
        );
        let mut f = TrajectoryFollower::new(traj.clone(), FollowerGains::defaults(), 0.0);

        let dt = 0.02;
        let mut pose = Pose2d::new(0.0, 0.0, 0.0);
        let mut sum_err = 0.0;
        let mut max_err = 0.0_f64;
        let mut n = 0usize;
        let steps = (traj.duration_s() / dt) as usize;
        for i in 0..steps {
            let t = i as f64 * dt;
            // Error at the start of the tick: target(t) vs pose(t).
            let tgt = traj.sample(t).position;
            let e = ((tgt.x_m - pose.x_m).powi(2) + (tgt.y_m - pose.y_m).powi(2)).sqrt();
            sum_err += e;
            max_err = max_err.max(e);
            n += 1;
            // perfect drivetrain: achieve the commanded chassis velocity instantly.
            let cmd = f.tick(pose, t);
            let (c, s) = (pose.theta_rad.cos(), pose.theta_rad.sin());
            let fvx = cmd.vx_mps * c - cmd.vy_mps * s;
            let fvy = cmd.vx_mps * s + cmd.vy_mps * c;
            pose = Pose2d::new(
                pose.x_m + fvx * dt,
                pose.y_m + fvy * dt,
                pose.theta_rad + cmd.omega_rad_ps * dt,
            );
        }
        let mean = sum_err / n as f64;
        assert!(
            mean < 0.005 && max_err < 0.02,
            "follower tracking floor regressed: mean={mean:.4} m max={max_err:.4} m \
             (expected mean<0.005, max<0.02)"
        );
    }

    /// a plan 4 m along a straight, round a sharp corner and 3 m on, and its
    /// follower with a bounded output
    fn round_a_corner() -> (Trajectory, TrajectoryFollower) {
        let points = [(0.0, 0.0), (4.0, 0.0), (4.4, 0.4), (4.4, 3.4)];
        let spline = Spline::fit_catmull_rom(&points.map(|(x, y)| Point2d::new(x, y))).unwrap();
        let constraints = TrajectoryConstraints {
            max_velocity_mps: 4.5,
            max_acceleration_mps2: 6.0,
            max_centripetal_mps2: 6.0,
            start_velocity_mps: 0.0,
            end_velocity_mps: 0.0,
            max_steer_rate_radps: 0.0,
            mecanum: None,
            drive: None,
        };
        let hold = crate::rotation::HeadingSpec::hold(0.0);
        let plan = Trajectory::build(&spline, constraints, 80, &hold);
        let mut follower = TrajectoryFollower::new(plan.clone(), FollowerGains::defaults(), 0.0);
        follower.bound_output();
        (plan, follower)
    }

    /// A robot held back on the straight takes the corner after it at the
    /// plan's speed. It does not sprint to close the gap and run past the
    /// corner: it stays on its path, the clock waits a little for it without
    /// ever running back, and it reaches the end.
    #[test]
    fn a_robot_held_back_takes_the_next_corner_on_its_path() {
        let (plan, mut follower) = round_a_corner();
        let off_path = |at: Point2d| {
            (0..=2000)
                .map(|i| {
                    plan.sample(plan.duration_s() * f64::from(i) / 2000.0)
                        .position
                })
                .map(|on| crate::geometry::distance(on, at))
                .fold(f64::INFINITY, f64::min)
        };
        let (mut at, mut v) = (Point2d::new(0.0, 0.0), (0.0, 0.0));
        let (mut worst, mut reference, mut waited) = (0.0_f64, 0.0_f64, 0);
        for i in 0..250 {
            let t = 0.02 * f64::from(i);
            let command = follower.tick(Pose2d::new(at.x_m, at.y_m, 0.0), t);
            // the wheels change speed by 6 m/s^2 at most, and something
            // shoves the robot 0.3 m back on the straight
            let (dx, dy) = (command.vx_mps - v.0, command.vy_mps - v.1);
            let share = (0.12 / dx.hypot_p(dy).max(1e-9)).min(1.0);
            v = (v.0 + dx * share, v.1 + dy * share);
            if (35..40).contains(&i) {
                at.x_m -= 0.06;
            }
            at = Point2d::new(at.x_m + 0.02 * v.0, at.y_m + 0.02 * v.1);
            worst = worst.max(off_path(at));
            let now = TrajectoryFollower::target_state(&follower, t).arc_length_m;
            assert!(now >= reference - 1e-9, "the reference ran back at {t} s");
            waited += u32::from(now - reference < 1e-9 && i > 0 && now < plan.arc_length_m());
            reference = now;
        }
        assert!(waited > 0, "the clock waited");
        assert!(worst < 0.05, "{worst} m off its path");
        let left = crate::geometry::distance(at, Point2d::new(4.4, 3.4));
        assert!(left < 0.01, "{left} m short of the end");
    }

    /// A robot at its reference or ahead of it is sent what an unbounded
    /// follower sends, and its clock keeps the plan's time.
    #[test]
    fn a_robot_on_its_reference_is_not_held_back() {
        let (plan, mut bounded) = round_a_corner();
        let mut free = TrajectoryFollower::new(plan.clone(), FollowerGains::defaults(), 0.0);
        let mut t = 0.0;
        while t < plan.duration_s() - 0.3 {
            let on = plan.sample(t);
            let pose = Pose2d::new(on.position.x_m, on.position.y_m, 0.0);
            let (sent, asked) = (bounded.tick(pose, t), free.tick(pose, t));
            assert_eq!(sent.vx_mps.to_bits(), asked.vx_mps.to_bits(), "at {t} s");
            assert_eq!(sent.vy_mps.to_bits(), asked.vy_mps.to_bits(), "at {t} s");
            t += 0.02;
        }
        let clock = TrajectoryFollower::target_state(&bounded, t).arc_length_m;
        assert_eq!(clock.to_bits(), plan.sample(t).arc_length_m.to_bits());
    }

    /// A plan from rest waits the latency it started under before its clock
    /// runs. The first longer lead found on the way sets that clock back by
    /// the difference, once: the robot left that much later than the plan
    /// allowed for, and a plan at its limits has no way to make it up. Every
    /// later change of the lead leaves the clock and moves the feedforward.
    #[test]
    fn a_lead_found_on_the_way_sets_a_plan_from_rest_back_once() {
        let spline =
            Spline::fit_catmull_rom(&[Point2d::new(0.0, 0.0), Point2d::new(6.0, 0.0)]).unwrap();
        let constraints = |start_velocity_mps: f64| TrajectoryConstraints {
            max_velocity_mps: 4.0,
            max_acceleration_mps2: 4.0,
            max_centripetal_mps2: 8.0,
            start_velocity_mps,
            end_velocity_mps: 0.0,
            max_steer_rate_radps: 0.0,
            mecanum: None,
            drive: None,
        };
        let hold = crate::rotation::HeadingSpec::hold(0.0);
        let from_rest = Trajectory::build(&spline, constraints(0.0), 60, &hold);
        let moving = Trajectory::build(&spline, constraints(1.0), 60, &hold);
        // the reference at 0.5 s and the command of the last loop, 0.52 s
        // in, after `leads` given as (loop, latency)
        let driven = |plan: &Trajectory, leads: &[(usize, f64)]| {
            let mut follower =
                TrajectoryFollower::new(plan.clone(), FollowerGains::defaults(), 0.0);
            follower.set_latency(0.02);
            follower.bound_output();
            let mut command = ChassisSpeeds::ZERO;
            for i in 0..=26 {
                let t = 0.02 * i as f64;
                for (_, lead) in leads.iter().filter(|(at, _)| *at == i) {
                    follower.lead_by(*lead);
                }
                let on_plan = TrajectoryFollower::target_state(&follower, t).position;
                command = follower.tick(Pose2d::new(on_plan.x_m, 0.0, 0.0), t);
            }
            (
                TrajectoryFollower::target_state(&follower, 0.5)
                    .position
                    .x_m,
                command.vx_mps,
            )
        };
        let x_at = |plan: &Trajectory, t: f64| plan.sample(t).position.x_m;
        // under its 20 ms the clock reads 0.48 s at 0.5 s, and set back to
        // 60 ms it reads 0.44 s
        let (kept, _) = driven(&from_rest, &[]);
        assert!((kept - x_at(&from_rest, 0.48)).abs() < 1e-12);
        let (set_back, _) = driven(&from_rest, &[(10, 0.06)]);
        assert!(
            (set_back - x_at(&from_rest, 0.44)).abs() < 1e-12,
            "{set_back}"
        );
        // a plan that set off under no latency at all waited nothing, and
        // is set back by the whole of the first lead: 0.44 s at 0.5 s
        let unled = |leads: &[(usize, f64)]| {
            let mut follower =
                TrajectoryFollower::new(from_rest.clone(), FollowerGains::defaults(), 0.0);
            follower.set_latency(0.0);
            follower.bound_output();
            for i in 0..=26 {
                let t = 0.02 * i as f64;
                for (_, lead) in leads.iter().filter(|(at, _)| *at == i) {
                    follower.lead_by(*lead);
                }
                let on_plan = TrajectoryFollower::target_state(&follower, t).position;
                follower.tick(Pose2d::new(on_plan.x_m, 0.0, 0.0), t);
            }
            TrajectoryFollower::target_state(&follower, 0.5)
                .position
                .x_m
        };
        assert!((unled(&[]) - x_at(&from_rest, 0.5)).abs() < 1e-12);
        let from_none = unled(&[(10, 0.06)]);
        assert!(
            (from_none - x_at(&from_rest, 0.44)).abs() < 1e-12,
            "{from_none}"
        );
        let once = unled(&[(10, 0.06), (20, 0.08)]);
        assert_eq!(once.to_bits(), from_none.to_bits());
        // a second, different lead leaves the clock and moves the
        // feedforward: 10 ms less lead on a 4 m/s^2 ramp is 0.04 m/s
        let (still, slower) = driven(&from_rest, &[(10, 0.06), (20, 0.05)]);
        let (_, at_60) = driven(&from_rest, &[(10, 0.06)]);
        assert_eq!(still.to_bits(), set_back.to_bits());
        assert!((at_60 - slower - 0.04).abs() < 0.01, "{at_60}, {slower}");
        // and so does a lead taken back to the latency it started under
        let (back, _) = driven(&from_rest, &[(10, 0.06), (20, 0.02)]);
        assert_eq!(back.to_bits(), set_back.to_bits());
        // a plan that starts moving has no wait to set back: its clock
        // stays, and the lead moves its feedforward 40 ms on
        let (flowing, _) = driven(&moving, &[]);
        let (led, _) = driven(&moving, &[(10, 0.06)]);
        assert_eq!(led.to_bits(), flowing.to_bits());
        // a follower that has not started takes the lead as the latency it
        // starts under
        let mut fresh = TrajectoryFollower::new(from_rest.clone(), FollowerGains::defaults(), 0.0);
        fresh.set_latency(0.02);
        fresh.bound_output();
        fresh.lead_by(0.06);
        let waited = TrajectoryFollower::target_state(&fresh, 0.5).position.x_m;
        assert!((waited - x_at(&from_rest, 0.44)).abs() < 1e-12, "{waited}");
    }

    #[test]
    fn latency_lead_feedforward_cancels_transport_delay() {
        // a real robot's commands land a transport delay later (stale pose + actuation
        // lag): the velocity applied over [t, t+dt) is whatever was commanded `delay`
        // seconds ago. Leading the feedforward by that delay (`set_latency(delay)`) is the
        // delay's exact inverse, the command computed now describes where the robot should
        // be when it actually lands. This guards that the latency lead is wired and that
        // matching it to the delay tracks markedly tighter than no lead (latency 0).
        let wps = [
            Point2d::new(0.0, 0.0),
            Point2d::new(3.0, 0.0),
            Point2d::new(5.0, 2.0),
            Point2d::new(5.0, 5.0),
            Point2d::new(2.0, 6.0),
            Point2d::new(0.0, 4.0),
        ];
        let spline = Spline::fit_catmull_rom(&wps).unwrap();
        // high max_velocity so the follower's speed clamp never clips the FF at corners;
        // this isolates the lead's effect on tracking.
        let constraints = TrajectoryConstraints {
            max_velocity_mps: 10.0,
            max_acceleration_mps2: 4.0,
            max_centripetal_mps2: 8.0,
            start_velocity_mps: 0.0,
            end_velocity_mps: 0.0,
            max_steer_rate_radps: 0.0,
            mecanum: None,
            drive: None,
        };
        let traj = Trajectory::build(
            &spline,
            constraints,
            60,
            &crate::rotation::HeadingSpec::hold(0.0),
        );
        let dt = 0.02;
        let delay_ticks = 3usize; // 60 ms transport delay
        let delay_s = delay_ticks as f64 * dt;

        // Realistic translation gain (the field lap uses 5.0); weak feedback would mask
        // the feedforward's contribution.
        let gains = FollowerGains {
            kp_xy: 5.0,
            ..FollowerGains::defaults()
        };
        // Follow `traj` through a pure transport-delay drivetrain; return mean position error.
        let mean_err = |latency: f64| -> f64 {
            let mut f = TrajectoryFollower::new(traj.clone(), gains, 0.0);
            f.set_latency(latency);
            let mut pose = Pose2d::new(0.0, 0.0, 0.0);
            let mut pipeline = vec![(0.0_f64, 0.0_f64); delay_ticks]; // delayed field velocities
            let (mut sum, mut n) = (0.0, 0usize);
            let steps = (traj.duration_s() / dt) as usize;
            for i in 0..steps {
                let t = i as f64 * dt;
                let tgt = traj.sample(t).position;
                sum += ((tgt.x_m - pose.x_m).powi(2) + (tgt.y_m - pose.y_m).powi(2)).sqrt();
                n += 1;
                let cmd = f.tick(pose, t);
                let (c, s) = (pose.theta_rad.cos(), pose.theta_rad.sin());
                let cvx = cmd.vx_mps * c - cmd.vy_mps * s;
                let cvy = cmd.vx_mps * s + cmd.vy_mps * c;
                let (avx, avy) = pipeline.remove(0); // velocity commanded `delay` ago
                pipeline.push((cvx, cvy));
                pose = Pose2d::new(pose.x_m + avx * dt, pose.y_m + avy * dt, pose.theta_rad);
            }
            sum / n as f64
        };

        let no_lead = mean_err(0.0);
        let matched_lead = mean_err(delay_s);
        assert!(
            matched_lead < no_lead * 0.7,
            "latency lead matched to the transport delay should clearly beat no lead: \
             no_lead={no_lead:.4} matched_lead={matched_lead:.4}"
        );
    }

    // tight-reversal profiler guarantee

    /// a tight U-turn/backtrack trajectory: waypoints fold back on themselves
    /// ([(0,0),(2,0),(1,0)]), built with the given `max_steer_rate_radps`
    /// ([`TrajectoryConstraints::max_steer_rate_radps`] treats 0.0 as
    /// disabled). The heading spec does not affect velocity, since the baked
    /// heading profile is written after the velocity profile is finalized, so
    /// this holds at 0.0.
    fn tight_uturn_trajectory(max_steer_rate_radps: f64) -> Trajectory {
        let wps = [
            Point2d::new(0.0, 0.0),
            Point2d::new(2.0, 0.0),
            Point2d::new(1.0, 0.0),
        ];
        let spline = Spline::fit_catmull_rom(&wps).unwrap();
        let constraints = TrajectoryConstraints {
            max_velocity_mps: 5.0,
            max_acceleration_mps2: 2.0,
            max_centripetal_mps2: 100.0,
            start_velocity_mps: 0.0,
            end_velocity_mps: 0.0,
            max_steer_rate_radps,
            mecanum: None,
            drive: None,
        };
        Trajectory::build(
            &spline,
            constraints,
            200,
            &crate::rotation::HeadingSpec::hold(0.0),
        )
    }

    /// Walks `traj` in fine time steps and returns the largest adjacent-sample
    /// travel-direction (velocity-heading) delta, `wrap_pi(atan2(v[i+1]) -
    /// atan2(v[i])).abs()`, the per-tick step a tank follower's fresh-from-
    /// velocity `ref_heading` would see (the `ref_heading` derivation in
    /// `DifferentialFollower::tick`).
    /// Near-zero-velocity samples have no reliable travel direction and are
    /// skipped, matching the MIN_TRAVEL_SPEED_MPS-style guard used for
    /// travel_dirs in trajectory.rs.
    fn max_adjacent_travel_heading_delta(traj: &Trajectory) -> f64 {
        const DT: f64 = 0.005; // finer than a 50 Hz (0.02s) control tick
        let duration = traj.duration_s();
        let mut t = 0.0_f64;
        let mut prev_heading: Option<f64> = None;
        let mut max_delta = 0.0_f64;
        while t <= duration {
            let st = traj.sample(t);
            if st.velocity.magnitude() > 1e-6 {
                let h = st.velocity.dy_m.atan2(st.velocity.dx_m);
                if let Some(p) = prev_heading {
                    max_delta = max_delta.max(wrap_pi(h - p).abs());
                }
                prev_heading = Some(h);
            }
            t += DT;
        }
        max_delta
    }

    #[test]
    fn the_steer_rate_cap_does_not_bound_a_cusp_reversal() {
        // max_steer_rate_radps limits speed against curvature
        // (`cap = cap.min(max_steer_rate_radps / curvature.abs())`), so it
        // binds on sustained high-curvature travel. A fold-back cusp reverses
        // the travel direction at near-zero speed, which satisfies any finite
        // steer-rate cap, and the followers bound that reversal themselves.
        // Build the same waypoints with the cap disabled and at 2.0 rad/s and
        // compare the largest adjacent-sample travel-direction delta.
        let uncapped = tight_uturn_trajectory(0.0);
        let capped = tight_uturn_trajectory(2.0);

        let max_delta_uncapped = max_adjacent_travel_heading_delta(&uncapped);
        let max_delta_capped = max_adjacent_travel_heading_delta(&capped);

        // half a radian separates a bound reversal from an unbound one. Both
        // builds measure ~pi at the cusp: the cap makes no difference there.
        const PLAUSIBLE_BOUND_RAD: f64 = 0.5;

        assert!(
            max_delta_uncapped > PLAUSIBLE_BOUND_RAD,
            "the uncapped build no longer presents a near-instantaneous \
             reversal, which is the scenario under test: measured \
             {max_delta_uncapped:.4} rad against a bound of \
             {PLAUSIBLE_BOUND_RAD:.4} rad"
        );
        assert!(
            max_delta_capped > PLAUSIBLE_BOUND_RAD,
            "a 2.0 rad/s steer-rate cap bound the cusp reversal to \
             {max_delta_capped:.4} rad (uncapped {max_delta_uncapped:.4} rad). \
             The followers' slew limits are written as the only guarantee \
             against this reversal shape"
        );
    }

    // tank-follower tight reversal

    /// drives `follower` through `traj` (duration `duration_s`) via a bare
    /// plant loop (no `Replanner`) and returns `(max |omega_rad_ps|, max
    /// per-tick |Δomega_rad_ps|)` across the whole run, the same integration
    /// shape as `differential_follower_output_bounded_under_shove`,
    /// generalized to any [`PathFollower`] and driven with no
    /// disturbance (a clean run isolates the reversal's own effect on the
    /// commanded omega, not a recovery-from-shove effect). The step (Δomega)
    /// mirrors rotation.rs's `wrap_pi(delta).abs() <= cap*dt` per-step
    /// invariant shape, applied to omega directly rather than a baked heading
    /// (omega itself isn't an angle, so no wrap_pi is needed on the delta).
    fn max_omega_driving_trajectory(
        follower: &mut dyn PathFollower,
        duration_s: f64,
    ) -> (f64, f64) {
        const TICK_S: f64 = 0.02;
        let mut pose = Pose2d::new(0.0, 0.0, 0.0);
        let mut t = 0.0_f64;
        let mut max_omega = 0.0_f64;
        let mut max_omega_step = 0.0_f64;
        let mut prev_omega: Option<f64> = None;
        while t <= duration_s + 0.5 {
            let cmd = follower.tick(pose, t, None);
            max_omega = max_omega.max(cmd.omega_rad_ps.abs());
            if let Some(prev) = prev_omega {
                max_omega_step = max_omega_step.max((cmd.omega_rad_ps - prev).abs());
            }
            prev_omega = Some(cmd.omega_rad_ps);
            let cos_h = pose.theta_rad.cos();
            let sin_h = pose.theta_rad.sin();
            let field_vx = cmd.vx_mps * cos_h - cmd.vy_mps * sin_h;
            let field_vy = cmd.vx_mps * sin_h + cmd.vy_mps * cos_h;
            let nx = pose.x_m + field_vx * TICK_S;
            let ny = pose.y_m + field_vy * TICK_S;
            let nh = pose.theta_rad + cmd.omega_rad_ps * TICK_S;
            pose = Pose2d::new(nx, ny, nh);
            t += TICK_S;
        }
        (max_omega, max_omega_step)
    }

    #[test]
    fn tank_followers_bounded_omega_through_tight_reversal() {
        // a cusp reversal must respect both the reference slew and output omega
        // ceilings. Without them this route measures ~32.7 rad/s.
        let wps = [
            Point2d::new(0.0, 0.0),
            Point2d::new(2.0, 0.0),
            Point2d::new(1.0, 0.05),
        ];
        let spline = Spline::fit_catmull_rom(&wps).unwrap();
        let base_constraints = TrajectoryConstraints {
            max_velocity_mps: 5.0,
            max_acceleration_mps2: 2.0,
            max_centripetal_mps2: 100.0,
            start_velocity_mps: 0.0,
            end_velocity_mps: 0.0,
            max_steer_rate_radps: 0.0, // the cusp reversal survives this cap either way; left at the default
            mecanum: None,
            drive: None,
        };

        // DifferentialFollower needs a tank-feasible reference: build via
        // build_differential.
        let diff_traj = Trajectory::build_differential(
            &spline,
            base_constraints,
            200,
            &[],
            0.6, // track_m
            &crate::rotation::HeadingSpec::face_travel(0.0),
        );
        let diff_duration = diff_traj.duration_s();
        let mut diff_follower = make_follower(
            FollowerKind::Differential,
            diff_traj,
            FollowerGains::defaults(),
            0.0,
        );
        let (diff_max_omega, diff_max_omega_step) =
            max_omega_driving_trajectory(diff_follower.as_mut(), diff_duration);

        // a small tolerance above the exact ceiling absorbs floating-point slop
        // at the clamp boundary.
        const TOLERANCE_RAD_S: f64 = 1e-6;
        // the per-tick step bound: with |omega| clamped to the ceiling, the
        // worst possible single-tick step is a full swing from -ceiling to
        // +ceiling (2 * ceiling), the mirror of rotation.rs's
        // wrap_pi(delta).abs() <= cap*dt per-step invariant, applied to the
        // followers' own bounded omega output.
        const MAX_OMEGA_STEP_RAD_S: f64 = 2.0 * MAX_TANK_REF_HEADING_SLEW_RADPS;
        assert!(
            diff_max_omega <= MAX_TANK_REF_HEADING_SLEW_RADPS + TOLERANCE_RAD_S,
            "DifferentialFollower commanded {diff_max_omega:.4} rad/s through a tight \
             U-turn, exceeding the physically-plausible ceiling of \
             {MAX_TANK_REF_HEADING_SLEW_RADPS:.4} rad/s (the tight-reversal bound)"
        );
        assert!(
            diff_max_omega_step <= MAX_OMEGA_STEP_RAD_S + TOLERANCE_RAD_S,
            "DifferentialFollower's per-tick commanded omega STEP reached \
             {diff_max_omega_step:.4} rad/s through a tight U-turn, exceeding the \
             plausible bound of {MAX_OMEGA_STEP_RAD_S:.4} rad/s (the tight-reversal bound)"
        );
    }

    // non-finite pose must not become a NaN command

    #[test]
    fn nan_pose_does_not_propagate_into_command() {
        // `current_pose` is untrusted input to every follower's tick(): a sensor
        // or vision-fusion glitch can hand it a non-finite x/y/theta. Unvalidated,
        // that becomes a NaN ChassisSpeeds crossing the FFI straight to the
        // drivetrain, an uncontrolled-motion hazard on a real robot. Every tick()
        // entry guards with is_finite(), like set_cross_track_gain and
        // set_latency; this pins the guard.
        //
        // `Pose2d::new` runs `theta_rad` through `wrap_pi`, whose own non-finite
        // guard returns 0.0 and would sanitize the NaN this test injects, so the
        // poses are built as struct literals (the fields are `pub` for
        // unwrapped angles) and carry the non-finite value into tick() as an
        // odometry glitch would.
        let gains = FollowerGains::defaults();
        let kinds = [FollowerKind::Trajectory, FollowerKind::Differential];

        let nan_x = Pose2d {
            x_m: f64::NAN,
            y_m: 0.0,
            theta_rad: 0.0,
        };
        let nan_theta = Pose2d {
            x_m: 0.0,
            y_m: 0.0,
            theta_rad: f64::NAN,
        };

        for kind in kinds {
            for (label, pose) in [("NaN x_m", nan_x), ("NaN theta_rad", nan_theta)] {
                let mut f = make_follower(kind, straight_trajectory(), gains, 0.0);
                let cmd = f.tick(pose, 0.02, None);
                assert!(
                    cmd.vx_mps.is_finite()
                        && cmd.vy_mps.is_finite()
                        && cmd.omega_rad_ps.is_finite(),
                    "{kind:?}: {label} pose propagated into a non-finite command \
                     (vx={}, vy={}, omega={}) -- fails before any state is touched",
                    cmd.vx_mps,
                    cmd.vy_mps,
                    cmd.omega_rad_ps
                );
            }
        }
    }

    // rebase must reset the Differential slew state

    #[test]
    fn differential_set_start_time_resets_slew_state() {
        // `set_start_time` is the replanner's segment-transition rebase
        // (replanner.rs::rebase_time). `TrajectoryFollower::set_start_time`
        // resets its `last_tick_time_s` for this scenario; DifferentialFollower
        // also carries `last_ref_theta_rad` and is held to the same contract.
        //
        // Drive the tight U-turn to its end (the slewed reference heading
        // settles near ±π with a fresh last_tick_time_s), rebase the clock and
        // tick one control period later with the robot exactly on the rebased
        // segment start, whose tangent is ≈ 0 rad. Without the reset the first
        // post-rebase tick computes dt = now - stale_last_tick ≈ 0.04 s and slews
        // from the stale ≈ π heading by only 2π·0.04 ≈ 0.25 rad, leaving
        // e_theta ≈ 2.9 rad: RAMSETE's v = v_ref·cos(e_theta) sign-flips and the
        // held reference stays near π. With the reset the tick has no history,
        // snaps to the raw tangent (≈ 0) and commands a small forward creep.
        const TICK_S: f64 = 0.02;
        let traj = tight_uturn_differential_trajectory();
        let duration = traj.duration_s();
        let mut f = DifferentialFollower::new(traj, 0.0);

        // warm-up: drive the whole segment through a bare plant loop (same
        // integration shape as `max_omega_driving_trajectory`).
        let mut pose = Pose2d::new(0.0, 0.0, 0.0);
        let mut t = 0.0_f64;
        while t <= duration {
            let cmd = f.tick(pose, t, None);
            let cos_h = pose.theta_rad.cos();
            let sin_h = pose.theta_rad.sin();
            pose = Pose2d::new(
                pose.x_m + (cmd.vx_mps * cos_h - cmd.vy_mps * sin_h) * TICK_S,
                pose.y_m + (cmd.vx_mps * sin_h + cmd.vy_mps * cos_h) * TICK_S,
                pose.theta_rad + cmd.omega_rad_ps * TICK_S,
            );
            t += TICK_S;
        }
        // precondition: the stale slew heading is near ±π, far from the fresh
        // segment-start tangent; without it the scenario tests nothing.
        assert!(
            f.last_ref_theta_rad.abs() > 2.0,
            "scenario setup broke: expected a stale slewed reference near ±π after the \
             U-turn, got {:.3} rad",
            f.last_ref_theta_rad
        );

        // segment-transition rebase at the current time, then the first
        // post-rebase tick one period later, robot exactly on the fresh start.
        let t_rebase = t;
        f.set_start_time(t_rebase);
        let t_into = TICK_S;
        let start = f.trajectory.sample(t_into);
        let start_pose = Pose2d::new(start.position.x_m, start.position.y_m, 0.0);
        let cmd = f.tick(start_pose, t_rebase + t_into, None);

        // both assertions fail without the `last_tick_time_s = None` reset in
        // set_start_time. The held reference heading must be the fresh
        // segment-start tangent (≈ 0), not a barely-slewed stale heading (≈ 2.9).
        assert!(
            f.last_ref_theta_rad.abs() < 0.5,
            "first post-rebase tick held reference heading {:.3} rad: slewing from the \
             stale pre-rebase heading instead of snapping to the fresh segment-start \
             tangent; set_start_time must reset last_tick_time_s",
            f.last_ref_theta_rad
        );
        // no sign-flipped linear command at a fresh forward segment start
        // (v = v_ref·cos(e_theta) < 0 for the stale |e_theta| > π/2).
        assert!(
            cmd.vx_mps >= 0.0,
            "first post-rebase tick commanded reverse ({:.4} m/s) at a fresh forward \
             segment start: stale-heading e_theta sign-flipped RAMSETE's v",
            cmd.vx_mps
        );
    }

    // Discriminating pin for the ref-heading slew itself

    #[test]
    fn tank_ref_heading_slew_limits_per_tick_reference_step() {
        // an output clamp cannot prove the internal reference slews. Observe the
        // held heading directly: a 20 ms tick permits at most ~0.126 rad at 2π rad/s.
        const TICK_S: f64 = 0.02;
        const STEP_EPS: f64 = 1e-9;
        let max_legal_step = MAX_TANK_REF_HEADING_SLEW_RADPS * TICK_S;

        // DifferentialFollower: slewed RAMSETE reference heading.
        let traj = tight_uturn_differential_trajectory();
        let duration = traj.duration_s();
        let mut f = DifferentialFollower::new(traj, 0.0);
        let mut pose = Pose2d::new(0.0, 0.0, 0.0);
        let mut t = 0.0_f64;
        let mut prev_ref: Option<f64> = None;
        let mut max_ref_step = 0.0_f64;
        // precondition: the raw reference (recomputed here exactly the
        // way tick() derives it, tangent of the time-sampled velocity,
        // considered only where |v| is well-defined) must step beyond the
        // legal per-tick budget at least once, or this scenario never
        // exercises the slew at all.
        let mut prev_raw: Option<f64> = None;
        let mut max_raw_step = 0.0_f64;
        while t <= duration + 0.5 {
            let st = f.trajectory.sample(t);
            if st.velocity.magnitude() > 1e-6 {
                let raw = st.velocity.dy_m.atan2(st.velocity.dx_m);
                if let Some(p) = prev_raw {
                    max_raw_step = max_raw_step.max(wrap_pi(raw - p).abs());
                }
                prev_raw = Some(raw);
            }
            let cmd = f.tick(pose, t, None);
            if let Some(p) = prev_ref {
                max_ref_step = max_ref_step.max(wrap_pi(f.last_ref_theta_rad - p).abs());
            }
            prev_ref = Some(f.last_ref_theta_rad);
            let cos_h = pose.theta_rad.cos();
            let sin_h = pose.theta_rad.sin();
            pose = Pose2d::new(
                pose.x_m + (cmd.vx_mps * cos_h - cmd.vy_mps * sin_h) * TICK_S,
                pose.y_m + (cmd.vx_mps * sin_h + cmd.vy_mps * cos_h) * TICK_S,
                pose.theta_rad + cmd.omega_rad_ps * TICK_S,
            );
            t += TICK_S;
        }
        assert!(
            max_raw_step > max_legal_step * 2.0,
            "scenario setup broke: the raw reference heading never stepped beyond the \
             per-tick slew budget (max raw step {max_raw_step:.4} rad vs budget \
             {max_legal_step:.4} rad); the U-turn does not exercise the slew"
        );
        assert!(
            max_ref_step <= max_legal_step + STEP_EPS,
            "DifferentialFollower's slewed reference heading stepped {max_ref_step:.4} rad \
             in one {TICK_S} s tick, beyond the MAX_TANK_REF_HEADING_SLEW_RADPS budget of \
             {max_legal_step:.4} rad/tick. The ref-heading slew is broken or deleted; \
             the output omega clamp alone cannot make this pass"
        );
    }
    #[test]
    fn latency_and_omega_ceiling_setters_clamp_their_inputs() {
        // both setters take route metadata that crossed the FFI, so a missing
        // or malformed value has to land on a usable default rather than
        // propagate into the feedforward instant or the output clamp.
        let mut follower = Follower::new(straight_trajectory(), FollowerGains::defaults(), 0.0);

        follower.set_latency(0.05);
        assert_eq!(follower.latency_s, 0.05);
        follower.set_latency(f64::NAN);
        assert_eq!(follower.latency_s, 0.0);
        follower.set_latency(-1.0);
        assert_eq!(follower.latency_s, 0.0);
        follower.set_latency(1.0);
        assert_eq!(follower.latency_s, 0.1);

        follower.set_max_angular_velocity(3.0);
        assert_eq!(follower.max_omega_rad_s, 3.0);
        for absent in [0.0, -2.0, f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            follower.set_max_angular_velocity(absent);
            assert_eq!(
                follower.max_omega_rad_s, DEFAULT_MAX_OMEGA_RAD_S,
                "{absent} must fall back to the chassis backstop"
            );
        }
    }

    #[test]
    fn the_tank_follower_ignores_a_heading_override() {
        // heading is coupled to motion on a tank, so a reactive override has
        // nothing to drive: the command must be the one the trajectory's own
        // tangent produces.
        let traj = tight_uturn_differential_trajectory();
        let duration = traj.duration_s();
        let pose = Pose2d::new(0.4, 0.1, 0.3);
        let mut plain = DifferentialFollower::new(traj, 0.0);
        let mut overridden = DifferentialFollower::new(tight_uturn_differential_trajectory(), 0.0);

        let mut t = 0.0_f64;
        while t <= duration {
            let expected = plain.tick(pose, t, None);
            let actual = overridden.tick(pose, t, Some(std::f64::consts::PI));
            assert_eq!(actual.vx_mps.to_bits(), expected.vx_mps.to_bits());
            assert_eq!(actual.vy_mps.to_bits(), expected.vy_mps.to_bits());
            assert_eq!(
                actual.omega_rad_ps.to_bits(),
                expected.omega_rad_ps.to_bits()
            );
            t += 0.02;
        }
    }

    #[test]
    fn tank_repeated_timestamp_holds_the_reference_heading_and_clock() {
        // a replayed or backwards timestamp carries no elapsed time, so it can
        // fund no slew: the reference heading must stay where the last
        // advancing tick left it, and the clock the slew measures against must
        // not rewind. Snapping to the raw tangent instead would hand the
        // RAMSETE law a reference that moved further in one repeated tick than
        // a second of legal slewing allows.
        const TICK_S: f64 = 0.02;
        let max_legal_step = MAX_TANK_REF_HEADING_SLEW_RADPS * TICK_S;

        let traj = tight_uturn_differential_trajectory();
        let duration = traj.duration_s();
        let mut f = DifferentialFollower::new(traj, 0.0);
        let pose = Pose2d::new(0.5, 0.0, 0.0);
        let mut t = 0.0_f64;
        let mut worst_replay_step = 0.0_f64;
        let mut worst_pending_slew = 0.0_f64;
        while t <= duration {
            let forward = f.tick(pose, t, None);
            let held = f.last_ref_theta_rad;

            // how far the raw tangent sits from the held reference: the step a
            // snapping replay tick would take.
            let replay_t = t - 1e-6;
            let raw = f.trajectory.sample(replay_t);
            if raw.velocity.magnitude() > 1e-6 {
                let raw_heading = raw.velocity.dy_m.atan2(raw.velocity.dx_m);
                worst_pending_slew = worst_pending_slew.max(wrap_pi(raw_heading - held).abs());
            }

            let replay = f.tick(pose, replay_t, None);
            worst_replay_step = worst_replay_step.max(wrap_pi(f.last_ref_theta_rad - held).abs());
            assert_eq!(
                f.last_tick_time_s,
                Some(t),
                "a replayed tick at {replay_t} rewound the slew clock"
            );
            assert!(
                forward.vx_mps * replay.vx_mps >= 0.0,
                "a replayed tick flipped the commanded direction: {} then {}",
                forward.vx_mps,
                replay.vx_mps
            );
            t += TICK_S;
        }
        assert!(
            worst_pending_slew > max_legal_step,
            "scenario setup broke: the raw tangent never sat further than one \
             tick of slew ({max_legal_step:.4} rad) from the held reference, so \
             a snapping replay tick would be invisible here"
        );
        assert_eq!(
            worst_replay_step, 0.0,
            "a replayed tick moved the held reference heading by {worst_replay_step:.4} rad"
        );
    }

    // Legitimate tight smooth curve vs the 2π slew ceiling

    #[test]
    fn differential_tracks_tight_smooth_curve_where_tangent_rate_exceeds_ceiling() {
        // `build_differential` caps chassis speed as
        // v ≤ v_max / (1 + |κ|·track/2), so a smooth tight curve's reference
        // tangent rate v·κ legitimately approaches 2·v_max/track, for
        // v_max = 5, track = 0.6 that is ~16.7 rad/s, far above the 2π
        // ceiling the slew/clamp enforce. This characterization test drives a
        // profiler-certified tank-feasible radius-0.25 m U-turn (long lead-in
        // so the profile reaches its curvature-capped speed) and pins that
        // tracking stays sane while the ceiling binds. Measured 2026-07-02 with
        // the 2π ceiling:
        // reference tangent rate peaks at 14.73 rad/s (2.3× the ceiling), the
        // slewed reference lags the true tangent through the semicircle and
        // the follower cuts the corner with max cross-track error 0.138 m
        // (about half the 0.25 m turn radius), then recovers to within
        // 0.034 m of the endpoint. Tracking degrades but does not diverge:
        // bounded lag, no oscillation, clean endpoint recovery. Tighter tracking
        // in this regime requires a ceiling derived from drivetrain geometry
        // (2·max_velocity_mps/track_m ≈ 16.7 rad/s here) rather than the fixed
        // 2π; the measurements above are what such a change would be judged
        // against.
        const TICK_S: f64 = 0.02;
        let wps = [
            Point2d::new(-2.0, 0.0),
            Point2d::new(-1.0, 0.0),
            Point2d::new(0.0, 0.0),
            Point2d::new(0.177, 0.073),
            Point2d::new(0.25, 0.25),
            Point2d::new(0.177, 0.427),
            Point2d::new(0.0, 0.5),
            Point2d::new(-1.0, 0.5),
            Point2d::new(-2.0, 0.5),
        ];
        let spline = Spline::fit_catmull_rom(&wps).unwrap();
        let constraints = TrajectoryConstraints {
            max_velocity_mps: 5.0,
            max_acceleration_mps2: 2.0,
            max_centripetal_mps2: 100.0,
            start_velocity_mps: 0.0,
            end_velocity_mps: 0.0,
            max_steer_rate_radps: 0.0,
            mecanum: None,
            drive: None,
        };
        let traj = Trajectory::build_differential(
            &spline,
            constraints,
            400,
            &[],
            0.6, // track_m
            &crate::rotation::HeadingSpec::face_travel(0.0),
        );
        let duration = traj.duration_s();

        // precondition: the reference tangent rate v·κ = |v×a|/|v|²
        // must actually exceed the 2π ceiling somewhere on this profile, or
        // the regime under test never occurs.
        let mut max_tangent_rate = 0.0_f64;
        let mut ts = 0.0_f64;
        while ts <= duration {
            let st = traj.sample(ts);
            let v2 = st.velocity.dx_m * st.velocity.dx_m + st.velocity.dy_m * st.velocity.dy_m;
            if v2 > 1e-6 {
                let cross = st.velocity.dx_m * st.acceleration.dy_m
                    - st.velocity.dy_m * st.acceleration.dx_m;
                max_tangent_rate = max_tangent_rate.max((cross / v2).abs());
            }
            ts += TICK_S;
        }
        assert!(
            max_tangent_rate > MAX_TANK_REF_HEADING_SLEW_RADPS,
            "scenario setup broke: reference tangent rate peaked at \
             {max_tangent_rate:.2} rad/s, never exceeding the \
             {MAX_TANK_REF_HEADING_SLEW_RADPS:.2} rad/s ceiling; the tight-curve regime \
             under test never occurs"
        );

        // Drive it and characterize tracking while the ceiling binds.
        let mut f = DifferentialFollower::new(traj, 0.0);
        let start = f.trajectory.sample(0.0);
        let mut pose = Pose2d::new(start.position.x_m, start.position.y_m, 0.0);
        let mut t = 0.0_f64;
        let mut max_cross_track = 0.0_f64;
        while t <= duration + 1.0 {
            max_cross_track = max_cross_track.max(f.tracking_error_m(pose, t));
            let cmd = f.tick(pose, t, None);
            let cos_h = pose.theta_rad.cos();
            let sin_h = pose.theta_rad.sin();
            pose = Pose2d::new(
                pose.x_m + (cmd.vx_mps * cos_h - cmd.vy_mps * sin_h) * TICK_S,
                pose.y_m + (cmd.vx_mps * sin_h + cmd.vy_mps * cos_h) * TICK_S,
                pose.theta_rad + cmd.omega_rad_ps * TICK_S,
            );
            t += TICK_S;
        }
        let end = f.trajectory.sample(duration);
        let end_dist =
            ((pose.x_m - end.position.x_m).powi(2) + (pose.y_m - end.position.y_m).powi(2)).sqrt();

        // measured behavior with the 2π ceiling. The bounds sit just above the
        // measured values and pin stability, not tightness: they fail if the
        // ceiling-bound regime diverges (error growing past the turn's own radius
        // scale, or failure to reach the endpoint).
        assert!(
            max_cross_track < 0.35,
            "DifferentialFollower diverged on a profiler-certified tight smooth curve \
             while the 2π reference-slew ceiling binds: max cross-track error \
             {max_cross_track:.3} m (reference tangent rate peaked at \
             {max_tangent_rate:.2} rad/s)"
        );
        assert!(
            end_dist < 0.15,
            "DifferentialFollower failed to recover to the endpoint after the \
             ceiling-bound tight curve: finished {end_dist:.3} m away \
             (max cross-track {max_cross_track:.3} m)"
        );
    }

    // Extended non-finite-pose pin

    #[test]
    fn non_finite_pose_rejected_by_all_kinds_and_mutates_no_state() {
        // NaN and both infinities must produce zero output without changing
        // reference, completion, or the command stream on subsequent valid ticks.
        fn unique_trajectory() -> Trajectory {
            let wps = [Point2d::new(0.0, 0.0), Point2d::new(9.7, 0.41)];
            let spline = Spline::fit_catmull_rom(&wps).unwrap();
            let constraints = TrajectoryConstraints {
                max_velocity_mps: 5.0,
                max_acceleration_mps2: 2.0,
                max_centripetal_mps2: 100.0,
                start_velocity_mps: 0.0,
                end_velocity_mps: 0.0,
                max_steer_rate_radps: 0.0,
                mecanum: None,
                drive: None,
            };
            Trajectory::build(
                &spline,
                constraints,
                50,
                &crate::rotation::HeadingSpec::hold(0.0),
            )
        }

        let gains = FollowerGains::defaults();
        let kinds = [FollowerKind::Trajectory, FollowerKind::Differential];
        // struct-literal construction bypasses Pose2d::new's wrap_pi
        // sanitization (see `nan_pose_does_not_propagate_into_command`).
        let bad_poses = [
            (
                "NaN x_m",
                Pose2d {
                    x_m: f64::NAN,
                    y_m: 0.0,
                    theta_rad: 0.0,
                },
            ),
            (
                "NaN theta_rad",
                Pose2d {
                    x_m: 0.0,
                    y_m: 0.0,
                    theta_rad: f64::NAN,
                },
            ),
            (
                "+Inf x_m",
                Pose2d {
                    x_m: f64::INFINITY,
                    y_m: 0.0,
                    theta_rad: 0.0,
                },
            ),
            (
                "-Inf y_m",
                Pose2d {
                    x_m: 0.0,
                    y_m: f64::NEG_INFINITY,
                    theta_rad: 0.0,
                },
            ),
            (
                "-Inf theta_rad",
                Pose2d {
                    x_m: 0.0,
                    y_m: 0.0,
                    theta_rad: f64::NEG_INFINITY,
                },
            ),
        ];

        // (a) + (b): every kind rejects every non-finite input with an exact
        // ZERO command and bit-identical observable state.
        for kind in kinds {
            let mut f = make_follower(kind, unique_trajectory(), gains, 0.0);
            // seed per-tick state (last_foot, clocks, integrators) with one
            // good, slightly-off-path tick so a state write on the rejected
            // path has something observable to corrupt.
            let st0 = f.trajectory().sample(0.02);
            let good = Pose2d::new(st0.position.x_m - 0.05, st0.position.y_m + 0.03, 0.1);
            let _ = f.tick(good, 0.02, None);

            let ts_before = f.target_state(0.06);
            let ic_before = f.is_complete(0.06);
            for (label, bad) in bad_poses {
                let cmd = f.tick(bad, 0.04, None);
                assert!(
                    cmd.vx_mps == 0.0 && cmd.vy_mps == 0.0 && cmd.omega_rad_ps == 0.0,
                    "{kind:?}: {label} pose was not rejected with the guards' documented \
                     ChassisSpeeds::ZERO (vx={}, vy={}, omega={})",
                    cmd.vx_mps,
                    cmd.vy_mps,
                    cmd.omega_rad_ps
                );
            }
            let ts_after = f.target_state(0.06);
            let ic_after = f.is_complete(0.06);
            let state_bits = |s: &TrajectoryState| {
                [
                    s.position.x_m.to_bits(),
                    s.position.y_m.to_bits(),
                    s.velocity.dx_m.to_bits(),
                    s.velocity.dy_m.to_bits(),
                    s.acceleration.dx_m.to_bits(),
                    s.acceleration.dy_m.to_bits(),
                    s.arc_length_m.to_bits(),
                    s.target_heading_rad.to_bits(),
                ]
            };
            assert!(
                state_bits(&ts_before) == state_bits(&ts_after) && ic_before == ic_after,
                "{kind:?}: rejected non-finite ticks mutated observable follower state: \
                 target_state {:?} -> {:?}, is_complete {ic_before} -> {ic_after} \
                 (guards' 'rejected tick mutates no state' contract)",
                ts_before,
                ts_after
            );
        }

        // (c) Skip-equivalence for the stateful-clock/slew kinds: interleaved
        // rejected ticks must leave the good-tick command stream bit-identical.
        fn drive_commands(
            kind: FollowerKind,
            traj: Trajectory,
            inject_bad: bool,
        ) -> Vec<ChassisSpeeds> {
            const TICK_S: f64 = 0.02;
            let duration = traj.duration_s();
            let start = traj.sample(0.0);
            let mut f = make_follower(kind, traj, FollowerGains::defaults(), 0.0);
            let mut pose = Pose2d::new(start.position.x_m, start.position.y_m, 0.0);
            let mut out = Vec::new();
            let mut t = TICK_S;
            let mut flip = false;
            while t <= duration + 0.5 {
                if inject_bad {
                    // Alternate NaN / −Inf, at a timestamp between good ticks
                    // so any clock write on the rejected path shifts the next
                    // good tick's dt-sensitive terms.
                    let bad = if flip {
                        Pose2d {
                            x_m: f64::NAN,
                            y_m: 0.0,
                            theta_rad: 0.0,
                        }
                    } else {
                        Pose2d {
                            x_m: 0.0,
                            y_m: 0.0,
                            theta_rad: f64::NEG_INFINITY,
                        }
                    };
                    flip = !flip;
                    let _ = f.tick(bad, t - 0.01, None);
                }
                let cmd = f.tick(pose, t, None);
                out.push(cmd);
                let cos_h = pose.theta_rad.cos();
                let sin_h = pose.theta_rad.sin();
                pose = Pose2d::new(
                    pose.x_m + (cmd.vx_mps * cos_h - cmd.vy_mps * sin_h) * TICK_S,
                    pose.y_m + (cmd.vx_mps * sin_h + cmd.vy_mps * cos_h) * TICK_S,
                    pose.theta_rad + cmd.omega_rad_ps * TICK_S,
                );
                t += TICK_S;
            }
            out
        }
        let cases: [(FollowerKind, fn() -> Trajectory); 2] = [
            (FollowerKind::Trajectory, unique_trajectory),
            (
                FollowerKind::Differential,
                tight_uturn_differential_trajectory,
            ),
        ];
        for (kind, build) in cases {
            let baseline = drive_commands(kind, build(), false);
            let injected = drive_commands(kind, build(), true);
            assert_eq!(baseline.len(), injected.len());
            for (i, (a, b)) in baseline.iter().zip(injected.iter()).enumerate() {
                assert!(
                    a.vx_mps.to_bits() == b.vx_mps.to_bits()
                        && a.vy_mps.to_bits() == b.vy_mps.to_bits()
                        && a.omega_rad_ps.to_bits() == b.omega_rad_ps.to_bits(),
                    "{kind:?}: good-tick command #{i} diverged once rejected non-finite \
                     ticks were interleaved (baseline {a:?} vs {b:?}); a rejected tick \
                     mutated clock/integrator/slew state"
                );
            }
        }
    }

    #[test]
    fn non_finite_now_s_is_rejected_without_corrupting_later_ticks() {
        // Unguarded, a NaN now_s survives the dt_eff clamp (NaN.clamp is NaN)
        // into ff_t and Trajectory::sample(NaN), which panics on an index in the
        // sample binary search, and it poisons last_tick_time_s for every later
        // tick's dt. The tick must be skipped exactly like a non-finite pose:
        // zero command, no state.
        let mut f = Follower::new(straight_trajectory(), FollowerGains::defaults(), 0.0);
        let pose = Pose2d::new(0.0, 0.0, 0.0);
        let good = f.tick(pose, 0.02);
        assert!(good.vx_mps.is_finite());
        for bad_t in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            let cmd = f.tick(pose, bad_t);
            assert!(
                cmd.vx_mps == 0.0 && cmd.vy_mps == 0.0 && cmd.omega_rad_ps == 0.0,
                "non-finite now_s {bad_t} must command zero, got {cmd:?}"
            );
        }
        // the clock was untouched by the rejected ticks: the next good tick
        // still produces a finite, sane command.
        let after = f.tick(pose, 0.04);
        assert!(
            after.vx_mps.is_finite() && after.vy_mps.is_finite() && after.omega_rad_ps.is_finite(),
            "good tick after rejected non-finite now_s produced {after:?}"
        );
    }

    #[test]
    fn set_start_time_resets_integral_and_derivative_state() {
        // Rebasing the clock (a pre-built follower activated when its segment
        // starts) must clear the integrators and last_error; keeping them replays
        // the pre-rebase wind-up into the fresh segment's first commands.
        let gains = FollowerGains {
            kp_xy: 0.0,
            ki_xy: 10.0,
            kd_xy: 0.0,
            kp_theta: 0.0,
            ki_theta: 10.0,
            kd_theta: 0.0,
        };
        let mut f = Follower::new(straight_trajectory(), gains, 0.0);
        // Wind up the integrators against a robot parked off the path.
        let off = Pose2d::new(0.0, -0.5, -0.3);
        f.tick(off, 0.0);
        for i in 1..=25 {
            f.tick(off, i as f64 * 0.02);
        }
        // Rebase, then tick dead-on the segment start: with zero error, zero
        // kp/kd, and a fresh integral the command is feedforward-only (~0 at
        // the standing start), not ki × the stale integral (≈2.5 m/s here).
        f.set_start_time(100.0);
        let start = f.trajectory().sample(0.0);
        let cmd = f.tick(
            Pose2d::new(start.position.x_m, start.position.y_m, 0.0),
            100.0,
        );
        assert!(
            cmd.vy_mps.abs() < 1e-3,
            "stale y integral carried across set_start_time: vy = {}",
            cmd.vy_mps
        );
        assert!(
            cmd.omega_rad_ps.abs() < 1e-3,
            "stale θ integral carried across set_start_time: ω = {}",
            cmd.omega_rad_ps
        );
    }

    #[test]
    fn backwards_timestamp_does_not_amplify_the_derivative_term() {
        // the D-term divisor floors at the same 1e-3 as dt_eff. At 1e-6, one
        // repeated or backwards timestamp (clock skew, a replayed tick) amplifies
        // the error delta up to 10^6×, straight into omega, which the holonomic
        // followers do not clamp.
        let gains = FollowerGains {
            kp_xy: 0.0,
            ki_xy: 0.0,
            kd_xy: 0.0,
            kp_theta: 0.0,
            ki_theta: 0.0,
            kd_theta: 0.5,
        };
        // clock steps backwards 1 µs while a vision correction rotates the
        // pose by 0.5 rad: the finite difference must divide by the 1e-3
        // floor (≤ 250 rad/s here), not 1e-6 (250 000 rad/s).
        let mut f = Follower::new(straight_trajectory(), gains, 0.0);
        f.tick(Pose2d::new(0.0, 0.0, 0.0), 1.0);
        let cmd = f.tick(Pose2d::new(0.0, 0.0, 0.5), 1.0 - 1e-6);
        assert!(
            cmd.omega_rad_ps.abs() <= 1_000.0,
            "TrajectoryFollower backwards-time tick spiked omega to {} rad/s",
            cmd.omega_rad_ps
        );
    }

    /// a straight differential trajectory departing along -X (tangent π),
    /// the departure direction a field-+X default reference heading is
    /// farthest from.
    fn straight_differential_trajectory_heading_minus_x() -> Trajectory {
        let wps = [Point2d::new(10.0, 0.0), Point2d::new(0.0, 0.0)];
        let spline = Spline::fit_catmull_rom(&wps).unwrap();
        let constraints = TrajectoryConstraints {
            max_velocity_mps: 5.0,
            max_acceleration_mps2: 2.0,
            max_centripetal_mps2: 100.0,
            start_velocity_mps: 0.0,
            end_velocity_mps: 0.0,
            max_steer_rate_radps: 0.0,
            mecanum: None,
            drive: None,
        };
        Trajectory::build_differential(
            &spline,
            constraints,
            50,
            &[],
            0.6,
            &crate::rotation::HeadingSpec::face_travel(std::f64::consts::PI),
        )
    }

    #[test]
    fn differential_first_tick_at_t0_facing_the_path_neither_reverses_nor_spins() {
        // the profile starts from rest, so at t_into = 0 the reference
        // velocity is zero and the reference heading has to come from the
        // path's departure tangent. A robot sitting on the start and facing
        // that tangent (π here) has zero heading error; the first ticks must
        // therefore drive forward (or hold) with no rotation, never back up
        // against a phantom π error toward field +X.
        let traj = straight_differential_trajectory_heading_minus_x();
        let mut f = DifferentialFollower::new(traj, 0.0);
        let pose = Pose2d::new(10.0, 0.0, std::f64::consts::PI);
        let mut t = 0.0;
        let mut peak_omega = 0.0_f64;
        let mut min_vx = f64::INFINITY;
        while t <= 0.6 + 1e-9 {
            let cmd = f.tick(pose, t, None);
            peak_omega = peak_omega.max(cmd.omega_rad_ps.abs());
            min_vx = min_vx.min(cmd.vx_mps);
            t += 0.02;
        }
        assert!(
            min_vx >= -1e-9,
            "first ticks of a -X leg reversed: min vx = {min_vx:.3} m/s"
        );
        assert!(
            peak_omega < 0.05,
            "first ticks of a -X leg spun the robot: peak |omega| = {peak_omega:.3} rad/s"
        );
    }

    #[test]
    fn differential_set_start_time_reseeds_the_reference_heading_from_the_departure_tangent() {
        // a rebase (preplanned leg adopted, or a replan installed) restarts
        // the from-rest profile, so the tick right after it faces the same
        // zero-velocity start as a first tick. The held reference heading
        // must be the path's departure tangent again, not whatever an
        // earlier leg left in it.
        let traj = straight_differential_trajectory_heading_minus_x();
        let mut f = DifferentialFollower::new(traj, 0.0);
        let mut t = 0.0;
        while t < 0.5 {
            f.tick(Pose2d::new(10.0 - t, 0.0, std::f64::consts::PI), t, None);
            t += 0.02;
        }
        f.last_ref_theta_rad = 0.0; // a stale value from an earlier leg
        f.set_start_time(10.0);
        let pose = Pose2d::new(10.0, 0.0, std::f64::consts::PI);
        let cmd = f.tick(pose, 10.0, None);
        assert!(
            cmd.omega_rad_ps.abs() < 1e-9 && cmd.vx_mps >= -1e-9,
            "post-rebase first tick commanded {cmd:?} against a robot facing the path"
        );
        let cmd = f.tick(pose, 10.02, None);
        assert!(
            cmd.omega_rad_ps.abs() < 0.05,
            "post-rebase second tick slewed from a stale heading: {cmd:?}"
        );
    }

    /// every holonomic θ-PID follower, stationary on the start of a straight
    /// +X path, with the heading target stepped from the baked 0 to π on the
    /// 21st tick. Returns each follower's command on the step tick.
    fn step_tick_commands(max_angular_velocity_rad_s: f64) -> Vec<(&'static str, ChassisSpeeds)> {
        let gains = FollowerGains::defaults();
        let kinds: Vec<(&'static str, Box<dyn PathFollower>)> = vec![(
            "trajectory",
            Box::new(TrajectoryFollower::new(straight_trajectory(), gains, 0.0)),
        )];
        let pose = Pose2d::new(0.0, 0.0, 0.0);
        kinds
            .into_iter()
            .map(|(name, mut f)| {
                f.set_max_angular_velocity(max_angular_velocity_rad_s);
                let mut t = 0.0;
                let mut on_step = ChassisSpeeds::ZERO;
                for i in 0..21 {
                    let ov = if i == 20 {
                        Some(std::f64::consts::PI)
                    } else {
                        None
                    };
                    let cmd = f.tick(pose, t, ov);
                    if i == 20 {
                        on_step = cmd;
                    }
                    t += 0.02;
                }
                (name, on_step)
            })
            .collect()
    }

    #[test]
    fn heading_target_step_does_not_kick_the_derivative_term() {
        // with the ceiling out of the way (100 rad/s), the command on the
        // tick the target steps by π is the proportional term alone: the
        // robot has not rotated, so the derivative on its measured heading is
        // zero. Differentiating the error across the step instead adds
        // kd·π/dt = 15.7 rad/s at the default gain.
        let kp_pi = FollowerGains::defaults().kp_theta * std::f64::consts::PI;
        for (name, cmd) in step_tick_commands(100.0) {
            assert!(
                (cmd.omega_rad_ps - kp_pi).abs() < 1e-6,
                "{name}: omega on the step tick is {:.3} rad/s, expected the P term {kp_pi:.3}",
                cmd.omega_rad_ps
            );
        }
    }

    #[test]
    fn heading_feedback_is_not_bounded_by_the_turn_rate_ceiling() {
        // the ceiling, the route's or the 2π backstop when it names none,
        // shapes the planned heading; on a half-turn error the command is
        // the whole proportional term, kp·π, as PathPlanner's and Choreo's
        // followers command it.
        let kp_pi = FollowerGains::defaults().kp_theta * std::f64::consts::PI;
        for ceiling in [0.0, 3.0] {
            for (name, cmd) in step_tick_commands(ceiling) {
                assert!(
                    (cmd.omega_rad_ps - kp_pi).abs() < 1e-6,
                    "{name}: omega {:.3} rad/s under a {ceiling} rad/s ceiling, not kp·π \
                     {kp_pi:.3}",
                    cmd.omega_rad_ps
                );
            }
        }
    }
}
