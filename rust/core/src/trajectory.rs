// trajectory: time-parametrized motion along a spline.
//
// convert geometric position(s) to position(t) with a two-pass speed profile.
// Speeds obey configured velocity/acceleration limits, the curvature limit
// (centripetal acceleration v²/r), and endpoint speeds, usually zero.
//
// Forward, from v_forward[0] = v_start:
//   v_forward[i] = min(v_max_config, v_max_curvature(i),
//                      sqrt(v_forward[i-1]² + 2 * a_max * ds))
// Backward, from v_backward[N-1] = v_end:
//   v_backward[i] = min(v_forward[i], sqrt(v_backward[i+1]² + 2 * a_max * ds))
//
// the final speeds satisfy acceleration reachability and braking distance.
// Integrating v(s) produces t(s); inversion supports O(log N) state queries.

use std::borrow::Cow;

use crate::field::{shape_aabb, wrap_pi, Point2d, Shape};
use crate::geometry::{point_in_shape, segment_crosses_shape};
use crate::plan_reuse::Resume;
use crate::portable_math::PortableMath;
use crate::rotation::angular_profile::AngularProfile;
use crate::rotation::{compute_heading_profile, HeadingSpec};
use crate::spline::{Sampling, Spline, Vector2d};

pub(crate) mod aims;
mod mecanum;
mod narrow_turns;
pub(crate) use mecanum::WheelLimits;
pub use narrow_turns::NarrowTurnWarning;

// public types

/// the robot's kinematic state at a specific moment during trajectory
/// execution. This is what the follower reads to decide chassis speeds.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TrajectoryState {
    /// position in field coordinates (meters).
    pub position: Point2d,
    /// velocity vector in field coordinates (m/s). The magnitude gives
    /// linear speed; the direction is the instantaneous travel direction.
    pub velocity: Vector2d,
    /// acceleration vector in field coordinates (m/s²). Useful for
    /// feedforward compensation in the follower.
    pub acceleration: Vector2d,
    /// current distance into the trajectory, measured as arc length from
    /// start (meters). Monotonically non-decreasing with t.
    pub arc_length_m: f64,
    /// planned target heading at this point (radians, field frame).
    pub target_heading_rad: f64,
}

/// constraints the velocity profile must respect. Mirrors the corresponding
/// TempoConfig fields; a dedicated struct keeps this module testable in
/// isolation.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TrajectoryConstraints {
    /// hard cap on linear speed (m/s).
    pub max_velocity_mps: f64,
    /// maximum linear acceleration or deceleration (m/s²).
    pub max_acceleration_mps2: f64,
    /// maximum sideways acceleration the robot can sustain before its
    /// wheels start skidding (m/s²). Used to cap velocity in tight curves:
    /// v_max = sqrt(a_centripetal_max / curvature).
    ///
    /// Physically this equals mu * g, about 9.8 m/s² for carpet with a
    /// friction coefficient near 1.0; the default
    /// [`DEFAULT_CENTRIPETAL_MPS2`] of 8.1 keeps some margin.
    pub max_centripetal_mps2: f64,
    /// starting linear speed (m/s). Usually 0.
    pub start_velocity_mps: f64,
    /// Ending linear speed (m/s). Usually 0.
    pub end_velocity_mps: f64,
    /// Optional cap on the field-relative travel-direction rate (rad/s).
    /// Curvature gives `speed <= max_steer_rate / |curvature|`; interpolated
    /// velocity intervals also obey the rate bound. Individual module azimuths
    /// under simultaneous chassis rotation require a separate kinematic model.
    ///
    /// `0.0` or non-finite disables the cap (the default).
    pub max_steer_rate_radps: f64,
    /// Mecanum wheel limits; `None` for swerve and differential drives,
    /// whose profiles never read it.
    pub mecanum: Option<MecanumLimits>,
    /// The acceleration the drive motors give at each speed, which lowers
    /// `max_acceleration_mps2` where a profile speeds up; `None` where the
    /// configuration has no motor model.
    pub drive: Option<DriveAcceleration>,
}

/// The acceleration (m/s^2) a drivetrain's motors give the robot at a speed,
/// from their current limit, back EMF and losses
/// ([`crate::drive_model::derive`]):
/// `min(rest - current_slope v, voltage_slope (top - v))`, never below 0.
///
/// Below the speed where the motor's back EMF meets its current limit, the
/// current limit bounds the torque and the loss, growing with speed, takes a
/// rising share of it. Above that speed the voltage left after back EMF
/// bounds the current, which reaches the loss, and the acceleration zero, at
/// the drive's measured 12 V speed `top`. Braking is not bounded by it: back
/// EMF and the loss both help a robot slow down, so a profile slows within
/// its scalar limit.
///
/// A supply current limit ([`SupplyLimit`]) lowers the current-limited line
/// where the battery-side current it allows holds less motor current than
/// the stator limit, which happens more the faster the motor turns.
///
/// A curve measured on the robot ([`MeasuredAcceleration`], from the
/// calibration's translation routine) takes the terms' place where
/// `measured` holds one. It was measured under every limit the motor
/// controllers apply, the supply limit among them.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DriveAcceleration {
    /// Acceleration from standstill (m/s^2), before grip and any stated limit.
    pub rest_mps2: f64,
    /// Acceleration the current-limited line loses per m/s (1/s).
    pub current_slope: f64,
    /// Acceleration per m/s of headroom under `top_mps` (1/s).
    pub voltage_slope: f64,
    /// The drive's 12 V speed (m/s), where the acceleration reaches zero.
    pub top_mps: f64,
    /// The supply current limit's share of the current-limited line, or
    /// `None` where the motors have none.
    pub supply: Option<SupplyLimit>,
    /// The acceleration measured at each speed, read in place of the terms.
    pub measured: Option<MeasuredAcceleration>,
}

/// What a supply (battery-side) current limit leaves of a drive's motor
/// current at each wheel speed.
///
/// A motor controller draws from the bus about the power its motor takes,
/// `I_supply V_bus = I (I R + e v)` for motor current `I`, winding
/// resistance `R` and back EMF `e v` at wheel speed `v`. A supply limit
/// `I_supply` therefore allows the motor current
/// `I(v) = 2 P / (e v + sqrt((e v)^2 + 4 R P))` with `P = I_supply V_bus`,
/// the positive root of `R I^2 + e v I - P = 0`. It falls as the speed
/// rises, so the limit costs nothing near rest and more and more torque at
/// speed. The bus is the drive model's nominal 12 V.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SupplyLimit {
    /// Acceleration (m/s^2) per amp of each drive motor's current.
    pub per_amp_mps2: f64,
    /// Each motor's current on the current-limited line (A): the stator
    /// limit, at most the motor's stall current.
    pub stator_a: f64,
    /// The supply limit times the 12 V bus (W), `P`.
    pub supply_w: f64,
    /// Winding resistance `R` (ohm).
    pub resistance_ohm: f64,
    /// Back EMF per m/s of wheel speed, `e` (V s/m).
    pub emf_v_per_mps: f64,
}

impl SupplyLimit {
    /// The motor current (A) the supply limit allows at wheel speed `v`.
    #[inline]
    pub fn current_at(&self, v: f64) -> f64 {
        let emf = self.emf_v_per_mps * v.max(0.0);
        let power = self.supply_w;
        2.0 * power / (emf + (emf * emf + 4.0 * self.resistance_ohm * power).sqrt())
    }

    /// The acceleration (m/s^2, zero or negative) the supply limit takes
    /// off the current-limited line at wheel speed `v`.
    #[inline]
    pub fn shortfall_mps2(&self, v: f64) -> f64 {
        self.per_amp_mps2 * (self.current_at(v) - self.stator_a).min(0.0)
    }

    /// The terms as bits.
    fn identity(&self) -> [u64; 5] {
        [
            self.per_amp_mps2,
            self.stator_a,
            self.supply_w,
            self.resistance_ohm,
            self.emf_v_per_mps,
        ]
        .map(f64::to_bits)
    }

    /// Whether every term is a finite number, the power and resistance
    /// positive and the rest at least 0.
    pub fn is_valid(&self) -> bool {
        [
            self.per_amp_mps2,
            self.stator_a,
            self.supply_w,
            self.resistance_ohm,
            self.emf_v_per_mps,
        ]
        .iter()
        .all(|v| v.is_finite() && *v >= 0.0)
            && self.supply_w > 0.0
            && self.resistance_ohm > 0.0
    }
}

impl DriveAcceleration {
    /// The curve measured on the robot through `points`, `[speed (m/s),
    /// acceleration (m/s^2)]`. Its terms are the straight line from the
    /// acceleration at rest to zero at the fastest point, which [`at`]
    /// does not read. None without a positive acceleration.
    ///
    /// [`at`]: DriveAcceleration::at
    pub fn measured(points: &[[f64; 2]]) -> Option<Self> {
        let curve = MeasuredAcceleration::new(points)?;
        let rest_mps2 = curve.at(0.0);
        let top_mps = curve.top_mps();
        let drive = Self {
            rest_mps2,
            current_slope: 0.0,
            voltage_slope: rest_mps2 / top_mps,
            top_mps,
            supply: None,
            measured: Some(curve),
        };
        drive.is_valid().then_some(drive)
    }

    /// The model's curve with every acceleration multiplied by `share`,
    /// the same top speed.
    pub fn scaled(&self, share: f64) -> Self {
        Self {
            rest_mps2: self.rest_mps2 * share,
            current_slope: self.current_slope * share,
            voltage_slope: self.voltage_slope * share,
            top_mps: self.top_mps,
            supply: self.supply.map(|supply| SupplyLimit {
                per_amp_mps2: supply.per_amp_mps2 * share,
                ..supply
            }),
            measured: self.measured.map(|curve| curve.scaled(share)),
        }
    }

    /// The acceleration at speed `v` (m/s^2).
    #[inline]
    pub fn at(&self, v: f64) -> f64 {
        if let Some(curve) = &self.measured {
            return curve.at(v);
        }
        let mut current = self.rest_mps2 - self.current_slope * v;
        if let Some(supply) = &self.supply {
            current += supply.shortfall_mps2(v);
        }
        current
            .min(self.voltage_slope * (self.top_mps - v))
            .max(0.0)
    }

    /// A curve's identity for plan and profile reuse, as bits: its four
    /// terms, whether it has a supply limit and that limit's five terms, and
    /// a measured curve's point count and points. The presence and the count
    /// keep one curve's words from being read as another's.
    pub fn identity(&self) -> Vec<u64> {
        let mut bits = [
            self.rest_mps2,
            self.current_slope,
            self.voltage_slope,
            self.top_mps,
        ]
        .map(f64::to_bits)
        .to_vec();
        match &self.supply {
            None => bits.push(0),
            Some(supply) => {
                bits.push(1);
                bits.extend(supply.identity());
            }
        }
        let points = self
            .measured
            .as_ref()
            .map_or(&[][..], |curve| curve.points());
        bits.push(points.len() as u64);
        for point in points {
            bits.extend([point[0].to_bits(), point[1].to_bits()]);
        }
        bits
    }

    /// The acceleration a step of length `ds` from speed `v` may take within
    /// `limit` and the curve: the curve at the speed the step would reach
    /// under the curve at `v`. The curve falls with speed, so that end of the
    /// step bounds every speed the step passes through.
    #[inline]
    pub fn step_budget(&self, limit: f64, v: f64, ds: f64) -> f64 {
        let start = limit.min(self.at(v));
        let reach = (v * v + 2.0 * start * ds).sqrt();
        limit.min(self.at(reach))
    }

    /// Whether every term is a finite number and the curve gives a positive
    /// acceleration from rest below a positive top speed.
    pub fn is_valid(&self) -> bool {
        [
            self.rest_mps2,
            self.current_slope,
            self.voltage_slope,
            self.top_mps,
        ]
        .iter()
        .all(|v| v.is_finite() && *v >= 0.0)
            && self.rest_mps2 > 0.0
            && self.voltage_slope > 0.0
            && self.top_mps > 0.0
            && self.supply.as_ref().map_or(true, SupplyLimit::is_valid)
    }
}

/// The acceleration (m/s^2) a drivetrain reached at each speed, measured on
/// the robot: linear between points, the slowest point's below them and the
/// fastest point's beyond them. The acceleration never rises with speed,
/// which [`DriveAcceleration::step_budget`] relies on: a point above a
/// slower one is lowered to it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MeasuredAcceleration {
    points: [[f64; 2]; MeasuredAcceleration::CAPACITY],
    len: usize,
}

impl MeasuredAcceleration {
    /// The most points a curve keeps; a longer curve keeps evenly spaced ones
    /// and its fastest.
    pub const CAPACITY: usize = 16;

    /// The curve through `points`, `[speed, acceleration]`, keeping those
    /// with a finite speed and acceleration of zero or more; None where no
    /// point has a positive acceleration.
    pub fn new(points: &[[f64; 2]]) -> Option<Self> {
        let mut kept: Vec<[f64; 2]> = points
            .iter()
            .copied()
            .filter(|p| p[0].is_finite() && p[0] >= 0.0 && p[1].is_finite() && p[1] >= 0.0)
            .collect();
        kept.sort_by(|a, b| a[0].total_cmp(&b[0]));
        kept.dedup_by(|b, a| b[0] == a[0]);
        if !kept.first().is_some_and(|p| p[1] > 0.0) {
            return None;
        }
        for i in 1..kept.len() {
            kept[i][1] = kept[i][1].min(kept[i - 1][1]);
        }
        if kept.len() > Self::CAPACITY {
            let last = kept.len() - 1;
            kept = (0..Self::CAPACITY)
                .map(|i| kept[i * last / (Self::CAPACITY - 1)])
                .collect();
        }
        let mut curve = Self {
            points: [[0.0; 2]; Self::CAPACITY],
            len: kept.len(),
        };
        curve.points[..kept.len()].copy_from_slice(&kept);
        Some(curve)
    }

    pub fn points(&self) -> &[[f64; 2]] {
        &self.points[..self.len]
    }

    /// The acceleration at speed `v`.
    pub fn at(&self, v: f64) -> f64 {
        let p = self.points();
        let v = v.abs();
        if v <= p[0][0] {
            return p[0][1];
        }
        let Some(i) = p.windows(2).position(|w| v <= w[1][0]) else {
            return p[p.len() - 1][1];
        };
        let (a, b) = (p[i], p[i + 1]);
        a[1] + (v - a[0]) / (b[0] - a[0]) * (b[1] - a[1])
    }

    /// The fastest point's speed, or 1 m/s for a curve measured at rest only.
    pub fn top_mps(&self) -> f64 {
        let top = self.points()[self.len - 1][0];
        if top > 0.0 {
            top
        } else {
            1.0
        }
    }

    fn scaled(&self, share: f64) -> Self {
        let mut out = *self;
        for point in &mut out.points[..out.len] {
            point[1] *= share;
        }
        out
    }
}

/// How a mecanum drivetrain shares its wheel speed between driving and
/// turning, robot-relative.
///
/// WPILib's `MecanumDriveKinematics` gives each wheel `vx +- vy +- k * omega`
/// for a robot-relative chassis speed `(vx, vy, omega)`, where `k` is the
/// wheel's `|x| + |y|` offset from the robot's center. The rollers slip when
/// strafing, so a sideways speed `vy` takes `vy / e` of wheel speed for a
/// strafe efficiency `e`. The fastest wheel therefore runs at
/// `|vx| + |vy| / e + k * |omega|`, which must stay within the speed the
/// robot reaches driving straight forward (`max_velocity_mps`). Driving at an
/// angle `theta` from the robot's forward axis costs
/// `|cos(theta)| + |sin(theta)| / e` of wheel speed per unit of chassis
/// speed: 1 forward, `1 / e` sideways and `sqrt(2)` on a diagonal with
/// `e = 1`. The wheels' acceleration limit is shared the same way, so the
/// configured acceleration holds driving forward and shrinks by the same
/// factor in other directions.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MecanumLimits {
    /// Sideways speed delivered per unit of wheel speed, relative to
    /// forward driving, in `(0, 1]`.
    pub strafe_efficiency: f64,
    /// The largest `|x| + |y|` wheel offset from the robot's center (m):
    /// the wheel speed one radian per second of turning takes.
    pub turn_radius_m: f64,
    /// Whether a host may supply a reactive heading while driving.
    pub reactive_heading: bool,
    /// Fraction of wheel speed and acceleration held for battery sag and roller slip.
    pub margin: f64,
}

#[cfg(test)]
thread_local! {
    pub(crate) static MECANUM_LIMIT_CALLS: std::cell::Cell<usize> = const { std::cell::Cell::new(0) };
}

impl MecanumLimits {
    /// Angular request limits before uniform wheel desaturation of the complete command.
    pub fn aim_request_limit(
        self,
        max_velocity_mps: f64,
        max_acceleration_mps2: f64,
    ) -> crate::aim::TurnLimit {
        if self.turn_radius_m <= 0.0 {
            return crate::aim::TurnLimit {
                rate_rad_s: f64::INFINITY,
                acceleration_rad_s2: f64::INFINITY,
            };
        }
        crate::aim::TurnLimit {
            rate_rad_s: max_velocity_mps / self.turn_radius_m,
            acceleration_rad_s2: max_acceleration_mps2 / self.turn_radius_m,
        }
    }

    /// Uniform speed scale over the follower's next five loops at the commanded turn rate.
    #[allow(clippy::too_many_arguments)]
    pub fn command_scale_ahead(
        self,
        heading: f64,
        omega: f64,
        now: f64,
        latency: f64,
        max_speed: f64,
        max_acceleration: f64,
        reference: impl Fn(f64) -> TrajectoryState,
    ) -> f64 {
        let mut scale = 1.0_f64;
        let mut previous: Option<[f64; 4]> = None;
        for index in 0..=AIM_LIMIT_LOOKAHEAD_LOOPS {
            let elapsed = index as f64 * AIM_LOOP_S + latency.max(0.0);
            let velocity = reference(now + elapsed).velocity;
            let (sine, cosine) = (heading + omega * elapsed).sin_cos_p();
            let wheels = self.wheel_speeds(crate::follower::ChassisSpeeds {
                vx_mps: cosine * velocity.dx_m + sine * velocity.dy_m,
                vy_mps: -sine * velocity.dx_m + cosine * velocity.dy_m,
                omega_rad_ps: omega,
            });
            let load = wheels.into_iter().map(f64::abs).fold(0.0_f64, f64::max);
            if load > 0.0 {
                scale = scale.min(max_speed / load);
            }
            if let Some(before) = previous {
                let acceleration = wheels
                    .into_iter()
                    .zip(before)
                    .map(|(a, b)| (a - b).abs() / AIM_LOOP_S)
                    .fold(0.0_f64, f64::max);
                if acceleration > 0.0 {
                    scale = scale.min(max_acceleration / acceleration);
                }
            }
            previous = Some(wheels);
        }
        scale
    }
    /// Robot-relative wheel velocities, ordered front left, front right, back left, back right.
    pub fn wheel_speeds(self, command: crate::follower::ChassisSpeeds) -> [f64; 4] {
        let forward = command.vx_mps;
        let left = command.vy_mps / self.strafe_efficiency;
        let turn = self.turn_radius_m * command.omega_rad_ps;
        [
            forward - left - turn,
            forward + left + turn,
            forward + left - turn,
            forward - left + turn,
        ]
    }

    /// Scale all chassis components by one factor within the wheel speed and step limits.
    pub fn limit_command(
        self,
        command: crate::follower::ChassisSpeeds,
        previous: crate::follower::ChassisSpeeds,
        dt: f64,
        max_speed: f64,
        max_acceleration: f64,
    ) -> crate::follower::ChassisSpeeds {
        #[cfg(test)]
        MECANUM_LIMIT_CALLS.with(|calls| calls.set(calls.get() + 1));
        let wheels = self.wheel_speeds(command);
        let before = self.wheel_speeds(previous);
        let speed = max_speed;
        let step = max_acceleration * dt.max(0.0);
        let mut low = 0.0_f64;
        let mut high = 1.0_f64;
        for (wheel, last) in wheels.into_iter().zip(before) {
            if wheel.abs() > 1e-12 {
                high = high.min(speed / wheel.abs());
                let a = (last - step) / wheel;
                let b = (last + step) / wheel;
                low = low.max(a.min(b));
                high = high.min(a.max(b));
            } else if last.abs() > step {
                high = -1.0;
            }
        }
        if high >= low {
            let scale = high.clamp(0.0, 1.0);
            return crate::follower::ChassisSpeeds {
                vx_mps: command.vx_mps * scale,
                vy_mps: command.vy_mps * scale,
                omega_rad_ps: command.omega_rad_ps * scale,
            };
        }
        // A discontinuous request can put its entire ray outside the wheel-step box.
        // Slew the whole chassis vector toward the speed-feasible request in that case.
        let load = wheels.into_iter().map(f64::abs).fold(0.0_f64, f64::max);
        let scale = if load > speed { speed / load } else { 1.0 };
        let change = wheels
            .into_iter()
            .zip(before)
            .map(|(wheel, last)| (wheel * scale - last).abs())
            .fold(0.0_f64, f64::max);
        let slew = if change > step { step / change } else { 1.0 };
        crate::follower::ChassisSpeeds {
            vx_mps: previous.vx_mps + slew * (scale * command.vx_mps - previous.vx_mps),
            vy_mps: previous.vy_mps + slew * (scale * command.vy_mps - previous.vy_mps),
            omega_rad_ps: previous.omega_rad_ps
                + slew * (scale * command.omega_rad_ps - previous.omega_rad_ps),
        }
    }
    /// wheel speed per unit of chassis speed driving at `angle_rad` from the
    /// robot's forward axis
    pub fn direction_cost(self, angle_rad: f64) -> f64 {
        let (sine, cosine) = angle_rad.sin_cos_p();
        cosine.abs() + sine.abs() / self.strafe_efficiency
    }

    /// The turn radius of wheels that sit within a robot's outline: the
    /// largest `|x| + |y|` over its `vertices` (robot frame), which bounds
    /// that of any point inside a convex outline, or `sqrt(2)` times
    /// `robot_radius_m` without an outline, the most a point inside that
    /// circle has.
    pub fn outline_turn_radius(vertices: &[Point2d], robot_radius_m: f64) -> f64 {
        if vertices.is_empty() {
            return robot_radius_m * std::f64::consts::SQRT_2;
        }
        vertices
            .iter()
            .map(|vertex| vertex.x_m.abs() + vertex.y_m.abs())
            .fold(0.0, f64::max)
    }

    /// These limits with a strafe efficiency outside `(0, 1]` read as 1 and
    /// a turn radius that is negative or not finite as 0.
    pub(crate) fn sanitized(self) -> Self {
        MecanumLimits {
            margin: if self.margin.is_finite() && (0.0..1.0).contains(&self.margin) {
                self.margin
            } else {
                0.0
            },
            strafe_efficiency: if self.strafe_efficiency.is_finite() && self.strafe_efficiency > 0.0
            {
                self.strafe_efficiency.min(1.0)
            } else {
                1.0
            },
            turn_radius_m: if self.turn_radius_m.is_finite() {
                self.turn_radius_m.max(0.0)
            } else {
                0.0
            },
            ..self
        }
    }

    /// The fastest the robot can turn in place (rad/s): the speed limit over
    /// the turn radius, with every wheel at its limit. Infinite for a turn
    /// radius that is zero or not a number.
    pub fn turn_rate_limit(self, constraints: TrajectoryConstraints) -> f64 {
        let rate =
            constraints.max_velocity_mps * (1.0 - self.sanitized().margin) / self.turn_radius_m;
        if self.turn_radius_m > 0.0 && rate.is_finite() && rate > 0.0 {
            rate
        } else {
            f64::INFINITY
        }
    }
}

/// How many control loops ahead an aim's turn limit reads the plan.
pub const AIM_LIMIT_LOOKAHEAD_LOOPS: usize = 5;

/// The control loop an aim's turn limit covers (s): one 20 ms robot loop.
pub const AIM_LOOP_S: f64 = 0.02;

/// Default cornering limit shared with the language bindings (m/s²).
/// Configured robots derive their grip limit from wheel friction and gravity.
pub(crate) const DEFAULT_CENTRIPETAL_MPS2: f64 = 8.1;

/// below this linear speed (m/s) the path's travel direction is ill-defined
/// (`atan2` of a ~zero velocity vector collapses to field +X), so `face_travel`
/// heading holds the last well-defined direction instead of snapping. Matches
/// the threshold of the pre-rotation `heading_from_velocity` guard.
const MIN_TRAVEL_SPEED_MPS: f64 = 0.1;

/// Below this linear speed (m/s) a plan stands while its heading turns
/// ([`Trajectory::heading_is_the_routes_over`]). A leg facing its travel
/// that turns through a corner of its path in place crosses it at 0.0014
/// to 0.004 m/s on the ten-leg autos of `leg_plan_time.rs`; a corner
/// taken at 0.02 m/s and above is one another start turn has spread
/// along the path (3 of 40,000 seeded legs, 2026-11-14).
const STANDING_SPEED_MPS: f64 = 0.01;

impl TrajectoryConstraints {
    /// a reasonable default for a Kraken-swerve FRC robot. The centripetal
    /// limit is [`DEFAULT_CENTRIPETAL_MPS2`] (friction-limited cornering).
    /// must stay byte-identical to every wrapper's `defaults` (conformance
    /// parity).
    pub fn defaults() -> Self {
        Self {
            max_velocity_mps: 5.0,
            max_acceleration_mps2: 6.0,
            max_centripetal_mps2: DEFAULT_CENTRIPETAL_MPS2,
            start_velocity_mps: 0.0,
            end_velocity_mps: 0.0,
            max_steer_rate_radps: 0.0,
            mecanum: None,
            drive: None,
        }
    }
}

/// The time, clearance and obstacle index of an entry the contact check
/// found ([`crate::contact_sweep::Entry`]).
pub(crate) type KeptEntry = (f64, f64, usize);

/// What the contact check made of a trajectory a cache keeps
/// ([`Trajectory::contact_kept`]), each under the key of what it read of the
/// plan: its verdict, the time, clearance and obstacle index of the entry it
/// found, if any; and, for one that enters something, the trajectory with
/// its turns moved where they keep out, if any.
#[derive(Default)]
pub(crate) struct ContactKept {
    pub(crate) verdict: std::sync::OnceLock<(u128, Option<KeptEntry>)>,
    pub(crate) turned: std::sync::OnceLock<(u128, Option<Trajectory>)>,
}

/// a time-parametrized trajectory. Built once, sampled many times (every
/// 20ms by the follower during execution).
///
/// Internally, stores a dense array of samples, position, velocity,
/// acceleration, arc length, time, and returns interpolated values for
/// queries at arbitrary t.
#[derive(Clone)]
pub struct Trajectory {
    /// dense samples, ordered by increasing time.
    samples: Vec<TrajectorySample>,
    /// stationary prefix samples before the original spline grid.
    spline_prefix_samples: usize,
    /// Original spline-grid indices after inserting interior heading events.
    /// Empty when the sample grid is unchanged.
    spline_sample_indices: Vec<usize>,
    /// total duration in seconds (= samples.last().time_s).
    duration_s: f64,
    /// the chassis max linear speed (m/s) this trajectory was built under
    /// (`TrajectoryConstraints.max_velocity_mps` ≈ the drivetrain ceiling). A
    /// follower clamps its commanded speed to this so unbounded PID catch-up can't
    /// command faster than the robot can drive.
    max_velocity_mps: f64,
    /// retained internally so dynamics-complete artifact repair uses the exact authored bound.
    max_acceleration_mps2: f64,
    /// Continuous heading interpolation when angular acceleration is bounded.
    angular_profile: Option<AngularProfile>,
    /// Bounding boxes of consecutive sample chunks past the stationary prefix,
    /// built on the first nearest-point query. Every method that moves or
    /// inserts samples resets it.
    foot_chunks: std::sync::OnceLock<Vec<FootChunk>>,
    /// Where a trajectory a cache keeps holds what the contact check made of
    /// its samples ([`crate::contact_sweep::first_entry`]), shared with every
    /// clone made since ([`Self::share_contact_kept`]), so a plan the cache
    /// serves again is not checked again. Every method that changes a sample,
    /// a heading or the clock drops it ([`Self::forget_reads`]).
    contact_kept: std::sync::OnceLock<std::sync::Arc<ContactKept>>,
    pub(crate) narrow_turn_warning: Option<NarrowTurnWarning>,
    /// A `.cross()` crossing this plan leaves out because it found none
    /// through it.
    pub(crate) dropped_crossing: Option<crate::traversal::notice::DroppedCrossing>,
}

/// The plan's own fields. `dropped_crossing` is a console note about how the
/// plan was asked for and is left out, so this text, which stored plan
/// digests fold, depends on the plan alone.
impl std::fmt::Debug for Trajectory {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Trajectory")
            .field("samples", &self.samples)
            .field("spline_prefix_samples", &self.spline_prefix_samples)
            .field("spline_sample_indices", &self.spline_sample_indices)
            .field("duration_s", &self.duration_s)
            .field("max_velocity_mps", &self.max_velocity_mps)
            .field("max_acceleration_mps2", &self.max_acceleration_mps2)
            .field("angular_profile", &self.angular_profile)
            .field("foot_chunks", &self.foot_chunks)
            .field("narrow_turn_warning", &self.narrow_turn_warning)
            .finish()
    }
}

/// Where a plan onto a line starts when no connector leads it there
/// ([`Trajectory::rejoin_line`]): the robot's speed along the line, its
/// heading and its turn rate.
#[derive(Debug, Clone, Copy)]
pub(crate) struct RejoinStart {
    pub speed_mps: f64,
    pub heading_rad: f64,
    pub angular_rate_rad_s: f64,
}

/// A plan back onto a line ([`Trajectory::rejoin_line`]).
pub(crate) struct Rejoined {
    pub trajectory: Trajectory,
    /// the connector's length, where the line begins on the plan
    pub connector_m: f64,
    /// when a heading the connector and line did not plan ends: the time
    /// the cubic joining them meets the line. `None` when every heading is
    /// one of theirs.
    pub turned_until_s: Option<f64>,
}

/// How far (rad) a bounded face-travel heading may lead or trail the travel
/// heading to spread a bend's turn-rate change instead of slowing the route:
/// ten degrees, a heading error a holonomic robot carries through a bend.
const FACE_TRAVEL_LEAD_RAD: f64 = 10.0 * std::f64::consts::PI / 180.0;

thread_local! {
    /// Whether a bounded face-travel heading built on this thread may turn
    /// onto its travel as it drives ([`Trajectory::start_turn_catch`]),
    /// lagging the travel heading through its start turn. Off within a
    /// [`StartTurnAtRest`] scope.
    static START_TURN_LAGS: std::cell::Cell<bool> = const { std::cell::Cell::new(true) };
}

/// A scope within which bounded face-travel headings built on this thread
/// make their start turn before the leg drives on: a leg that starts at
/// rest turns in place first, by the time-optimal rest-to-rest turn, and
/// one that starts moving makes the turn over its first samples, slowed for
/// it ([`Trajectory::retime_face_travel`]), or slows whole where that would
/// take the speed it carries in. The plan then sweeps its
/// outline through the start turn where it starts, and from there faces its
/// travel within [`FACE_TRAVEL_LEAD_RAD`], as a route planned for the
/// outline facing its travel assumes.
pub(crate) struct StartTurnAtRest(bool);

impl StartTurnAtRest {
    pub(crate) fn begin() -> Self {
        StartTurnAtRest(START_TURN_LAGS.with(|lags| lags.replace(false)))
    }
}

/// Whether bounded face-travel headings built on this thread may lag their
/// start turn: false within a [`StartTurnAtRest`] scope.
pub(crate) fn start_turn_lags() -> bool {
    START_TURN_LAGS.with(std::cell::Cell::get)
}

impl Drop for StartTurnAtRest {
    fn drop(&mut self) {
        START_TURN_LAGS.with(|lags| lags.set(self.0));
    }
}

/// A bounded heading profile's anchors, `(time, heading)`, and whether the
/// headings are unwrapped ([`Trajectory::face_travel_anchors`]).
type FaceTravelAnchors = (Vec<(f64, f64)>, bool);

/// A spacing's slowdown, its anchors and the profile through them
/// ([`Trajectory::face_travel_anchors`]).
type FittedAnchors = (f64, Vec<(f64, f64)>, AngularProfile);

/// Spans breaking an angular cap that [`Trajectory::spread_corners`] tries
/// to spread in one profile.
const SPREAD_CORNER_SPANS: usize = 32;

/// The most anchors [`Trajectory::spread_corners`] leaves out on each side
/// of one span.
const SPREAD_CORNER_WIDTH: usize = 64;

/// Rounds of local slowdown a bounded face-travel leg takes before what its
/// heading still needs slows the whole leg ([`Trajectory::retime_face_travel`]).
const FACE_TRAVEL_RETIME_ROUNDS: usize = 4;

/// Samples per [`FootChunk`]: small enough that a box lower bound prunes most
/// of a route, large enough that the box pass is a small fraction of a scan.
const FOOT_CHUNK_SAMPLES: usize = 16;

/// Axis-aligned bounds of one run of `FOOT_CHUNK_SAMPLES` sample positions.
#[derive(Debug, Clone, Copy)]
struct FootChunk {
    min_x: f64,
    min_y: f64,
    max_x: f64,
    max_y: f64,
}

impl FootChunk {
    /// A lower bound on the squared distance from `(x, y)` to any position in
    /// the chunk, computed so that it never exceeds a sample's own
    /// `dx * dx + dy * dy`: rounded subtraction and squaring are monotonic.
    fn lower_bound_d2(&self, x: f64, y: f64) -> f64 {
        let dx = if x < self.min_x {
            self.min_x - x
        } else if x > self.max_x {
            x - self.max_x
        } else {
            0.0
        };
        let dy = if y < self.min_y {
            self.min_y - y
        } else if y > self.max_y {
            y - self.max_y
        } else {
            0.0
        };
        dx * dx + dy * dy
    }
}

/// an internal sample point storing everything needed to interpolate.
#[derive(Debug, Clone, Copy)]
pub(crate) struct TrajectorySample {
    pub(crate) time_s: f64,
    pub(crate) arc_length_m: f64,
    pub(crate) position: Point2d,
    pub(crate) velocity: Vector2d,
    pub(crate) acceleration: Vector2d,
    pub(crate) target_heading_rad: f64,
}

#[derive(Clone, Copy)]
pub(crate) enum PointSpeedCaps<'a> {
    Positions(&'a [(Point2d, f64)]),
    Knots {
        points: &'a [(usize, f64)],
        intervals: &'a [(usize, usize, f64)],
    },
}

impl PointSpeedCaps<'_> {
    /// the sample index of each knot of `spline` under `sampling`, for caps
    /// that name knots; empty for caps that name positions, which read none
    fn knot_indices(&self, spline: &Spline, sampling: Sampling) -> Vec<usize> {
        match self {
            PointSpeedCaps::Positions(_) => Vec::new(),
            PointSpeedCaps::Knots { .. } => sampling.knot_indices(spline),
        }
    }
}

// Construction

/// A duration bound's grid and reachability speeds, consumed by its full profile.
pub(crate) struct ProfileBound {
    samples: Vec<SpatialSample>,
    speeds: Vec<f64>,
    pub(crate) duration_s: f64,
}

/// A mecanum drivetrain's limits on a sample grid, read from an earlier
/// profile of the same grid ([`Trajectory::build_profiled_prepared`]).
pub(crate) struct MecanumPass {
    /// each sample's speed cap (m/s): the speed at which the fastest wheel
    /// reaches the limit, driving in the sample's direction relative to the
    /// robot and turning at the earlier profile's turn per meter
    ceiling: Vec<f64>,
    /// each sample's share of the acceleration limit, the inverse of its
    /// direction's wheel-speed cost ([`MecanumLimits::direction_cost`])
    acceleration_scale: Vec<f64>,
    acceleration_bounds: Vec<aims::AccelerationBound>,
}

/// How many times a mecanum profile slows the stretches its certification
/// still reads a load on before the certification slows it whole.
const MECANUM_REFINE_ROUNDS: usize = 3;

impl MecanumPass {
    /// Lower the caps and acceleration scales wherever `profiled`, the
    /// profile these caps made of `samples`, overloads a wheel: each sample
    /// within an overloaded piece of the path, or next to one, is capped at
    /// its own speed over the piece's slowdown, and its acceleration scale is
    /// divided by the slowdown's square. Returns whether anything changed;
    /// nothing does once every load fits or the certification cannot read
    /// the trajectory.
    fn tighten(
        &mut self,
        profiled: &Trajectory,
        samples: &[SpatialSample],
        limits: WheelLimits,
    ) -> bool {
        let mut overloads: Vec<(f64, f64, f64)> = Vec::new();
        let read = profiled.visit_loads(limits, |start_s, end_s, load| {
            let slowdown = load.slowdown().max(
                profiled
                    .angular_profile
                    .as_ref()
                    .map_or(1.0, |profile| profile.interval_scale(start_s, end_s)),
            );
            if slowdown > mecanum::LOAD_TOLERANCE {
                overloads.push((profiled.arc_at(start_s), profiled.arc_at(end_s), slowdown));
            }
        });
        if read.is_err() || overloads.is_empty() {
            return false;
        }
        // Apply a piece's slowdown to each spatial node's own speed. A short
        // piece beside a stop has little speed without constraining the
        // preceding node to that same speed over its whole interval.
        let mut needed = vec![1.0_f64; samples.len()];
        for (from_m, to_m, slowdown) in overloads {
            let first = samples
                .partition_point(|sample| sample.arc_length_m < from_m)
                .saturating_sub(1);
            let last = samples
                .partition_point(|sample| sample.arc_length_m <= to_m)
                .min(samples.len() - 1);
            for factor in &mut needed[first..=last] {
                *factor = factor.max(slowdown * 1.01);
            }
        }
        for (i, factor) in needed.into_iter().enumerate() {
            if factor > 1.0 {
                let fraction = samples[i].arc_length_m / profiled.arc_length_m();
                let speed = profiled
                    .sample(profiled.time_at_distance_fraction(fraction))
                    .velocity
                    .magnitude();
                self.ceiling[i] = self.ceiling[i].min(speed / factor);
                self.acceleration_scale[i] /= factor * factor;
            }
        }
        true
    }

    /// The caps and scales for `samples`, the grid `first` was profiled
    /// on, or `None` when `first` covers no distance or the speed limit is
    /// not a positive number.
    fn of(
        first: &Trajectory,
        samples: &[SpatialSample],
        max_velocity_mps: f64,
        mecanum: MecanumLimits,
    ) -> Option<Self> {
        if samples.len() < 2
            || first.arc_length_m() <= 1e-9
            || !max_velocity_mps.is_finite()
            || max_velocity_mps <= 0.0
        {
            return None;
        }
        let mecanum = mecanum.sanitized();
        let headings: Vec<f64> = samples
            .iter()
            .map(|sample| first.heading_at_arc(sample.arc_length_m))
            .collect();
        // the turn per meter over each interval between samples
        let turns: Vec<f64> = samples
            .windows(2)
            .zip(headings.windows(2))
            .map(|(points, headings)| {
                let distance = points[1].arc_length_m - points[0].arc_length_m;
                if distance > 1e-9 {
                    wrap_pi(headings[1] - headings[0]).abs() / distance
                } else {
                    0.0
                }
            })
            .collect();
        let mut ceiling = Vec::with_capacity(samples.len());
        let mut acceleration_scale = Vec::with_capacity(samples.len());
        for (i, (sample, heading)) in samples.iter().zip(&headings).enumerate() {
            let cost = if sample.unit.dx_m == 0.0 && sample.unit.dy_m == 0.0 {
                1.0
            } else {
                mecanum.direction_cost(sample.unit.dy_m.atan2_p(sample.unit.dx_m) - heading)
            };
            let turn = turns
                .get(i.wrapping_sub(1))
                .copied()
                .unwrap_or(0.0)
                .max(turns.get(i).copied().unwrap_or(0.0));
            ceiling.push(max_velocity_mps / (cost + mecanum.turn_radius_m * turn));
            acceleration_scale.push(1.0 / cost);
        }
        Some(Self {
            ceiling,
            acceleration_scale,
            acceleration_bounds: Vec::new(),
        })
    }
}

impl Trajectory {
    /// Whether this plan left out crossings its leg asked for, because no
    /// route through them was found.
    pub fn left_out_crossings(&self) -> bool {
        self.dropped_crossing.is_some()
    }

    /// A trajectory that replays recorded reference states, each
    /// `[t_s, x_m, y_m, heading_rad, vx_mps, vy_mps]` with times rising from
    /// 0, under a `max_velocity_mps` speed ceiling. Arc length accumulates
    /// the straight steps between positions and acceleration is the velocity
    /// change to the next state. None when there are no states, a value is
    /// not finite, or a time does not rise.
    pub(crate) fn from_recorded(states: &[[f64; 6]], max_velocity_mps: f64) -> Option<Self> {
        if states.is_empty()
            || !max_velocity_mps.is_finite()
            || states.iter().flatten().any(|v| !v.is_finite())
            || states.windows(2).any(|w| w[1][0] <= w[0][0])
        {
            return None;
        }
        let mut samples = Vec::with_capacity(states.len());
        let mut arc = 0.0;
        for (i, state) in states.iter().enumerate() {
            if i > 0 {
                let previous = states[i - 1];
                arc += (state[1] - previous[1]).hypot_p(state[2] - previous[2]);
            }
            let acceleration = match states.get(i + 1) {
                Some(next) => Vector2d::new(
                    (next[4] - state[4]) / (next[0] - state[0]),
                    (next[5] - state[5]) / (next[0] - state[0]),
                ),
                None => Vector2d::new(0.0, 0.0),
            };
            samples.push(TrajectorySample {
                time_s: state[0],
                arc_length_m: arc,
                position: Point2d::new(state[1], state[2]),
                velocity: Vector2d::new(state[4], state[5]),
                acceleration,
                target_heading_rad: state[3],
            });
        }
        let duration_s = samples.last().map_or(0.0, |s| s.time_s);
        Some(Self {
            samples,
            spline_prefix_samples: 0,
            spline_sample_indices: Vec::new(),
            duration_s,
            max_velocity_mps,
            max_acceleration_mps2: f64::INFINITY,
            angular_profile: None,
            foot_chunks: std::sync::OnceLock::new(),
            contact_kept: std::sync::OnceLock::new(),
            narrow_turn_warning: None,
            dropped_crossing: None,
        })
    }
    /// Give each sample the heading `heading` returns for it, from its index
    /// and its own heading, for a heading that turns at no limit and so may
    /// turn anywhere between two samples. `None`, the trajectory unchanged,
    /// for a heading carried by a bounded profile.
    pub(crate) fn rewrite_headings(
        &mut self,
        mut heading: impl FnMut(usize, f64) -> f64,
    ) -> Option<()> {
        if self.angular_profile.is_some() {
            return None;
        }
        self.forget_reads();
        for (i, sample) in self.samples.iter_mut().enumerate() {
            sample.target_heading_rad = wrap_pi(heading(i, sample.target_heading_rad));
        }
        Some(())
    }

    /// Align a stopped body before translation while retaining the spline's
    /// sample grid and authored knot times after the stationary interval.
    pub(crate) fn prepend_stationary_heading(
        &mut self,
        start_heading_rad: f64,
        angular_cap_rad_s: f64,
    ) -> Option<f64> {
        self.prepend_stationary_turn(start_heading_rad, 0.0, angular_cap_rad_s)
    }

    /// [`Self::prepend_stationary_heading`] for a stopped body already
    /// turning at `start_rate_rad_s`. `None`, the trajectory unchanged, where
    /// no bounded profile carries the heading and the rate is not zero.
    pub(crate) fn prepend_stationary_turn(
        &mut self,
        start_heading_rad: f64,
        start_rate_rad_s: f64,
        angular_cap_rad_s: f64,
    ) -> Option<f64> {
        self.forget_reads();
        let first = *self.samples.first()?;
        if !first.velocity.magnitude().is_finite()
            || first.velocity.magnitude() > 1e-9
            || !start_heading_rad.is_finite()
            || !start_rate_rad_s.is_finite()
            || !angular_cap_rad_s.is_finite()
            || angular_cap_rad_s <= 0.0
        {
            return None;
        }
        if self.angular_profile.is_some() && self.angular_velocity_at(0.0).abs() > 1e-9 {
            return None;
        }
        let delta = wrap_pi(first.target_heading_rad - start_heading_rad);
        let duration = if let Some(profile) = &mut self.angular_profile {
            profile.prepend(start_heading_rad, start_rate_rad_s, angular_cap_rad_s)
        } else if start_rate_rad_s != 0.0 {
            return None;
        } else {
            delta.abs() / angular_cap_rad_s
        };
        if !duration.is_finite() {
            return None;
        }
        if duration <= 1e-9 {
            return Some(0.0);
        }
        for sample in &mut self.samples {
            sample.time_s += duration;
        }
        self.samples[0].acceleration = Vector2d::new(0.0, 0.0);
        self.samples.insert(
            0,
            TrajectorySample {
                time_s: 0.0,
                target_heading_rad: start_heading_rad,
                velocity: Vector2d::new(0.0, 0.0),
                acceleration: Vector2d::new(0.0, 0.0),
                ..first
            },
        );
        self.spline_prefix_samples += 1;
        self.duration_s += duration;
        Some(duration)
    }

    /// A plan that drives `connector` and then `line` from its arc `s_k`
    /// on: the way back onto a planned line after a disturbance. The line's
    /// stretch from `s_k` is copied whole, a sample interpolated at `s_k`,
    /// its arc moved to follow the connector's and its clock to start where
    /// the connector ends. With no connector the plan starts on the line at
    /// `s_k` at `start`'s speed, heading and turn rate.
    ///
    /// A connector that arrives slower than the line runs at `s_k` gets the
    /// line's speed back at the acceleration `constraints` allow, on the
    /// friction ellipse, and from where it has the line's speed again every
    /// sample keeps the line's speed and its clock moves by one constant.
    /// Lowering speeds this way keeps every braking distance the line was
    /// profiled with.
    ///
    /// Headings follow the connector and then the line. Under an angular
    /// acceleration limit the two heading profiles are joined where they
    /// agree in heading and turn rate; otherwise one cubic leaves the
    /// connector's end and meets the line where it has the line's speed
    /// again or at the line's next span boundary (where a turn ends or a
    /// keyframe falls), whichever the limits allow, and the line's headings
    /// hold from there. A join whose speed comes back only past that
    /// boundary would skip the keyframe there, and is refused. Without an
    /// angular acceleration limit the heading turns from the connector's
    /// end onto the line's within the turn-rate cap, and the join is
    /// refused when it does not get there before the line ends. `None` when the
    /// connector ends off the line or faster than the line there, `s_k` is
    /// not on the line, the plans place headings by distance, or no join
    /// holds.
    pub(crate) fn rejoin_line(
        connector: Option<&Trajectory>,
        start: RejoinStart,
        line: &Trajectory,
        s_k: f64,
        constraints: TrajectoryConstraints,
        heading: &HeadingSpec,
    ) -> Option<Rejoined> {
        use crate::rotation::angular_profile::Meet;
        let samples = &line.samples;
        if samples.len() < 2 || !s_k.is_finite() {
            return None;
        }
        let upper = samples.partition_point(|sample| sample.arc_length_m <= s_k);
        if upper == 0 || upper >= samples.len() {
            return None;
        }
        let (a, b) = (&samples[upper - 1], &samples[upper]);
        let share = (s_k - a.arc_length_m) / (b.arc_length_m - a.arc_length_m);
        let joined = TrajectorySample {
            time_s: a.time_s + share * (b.time_s - a.time_s),
            arc_length_m: s_k,
            position: lerp_point(a.position, b.position, share),
            velocity: lerp_vector(a.velocity, b.velocity, share),
            acceleration: lerp_vector(a.acceleration, b.acceleration, share),
            target_heading_rad: wrap_pi(
                a.target_heading_rad + share * wrap_pi(b.target_heading_rad - a.target_heading_rad),
            ),
        };
        let mut tail: Vec<TrajectorySample> = Vec::with_capacity(samples.len() - upper + 1);
        tail.push(joined);
        tail.extend_from_slice(&samples[upper..]);

        let (head, head_m, head_s, arrival_mps) = match connector {
            Some(connector) => {
                let last = connector.samples.last()?;
                let off = (last.position.x_m - joined.position.x_m)
                    .hypot_p(last.position.y_m - joined.position.y_m);
                let arrival = last.velocity.magnitude();
                if off > 1e-6 || arrival > joined.velocity.magnitude() + 1e-6 {
                    return None;
                }
                (
                    &connector.samples[..connector.samples.len() - 1],
                    last.arc_length_m,
                    last.time_s,
                    arrival,
                )
            }
            None => (&[][..], 0.0, 0.0, start.speed_mps.max(0.0)),
        };

        // the speed back to the line's: forward only, from the arrival
        let line_speed: Vec<f64> = tail.iter().map(|s| s.velocity.magnitude()).collect();
        let mut speed = vec![0.0; tail.len()];
        let mut caught = None;
        speed[0] = arrival_mps.min(line_speed[0]);
        if speed[0] >= line_speed[0] - 1e-9 {
            speed[0] = line_speed[0];
            caught = Some(0);
        }
        let mut i = 1;
        while caught.is_none() && i < tail.len() {
            let ds = tail[i].arc_length_m - tail[i - 1].arc_length_m;
            let curvature = if i + 1 < tail.len() {
                turn_curvature(tail[i - 1].position, tail[i].position, tail[i + 1].position)
            } else {
                0.0
            };
            let mut budget = longitudinal_accel_budget(
                constraints.max_acceleration_mps2,
                constraints.max_centripetal_mps2,
                speed[i - 1],
                curvature,
            );
            if let Some(drive) = constraints.drive {
                budget = drive.step_budget(budget, speed[i - 1], ds.max(0.0));
            }
            let reach = (speed[i - 1] * speed[i - 1] + 2.0 * budget * ds.max(0.0)).sqrt();
            if reach >= line_speed[i] {
                speed[i] = line_speed[i];
                caught = Some(i);
            } else {
                speed[i] = reach;
            }
            i += 1;
        }
        let caught = caught?;
        let mut clock = vec![0.0; tail.len()];
        clock[0] = head_s;
        for i in 1..=caught {
            let ds = tail[i].arc_length_m - tail[i - 1].arc_length_m;
            let mean = speed[i - 1] + speed[i];
            clock[i] = clock[i - 1]
                + if ds > 1e-12 && mean > 1e-9 {
                    2.0 * ds / mean
                } else {
                    tail[i].time_s - tail[i - 1].time_s
                };
        }
        let shift_s = clock[caught] - tail[caught].time_s;
        for i in caught + 1..tail.len() {
            clock[i] = tail[i].time_s + shift_s;
        }
        let mut merged: Vec<TrajectorySample> = Vec::with_capacity(head.len() + tail.len());
        merged.extend_from_slice(head);
        let first_tail = merged.len();
        for (i, sample) in tail.iter().enumerate() {
            let scale = if i < caught && line_speed[i] > 1e-12 {
                speed[i] / line_speed[i]
            } else {
                1.0
            };
            merged.push(TrajectorySample {
                time_s: clock[i],
                arc_length_m: head_m + (sample.arc_length_m - s_k),
                velocity: sample.velocity.scale(scale),
                ..*sample
            });
        }
        if caught > 0 || connector.is_none() {
            for i in first_tail..=first_tail + caught {
                merged[i].acceleration = compute_acceleration_at(&merged, i);
            }
        }

        let line_profile = line.angular_profile.as_ref();
        let head_profile = connector.and_then(|c| c.angular_profile.as_ref());
        let (angular_profile, turned_until_s) = match (connector, line_profile) {
            (_, None) => {
                if head_profile.is_some() {
                    return None;
                }
                // the heading the connector ends on, or the robot's own,
                // turns onto the line's at no more than the turn-rate cap
                let mut held = match head.last() {
                    Some(last) => last.target_heading_rad,
                    None => start.heading_rad,
                };
                let cap = heading.max_angular_velocity_rad_s;
                let mut turned = None;
                if cap.is_finite() && cap > 0.0 {
                    let mut previous_s = head_s;
                    let mut caught = false;
                    for sample in &mut merged[first_tail..] {
                        let gap = wrap_pi(sample.target_heading_rad - held);
                        if gap.abs() <= 1e-9 {
                            caught = true;
                            break;
                        }
                        let reach = cap * (sample.time_s - previous_s).max(0.0);
                        turned = Some(sample.time_s);
                        // a sample the turn reaches keeps the line's heading,
                        // and the line's turning on from there is its own
                        if gap.abs() <= reach {
                            caught = true;
                            break;
                        }
                        held = wrap_pi(held + gap.clamp(-reach, reach));
                        sample.target_heading_rad = held;
                        previous_s = sample.time_s;
                    }
                    // a heading that never reaches the line's would end the
                    // leg off its authored heading
                    if !caught {
                        return None;
                    }
                }
                (None, turned)
            }
            (Some(_), Some(_)) if head_profile.is_none() => return None,
            (_, Some(tail_profile)) => {
                let head_arg = head_profile.map(|profile| (profile, head_s));
                let start_state = (start.heading_rad, start.angular_rate_rad_s);
                let exact = (connector.is_some() && caught == 0)
                    .then(|| {
                        AngularProfile::rejoined(
                            head_arg,
                            start_state,
                            tail_profile,
                            joined.time_s,
                            shift_s,
                            Meet::Exact,
                            heading.max_angular_velocity_rad_s,
                            heading.max_angular_acceleration_rad_s2,
                        )
                    })
                    .flatten();
                match exact {
                    Some(profile) => (Some(profile), None),
                    None => {
                        let back_s = tail[caught].time_s;
                        let boundary = tail_profile
                            .span_starts()
                            .filter(|&at| at > joined.time_s + 1e-9)
                            .fold(line.duration_s, f64::min);
                        if back_s > boundary + 1e-9 {
                            return None;
                        }
                        let meets = [back_s, boundary];
                        let mut found = None;
                        for meet_s in meets {
                            if let Some(profile) = AngularProfile::rejoined(
                                head_arg,
                                start_state,
                                tail_profile,
                                joined.time_s,
                                shift_s,
                                Meet::Cubic(meet_s),
                                heading.max_angular_velocity_rad_s,
                                heading.max_angular_acceleration_rad_s2,
                            ) {
                                found = Some((profile, Some(meet_s + shift_s)));
                                break;
                            }
                        }
                        let (profile, until) = found?;
                        (Some(profile), until)
                    }
                }
            }
        };
        if let Some(profile) = &angular_profile {
            bake_angular_profile(&mut merged, profile);
        }
        let duration_s = merged.last()?.time_s;
        Some(Rejoined {
            trajectory: Trajectory {
                samples: merged,
                spline_prefix_samples: connector.map_or(0, |c| c.spline_prefix_samples),
                spline_sample_indices: Vec::new(),
                duration_s,
                max_velocity_mps: line.max_velocity_mps,
                max_acceleration_mps2: line.max_acceleration_mps2,
                angular_profile,
                foot_chunks: std::sync::OnceLock::new(),
                contact_kept: std::sync::OnceLock::new(),
                narrow_turn_warning: None,
                dropped_crossing: None,
            },
            connector_m: head_m,
            turned_until_s,
        })
    }

    /// This plan's samples up to `end_s`, a sample interpolated there, with
    /// the same heading profile: the stretch a check of a changed heading
    /// reads. The whole plan when `end_s` is at or past its end.
    pub(crate) fn prefix_until(&self, end_s: f64) -> Trajectory {
        let mut prefix = self.clone();
        prefix.forget_reads();
        if end_s.is_nan() || end_s >= self.duration_s {
            return prefix;
        }
        let keep = self.samples.partition_point(|sample| sample.time_s < end_s);
        prefix.samples.truncate(keep.max(1));
        let mut end = self.sample(end_s);
        end.target_heading_rad = self.heading_at(end_s);
        prefix.samples.push(TrajectorySample {
            time_s: end_s,
            arc_length_m: end.arc_length_m,
            position: end.position,
            velocity: end.velocity,
            acceleration: end.acceleration,
            target_heading_rad: end.target_heading_rad,
        });
        prefix.duration_s = end_s;
        prefix
    }

    /// Turn a stopped body to `end_heading_rad` at the end of the path, after
    /// translation finishes. Returns the time the turn adds.
    pub(crate) fn append_stationary_heading(
        &mut self,
        end_heading_rad: f64,
        angular_cap_rad_s: f64,
    ) -> Option<f64> {
        self.forget_reads();
        let last = *self.samples.last()?;
        if !last.velocity.magnitude().is_finite()
            || last.velocity.magnitude() > 1e-9
            || !end_heading_rad.is_finite()
            || !angular_cap_rad_s.is_finite()
            || angular_cap_rad_s <= 0.0
        {
            return None;
        }
        let delta = wrap_pi(end_heading_rad - last.target_heading_rad);
        let end_s = self.duration_s;
        let duration = if let Some(profile) = &mut self.angular_profile {
            profile.append(end_heading_rad, angular_cap_rad_s, end_s)
        } else {
            delta.abs() / angular_cap_rad_s
        };
        if !duration.is_finite() {
            return None;
        }
        if duration <= 1e-9 {
            return Some(0.0);
        }
        self.samples.push(TrajectorySample {
            time_s: end_s + duration,
            target_heading_rad: wrap_pi(end_heading_rad),
            velocity: Vector2d::new(0.0, 0.0),
            acceleration: Vector2d::new(0.0, 0.0),
            ..last
        });
        self.duration_s += duration;
        Some(duration)
    }

    /// The least and greatest heading the plan takes between `start_s` and
    /// `end_s`, in either order, unwrapped and relative to the heading at
    /// `start_s`; `None` when the plan carries no angular profile and moves
    /// its heading between samples by the shortest turn.
    pub(crate) fn heading_excursion(&self, start_s: f64, end_s: f64) -> Option<(f64, f64)> {
        let profile = self.angular_profile.as_ref()?;
        if start_s <= end_s {
            let (low, high, _) = profile.excursion(start_s, end_s);
            return Some((low, high));
        }
        // Measured forward from `end_s`, then moved to `start_s`'s heading.
        let (low, high, last) = profile.excursion(end_s, start_s);
        Some((low - last, high - last))
    }

    /// Whether the plan's bounded heading starts more than
    /// [`FACE_TRAVEL_LEAD_RAD`] off the way it first travels, so it lags
    /// its travel through a start turn ([`Trajectory::start_turn_catch`]).
    pub(crate) fn starts_off_its_travel(&self) -> bool {
        self.angular_profile.is_some()
            && self.samples.first().is_some_and(|first| {
                self.initial_travel_heading_rad().is_some_and(|travel| {
                    wrap_pi(first.target_heading_rad - travel).abs() > FACE_TRAVEL_LEAD_RAD
                })
            })
    }

    /// Whether the plan's heading over the interval from sample `index` to
    /// the next reads as its route's alone: at each of the two samples the
    /// plan either stands, slower than [`STANDING_SPEED_MPS`] whatever its
    /// heading, as where it turns at a corner of its path, or heads the
    /// way it travels to within 1e-9 rad. A heading still turning onto its
    /// travel, or leading and trailing it through a bend, is off it by
    /// more at a sample that moves. It is a reading of the two samples, not
    /// a proof for another plan of the leg: a start turn made at rest
    /// retimes the whole leg, which can move its anchors, the spread of a
    /// corner's turn and its speeds.
    pub(crate) fn heading_is_the_routes_over(&self, index: usize) -> bool {
        let Some(pair) = self.samples.get(index..index + 2) else {
            return false;
        };
        pair.iter().all(|sample| {
            let speed = sample.velocity.magnitude();
            speed < STANDING_SPEED_MPS || {
                let travel = sample.velocity.dy_m.atan2_p(sample.velocity.dx_m);
                wrap_pi(sample.target_heading_rad - travel).abs() <= 1e-9
            }
        })
    }

    /// The heading reached before the spline begins moving, when an initial
    /// alignment was inserted ahead of its sample grid.
    pub(crate) fn initial_stationary_heading(&self) -> Option<(Point2d, f64)> {
        if self.spline_prefix_samples == 0 {
            return None;
        }
        let end = self.samples.get(self.spline_prefix_samples)?;
        Some((end.position, end.target_heading_rad))
    }

    /// apply fixed-facing terrain intervals and slow the common timebase when
    /// their approach turns exceed the chassis angular-speed bound.
    ///
    /// On a route with a rotation target between its ends that does not
    /// face its travel, a rotation target stays due at its fraction of the
    /// path: the turn a window interrupts is made in the time on either side
    /// of the window ([`Self::hold_crossing_headings`]). That holds for every
    /// such route whose turns fit in the time it already takes, whether it
    /// starts and ends at rest or carries speed through an end. Where a turn
    /// does not fit, a route at rest at both ends is slowed on the common
    /// timebase until it does. A route that carries speed through an end
    /// cannot be slowed, so there, and only there, the window's heading is
    /// the profile's at its entry and the heading is back on the profile by
    /// the route's end, as on a route with no rotation target between its
    /// ends.
    pub(crate) fn apply_crossing_headings(
        &mut self,
        windows: &[(usize, usize, Option<f64>)],
        heading: &HeadingSpec,
    ) -> Option<()> {
        let targets_inside = !heading.faces_travel_to_its_end()
            && heading
                .winning_keyframes()
                .any(|key| key.at_fraction > 1e-9 && key.at_fraction < 1.0);
        if targets_inside {
            let mut timely = self.clone();
            if timely
                .hold_crossing_headings(windows, heading, true)
                .is_some()
            {
                *self = timely;
                return Some(());
            }
        }
        self.hold_crossing_headings(windows, heading, false)
    }

    /// [`Self::apply_crossing_headings`] with one rule for the turn a window
    /// interrupts. With `by_deadline`, the heading a window displaced is back
    /// on its profile by the first rotation target due after the window's
    /// exit. A window that names no heading stops the profile's clock from
    /// its entry to its exit and runs it faster on either side, in
    /// proportion to the time there, so the turn toward that target is
    /// shared between the two. A rotation target due on the window, its exit
    /// included, is reached before the entry, and one due at the entry is
    /// the heading held. Without `by_deadline`, the heading is back on its
    /// profile by the end of the route. Either way a window holds one
    /// heading from its entry to its exit.
    fn hold_crossing_headings(
        &mut self,
        windows: &[(usize, usize, Option<f64>)],
        heading: &HeadingSpec,
        by_deadline: bool,
    ) -> Option<()> {
        self.forget_reads();
        let mut deadlines: Vec<f64> = if by_deadline {
            heading
                .winning_keyframes()
                .filter(|key| key.at_fraction > 1e-9)
                .map(|key| self.time_at_distance_fraction(key.at_fraction))
                .collect()
        } else {
            Vec::new()
        };
        deadlines.sort_by(f64::total_cmp);
        let mut previous_exit = 0;
        let mut angular_stops = Vec::new();
        let mut anchors = self.angular_profile.as_ref().and_then(|profile| {
            if heading.face_travel || windows.is_empty() {
                return None;
            }
            let mut times = vec![0.0, self.duration_s];
            for span in &profile.spans {
                for time in [span.start_s, span.start_s + span.duration_s] {
                    times.push(time);
                    let rate = profile.at(time).1;
                    if rate.abs() < 1e-9 {
                        angular_stops.push((time, 0.0));
                    } else if span.held_to_cap {
                        // a turn that cruises at its cap keeps its rate
                        // where its stretches meet
                        angular_stops.push((time, rate));
                    }
                }
            }
            Some(
                times
                    .into_iter()
                    .map(|time| (time, profile.at(time).0))
                    .collect::<Vec<_>>(),
            )
        });
        for &(entry, exit, required) in windows {
            let entry = self.spline_sample_index(entry)?;
            let exit = self.spline_sample_index(exit)?;
            if entry < previous_exit || exit < entry || exit >= self.samples.len() {
                return None;
            }
            if self.angular_profile.is_some()
                && entry == 0
                && heading.initial_angular_velocity_rad_s.abs() > 1e-9
            {
                return None;
            }
            let entry_time = self.samples[entry].time_s;
            let exit_time = self.samples[exit].time_s;
            // The first rotation target due after the exit, else the route's
            // end: where the heading is back on its profile.
            let settled = deadlines
                .iter()
                .copied()
                .find(|due| *due > exit_time + 1e-9)
                .unwrap_or(self.duration_s);
            let turn_ahead = deadlines.iter().any(|due| *due > entry_time + 1e-9);
            // A leg that faces its travel until its first rotation target
            // has no turn toward a target to share around a window it
            // enters before that target: the window holds the travel
            // heading it is entered with.
            let facing_travel = heading.face_travel
                && deadlines
                    .first()
                    .is_some_and(|first| entry_time < *first - 1e-9);
            if by_deadline && required.is_none() && turn_ahead && !facing_travel {
                // The interrupted turn starts at the last rotation target due
                // by the entry, or at the window before.
                let from = deadlines
                    .iter()
                    .copied()
                    .take_while(|due| *due <= entry_time + 1e-9)
                    .last()
                    .unwrap_or(0.0)
                    .max(self.samples[previous_exit].time_s);
                let before = entry_time - from;
                let after = settled - exit_time;
                // The last rotation target due on the window, its exit
                // included: the window holds one heading, so a target due as
                // it ends is reached before it starts.
                let inside = deadlines
                    .iter()
                    .copied()
                    .take_while(|due| *due <= exit_time + 1e-9)
                    .filter(|due| *due > entry_time + 1e-9)
                    .last();
                // The time on the profile whose heading the window holds. A
                // window that opens where the turn starts holds that heading.
                let reached = match inside {
                    _ if before <= 1e-9 => from,
                    Some(due) => due,
                    None => from + before * (settled - from) / (before + after),
                };
                // The profile's clock at route time `time`: stopped across
                // the window and run faster on either side of it.
                let clock = |time: f64| {
                    if time <= entry_time {
                        if before > 1e-9 {
                            from + (time - from) * (reached - from) / before
                        } else {
                            from
                        }
                    } else if time < exit_time || after <= 1e-9 {
                        reached
                    } else {
                        reached + (time - exit_time) * (settled - reached) / after
                    }
                };
                // The route time the profile's time `at` moves to, and how
                // much faster the profile runs there; `None` inside the hold.
                let moved = |at: f64| {
                    if at < reached - 1e-9 {
                        let rate = (reached - from) / before;
                        Some((from + (at - from) / rate, rate))
                    } else if at > reached + 1e-9 && after > 1e-9 {
                        let rate = (settled - reached) / after;
                        Some((exit_time + (at - reached) / rate, rate))
                    } else {
                        None
                    }
                };
                let turning = |time: f64| time > from + 1e-9 && time < settled - 1e-9;
                // The hold's own knots replace any the profile has at the
                // window's ends.
                let at_an_end = |time: f64| {
                    (time - entry_time).abs() <= 1e-9 || (time - exit_time).abs() <= 1e-9
                };
                let profile: Vec<(f64, f64)> = self.samples[previous_exit..]
                    .iter()
                    .map(|sample| (sample.time_s, sample.target_heading_rad))
                    .collect();
                let heading_at = |time: f64| {
                    let next = profile.partition_point(|point| point.0 <= time);
                    let (t0, a0) = profile[next.saturating_sub(1)];
                    match profile.get(next) {
                        Some(&(t1, a1)) if next > 0 && t1 - t0 > 1e-12 => {
                            wrap_pi(a0 + wrap_pi(a1 - a0) * (time - t0) / (t1 - t0))
                        }
                        _ => a0,
                    }
                };
                let held = heading_at(reached);
                if !held.is_finite() {
                    return None;
                }
                for sample in &mut self.samples[previous_exit..] {
                    if turning(sample.time_s) {
                        sample.target_heading_rad = heading_at(clock(sample.time_s));
                    }
                }
                for sample in &mut self.samples[entry..=exit] {
                    sample.target_heading_rad = held;
                }
                angular_stops.retain_mut(|(time, turn_rate)| {
                    if !turning(*time) {
                        return true;
                    }
                    let Some((to, rate)) = moved(*time) else {
                        return false;
                    };
                    *time = to;
                    *turn_rate *= rate;
                    true
                });
                angular_stops.retain(|stop| !at_an_end(stop.0));
                angular_stops.extend([(entry_time, 0.0), (exit_time, 0.0)]);
                if let Some(points) = &mut anchors {
                    points.retain_mut(|(time, _)| {
                        if !turning(*time) {
                            return true;
                        }
                        let Some((to, _)) = moved(*time) else {
                            return false;
                        };
                        *time = to;
                        true
                    });
                    points.retain(|point| !at_an_end(point.0));
                    points.extend([(entry_time, held), (exit_time, held)]);
                }
                previous_exit = exit;
                continue;
            }
            angular_stops.push((entry_time, 0.0));
            angular_stops.push((exit_time, 0.0));
            let held = required.unwrap_or(self.samples[entry].target_heading_rad);
            if !held.is_finite() {
                return None;
            }
            if required.is_some() {
                let start = self.samples[previous_exit];
                let duration = self.samples[entry].time_s - start.time_s;
                let outside_approach =
                    |time: &f64| *time <= start.time_s || *time >= self.samples[entry].time_s;
                angular_stops.retain(|stop| outside_approach(&stop.0));
                if let Some(points) = &mut anchors {
                    points.retain(|point| outside_approach(&point.0));
                }
                let delta = wrap_pi(held - start.target_heading_rad);
                if duration <= 1e-9 && delta.abs() > 0.05 {
                    return None;
                }
                for sample in &mut self.samples[previous_exit..=entry] {
                    let fraction = if duration > 1e-9 {
                        (sample.time_s - start.time_s) / duration
                    } else {
                        1.0
                    };
                    sample.target_heading_rad =
                        wrap_pi(start.target_heading_rad + delta * fraction);
                }
            }
            let original_exit = self.samples[exit].target_heading_rad;
            for sample in &mut self.samples[entry..=exit] {
                sample.target_heading_rad = held;
            }
            let remaining_time = settled - exit_time;
            let offset = wrap_pi(held - original_exit);
            let exit_heading = |time: f64, angle: f64| {
                if heading.keyframes.is_empty() && !heading.face_travel {
                    held
                } else {
                    let remainder = if remaining_time > 1e-9 {
                        ((settled - time) / remaining_time).max(0.0)
                    } else {
                        0.0
                    };
                    wrap_pi(angle + offset * remainder)
                }
            };
            for sample in &mut self.samples[exit + 1..] {
                sample.target_heading_rad = exit_heading(sample.time_s, sample.target_heading_rad);
            }
            if let Some(points) = &mut anchors {
                for (time, angle) in points.iter_mut() {
                    if *time > exit_time {
                        *angle = exit_heading(*time, *angle);
                    } else if *time >= entry_time {
                        *angle = held;
                    }
                }
                points.extend([(entry_time, held), (exit_time, held)]);
            }
            previous_exit = exit;
        }
        if let Some(points) = &mut anchors {
            points.sort_by(|a, b| a.0.total_cmp(&b.0));
            points.dedup_by(|a, b| (a.0 - b.0).abs() < 1e-12);
            let mut index = 0;
            let mut angle = self.samples[0].target_heading_rad;
            for (time, target) in points {
                while index + 1 < self.samples.len() && self.samples[index + 1].time_s <= *time {
                    index += 1;
                    angle += wrap_pi(self.samples[index].target_heading_rad - angle);
                }
                *target = angle + wrap_pi(*target - angle);
            }
        }
        let mut scale = 1.0_f64;
        let angular_cap = heading
            .keyframes
            .iter()
            .filter_map(|k| k.max_turn_rate_rad_s)
            .filter(|cap| cap.is_finite() && *cap > 0.0)
            .fold(heading.max_angular_velocity_rad_s, f64::min);
        if angular_cap.is_finite() && angular_cap > 0.0 {
            for pair in self.samples.windows(2) {
                let delta = wrap_pi(pair[1].target_heading_rad - pair[0].target_heading_rad).abs();
                let dt = pair[1].time_s - pair[0].time_s;
                if dt <= 1e-9 {
                    if delta > 1e-9 {
                        return None;
                    }
                } else {
                    scale = scale.max(delta / (dt * angular_cap));
                }
            }
        }
        if !scale.is_finite() {
            return None;
        }
        if scale > 1.0 {
            // a common time dilation cannot preserve nonzero junction carry.
            // Such routes need a stopped boundary or a feasible approach turn.
            if self
                .samples
                .first()
                .is_some_and(|s| s.velocity.magnitude() > 1e-9)
                || self
                    .samples
                    .last()
                    .is_some_and(|s| s.velocity.magnitude() > 1e-9)
            {
                return None;
            }
            for sample in &mut self.samples {
                sample.time_s *= scale;
                sample.velocity = sample.velocity.scale(1.0 / scale);
                sample.acceleration = sample.acceleration.scale(1.0 / (scale * scale));
            }
            self.duration_s *= scale;
            for (time, rate) in &mut angular_stops {
                *time *= scale;
                *rate /= scale;
            }
            if let Some(points) = &mut anchors {
                for (time, _) in points {
                    *time *= scale;
                }
            }
        }
        if self.angular_profile.is_some()
            && !self.rebuild_bounded_heading(heading, &angular_stops, anchors.as_deref(), true)
        {
            return None;
        }
        Some(())
    }

    fn invalidate_angular_timing(&mut self, heading: &HeadingSpec) {
        self.forget_reads();
        self.duration_s = 0.0;
        self.angular_profile = None;
        for sample in &mut self.samples {
            sample.time_s = 0.0;
            sample.velocity = Vector2d::new(0.0, 0.0);
            sample.acceleration = Vector2d::new(0.0, 0.0);
            sample.target_heading_rad = heading.start_heading_rad;
        }
    }

    /// the travel headings a bounded face-travel profile interpolates.
    ///
    /// A spline is continuous in tangent but not in curvature, so the travel
    /// heading's rate jumps at every knot and reverses at an S-bend's
    /// inflection. Through every sample those jumps need angular acceleration
    /// on the order of the rate change over one sample interval, and slowing
    /// the whole route until they fit made a 5 s S-curve take 14 s at
    /// 10 rad/s² (worse on a denser grid). When every sample does not fit, the
    /// profile goes through every 2nd, 4th, ... sample instead - the first
    /// spacing that fits - so each rate change spreads over the anchors around
    /// it and the heading leads and trails the tangent through the bend while
    /// the route keeps its time. The route's own endpoints are always
    /// anchors, and so is every stop in `stops`: a crossing window's entry
    /// and exit hold their rate at zero, so the heading stays fixed through
    /// the window. A regular anchor closer than one spacing to a stop is left
    /// out, which gives the heading that spacing to settle into the stop. A
    /// spacing counts only while the heading it gives stays within
    /// `FACE_TRAVEL_LEAD_RAD` of the travel heading at every sample. A start
    /// turn is made before the first of these anchors
    /// ([`Self::start_turn_catch`]), and where the widest such spacing still
    /// breaks a cap, the anchors around each span that breaks it are left
    /// out ([`Self::spread_corners`]); what still needs time is slowed by
    /// [`Self::retime_face_travel`], or dilated with the whole leg.
    ///
    /// Returns the anchors, whether their angles are already unwrapped, and
    /// the profile through them where it was built on the way: a sparse
    /// anchor can sit more than half a turn past the one before it (a
    /// hairpin between them), so sparse angles are unwrapped sample by sample
    /// before thinning, and a hairpin turns the way the samples go.
    fn face_travel_anchors(
        samples: &[TrajectorySample],
        heading: &HeadingSpec,
        omega_cap: f64,
        stops: &[(f64, f64)],
    ) -> (Vec<(f64, f64)>, bool, Option<AngularProfile>) {
        let every: Vec<(f64, f64)> = samples
            .iter()
            .map(|sample| (sample.time_s, sample.target_heading_rad))
            .collect();
        let scale = |points: &[(f64, f64)], unwrapped: bool| {
            let interpolate = if unwrapped {
                AngularProfile::from_unwrapped
            } else {
                AngularProfile::interpolated
            };
            interpolate(
                points,
                heading.initial_angular_velocity_rad_s,
                heading.max_angular_acceleration_rad_s2,
                omega_cap,
                stops,
            )
        };
        let dense_profile = scale(&every, false);
        let dense = dense_profile.required_scale();
        if every.len() < 3 || dense <= 1.0 + 1e-12 {
            return (every, false, Some(dense_profile));
        }
        let mut unwrapped = every.clone();
        for i in 1..unwrapped.len() {
            let last = unwrapped[i - 1].1;
            unwrapped[i].1 = last + wrap_pi(every[i].1 - last);
        }
        // a start turning faster than the rate cap brakes first, by a turn
        // the anchors after the first do not carry
        let braking = heading.initial_angular_velocity_rad_s.abs() > omega_cap;
        let catch = if braking {
            None
        } else {
            Self::start_turn_catch(&unwrapped, stops, &scale)
        };
        let mut dense = dense;
        if let Some(index) = catch {
            unwrapped.drain(1..index);
            let caught_profile = scale(&unwrapped, true);
            dense = caught_profile.required_scale();
            if dense <= 1.0 + 1e-12 {
                return (unwrapped, true, Some(caught_profile));
            }
        }
        let stop_indices: Vec<usize> = unwrapped
            .iter()
            .enumerate()
            .filter(|(_, (time, _))| stops.iter().any(|stop| (stop.0 - time).abs() < 1e-9))
            .map(|(index, _)| index)
            .collect();
        let mut best: Option<FittedAnchors> = None;
        let mut stride = 2;
        while stride < unwrapped.len() {
            let keep = |index: usize| {
                let near_stop = stop_indices.iter().map(|&stop| stop.abs_diff(index)).min();
                match near_stop {
                    Some(0) => true,
                    _ if index == 0 || (index == 1 && catch.is_some()) => true,
                    Some(distance) => index % stride == 0 && distance >= stride,
                    None => index % stride == 0,
                }
            };
            let mut sparse: Vec<(f64, f64)> = unwrapped
                .iter()
                .enumerate()
                .filter(|&(index, _)| keep(index))
                .map(|(_, &point)| point)
                .collect();
            if sparse.last() != unwrapped.last() {
                sparse.extend(unwrapped.last().copied());
            }
            let profile = scale(&sparse, true);
            // wider spacings only lead and trail the tangent further.
            let leads_too_far = profile.strays_from(&unwrapped, FACE_TRAVEL_LEAD_RAD);
            if leads_too_far {
                break;
            }
            let fit = profile.required_scale();
            if fit.is_finite() && best.as_ref().map_or(fit < dense, |(b, _, _)| fit < *b) {
                let fits = fit <= 1.0 + 1e-12;
                best = Some((fit, sparse, profile));
                if fits {
                    break;
                }
            }
            stride *= 2;
        }
        let found = best.is_some();
        let (points, fit, profile) = match best {
            Some((fit, sparse, profile)) => (sparse, fit, Some(profile)),
            None => (unwrapped.clone(), dense, None),
        };
        if fit <= 1.0 + 1e-12 {
            return (points, true, profile);
        }
        let caught = catch.map(|_| points[1].0);
        let fixed = |point: &(f64, f64)| {
            Some(point.0) == caught || stops.iter().any(|stop| (stop.0 - point.0).abs() < 1e-9)
        };
        // a stretch of the anchors after the first, interpolated alone
        let within = |points: &[(f64, f64)]| {
            AngularProfile::from_unwrapped(
                points,
                0.0,
                heading.max_angular_acceleration_rad_s2,
                omega_cap,
                stops,
            )
        };
        match Self::spread_corners(&points, &unwrapped, fixed, &scale, &within) {
            Some(spread) => (spread, true, None),
            None if found || catch.is_some() => (points, true, profile),
            None => (every, false, Some(dense_profile)),
        }
    }

    /// `points`, the anchors of a bounded face-travel profile through the
    /// travel headings `travel`, with the anchors around each span that
    /// breaks an angular cap left out until the span keeps both caps, or
    /// `None` where no span changes.
    ///
    /// A path corner turns the travel heading by a step between two samples,
    /// which no spacing of anchors spreads within [`FACE_TRAVEL_LEAD_RAD`]
    /// once the step is more than twice that, so facing it slows the robot
    /// nearly to rest there. Leaving out the anchors on both sides of the
    /// step, one more each time, spreads the turn over the stretch around
    /// the corner: the heading leads the travel into it and trails it out,
    /// by up to half the largest step in the stretch plus
    /// [`FACE_TRAVEL_LEAD_RAD`]. A stretch that would lead further, or
    /// reach an anchor `fixed` keeps (the start, a start turn's catch, a
    /// stop or the end), is left for the retiming to slow.
    fn spread_corners(
        points: &[(f64, f64)],
        travel: &[(f64, f64)],
        fixed: impl Fn(&(f64, f64)) -> bool,
        scale: &impl Fn(&[(f64, f64)], bool) -> AngularProfile,
        within: &impl Fn(&[(f64, f64)]) -> AngularProfile,
    ) -> Option<Vec<(f64, f64)>> {
        let mut points = points.to_vec();
        let mut changed = false;
        let broken: Vec<(f64, f64)> = scale(&points, true)
            .span_scales()
            .filter(|&(_, _, slowdown)| slowdown > 1.0 + 1e-12)
            .map(|(start_s, end_s, _)| (start_s, end_s))
            .take(SPREAD_CORNER_SPANS)
            .collect();
        for (start_s, end_s) in broken {
            // a span whose anchors an earlier spread left out is gone
            let (Ok(first), Ok(last)) = (
                points.binary_search_by(|point| point.0.total_cmp(&start_s)),
                points.binary_search_by(|point| point.0.total_cmp(&end_s)),
            ) else {
                continue;
            };
            if last != first + 1 {
                continue;
            }
            // leave out the span's two anchors and then one more on each
            // side at a time
            let mut spread = None;
            let mut width = 1;
            while width <= SPREAD_CORNER_WIDTH && first >= width && last + width < points.len() {
                let (left, right) = (first + 1 - width, last + width);
                if points[left..right].iter().any(&fixed) {
                    break;
                }
                let (from_s, to_s) = (points[left - 1].0, points[right].0);
                let stretch = &travel[travel.partition_point(|sample| sample.0 < from_s)
                    ..travel.partition_point(|sample| sample.0 <= to_s)];
                let step = stretch
                    .windows(2)
                    .map(|pair| (pair[1].1 - pair[0].1).abs())
                    .fold(0.0, f64::max);
                // The span left joins its two neighbours, whose rates read
                // only the anchors on either side of them, so the stretch
                // two anchors out on each side gives it as the whole does.
                let (low, high) = (left.saturating_sub(2), (right + 2).min(points.len()));
                let mut local = points[low..left].to_vec();
                local.extend_from_slice(&points[right..high]);
                let profile = if low == 0 {
                    scale(&local, true)
                } else {
                    within(&local)
                };
                let leads = profile.strays_from(stretch, FACE_TRAVEL_LEAD_RAD + 0.5 * step);
                if leads {
                    break;
                }
                if profile.interval_scale(from_s, to_s) <= 1.0 + 1e-12 {
                    let mut candidate = Vec::with_capacity(points.len());
                    candidate.extend_from_slice(&points[..left]);
                    candidate.extend_from_slice(&points[right..]);
                    spread = Some(candidate);
                    break;
                }
                width += 1;
            }
            if let Some(candidate) = spread {
                points = candidate;
                changed = true;
            }
        }
        changed.then_some(points)
    }

    /// The anchor at which a bounded face-travel heading has caught up with
    /// a start turn, or `None` when the heading can follow the travel from
    /// the first sample.
    ///
    /// A leg that starts facing away from its travel turns onto it as it
    /// drives. Facing every sample would make that turn within the first
    /// sample interval, which the angular caps allow only on a clock slowed
    /// for the whole leg. The heading turns from its start toward the travel
    /// heading of a later sample instead, the earliest one whose single span
    /// from the start keeps both caps, and faces the travel from there. It
    /// lags the travel until then: a bounded face-travel leg is routed for
    /// the disk of its outline's reach, which every heading clears, and a
    /// plan whose lagging poses the turning certificate or the contact check
    /// refuses plans again with the turn made at rest
    /// ([`StartTurnAtRest`]). A stop is never skipped: the catch comes no
    /// later than the first one. `None` within a [`StartTurnAtRest`] scope.
    fn start_turn_catch(
        unwrapped: &[(f64, f64)],
        stops: &[(f64, f64)],
        scale: &impl Fn(&[(f64, f64)], bool) -> AngularProfile,
    ) -> Option<usize> {
        let last = unwrapped
            .iter()
            .position(|(time, _)| stops.iter().any(|stop| (stop.0 - time).abs() < 1e-9))
            .unwrap_or(unwrapped.len() - 1);
        // The span from the start to `index` reads the rate at `index`,
        // which reads only the anchor after it, so the start, `index` and
        // the two anchors after it give that span as the whole list does.
        let fits = |index: usize| {
            let end = (index + 3).min(unwrapped.len());
            let mut points = Vec::with_capacity(end - index + 1);
            points.push(unwrapped[0]);
            points.extend_from_slice(&unwrapped[index..end]);
            let profile = scale(&points, true);
            profile.interval_scale(0.0, unwrapped[index].0 - 1e-12) <= 1.0 + 1e-12
        };
        if last < 2 || !start_turn_lags() || fits(1) {
            return None;
        }
        // exponential then binary search for the earliest fitting anchor
        let mut low = 1;
        let mut high = 2;
        while high < last && !fits(high) {
            low = high;
            high = (high * 2).min(last);
        }
        if !fits(high) {
            return Some(last);
        }
        while high - low > 1 {
            let middle = (low + high) / 2;
            if fits(middle) {
                high = middle;
            } else {
                low = middle;
            }
        }
        Some(high)
    }

    /// The speeds of a bounded face-travel leg, lowered only where its
    /// heading needs more time than `speeds` give it.
    ///
    /// The heading profile through the leg's travel headings
    /// ([`Self::face_travel_anchors`]) is built on the clock of `speeds`.
    /// Each of its spans that turns faster than the rate cap or changes rate
    /// faster than the acceleration cap needs its time stretched by its
    /// slowdown, so every sample within it is capped at its speed over that
    /// slowdown and the leg is profiled again, which keeps the acceleration
    /// limits through each slower stretch. A tight bend or a start turn then
    /// slows its own stretch and the rest of the leg keeps its speed. On the
    /// travel-facing corpus of `leg_plan_time.rs` at 9.42 rad/s and
    /// 12.57 rad/s^2 the shipped pack's routes complete in 1.16 times their
    /// time with no angular limit. After [`FACE_TRAVEL_RETIME_ROUNDS`]
    /// rounds, whatever slowdown is left slows the whole leg
    /// ([`Self::rebuild_bounded_heading`]). Returns the speeds and, where
    /// their heading profile keeps both caps, its anchors, which the
    /// trajectory on those speeds then reuses.
    fn retime_face_travel(
        samples: &[SpatialSample],
        constraints: TrajectoryConstraints,
        mut speeds: Vec<f64>,
        heading: &HeadingSpec,
        kept: Option<&IntervalBounds>,
        mecanum: Option<&MecanumPass>,
        known: &mut TravelHeadings,
    ) -> (Vec<f64>, Option<FaceTravelAnchors>) {
        let omega_cap = heading
            .keyframes
            .iter()
            .filter_map(|key| key.max_turn_rate_rad_s)
            .filter(|cap| cap.is_finite() && *cap > 0.0)
            .fold(heading.max_angular_velocity_rad_s, f64::min);
        // a start faster than the rate cap brakes before the profile's
        // spans, which then no longer line up with the samples' clock
        if samples.len() < 3
            || heading.initial_angular_velocity_rad_s.abs() > omega_cap
            || !heading.initial_angular_velocity_rad_s.is_finite()
        {
            return (speeds, None);
        }
        // A speed carried through a junction stays: the legs beside it
        // settle their shared speed on what each plans there.
        let last = samples.len() - 1;
        let carried = |i: usize| {
            (i == 0 && constraints.start_velocity_mps > 1e-9)
                || (i == last && constraints.end_velocity_mps > 1e-9)
        };
        for _ in 0..FACE_TRAVEL_RETIME_ROUNDS {
            let mut timed = timed_samples(samples, &speeds, true);
            bake_headings(&mut timed, heading, known);
            if let Some(first) = timed.first_mut() {
                first.target_heading_rad = heading.start_heading_rad;
            }
            let (points, unwrapped, built) =
                Self::face_travel_anchors(&timed, heading, omega_cap, &[]);
            let profile = built.unwrap_or_else(|| {
                let interpolate = if unwrapped {
                    AngularProfile::from_unwrapped
                } else {
                    AngularProfile::interpolated
                };
                interpolate(
                    &points,
                    heading.initial_angular_velocity_rad_s,
                    heading.max_angular_acceleration_rad_s2,
                    omega_cap,
                    &[],
                )
            });
            let mut ceiling = speeds.clone();
            let mut slowed = false;
            for (start_s, end_s, slowdown) in profile.span_scales() {
                if slowdown <= 1.0 + 1e-12 {
                    continue;
                }
                if !slowdown.is_finite() {
                    return (speeds, None);
                }
                let first = timed.partition_point(|sample| sample.time_s < start_s);
                let last = timed.partition_point(|sample| sample.time_s <= end_s);
                for i in first..last {
                    if carried(i) {
                        continue;
                    }
                    ceiling[i] = ceiling[i].min(speeds[i] / (slowdown * 1.01));
                    slowed = true;
                }
            }
            if !slowed {
                return (speeds, Some((points, unwrapped)));
            }
            speeds = profile_pass_scaled(samples, constraints, ceiling, kept, None, None, mecanum);
        }
        (speeds, None)
    }

    fn rebuild_bounded_heading(
        &mut self,
        heading: &HeadingSpec,
        stops: &[(f64, f64)],
        anchors: Option<&[(f64, f64)]>,
        preserve_carry: bool,
    ) -> bool {
        let found = anchors.map(|anchors| (anchors.to_vec(), true));
        self.rebuild_bounded_heading_found(heading, stops, found, preserve_carry)
    }

    /// [`Self::rebuild_bounded_heading`] from `found`, the anchors and
    /// whether they are unwrapped, where they are already known; `None`
    /// takes the face-travel anchors of the samples.
    fn rebuild_bounded_heading_found(
        &mut self,
        heading: &HeadingSpec,
        stops: &[(f64, f64)],
        found: Option<FaceTravelAnchors>,
        preserve_carry: bool,
    ) -> bool {
        self.forget_reads();
        let mut stops = stops.to_vec();
        let omega_cap = heading
            .keyframes
            .iter()
            .filter_map(|key| key.max_turn_rate_rad_s)
            .filter(|cap| cap.is_finite() && *cap > 0.0)
            .fold(heading.max_angular_velocity_rad_s, f64::min);
        // Authored turns interpolate between heading events. Geometric samples
        // constrain face-travel headings, but do not set braking deadlines.
        let (mut points, unwrapped) = match found {
            Some(found) => found,
            None => {
                let (points, unwrapped, _) =
                    Self::face_travel_anchors(&self.samples, heading, omega_cap, &stops);
                (points, unwrapped)
            }
        };
        for _ in 0..128 {
            let interpolate = if unwrapped {
                AngularProfile::from_unwrapped
            } else {
                AngularProfile::interpolated
            };
            let profile = interpolate(
                &points,
                heading.initial_angular_velocity_rad_s,
                heading.max_angular_acceleration_rad_s2,
                omega_cap,
                &stops,
            );
            let scale = profile.required_scale();
            if !scale.is_finite() || !profile.duration_s().is_finite() {
                self.invalidate_angular_timing(heading);
                return false;
            }
            if scale <= 1.0 + 1e-12 {
                let prefix = (heading.initial_angular_velocity_rad_s.abs() - omega_cap).max(0.0)
                    / heading.max_angular_acceleration_rad_s2;
                if prefix > 1e-9 {
                    if preserve_carry {
                        return false;
                    }
                    for sample in &mut self.samples {
                        sample.time_s += prefix;
                    }
                    if let Some(first) = self.samples.first().copied() {
                        self.samples.insert(
                            0,
                            TrajectorySample {
                                time_s: 0.0,
                                velocity: Vector2d::new(0.0, 0.0),
                                acceleration: Vector2d::new(0.0, 0.0),
                                target_heading_rad: heading.start_heading_rad,
                                ..first
                            },
                        );
                        self.spline_prefix_samples += 1;
                    }
                    self.duration_s += prefix;
                }
                bake_angular_profile(&mut self.samples, &profile);
                self.angular_profile = Some(profile);
                return true;
            }
            if preserve_carry
                && self
                    .samples
                    .first()
                    .into_iter()
                    .chain(self.samples.last())
                    .any(|sample| sample.velocity.magnitude() > 1e-9)
            {
                return false;
            }
            let scale = scale.max(1.01) * (1.0 + 1e-12);
            for sample in &mut self.samples {
                sample.time_s *= scale;
                sample.velocity = sample.velocity.scale(1.0 / scale);
                sample.acceleration = sample.acceleration.scale(1.0 / scale.powi(2));
            }
            self.duration_s *= scale;
            for (time, rate) in &mut stops {
                *time *= scale;
                *rate /= scale;
            }
            for (time, _) in &mut points {
                *time *= scale;
            }
        }
        self.invalidate_angular_timing(heading);
        false
    }

    /// Build a trajectory from a spline and constraints.
    ///
    /// `samples_per_segment` controls how finely the spline is discretized
    /// for velocity profiling. Higher is more accurate, slower to build.
    /// 50 per segment is typically enough, a 3m segment at 50 samples
    /// gives ~6cm resolution, well below drivetrain tracking accuracy.
    pub fn build(
        spline: &Spline,
        constraints: TrajectoryConstraints,
        samples_per_segment: impl Into<Sampling>,
        heading: &HeadingSpec,
    ) -> Self {
        let samples_per_segment: Sampling = samples_per_segment.into();
        Self::build_with_speed_zones(spline, constraints, samples_per_segment, &[], heading)
    }

    pub(crate) fn profile_bound(
        spline: &Spline,
        mut constraints: TrajectoryConstraints,
        samples_per_segment: impl Into<Sampling>,
        heading: &HeadingSpec,
    ) -> Option<ProfileBound> {
        let samples_per_segment: Sampling = samples_per_segment.into();
        if heading.face_travel || !heading.is_normalized() || !spline.turn_merges.is_empty() {
            return None;
        }
        if heading.acceleration_is_bounded() && AngularProfile::prefix_duration(heading) > 0.0 {
            constraints.start_velocity_mps = 0.0;
        }
        let samples = sample_spline(spline, samples_per_segment);
        let ceilings = Self::speed_ceilings(
            &samples,
            constraints,
            &[],
            &[],
            PointSpeedCaps::Positions(&[]),
            None,
        );
        let speeds = velocity_profile_resumed(&samples, constraints, ceilings, None, None, None);
        let duration_s = samples
            .windows(2)
            .zip(speeds.windows(2))
            .map(|(points, speeds)| {
                let average = 0.5 * (speeds[0] + speeds[1]);
                if average > 1e-9 {
                    (points[1].arc_length_m - points[0].arc_length_m) / average
                } else {
                    0.0
                }
            })
            .sum();
        Some(ProfileBound {
            samples,
            speeds,
            duration_s,
        })
    }

    pub(crate) fn finish_profile_bound(
        spline: &Spline,
        constraints: TrajectoryConstraints,
        samples_per_segment: impl Into<Sampling>,
        heading: &HeadingSpec,
        kept: Option<&IntervalBounds>,
        bound: ProfileBound,
    ) -> Option<Self> {
        let samples_per_segment: Sampling = samples_per_segment.into();
        Self::build_profiled_prepared::<true>(
            spline,
            constraints,
            samples_per_segment,
            &[],
            PointSpeedCaps::Positions(&[]),
            None,
            heading,
            kept,
            None,
            Some(bound),
        )
        .ok()
    }

    /// Lower bound on an uncrossed holonomic profile's duration. Interval
    /// constraints and heading timing only lower the speeds of these first
    /// reachability passes. A slower bound cannot beat an existing profile.
    /// A later complete profile can resume the grid and passes kept here.
    pub(crate) fn duration_lower_bound(
        spline: &Spline,
        mut constraints: TrajectoryConstraints,
        samples_per_segment: impl Into<Sampling>,
        heading: &HeadingSpec,
        reuse: Option<&crate::plan_reuse::PlanReuse>,
    ) -> f64 {
        let samples_per_segment: Sampling = samples_per_segment.into();
        if heading.face_travel || !heading.is_normalized() || !spline.turn_merges.is_empty() {
            return 0.0;
        }
        let kept = reuse.map(|reuse| {
            let inputs = crate::plan_reuse::ProfileInputs::of(
                constraints,
                samples_per_segment,
                &[],
                &PointSpeedCaps::Positions(&[]),
                None,
            );
            (reuse, reuse.grid(spline, samples_per_segment), inputs)
        });
        let sampled;
        let samples = match &kept {
            Some((_, grid, _)) => &grid.samples,
            None => {
                sampled = sample_spline(spline, samples_per_segment);
                &sampled
            }
        };
        let resumed = kept
            .as_ref()
            .and_then(|(reuse, grid, inputs)| reuse.resumable(grid, inputs));
        if heading.acceleration_is_bounded() && AngularProfile::prefix_duration(heading) > 0.0 {
            constraints.start_velocity_mps = 0.0;
        }
        let ceiling = resumed.as_ref().and_then(Resume::ceiling).map_or_else(
            || {
                Self::speed_ceilings(
                    samples,
                    constraints,
                    &[],
                    &[],
                    PointSpeedCaps::Positions(&[]),
                    None,
                )
            },
            <[f64]>::to_vec,
        );
        let mut trace = kept.as_ref().map(|_| ProfilePass::default());
        let speeds = velocity_profile_resumed(
            samples,
            constraints,
            ceiling,
            resumed.as_ref().and_then(|resumed| resumed.pass(0)),
            trace.as_mut(),
            None,
        );
        let bound = samples
            .windows(2)
            .zip(speeds.windows(2))
            .map(|(points, speeds)| {
                let average = 0.5 * (speeds[0] + speeds[1]);
                if average > 1e-9 {
                    (points[1].arc_length_m - points[0].arc_length_m) / average
                } else {
                    0.0
                }
            })
            .sum();
        if let (Some((reuse, grid, inputs)), Some(trace)) = (kept, trace) {
            reuse.keep_profile(grid, inputs, [trace, ProfilePass::default()]);
        }
        bound
    }

    /// Build with `(shape, max_speed_mps)` region limits. Both ends of every
    /// sampled interval crossing a region receive its cap, so interpolated
    /// motion obeys the limit even when the region is narrower than the grid.
    pub fn build_with_speed_zones(
        spline: &Spline,
        constraints: TrajectoryConstraints,
        samples_per_segment: impl Into<Sampling>,
        speed_zones: &[(Shape, f64)],
        heading: &HeadingSpec,
    ) -> Self {
        let samples_per_segment: Sampling = samples_per_segment.into();
        Self::build_profiled(
            spline,
            constraints,
            samples_per_segment,
            speed_zones,
            PointSpeedCaps::Positions(&[]),
            None,
            heading,
        )
    }

    /// differential-feasible build for a tank/non-holonomic drivetrain with the
    /// given `track_m` (distance between left/right wheels). On top of the normal
    /// limits it caps velocity by the wheel-speed-vs-curvature constraint: at
    /// curvature κ the outer wheel runs at `v·(1 + |κ|·track/2)`, so to keep it
    /// within the chassis `max_velocity_mps` (the max wheel speed) the chassis
    /// speed is capped at `max_velocity_mps / (1 + |κ|·track/2)`. The robot
    /// therefore slows through curves exactly enough that the outer wheel never
    /// saturates, the trajectory is executable by a tank. Pair with the RAMSETE
    /// `DifferentialFollower`.
    pub fn build_differential(
        spline: &Spline,
        constraints: TrajectoryConstraints,
        samples_per_segment: impl Into<Sampling>,
        speed_zones: &[(Shape, f64)],
        track_m: f64,
        heading: &HeadingSpec,
    ) -> Self {
        let samples_per_segment: Sampling = samples_per_segment.into();
        Self::build_profiled(
            spline,
            constraints,
            samples_per_segment,
            speed_zones,
            PointSpeedCaps::Positions(&[]),
            Some(track_m.max(0.0)),
            heading,
        )
    }

    /// how far a point cap may sit from the nearest sample and still be applied.
    /// a via is a spline knot, so the profiler samples it exactly and the real
    /// distance is float dust; the tolerance only has to survive a
    /// `Straight`-mode polyline and a coarse grid. Anything farther is not this
    /// trajectory's via (a progressive head that stopped short of it, or a
    /// replan that already drove past it) and must not brake for it.
    const POINT_CAP_SNAP_M: f64 = 0.15;

    /// Profile with `(position, max_speed_mps)` point caps for interior
    /// `Arrival.through(f)` junctions in merged trajectories. The forward and
    /// backward passes propagate each clamped sample into acceleration and
    /// deceleration limits on its neighbors.
    pub(crate) fn build_profiled(
        spline: &Spline,
        constraints: TrajectoryConstraints,
        samples_per_segment: impl Into<Sampling>,
        speed_zones: &[(Shape, f64)],
        point_caps: PointSpeedCaps<'_>,
        differential_track_m: Option<f64>,
        heading: &HeadingSpec,
    ) -> Self {
        let samples_per_segment: Sampling = samples_per_segment.into();
        Self::build_profiled_kept(
            spline,
            constraints,
            samples_per_segment,
            speed_zones,
            point_caps,
            differential_track_m,
            heading,
            None,
            None,
        )
    }

    /// [`Self::build_profiled`], each sample interval's bisected speed bound
    /// taken from or kept in `kept` ([`IntervalBounds`]), and the sample
    /// grid, ceilings and passes taken from or kept in `reuse`
    /// ([`crate::plan_reuse::PlanReuse`]).
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn build_profiled_kept(
        spline: &Spline,
        constraints: TrajectoryConstraints,
        samples_per_segment: impl Into<Sampling>,
        speed_zones: &[(Shape, f64)],
        point_caps: PointSpeedCaps<'_>,
        differential_track_m: Option<f64>,
        heading: &HeadingSpec,
        kept: Option<&IntervalBounds>,
        reuse: Option<&crate::plan_reuse::PlanReuse>,
    ) -> Self {
        let samples_per_segment: Sampling = samples_per_segment.into();
        Self::try_build_profiled_kept(
            spline,
            constraints,
            samples_per_segment,
            speed_zones,
            point_caps,
            differential_track_m,
            heading,
            kept,
            reuse,
        )
        .expect("trajectory wheel certification failed")
    }

    #[allow(clippy::too_many_arguments)]
    pub(crate) fn try_build_profiled_kept(
        spline: &Spline,
        constraints: TrajectoryConstraints,
        samples_per_segment: impl Into<Sampling>,
        speed_zones: &[(Shape, f64)],
        point_caps: PointSpeedCaps<'_>,
        differential_track_m: Option<f64>,
        heading: &HeadingSpec,
        kept: Option<&IntervalBounds>,
        reuse: Option<&crate::plan_reuse::PlanReuse>,
    ) -> Result<Self, mecanum::CertifyError> {
        let samples_per_segment: Sampling = samples_per_segment.into();
        Self::build_profiled_prepared::<false>(
            spline,
            constraints,
            samples_per_segment,
            speed_zones,
            point_caps,
            differential_track_m,
            heading,
            kept,
            reuse,
            None,
        )
    }

    /// [`Self::build_profiled_pass`], then for a mecanum drivetrain
    /// ([`MecanumLimits`]) a second profile under the wheel-speed limits the
    /// first one's headings imply. The first profile's heading at each
    /// point of the path gives the direction of travel relative to the
    /// robot and the turn per meter there; the second caps each point's
    /// speed so the fastest wheel stays within its limit, and scales the
    /// acceleration limit by the direction. A heading that changes with
    /// distance along the path keeps its turn per meter when the speed
    /// drops, so the second profile's headings fall where the first one's
    /// did and its caps hold for them. Swerve and differential drives take
    /// the first profile unchanged.
    #[allow(clippy::too_many_arguments)]
    fn build_profiled_prepared<const PREPARED: bool>(
        spline: &Spline,
        constraints: TrajectoryConstraints,
        samples_per_segment: Sampling,
        speed_zones: &[(Shape, f64)],
        point_caps: PointSpeedCaps<'_>,
        differential_track_m: Option<f64>,
        heading: &HeadingSpec,
        kept: Option<&IntervalBounds>,
        reuse: Option<&crate::plan_reuse::PlanReuse>,
        prepared: Option<ProfileBound>,
    ) -> Result<Self, mecanum::CertifyError> {
        let mecanum = constraints
            .mecanum
            .filter(|_| differential_track_m.is_none());
        let mut constraints = constraints;
        if let Some(limits) = mecanum {
            constraints.max_velocity_mps *= 1.0 - limits.sanitized().margin;
            constraints.max_acceleration_mps2 *= 1.0 - limits.sanitized().margin;
        }
        // The wheels bound turning on their own: turning in place reaches
        // their speed limit at `max_velocity / k` and their acceleration
        // limit at `max_acceleration / k`. A bounded angular acceleration
        // also keeps the turn rate continuous, which a wheel's acceleration
        // needs.
        let turn_capped;
        let heading = match mecanum {
            Some(limits) if limits.turn_radius_m > 0.0 => {
                let rate = constraints.max_velocity_mps / limits.turn_radius_m;
                let acceleration = constraints.max_acceleration_mps2 / limits.turn_radius_m;
                let mut capped = heading.clone();
                if capped.max_angular_velocity_rad_s > rate {
                    capped = capped.with_max_angular_velocity(rate);
                }
                if acceleration.is_finite()
                    && acceleration > 0.0
                    && capped.max_angular_acceleration_rad_s2 > acceleration
                {
                    capped = capped.with_max_angular_acceleration(acceleration);
                }
                turn_capped = capped;
                &turn_capped
            }
            _ => heading,
        };
        if let Some(mecanum) =
            mecanum.filter(|_| !heading.face_travel && !heading.planned_aims.is_empty())
        {
            let samples = sample_spline(spline, samples_per_segment);
            if samples.len() >= 2 && samples.last().unwrap().arc_length_m > 1e-9 {
                let ceilings = Self::speed_ceilings(
                    &samples,
                    constraints,
                    &point_caps.knot_indices(spline, samples_per_segment),
                    speed_zones,
                    point_caps,
                    differential_track_m,
                );
                let mut distance = aims::DistanceHeading::new(
                    spline,
                    samples_per_segment,
                    &samples,
                    heading,
                    constraints,
                    &ceilings,
                );
                let pass = distance.pass(&samples, constraints, mecanum.sanitized());
                let translation_heading = HeadingSpec::hold(heading.start_heading_rad);
                let mut trajectory = Self::build_profiled_pass::<false>(
                    spline,
                    constraints,
                    samples_per_segment,
                    speed_zones,
                    point_caps,
                    differential_track_m,
                    &translation_heading,
                    kept,
                    None,
                    None,
                    Some(&pass),
                    &WholeLegCap::default(),
                );
                let mut head_spec = HeadingSpec::hold(heading.start_heading_rad)
                    .with_max_angular_velocity(distance.head_cap)
                    .with_max_angular_acceleration(heading.max_angular_acceleration_rad_s2);
                head_spec.initial_angular_velocity_rad_s = heading.initial_angular_velocity_rad_s;
                head_spec.keyframes.push(crate::rotation::RotationKeyframe {
                    at_fraction: 1.0,
                    angle_rad: distance.head_angle,
                    max_turn_rate_rad_s: None,
                    max_turn_acceleration_rad_s2: None,
                });
                let head_time = if constraints.start_velocity_mps <= 1e-9 {
                    AngularProfile::required_duration(&head_spec)
                } else {
                    0.0
                };
                let head = AngularProfile::authored(&head_spec, head_time);
                for (point, sample) in distance.clock.iter_mut().zip(&mut trajectory.samples) {
                    sample.time_s += head_time;
                    point.time = sample.time_s;
                    point.speed = sample.velocity.magnitude();
                }
                let end_time = distance.end_time();
                let last_heading = distance.at(end_time).0;
                let (target, cap) = distance.final_target();
                let mut tail_spec = HeadingSpec::hold(last_heading)
                    .with_max_angular_velocity(cap)
                    .with_max_angular_acceleration(heading.max_angular_acceleration_rad_s2);
                if constraints.end_velocity_mps <= 1e-9 {
                    tail_spec.keyframes.push(crate::rotation::RotationKeyframe {
                        at_fraction: 1.0,
                        angle_rad: target,
                        max_turn_rate_rad_s: None,
                        max_turn_acceleration_rad_s2: None,
                    });
                }
                let tail_time = AngularProfile::required_duration(&tail_spec);
                let tail = AngularProfile::authored(&tail_spec, tail_time);
                let profile = AngularProfile::with_distance(distance, head, tail);
                bake_angular_profile(&mut trajectory.samples, &profile);
                if head_time > 0.0 {
                    trajectory.samples.insert(
                        0,
                        TrajectorySample {
                            time_s: 0.0,
                            target_heading_rad: heading.start_heading_rad,
                            velocity: Vector2d::new(0.0, 0.0),
                            acceleration: Vector2d::new(0.0, 0.0),
                            ..trajectory.samples[0]
                        },
                    );
                    trajectory.spline_prefix_samples = 1;
                }
                if tail_time > 0.0 {
                    let last = *trajectory.samples.last().unwrap();
                    trajectory.samples.push(TrajectorySample {
                        time_s: end_time + tail_time,
                        target_heading_rad: profile.at(end_time + tail_time).0,
                        velocity: Vector2d::new(0.0, 0.0),
                        acceleration: Vector2d::new(0.0, 0.0),
                        ..last
                    });
                }
                trajectory.duration_s = end_time + tail_time;
                trajectory.angular_profile = Some(profile);
                trajectory.certify_mecanum(WheelLimits {
                    mecanum: MecanumLimits {
                        reactive_heading: false,
                        ..mecanum.sanitized()
                    },
                    speed_mps: constraints.max_velocity_mps,
                    acceleration_mps2: constraints.max_acceleration_mps2,
                })?;
                return Ok(trajectory);
            }
            if let Some(aim) = heading.planned_aims.iter().rev().find(|aim| {
                aim.from_fraction == 0.0 && aim.until_fraction.map_or(true, |until| until > 0.0)
            }) {
                let mut stationary = HeadingSpec::hold(heading.start_heading_rad)
                    .with_max_angular_velocity(
                        aim.turn_rate_rad_s
                            .unwrap_or(f64::INFINITY)
                            .min(heading.max_angular_velocity_rad_s),
                    )
                    .with_max_angular_acceleration(heading.max_angular_acceleration_rad_s2);
                stationary.initial_angular_velocity_rad_s = heading.initial_angular_velocity_rad_s;
                stationary
                    .keyframes
                    .push(crate::rotation::RotationKeyframe {
                        at_fraction: 1.0,
                        angle_rad: aim.point.map_or(aim.angle_rad, |point| {
                            if (point.x_m - samples[0].position.x_m)
                                .hypot_p(point.y_m - samples[0].position.y_m)
                                <= aim.freeze_radius_m.max(1e-8)
                            {
                                heading.start_heading_rad
                            } else {
                                crate::aim::point_heading(samples[0].position, point)
                            }
                        }),
                        max_turn_rate_rad_s: None,
                        max_turn_acceleration_rad_s2: None,
                    });
                let mut trajectory = Self::build_profiled_pass::<false>(
                    spline,
                    constraints,
                    samples_per_segment,
                    speed_zones,
                    point_caps,
                    differential_track_m,
                    &stationary,
                    kept,
                    None,
                    None,
                    None,
                    &WholeLegCap::default(),
                );
                trajectory.certify_mecanum(WheelLimits {
                    mecanum: MecanumLimits {
                        reactive_heading: false,
                        ..mecanum.sanitized()
                    },
                    speed_mps: constraints.max_velocity_mps,
                    acceleration_mps2: constraints.max_acceleration_mps2,
                })?;
                return Ok(trajectory);
            }
        }
        // A mecanum leg keeps the cap at its length over the turn time: the
        // fitted cap's faster first profile can read more wheel load, and the
        // tightening rounds then slow the leg past what that cap gives it.
        let whole_leg = WholeLegCap {
            length_over_turn: mecanum.is_some(),
        };
        let first = Self::build_profiled_pass::<PREPARED>(
            spline,
            constraints,
            samples_per_segment,
            speed_zones,
            point_caps,
            differential_track_m,
            heading,
            kept,
            reuse,
            prepared,
            None,
            &whole_leg,
        );
        let Some(mecanum) = mecanum else {
            return Ok(first);
        };
        Self::mecanum_profiled(
            spline,
            constraints,
            samples_per_segment,
            speed_zones,
            point_caps,
            differential_track_m,
            heading,
            kept,
            mecanum,
            first,
            &whole_leg,
        )
    }

    /// The profile `first` of a mecanum leg ([`Self::build_profiled_prepared`]),
    /// profiled again under the wheel-speed limits its headings imply and
    /// certified, its whole-leg turn cap set by `whole_leg`.
    #[allow(clippy::too_many_arguments)]
    fn mecanum_profiled(
        spline: &Spline,
        constraints: TrajectoryConstraints,
        samples_per_segment: Sampling,
        speed_zones: &[(Shape, f64)],
        point_caps: PointSpeedCaps<'_>,
        differential_track_m: Option<f64>,
        heading: &HeadingSpec,
        kept: Option<&IntervalBounds>,
        mecanum: MecanumLimits,
        first: Self,
        whole_leg: &WholeLegCap,
    ) -> Result<Self, mecanum::CertifyError> {
        let mecanum = MecanumLimits {
            reactive_heading: false,
            ..mecanum.sanitized()
        };
        let limits = WheelLimits {
            mecanum,
            speed_mps: constraints.max_velocity_mps,
            acceleration_mps2: constraints.max_acceleration_mps2,
        };
        let samples = sample_spline(spline, samples_per_segment);
        let Some(mut pass) =
            MecanumPass::of(&first, &samples, constraints.max_velocity_mps, mecanum)
        else {
            let mut first = first;
            first.certify_mecanum(limits)?;
            return Ok(first);
        };
        let profile = |pass: &MecanumPass| {
            Self::build_profiled_pass::<false>(
                spline,
                constraints,
                samples_per_segment,
                speed_zones,
                point_caps,
                differential_track_m,
                heading,
                kept,
                None,
                None,
                Some(pass),
                whole_leg,
            )
        };
        let mut second = profile(&pass);
        // Where the certification still reads a load, the profile slows that
        // stretch of the path and profiles again, so the heading profile is
        // rebuilt on the slower clock; whatever load is left slows the whole
        // trajectory.
        for _ in 0..MECANUM_REFINE_ROUNDS {
            if !pass.tighten(&second, &samples, limits) {
                break;
            }
            second = profile(&pass);
        }
        if let Some(profile) = &second.angular_profile {
            let scale = profile.required_scale();
            if scale > 1.0 + 1e-12 && scale.is_finite() {
                second.slow_uniformly(scale * (1.0 + 1e-9));
            }
        }
        second.certify_mecanum(limits)?;
        Ok(second)
    }

    /// One profile of a spline. `mecanum` adds a mecanum drivetrain's
    /// per-sample speed caps and acceleration scales ([`MecanumPass`]).
    #[allow(clippy::too_many_arguments)]
    fn build_profiled_pass<const PREPARED: bool>(
        spline: &Spline,
        constraints: TrajectoryConstraints,
        samples_per_segment: Sampling,
        speed_zones: &[(Shape, f64)],
        point_caps: PointSpeedCaps<'_>,
        differential_track_m: Option<f64>,
        heading: &HeadingSpec,
        kept: Option<&IntervalBounds>,
        reuse: Option<&crate::plan_reuse::PlanReuse>,
        prepared: Option<ProfileBound>,
        mecanum: Option<&MecanumPass>,
        whole_leg: &WholeLegCap,
    ) -> Self {
        // Ordinary profiles compile without the duration-bound resume state.
        let (prepared_samples, mut prepared_speeds) = if PREPARED {
            prepared.map(|bound| (bound.samples, bound.speeds)).unzip()
        } else {
            (None, None)
        };
        let module_ceiling =
            Self::face_travel_module_speed(heading, &constraints, differential_track_m);
        let kept_work = reuse.map(|reuse| {
            let inputs = crate::plan_reuse::ProfileInputs::of(
                constraints,
                samples_per_segment,
                speed_zones,
                &point_caps,
                differential_track_m,
            )
            .with_module_ceiling(module_ceiling);
            (reuse, reuse.grid(spline, samples_per_segment), inputs)
        });
        let resumed = kept_work
            .as_ref()
            .and_then(|(reuse, grid, inputs)| reuse.resumable(grid, inputs));
        let mut traces = kept_work
            .as_ref()
            .map(|_| [ProfilePass::default(), ProfilePass::default()]);
        let trajectory = 'built: {
            // Callers outside the FFI may pass an unnormalized spec; normalizing
            // again is idempotent.
            let heading: Cow<'_, HeadingSpec> = if differential_track_m.is_some() {
                Cow::Owned(HeadingSpec::face_travel(heading.start_heading_rad))
            } else if heading.is_normalized() {
                Cow::Borrowed(heading)
            } else {
                Cow::Owned(heading.clone().normalized())
            };
            let heading = if differential_track_m.is_none() && heading.targets_from_its_start() {
                let mut keyed = heading.into_owned();
                keyed.face_travel = false;
                Cow::Owned(keyed)
            } else {
                heading
            };

            // step 1: discretize the spline into sample points with position,
            // curvature, and arc-length-from-start. This is the grid the
            // velocity profile operates on.
            let sampled;
            let samples: &[SpatialSample] = match (&kept_work, &prepared_samples) {
                (Some((_, grid, _)), _) => &grid.samples,
                (_, Some(samples)) => samples,
                (None, None) => {
                    sampled = sample_spline(spline, samples_per_segment);
                    &sampled
                }
            };
            // A leg that covers no distance has no travel to face: it holds
            // its start heading, or turns in place through its rotation
            // targets.
            let heading = if (heading.acceleration_is_bounded() || heading.turns_from_travel())
                && differential_track_m.is_none()
                && heading.face_travel
                && samples
                    .last()
                    .is_some_and(|sample| sample.arc_length_m <= 1e-9)
            {
                let mut stationary = heading.into_owned();
                stationary.face_travel = false;
                Cow::Owned(stationary)
            } else {
                heading
            };
            let shares = (differential_track_m.is_none()
                && constraints.mecanum.is_none()
                && !heading.holds_enabled())
            .then(|| Self::module_speed_shares(samples, &constraints, &heading))
            .flatten();
            let (heading, module_caps, spin_down) = match shares {
                Some(shares) => (Cow::Owned(shares.heading), shares.caps, shares.spin_down),
                None => (heading, Vec::new(), None),
            };
            let bounded_heading =
                heading.acceleration_is_bounded() && differential_track_m.is_none();
            let configured_max_velocity = constraints.max_velocity_mps;
            let mut constraints = constraints;
            let angular_duration = if bounded_heading && !heading.face_travel {
                AngularProfile::required_duration(&heading)
            } else {
                0.0
            };
            let angular_prefix = if bounded_heading {
                if heading.face_travel {
                    let mut initial = heading.clone().into_owned();
                    initial.keyframes.clear();
                    AngularProfile::prefix_duration(&initial)
                } else {
                    AngularProfile::prefix_duration(&heading)
                }
            } else {
                0.0
            };
            if angular_prefix > 0.0 {
                constraints.start_velocity_mps = 0.0;
            }

            let mut v_profile = if let Some(mut speeds) = prepared_speeds.take() {
                crate::worker_pool::stop_if_cancelled();
                constrain_velocity_intervals_resumed(
                    samples,
                    constraints,
                    &mut speeds,
                    kept,
                    None,
                    None,
                );
                speeds
            } else {
                let ceiling = resumed.as_ref().and_then(Resume::ceiling);
                let mut v_ceiling = match ceiling {
                    Some(kept) => kept.to_vec(),
                    None => Self::speed_ceilings(
                        samples,
                        constraints,
                        &point_caps.knot_indices(spline, samples_per_segment),
                        speed_zones,
                        point_caps,
                        differential_track_m,
                    ),
                };
                if let Some(mecanum) = mecanum {
                    for (ceiling, cap) in v_ceiling.iter_mut().zip(&mecanum.ceiling) {
                        *ceiling = ceiling.min(*cap);
                    }
                }
                if let Some(module) = module_ceiling {
                    // The turn rate between samples follows the sharper
                    // curvature of the two, and the heading turns by at most
                    // half a turn between them. A path that doubles back can
                    // put a sample on its tip, where the curvature is a
                    // million per meter over a micrometer of path.
                    for (i, ceiling) in v_ceiling.iter_mut().enumerate() {
                        let curvature = samples[i.saturating_sub(1)..(i + 2).min(samples.len())]
                            .windows(2)
                            .map(|pair| {
                                let ds = pair[1].arc_length_m - pair[0].arc_length_m;
                                let sharper = pair[0].curvature.abs().max(pair[1].curvature.abs());
                                sharper.min(std::f64::consts::PI / ds.max(0.0))
                            })
                            .fold(0.0, f64::max);
                        *ceiling =
                            ceiling.min(module.speed_mps / (1.0 + curvature * module.radius_m));
                    }
                }
                // Steps 3-4: accelerate forward and brake backward in the ceiling buffer.
                // A plan nothing will read stops here, before the profile takes the
                // shared interval memo.
                crate::worker_pool::stop_if_cancelled();
                profile_pass_scaled(
                    samples,
                    constraints,
                    v_ceiling,
                    kept,
                    resumed.as_ref().and_then(|resumed| resumed.pass(0)),
                    traces.as_mut().map(|traces| &mut traces[0]),
                    mecanum,
                )
            };
            let mut module_capped = false;
            if let Some(slowed) = spin_down {
                let start = samples[0].arc_length_m;
                for (sample, velocity) in samples.iter().zip(v_profile.iter_mut()) {
                    let driven = sample.arc_length_m - start;
                    let cap = slowed.cap_at(driven).max(1e-3);
                    if driven <= slowed.distance_m && *velocity > cap {
                        *velocity = cap;
                        module_capped = true;
                    }
                }
            }
            for (i, velocity) in v_profile.iter_mut().enumerate() {
                let before = samples[i.saturating_sub(1)].arc_length_m;
                let after = samples[(i + 1).min(samples.len() - 1)].arc_length_m;
                for &(from_m, to_m, cap) in &module_caps {
                    if after > from_m && before < to_m && *velocity > cap {
                        *velocity = cap;
                        module_capped = true;
                    }
                }
            }
            let mut capped = false;
            // the profile a ramped whole-leg cap was taken from, its ends'
            // speeds and its constant-cap floor, kept until the profile pass
            // shows whether the ends survive
            let mut ramped: Option<(Vec<f64>, f64, f64, f64)> = None;
            if angular_duration > 0.0 {
                let duration: f64 = samples
                    .windows(2)
                    .zip(v_profile.windows(2))
                    .map(|(points, speeds)| {
                        let average = 0.5 * (speeds[0] + speeds[1]);
                        if average > if bounded_heading { 0.0 } else { 1e-9 } {
                            (points[1].arc_length_m - points[0].arc_length_m) / average
                        } else {
                            0.0
                        }
                    })
                    .sum();
                // Keyframes sit at fractions of distance, which reach the
                // clock unevenly: a fast stretch spends less time than its
                // share of the distance. Each stretch between keyframes that
                // is short of its turn is capped at its length over that
                // turn's time, so one capped pass fits every turn and the
                // rest of the leg keeps its speed. A spec with no interior
                // keyframe caps the leg's middle at the highest speed that
                // still gives it the required duration, under ramps that keep
                // the speeds it enters and leaves at ([`ramped_leg_cap`]),
                // or the whole leg ([`whole_leg_cap`]) where the ramps alone
                // are too fast.
                let caps = Self::keyframe_stretch_caps(
                    samples,
                    &v_profile,
                    &heading,
                    !(whole_leg.length_over_turn || length_over_turn_only()),
                );
                capped = match &caps {
                    Some(caps) => {
                        for (i, velocity) in v_profile.iter_mut().enumerate() {
                            let before = samples[i.saturating_sub(1)].arc_length_m;
                            let after = samples[(i + 1).min(samples.len() - 1)].arc_length_m;
                            for &(from_m, to_m, cap) in caps {
                                if after > from_m && before < to_m {
                                    *velocity = velocity.min(cap);
                                }
                            }
                        }
                        !caps.is_empty()
                    }
                    None => match samples.last().filter(|sample| sample.arc_length_m > 1e-9) {
                        Some(last) if duration < angular_duration => {
                            let floor = last.arc_length_m / angular_duration;
                            if whole_leg.length_over_turn || length_over_turn_only() {
                                for velocity in &mut v_profile {
                                    *velocity = velocity.min(floor);
                                }
                            } else {
                                let ramps = end_ramps(samples, &v_profile, &constraints);
                                match ramped_leg_cap(
                                    samples,
                                    &v_profile,
                                    &ramps,
                                    floor,
                                    angular_duration,
                                ) {
                                    Some(cap) => {
                                        ramped = Some((
                                            v_profile.clone(),
                                            v_profile[0],
                                            v_profile[v_profile.len() - 1],
                                            floor,
                                        ));
                                        for (velocity, ramp) in v_profile.iter_mut().zip(&ramps) {
                                            *velocity = velocity.min(cap.max(*ramp));
                                        }
                                    }
                                    None => {
                                        let cap = whole_leg_cap(
                                            samples,
                                            &v_profile,
                                            floor,
                                            angular_duration,
                                        );
                                        for velocity in &mut v_profile {
                                            *velocity = velocity.min(cap);
                                        }
                                    }
                                }
                            }
                            true
                        }
                        _ => false,
                    },
                };
            }
            if capped || module_capped {
                v_profile = profile_pass_scaled(
                    samples,
                    constraints,
                    v_profile,
                    kept,
                    resumed.as_ref().and_then(|resumed| resumed.pass(1)),
                    traces.as_mut().map(|traces| &mut traces[1]),
                    mecanum,
                );
            }
            // A ramped leg hands its ends' speeds to the junctions beside it,
            // which plan both sides again until the speeds agree. Where the
            // profile pass takes any of an end's speed away (a module share
            // that clips the first sample ahead of a tightening curve
            // brakes it by a millimetre per second), every round would ask
            // for that little less and never settle, so the leg keeps the
            // constant cap, whose ends do not move with the speeds asked.
            if let Some((profile, first, last, floor)) = ramped {
                let lost = |speed: f64, kept: f64| speed < kept - 1e-9;
                if lost(v_profile[0], first) || lost(v_profile[v_profile.len() - 1], last) {
                    let cap = whole_leg_cap(samples, &profile, floor, angular_duration);
                    let capped_profile: Vec<f64> =
                        profile.iter().map(|velocity| velocity.min(cap)).collect();
                    v_profile = profile_pass_scaled(
                        samples,
                        constraints,
                        capped_profile,
                        kept,
                        None,
                        traces.as_mut().map(|traces| &mut traces[1]),
                        mecanum,
                    );
                }
            }
            // Within a [`StartTurnAtRest`] scope a leg that starts at rest
            // faces its travel from its first sample and turns in place to
            // it first ([`Trajectory::prepend_stationary_heading`]).
            let turn_at_rest = (bounded_heading
                && heading.face_travel
                && !start_turn_lags()
                && heading.initial_angular_velocity_rad_s == 0.0
                && constraints.start_velocity_mps <= 1e-9)
                .then(|| {
                    samples
                        .iter()
                        .find(|sample| sample.length > 1e-9)
                        .map(|sample| sample.tangent.dy_m.atan2_p(sample.tangent.dx_m))
                })
                .flatten()
                .filter(|departure| wrap_pi(departure - heading.start_heading_rad).abs() > 1e-9)
                .map(|departure| (heading.start_heading_rad, departure));
            let heading = match turn_at_rest {
                Some((_, departure)) => {
                    let mut aligned = heading.into_owned();
                    aligned.start_heading_rad = departure;
                    Cow::Owned(aligned)
                }
                None => heading,
            };
            let mut retimed_anchors = None;
            let mut travel_headings = TravelHeadings::default();
            if bounded_heading && heading.face_travel {
                (v_profile, retimed_anchors) = Self::retime_face_travel(
                    samples,
                    constraints,
                    v_profile,
                    &heading,
                    kept,
                    mecanum,
                    &mut travel_headings,
                );
            }

            // step 5: integrate dt along the path.
            let mut trajectory_samples = timed_samples(samples, &v_profile, bounded_heading);

            if !heading.face_travel
                && heading.planned_aims.is_empty()
                && heading
                    .keyframes
                    .iter()
                    .all(|keyframe| keyframe.angle_rad == heading.start_heading_rad)
                && heading.initial_angular_velocity_rad_s == 0.0
                && differential_track_m.is_none()
            {
                Self::merge_turn_profiles(
                    spline,
                    constraints,
                    samples_per_segment,
                    speed_zones,
                    kept,
                    &mut trajectory_samples,
                );
            }

            // a pure turn has no translational clock. Give each angular interval
            // enough time for its capped shortest-angle turn; an unbounded cap
            // still needs a nonzero interval for the heading samples.
            if !bounded_heading
                && !heading.face_travel
                && !heading.keyframes.is_empty()
                && trajectory_samples
                    .last()
                    .is_some_and(|s| s.arc_length_m <= 1e-9)
                && trajectory_samples.len() > 1
            {
                let mut duration = 0.0_f64;
                let mut previous_fraction = 0.0;
                let mut previous_angle = heading.start_heading_rad;
                for keyframe in &heading.keyframes {
                    let delta = wrap_pi(keyframe.angle_rad - previous_angle).abs();
                    let fraction = keyframe.at_fraction - previous_fraction;
                    if fraction > 1e-9 && delta > 1e-9 {
                        let cap = keyframe
                            .max_turn_rate_rad_s
                            .unwrap_or(f64::INFINITY)
                            .min(heading.max_angular_velocity_rad_s);
                        duration = duration.max((delta / cap).max(0.02) / fraction);
                    }
                    previous_fraction = keyframe.at_fraction;
                    previous_angle = keyframe.angle_rad;
                }
                if duration > 0.0 && duration.is_finite() {
                    let intervals = (trajectory_samples.len() - 1) as f64;
                    let position = trajectory_samples[0].position;
                    for (i, sample) in trajectory_samples.iter_mut().enumerate() {
                        sample.time_s = duration * i as f64 / intervals;
                        sample.position = position;
                        sample.velocity = Vector2d::new(0.0, 0.0);
                        sample.arc_length_m = 0.0;
                    }
                }
            }

            if bounded_heading
                && !heading.face_travel
                && angular_duration.is_finite()
                && trajectory_samples
                    .last()
                    .is_some_and(|sample| sample.arc_length_m <= 1e-9)
                && trajectory_samples.len() > 1
            {
                let intervals = (trajectory_samples.len() - 1) as f64;
                for (index, sample) in trajectory_samples.iter_mut().enumerate() {
                    sample.time_s = angular_duration * index as f64 / intervals;
                    sample.velocity = Vector2d::new(0.0, 0.0);
                    sample.arc_length_m = 0.0;
                }
            }

            // step 6: fill in accelerations by finite-differencing velocities.
            // Central differences for interior points; forward/backward at ends.
            for i in 0..trajectory_samples.len() {
                let accel = compute_acceleration_at(&trajectory_samples, i);
                trajectory_samples[i].acceleration = accel;
            }

            // step 7: bake the heading profile onto each sample.
            let spline_sample_indices = if differential_track_m.is_some() {
                bake_differential_headings(
                    &mut trajectory_samples,
                    samples,
                    heading.start_heading_rad,
                );
                Vec::new()
            } else {
                let indices = insert_heading_events(&mut trajectory_samples, &heading);
                bake_headings(&mut trajectory_samples, &heading, &mut travel_headings);
                indices
            };

            // a stopped pose still owes its final yaw when translation finishes
            // before a capped turn. Preserve the translation timeline and finish
            // the remaining rotation at rest. Flow-through endpoints keep their
            // authored carry velocity and cannot gain a stationary tail.
            if !bounded_heading && !heading.face_travel && constraints.end_velocity_mps <= 1e-9 {
                if let (Some(last), Some(keyframe)) =
                    (trajectory_samples.last(), heading.keyframes.last())
                {
                    let delta = wrap_pi(keyframe.angle_rad - last.target_heading_rad).abs();
                    if delta > 1e-9 && (last.time_s > 0.0 || last.arc_length_m <= 1e-9) {
                        let cap = keyframe
                            .max_turn_rate_rad_s
                            .unwrap_or(f64::INFINITY)
                            .min(heading.max_angular_velocity_rad_s);
                        let turn_time = (delta / cap).max(0.02);
                        if turn_time.is_finite() {
                            let mut end = *last;
                            end.time_s += turn_time;
                            end.target_heading_rad = wrap_pi(keyframe.angle_rad);
                            end.velocity = Vector2d::new(0.0, 0.0);
                            end.acceleration = Vector2d::new(0.0, 0.0);
                            trajectory_samples.push(end);
                        }
                    }
                }
            }

            let duration_s = trajectory_samples.last().map(|s| s.time_s).unwrap_or(0.0);
            // the angular profile schedules on this translation clock, before
            // any stationary prefix shifts it.
            let timed_heading = if bounded_heading && !heading.face_travel {
                keyframes_in_time(&heading, &trajectory_samples)
            } else {
                Cow::Borrowed(&*heading)
            };
            let angular_required = if matches!(timed_heading, Cow::Owned(_)) {
                AngularProfile::required_duration(&timed_heading)
            } else {
                angular_duration
            };

            let mut trajectory = Trajectory {
                samples: trajectory_samples,
                spline_prefix_samples: 0,
                spline_sample_indices,
                duration_s,
                max_velocity_mps: configured_max_velocity,
                max_acceleration_mps2: constraints.max_acceleration_mps2,
                angular_profile: None,
                foot_chunks: std::sync::OnceLock::new(),
                contact_kept: std::sync::OnceLock::new(),
                narrow_turn_warning: None,
                dropped_crossing: None,
            };
            if bounded_heading {
                if !angular_duration.is_finite()
                    || !angular_prefix.is_finite()
                    || !trajectory.duration_s.is_finite()
                    || (!heading.face_travel
                        && trajectory.duration_s < angular_required * (1.0 - 1e-12))
                    || (angular_prefix > 0.0
                        && trajectory.duration_s <= 0.0
                        && trajectory.arc_length_m() > 1e-9)
                {
                    trajectory.invalidate_angular_timing(&heading);
                    break 'built trajectory;
                }
                if heading.face_travel {
                    if let Some(first) = trajectory.samples.first_mut() {
                        first.target_heading_rad = heading.start_heading_rad;
                    }
                    let built = trajectory.rebuild_bounded_heading_found(
                        &heading,
                        &[],
                        retimed_anchors,
                        false,
                    );
                    if let (true, Some((start, _))) = (built, turn_at_rest) {
                        let cap = heading
                            .keyframes
                            .iter()
                            .filter_map(|key| key.max_turn_rate_rad_s)
                            .filter(|cap| cap.is_finite() && *cap > 0.0)
                            .fold(heading.max_angular_velocity_rad_s, f64::min);
                        let cap = if cap.is_finite() && cap > 0.0 {
                            cap
                        } else {
                            f64::MAX
                        };
                        if trajectory.prepend_stationary_heading(start, cap).is_none() {
                            trajectory.invalidate_angular_timing(&heading);
                        }
                    }
                } else {
                    let profile = AngularProfile::authored(&timed_heading, duration_s);
                    if angular_prefix > 0.0 {
                        for sample in &mut trajectory.samples {
                            sample.time_s += angular_prefix;
                        }
                        if let Some(first) = trajectory.samples.first().copied() {
                            trajectory.samples.insert(
                                0,
                                TrajectorySample {
                                    time_s: 0.0,
                                    velocity: Vector2d::new(0.0, 0.0),
                                    acceleration: Vector2d::new(0.0, 0.0),
                                    target_heading_rad: heading.start_heading_rad,
                                    ..first
                                },
                            );
                            trajectory.spline_prefix_samples += 1;
                        }
                        trajectory.duration_s += angular_prefix;
                    }
                    bake_angular_profile(&mut trajectory.samples, &profile);
                    trajectory.angular_profile = Some(profile);
                }
            }
            trajectory
        };
        if let (Some((reuse, grid, inputs)), Some(traces)) = (kept_work, traces) {
            reuse.keep_profile(grid, inputs, traces);
        }
        trajectory
    }

    /// The module speed a travel-facing swerve leg shares between its
    /// travel and its turn ([`crate::rotation::ModuleSpeed`]). Facing its
    /// travel, the chassis turns at `v |kappa|` on a path of curvature
    /// `kappa`, so its fastest module runs at up to `v (1 + |kappa| r)`,
    /// and each sample's ceiling is `S / (1 + |kappa| r)`. An
    /// acceleration-bounded heading leads and trails the travel direction
    /// through a bend, turning faster than `v |kappa|` for a moment; the
    /// ceiling holds the mean rate. `None` for a leg that holds or keys its
    /// heading, for a differential or mecanum drive, and without a usable
    /// module speed.
    fn face_travel_module_speed(
        heading: &HeadingSpec,
        constraints: &TrajectoryConstraints,
        differential_track_m: Option<f64>,
    ) -> Option<crate::rotation::ModuleSpeed> {
        heading.module_speed.filter(|module| {
            heading.face_travel
                && differential_track_m.is_none()
                && constraints.mecanum.is_none()
                && module.is_usable()
        })
    }

    /// Each turning stretch's share of a swerve module's speed
    /// ([`crate::rotation::ModuleSpeed`]): the turn's rate cap `w` and the
    /// translation cap `v` over the stretch between consecutive rotation
    /// targets, with `v + w r` within the module speed so the fastest module
    /// keeps up with both at every instant. A stretch of length `L` turning
    /// `d` takes the longer of `L / v(w)` and the turn's least time `T(w)`;
    /// the first rises with `w` and the second falls, so the rate where they
    /// meet, found by bisection, gives the stretch its least time, and the
    /// slowest rate whose turn still takes no longer than that time is the
    /// share it keeps, since a rate the turn never reaches under its
    /// acceleration would cap translation for nothing. Returns
    /// the spec with each such target's rate cap lowered to its share and,
    /// where the module speed carries a turn acceleration curve
    /// ([`crate::rotation::TurnAcceleration`]), its angular acceleration cap
    /// lowered to what the drive reaches at the fastest the stretch drives,
    /// `v(w)` or the speed the leg can reach over its length if lower, which
    /// also enters `T(w)`; and
    /// `(from_m, to_m, cap_mps)` for each stretch whose translation it caps
    /// below the leg's limit; `None` when the spec carries no usable module
    /// speed or nothing turns while translating. A turn in place at fraction
    /// 0 drives no wheel speed into translation and keeps its caps.
    ///
    /// A leg entered turning keeps a rate cap at or above that rate, since a
    /// start above the cap would stop the robot to slow its turn. Where the
    /// stretch would rather turn slower, holding the entry rate's share over
    /// its whole length leaves little speed to drive at, and none at
    /// `speed / radius`. Such a stretch is split where that saves more than a
    /// twentieth of its time ([`SPLIT_GAIN`]): the spin slows to rest over a
    /// short first part ([`Self::spin_down`]), a target added at the heading
    /// it stops at, and the rest of the stretch shares the module speed as a
    /// turn from rest.
    fn module_speed_shares(
        samples: &[SpatialSample],
        constraints: &TrajectoryConstraints,
        heading: &HeadingSpec,
    ) -> Option<ModuleShares> {
        use crate::rotation::angular_profile::{braking_start, required_span, turn_from};
        let module = heading
            .module_speed
            .filter(crate::rotation::ModuleSpeed::is_usable)?;
        if heading.face_travel || heading.keyframes.is_empty() {
            return None;
        }
        let (first, last) = (samples.first()?, samples.last()?);
        let length = last.arc_length_m - first.arc_length_m;
        if length <= 1e-9 {
            return None;
        }
        let travel = constraints.max_velocity_mps.min(module.speed_mps);
        let alpha_cap = heading.max_angular_acceleration_rad_s2;
        // no speed on the leg exceeds the one it reaches speeding up from the
        // faster of its ends over its whole length
        let reach = {
            let end = constraints
                .start_velocity_mps
                .abs()
                .max(constraints.end_velocity_mps.abs());
            (end * end + constraints.max_acceleration_mps2.max(0.0) * length).sqrt()
        };
        let positive = |cap: f64| if cap > 0.0 { cap } else { f64::INFINITY };
        // at the rate that takes the whole module speed the difference can
        // round to just below zero, which `slack` below would read as a
        // stretch driven in negative time
        let travel_at =
            |rate: f64| travel.min((module.speed_mps - rate * module.radius_m).max(0.0));
        // the turn's acceleration within what the drive reaches at a
        // translational speed, under an angular acceleration limit
        let alpha_under = |key_alpha: f64, speed: f64| match module.turn_acceleration {
            Some(curve) if alpha_cap.is_finite() => key_alpha.min(curve.at(speed.min(reach))),
            _ => key_alpha,
        };
        // the rate a stretch's turn between the headings `ends` keeps, from
        // `velocity` to rest, and the time that turn takes
        let share = |stretch: f64, ends: (f64, f64), velocity: f64, cap: f64, key_alpha: f64| {
            let turn_time = |rate: f64| {
                let alpha = alpha_under(key_alpha, travel_at(rate));
                required_span(
                    turn_from(ends.0, ends.1, velocity, alpha),
                    velocity,
                    rate,
                    alpha,
                )
            };
            let slack = |rate: f64| stretch / travel_at(rate) - turn_time(rate);
            let top = cap.min(module.speed_mps / module.radius_m);
            let crossing = if slack(top) <= 0.0 {
                top
            } else {
                let (mut low, mut high) = (0.0, top);
                for _ in 0..60 {
                    let middle = 0.5 * (low + high);
                    if slack(middle) <= 0.0 {
                        low = middle;
                    } else {
                        high = middle;
                    }
                }
                low.max(velocity.abs())
            };
            // a higher rate leaves less speed to drive at, and a turn that
            // slows sooner there can stop short of the half turn past which
            // `turn_from` turns on, so the entry rate can take less time
            let time_at = |rate: f64| (stretch / travel_at(rate)).max(turn_time(rate));
            let crossing = if velocity != 0.0 && time_at(velocity.abs()) < time_at(crossing) {
                velocity.abs()
            } else {
                crossing
            };
            // The crossing gives the stretch its least time, but every
            // slower rate whose turn takes no longer gives the same time:
            // past the turn's peak under its acceleration a higher cap
            // never shortens the turn, and only takes module speed from
            // translation. The rate kept is the slowest of them, found
            // by bisection on the turn time, which never rises with the
            // rate for a turn that keeps its direction.
            let least = time_at(crossing);
            let bound = least * (1.0 + 1e-9);
            // where a rate a millionth slower already turns slower, no
            // slower rate keeps the time, since the turn time of one
            // direction never falls as the rate does
            let rate = if !least.is_finite()
                || turn_time(crossing) > least
                || turn_time(crossing * (1.0 - 1e-6)) > bound
            {
                crossing
            } else {
                let (mut low, mut high) = (velocity.abs(), crossing);
                if low > 0.0 && turn_time(low) <= bound {
                    low
                } else {
                    for _ in 0..60 {
                        let middle = 0.5 * (low + high);
                        if turn_time(middle) <= bound {
                            high = middle;
                        } else {
                            low = middle;
                        }
                    }
                    high
                }
            };
            (rate, turn_time(rate))
        };
        let mut spec = heading.clone();
        let mut caps = Vec::new();
        let mut changed = false;
        let mut spin_down = None;
        // the profile slows a start above the rate cap to it before the robot
        // drives, and only an acceleration-bounded one starts at a rate
        let (braking_s, braking_rad, mut velocity) = if heading.acceleration_is_bounded() {
            braking_start(heading)
        } else {
            (0.0, 0.0, 0.0)
        };
        let (mut from, mut angle) = (0.0, heading.start_heading_rad + braking_rad);
        for index in 0..heading.keyframes.len() {
            let key = heading.keyframes[index];
            if heading
                .keyframes
                .get(index + 1)
                .is_some_and(|next| next.at_fraction == key.at_fraction)
            {
                continue;
            }
            if key.at_fraction <= 1e-9 {
                angle = key.angle_rad;
                velocity = 0.0;
                continue;
            }
            let stretch = (key.at_fraction - from) * length;
            let key_alpha = key
                .max_turn_acceleration_rad_s2
                .map_or(alpha_cap, |cap| cap.min(alpha_cap));
            let delta = turn_from(angle, key.angle_rad, velocity, key_alpha);
            let cap = positive(heading.max_angular_velocity_rad_s)
                .min(key.max_turn_rate_rad_s.map_or(f64::INFINITY, positive));
            if delta.abs() > 1e-9 && stretch > 1e-9 {
                let (mut rate, turn_s) =
                    share(stretch, (angle, key.angle_rad), velocity, cap, key_alpha);
                // the keyframe's place in `spec`, past the target a split adds
                let mut place = index + usize::from(spin_down.is_some());
                if velocity != 0.0 && rate <= velocity.abs() {
                    let acceleration = constraints.max_acceleration_mps2.max(1e-6);
                    let entry = if braking_s > 0.0 {
                        0.0
                    } else {
                        constraints.start_velocity_mps.abs()
                    };
                    // only a leg's last stretch slows for its end
                    let exit = if key.at_fraction >= 1.0 - 1e-9 {
                        constraints.end_velocity_mps.abs()
                    } else {
                        f64::INFINITY
                    };
                    let slowed = Self::spin_down(
                        samples,
                        module,
                        velocity.abs(),
                        entry,
                        travel,
                        acceleration,
                        stretch,
                        |speed| alpha_under(key_alpha, speed),
                    );
                    let stopped = angle + 0.5 * velocity * slowed.duration_s;
                    let rest = stretch - slowed.distance_m;
                    let (rest_rate, rest_turn_s) =
                        share(rest, (stopped, key.angle_rad), 0.0, cap, key_alpha);
                    let held = driving_time(stretch, entry, exit, travel_at(rate), acceleration);
                    // the rest's pace holds from the sample the first part
                    // ends at
                    let pace = travel_at(rest_rate).min(rest / rest_turn_s);
                    let rest_s = driving_time(
                        rest,
                        slowed.exit_mps.min(pace),
                        exit,
                        travel_at(rest_rate),
                        acceleration,
                    )
                    .max(rest_turn_s);
                    let split = if slowed.at_sample {
                        slowed.time_s + rest_s
                    } else {
                        // one sample interval holds the end of the first part
                        // and the start of the rest, so the slower pace of
                        // the two holds over both
                        stretch * (slowed.time_s / slowed.distance_m).max(rest_s / rest)
                    };
                    if split < SPLIT_GAIN * held.max(turn_s) {
                        let at_fraction = from + slowed.distance_m / length;
                        place += 1;
                        spec.keyframes.insert(
                            spec.keyframes
                                .partition_point(|key| key.at_fraction < at_fraction),
                            crate::rotation::RotationKeyframe {
                                at_fraction,
                                angle_rad: stopped,
                                max_turn_rate_rad_s: key.max_turn_rate_rad_s,
                                max_turn_acceleration_rad_s2: Some(slowed.alpha_rad_s2),
                            },
                        );
                        changed = true;
                        from = at_fraction;
                        rate = rest_rate;
                        spin_down = Some(slowed);
                    }
                }
                if rate > 0.0 && rate < cap {
                    spec.keyframes[place].max_turn_rate_rad_s = Some(rate);
                    changed = true;
                }
                let alpha = alpha_under(key_alpha, travel_at(rate));
                if alpha < key_alpha {
                    spec.keyframes[place].max_turn_acceleration_rad_s2 = Some(alpha);
                    changed = true;
                }
                let share = travel_at(rate);
                if share < constraints.max_velocity_mps {
                    caps.push((
                        first.arc_length_m + from * length,
                        first.arc_length_m + key.at_fraction * length,
                        share.max(1e-3),
                    ));
                }
            }
            from = key.at_fraction;
            angle = key.angle_rad;
            velocity = 0.0;
        }
        (changed || !caps.is_empty()).then_some(ModuleShares {
            heading: spec,
            caps,
            spin_down,
        })
    }

    /// How a robot entering a stretch at `entry_mps`, turning at `spin`,
    /// slows that turn to rest while it drives on. The turn slows the slower
    /// the faster the robot drives, so of sixteen speeds up to `travel` the
    /// one kept loses the least time against driving at `travel` throughout.
    /// It ends at the first path sample past the distance the spin takes,
    /// since a speed cap reaches over whole sample intervals, or halfway
    /// along a stretch too short for that, which slows the robot there.
    #[allow(clippy::too_many_arguments)]
    fn spin_down(
        samples: &[SpatialSample],
        module: crate::rotation::ModuleSpeed,
        spin: f64,
        entry_mps: f64,
        travel: f64,
        acceleration: f64,
        stretch: f64,
        alpha_at: impl Fn(f64) -> f64,
    ) -> SpinDown {
        let left = (module.speed_mps - spin * module.radius_m).max(0.0);
        let start = samples[0].arc_length_m;
        // the time lost against driving at `travel` throughout, and the plan
        let at = |ceiling: f64| {
            let alpha = alpha_at(ceiling);
            let duration = spin / alpha;
            let gain = module.radius_m * alpha;
            let from = entry_mps.min(left).min(ceiling);
            let speeding = gain.min(acceleration);
            let ramp = ((ceiling - from) / speeding).min(duration);
            let taken = from * ramp + 0.5 * speeding * ramp * ramp + ceiling * (duration - ramp);
            let next = samples.partition_point(|sample| sample.arc_length_m - start < taken);
            let sampled = samples
                .get(next)
                .map_or(f64::INFINITY, |sample| sample.arc_length_m - start);
            let distance = sampled.min(0.5 * stretch);
            let time = driving_time(distance, from, f64::INFINITY, ceiling, speeding).max(duration);
            let exit = (from * from + 2.0 * speeding * distance)
                .sqrt()
                .min(ceiling);
            let regained = (travel - exit) * (travel - exit) / (2.0 * acceleration * travel);
            let slowed = SpinDown {
                alpha_rad_s2: alpha,
                duration_s: duration,
                time_s: time,
                distance_m: distance,
                at_sample: sampled <= 0.5 * stretch,
                exit_mps: exit,
                ceiling_mps: ceiling,
                entry_mps: left,
                gain_mps2: gain,
            };
            (time - distance / travel + regained, slowed)
        };
        let mut best = at(travel);
        for step in 1..16 {
            let slower = at(travel * f64::from(step) / 16.0);
            if slower.0 < best.0 {
                best = slower;
            }
        }
        best.1
    }

    /// The speed caps that fit each keyframe's turn into its stretch of the
    /// path: `(from_m, to_m, cap_mps)` for every stretch between consecutive
    /// keyframes whose time on the clock `speeds` gives `samples` falls short
    /// of the turn it holds. With `highest` each cap is the highest speed at
    /// which the samples inside the stretch, their speeds capped, still take
    /// the turn time ([`whole_leg_cap`] over the stretch): the profile ramps
    /// in and out of a stretch, so its length over the turn time caps a
    /// stretch that starts or ends slower than needed. Without it, the cap is
    /// that length over the turn time. Either gives the stretch at least the
    /// turn time and leaves the rest of the leg as profiled. `None` when the
    /// spec has no interior keyframe, which reads the same on the distance
    /// and time bases.
    fn keyframe_stretch_caps(
        samples: &[SpatialSample],
        speeds: &[f64],
        heading: &HeadingSpec,
        highest: bool,
    ) -> Option<Vec<(f64, f64, f64)>> {
        if !heading
            .keyframes
            .iter()
            .any(|key| key.at_fraction > 1e-9 && key.at_fraction < 1.0)
        {
            return None;
        }
        let (first, last) = (samples.first()?, samples.last()?);
        let length = last.arc_length_m - first.arc_length_m;
        if length <= 1e-9 {
            return None;
        }
        let mut times = Vec::with_capacity(samples.len());
        let mut time = 0.0;
        for i in 0..samples.len() {
            times.push(time);
            if i + 1 < samples.len() {
                let average = 0.5 * (speeds[i] + speeds[i + 1]);
                if average > 0.0 {
                    time += (samples[i + 1].arc_length_m - samples[i].arc_length_m) / average;
                }
            }
        }
        let at = |fraction: f64| {
            distance_fraction_time_by(
                samples.len(),
                |i| (times[i], samples[i].arc_length_m),
                fraction,
            )
        };
        let mut caps = Vec::new();
        let mut from = 0.0;
        let mut angle = heading.start_heading_rad;
        let mut moving = true;
        for key in heading.winning_keyframes() {
            if key.at_fraction <= 1e-9 {
                // reached before translation, at rest
                angle = key.angle_rad;
                moving = false;
                continue;
            }
            // the turn this stretch holds, from rest at its start (or from
            // the leg's own turn rate on the first), to `key` at its end
            let mut turn = heading.clone();
            turn.start_heading_rad = angle;
            turn.keyframes = vec![crate::rotation::RotationKeyframe {
                at_fraction: 1.0,
                ..*key
            }];
            if !moving {
                turn.initial_angular_velocity_rad_s = 0.0;
            }
            let needed = AngularProfile::required_duration(&turn);
            let span = at(key.at_fraction) - at(from);
            if needed.is_finite() && needed > 0.0 && span + 1e-12 < needed {
                let stretch = (key.at_fraction - from) * length;
                let (from_m, to_m) = (
                    first.arc_length_m + from * length,
                    first.arc_length_m + key.at_fraction * length,
                );
                // the samples inside the stretch, whose time is no more
                // than the whole stretch's
                let start = samples.partition_point(|sample| sample.arc_length_m < from_m);
                let end = samples
                    .partition_point(|sample| sample.arc_length_m <= to_m)
                    .saturating_sub(1);
                let floor = stretch / needed;
                let cap = if highest && end > start {
                    whole_leg_cap(&samples[start..=end], &speeds[start..=end], floor, needed)
                } else {
                    floor
                };
                caps.push((from_m, to_m, cap));
            }
            from = key.at_fraction;
            angle = key.angle_rad;
            moving = false;
        }
        Some(caps)
    }

    /// Replace only the changed span's profile, keeping both boundary velocity
    /// vectors and every surrounding interval. A local speed-cap lower bound
    /// rejects a longer capped span before its reachability passes. The complete
    /// local profile must then fit the existing time and both boundary speeds.
    /// Keeping the sample count preserves authored-knot and crossing indices.
    fn merge_turn_profiles(
        spline: &Spline,
        constraints: TrajectoryConstraints,
        samples_per_segment: Sampling,
        speed_zones: &[(Shape, f64)],
        kept: Option<&IntervalBounds>,
        trajectory: &mut [TrajectorySample],
    ) {
        if spline.turn_merges.is_empty() {
            return;
        }
        let knots = samples_per_segment.knot_indices(spline);
        for &(first, count, segment) in &spline.turn_merges {
            let (lo, hi) = (knots[first], knots[first + count]);
            let steps = hi - lo;
            let (start, end) = (trajectory[lo], trajectory[hi]);
            let available = end.time_s - start.time_s;
            if available <= 0.0 || !available.is_finite() {
                continue;
            }
            let samples = sample_spline(&Spline::single(segment), Sampling::Uniform(steps));
            let length = samples.last().unwrap().arc_length_m;
            if length / constraints.max_velocity_mps >= available {
                continue;
            }
            let local = TrajectoryConstraints {
                start_velocity_mps: start.velocity.magnitude(),
                end_velocity_mps: end.velocity.magnitude(),
                ..constraints
            };
            if (samples[0].length <= 1e-9 && local.start_velocity_mps > 0.0)
                || (samples[steps].length <= 1e-9 && local.end_velocity_mps > 0.0)
            {
                continue;
            }
            let ceiling = Self::speed_ceilings(
                &samples,
                local,
                &[],
                speed_zones,
                PointSpeedCaps::Positions(&[]),
                None,
            );
            let speeds = profile_pass(&samples, local, ceiling, kept, None, None);
            // Normalizing the same direction at a different parameter speed can
            // move its norm by a few ulps. Restore the exact boundary vectors.
            if (speeds[0] - local.start_velocity_mps).abs() > 1e-12
                || (speeds[steps] - local.end_velocity_mps).abs() > 1e-12
            {
                continue;
            }
            let mut duration = 0.0;
            let mut times = Vec::with_capacity(samples.len());
            times.push(0.0);
            for (points, speeds) in samples.windows(2).zip(speeds.windows(2)) {
                let average = 0.5 * (speeds[0] + speeds[1]);
                duration += (points[1].arc_length_m - points[0].arc_length_m) / average;
                times.push(duration);
            }
            let delta_time = start.time_s + duration - end.time_s;
            if !delta_time.is_finite() || delta_time > 0.0 {
                continue;
            }
            let delta_length = start.arc_length_m + length - end.arc_length_m;
            for (i, ((sample, &speed), &time)) in
                samples.iter().zip(&speeds).zip(&times).enumerate()
            {
                let velocity = if i == 0 {
                    start.velocity
                } else if i == steps {
                    end.velocity
                } else {
                    Vector2d::new(
                        sample.tangent.dx_m / sample.length * speed,
                        sample.tangent.dy_m / sample.length * speed,
                    )
                };
                trajectory[lo + i] = TrajectorySample {
                    time_s: start.time_s + time,
                    arc_length_m: start.arc_length_m + sample.arc_length_m,
                    position: sample.position,
                    velocity,
                    acceleration: Vector2d::new(0.0, 0.0),
                    target_heading_rad: 0.0,
                };
            }
            for sample in &mut trajectory[hi + 1..] {
                sample.time_s += delta_time;
                sample.arc_length_m += delta_length;
            }
        }
    }

    /// the speed ceiling of each sample, before acceleration and braking
    /// ([`Self::build_profiled_kept`]'s step 2)
    fn speed_ceilings(
        samples: &[SpatialSample],
        constraints: TrajectoryConstraints,
        knots: &[usize],
        speed_zones: &[(Shape, f64)],
        point_caps: PointSpeedCaps<'_>,
        differential_track_m: Option<f64>,
    ) -> Vec<f64> {
        // step 2: compute the max allowed velocity at each sample, ignoring
        // kinematic (accel/decel) constraints. This is the "speed ceiling"
        // at each point, the lowest of {config max, curvature cap, any speed
        // zone containing the sample, and (for differential) the wheel-speed
        // limit through the curve}.
        let mut v_ceiling: Vec<f64> = samples
            .iter()
            .map(|s| {
                let v_curvature =
                    curvature_limited_velocity(s.curvature, constraints.max_centripetal_mps2);
                let mut cap = constraints.max_velocity_mps.min(v_curvature);
                // travel-direction rate cap (opt-in): turning the path tangent at
                // rate κ·v must stay within how fast the modules can slew, so
                // v ≤ max_steer_rate / |κ|. Disabled when ≤ 0 / non-finite.
                if constraints.max_steer_rate_radps.is_finite()
                    && constraints.max_steer_rate_radps > 0.0
                    && s.curvature.abs() > 1e-9
                {
                    cap = cap.min(constraints.max_steer_rate_radps / s.curvature.abs());
                }
                if let Some(track) = differential_track_m {
                    // Outer wheel: v·(1 + |κ|·track/2) ≤ max wheel speed.
                    let diff_cap =
                        constraints.max_velocity_mps / (1.0 + s.curvature.abs() * track * 0.5);
                    cap = cap.min(diff_cap);
                }
                cap
            })
            .collect();

        for (shape, cap) in speed_zones {
            let (min, max) = shape_aabb(shape);
            for (i, pair) in samples.windows(2).enumerate() {
                if v_ceiling[i] <= *cap && v_ceiling[i + 1] <= *cap {
                    continue;
                }
                let a = pair[0].position;
                let b = pair[1].position;
                if a.x_m.max(b.x_m) < min.x_m
                    || a.x_m.min(b.x_m) > max.x_m
                    || a.y_m.max(b.y_m) < min.y_m
                    || a.y_m.min(b.y_m) > max.y_m
                {
                    continue;
                }
                if point_in_shape(a, shape)
                    || point_in_shape(b, shape)
                    || segment_crosses_shape(a, b, shape)
                {
                    v_ceiling[i] = v_ceiling[i].min(*cap);
                    v_ceiling[i + 1] = v_ceiling[i + 1].min(*cap);
                }
            }
        }

        // step 2b: point caps. A speed zone is a region; a flow-through junction
        // is a single waypoint, so it gets the one sample the spline puts on it.
        // Caps arrive in route order, so each search starts at the previous hit
        // and stops once the distance grows past the snap radius: one sweep of
        // the grid for any number of vias.
        let snap2 = Self::POINT_CAP_SNAP_M * Self::POINT_CAP_SNAP_M;
        let mut search_from = 0usize;
        let position_caps = match point_caps {
            PointSpeedCaps::Positions(caps) => caps,
            PointSpeedCaps::Knots { points, intervals } => {
                // A knot past this trajectory's grid is not on it; an interval
                // that runs past the end caps through the last sample.
                let last = v_ceiling.len() - 1;
                let index = |knot: usize| knots.get(knot).copied();
                for &(knot, cap) in points {
                    if cap.is_finite() && cap >= 0.0 {
                        if let Some(ceiling) =
                            index(knot).and_then(|index| v_ceiling.get_mut(index))
                        {
                            *ceiling = ceiling.min(cap);
                        }
                    }
                }
                for &(entry, exit, cap) in intervals {
                    if cap.is_finite() && cap > 0.0 {
                        let start = index(entry).unwrap_or(usize::MAX);
                        let end = index(exit).unwrap_or(usize::MAX).min(last);
                        if start <= end {
                            for ceiling in &mut v_ceiling[start..=end] {
                                *ceiling = ceiling.min(cap);
                            }
                        }
                    }
                }
                &[]
            }
        };
        for (at, cap) in position_caps {
            if !cap.is_finite() || *cap < 0.0 {
                continue;
            }
            let mut nearest = search_from;
            let mut nearest_d2 = f64::INFINITY;
            for (i, s) in samples.iter().enumerate().skip(search_from) {
                let dx = s.position.x_m - at.x_m;
                let dy = s.position.y_m - at.y_m;
                let d2 = dx * dx + dy * dy;
                if d2 < nearest_d2 {
                    nearest_d2 = d2;
                    nearest = i;
                } else if nearest_d2 <= snap2 {
                    break;
                }
            }
            if nearest_d2 <= snap2 {
                search_from = nearest;
                v_ceiling[nearest] = v_ceiling[nearest].min(*cap);
            }
        }
        v_ceiling
    }

    /// the bytes this trajectory holds, its own and those of every buffer it
    /// owns
    pub(crate) fn held_bytes(&self) -> usize {
        std::mem::size_of::<Self>()
            + self.samples.capacity() * std::mem::size_of::<TrajectorySample>()
            + self.spline_sample_indices.capacity() * std::mem::size_of::<usize>()
            + self.angular_profile.as_ref().map_or(0, |profile| {
                profile.spans.capacity()
                    * std::mem::size_of::<crate::rotation::angular_profile::AngularSpan>()
                    + profile
                        .distance
                        .as_ref()
                        .map_or(0, |distance| distance.held_bytes())
            })
            + self.foot_chunks.get().map_or(0, |chunks| {
                chunks.capacity() * std::mem::size_of::<FootChunk>()
            })
    }

    /// The most bytes the contact check's results kept with this trajectory
    /// come to hold ([`ContactKept`]), which every copy shares and a check
    /// of any copy fills, after a cache has counted the trajectory: the
    /// place itself, and for a heading with no acceleration limit, the only
    /// kind the check repairs
    /// ([`crate::contact_sweep::turned_where_clear`]), the samples and grid
    /// indices of a copy with its turns moved, which has as many of each.
    /// Zero for a trajectory no cache keeps, whose copies share nothing.
    pub(crate) fn contact_kept_bytes(&self) -> usize {
        if self.contact_kept.get().is_none() {
            return 0;
        }
        // the shared allocation: its two counts and the results in place
        let place = 2 * std::mem::size_of::<usize>() + std::mem::size_of::<ContactKept>();
        if self.angular_profile.is_some() {
            return place;
        }
        place
            + self.samples.len() * std::mem::size_of::<TrajectorySample>()
            + self.spline_sample_indices.len() * std::mem::size_of::<usize>()
    }

    /// total traversal time (seconds).
    pub fn duration_s(&self) -> f64 {
        self.duration_s
    }

    /// the samples, to change one for a test
    #[cfg(test)]
    pub(crate) fn samples_mut(&mut self) -> &mut [TrajectorySample] {
        self.forget_reads();
        &mut self.samples
    }

    /// Every bit the trajectory holds, as [`Self::bits_digest`] folds it,
    /// onto `words`: its samples, grid indices, limits and angular profile,
    /// the profile by what its text spells, every number to the bit
    /// ([`AngularProfile::push_words`]). Two trajectories push the same
    /// words only when every sample, query and heading they answer is the
    /// same.
    pub(crate) fn push_bits(&self, words: &mut Vec<u64>) {
        words.reserve(self.samples.len() * 9 + self.spline_sample_indices.len() + 8);
        for sample in &self.samples {
            words.extend(
                [
                    sample.time_s,
                    sample.arc_length_m,
                    sample.position.x_m,
                    sample.position.y_m,
                    sample.velocity.dx_m,
                    sample.velocity.dy_m,
                    sample.acceleration.dx_m,
                    sample.acceleration.dy_m,
                    sample.target_heading_rad,
                ]
                .map(f64::to_bits),
            );
        }
        words.push(self.spline_prefix_samples as u64);
        words.push(self.spline_sample_indices.len() as u64);
        words.extend(self.spline_sample_indices.iter().map(|&index| index as u64));
        words.extend(
            [
                self.duration_s,
                self.max_velocity_mps,
                self.max_acceleration_mps2,
            ]
            .map(f64::to_bits),
        );
        match &self.angular_profile {
            None => words.push(0),
            Some(profile) => {
                words.push(1);
                profile.push_words(words);
            }
        }
    }

    /// FNV-1a over every bit the trajectory holds: its samples, grid
    /// indices, limits and angular profile. A measurement hook for the
    /// planning probes, which compare two builds' plans bit for bit
    /// ([`crate::pathfinding::PlanGraphCache::time_plans`]).
    #[cfg(not(target_arch = "wasm32"))]
    pub(crate) fn bits_digest(&self) -> u64 {
        let mut digest = 0xcbf2_9ce4_8422_2325u64;
        let mut fold = |word: u64| {
            for byte in word.to_le_bytes() {
                digest ^= u64::from(byte);
                digest = digest.wrapping_mul(0x100_0000_01b3);
            }
        };
        for sample in &self.samples {
            for value in [
                sample.time_s,
                sample.arc_length_m,
                sample.position.x_m,
                sample.position.y_m,
                sample.velocity.dx_m,
                sample.velocity.dy_m,
                sample.acceleration.dx_m,
                sample.acceleration.dy_m,
                sample.target_heading_rad,
            ] {
                fold(value.to_bits());
            }
        }
        fold(self.spline_prefix_samples as u64);
        for index in &self.spline_sample_indices {
            fold(*index as u64);
        }
        for value in [
            self.duration_s,
            self.max_velocity_mps,
            self.max_acceleration_mps2,
        ] {
            fold(value.to_bits());
        }
        if let Some(profile) = &self.angular_profile {
            for byte in format!("{profile:?}").bytes() {
                fold(u64::from(byte));
            }
        }
        digest
    }

    /// Times of selected spline knots in the stored profile. The knot indices
    /// and density refer to the spline used to build this trajectory, sampled
    /// the same on every segment.
    pub fn spline_knot_times_s(
        &self,
        knots: &[usize],
        samples_per_segment: usize,
    ) -> Option<Vec<f64>> {
        knots
            .iter()
            .map(|knot| self.spline_sample_time_s(knot.checked_mul(samples_per_segment.max(2))?))
            .collect()
    }

    /// The time in the stored profile of the spline sample `index` of the
    /// grid this trajectory was built on ([`Sampling::knot_index`] of a
    /// knot).
    pub(crate) fn spline_sample_time_s(&self, index: usize) -> Option<f64> {
        if index == 0 {
            return self.samples.first().map(|sample| sample.time_s);
        }
        self.samples
            .get(self.spline_sample_index(index)?)
            .map(|sample| sample.time_s)
    }

    fn spline_sample_index(&self, index: usize) -> Option<usize> {
        let mapped = if self.spline_sample_indices.is_empty() {
            index
        } else {
            *self.spline_sample_indices.get(index)?
        };
        mapped.checked_add(self.spline_prefix_samples)
    }

    /// the chassis max linear speed (m/s) this trajectory was built under, the
    /// drivetrain ceiling a follower clamps its commanded speed to.
    pub fn max_velocity_mps(&self) -> f64 {
        self.max_velocity_mps
    }

    /// Raw samples for the artifact compiler. Public callers use
    /// [`TrajectoryState`].
    pub(crate) fn artifact_samples(&self) -> &[TrajectorySample] {
        &self.samples
    }

    pub(crate) fn artifact_max_acceleration_mps2(&self) -> f64 {
        self.max_acceleration_mps2
    }

    /// total arc length (meters).
    pub fn arc_length_m(&self) -> f64 {
        self.samples.last().map(|s| s.arc_length_m).unwrap_or(0.0)
    }

    /// Direction of travel (radians, field frame) at the start of the path.
    ///
    /// a profile that starts from rest has zero velocity at its first sample,
    /// so the departure tangent is read from the geometry: the chord from the
    /// first sample to the first later sample that sits somewhere else. The
    /// first non-zero velocity is the fallback when every sample shares the
    /// start position, and `None` means the path never leaves its start (a
    /// zero-length trajectory).
    pub fn initial_travel_heading_rad(&self) -> Option<f64> {
        const MIN_CHORD_M: f64 = 1e-6;
        let first = self.samples.first()?;
        for s in self.samples.iter().skip(1) {
            let dx = s.position.x_m - first.position.x_m;
            let dy = s.position.y_m - first.position.y_m;
            if dx.hypot_p(dy) > MIN_CHORD_M {
                return Some(dy.atan2_p(dx));
            }
        }
        self.samples
            .iter()
            .find(|s| s.velocity.magnitude() > 1e-6)
            .map(|s| s.velocity.dy_m.atan2_p(s.velocity.dx_m))
    }

    /// Turn every planned heading half a turn, for a differential plan driven
    /// backward: the robot's back then leads along the path, and its heading
    /// at each sample is the path tangent plus pi
    /// ([`crate::follower::DifferentialFollower`] reads which end leads from
    /// it).
    pub(crate) fn turn_headings_around(&mut self) {
        self.forget_reads();
        for sample in &mut self.samples {
            sample.target_heading_rad = wrap_pi(sample.target_heading_rad + std::f64::consts::PI);
        }
    }

    /// Build the nearest-point search boxes now. A follower does this when it
    /// takes the trajectory, off the control loop, so its warm ticks allocate
    /// nothing; any other caller builds them on its first query.
    pub(crate) fn warm_nearest_point_queries(&self) {
        let _ = self.foot_chunks();
    }

    /// The chunk boxes over the samples past the stationary prefix, built once.
    fn foot_chunks(&self) -> &[FootChunk] {
        self.foot_chunks.get_or_init(|| {
            self.samples
                .get(self.spline_prefix_samples..)
                .unwrap_or(&[])
                .chunks(FOOT_CHUNK_SAMPLES)
                .map(|chunk| {
                    let mut bounds = FootChunk {
                        min_x: f64::INFINITY,
                        min_y: f64::INFINITY,
                        max_x: f64::NEG_INFINITY,
                        max_y: f64::NEG_INFINITY,
                    };
                    for s in chunk {
                        bounds.min_x = bounds.min_x.min(s.position.x_m);
                        bounds.min_y = bounds.min_y.min(s.position.y_m);
                        bounds.max_x = bounds.max_x.max(s.position.x_m);
                        bounds.max_y = bounds.max_y.max(s.position.y_m);
                    }
                    bounds
                })
                .collect()
        })
    }

    /// Arc length (and distance) of the path point nearest to `(x, y)`, the
    /// cross-track foot point: the nearest stored sample, refined onto the two
    /// adjacent chords for a continuous result. Followers call it every tick.
    ///
    /// The nearest sample is the first one at the minimum squared distance, as
    /// a front-to-back scan picks it. The search reaches the same sample
    /// without visiting most of them: it scans the chunk whose bounding box is
    /// nearest first, then skips every chunk whose box is strictly farther
    /// than the best sample so far, and breaks equal distances toward the
    /// lower index.
    pub fn closest_arc(&self, x: f64, y: f64) -> (f64, f64) {
        if self.samples.is_empty() {
            return (0.0, 0.0);
        }
        // Stationary heading prefixes share the original start position. Use
        // the spline's start so refinement includes its translating chord.
        let start = self.spline_prefix_samples;
        let mut best_i = start;
        let mut best_d2 = f64::INFINITY;
        let chunks = self.foot_chunks();
        let scan = |chunk: usize, best_i: &mut usize, best_d2: &mut f64| {
            let first = start + chunk * FOOT_CHUNK_SAMPLES;
            let last = (first + FOOT_CHUNK_SAMPLES).min(self.samples.len());
            for (i, s) in self.samples[first..last].iter().enumerate() {
                let i = first + i;
                let dx = s.position.x_m - x;
                let dy = s.position.y_m - y;
                let d2 = dx * dx + dy * dy;
                if d2 < *best_d2 || (d2 == *best_d2 && i < *best_i) {
                    *best_d2 = d2;
                    *best_i = i;
                }
            }
        };
        let mut seed = None;
        let mut seed_bound = f64::INFINITY;
        for (k, chunk) in chunks.iter().enumerate() {
            let bound = chunk.lower_bound_d2(x, y);
            if bound < seed_bound {
                seed_bound = bound;
                seed = Some(k);
            }
        }
        if let Some(k) = seed {
            scan(k, &mut best_i, &mut best_d2);
        }
        for (k, chunk) in chunks.iter().enumerate() {
            // a NaN bound compares false and scans the chunk, as a NaN query
            // point scans every sample and keeps the first.
            if Some(k) == seed || chunk.lower_bound_d2(x, y) > best_d2 {
                continue;
            }
            scan(k, &mut best_i, &mut best_d2);
        }
        let lo = best_i.saturating_sub(1);
        let hi = (best_i + 1).min(self.samples.len() - 1);
        let (arc, d2) = self.refine_foot_squared(x, y, best_i, best_d2, lo, hi);
        (arc, d2.sqrt())
    }

    /// [`closest_arc`](Self::closest_arc) restricted to the stretch of path
    /// with arc length in `[lo_m, hi_m]`. A path that crosses itself has two
    /// foot points at the crossing; a caller that knows roughly where the
    /// robot is along the path passes a window around that and gets the arm
    /// it is on. A window that misses the path reads its nearer end; a NaN or
    /// inverted window searches the whole path.
    pub fn closest_arc_within(&self, x: f64, y: f64, lo_m: f64, hi_m: f64) -> (f64, f64) {
        if lo_m.is_nan() || hi_m.is_nan() || lo_m > hi_m || self.samples.is_empty() {
            return self.closest_arc(x, y);
        }
        let start = self.spline_prefix_samples.min(self.samples.len() - 1);
        let length = self.arc_length_m();
        // Reuse a follower's search boxes on a whole-path query without
        // building any on a trajectory that has no index yet.
        if lo_m <= 0.0 && hi_m >= length && self.foot_chunks.get().is_some() {
            return self.closest_arc(x, y);
        }
        let lo_m = lo_m.clamp(0.0, length);
        let hi_m = hi_m.clamp(0.0, length);
        let first = self
            .samples
            .partition_point(|s| s.arc_length_m < lo_m)
            .max(start);
        // A window that ends before the spline's first sample holds none.
        let end = self
            .samples
            .partition_point(|s| s.arc_length_m <= hi_m)
            .max(first);

        // A sample outside the window can be closer than every point on
        // the allowed arm of a turn. Only samples inside it may win the scan.
        let mut best_i = first;
        let mut best_d2 = f64::INFINITY;
        for (i, s) in self.samples[first..end].iter().enumerate() {
            let dx = s.position.x_m - x;
            let dy = s.position.y_m - y;
            let d2 = dx * dx + dy * dy;
            if d2 < best_d2 {
                best_d2 = d2;
                best_i = first + i;
            }
        }
        let (mut best_arc, mut best_d2) = if first < end {
            let lo = best_i.saturating_sub(1).max(first);
            let hi = (best_i + 1).min(end - 1);
            self.refine_foot_squared(x, y, best_i, best_d2, lo, hi)
        } else {
            (lo_m, f64::INFINITY)
        };

        // Each end can cut through a chord. When the window holds no
        // samples, a single chord spans both ends.
        let mut edge = |i: usize| {
            let (arc, d2) = self.chord_foot(x, y, i, Some((lo_m, hi_m)));
            if d2 < best_d2 || (d2 == best_d2 && arc < best_arc) {
                best_arc = arc;
                best_d2 = d2;
            }
        };
        if first > start && self.samples[first].arc_length_m > lo_m {
            edge(first - 1);
        }
        if end > first && end < self.samples.len() && self.samples[end - 1].arc_length_m < hi_m {
            edge(end - 1);
        }
        (best_arc, best_d2.sqrt())
    }

    /// Arc and squared distance of the projection onto one chord. Only
    /// boundary chords need clipping, and their arc span is positive.
    fn chord_foot(&self, x: f64, y: f64, i: usize, window: Option<(f64, f64)>) -> (f64, f64) {
        let a = &self.samples[i];
        let b = &self.samples[i + 1];
        let ex = b.position.x_m - a.position.x_m;
        let ey = b.position.y_m - a.position.y_m;
        let len2 = ex * ex + ey * ey;
        if len2 < 1e-12 && window.is_none() {
            return (a.arc_length_m, f64::INFINITY);
        }
        let mut t = if len2 > 0.0 {
            (((x - a.position.x_m) * ex + (y - a.position.y_m) * ey) / len2).clamp(0.0, 1.0)
        } else {
            0.0
        };
        let span = b.arc_length_m - a.arc_length_m;
        let mut arc = a.arc_length_m + t * span;
        if let Some((lo, hi)) = window {
            if arc < lo || arc > hi {
                arc = arc.clamp(lo, hi);
                t = (arc - a.arc_length_m) / span;
            }
        }
        let dx = a.position.x_m + t * ex - x;
        let dy = a.position.y_m + t * ey - y;
        (arc, dx * dx + dy * dy)
    }

    /// Refine the nearest sample onto the adjacent chords inside the
    /// sample range, keeping the squared distance until the last comparison.
    fn refine_foot_squared(
        &self,
        x: f64,
        y: f64,
        best_i: usize,
        best_d2: f64,
        lo: usize,
        hi: usize,
    ) -> (f64, f64) {
        let mut best = (self.samples[best_i].arc_length_m, best_d2);
        for i in lo..hi {
            let foot = self.chord_foot(x, y, i, None);
            if foot.1 < best.1 {
                best = foot;
            }
        }
        best
    }

    /// sample the trajectory at time t (seconds).
    ///
    /// - t ≤ 0 returns the starting state
    /// - t ≥ duration returns the ending state
    /// - otherwise, linearly interpolates translation between adjacent samples;
    ///   acceleration-bounded heading uses the continuous angular profile.
    pub fn sample(&self, t_s: f64) -> TrajectoryState {
        let mut state = self.sample_translation(t_s);
        if let Some(profile) = &self.angular_profile {
            state.target_heading_rad = profile.at(t_s).0;
            if let Some(distance) = &profile.distance {
                (state.position, state.arc_length_m) = distance.position_and_arc(t_s);
            }
        }
        state
    }

    fn sample_translation(&self, t_s: f64) -> TrajectoryState {
        if self.samples.is_empty() {
            // Defensive: build always emits at least one sample.
            return TrajectoryState {
                position: Point2d::new(0.0, 0.0),
                velocity: Vector2d::new(0.0, 0.0),
                acceleration: Vector2d::new(0.0, 0.0),
                arc_length_m: 0.0,
                target_heading_rad: 0.0,
            };
        }
        if self.duration_s <= 0.0 {
            // zero-duration (degenerate / zero-length) trajectory: it is a single
            // instant, so every query is the start state. Avoids the t>0 path
            // below returning the last sample for any positive t, and any 0/0 in
            // the interpolation.
            return to_state(&self.samples[0]);
        }
        // A NaN query time fails both boundary checks below (every comparison
        // with NaN is false) and then falls into the binary search, where
        // `total_cmp` orders +NaN above every sample (Err(len) -> index panic)
        // and -NaN below every sample (Err(0) -> idx-1 underflow). The follower
        // clock arithmetic can hand one in (a non-finite now_s propagating
        // through dt_eff), so degrade to the start state, same answer as
        // t ≤ 0, instead of panicking across the follower/FFI boundary.
        if t_s.is_nan() {
            return to_state(&self.samples[0]);
        }
        if t_s <= self.samples[0].time_s {
            let s = &self.samples[0];
            return to_state(s);
        }
        if t_s >= self.duration_s {
            let s = self.samples.last().unwrap();
            return to_state(s);
        }

        // Binary search for the right bracketing pair. Times are monotonic
        // so standard binary search applies. `total_cmp` gives a NaN sample
        // time a deterministic order instead of a panic.
        let idx = match self.samples.binary_search_by(|s| s.time_s.total_cmp(&t_s)) {
            Ok(i) => i,
            Err(i) => i,
        };

        // `idx` is the first sample with time_s >= t_s. idx == 0 means the
        // query is before the first sample (handled above). Otherwise
        // interpolate between samples[idx-1] and samples[idx].
        let lo = &self.samples[idx - 1];
        let hi = &self.samples[idx];
        // Guard equal adjacent sample times (an interior stall holds time fixed
        // when v_avg ~ 0): the denominator would be 0 and every interpolated
        // field would become NaN.
        let span = hi.time_s - lo.time_s;
        let alpha = if span > 1e-12 {
            (t_s - lo.time_s) / span
        } else {
            0.0
        };

        TrajectoryState {
            position: lerp_point(lo.position, hi.position, alpha),
            velocity: lerp_vector(lo.velocity, hi.velocity, alpha),
            acceleration: lerp_vector(lo.acceleration, hi.acceleration, alpha),
            arc_length_m: lo.arc_length_m + alpha * (hi.arc_length_m - lo.arc_length_m),
            target_heading_rad: wrap_pi(
                lo.target_heading_rad
                    + alpha * wrap_pi(hi.target_heading_rad - lo.target_heading_rad),
            ),
        }
    }

    /// The heading where the path has covered `arc_m`. A turn made at rest
    /// covers no distance: at the start the heading reads after it, and
    /// anywhere else before it.
    fn heading_at_arc(&self, arc_m: f64) -> f64 {
        let samples = &self.samples;
        let Some(first) = samples.first() else {
            return 0.0;
        };
        let mut at = samples.partition_point(|sample| sample.arc_length_m < arc_m);
        if arc_m <= first.arc_length_m {
            at = samples
                .partition_point(|sample| sample.arc_length_m <= first.arc_length_m)
                .saturating_sub(1);
        }
        let time = match (at.checked_sub(1), samples.get(at)) {
            (_, None) => self.duration_s,
            (Some(before), Some(after)) if after.arc_length_m > arc_m => {
                let before = &samples[before];
                let share =
                    (arc_m - before.arc_length_m) / (after.arc_length_m - before.arc_length_m);
                before.time_s + share * (after.time_s - before.time_s)
            }
            (_, Some(sample)) => sample.time_s,
        };
        self.heading_at(time)
    }

    /// Whether the plan accelerates sideways by more than `sideways_mps2`
    /// anywhere between two distances along its path.
    pub(crate) fn bends_harder_than(&self, sideways_mps2: f64, from_m: f64, to_m: f64) -> bool {
        let from = self.samples.partition_point(|s| s.arc_length_m < from_m);
        self.samples[from..]
            .iter()
            .take_while(|s| s.arc_length_m <= to_m)
            .any(|s| {
                let (v, a) = (s.velocity, s.acceleration);
                let speed = v.magnitude();
                (v.dx_m * a.dy_m - v.dy_m * a.dx_m).abs() > sideways_mps2 * speed && speed > 1e-6
            })
    }

    /// The state where the path has first covered `arc_m`, read at the time
    /// it gets there; the start or the end for an arc off the path.
    pub(crate) fn state_at_arc(&self, arc_m: f64) -> TrajectoryState {
        let samples = &self.samples;
        let at = samples.partition_point(|sample| sample.arc_length_m < arc_m);
        let time = match (at.checked_sub(1), samples.get(at)) {
            (_, None) => self.duration_s,
            (Some(before), Some(after)) if after.arc_length_m > arc_m => {
                let before = &samples[before];
                let share =
                    (arc_m - before.arc_length_m) / (after.arc_length_m - before.arc_length_m);
                before.time_s + share * (after.time_s - before.time_s)
            }
            (_, Some(sample)) => sample.time_s,
        };
        self.sample(time)
    }

    /// The time at which this plan reaches `fraction` of its path distance:
    /// 0 leaving its start, 1 arriving at its end. The end is the whole
    /// duration, which includes any turn finished at rest after the last
    /// translation sample. A plan that covers no distance reads the fraction
    /// as a share of its duration.
    pub fn time_at_distance_fraction(&self, fraction: f64) -> f64 {
        if fraction >= 1.0 {
            self.duration_s
        } else if let Some(distance) = self
            .angular_profile
            .as_ref()
            .and_then(|profile| profile.distance.as_ref())
        {
            distance.time_at_fraction(fraction)
        } else {
            distance_fraction_time(&self.samples, fraction)
        }
    }

    /// interpolated arc length (meters) at time `t_s`, with the boundary rules
    /// and interpolation expression of [`sample`](Self::sample).
    pub fn arc_at(&self, t_s: f64) -> f64 {
        if let Some(distance) = self
            .angular_profile
            .as_ref()
            .and_then(|profile| profile.distance.as_ref())
        {
            return distance.position_and_arc(t_s).1;
        }
        if self.samples.is_empty() {
            return 0.0;
        }
        if self.duration_s <= 0.0 || t_s.is_nan() || t_s <= self.samples[0].time_s {
            return self.samples[0].arc_length_m;
        }
        if t_s >= self.duration_s {
            return self.samples.last().unwrap().arc_length_m;
        }
        let idx = match self.samples.binary_search_by(|s| s.time_s.total_cmp(&t_s)) {
            Ok(i) => i,
            Err(i) => i,
        };
        let lo = &self.samples[idx - 1];
        let hi = &self.samples[idx];
        let span = hi.time_s - lo.time_s;
        let alpha = if span > 1e-12 {
            (t_s - lo.time_s) / span
        } else {
            0.0
        };
        lo.arc_length_m + alpha * (hi.arc_length_m - lo.arc_length_m)
    }

    /// interpolated target heading (radians) at time `t_s`, with the boundary
    /// rules of [`sample`](Self::sample). Used by `heading_rate_from`.
    pub fn heading_at(&self, t_s: f64) -> f64 {
        if let Some(profile) = &self.angular_profile {
            return profile.at(t_s).0;
        }
        if self.samples.is_empty() {
            return 0.0;
        }
        // NaN guard, as in sample().
        if self.duration_s <= 0.0 || t_s.is_nan() || t_s <= self.samples[0].time_s {
            return wrap_pi(self.samples[0].target_heading_rad);
        }
        if t_s >= self.duration_s {
            return wrap_pi(self.samples.last().unwrap().target_heading_rad);
        }
        let idx = match self.samples.binary_search_by(|s| s.time_s.total_cmp(&t_s)) {
            Ok(i) => i,
            Err(i) => i,
        };
        let lo = &self.samples[idx - 1];
        let hi = &self.samples[idx];
        let span = hi.time_s - lo.time_s;
        let alpha = if span > 1e-12 {
            (t_s - lo.time_s) / span
        } else {
            0.0
        };
        wrap_pi(
            lo.target_heading_rad + alpha * wrap_pi(hi.target_heading_rad - lo.target_heading_rad),
        )
    }

    /// feedforward angular rate (rad/s) of the baked heading profile at `t_s`:
    /// a forward difference of [`heading_at`](Self::heading_at) over
    /// `window_s`, clamped to the trajectory end so the divisor is the real
    /// remaining time. `heading_at_t` is the caller's already-known heading at
    /// `t_s`.
    pub fn heading_rate_from(&self, t_s: f64, heading_at_t: f64, window_s: f64) -> f64 {
        if let Some(profile) = &self.angular_profile {
            return profile.at(t_s).1;
        }
        let t_ahead = (t_s + window_s).min(self.duration_s);
        let dt = t_ahead - t_s;
        if dt > 1e-9 {
            wrap_pi(self.heading_at(t_ahead) - heading_at_t) / dt
        } else {
            0.0
        }
    }

    /// Angular velocity of the continuous heading reference (rad/s).
    pub fn angular_velocity_at(&self, t_s: f64) -> f64 {
        self.heading_rate_from(t_s, self.heading_at(t_s), 0.02)
    }

    #[cfg(test)]
    pub(crate) fn angular_profile_matches(&self, other: &Self) -> bool {
        self.angular_profile == other.angular_profile
    }

    /// The midpoint heading of one interpolation chord and a bound on its
    /// deviation anywhere on that chord. Analytic profiles include interior
    /// angular-rate extrema; unbounded profiles interpolate the shortest turn.
    pub(crate) fn chord_heading_bound(&self, index: usize) -> (f64, f64) {
        let a = &self.samples[index];
        let b = &self.samples[index + 1];
        let middle = (a.time_s + b.time_s) * 0.5;
        if let Some(profile) = &self.angular_profile {
            (
                self.heading_at(middle),
                profile
                    .motion_bound(a.time_s, middle)
                    .max(profile.motion_bound(middle, b.time_s)),
            )
        } else {
            let delta = wrap_pi(b.target_heading_rad - a.target_heading_rad);
            (a.target_heading_rad + delta * 0.5, delta.abs() * 0.5)
        }
    }

    /// Where what the contact check made of these samples is kept, shared
    /// with every clone made since [`Self::share_contact_kept`]; `None` for a
    /// trajectory no cache keeps.
    pub(crate) fn contact_kept(&self) -> Option<&ContactKept> {
        self.contact_kept.get().map(|kept| &**kept)
    }

    /// Give the trajectory a place for what the contact check makes of it
    /// that every clone made from now on shares: a cache that keeps it serves
    /// that with each copy.
    pub(crate) fn share_contact_kept(&self) {
        self.contact_kept.get_or_init(Default::default);
    }

    /// Drop what was read of the samples: the nearest-point chunks and the
    /// contact verdict, which a clone made before the change keeps.
    fn forget_reads(&mut self) {
        self.foot_chunks = std::sync::OnceLock::new();
        self.contact_kept = std::sync::OnceLock::new();
    }

    pub(crate) fn has_bounded_heading(&self) -> bool {
        self.angular_profile.is_some()
    }

    /// The greatest turn rate and angular acceleration the planned heading
    /// reaches over `start_s..=end_s`: its profile's, or none for a heading
    /// with no profile that holds over every sample the interval reaches.
    /// None where the heading has no such bound: a heading paced by
    /// distance, or one with no profile that turns.
    pub(crate) fn heading_motion_within(&self, start_s: f64, end_s: f64) -> Option<(f64, f64)> {
        if let Some(profile) = &self.angular_profile {
            return profile.rate_and_acceleration_within(start_s, end_s);
        }
        let first = self
            .samples
            .partition_point(|s| s.time_s < start_s)
            .saturating_sub(1);
        let last = self
            .samples
            .partition_point(|s| s.time_s <= end_s)
            .min(self.samples.len().saturating_sub(1));
        let held = self.samples.get(first).is_some_and(|from| {
            self.samples[first..=last.max(first)]
                .iter()
                .all(|s| s.target_heading_rad.to_bits() == from.target_heading_rad.to_bits())
        });
        held.then_some((0.0, 0.0))
    }
}

// Helpers

#[cfg(test)]
thread_local! {
    static HEADING_WORK: std::cell::Cell<(usize, usize)> = const { std::cell::Cell::new((0, 0)) };
}

/// The time at which a timeline of `count` points, each read as
/// `(time_s, arc_length_m)` by `at`, first reaches `fraction` of the path
/// distance it covers. A position along a drive is a fraction of distance
/// along the planned path: 0 leaves the previous waypoint and 1 arrives. A
/// timeline that covers no distance (a turn in place) has only its clock,
/// so the fraction falls back to its share of the duration. Arc length is
/// read linearly between neighbouring points; the grid is finer than the
/// drivetrain's tracking.
pub(crate) fn distance_fraction_time_by(
    count: usize,
    at: impl Fn(usize) -> (f64, f64),
    fraction: f64,
) -> f64 {
    let Some(last) = count.checked_sub(1) else {
        return 0.0;
    };
    let (start_s, start_m) = at(0);
    let (end_s, end_m) = at(last);
    let length = end_m - start_m;
    if fraction >= 1.0 {
        return end_s;
    }
    if length.is_nan() || length <= 1e-9 {
        return start_s + fraction.max(0.0) * (end_s - start_s);
    }
    if fraction <= 0.0 {
        return start_s;
    }
    let goal = start_m + fraction * length;
    // the first point at or past the goal; the arc never decreases.
    let (mut lo, mut hi) = (0, last);
    while lo < hi {
        let mid = (lo + hi) / 2;
        if at(mid).1 < goal {
            lo = mid + 1;
        } else {
            hi = mid;
        }
    }
    if lo == 0 {
        return start_s;
    }
    let (before_s, before_m) = at(lo - 1);
    let (after_s, after_m) = at(lo);
    let span = after_m - before_m;
    if span <= 1e-12 {
        return after_s;
    }
    before_s + (goal - before_m) / span * (after_s - before_s)
}

/// [`distance_fraction_time_by`] over trajectory samples.
pub(crate) fn distance_fraction_time(samples: &[TrajectorySample], fraction: f64) -> f64 {
    distance_fraction_time_by(
        samples.len(),
        |i| (samples[i].time_s, samples[i].arc_length_m),
        fraction,
    )
}

/// `heading` with each interior keyframe's authored fraction, a fraction of
/// path distance, replaced by the share of the timeline's duration at which
/// the timeline reaches that distance. The angular profiles schedule turns
/// on a clock, so they read these time fractions. A fraction of 0 is due
/// before translation starts and 1 at the end, on either basis, so both stay
/// as they are. The timeline starts at time zero.
pub(crate) fn keyframes_in_time_by<'a>(
    heading: &'a HeadingSpec,
    count: usize,
    at: impl Fn(usize) -> (f64, f64),
) -> Cow<'a, HeadingSpec> {
    let interior = |fraction: f64| fraction > 1e-9 && fraction < 1.0;
    if count < 2
        || !heading
            .keyframes
            .iter()
            .any(|key| interior(key.at_fraction))
    {
        return Cow::Borrowed(heading);
    }
    let duration = at(count - 1).0;
    if duration <= 0.0 || !duration.is_finite() {
        return Cow::Borrowed(heading);
    }
    let mut timed = heading.clone();
    for key in &mut timed.keyframes {
        if interior(key.at_fraction) {
            key.at_fraction =
                (distance_fraction_time_by(count, &at, key.at_fraction) / duration).clamp(0.0, 1.0);
        }
    }
    Cow::Owned(timed)
}

/// [`keyframes_in_time_by`] over trajectory samples.
pub(crate) fn keyframes_in_time<'a>(
    heading: &'a HeadingSpec,
    samples: &[TrajectorySample],
) -> Cow<'a, HeadingSpec> {
    keyframes_in_time_by(heading, samples.len(), |i| {
        (samples[i].time_s, samples[i].arc_length_m)
    })
}

/// Keep heading slope changes in the same sample schedule as translation.
/// `heading` carries its authored distance fractions.
fn insert_heading_events(samples: &mut Vec<TrajectorySample>, heading: &HeadingSpec) -> Vec<usize> {
    let heading = &*keyframes_in_time(heading, samples);
    if heading.face_travel
        || samples.len() < 2
        || !heading
            .keyframes
            .iter()
            .any(|k| k.at_fraction > 0.0 && k.at_fraction < 1.0)
    {
        return Vec::new();
    }
    let duration = samples.last().unwrap().time_s;
    if !duration.is_finite() || duration <= 0.0 {
        return Vec::new();
    }
    let mut events: Vec<_> = heading
        .keyframes
        .iter()
        .map(|k| k.at_fraction * duration)
        .filter(|time| *time > 0.0 && *time < duration)
        .collect();
    if let Some(last) = heading.keyframes.last().filter(|k| k.at_fraction < 1.0) {
        let cap = last
            .max_turn_rate_rad_s
            .unwrap_or(f64::INFINITY)
            .min(heading.max_angular_velocity_rad_s);
        if cap.is_finite() && cap > 0.0 && last.at_fraction > 0.0 {
            events.push(duration);
            let profile = compute_heading_profile(&events, &[], heading);
            let at_deadline = profile.headings_rad[events.len() - 2];
            events.pop();
            let arrival =
                last.at_fraction * duration + wrap_pi(last.angle_rad - at_deadline).abs() / cap;
            if arrival > last.at_fraction * duration && arrival < duration {
                events.push(arrival);
            }
        }
    }
    events.dedup();
    events.retain(|time| {
        samples
            .binary_search_by(|sample| sample.time_s.total_cmp(time))
            .is_err()
    });
    if events.is_empty() {
        return Vec::new();
    }
    let original = std::mem::take(samples);
    samples.reserve(original.len() + events.len());
    let mut indices = Vec::with_capacity(original.len());
    let mut events = events.into_iter().peekable();
    for (index, &sample) in original.iter().enumerate() {
        if index > 0 {
            let previous = original[index - 1];
            while let Some(&time) = events.peek().filter(|time| **time < sample.time_s) {
                let fraction = (time - previous.time_s) / (sample.time_s - previous.time_s);
                samples.push(TrajectorySample {
                    time_s: time,
                    arc_length_m: previous.arc_length_m
                        + fraction * (sample.arc_length_m - previous.arc_length_m),
                    position: lerp_point(previous.position, sample.position, fraction),
                    velocity: lerp_vector(previous.velocity, sample.velocity, fraction),
                    acceleration: lerp_vector(previous.acceleration, sample.acceleration, fraction),
                    target_heading_rad: 0.0,
                });
                events.next();
            }
        }
        indices.push(samples.len());
        samples.push(sample);
    }
    indices
}

#[inline(never)]
fn bake_differential_headings(
    trajectory: &mut [TrajectorySample],
    spatial: &[SpatialSample],
    mut direction: f64,
) {
    // Tank orientation follows the geometric tangent even at rest or
    // below a holonomic heading's minimum travel-speed threshold.
    for (sample, spatial) in trajectory.iter_mut().zip(spatial) {
        if spatial.length > 1e-9 {
            direction = spatial.tangent.dy_m.atan2_p(spatial.tangent.dx_m);
        }
        sample.target_heading_rad = direction;
    }
}

/// Apply a continuous heading profile to a trajectory's ordered sample times.
fn bake_angular_profile(samples: &mut [TrajectorySample], profile: &AngularProfile) {
    let mut angle = profile.angle_cursor();
    for sample in samples {
        sample.target_heading_rad = angle(sample.time_s);
    }
}

/// The travel headings one leg's samples were last baked with, by sample. A
/// leg slowed to fit its turns ([`Trajectory::retime_face_travel`]) is baked
/// again each round, and a sample whose velocity kept its bits keeps its
/// heading.
#[derive(Default)]
struct TravelHeadings(Vec<(Vector2d, f64)>);

impl TravelHeadings {
    /// the direction of `velocity`, sample `i`'s
    fn of(&mut self, i: usize, velocity: Vector2d) -> f64 {
        let same = |a: Vector2d, b: Vector2d| {
            a.dx_m.to_bits() == b.dx_m.to_bits() && a.dy_m.to_bits() == b.dy_m.to_bits()
        };
        match self.0.get(i) {
            Some(&(known, heading)) if same(known, velocity) => heading,
            slot => {
                let known = slot.is_some();
                let heading = velocity.dy_m.atan2_p(velocity.dx_m);
                if known {
                    self.0[i] = (velocity, heading);
                } else {
                    // a sample skipped at rest has no direction to keep
                    let none = Vector2d::new(f64::NAN, f64::NAN);
                    self.0.resize(i, (none, f64::NAN));
                    self.0.push((velocity, heading));
                }
                heading
            }
        }
    }
}

/// bake an already-normalized heading spec onto the trajectory samples. Its
/// keyframes carry authored distance fractions, which are placed on the
/// samples' own clock here. Travel headings are taken from and kept in
/// `known`.
fn bake_headings(
    samples: &mut [TrajectorySample],
    heading: &HeadingSpec,
    known: &mut TravelHeadings,
) {
    let heading = &*keyframes_in_time(heading, samples);
    if !heading.face_travel && heading.keyframes.is_empty() {
        for sample in samples {
            sample.target_heading_rad = heading.start_heading_rad;
        }
        return;
    }
    if heading.face_travel && heading.acceleration_is_bounded() {
        // The bounded profile keeps the rate cap itself
        // ([`Trajectory::rebuild_bounded_heading`]), so the travel headings
        // are not slewed here, and any speed above zero gives the travel
        // direction: both a slew and a speed threshold would move the
        // headings with the clock, which the bounded profile retimes.
        let mut direction = heading.start_heading_rad;
        known.0.reserve(samples.len().saturating_sub(known.0.len()));
        for (i, sample) in samples.iter_mut().enumerate() {
            if sample.velocity.magnitude() > 0.0 {
                direction = known.of(i, sample.velocity);
            }
            sample.target_heading_rad = direction;
        }
        if heading.turns_from_travel() {
            // From its first rotation target on the leg keeps its targets;
            // the bounded profile turns onto them as it turns through a
            // bend of the travel.
            let times: Vec<f64> = samples.iter().map(|s| s.time_s).collect();
            let travel: Vec<f64> = samples.iter().map(|s| s.target_heading_rad).collect();
            let asked = crate::rotation::travel_then_targets(&times, &travel, heading);
            for (sample, heading) in samples.iter_mut().zip(asked) {
                sample.target_heading_rad = heading;
            }
        }
        return;
    }
    let times: Vec<f64> = samples.iter().map(|s| s.time_s).collect();
    let travel_dirs = if heading.face_travel {
        let mut directions = Vec::with_capacity(samples.len());
        let mut last_dir = heading.start_heading_rad;
        // Travel direction holds through near-zero velocity instead of snapping
        // to field +X at a segment's start or stop.
        for s in samples.iter() {
            if s.velocity.magnitude() >= MIN_TRAVEL_SPEED_MPS {
                last_dir = s.velocity.dy_m.atan2_p(s.velocity.dx_m);
            }
            directions.push(last_dir);
        }
        directions
    } else {
        Vec::new()
    };
    #[cfg(test)]
    HEADING_WORK.with(|work| {
        let (directions, profiles) = work.get();
        work.set((directions + travel_dirs.len(), profiles + 1));
    });
    let profile = compute_heading_profile(&times, &travel_dirs, heading);
    for (sample, heading) in samples.iter_mut().zip(profile.headings_rad) {
        sample.target_heading_rad = heading;
    }
}

/// Samples on the clock of `speeds`: between adjacent samples the speed
/// ramps linearly from `v[i]` to `v[i+1]` over arc length `ds`, so the time
/// elapsed is `ds / v_avg`, `v_avg` the average speed (first-order accurate;
/// the sample spacing is finer than the drivetrain's tracking accuracy).
/// Velocities point along the spline's tangent; accelerations and headings
/// are left zero for the caller to fill in.
fn timed_samples(
    samples: &[SpatialSample],
    speeds: &[f64],
    bounded_heading: bool,
) -> Vec<TrajectorySample> {
    let n = samples.len();
    let mut trajectory_samples = Vec::with_capacity(n);
    let mut cumulative_t = 0.0;
    for i in 0..n {
        let s = &samples[i];
        let v_speed = speeds[i];
        // the tangent from the spline has arbitrary magnitude, so it is
        // normalized and scaled by the profiled speed.
        let tangent_mag = s.length;
        let velocity = if tangent_mag > 1e-9 {
            Vector2d::new(
                s.tangent.dx_m / tangent_mag * v_speed,
                s.tangent.dy_m / tangent_mag * v_speed,
            )
        } else {
            Vector2d::new(0.0, 0.0)
        };
        trajectory_samples.push(TrajectorySample {
            time_s: cumulative_t,
            arc_length_m: s.arc_length_m,
            position: s.position,
            velocity,
            acceleration: Vector2d::new(0.0, 0.0),
            target_heading_rad: 0.0,
        });
        if i + 1 < n {
            let ds = samples[i + 1].arc_length_m - s.arc_length_m;
            let v_avg = (v_speed + speeds[i + 1]) * 0.5;
            // Time advances only when the interval has speed; a zero-ceiling
            // interval holds the clock (see the zero-ceiling test).
            if v_avg > if bounded_heading { 0.0 } else { 1e-9 } {
                cumulative_t += ds / v_avg;
            }
        }
    }
    trajectory_samples
}

/// sample the spline at each segment's count of `samples_per_segment`
/// ([`Sampling::count`]) and once more at its end.
/// Records position, tangent, curvature, and cumulative arc length at each.
pub(crate) fn sample_spline(
    spline: &Spline,
    samples_per_segment: impl Into<Sampling>,
) -> Vec<SpatialSample> {
    let samples_per_segment: Sampling = samples_per_segment.into();
    let n_segs = spline.segment_count();
    let total_samples = (0..n_segs)
        .map(|index| samples_per_segment.count_in(spline, index))
        .sum::<usize>()
        + 1;

    let mut samples = Vec::with_capacity(total_samples);
    let mut arc_length = 0.0;
    let mut prev_pos: Option<Point2d> = None;

    for seg_idx in 0..n_segs {
        // sample this segment at u = 0, 1/n, 2/n, ..., (n-1)/n.
        // the final sample of the spline (u=1 of the last segment) gets
        // handled below after the main loop.
        let n = samples_per_segment.count_in(spline, seg_idx);
        crate::spline::with_sampling_basis(seg_idx, n, |basis| {
            for i in 0..n {
                let u = i as f64 / n as f64;
                let s_global = seg_idx as f64 + u;
                let (pos, tangent, second) = basis.map_or_else(
                    || spline.evaluate_with_derivatives_in(seg_idx, s_global),
                    |basis| basis.at(i).evaluate(&spline.segments()[seg_idx]),
                );

                if let Some(p_prev) = prev_pos {
                    let dx = pos.x_m - p_prev.x_m;
                    let dy = pos.y_m - p_prev.y_m;
                    arc_length += (dx * dx + dy * dy).sqrt();
                }

                samples.push(SpatialSample {
                    arc_length_m: arc_length,
                    ..SpatialSample::of(pos, tangent, second)
                });
                prev_pos = Some(pos);
            }
        });
    }

    // final sample: the very end of the spline.
    let s_final = n_segs as f64;
    let (pos, tangent, second) = spline.evaluate_with_derivatives(s_final);
    if let Some(p_prev) = prev_pos {
        let dx = pos.x_m - p_prev.x_m;
        let dy = pos.y_m - p_prev.y_m;
        arc_length += (dx * dx + dy * dy).sqrt();
    }
    samples.push(SpatialSample {
        arc_length_m: arc_length,
        ..SpatialSample::of(pos, tangent, second)
    });

    samples
}

/// One sample along the spline in spatial coordinates, before velocity
/// profiling. Private internal type.
#[derive(Debug, Clone, Copy)]
pub(crate) struct SpatialSample {
    pub(crate) position: Point2d,
    pub(crate) tangent: Vector2d,
    pub(crate) curvature: f64,
    pub(crate) arc_length_m: f64,
    /// the tangent scaled to unit length, or zero for one of length 1e-9 or
    /// less, which the interval bounds read for each interval's turn
    pub(crate) unit: Vector2d,
    /// the tangent's length ([`Vector2d::magnitude`]), which scales it to
    /// the profiled speed
    pub(crate) length: f64,
}

impl SpatialSample {
    /// the sample at `position`, with the spline's first and second
    /// derivatives there and no arc length yet. Curvature is evaluated
    /// analytically: for a cubic Hermite r(u), κ = |x'y'' − y'x''| /
    /// (x'² + y'²)^(3/2), exact and independent of the parameterization,
    /// and zero where the tangent is degenerate (a squared length under
    /// 1e-12, as from duplicated control points), whose direction is
    /// undefined. The unit tangent, the curvature and the length share one
    /// squared length and its square root.
    pub(crate) fn of(position: Point2d, tangent: Vector2d, second: Vector2d) -> Self {
        let squared = tangent.dx_m * tangent.dx_m + tangent.dy_m * tangent.dy_m;
        let length = squared.sqrt();
        let unit = if length > 1e-9 {
            tangent.scale(1.0 / length)
        } else {
            Vector2d::new(0.0, 0.0)
        };
        let curvature = if squared < 1e-12 {
            0.0
        } else {
            let cross = tangent.dx_m * second.dy_m - tangent.dy_m * second.dx_m;
            (cross / (squared * length)).abs()
        };
        SpatialSample {
            position,
            tangent,
            curvature,
            arc_length_m: 0.0,
            unit,
            length,
        }
    }

    /// the sample with its `unit` and `length` made from its tangent
    #[cfg(test)]
    fn with_unit(mut self) -> Self {
        self.unit = unit_tangent_of(self.tangent);
        self.length = self.tangent.magnitude();
        self
    }
}

/// a tangent scaled to unit length, or zero for one of length 1e-9 or less
#[cfg(test)]
fn unit_tangent_of(tangent: Vector2d) -> Vector2d {
    let magnitude = tangent.magnitude();
    if magnitude > 1e-9 {
        tangent.scale(1.0 / magnitude)
    } else {
        Vector2d::new(0.0, 0.0)
    }
}

/// [`velocity_profile_resumed`] with no earlier profile and no record
#[cfg(test)]
fn velocity_profile(
    samples: &[SpatialSample],
    constraints: TrajectoryConstraints,
    profile: Vec<f64>,
) -> Vec<f64> {
    velocity_profile_resumed(samples, constraints, profile, None, None, None)
}

/// One profile of a sample grid ([`profile_pass`]): the speeds each of its
/// sweeps read and made, the record a later profile resumes from
/// ([`Resumed`]).
#[derive(Debug, Default, Clone)]
pub(crate) struct ProfilePass {
    /// the ceilings the forward sweep started from
    ceiling: Vec<f64>,
    /// the forward sweep's speeds, before the end speed caps the last
    forward: Vec<f64>,
    /// the backward sweep's speeds, which the interval bounds start from
    backward: Vec<f64>,
    /// whether the interval bounds ran; a profile whose limits or speeds
    /// they refuse keeps its passes' speeds
    intervals: bool,
    /// the speed carried into each equal-speed step: the first sample's,
    /// then each step's later sample as the step left it
    equal_state: Vec<f64>,
    /// the speeds after the equal-speed steps
    equal: Vec<f64>,
    /// the speeds after the interval bounds' forward sweep
    interval_forward: Vec<f64>,
    /// the speeds after the backward sweep, the profile's speeds
    interval_backward: Vec<f64>,
    /// for each sweep of the interval bounds, the rate its bracket search
    /// starts from before each step and after the last
    /// ([`DemandBracket::new`]'s guess). The rate decides no speed, only
    /// where the search starts; a step taken from an earlier profile takes
    /// its rate too, so the steps after it search as the earlier ones did.
    interval_rates: [Vec<f64>; 2],
}

impl ProfilePass {
    /// the bytes this record of a profile holds
    pub(crate) fn held_bytes(&self) -> usize {
        let speeds = [
            &self.ceiling,
            &self.forward,
            &self.backward,
            &self.equal_state,
            &self.equal,
            &self.interval_forward,
            &self.interval_backward,
            &self.interval_rates[0],
            &self.interval_rates[1],
        ];
        std::mem::size_of::<Self>()
            + speeds
                .iter()
                .map(|speeds| 8 * speeds.capacity())
                .sum::<usize>()
    }

    /// the ceilings this profile started from
    pub(crate) fn ceiling(&self) -> &[f64] {
        &self.ceiling
    }
}

/// An earlier profile a profile resumes from: a step of any sweep whose
/// sample geometry is the earlier grid's (an index under `geometry`), and
/// whose carried speed and input speed are the bits the earlier step read,
/// makes the bits the earlier step made, which it takes without computing
/// them. The sweeps' limits are the earlier profile's
/// ([`crate::plan_reuse::Resume`]).
#[derive(Clone, Copy)]
pub(crate) struct Resumed<'a> {
    pub(crate) pass: &'a ProfilePass,
    /// how many leading samples have the earlier grid's arc length,
    /// curvature and unit tangent to the bit
    pub(crate) geometry: usize,
}

/// whether two speeds are the same to the bit
fn same_bits(a: f64, b: f64) -> bool {
    a.to_bits() == b.to_bits()
}

/// [`velocity_profile_resumed`] then
/// [`constrain_velocity_intervals_resumed`], one profile of a grid's
/// ceilings, resuming `resumed`'s steps and keeping its own in `trace`
fn profile_pass(
    samples: &[SpatialSample],
    constraints: TrajectoryConstraints,
    ceiling: Vec<f64>,
    kept: Option<&IntervalBounds>,
    resumed: Option<Resumed<'_>>,
    trace: Option<&mut ProfilePass>,
) -> Vec<f64> {
    profile_pass_scaled(samples, constraints, ceiling, kept, resumed, trace, None)
}

/// [`profile_pass`] with each step's acceleration limit scaled by the
/// smaller of `acceleration_scale` at its two samples. The interval bounds
/// keep the unscaled limit; they only lower speeds, so the scaled passes
/// still bound every step.
fn profile_pass_scaled(
    samples: &[SpatialSample],
    constraints: TrajectoryConstraints,
    ceiling: Vec<f64>,
    kept: Option<&IntervalBounds>,
    resumed: Option<Resumed<'_>>,
    mut trace: Option<&mut ProfilePass>,
    mecanum: Option<&MecanumPass>,
) -> Vec<f64> {
    let mut speeds = velocity_profile_resumed(
        samples,
        constraints,
        ceiling,
        resumed,
        trace.as_deref_mut(),
        mecanum,
    );
    constrain_velocity_intervals_resumed(samples, constraints, &mut speeds, kept, resumed, trace);
    speeds
}

/// a speed cap over a stretch of the path: `(from_m, to_m, cap_mps)`
type StretchCap = (f64, f64, f64);

/// The share of a stretch's time that splitting it must come in under
/// ([`Trajectory::module_speed_shares`]). A leg planned again partway through
/// its own turn enters near the rate it wants, and keeps that turn.
const SPLIT_GAIN: f64 = 0.95;

/// The translation a swerve module's speed leaves while the spin a leg is
/// entered with slows to rest ([`Trajectory::spin_down`]).
#[derive(Debug, Clone, Copy)]
struct SpinDown {
    /// the constant rate the spin slows at (rad/s^2)
    alpha_rad_s2: f64,
    /// the time the spin takes to stop
    duration_s: f64,
    /// the time the robot takes over `distance_m`, no less than `duration_s`
    time_s: f64,
    /// the distance the spin has stopped within
    distance_m: f64,
    /// whether that distance ends at a path sample
    at_sample: bool,
    /// the speed the robot leaves that distance at
    exit_mps: f64,
    /// the most the robot drives at over it, at which its turn still slows
    /// at `alpha_rad_s2`
    ceiling_mps: f64,
    /// the speed the spin leaves at its fastest
    entry_mps: f64,
    /// how fast that speed grows as the spin slows (m/s^2)
    gain_mps2: f64,
}

impl SpinDown {
    /// The speed the spin leaves `distance_m` into the leg. A spin slowing
    /// evenly leaves a speed that grows evenly with time, and a robot no
    /// faster than that speed takes at least as long to get there.
    fn cap_at(&self, distance_m: f64) -> f64 {
        let squared = self.entry_mps * self.entry_mps + 2.0 * self.gain_mps2 * distance_m.max(0.0);
        squared.sqrt().min(self.ceiling_mps)
    }
}

/// How a leg's turns share a swerve module's speed with its travel
/// ([`Trajectory::module_speed_shares`]).
struct ModuleShares {
    /// the leg's heading spec with each turn's caps lowered to its share
    heading: HeadingSpec,
    caps: Vec<StretchCap>,
    /// the spin the leg slows to rest before its first turn
    spin_down: Option<SpinDown>,
}

/// The least time to drive `length_m` from `from_mps` to at most `to_mps` at
/// up to `cap_mps`, changing speed at `acceleration_mps2`.
fn driving_time(
    length_m: f64,
    from_mps: f64,
    to_mps: f64,
    cap_mps: f64,
    acceleration_mps2: f64,
) -> f64 {
    let from = from_mps.min(cap_mps);
    let gained = 2.0 * acceleration_mps2 * length_m;
    let to = to_mps.min(cap_mps).min((from * from + gained).sqrt());
    let peak = (0.5 * (from * from + to * to + gained)).sqrt().min(cap_mps);
    let ramps = (2.0 * peak * peak - from * from - to * to) / (2.0 * acceleration_mps2);
    (2.0 * peak - from - to).max(0.0) / acceleration_mps2 + (length_m - ramps).max(0.0) / peak
}

/// which whole-leg turn cap a profile pass applies
#[derive(Default)]
struct WholeLegCap {
    /// cap at the leg's length over the turn time rather than
    /// [`whole_leg_cap`]
    length_over_turn: bool,
}

#[cfg(test)]
thread_local! {
    /// cap every turn-limited leg at its length over the turn time, the
    /// cap [`whole_leg_cap`] replaced, for tests that compare the two
    static LENGTH_OVER_TURN_ONLY: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
}

/// whether this thread caps every turn-limited leg at its length over the
/// turn time ([`LENGTH_OVER_TURN_ONLY`]); never outside tests
#[inline(always)]
fn length_over_turn_only() -> bool {
    #[cfg(test)]
    {
        LENGTH_OVER_TURN_ONLY.with(std::cell::Cell::get)
    }
    #[cfg(not(test))]
    {
        false
    }
}

/// how much longer than its turn a leg capped by [`whole_leg_cap`] may take
const WHOLE_LEG_CAP_SLACK_S: f64 = 1e-6;

/// The highest speed cap under which the profile `speeds` over `samples`
/// still takes `required` seconds, the time of a turn made over the whole
/// leg. A constant cap keeps a feasible profile feasible, and no profile
/// under that ceiling is faster, so the capped profile is `speeds` cut at
/// the cap; its time is summed as the trajectory sums it and falls as the
/// cap rises. `floor`, the leg's length over the required time, always
/// takes long enough, since no stretch is driven faster than it, but the
/// ramps at each end make the leg take longer still. The cap is found
/// between `floor` and the profile's top speed by false position, kept on
/// the side that takes at least `required`, within
/// [`WHOLE_LEG_CAP_SLACK_S`] of it.
fn whole_leg_cap(samples: &[SpatialSample], speeds: &[f64], floor: f64, required: f64) -> f64 {
    let time_at = |cap: f64| -> f64 {
        samples
            .windows(2)
            .zip(speeds.windows(2))
            .map(|(points, speeds)| {
                let average = 0.5 * (speeds[0].min(cap) + speeds[1].min(cap));
                if average > 0.0 {
                    (points[1].arc_length_m - points[0].arc_length_m) / average
                } else {
                    0.0
                }
            })
            .sum()
    };
    let top = speeds.iter().copied().fold(0.0, f64::max);
    if !(floor.is_finite() && floor > 0.0 && top > floor) {
        return floor;
    }
    let (mut low, mut high) = (floor, top);
    // the slack at each end, and the weights false position reads, which
    // the Illinois variant halves at an end kept twice running
    let (mut slack_low, slack_high) = (time_at(low) - required, time_at(high) - required);
    if !(slack_low >= 0.0 && slack_high < 0.0) {
        return floor;
    }
    let (mut weight_low, mut weight_high) = (slack_low, slack_high);
    let mut kept_low = None;
    for _ in 0..24 {
        if slack_low <= WHOLE_LEG_CAP_SLACK_S || high - low <= 1e-12 * high {
            break;
        }
        let cap = high - weight_high * (high - low) / (weight_high - weight_low);
        if !(cap > low && cap < high) {
            break;
        }
        let slack = time_at(cap) - required;
        if slack >= 0.0 {
            low = cap;
            slack_low = slack;
            weight_low = slack;
            if kept_low == Some(true) {
                weight_high *= 0.5;
            }
            kept_low = Some(true);
        } else {
            high = cap;
            weight_high = slack;
            if kept_low == Some(false) {
                weight_low *= 0.5;
            }
            kept_low = Some(false);
        }
    }
    low
}

/// how much longer than its turn a leg capped by [`ramped_leg_cap`] may take
const RAMPED_CAP_SLACK_S: f64 = 1e-10;

/// The speeds a turn-limited leg may keep near its ends while the rest of
/// it waits out the turn: at each sample, the faster of the speed braking
/// from the leg's start speed reaches there and the speed from which
/// accelerating reaches its end speed. A leg capped below these
/// ([`ramped_leg_cap`]) slows only as far in as its start speed can brake
/// and is back up to its end speed when it hands over, so the next leg
/// starts as fast as this one's profile allows. Each step takes the least
/// longitudinal budget any speed on its ramp leaves: the drive's
/// acceleration at the ramp's top speed, which the curve never undercuts
/// below it, within the elliptical budget at that speed on the sharper
/// curvature of the step's ends. The ramps therefore stay within what the
/// profile pass gives, and the leg's end speed survives it.
fn end_ramps(
    samples: &[SpatialSample],
    speeds: &[f64],
    constraints: &TrajectoryConstraints,
) -> Vec<f64> {
    let n = samples.len();
    let mut ramps = vec![0.0; n];
    if n < 2 || speeds.len() != n {
        return ramps;
    }
    let (start, end) = (speeds[0], speeds[n - 1]);
    let budget = |speed: f64, curvature: f64, rising: bool| {
        let mut along = constraints.max_acceleration_mps2.max(0.0);
        if rising {
            if let Some(drive) = constraints.drive.filter(DriveAcceleration::is_valid) {
                along = along.min(drive.at(speed));
            }
        }
        let lateral = if constraints.max_centripetal_mps2 > 0.0 {
            speed * speed * curvature / constraints.max_centripetal_mps2
        } else {
            0.0
        };
        along * (1.0 - lateral * lateral).max(0.0).sqrt()
    };
    let curvature = |i: usize| {
        samples[i]
            .curvature
            .abs()
            .max(samples[i + 1].curvature.abs())
    };
    // a step from `high` to the slower end of an interval whose speed the
    // profile interpolates linearly: its acceleration `v dv/ds` peaks at the
    // faster end, so `high (high - low) <= a ds` keeps every point of it
    // within `a`
    let lower = |high: f64, along: f64, ds: f64| {
        if high > 0.0 {
            (high - along * ds / high).max(0.0)
        } else {
            0.0
        }
    };
    let mut braking = start;
    ramps[0] = start;
    for i in 0..n - 1 {
        let ds = samples[i + 1].arc_length_m - samples[i].arc_length_m;
        braking = lower(braking, budget(start, curvature(i), false), ds);
        ramps[i + 1] = braking;
    }
    let mut rising = end;
    ramps[n - 1] = ramps[n - 1].max(end);
    for i in (0..n - 1).rev() {
        let ds = samples[i + 1].arc_length_m - samples[i].arc_length_m;
        rising = lower(rising, budget(end, curvature(i), true), ds);
        ramps[i] = ramps[i].max(rising);
    }
    ramps
}

/// The constant cap `c` under which `speeds`, each held to the larger of
/// `c` and its sample's ramp from [`end_ramps`], still take `required`
/// seconds, kept on the side that takes at least that long, within
/// [`RAMPED_CAP_SLACK_S`]. Below the turn time a ramped leg waits at the
/// cap through its middle and keeps its ends' speeds, where a constant cap
/// ([`whole_leg_cap`]) cuts them too. `None` where the ramps alone take
/// less than `required` at any cap, or nothing in them rises above the
/// constant cap.
fn ramped_leg_cap(
    samples: &[SpatialSample],
    speeds: &[f64],
    ramps: &[f64],
    floor: f64,
    required: f64,
) -> Option<f64> {
    let time_at = |cap: f64| -> f64 {
        samples
            .windows(2)
            .zip(speeds.windows(2).zip(ramps.windows(2)))
            .map(|(points, (speeds, ramps))| {
                let average =
                    0.5 * (speeds[0].min(cap.max(ramps[0])) + speeds[1].min(cap.max(ramps[1])));
                if average > 0.0 {
                    (points[1].arc_length_m - points[0].arc_length_m) / average
                } else {
                    f64::INFINITY
                }
            })
            .sum()
    };
    let top = speeds.iter().copied().fold(0.0, f64::max);
    if !(floor.is_finite() && floor > 0.0 && top > floor && required.is_finite()) {
        return None;
    }
    let constant = whole_leg_cap(samples, speeds, floor, required);
    if ramps
        .first()
        .copied()
        .unwrap_or(0.0)
        .max(ramps.last().copied().unwrap_or(0.0))
        <= constant
    {
        return None;
    }
    // the cap that takes at least `required`: the constant cap's, lowered
    // while the ramps' faster ends shorten the leg below it
    let mut low = constant;
    let mut slack_low = time_at(low) - required;
    for _ in 0..40 {
        if slack_low >= 0.0 {
            break;
        }
        low *= 0.5;
        slack_low = time_at(low) - required;
    }
    if !(slack_low >= 0.0 && slack_low.is_finite()) {
        return None;
    }
    let mut high = constant.max(low);
    let slack_high = time_at(high) - required;
    if slack_high >= 0.0 {
        return Some(high);
    }
    // false position, the Illinois variant halving the weight of an end
    // kept twice running, as in [`whole_leg_cap`]
    let (mut weight_low, mut weight_high) = (slack_low, slack_high);
    let mut kept_low = None;
    for _ in 0..80 {
        if slack_low <= RAMPED_CAP_SLACK_S || high - low <= 1e-12 * high {
            break;
        }
        let mut cap = high - weight_high * (high - low) / (weight_high - weight_low);
        if !(cap > low && cap < high) {
            cap = 0.5 * (low + high);
        }
        let slack = time_at(cap) - required;
        if slack >= 0.0 {
            low = cap;
            slack_low = slack;
            weight_low = slack;
            if kept_low == Some(true) {
                weight_high *= 0.5;
            }
            kept_low = Some(true);
        } else {
            high = cap;
            weight_high = slack;
            if kept_low == Some(false) {
                weight_low *= 0.5;
            }
            kept_low = Some(false);
        }
    }
    Some(low)
}

/// apply reachability and braking limits to a nonempty sample grid's ceilings.
/// each forward step consumes its ceiling before replacing it; each backward
/// step consumes its forward speed before replacing it with the final speed.
/// A step `resumed` stands for takes the earlier profile's speed
/// ([`Resumed`]); `trace` keeps the ceilings and both passes' speeds.
fn velocity_profile_resumed(
    samples: &[SpatialSample],
    constraints: TrajectoryConstraints,
    mut profile: Vec<f64>,
    resumed: Option<Resumed<'_>>,
    mut trace: Option<&mut ProfilePass>,
    mecanum: Option<&MecanumPass>,
) -> Vec<f64> {
    if let Some(trace) = trace.as_deref_mut() {
        trace.ceiling.clone_from(&profile);
    }
    let free = budget_free_curvature(constraints, &profile);
    let budget = |v: f64, curvature: f64| {
        if curvature.abs() <= free {
            constraints.max_acceleration_mps2
        } else {
            longitudinal_accel_budget(
                constraints.max_acceleration_mps2,
                constraints.max_centripetal_mps2,
                v,
                curvature,
            )
        }
    };
    // A step from a speed at or above the speed it bounds keeps the speed it
    // bounds, without its square root. With a limit of zero or more the
    // budget is zero or more, or not a number, and with a step of zero or
    // more the root is taken of at least the rounded square of the speed
    // before, or of not a number, which `min` passes over. The rounded root
    // of a positive speed's rounded square is that speed while the square is
    // normal, so the root is no less than the speed bounded. A limit below
    // zero, a bounded speed too small for that, or a step that is not a
    // length takes the root.
    let keeps = constraints.max_acceleration_mps2 >= 0.0;
    let kept = |from: f64, at: f64, ds: f64| keeps && from >= at && at > 1e-100 && ds >= 0.0;
    // a carried-in start speed must respect the ceiling at the first sample.
    profile[0] = constraints.start_velocity_mps.min(profile[0]);
    for i in 1..samples.len() {
        if let Some(Resumed { pass, geometry }) = resumed {
            if i < geometry
                && same_bits(profile[i - 1], pass.forward[i - 1])
                && same_bits(profile[i], pass.ceiling[i])
            {
                profile[i] = pass.forward[i];
                continue;
            }
        }
        let ds = samples[i].arc_length_m - samples[i - 1].arc_length_m;
        if kept(profile[i - 1], profile[i], ds) {
            continue;
        }
        // lateral demand at the upstream speed reduces available acceleration,
        // and so does the drive's back EMF and loss at that speed.
        let mut a_long = budget(profile[i - 1], samples[i].curvature);
        if let Some(drive) = constraints.drive {
            a_long = drive.step_budget(a_long, profile[i - 1], ds);
        }
        if let Some(mecanum) = mecanum {
            if let Some(bound) = mecanum.acceleration_bounds.get(i - 1) {
                a_long =
                    a_long.min(bound.at(profile[i - 1], ds, constraints.max_acceleration_mps2));
            } else {
                a_long *= mecanum.acceleration_scale[i - 1].min(mecanum.acceleration_scale[i]);
            }
        }
        let v_accel = (profile[i - 1].powi(2) + 2.0 * a_long * ds).sqrt();
        profile[i] = v_accel.min(profile[i]);
    }

    if let Some(trace) = trace.as_deref_mut() {
        trace.forward.clone_from(&profile);
    }
    let n = samples.len();
    profile[n - 1] = constraints.end_velocity_mps.min(profile[n - 1]);
    for i in (0..n - 1).rev() {
        if let Some(Resumed { pass, geometry }) = resumed {
            if i + 1 < geometry
                && same_bits(profile[i + 1], pass.backward[i + 1])
                && same_bits(profile[i], pass.forward[i])
            {
                profile[i] = pass.backward[i];
                continue;
            }
        }
        let ds = samples[i + 1].arc_length_m - samples[i].arc_length_m;
        if kept(profile[i + 1], profile[i], ds) {
            continue;
        }
        // lateral demand at the downstream speed reduces available braking.
        let mut a_long = budget(profile[i + 1], samples[i].curvature);
        if let Some(mecanum) = mecanum {
            if let Some(bound) = mecanum.acceleration_bounds.get(i) {
                a_long =
                    a_long.min(bound.at(profile[i + 1], ds, constraints.max_acceleration_mps2));
            } else {
                a_long *= mecanum.acceleration_scale[i].min(mecanum.acceleration_scale[i + 1]);
            }
        }
        let v_decel = (profile[i + 1].powi(2) + 2.0 * a_long * ds).sqrt();
        profile[i] = profile[i].min(v_decel);
    }
    if let Some(trace) = trace {
        trace.backward.clone_from(&profile);
    }
    profile
}

/// Bound acceleration across interpolated velocity intervals. Curvature at
/// isolated samples does not bound the change in travel direction between them.
/// [`constrain_velocity_intervals_resumed`] with no memo, earlier profile or
/// record.
#[cfg(test)]
fn constrain_velocity_intervals(
    samples: &[SpatialSample],
    constraints: TrajectoryConstraints,
    speeds: &mut [f64],
) {
    constrain_velocity_intervals_kept(samples, constraints, speeds, None);
}

/// the bisected speed bounds of sample intervals, by every input of the
/// bisection as bits ([`BoundKey`]). A bound is a function of those alone; a
/// routed preview profiles a route again for every junction speed it
/// settles, and each move of a drag profiles the stretches the move left
/// alone again: of the 37,538 bisections of Collect Balls dragged 1 mm for
/// ten steps, 6,776 are distinct. A direct-mapped table: each key in the slot
/// its hash names, a new bound in place of the one there. It starts at
/// [`INTERVAL_BOUND_SLOTS_FIRST`] slots and quadruples, up to
/// [`INTERVAL_BOUND_SLOTS`], as it takes as many bounds as it has slots, so
/// a single plan does not pay for a drag's table.
#[derive(Default)]
pub(crate) struct IntervalBounds {
    table: std::sync::Mutex<BoundTable>,
}

#[derive(Default)]
struct BoundTable {
    slots: Vec<Option<(BoundKey, f64)>>,
    /// bounds put since the table last grew
    taken: usize,
}

/// how many slots [`IntervalBounds`] starts with
const INTERVAL_BOUND_SLOTS_FIRST: usize = 1 << 8;

/// how many slots [`IntervalBounds`] grows to at most (1.4 MB)
const INTERVAL_BOUND_SLOTS: usize = 1 << 14;

/// the inputs of one interval's bisection, as bits: the interval's length and
/// the cosine and sine of its turn, the inverse squared acceleration limits,
/// the steer-rate limit, the speeds at its slow and fast ends and the sweep's
/// direction
#[derive(Clone, Copy)]
struct BoundKey([u64; 9]);

impl BoundKey {
    /// the slot this key goes in, of `slots` (a power of two)
    fn slot(&self, slots: usize) -> usize {
        let hash = crate::pathfinding::words_hash(&self.0);
        (hash >> 32) as usize & (slots - 1)
    }

    fn matches(&self, other: &Self) -> bool {
        crate::pathfinding::words_equal(&self.0, &other.0)
    }
}

impl BoundTable {
    /// the bound kept for `key`, if its slot holds it
    fn get(&self, key: &BoundKey) -> Option<f64> {
        let slots = &self.slots;
        if slots.is_empty() {
            return None;
        }
        match &slots[key.slot(slots.len())] {
            Some((kept, bound)) if kept.matches(key) => Some(*bound),
            _ => None,
        }
    }

    /// keep `bound` for `key` in its slot
    fn put(&mut self, key: BoundKey, bound: f64) {
        let BoundTable { slots, taken } = self;
        if slots.is_empty() {
            slots.resize(INTERVAL_BOUND_SLOTS_FIRST, None);
        } else if *taken >= slots.len() && slots.len() < INTERVAL_BOUND_SLOTS {
            let size = slots.len() * 4;
            let mut grown = vec![None; size];
            for (kept, bound) in slots.iter().flatten() {
                grown[kept.slot(size)] = Some((*kept, *bound));
            }
            *slots = grown;
            *taken = 0;
        }
        let at = key.slot(slots.len());
        slots[at] = Some((key, bound));
        *taken += 1;
    }
}

#[cfg(test)]
impl IntervalBounds {
    /// a hold on the table, as a profile on another thread takes it
    pub(crate) fn hold(&self) -> impl Sized + '_ {
        self.table.lock().unwrap_or_else(|e| e.into_inner())
    }
}

/// [`constrain_velocity_intervals_resumed`] with no earlier profile and no
/// record
#[cfg(test)]
fn constrain_velocity_intervals_kept(
    samples: &[SpatialSample],
    constraints: TrajectoryConstraints,
    speeds: &mut [f64],
    kept: Option<&IntervalBounds>,
) {
    constrain_velocity_intervals_resumed(samples, constraints, speeds, kept, None, None);
}

/// Bound acceleration across the interpolated velocity intervals of a
/// profile's passes ([`profile_pass`]), each interval's bisected bound taken
/// from or kept in `kept` ([`IntervalBounds`]). A step `resumed` stands for
/// takes the earlier profile's speeds ([`Resumed`]); `trace` keeps the
/// speeds of each sweep.
fn constrain_velocity_intervals_resumed(
    samples: &[SpatialSample],
    constraints: TrajectoryConstraints,
    speeds: &mut [f64],
    kept: Option<&IntervalBounds>,
    resumed: Option<Resumed<'_>>,
    mut trace: Option<&mut ProfilePass>,
) {
    // held for the whole profile, which locks once rather than twice per
    // interval; a profile that finds the table held by another thread's
    // bisects without it, to the same bounds, and does not wait
    // ([`crate::pathfinding::lock_if_free`])
    let mut kept = kept.and_then(|kept| crate::pathfinding::lock_if_free(&kept.table));
    let longitudinal = constraints.max_acceleration_mps2;
    let lateral = constraints.max_centripetal_mps2;
    if !longitudinal.is_finite()
        || longitudinal <= 0.0
        || !lateral.is_finite()
        || lateral <= 0.0
        || speeds.iter().any(|v| !v.is_finite() || *v < 0.0)
    {
        return;
    }
    // an earlier profile whose interval bounds ran
    let resumed = resumed.filter(|resumed| resumed.pass.intervals);
    if let Some(trace) = trace.as_deref_mut() {
        trace.intervals = true;
        trace.equal_state.clear();
        trace.equal_state.push(speeds[0]);
    }
    let inverse_longitudinal_squared = 1.0 / (longitudinal * longitudinal);
    let inverse_lateral_squared = 1.0 / (lateral * lateral);
    // an interval's length and the cosine and sine of its turn, by its
    // second sample
    let geometry = |i: usize| {
        let (first, second) = (samples[i - 1].unit, samples[i].unit);
        let distance = samples[i].arc_length_m - samples[i - 1].arc_length_m;
        let cosine = first.dx_m * second.dx_m + first.dy_m * second.dy_m;
        let sine = first.dx_m * second.dy_m - first.dy_m * second.dx_m;
        (distance, cosine, sine)
    };
    let steer_rate = constraints.max_steer_rate_radps;
    let steers = steer_rate.is_finite() && steer_rate > 0.0;
    let demand_of = |(distance, cosine, sine): (f64, f64, f64)| {
        move |first: f64, second: f64, cutoff: f64| {
            let acceleration = interval_acceleration_demand_until(
                distance,
                cosine,
                sine,
                first,
                second,
                inverse_longitudinal_squared,
                inverse_lateral_squared,
                cutoff,
            );
            if acceleration > cutoff || !steers {
                return acceleration;
            }
            // Both demands scale with the fourth power of a uniform speed change.
            acceleration.max(
                (interval_turn_rate(distance, cosine, sine, first, second) / steer_rate).powi(4),
            )
        }
    };
    // Equal-speed turns establish feasible lower brackets for both sweeps.
    for i in 1..samples.len() {
        let resumes = resumed.is_some_and(|Resumed { pass, geometry }| {
            i < geometry
                && same_bits(speeds[i - 1], pass.equal_state[i - 1])
                && same_bits(speeds[i], pass.backward[i])
        });
        if let (true, Some(Resumed { pass, .. })) = (resumes, resumed) {
            speeds[i - 1] = pass.equal[i - 1];
            speeds[i] = pass.equal_state[i];
        } else {
            let shape = geometry(i);
            // Equal speeds on an exact straight interval cannot lower the shared cap.
            if shape.1 != 1.0 || shape.2 != 0.0 {
                let demand = demand_of(shape);
                let slow = speeds[i - 1].min(speeds[i]);
                let equal_demand = demand(slow, slow, f64::INFINITY);
                if equal_demand > 1.0 {
                    let cap = slow / equal_demand.sqrt().sqrt();
                    speeds[i - 1] = cap;
                    speeds[i] = cap;
                }
            }
        }
        if let Some(trace) = trace.as_deref_mut() {
            trace.equal_state.push(speeds[i]);
        }
    }
    if let Some(trace) = trace.as_deref_mut() {
        trace.equal.clear();
        trace.equal.extend_from_slice(speeds);
    }
    for forward in [true, false] {
        // a straight interval's rate under the longitudinal limit alone
        let mut rate = longitudinal;
        let sweep = usize::from(!forward);
        if let Some(trace) = trace.as_deref_mut() {
            trace.interval_rates[sweep].clear();
        }
        for step in 1..samples.len() {
            if let Some(trace) = trace.as_deref_mut() {
                trace.interval_rates[sweep].push(rate);
            }
            let i = if forward { step } else { samples.len() - step };
            let (fast, slow) = if forward { (i, i - 1) } else { (i - 1, i) };
            // the speeds this step reads, as the earlier profile's step read
            // them: the swept speed before it and the speed it bounds
            if let Some(Resumed { pass, geometry }) = resumed {
                let (before, input, made) = if forward {
                    (&pass.interval_forward, &pass.equal, &pass.interval_forward)
                } else {
                    (
                        &pass.interval_backward,
                        &pass.interval_forward,
                        &pass.interval_backward,
                    )
                };
                if i < geometry
                    && same_bits(speeds[slow], before[slow])
                    && same_bits(speeds[fast], input[fast])
                {
                    speeds[fast] = made[fast];
                    // the earlier sweep's step over the same interval: the
                    // backward sweep counts its steps from its own last
                    // sample, which a grid of another length puts elsewhere
                    let earlier_step = if forward {
                        step
                    } else {
                        pass.interval_backward.len() - i
                    };
                    if let Some(&after) = pass.interval_rates[sweep].get(earlier_step) {
                        rate = after;
                    }
                    continue;
                }
            }
            if speeds[fast] <= speeds[slow] {
                continue;
            }
            let shape = geometry(i);
            let demand = demand_of(shape);
            if demand(speeds[i - 1], speeds[i], 1.0 + 1e-9) <= 1.0 + 1e-9 {
                continue;
            }
            let key = BoundKey(
                [
                    shape.0,
                    shape.1,
                    shape.2,
                    inverse_longitudinal_squared,
                    inverse_lateral_squared,
                    constraints.max_steer_rate_radps,
                    speeds[slow],
                    speeds[fast],
                    if forward { 1.0 } else { 0.0 },
                ]
                .map(f64::to_bits),
            );
            if let Some(bound) = kept.as_ref().and_then(|kept| kept.get(&key)) {
                speeds[fast] = bound;
                continue;
            }
            let held = speeds[slow];
            let at = |speed: f64, cutoff: f64| {
                if forward {
                    demand(held, speed, cutoff)
                } else {
                    demand(speed, held, cutoff)
                }
            };
            let mut lo = held;
            let mut hi = speeds[fast];
            // the speeds below which the demand certifiably stays within 1
            // and above which it certifiably exceeds it; the bisection
            // evaluates the demand only between them ([`DemandBracket`])
            let bracket = (!steers)
                .then(|| {
                    DemandBracket::new(
                        shape,
                        held,
                        hi,
                        forward,
                        (inverse_longitudinal_squared, inverse_lateral_squared),
                        // the last bound of this sweep's speed-squared rate
                        // over its interval, from which the next starts
                        (held * held + 2.0 * shape.0 * rate).sqrt(),
                        |speed| at(speed, f64::INFINITY),
                    )
                })
                .flatten();
            if let Some(bracket) = bracket {
                rate = (bracket.crossing * bracket.crossing - held * held) / (2.0 * shape.0);
            }
            // Demand is monotone above the feasible equal-speed bracket.
            // A feasible upper probe certifies eight consecutive lower
            // bisection choices, using the same rounded midpoint sequence.
            let probed = |lo: f64| {
                let mut probe = lo;
                for _ in 0..8 {
                    probe = (probe + hi) * 0.5;
                }
                let feasible = !bracket.is_some_and(|bracket| probe >= bracket.above)
                    && at(probe, 1.0) <= 1.0 - 1e-12;
                if feasible {
                    (probe, 8)
                } else {
                    (lo, 0)
                }
            };
            lo = match bracket {
                // each choice outside the bracket a comparison
                // ([`outside_walk`]) up to the first midpoint inside it,
                // from which the bisection continues with the demand
                // deciding each midpoint inside. Where none of the first
                // eight midpoints falls inside the bracket, those choices
                // are the probe's: all lower up to a probe at or below the
                // bracket, and a probe at or above it is infeasible, so the
                // bisection runs from the start without the probe.
                Some(bracket) => {
                    let (below, above) = (bracket.below.to_bits(), bracket.above.to_bits());
                    match outside_walk(lo.to_bits(), hi.to_bits(), below, above) {
                        Ok(low) => f64::from_bits(low),
                        Err((entered, mut low, mut high)) if entered >= 8 => {
                            for _ in entered..24 {
                                let mid = midpoint_bits(low, high);
                                let lower = if (mid > below) & (mid < above) {
                                    at(f64::from_bits(mid), 1.0) <= 1.0
                                } else {
                                    mid <= below
                                };
                                low = if lower { mid } else { low };
                                high = if lower { high } else { mid };
                            }
                            f64::from_bits(low)
                        }
                        Err(_) => {
                            let (lo, completed) = probed(lo);
                            let (mut low, mut high) = (lo.to_bits(), hi.to_bits());
                            for _ in completed..24 {
                                let mid = midpoint_bits(low, high);
                                let lower = if (mid > below) & (mid < above) {
                                    at(f64::from_bits(mid), 1.0) <= 1.0
                                } else {
                                    mid <= below
                                };
                                low = if lower { mid } else { low };
                                high = if lower { high } else { mid };
                            }
                            f64::from_bits(low)
                        }
                    }
                }
                None => {
                    let (mut lo, completed) = probed(lo);
                    for _ in completed..24 {
                        let mid = (lo + hi) * 0.5;
                        if at(mid, 1.0) <= 1.0 {
                            lo = mid;
                        } else {
                            hi = mid;
                        }
                    }
                    lo
                }
            };
            speeds[fast] = lo;
            if let Some(kept) = kept.as_mut() {
                kept.put(key, lo);
            }
        }
        if let Some(trace) = trace.as_deref_mut() {
            trace.interval_rates[sweep].push(rate);
            let speeds_after = if forward {
                &mut trace.interval_forward
            } else {
                &mut trace.interval_backward
            };
            speeds_after.clear();
            speeds_after.extend_from_slice(speeds);
        }
    }
}

/// the bits of `(a + b) * 0.5` for non-negative finite `a <= b` given as
/// bits, which order as the values do. Two normal values of one binade sum,
/// each a significand `m` times the binade's unit, to `ma + mb` units; their
/// sum is that rounded to the next binade's unit, half to even, and halving
/// it is exact, so the midpoint's bits are the bits' sum halved with that
/// rounding: an odd sum's half rounds up when it is odd. Any other pair
/// takes the floating-point sum.
#[inline(always)]
fn midpoint_bits(a: u64, b: u64) -> u64 {
    if (a ^ b) >> 52 == 0 && a >> 52 != 0 {
        let sum = a + b;
        let half = sum >> 1;
        half + (sum & half & 1)
    } else {
        ((f64::from_bits(a) + f64::from_bits(b)) * 0.5).to_bits()
    }
}

/// The choices of a bisection from `low` to `high` (bits of non-negative
/// finite speeds, `low <= high`) taking every midpoint at or below `below`
/// and none above it: after 24 of them, the bits it ends on, or at the
/// first midpoint strictly between `below` and `above`, where the choice is
/// the demand's, the step and the ends before it. Until a midpoint falls
/// there, the bracketed bisection makes the same choices.
///
/// Each choice is a mask on the comparison, which keeps the steps one
/// dependent chain of integer operations: as a branch, a choice is a coin
/// flip the predictor misses about half the time. A midpoint inside the
/// bracket is rare, so its test is a branch. Two ends of one binade with a
/// nonzero exponent bound every later midpoint to that binade, so the
/// binade test of [`midpoint_bits`] is made once.
#[inline(always)]
fn outside_walk(
    mut low: u64,
    mut high: u64,
    below: u64,
    above: u64,
) -> Result<u64, (usize, u64, u64)> {
    let one_binade = (low ^ high) >> 52 == 0 && low >> 52 != 0;
    // `below < mid < above` as one unsigned comparison, so the rare branch
    // on it is not split into one on `mid <= below`
    let (start, width) = (
        below.wrapping_add(1),
        above.wrapping_sub(below).wrapping_sub(1),
    );
    for step in 0..24 {
        let mid = if one_binade {
            let sum = low + high;
            let half = sum >> 1;
            half + (sum & half & 1)
        } else {
            midpoint_bits(low, high)
        };
        if mid.wrapping_sub(start) < width {
            return Err((step, low, high));
        }
        let lower = u64::from(mid <= below).wrapping_neg();
        low = (mid & lower) | (low & !lower);
        high = (high & lower) | (mid & !lower);
    }
    Ok(low)
}

#[cfg(test)]
thread_local! {
    /// how many bisections this thread has run over a [`DemandBracket`]
    static BRACKETS: std::cell::Cell<usize> = const { std::cell::Cell::new(0) };
}

/// a certified bracket on the speed at which one sample interval's
/// acceleration demand ([`interval_acceleration_demand_until`]) reaches 1,
/// one end's speed held: every speed of the bisection's range at or below
/// `below` is feasible and every one at or above `above` is not, as the
/// demand evaluates in floating point.
///
/// With the turn-rate limit off and the interval longer than 1e-12 m, the
/// demand in real arithmetic does not decrease as the free end's speed `x`
/// rises above the held one `s`. Each of its terms is a quadratic in `x`
/// times `((s + x) / 2d)^2`. The tangential-plus-normal term at the free
/// end, `A (x - s cos)^2 + B (s sin)^2`, grows for `x >= s`. The term at the
/// held end, `A (x cos - s)^2 + B (x sin)^2`, exceeds the first by
/// `(B - A) sin^2 (x^2 - s^2)`, so it dominates exactly when `B > A`, where
/// its own derivative `2 (1 - cos) (B (1 + cos) - A cos)` at `x = s` is
/// positive; the lateral term `B ((x cos - s)^2 + (x sin)^2)` grows for
/// `x >= s cos`, and meets the held-end term where its gate `x cos < s`
/// closes. The backward sweep is the same with the ends swapped. Every
/// term is evaluated with an error under `64 eps (A + B) top^2 it^2` (`eps`
/// the unit roundoff, `it` the inverse interval time at `top`), so a demand
/// evaluated within `margin`, four times that, of 1 at `below` and `above`
/// fixes the comparison at every speed past them.
#[derive(Clone, Copy)]
struct DemandBracket {
    below: f64,
    above: f64,
    /// the speed Newton's method settled on between them
    crossing: f64,
}

impl DemandBracket {
    /// the bracket for an interval of `shape` (length, cosine and sine of
    /// its turn) with the speed `held` at its slow end and at most `top` at
    /// its fast end, the second end when `forward`, under the inverse
    /// squared limits `(longitudinal, lateral)`; `exact` evaluates the
    /// demand as the bisection does. Newton's method on the demand starts
    /// from `guess`. `None` when it does not settle a bracket inside the
    /// range, which leaves every speed to the evaluation.
    #[allow(clippy::too_many_arguments)]
    fn new(
        (distance, cosine, sine): (f64, f64, f64),
        held: f64,
        top: f64,
        forward: bool,
        (longitudinal, lateral): (f64, f64),
        guess: f64,
        exact: impl Fn(f64) -> f64,
    ) -> Option<Self> {
        if !(distance > 1e-12 && held >= 0.0 && top > held && top.is_finite()) {
            return None;
        }
        // the model Newton's method steps on evaluates the demand as the
        // bisection does but for its rounding, with the interval's inverse
        // length taken once: only the certified bracket's ends, evaluated
        // exactly, decide anything
        let half_inverse = 0.5 / distance;
        let model = |speed: f64| {
            let (first, second, rates) = if forward {
                (held, speed, (0.0, 1.0))
            } else {
                (speed, held, (1.0, 0.0))
            };
            demand_and_slope(
                (half_inverse, cosine, sine),
                (first, second),
                rates,
                (longitudinal, lateral),
            )
        };
        // the evaluation's error bound and the bracket's half-width it calls
        // for at a slope
        let it = (held + top) / (2.0 * distance);
        let margin = 128.0 * f64::EPSILON * ((longitudinal + lateral) * top * top * it * it + 1.0);
        let half_at = |speed: f64, slope: f64| 2.0 * margin / slope + 8.0 * f64::EPSILON * speed;
        // Newton's method, kept inside the range the demand crosses 1 in.
        // Below the crossing the convex demand's first step lands above it,
        // and from there each step stays above it. It stops once a step is
        // well inside the bracket it is building: `|value - 1| / slope`
        // within a quarter of `half_at`, compared without dividing.
        let (mut low, mut high) = (held, top);
        let mut speed = if guess > held && guess < top {
            guess
        } else {
            top
        };
        // the slope at `speed` once a step settles there
        let mut settled = None;
        for _ in 0..24 {
            let (value, slope) = model(speed);
            if slope > 0.0
                && (value - 1.0).abs() <= 0.25 * (2.0 * margin + 8.0 * f64::EPSILON * speed * slope)
            {
                settled = Some(slope);
                break;
            }
            let step = (value - 1.0) / slope;
            if value > 1.0 {
                high = speed;
            } else {
                low = speed;
            }
            let newton = speed - step;
            speed = if newton > low && newton < high {
                newton
            } else {
                0.5 * (low + high)
            };
        }
        let slope = settled.unwrap_or_else(|| model(speed).1);
        if !(slope > 0.0 && slope.is_finite()) {
            return None;
        }
        let half = half_at(speed, slope);
        let (below, above) = (speed - half, speed + half);
        let certified = below > held
            && above < top
            && exact(below) <= 1.0 - margin
            && exact(above) >= 1.0 + margin;
        #[cfg(test)]
        if certified {
            BRACKETS.with(|n| n.set(n.get() + 1));
        }
        certified.then_some(DemandBracket {
            below,
            above,
            crossing: speed,
        })
    }
}

/// [`interval_acceleration_demand_until`] without its cutoff, and its
/// derivative as the end speeds move at `(first_rate, second_rate)`, for an
/// interval of `half_inverse` (the inverse of twice its length)
fn demand_and_slope(
    (half_inverse, cosine, sine): (f64, f64, f64),
    (first, second): (f64, f64),
    (first_rate, second_rate): (f64, f64),
    (longitudinal, lateral): (f64, f64),
) -> (f64, f64) {
    let sum = first + second;
    if sum <= 1e-12 {
        return (0.0, 0.0);
    }
    let inverse_time = sum * half_inverse;
    let inverse_time_rate = (first_rate + second_rate) * half_inverse;
    let term = |(tangent, tangent_rate): (f64, f64),
                (normal, normal_rate): (f64, f64),
                (along, across): (f64, f64)| {
        let weight = tangent * tangent * along + normal * normal * across;
        let weight_rate = 2.0 * (tangent * tangent_rate * along + normal * normal_rate * across);
        (
            weight * inverse_time * inverse_time,
            weight_rate * inverse_time * inverse_time
                + 2.0 * weight * inverse_time * inverse_time_rate,
        )
    };
    let first_tangent = (second * cosine - first, second_rate * cosine - first_rate);
    let second_tangent = (second - first * cosine, second_rate - first_rate * cosine);
    let mut worst = (0.0, 0.0);
    let mut take = |candidate: (f64, f64)| {
        if candidate.0 > worst.0 {
            worst = candidate;
        }
    };
    if first > 1e-12 {
        take(term(
            first_tangent,
            (second * sine, second_rate * sine),
            (longitudinal, lateral),
        ));
    }
    if second > 1e-12 {
        take(term(
            second_tangent,
            (first * sine, first_rate * sine),
            (longitudinal, lateral),
        ));
    }
    if lateral > longitudinal
        && first_tangent.0 < 0.0
        && second_tangent.0 > 0.0
        && sine.abs() > 1e-12
    {
        take(term(
            first_tangent,
            (second * sine, second_rate * sine),
            (lateral, lateral),
        ));
    }
    worst
}

fn interval_turn_rate(distance: f64, cosine: f64, sine: f64, first: f64, second: f64) -> f64 {
    if first <= 0.0 || second <= 0.0 {
        return 0.0;
    }
    if distance <= 0.0 {
        return if cosine >= 1.0 - 1e-12 {
            0.0
        } else {
            f64::INFINITY
        };
    }
    let sine = sine.abs();
    if sine == 0.0 {
        // Collinear reversals pass through rest without changing the wheel axis.
        return 0.0;
    }
    let inverse_time = (first + second) / (2.0 * distance);
    // For linear velocity interpolation, |omega| = |v x a| / |v|^2.
    // The numerator is constant; the minimum speed occurs at an endpoint
    // or at the perpendicular projection of zero onto the velocity interval.
    if second * cosine >= first {
        second / first * sine * inverse_time
    } else if first * cosine >= second {
        first / second * sine * inverse_time
    } else {
        let difference_squared = (second * cosine - first).powi(2) + (second * sine).powi(2);
        difference_squared / (first * second * sine) * inverse_time
    }
}

/// Peak friction-ellipse demand while a velocity interpolates over one step.
pub(crate) fn velocity_step_demand(
    from: Vector2d,
    to: Vector2d,
    elapsed_s: f64,
    longitudinal: f64,
    lateral: f64,
) -> f64 {
    if ![from.dx_m, from.dy_m, to.dx_m, to.dy_m, elapsed_s]
        .iter()
        .all(|v| v.is_finite())
    {
        return f64::INFINITY;
    }
    if !(elapsed_s > 0.0 && longitudinal > 0.0 && lateral > 0.0) {
        return if from == to { 0.0 } else { f64::INFINITY };
    }
    let a = from.magnitude();
    let b = to.magnitude();
    let (cosine, sine) = if a > 1e-12 && b > 1e-12 {
        (
            (from.dx_m * to.dx_m + from.dy_m * to.dy_m) / (a * b),
            (from.dx_m * to.dy_m - from.dy_m * to.dx_m) / (a * b),
        )
    } else {
        (1.0, 0.0)
    };
    interval_acceleration_demand_until(
        0.5 * (a + b) * elapsed_s,
        cosine.clamp(-1.0, 1.0),
        sine,
        a,
        b,
        1.0 / longitudinal.powi(2),
        1.0 / lateral.powi(2),
        f64::INFINITY,
    )
}

#[allow(clippy::too_many_arguments)]
fn interval_acceleration_demand_until(
    distance: f64,
    cosine: f64,
    sine: f64,
    first_speed: f64,
    second_speed: f64,
    inverse_longitudinal_squared: f64,
    inverse_lateral_squared: f64,
    cutoff: f64,
) -> f64 {
    let sum = first_speed + second_speed;
    if sum <= 1e-12 {
        return 0.0;
    }
    if distance <= 1e-12 {
        return if (first_speed - second_speed).abs() <= 1e-9 && cosine >= 1.0 - 1e-12 {
            0.0
        } else {
            f64::INFINITY
        };
    }
    let inverse_time = sum / (2.0 * distance);
    let at = |tangent: f64, normal: f64| {
        (tangent * tangent * inverse_longitudinal_squared
            + normal * normal * inverse_lateral_squared)
            * inverse_time
            * inverse_time
    };
    let first_tangent = second_speed * cosine - first_speed;
    let second_tangent = second_speed - first_speed * cosine;
    let mut worst = 0.0_f64;
    if first_speed > 1e-12 {
        worst = at(first_tangent, second_speed * sine);
        // A failed endpoint already rejects this bisection candidate.
        if worst > cutoff {
            return worst;
        }
    }
    if second_speed > 1e-12 {
        worst = worst.max(at(second_tangent, first_speed * sine));
        if worst > cutoff {
            return worst;
        }
    }
    if inverse_lateral_squared > inverse_longitudinal_squared
        && first_tangent < 0.0
        && second_tangent > 0.0
        && sine.abs() > 1e-12
    {
        let normal = second_speed * sine;
        worst = worst.max(
            (first_tangent * first_tangent + normal * normal)
                * inverse_lateral_squared
                * inverse_time
                * inverse_time,
        );
    }
    worst
}

/// Curvature evaluated analytically: for a cubic
/// Hermite r(u), κ = |x'y'' − y'x''| / (x'² + y'²)^(3/2). Exact and
/// independent of the parameterization.
#[cfg(test)]
fn curvature_from_derivatives(t: Vector2d, a: Vector2d) -> f64 {
    let speed2 = t.dx_m * t.dx_m + t.dy_m * t.dy_m;
    // degenerate (near-zero tangent, e.g. duplicated control points): the
    // direction is undefined, so report straight.
    if speed2 < 1e-12 {
        return 0.0;
    }
    let cross = t.dx_m * a.dy_m - t.dy_m * a.dx_m;
    (cross / (speed2 * speed2.sqrt())).abs()
}

/// Tangential (along-path) acceleration still available after the lateral
/// (centripetal) demand at this speed/curvature spends part of the friction
/// budget. Treats the grip limit as an ellipse with semi-axes
/// `max_accel` (longitudinal) and `max_centripetal` (lateral):
/// `(a_long/max_accel)² + (a_lat/max_centripetal)² ≤ 1`, so
/// `a_long = max_accel · √(1 − (a_lat/max_centripetal)²)`. Enforcing the two
/// limits independently lets a sample at the centripetal cap while also
/// accelerating demand more total grip than exists. `v` is the speed used to
/// estimate the lateral accel `a_lat = v²·|κ|`.
fn longitudinal_accel_budget(max_accel: f64, max_centripetal: f64, v: f64, curvature: f64) -> f64 {
    if max_centripetal <= 1e-9 {
        return max_accel;
    }
    let a_lat = v * v * curvature.abs();
    let ratio = (a_lat / max_centripetal).min(1.0);
    max_accel * (1.0 - ratio * ratio).max(0.0).sqrt()
}

/// the curvature at or under which [`longitudinal_accel_budget`] gives the
/// whole longitudinal limit at every speed a profile of `ceiling` under
/// `constraints` reaches, so the profile takes the limit without waiting on
/// the speed before it; none when an input is not finite or the lateral
/// limit leaves the budget its early answer. Every speed of the profile is a
/// ceiling, the start or end speed, or a square root no greater than the
/// ceiling it is held to, so none passes the largest of their magnitudes,
/// `v`, and at curvature `k` the lateral share of the friction ellipse is at
/// most `v^2 k / a_c`. Held under 2^-28 with a part in 10^6 to spare for the
/// rounding of its products and quotient, the share's square is under
/// 2^-56, `1 - share^2` rounds to exactly 1, and the budget is the limit
/// times 1: the bits it would give.
fn budget_free_curvature(constraints: TrajectoryConstraints, ceiling: &[f64]) -> f64 {
    let lateral = constraints.max_centripetal_mps2;
    if !(constraints.max_acceleration_mps2.is_finite() && lateral.is_finite() && lateral > 1e-9) {
        return f64::NEG_INFINITY;
    }
    let ends = [constraints.start_velocity_mps, constraints.end_velocity_mps];
    let mut fastest = 0.0f64;
    for &speed in ceiling.iter().chain(&ends) {
        if !speed.is_finite() {
            return f64::NEG_INFINITY;
        }
        fastest = fastest.max(speed.abs());
    }
    if fastest < 1e-6 {
        return 0.0;
    }
    let share = 3.725_290_298_461_914e-9 * (1.0 - 1e-6);
    share * lateral / (fastest * fastest)
}

/// The curvature of a sampled path at `b`: the turn between the chords
/// `a -> b` and `b -> c` over their mean length. Zero where a chord has no
/// length.
fn turn_curvature(a: Point2d, b: Point2d, c: Point2d) -> f64 {
    let (ux, uy) = (b.x_m - a.x_m, b.y_m - a.y_m);
    let (vx, vy) = (c.x_m - b.x_m, c.y_m - b.y_m);
    let (first, second) = (ux.hypot_p(uy), vx.hypot_p(vy));
    if first < 1e-9 || second < 1e-9 {
        return 0.0;
    }
    let turn = (ux * vy - uy * vx).atan2_p(ux * vx + uy * vy).abs();
    2.0 * turn / (first + second)
}

/// curvature-based velocity cap: v_max = sqrt(a_centripetal / κ).
/// for near-straight sections (κ -> 0) the expression blows up, so the cap is
/// infinity and the config's max_velocity governs instead.
fn curvature_limited_velocity(curvature: f64, max_centripetal: f64) -> f64 {
    if curvature < 1e-6 {
        f64::INFINITY
    } else {
        (max_centripetal / curvature).sqrt()
    }
}

fn compute_acceleration_at(samples: &[TrajectorySample], i: usize) -> Vector2d {
    if samples.len() < 2 {
        return Vector2d::new(0.0, 0.0);
    }
    if i == 0 {
        let dt = samples[1].time_s - samples[0].time_s;
        if dt < 1e-9 {
            return Vector2d::new(0.0, 0.0);
        }
        return Vector2d::new(
            (samples[1].velocity.dx_m - samples[0].velocity.dx_m) / dt,
            (samples[1].velocity.dy_m - samples[0].velocity.dy_m) / dt,
        );
    }
    if i == samples.len() - 1 {
        let dt = samples[i].time_s - samples[i - 1].time_s;
        if dt < 1e-9 {
            return Vector2d::new(0.0, 0.0);
        }
        return Vector2d::new(
            (samples[i].velocity.dx_m - samples[i - 1].velocity.dx_m) / dt,
            (samples[i].velocity.dy_m - samples[i - 1].velocity.dy_m) / dt,
        );
    }
    let dt = samples[i + 1].time_s - samples[i - 1].time_s;
    if dt < 1e-9 {
        return Vector2d::new(0.0, 0.0);
    }
    Vector2d::new(
        (samples[i + 1].velocity.dx_m - samples[i - 1].velocity.dx_m) / dt,
        (samples[i + 1].velocity.dy_m - samples[i - 1].velocity.dy_m) / dt,
    )
}

pub(crate) fn to_state(s: &TrajectorySample) -> TrajectoryState {
    TrajectoryState {
        position: s.position,
        velocity: s.velocity,
        acceleration: s.acceleration,
        arc_length_m: s.arc_length_m,
        // Stored headings are the authored angles; interpolation between
        // samples wraps, so a sample returned whole reports the same range.
        target_heading_rad: wrap_pi(s.target_heading_rad),
    }
}

fn lerp_point(a: Point2d, b: Point2d, alpha: f64) -> Point2d {
    Point2d::new(
        a.x_m + alpha * (b.x_m - a.x_m),
        a.y_m + alpha * (b.y_m - a.y_m),
    )
}

fn lerp_vector(a: Vector2d, b: Vector2d, alpha: f64) -> Vector2d {
    Vector2d::new(
        a.dx_m + alpha * (b.dx_m - a.dx_m),
        a.dy_m + alpha * (b.dy_m - a.dy_m),
    )
}

// Tests

/// A holonomic leg that faces its travel and names rotation targets: it
/// faces its travel until the first target and keeps its targets from there
/// on.
#[cfg(test)]
mod travel_targets {
    use super::*;
    use crate::rotation::RotationKeyframe;
    use std::f64::consts::{FRAC_PI_2, PI};

    const RATE_RAD_S: f64 = 6.0;
    const ACCELERATION_RAD_S2: f64 = 20.0;

    fn constraints() -> TrajectoryConstraints {
        TrajectoryConstraints {
            max_velocity_mps: 2.0,
            max_acceleration_mps2: 2.0,
            max_centripetal_mps2: 4.0,
            start_velocity_mps: 0.0,
            end_velocity_mps: 0.0,
            max_steer_rate_radps: 0.0,
            mecanum: None,
            drive: None,
        }
    }

    fn key(at_fraction: f64, angle_rad: f64) -> RotationKeyframe {
        RotationKeyframe {
            at_fraction,
            angle_rad,
            max_turn_rate_rad_s: None,
            max_turn_acceleration_rad_s2: None,
        }
    }

    /// A leg facing its travel from `start_heading_rad` under both angular
    /// limits, with `targets`.
    fn bounded(start_heading_rad: f64, targets: &[(f64, f64)]) -> HeadingSpec {
        let mut heading = HeadingSpec::face_travel(start_heading_rad)
            .with_max_angular_velocity(RATE_RAD_S)
            .with_max_angular_acceleration(ACCELERATION_RAD_S2);
        heading.keyframes = targets.iter().map(|&(at, angle)| key(at, angle)).collect();
        heading
    }

    fn straight() -> Spline {
        Spline::fit_catmull_rom(&[Point2d::new(0.0, 0.0), Point2d::new(8.0, 0.0)]).unwrap()
    }

    /// A bend from +X travel to +Y travel.
    fn bend() -> Spline {
        Spline::fit_catmull_rom(&[
            Point2d::new(0.0, 0.0),
            Point2d::new(4.0, 0.0),
            Point2d::new(6.0, 2.0),
            Point2d::new(6.0, 6.0),
        ])
        .unwrap()
    }

    fn heading_at(trajectory: &Trajectory, fraction: f64) -> f64 {
        trajectory
            .sample(trajectory.time_at_distance_fraction(fraction))
            .target_heading_rad
    }

    fn travel_at(trajectory: &Trajectory, fraction: f64) -> f64 {
        let velocity = trajectory
            .sample(trajectory.time_at_distance_fraction(fraction))
            .velocity;
        velocity.dy_m.atan2(velocity.dx_m)
    }

    fn off(a: f64, b: f64) -> f64 {
        wrap_pi(a - b).abs()
    }

    #[test]
    fn the_leg_faces_its_travel_before_the_target_and_holds_the_target_after() {
        let trajectory = Trajectory::build(&bend(), constraints(), 50, &bounded(0.0, &[(0.6, PI)]));
        assert!(trajectory.has_bounded_heading());
        assert!(trajectory.duration_s() > 0.0);
        for fraction in [0.1, 0.2, 0.3, 0.4] {
            let lead = off(
                heading_at(&trajectory, fraction),
                travel_at(&trajectory, fraction),
            );
            assert!(
                lead <= FACE_TRAVEL_LEAD_RAD + 0.02,
                "{lead} rad off its travel at {fraction}"
            );
        }
        let at_target = off(heading_at(&trajectory, 0.6), PI);
        assert!(
            at_target <= FACE_TRAVEL_LEAD_RAD,
            "{at_target} rad off the target as it is due"
        );
        for fraction in [0.7, 0.8, 0.9, 1.0] {
            let held = off(heading_at(&trajectory, fraction), PI);
            assert!(held <= 1e-6, "{held} rad off the target at {fraction}");
            let travel = off(
                heading_at(&trajectory, fraction),
                travel_at(&trajectory, fraction),
            );
            assert!(
                fraction == 1.0 || travel > 1.0,
                "the leg faces its travel again at {fraction}"
            );
        }
    }

    #[test]
    fn a_target_at_the_start_sets_the_heading_as_on_a_leg_that_does_not_face_its_travel() {
        let facing = bounded(0.0, &[(0.0, FRAC_PI_2), (1.0, PI)]);
        let mut keyed = facing.clone();
        keyed.face_travel = false;
        let facing = Trajectory::build(&bend(), constraints(), 50, &facing);
        let keyed = Trajectory::build(&bend(), constraints(), 50, &keyed);
        assert_eq!(facing.samples.len(), keyed.samples.len());
        for (a, b) in facing.samples.iter().zip(&keyed.samples) {
            assert_eq!(a.time_s.to_bits(), b.time_s.to_bits());
            assert_eq!(
                a.target_heading_rad.to_bits(),
                b.target_heading_rad.to_bits()
            );
        }
        assert!(off(heading_at(&facing, 1.0), PI) <= 1e-6);
    }

    #[test]
    fn a_target_at_the_end_is_faced_as_the_leg_arrives() {
        let trajectory = Trajectory::build(
            &straight(),
            constraints(),
            50,
            &bounded(0.0, &[(1.0, FRAC_PI_2)]),
        );
        for fraction in [0.1, 0.3, 0.5, 0.7] {
            let lead = off(heading_at(&trajectory, fraction), 0.0);
            assert!(lead <= 1e-6, "{lead} rad off its travel at {fraction}");
        }
        let end = off(heading_at(&trajectory, 1.0), FRAC_PI_2);
        assert!(end <= 1e-6, "{end} rad off the target at the end");
        assert!(
            trajectory.samples.last().unwrap().velocity.magnitude() <= 1e-9,
            "the leg ends at rest"
        );
    }

    #[test]
    fn two_targets_are_each_faced_by_their_fraction() {
        let trajectory = Trajectory::build(
            &straight(),
            constraints(),
            50,
            &bounded(0.0, &[(0.3, FRAC_PI_2), (0.7, PI)]),
        );
        let before = off(heading_at(&trajectory, 0.1), 0.0);
        assert!(
            before <= 1e-6,
            "{before} rad off its travel before the first target"
        );
        let first = off(heading_at(&trajectory, 0.3), FRAC_PI_2);
        assert!(
            first <= FACE_TRAVEL_LEAD_RAD,
            "{first} rad off the first target as it is due"
        );
        let between = heading_at(&trajectory, 0.5);
        assert!(
            between > FRAC_PI_2 - FACE_TRAVEL_LEAD_RAD && between < PI,
            "{between} rad between the targets"
        );
        let second = off(heading_at(&trajectory, 0.7), PI);
        assert!(
            second <= FACE_TRAVEL_LEAD_RAD,
            "{second} rad off the second target as it is due"
        );
        for fraction in [0.85, 1.0] {
            let held = off(heading_at(&trajectory, fraction), PI);
            assert!(held <= 1e-6, "{held} rad off the last target at {fraction}");
        }
    }

    #[test]
    fn the_turn_onto_a_target_keeps_the_angular_limits() {
        for spline in [straight(), bend()] {
            let trajectory =
                Trajectory::build(&spline, constraints(), 50, &bounded(0.0, &[(0.5, -2.5)]));
            let end = trajectory.duration_s();
            let steps = 2000;
            let dt = end / steps as f64;
            let mut last_rate = 0.0;
            for step in 1..=steps {
                let (a, b) = (
                    trajectory.heading_at(dt * (step - 1) as f64),
                    trajectory.heading_at(dt * step as f64),
                );
                let rate = wrap_pi(b - a) / dt;
                assert!(
                    rate.abs() <= RATE_RAD_S * 1.01,
                    "{rate} rad/s at step {step}"
                );
                let change = (rate - last_rate).abs() / dt;
                assert!(
                    change <= ACCELERATION_RAD_S2 * 1.05 + 1e-6,
                    "{change} rad/s^2 at step {step}"
                );
                last_rate = rate;
            }
        }
    }

    #[test]
    fn without_an_acceleration_limit_the_target_is_reached_as_it_is_due() {
        let mut heading = HeadingSpec::face_travel(0.0).with_max_angular_velocity(RATE_RAD_S);
        heading.keyframes = vec![key(0.5, FRAC_PI_2)];
        let trajectory = Trajectory::build(&straight(), constraints(), 50, &heading);
        assert!(!trajectory.has_bounded_heading());
        for fraction in [0.1, 0.3] {
            assert!(off(heading_at(&trajectory, fraction), 0.0) <= 1e-9);
        }
        let due = trajectory.time_at_distance_fraction(0.5);
        let step = trajectory
            .samples
            .windows(2)
            .map(|pair| pair[1].time_s - pair[0].time_s)
            .fold(0.0, f64::max);
        let at_target = off(trajectory.sample(due + step).target_heading_rad, FRAC_PI_2);
        assert!(
            at_target <= 1e-6,
            "{at_target} rad off the target one sample after it is due"
        );
        for fraction in [0.7, 1.0] {
            assert!(off(heading_at(&trajectory, fraction), FRAC_PI_2) <= 1e-9);
        }
        for pair in trajectory.samples.windows(2) {
            let dt = pair[1].time_s - pair[0].time_s;
            let turned = off(pair[1].target_heading_rad, pair[0].target_heading_rad);
            assert!(turned <= RATE_RAD_S * dt + 1e-9, "{turned} rad in {dt} s");
        }
    }

    #[test]
    fn a_leg_with_no_target_faces_its_travel_to_its_end() {
        let trajectory = Trajectory::build(&bend(), constraints(), 50, &bounded(0.0, &[]));
        for fraction in [0.2, 0.5, 0.8] {
            let lead = off(
                heading_at(&trajectory, fraction),
                travel_at(&trajectory, fraction),
            );
            assert!(
                lead <= FACE_TRAVEL_LEAD_RAD + 0.02,
                "{lead} rad off its travel at {fraction}"
            );
        }
    }

    /// The spline grid indices nearest `from` and `to` of the path's distance.
    fn window(trajectory: &Trajectory, from: f64, to: f64) -> (usize, usize) {
        let length = trajectory.arc_length_m();
        let grid: Vec<f64> = (0..)
            .map_while(|index| {
                trajectory
                    .spline_sample_index(index)
                    .and_then(|index| trajectory.samples.get(index))
            })
            .map(|sample| sample.arc_length_m)
            .collect();
        let nearest = |fraction: f64| {
            (0..grid.len())
                .min_by(|&a, &b| {
                    (grid[a] - fraction * length)
                        .abs()
                        .total_cmp(&(grid[b] - fraction * length).abs())
                })
                .unwrap()
        };
        (nearest(from), nearest(to))
    }

    /// `heading`'s leg along [`straight`] with one crossing window over
    /// `from..to` of its distance that holds `required`, and the window's first
    /// and last samples.
    fn crossed(
        heading: &HeadingSpec,
        from: f64,
        to: f64,
        required: Option<f64>,
    ) -> (Trajectory, usize, usize) {
        let mut trajectory = Trajectory::build(&straight(), constraints(), 50, heading);
        let (entry, exit) = window(&trajectory, from, to);
        trajectory
            .apply_crossing_headings(&[(entry, exit, required)], heading)
            .expect("the crossing's heading fits the leg");
        let entry = trajectory.spline_sample_index(entry).unwrap();
        let exit = trajectory.spline_sample_index(exit).unwrap();
        (trajectory, entry, exit)
    }

    #[test]
    fn a_crossing_before_the_target_holds_its_heading_and_the_leg_still_ends_on_the_target() {
        let heading = bounded(0.0, &[(0.8, FRAC_PI_2)]);
        for required in [Some(0.5), None] {
            let (trajectory, entry, exit) = crossed(&heading, 0.25, 0.4, required);
            // a crossing that names no heading holds the one the leg enters it
            // with, which here is its travel
            let held = required.unwrap_or(0.0);
            for sample in &trajectory.samples[entry..=exit] {
                let from_held = off(sample.target_heading_rad, held);
                assert!(
                    from_held <= 1e-6,
                    "{from_held} rad off the crossing's heading"
                );
            }
            if required.is_none() {
                let before = off(heading_at(&trajectory, 0.1), 0.0);
                assert!(
                    before <= 1e-6,
                    "{before} rad off its travel before the crossing"
                );
            }
            let end = off(heading_at(&trajectory, 1.0), FRAC_PI_2);
            assert!(end <= 1e-6, "{end} rad off the target at the end");
        }
    }

    /// A leg moving at 1 m/s through both ends with no angular limit, a
    /// crossing over 0.2 to 0.4 of it that holds 1 rad and a target at 0.8:
    /// the heading is back on the target as the target is due, as on a leg
    /// that does not face its travel.
    #[test]
    fn a_crossing_before_the_target_leaves_the_target_due_at_its_fraction() {
        let moving = TrajectoryConstraints {
            max_velocity_mps: 1.0,
            start_velocity_mps: 1.0,
            end_velocity_mps: 1.0,
            ..constraints()
        };
        let spline =
            Spline::fit_catmull_rom(&[Point2d::new(0.0, 0.0), Point2d::new(10.0, 0.0)]).unwrap();
        let mut heading = HeadingSpec::face_travel(0.0);
        heading.keyframes = vec![key(0.8, FRAC_PI_2)];
        for required in [Some(1.0), None] {
            let mut trajectory = Trajectory::build(&spline, moving, 50, &heading);
            let (entry, exit) = window(&trajectory, 0.2, 0.4);
            trajectory
                .apply_crossing_headings(&[(entry, exit, required)], &heading)
                .expect("the crossing's heading fits the leg");
            let entry = trajectory.spline_sample_index(entry).unwrap();
            let exit = trajectory.spline_sample_index(exit).unwrap();
            let held = required.unwrap_or(0.0);
            for sample in &trajectory.samples[entry..=exit] {
                let from_held = off(sample.target_heading_rad, held);
                assert!(
                    from_held <= 1e-6,
                    "{from_held} rad off the crossing's heading"
                );
            }
            for fraction in [0.8, 0.9, 1.0] {
                let due = off(heading_at(&trajectory, fraction), FRAC_PI_2);
                assert!(
                    due <= 1e-6,
                    "{required:?}: {due} rad off the target at {fraction}"
                );
            }
        }
    }

    /// A target due before a crossing that names no heading is the heading
    /// the crossing holds.
    #[test]
    fn a_target_before_a_crossing_is_reached_before_its_entry() {
        let spline =
            Spline::fit_catmull_rom(&[Point2d::new(0.0, 0.0), Point2d::new(10.0, 0.0)]).unwrap();
        let mut unlimited = HeadingSpec::face_travel(0.0);
        unlimited.keyframes = vec![key(0.1, 1.2), key(0.9, 2.0)];
        for heading in [unlimited, bounded(0.0, &[(0.1, 1.2), (0.9, 2.0)])] {
            let mut trajectory = Trajectory::build(&spline, constraints(), 50, &heading);
            let (entry, exit) = window(&trajectory, 0.3, 0.5);
            trajectory
                .apply_crossing_headings(&[(entry, exit, None)], &heading)
                .expect("the crossing's heading fits the leg");
            let entry = trajectory.spline_sample_index(entry).unwrap();
            let exit = trajectory.spline_sample_index(exit).unwrap();
            let held = trajectory.samples[entry].target_heading_rad;
            assert!(
                held > 1.2 - 1e-6 && held < 2.0,
                "the crossing holds {held} rad"
            );
            for sample in &trajectory.samples[entry..=exit] {
                let from_held = off(sample.target_heading_rad, held);
                assert!(
                    from_held <= 1e-6,
                    "{from_held} rad off the crossing's heading"
                );
            }
            let due = off(heading_at(&trajectory, 0.9), 2.0);
            assert!(
                due <= FACE_TRAVEL_LEAD_RAD,
                "{due} rad off the second target as it is due"
            );
            let end = off(heading_at(&trajectory, 1.0), 2.0);
            assert!(end <= 1e-6, "{end} rad off the last target at the end");
        }
    }

    /// A leg whose end is its start covers no distance: it turns in place
    /// to its target, under an angular acceleration limit and without one.
    #[test]
    fn a_leg_that_covers_no_distance_turns_in_place_to_its_target() {
        let spline =
            Spline::fit_catmull_rom(&[Point2d::new(2.0, 2.0), Point2d::new(2.0, 2.0)]).unwrap();
        let mut capped = HeadingSpec::face_travel(0.0).with_max_angular_velocity(RATE_RAD_S);
        capped.keyframes = vec![key(1.0, FRAC_PI_2)];
        for heading in [bounded(0.0, &[(1.0, FRAC_PI_2)]), capped] {
            let trajectory = Trajectory::build(&spline, constraints(), 50, &heading);
            assert!(trajectory.arc_length_m() <= 1e-9);
            assert!(
                trajectory.duration_s() >= FRAC_PI_2 / RATE_RAD_S,
                "the turn takes {} s",
                trajectory.duration_s()
            );
            let start = off(trajectory.heading_at(0.0), 0.0);
            assert!(start <= 1e-9, "starts {start} rad off its start heading");
            let end = off(trajectory.heading_at(trajectory.duration_s()), FRAC_PI_2);
            assert!(end <= 1e-6, "ends {end} rad off the target");
        }
    }

    #[test]
    fn a_crossing_after_the_target_holds_its_heading_and_the_leg_returns_to_the_target() {
        let heading = bounded(0.0, &[(0.3, FRAC_PI_2)]);
        for required in [Some(1.0), None] {
            let (trajectory, entry, exit) = crossed(&heading, 0.55, 0.7, required);
            // a crossing that names no heading holds the one the leg enters it
            // with, which here is the target
            let held = required.unwrap_or(FRAC_PI_2);
            for sample in &trajectory.samples[entry..=exit] {
                let from_held = off(sample.target_heading_rad, held);
                assert!(
                    from_held <= 1e-6,
                    "{from_held} rad off the crossing's heading"
                );
            }
            if required.is_none() {
                let before = off(heading_at(&trajectory, 0.1), 0.0);
                assert!(
                    before <= 1e-6,
                    "{before} rad off its travel before the target"
                );
                let due = off(heading_at(&trajectory, 0.3), FRAC_PI_2);
                assert!(
                    due <= FACE_TRAVEL_LEAD_RAD,
                    "{due} rad off the target as it is due"
                );
            }
            let end = off(heading_at(&trajectory, 1.0), FRAC_PI_2);
            assert!(end <= 1e-6, "{end} rad off the target at the end");
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Without a turn-rate-change limit, a line whose heading keeps turning
    /// is caught once the heading reaches it within the turn-rate cap, and
    /// followed from there.
    #[test]
    fn a_heading_catches_a_line_that_keeps_turning() {
        let heading = HeadingSpec::hold(0.0).with_max_angular_velocity(1.0);
        let spline =
            Spline::fit_catmull_rom(&[Point2d::new(1.0, 2.0), Point2d::new(9.0, 2.0)]).unwrap();
        let constraints = TrajectoryConstraints {
            max_velocity_mps: 2.0,
            max_acceleration_mps2: 2.0,
            max_centripetal_mps2: 4.0,
            start_velocity_mps: 0.0,
            end_velocity_mps: 0.0,
            max_steer_rate_radps: 0.0,
            mecanum: None,
            drive: None,
        };
        let mut line = Trajectory::build(&spline, constraints, 50, &heading);
        assert!(line.angular_profile.is_none());
        for sample in &mut line.samples {
            sample.target_heading_rad = wrap_pi(0.5 * sample.time_s);
        }
        let s_k = 3.0;
        let at = line.time_at_distance_fraction(s_k / line.arc_length_m());
        let on_line = line.sample(at);
        let start = RejoinStart {
            speed_mps: on_line.velocity.magnitude(),
            heading_rad: wrap_pi(on_line.target_heading_rad - 0.01),
            angular_rate_rad_s: 0.5,
        };
        let joined = Trajectory::rejoin_line(None, start, &line, s_k, constraints, &heading)
            .expect("the heading 0.01 rad behind catches the line at 1 rad/s");
        let until = joined
            .turned_until_s
            .expect("the heading turns onto the line");
        assert!(until < 0.1, "the turn lasts until {until} s");
        let end = joined.trajectory.duration_s();
        let tail = joined.trajectory.sample(end);
        assert!(
            (wrap_pi(tail.target_heading_rad - line.sample(line.duration_s()).target_heading_rad))
                .abs()
                < 1e-9
        );
    }

    #[test]
    fn turn_merges_preserve_time_boundaries_and_interval_limits() {
        let points = [
            Point2d::new(2.304, 0.729),
            Point2d::new(5.8087166478694945, 0.6955833521305052),
            Point2d::new(9.574, 1.749),
            Point2d::new(7.918, 7.061),
        ];
        let (original, anchors, sources) =
            Spline::fit_rounded_corners_each(&points, &[], &[], &[2, 3], |_| 0.0, |_| 0.25)
                .unwrap();
        let mut offered = original.clone();
        offered.offer_rounded_turns(&anchors, &sources, |_| true);
        assert_eq!(offered.turn_merges.iter().filter(|c| c.1 == 2).count(), 1);
        offered.turn_merges.retain(|c| c.1 == 2);
        let lo = offered.turn_merges[0].0 * 50;
        let hi = lo + 100;
        let mut accepted = 0;
        let mut refused = 0;
        for velocity in [0.5, 1.2, 3.0, 5.041605988309895, 8.0] {
            for acceleration in [0.5, 2.0, 10.791000000000002] {
                for lateral in [3.0, 10.791000000000002] {
                    for end in [0.0, 0.3] {
                        for zoned in [false, true] {
                            let constraints = TrajectoryConstraints {
                                max_velocity_mps: velocity,
                                max_acceleration_mps2: acceleration,
                                max_centripetal_mps2: lateral,
                                start_velocity_mps: end,
                                end_velocity_mps: end,
                                ..TrajectoryConstraints::defaults()
                            };
                            let zones = if zoned {
                                vec![(
                                    Shape::Rectangle {
                                        min: Point2d::new(6.0, 0.5),
                                        max: Point2d::new(8.0, 1.5),
                                    },
                                    0.8,
                                )]
                            } else {
                                vec![]
                            };
                            let build = |spline| {
                                Trajectory::build_with_speed_zones(
                                    spline,
                                    constraints,
                                    50,
                                    &zones,
                                    &HeadingSpec::hold(0.0),
                                )
                            };
                            let before = build(&original);
                            let after = build(&offered);
                            assert!(after.duration_s() <= before.duration_s());
                            let changed =
                                after.samples[lo + 1].position != before.samples[lo + 1].position;
                            accepted += usize::from(changed);
                            refused += usize::from(!changed);
                            for i in (0..=lo).chain(hi..before.samples.len()) {
                                assert_eq!(after.samples[i].position, before.samples[i].position);
                                assert_eq!(after.samples[i].velocity, before.samples[i].velocity);
                            }
                            for pair in after.samples.windows(2) {
                                let speeds =
                                    [pair[0].velocity.magnitude(), pair[1].velocity.magnitude()];
                                if speeds.iter().any(|v| *v < 1e-9) {
                                    continue;
                                }
                                let first = pair[0].velocity.scale(1.0 / speeds[0]);
                                let second = pair[1].velocity.scale(1.0 / speeds[1]);
                                let demand = interval_acceleration_demand_until(
                                    pair[1].arc_length_m - pair[0].arc_length_m,
                                    first.dx_m * second.dx_m + first.dy_m * second.dy_m,
                                    first.dx_m * second.dy_m - first.dy_m * second.dx_m,
                                    speeds[0],
                                    speeds[1],
                                    1.0 / acceleration.powi(2),
                                    1.0 / lateral.powi(2),
                                    f64::INFINITY,
                                );
                                assert!(demand <= 1.0 + 1e-9, "interval demand {demand}");
                            }
                        }
                    }
                }
            }
        }
        assert!(accepted > 0 && refused > 0);
        let mut heading = HeadingSpec::hold(0.0);
        heading.keyframes.push(crate::rotation::RotationKeyframe {
            at_fraction: 0.5,
            angle_rad: 0.0,
            max_turn_rate_rad_s: None,
            max_turn_acceleration_rad_s2: None,
        });
        let before = Trajectory::build(&original, TrajectoryConstraints::defaults(), 50, &heading);
        let after = Trajectory::build(&offered, TrajectoryConstraints::defaults(), 50, &heading);
        assert!(after.duration_s() < before.duration_s());
    }

    #[test]
    fn duration_bound_never_exceeds_the_complete_profile() {
        for bend in [0.0, 0.1, 1.0, 3.0, 6.0] {
            let spline = Spline::fit_catmull_rom(&[
                Point2d::new(1.0, 1.0),
                Point2d::new(3.0, 1.0 + bend),
                Point2d::new(5.0, 1.0),
            ])
            .unwrap();
            for speed in [0.0, 0.5, 3.0] {
                for omega in [0.0, -0.5, 4.0] {
                    for fraction in [0.0, 1.0] {
                        let constraints = TrajectoryConstraints {
                            start_velocity_mps: speed,
                            end_velocity_mps: speed,
                            ..TrajectoryConstraints::defaults()
                        };
                        let mut heading = HeadingSpec::hold(0.0)
                            .with_max_angular_velocity(2.0)
                            .with_max_angular_acceleration(4.0);
                        heading.initial_angular_velocity_rad_s = omega;
                        heading.keyframes.push(crate::rotation::RotationKeyframe {
                            at_fraction: fraction,
                            angle_rad: 1.0,
                            max_turn_rate_rad_s: None,
                            max_turn_acceleration_rad_s2: None,
                        });
                        let reuse = crate::plan_reuse::PlanReuse::default();
                        let bound = Trajectory::duration_lower_bound(
                            &spline,
                            constraints,
                            50,
                            &heading,
                            Some(&reuse),
                        );
                        let profile = Trajectory::build(&spline, constraints, 50, &heading);
                        let resumed = Trajectory::build_profiled_kept(
                            &spline,
                            constraints,
                            50,
                            &[],
                            PointSpeedCaps::Positions(&[]),
                            None,
                            &heading,
                            None,
                            Some(&reuse),
                        );
                        assert_eq!(resumed.bits_digest(), profile.bits_digest());
                        let prepared =
                            Trajectory::profile_bound(&spline, constraints, 50, &heading).unwrap();
                        assert_eq!(prepared.duration_s, bound);
                        let local = Trajectory::finish_profile_bound(
                            &spline,
                            constraints,
                            50,
                            &heading,
                            None,
                            prepared,
                        )
                        .unwrap();
                        assert_eq!(local.bits_digest(), profile.bits_digest());
                        assert!(bound <= profile.duration_s() + 1e-12,
                            "bend {bend}, speed {speed}, omega {omega}, fraction {fraction}: {bound} > {}", profile.duration_s());
                    }
                }
            }
        }
    }

    /// the interval bisection as it ran before [`DemandBracket`]: every
    /// midpoint's demand evaluated
    fn bisected_velocity_intervals(
        samples: &[SpatialSample],
        constraints: TrajectoryConstraints,
        speeds: &mut [f64],
        kept: Option<&IntervalBounds>,
    ) {
        let mut kept = kept.and_then(|kept| crate::pathfinding::lock_if_free(&kept.table));
        let longitudinal = constraints.max_acceleration_mps2;
        let lateral = constraints.max_centripetal_mps2;
        if !longitudinal.is_finite()
            || longitudinal <= 0.0
            || !lateral.is_finite()
            || lateral <= 0.0
            || speeds.iter().any(|v| !v.is_finite() || *v < 0.0)
        {
            return;
        }
        let inverse_longitudinal_squared = 1.0 / (longitudinal * longitudinal);
        let inverse_lateral_squared = 1.0 / (lateral * lateral);
        let unit_tangent = |sample: &SpatialSample| {
            let magnitude = sample.tangent.magnitude();
            if magnitude > 1e-9 {
                sample.tangent.scale(1.0 / magnitude)
            } else {
                Vector2d::new(0.0, 0.0)
            }
        };
        let geometry = |i: usize| {
            let first = unit_tangent(&samples[i - 1]);
            let second = unit_tangent(&samples[i]);
            let distance = samples[i].arc_length_m - samples[i - 1].arc_length_m;
            let cosine = first.dx_m * second.dx_m + first.dy_m * second.dy_m;
            let sine = first.dx_m * second.dy_m - first.dy_m * second.dx_m;
            (distance, cosine, sine)
        };
        let demand_of = |(distance, cosine, sine): (f64, f64, f64)| {
            move |first: f64, second: f64, cutoff: f64| {
                let acceleration = interval_acceleration_demand_until(
                    distance,
                    cosine,
                    sine,
                    first,
                    second,
                    inverse_longitudinal_squared,
                    inverse_lateral_squared,
                    cutoff,
                );
                let steer_rate = constraints.max_steer_rate_radps;
                if acceleration > cutoff || !steer_rate.is_finite() || steer_rate <= 0.0 {
                    return acceleration;
                }
                // Both demands scale with the fourth power of a uniform speed change.
                acceleration.max(
                    (interval_turn_rate(distance, cosine, sine, first, second) / steer_rate)
                        .powi(4),
                )
            }
        };
        let interval = |i: usize| demand_of(geometry(i));
        // Equal-speed turns establish feasible lower brackets for both sweeps.
        for i in 1..samples.len() {
            let demand = interval(i);
            let slow = speeds[i - 1].min(speeds[i]);
            let equal_demand = demand(slow, slow, f64::INFINITY);
            if equal_demand > 1.0 {
                let cap = slow / equal_demand.sqrt().sqrt();
                speeds[i - 1] = cap;
                speeds[i] = cap;
            }
        }
        for forward in [true, false] {
            for step in 1..samples.len() {
                let i = if forward { step } else { samples.len() - step };
                let (fast, slow) = if forward { (i, i - 1) } else { (i - 1, i) };
                if speeds[fast] <= speeds[slow] {
                    continue;
                }
                let shape = geometry(i);
                let demand = demand_of(shape);
                if demand(speeds[i - 1], speeds[i], 1.0 + 1e-9) <= 1.0 + 1e-9 {
                    continue;
                }
                let key = BoundKey(
                    [
                        shape.0,
                        shape.1,
                        shape.2,
                        inverse_longitudinal_squared,
                        inverse_lateral_squared,
                        constraints.max_steer_rate_radps,
                        speeds[slow],
                        speeds[fast],
                        if forward { 1.0 } else { 0.0 },
                    ]
                    .map(f64::to_bits),
                );
                if let Some(bound) = kept.as_ref().and_then(|kept| kept.get(&key)) {
                    speeds[fast] = bound;
                    continue;
                }
                let mut lo = speeds[slow];
                let mut hi = speeds[fast];
                // Demand is monotone above the feasible equal-speed bracket.
                // A feasible upper probe certifies eight consecutive lower
                // bisection choices, using the same rounded midpoint sequence.
                let mut probe = lo;
                for _ in 0..8 {
                    probe = (probe + hi) * 0.5;
                }
                let probe_demand = if forward {
                    demand(speeds[slow], probe, 1.0)
                } else {
                    demand(probe, speeds[slow], 1.0)
                };
                let completed = if probe_demand <= 1.0 - 1e-12 {
                    lo = probe;
                    8
                } else {
                    0
                };
                for _ in completed..24 {
                    let mid = (lo + hi) * 0.5;
                    let candidate = if forward {
                        demand(speeds[slow], mid, 1.0)
                    } else {
                        demand(mid, speeds[slow], 1.0)
                    };
                    if candidate <= 1.0 {
                        lo = mid;
                    } else {
                        hi = mid;
                    }
                }
                speeds[fast] = lo;
                if let Some(kept) = kept.as_mut() {
                    kept.put(key, lo);
                }
            }
        }
    }

    #[test]
    #[ignore]
    fn profile_interval_bounds() {
        let points: Vec<Point2d> = (0..246)
            .map(|i| {
                let f = i as f64 / 245.0;
                Point2d::new(
                    2.0 + 5.0 * (9.0 * f).sin() + 0.02 * (i % 3) as f64,
                    2.0 + 3.0 * (7.0 * f).cos(),
                )
            })
            .collect();
        let spline = Spline::fit_catmull_rom(&points).unwrap();
        let samples = sample_spline(&spline, 50);
        let constraints = TrajectoryConstraints {
            max_velocity_mps: 4.5,
            max_acceleration_mps2: 6.0,
            max_centripetal_mps2: 8.0,
            ..TrajectoryConstraints::defaults()
        };
        let ceiling: Vec<f64> = samples
            .iter()
            .map(|s| {
                constraints.max_velocity_mps.min(curvature_limited_velocity(
                    s.curvature,
                    constraints.max_centripetal_mps2,
                ))
            })
            .collect();
        let speeds = velocity_profile(&samples, constraints, ceiling);
        for _ in 0..3 {
            let t = std::time::Instant::now();
            let mut a = speeds.clone();
            for _ in 0..20 {
                a = speeds.clone();
                constrain_velocity_intervals(&samples, constraints, &mut a);
            }
            let fast = t.elapsed().as_secs_f64() / 20.0;
            let t = std::time::Instant::now();
            let mut b = speeds.clone();
            for _ in 0..20 {
                b = speeds.clone();
                bisected_velocity_intervals(&samples, constraints, &mut b, None);
            }
            let slow = t.elapsed().as_secs_f64() / 20.0;
            let t = std::time::Instant::now();
            for _ in 0..20 {
                let _ = velocity_profile(&samples, constraints, speeds.clone());
            }
            let vp = t.elapsed().as_secs_f64() / 20.0;
            assert_eq!(a, b);
            eprintln!(
                "samples {} bracketed {:.3} ms plain {:.3} ms velocity_profile {:.3} ms",
                samples.len(),
                fast * 1e3,
                slow * 1e3,
                vp * 1e3
            );
        }
    }

    /// a midpoint taken on the bits is the floating-point midpoint: values
    /// of one binade, of two, zero and the smallest normals, and pairs a
    /// few ulps apart, whose sums round
    #[test]
    fn a_midpoint_on_the_bits_is_the_floating_point_midpoint() {
        let mut seed = 0x0d1d_b175_u64;
        let mut next = || {
            seed = seed
                .wrapping_mul(6_364_136_223_846_793_005)
                .wrapping_add(1_442_695_040_888_963_407);
            seed >> 11
        };
        let check = |a: f64, b: f64| {
            let (a, b) = (a.min(b), a.max(b));
            assert_eq!(
                midpoint_bits(a.to_bits(), b.to_bits()),
                ((a + b) * 0.5).to_bits(),
                "{a:e} {b:e}"
            );
        };
        for _ in 0..200_000 {
            let a = (next() as f64 / (1u64 << 53) as f64) * 8.0;
            let b = (next() as f64 / (1u64 << 53) as f64) * 8.0;
            check(a, b);
            check(a, f64::from_bits(a.to_bits() + next() % 5));
            let binade = 2f64.powi((next() % 9) as i32 - 4);
            check(binade, f64::from_bits(binade.to_bits() + next() % 7));
            check(f64::from_bits(binade.to_bits() - 1 - next() % 3), binade);
        }
        for (a, b) in [
            (0.0, 0.0),
            (0.0, 1.0),
            (0.0, f64::MIN_POSITIVE),
            (f64::MIN_POSITIVE, f64::MIN_POSITIVE * 1.5),
            (1.0, 1.0),
            (1.0, 2.0),
            (1.5, 1.5000000000000002),
        ] {
            check(a, b);
        }
    }

    /// a sample's unit tangent, curvature and length are the bits the
    /// separate evaluations give: random tangents and second derivatives of
    /// every scale, and tangents at and around the degenerate thresholds
    #[test]
    fn a_spatial_sample_shares_its_tangent_length_to_the_bit() {
        let mut seed = 0x5a3e_1e00_u64;
        let mut next = || {
            seed = seed
                .wrapping_mul(6_364_136_223_846_793_005)
                .wrapping_add(1_442_695_040_888_963_407);
            (seed >> 11) as f64 / (1u64 << 53) as f64 - 0.5
        };
        let check = |tangent: Vector2d, second: Vector2d| {
            let sample = SpatialSample::of(Point2d::new(0.0, 0.0), tangent, second);
            let unit = unit_tangent_of(tangent);
            assert_eq!(sample.unit.dx_m.to_bits(), unit.dx_m.to_bits());
            assert_eq!(sample.unit.dy_m.to_bits(), unit.dy_m.to_bits());
            assert_eq!(
                sample.curvature.to_bits(),
                curvature_from_derivatives(tangent, second).to_bits()
            );
            assert_eq!(sample.length.to_bits(), tangent.magnitude().to_bits());
        };
        for _ in 0..100_000 {
            let scale = 10f64.powi((next() * 24.0) as i32);
            let tangent = Vector2d::new(next() * scale, next() * scale);
            let second = Vector2d::new(next() * 50.0, next() * 50.0);
            check(tangent, second);
        }
        for length in [0.0, 1e-12, 1e-9, 1e-6, 1e-6 * (1.0 + f64::EPSILON)] {
            for (cos, sin) in [(1.0, 0.0), (0.6, 0.8), (0.0, 1.0), (-0.28, 0.96)] {
                check(
                    Vector2d::new(length * cos, length * sin),
                    Vector2d::new(3.0, -2.0),
                );
            }
        }
    }

    /// the masked walk makes the choices of a walk that branches on each
    /// comparison, and stops at the same midpoint inside the bracket: ends
    /// in one binade and across binades, from zero, and brackets from a few
    /// bits wide to wider than the range
    #[test]
    fn the_outside_walk_makes_the_comparison_walks_choices() {
        let mut seed = 0x0a1c_0f13_u64;
        let mut next = || {
            seed = seed
                .wrapping_mul(6_364_136_223_846_793_005)
                .wrapping_add(1_442_695_040_888_963_407);
            seed >> 11
        };
        let plain = |mut low: u64, mut high: u64, below: u64, above: u64| {
            for step in 0..24 {
                let mid = midpoint_bits(low, high);
                if mid > below && mid < above {
                    return Err((step, low, high));
                }
                if mid <= below {
                    low = mid;
                } else {
                    high = mid;
                }
            }
            Ok(low)
        };
        let (mut walked, mut entered) = (0, 0);
        for case in 0..200_000 {
            let unit = |n: u64| n as f64 / (1u64 << 53) as f64;
            let low = match case % 3 {
                0 => 0.0,
                1 => 4.0 * unit(next()),
                _ => 1.0 + unit(next()) * 0.5,
            };
            let high = low
                + match case % 4 {
                    0 => 4.0 * unit(next()),
                    1 => 1e-6 * unit(next()),
                    _ => (2.0 - low).max(0.0) * unit(next()),
                };
            let crossing = low + (high - low) * unit(next());
            let half = (high - low) * [1e-15, 1e-9, 1e-4, 0.3, 2.0][case % 5] * unit(next());
            let (below, above) = ((crossing - half).max(0.0), crossing + half);
            let (low, high, below, above) = (
                low.to_bits(),
                high.to_bits(),
                below.to_bits(),
                above.to_bits(),
            );
            if above <= below {
                continue;
            }
            let ours = outside_walk(low, high, below, above);
            assert_eq!(ours, plain(low, high, below, above), "{case}");
            if ours.is_ok() {
                walked += 1;
            } else {
                entered += 1;
            }
        }
        assert!(walked > 50_000 && entered > 50_000, "{walked} {entered}");
    }

    /// the bounds the bisection settles with a [`DemandBracket`] are the
    /// bounds it settles evaluating every midpoint, bit for bit: random
    /// curves sampled coarsely and finely, either acceleration limit the
    /// larger, ends at rest and at speed, ceilings capped in places, the
    /// turn-rate limit off and on
    #[test]
    fn a_bracketed_bisection_settles_every_bound_the_plain_one_does() {
        let mut seed = 0x0b15_ec7e_u64;
        let mut next = || {
            seed = seed
                .wrapping_mul(6_364_136_223_846_793_005)
                .wrapping_add(1_442_695_040_888_963_407);
            (seed >> 11) as f64 / (1u64 << 53) as f64
        };
        let mut bracketed = 0usize;
        for case in 0..2000 {
            let count = 3 + (next() * 12.0) as usize;
            let points: Vec<Point2d> = (0..count)
                .map(|_| Point2d::new(10.0 * next(), 8.0 * next()))
                .collect();
            let Some(spline) = Spline::fit_catmull_rom(&points) else {
                continue;
            };
            let samples = sample_spline(&spline, [2, 7, 50][case % 3]);
            let constraints = TrajectoryConstraints {
                max_velocity_mps: 0.5 + 5.5 * next(),
                max_acceleration_mps2: 0.3 + 12.0 * next(),
                max_centripetal_mps2: 0.3 + 12.0 * next(),
                start_velocity_mps: if next() < 0.5 { 0.0 } else { 3.0 * next() },
                end_velocity_mps: if next() < 0.5 { 0.0 } else { 3.0 * next() },
                max_steer_rate_radps: if case % 4 == 3 {
                    0.5 + 6.0 * next()
                } else {
                    0.0
                },
                mecanum: None,
                drive: None,
            };
            let mut ceiling: Vec<f64> = samples
                .iter()
                .map(|sample| {
                    constraints.max_velocity_mps.min(curvature_limited_velocity(
                        sample.curvature,
                        constraints.max_centripetal_mps2,
                    ))
                })
                .collect();
            let capped = (next() * ceiling.len() as f64) as usize;
            ceiling[capped] = ceiling[capped].min(next());
            let speeds = velocity_profile(&samples, constraints, ceiling);
            let mut expected = speeds.clone();
            bisected_velocity_intervals(&samples, constraints, &mut expected, None);
            let mut actual = speeds.clone();
            BRACKETS.with(|n| n.set(0));
            constrain_velocity_intervals(&samples, constraints, &mut actual);
            bracketed += BRACKETS.with(std::cell::Cell::get);
            assert_eq!(
                actual.iter().map(|v| v.to_bits()).collect::<Vec<_>>(),
                expected.iter().map(|v| v.to_bits()).collect::<Vec<_>>(),
                "case {case}"
            );
        }
        assert!(bracketed > 10_000, "{bracketed} bisections bracketed");
    }

    fn assert_bounded_angular_motion(trajectory: &Trajectory, omega_cap: f64, alpha_cap: f64) {
        let dt = trajectory.duration_s() / 4000.0;
        assert!(dt.is_finite() && dt > 0.0);
        let mut previous = trajectory.angular_velocity_at(0.0);
        for index in 1..=4000 {
            let time = index as f64 * dt;
            let omega = trajectory.angular_velocity_at(time);
            assert!(omega.abs() <= omega_cap + 1e-7, "omega {omega} at {time}");
            assert!(
                (omega - previous).abs() <= alpha_cap * dt + 1e-7,
                "angular acceleration {} at {time}",
                (omega - previous) / dt
            );
            assert!(
                (wrap_pi(trajectory.sample(time).target_heading_rad - trajectory.heading_at(time)))
                    .abs()
                    < 1e-10
            );
            previous = omega;
        }
    }

    fn quarter_turn_leg(
        length: f64,
        module_speed: Option<crate::rotation::ModuleSpeed>,
    ) -> Trajectory {
        let spline =
            Spline::fit_catmull_rom(&[Point2d::new(1.0, 7.0), Point2d::new(1.0 + length, 7.0)])
                .unwrap();
        let mut heading = HeadingSpec::hold(0.0)
            .with_max_angular_velocity(1.5)
            .with_max_angular_acceleration(14.7);
        heading.keyframes.push(crate::rotation::RotationKeyframe {
            at_fraction: 1.0,
            angle_rad: std::f64::consts::FRAC_PI_2,
            max_turn_rate_rad_s: None,
            max_turn_acceleration_rad_s2: None,
        });
        heading.module_speed = module_speed;
        let constraints = TrajectoryConstraints {
            max_velocity_mps: 3.0,
            max_acceleration_mps2: 14.7,
            max_centripetal_mps2: 14.7,
            ..TrajectoryConstraints::defaults()
        };
        Trajectory::build(&spline, constraints, 50, &heading.normalized())
    }

    /// A 1 m leg ending a quarter turn later at 1.5 rad/s and 14.7 rad/s^2
    /// is turn-limited: its turn cruises at the cap and takes
    /// `d / w + w / a` = 1.149 s, against the 1.571 s a single cubic turn
    /// needs, and the leg takes that time, keeping both caps throughout.
    #[test]
    fn a_turn_limited_leg_takes_the_time_of_a_turn_that_cruises_at_its_cap() {
        let trajectory = quarter_turn_leg(1.0, None);
        let turn = std::f64::consts::FRAC_PI_2 / 1.5 + 1.5 / 14.7;
        assert!(
            (trajectory.duration_s() - turn).abs() < 1e-3,
            "{} s against {turn} s",
            trajectory.duration_s()
        );
        assert_bounded_angular_motion(&trajectory, 1.5, 14.7);
        let end = trajectory.sample(trajectory.duration_s());
        assert!(wrap_pi(end.target_heading_rad - std::f64::consts::FRAC_PI_2).abs() < 1e-9);
    }

    /// Stop legs from 0.5 m to 6 m ending a quarter turn later never take
    /// less time for being shorter, and each takes the longer of its turn
    /// and its drive: the turn spreads over the whole leg wherever the drive
    /// is the shorter.
    #[test]
    fn a_turning_stop_leg_takes_no_longer_for_being_longer() {
        let turn = std::f64::consts::FRAC_PI_2 / 1.5 + 1.5 / 14.7;
        let mut previous = 0.0;
        for tenths in 5..=60 {
            let length = f64::from(tenths) / 10.0;
            let trajectory = quarter_turn_leg(length, None);
            let drive = Trajectory::build(
                &Spline::fit_catmull_rom(&[
                    Point2d::new(1.0, 7.0),
                    Point2d::new(1.0 + length, 7.0),
                ])
                .unwrap(),
                TrajectoryConstraints {
                    max_velocity_mps: 3.0,
                    max_acceleration_mps2: 14.7,
                    max_centripetal_mps2: 14.7,
                    ..TrajectoryConstraints::defaults()
                },
                50,
                &HeadingSpec::hold(0.0),
            );
            let duration = trajectory.duration_s();
            // the whole-leg cap settles within a microsecond of the turn
            assert!(
                duration + 1e-5 >= previous,
                "{length} m: {duration} s after {previous} s"
            );
            let floor = drive.duration_s().max(turn);
            assert!(
                duration >= floor - 1e-6 && duration <= floor + 0.05,
                "{length} m: {duration} s against {floor} s"
            );
            previous = duration;
        }
    }

    /// With a module that drives 3.2 m/s at 0.38 m from the center, every
    /// sample of a turning leg keeps its translation speed plus its turn
    /// rate times that radius within the module's speed, on legs whose drive
    /// alone would reach the module's speed; the leg takes no less time
    /// than the same leg planned against the angular caps alone.
    #[test]
    fn a_turn_shares_the_module_speed_with_translation() {
        let module = crate::rotation::ModuleSpeed {
            speed_mps: 3.2,
            radius_m: 0.38,
            turn_acceleration: None,
        };
        for length in [1.0, 2.0, 4.0, 8.0] {
            let alone = quarter_turn_leg(length, None);
            let shared = quarter_turn_leg(length, Some(module));
            assert!(
                shared.duration_s() >= alone.duration_s() - 1e-5,
                "{length} m: {} s against {} s",
                shared.duration_s(),
                alone.duration_s()
            );
            let dt = shared.duration_s() / 4000.0;
            for index in 0..=4000 {
                let time = index as f64 * dt;
                let load = shared.sample(time).velocity.magnitude()
                    + shared.angular_velocity_at(time).abs() * module.radius_m;
                assert!(
                    load <= module.speed_mps * (1.0 + 1e-6),
                    "{length} m: {load} m/s at {time} s"
                );
            }
            assert_bounded_angular_motion(&shared, 1.5, 14.7);
        }
    }

    /// A 1.4 m leg entered at 1.75 m/s that must turn a quarter turn at
    /// 1.5 rad/s waits out its 1.10 s turn slower through its middle and
    /// keeps both ends: it starts at 1.75 m/s, takes the turn's time and
    /// leaves at the 3 m/s it hands over at, where a constant cap held the
    /// whole leg, its exit included, near its length over the turn time.
    #[test]
    fn a_turn_limited_leg_keeps_the_speed_it_enters_and_leaves_at() {
        let spline =
            Spline::fit_catmull_rom(&[Point2d::new(1.0, 4.0), Point2d::new(2.4, 4.0)]).unwrap();
        let mut heading = HeadingSpec::hold(0.0)
            .with_max_angular_velocity(1.5)
            .with_max_angular_acceleration(14.7);
        heading.keyframes.push(crate::rotation::RotationKeyframe {
            at_fraction: 1.0,
            angle_rad: std::f64::consts::FRAC_PI_2,
            max_turn_rate_rad_s: None,
            max_turn_acceleration_rad_s2: None,
        });
        let heading = heading.normalized();
        let constraints = TrajectoryConstraints {
            max_velocity_mps: 3.0,
            max_acceleration_mps2: 6.0,
            max_centripetal_mps2: 14.7,
            start_velocity_mps: 1.75,
            end_velocity_mps: 3.0,
            ..TrajectoryConstraints::defaults()
        };
        let trajectory = Trajectory::build(&spline, constraints, 50, &heading);
        let turn = AngularProfile::required_duration(&heading);
        assert!(
            trajectory.duration_s() >= turn - 1e-6 && trajectory.duration_s() <= turn + 0.02,
            "{} s against the {turn} s turn",
            trajectory.duration_s()
        );
        let start = trajectory.sample(0.0).velocity.magnitude();
        let end = trajectory
            .sample(trajectory.duration_s())
            .velocity
            .magnitude();
        assert!((start - 1.75).abs() < 1e-6, "starts at {start} m/s");
        assert!(end >= 3.0 - 1e-6, "leaves at {end} m/s");
        assert_bounded_angular_motion(&trajectory, 1.5, 14.7);
        let finish = trajectory.sample(trajectory.duration_s());
        assert!(wrap_pi(finish.target_heading_rad - std::f64::consts::FRAC_PI_2).abs() < 1e-9);
    }

    /// A quarter turn under 12.57 rad/s^2 peaks at `sqrt(d a)` = 4.44 rad/s
    /// however high the rate cap. Legs of 0.8 m to 2.4 m from rest, with a
    /// 4.5 m/s module 0.377 m from the center, take no longer under a
    /// 9.42 rad/s cap than under the 4.44 rad/s the turn reaches: module
    /// speed reserved for a rate the turn never reaches would cap the
    /// translation for nothing. Every sample keeps the module speed.
    #[test]
    fn a_turn_reserves_no_module_speed_above_the_rate_it_reaches() {
        let module = crate::rotation::ModuleSpeed {
            speed_mps: 4.5,
            radius_m: 0.377,
            turn_acceleration: None,
        };
        let alpha = 12.57;
        let peak = (std::f64::consts::FRAC_PI_2 * alpha).sqrt();
        let leg = |length: f64, rate_cap: f64| {
            let spline =
                Spline::fit_catmull_rom(&[Point2d::new(1.0, 5.0), Point2d::new(1.0 + length, 5.0)])
                    .unwrap();
            let mut heading = HeadingSpec::hold(0.0)
                .with_max_angular_velocity(rate_cap)
                .with_max_angular_acceleration(alpha);
            heading.keyframes.push(crate::rotation::RotationKeyframe {
                at_fraction: 1.0,
                angle_rad: std::f64::consts::FRAC_PI_2,
                max_turn_rate_rad_s: None,
                max_turn_acceleration_rad_s2: None,
            });
            heading.module_speed = Some(module);
            let constraints = TrajectoryConstraints {
                max_velocity_mps: 4.5,
                max_acceleration_mps2: 7.0,
                max_centripetal_mps2: 14.7,
                ..TrajectoryConstraints::defaults()
            };
            Trajectory::build(&spline, constraints, 50, &heading.normalized())
        };
        for length in [0.8, 1.2, 1.6, 2.0, 2.4] {
            let high = leg(length, 9.42);
            let reached = leg(length, peak);
            assert!(
                high.duration_s() <= reached.duration_s() + 1e-6,
                "{length} m: {} s under 9.42 rad/s against {} s under {peak} rad/s",
                high.duration_s(),
                reached.duration_s()
            );
            let dt = high.duration_s() / 4000.0;
            for index in 0..=4000 {
                let time = index as f64 * dt;
                let load = high.sample(time).velocity.magnitude()
                    + high.angular_velocity_at(time).abs() * module.radius_m;
                assert!(
                    load <= module.speed_mps * (1.0 + 1e-6),
                    "{length} m: {load} m/s at {time} s"
                );
            }
            assert_bounded_angular_motion(&high, 9.42, alpha);
        }
    }

    /// A turn at the rate that takes the whole module speed, `speed / radius`,
    /// leaves no speed to translate at, and for about one drivetrain in
    /// sixteen `speed - speed / radius * radius` rounds below zero there. Over
    /// module offsets of 0.20 m to 0.31 m and drive ratios of 4 to 8.14, a 2 m
    /// leg through a quarter turn drives at speed on either side of that
    /// rounding and keeps every sample within the module speed.
    #[test]
    fn a_turn_leaves_speed_to_drive_at_every_module_offset_and_drive_ratio() {
        let spline =
            Spline::fit_catmull_rom(&[Point2d::new(1.0, 4.0), Point2d::new(3.0, 4.0)]).unwrap();
        let mut below_zero = 0;
        for offset_mm in 200..=310 {
            for ratio in [4.0, 4.1, 4.2, 5.14, 5.36, 5.9, 6.12, 6.75, 7.13, 8.14] {
                let offset = f64::from(offset_mm) * 1e-3;
                let speed_mps = 628.3185307179587 / ratio * 0.0508;
                let module = crate::rotation::ModuleSpeed {
                    speed_mps,
                    radius_m: crate::portable_math::hypot(offset, offset),
                    turn_acceleration: crate::rotation::TurnAcceleration::new(&[
                        [0.0, 25.0],
                        [0.75 * speed_mps, 24.0],
                        [speed_mps, 0.5],
                    ]),
                };
                let rate = module.speed_mps / module.radius_m;
                below_zero += usize::from(module.speed_mps - rate * module.radius_m < 0.0);
                let mut heading = HeadingSpec::hold(0.0)
                    .with_max_angular_velocity(rate)
                    .with_max_angular_acceleration(25.0);
                heading.keyframes.push(crate::rotation::RotationKeyframe {
                    at_fraction: 1.0,
                    angle_rad: std::f64::consts::FRAC_PI_2,
                    max_turn_rate_rad_s: None,
                    max_turn_acceleration_rad_s2: None,
                });
                heading.module_speed = Some(module);
                let constraints = TrajectoryConstraints {
                    max_velocity_mps: module.speed_mps,
                    max_acceleration_mps2: 7.0,
                    max_centripetal_mps2: 14.7,
                    ..TrajectoryConstraints::defaults()
                };
                let leg = Trajectory::build(&spline, constraints, 50, &heading.normalized());
                assert!(
                    leg.duration_s() < 1.5,
                    "{offset} m, {ratio}:1 takes {} s",
                    leg.duration_s()
                );
                for index in 0..=200 {
                    let time = leg.duration_s() * f64::from(index) / 200.0;
                    let load = leg.sample(time).velocity.magnitude()
                        + leg.angular_velocity_at(time).abs() * module.radius_m;
                    assert!(
                        load <= module.speed_mps * (1.0 + 1e-6),
                        "{offset} m, {ratio}:1: {load} m/s at {time} s"
                    );
                }
            }
        }
        assert!(below_zero > 0, "no pair rounds below zero");
    }

    /// the modules of the spinning legs below: 4 m/s at 0.42 m, on a drive
    /// whose turn acceleration falls away from `alpha` near that speed
    fn spinning_module(alpha: f64) -> crate::rotation::ModuleSpeed {
        crate::rotation::ModuleSpeed {
            speed_mps: 4.0,
            radius_m: crate::portable_math::hypot(0.3, 0.3),
            turn_acceleration: crate::rotation::TurnAcceleration::new(&[
                [0.0, alpha],
                [2.9, 0.98 * alpha],
                [3.5, 0.5 * alpha],
                [3.95, 0.03 * alpha],
            ]),
        }
    }

    /// a leg through `points` entered at `speeds.0` turning at `spin`, left at
    /// `speeds.1`, with a target for each `(fraction, heading, rate cap)`
    fn spinning_leg(
        points: &[[f64; 2]],
        speeds: (f64, f64),
        spin: f64,
        alpha: f64,
        targets: &[(f64, f64, Option<f64>)],
    ) -> Trajectory {
        let module = spinning_module(alpha);
        let points: Vec<Point2d> = points.iter().map(|p| Point2d::new(p[0], p[1])).collect();
        let mut heading = HeadingSpec::hold(0.0)
            .with_max_angular_velocity(module.speed_mps / module.radius_m)
            .with_max_angular_acceleration(alpha);
        heading.initial_angular_velocity_rad_s = spin;
        heading.keyframes = targets
            .iter()
            .map(|&(at_fraction, angle_rad, max_turn_rate_rad_s)| {
                crate::rotation::RotationKeyframe {
                    at_fraction,
                    angle_rad,
                    max_turn_rate_rad_s,
                    max_turn_acceleration_rad_s2: None,
                }
            })
            .collect();
        heading.module_speed = Some(module);
        let constraints = TrajectoryConstraints {
            max_velocity_mps: module.speed_mps,
            max_acceleration_mps2: 7.0,
            max_centripetal_mps2: 7.0,
            start_velocity_mps: speeds.0,
            end_velocity_mps: speeds.1,
            ..TrajectoryConstraints::defaults()
        };
        let spline = Spline::fit_catmull_rom(&points).unwrap();
        Trajectory::build(&spline, constraints, 50, &heading.normalized())
    }

    /// the most any module of [`spinning_module`] runs at over a leg
    fn module_load(leg: &Trajectory) -> f64 {
        (0..=400)
            .map(|index| {
                let time = leg.duration_s() * f64::from(index) / 400.0;
                leg.sample(time).velocity.magnitude()
                    + leg.angular_velocity_at(time).abs() * spinning_module(1.0).radius_m
            })
            .fold(0.0, f64::max)
    }

    /// Legs of 0.3 m to 7 m through up to 2.8 rad, entered at rest or driving,
    /// turning either way at up to `speed / radius`: 9.43 rad/s, which leaves
    /// nothing to drive with and takes 0.37 s to stop. Each takes at most
    /// 0.7 s longer than the leg entered without that turn, ends at its
    /// heading and, from rest, keeps every sample within the module speed.
    #[test]
    fn a_leg_entered_spinning_slows_the_spin_and_drives_on() {
        let module = spinning_module(25.6);
        let fastest = module.speed_mps / module.radius_m;
        let leg = |length: f64, entry: f64, spin: f64, turn: f64| {
            let points = [[1.0, 4.0], [1.0 + length, 4.0]];
            spinning_leg(&points, (entry, 0.0), spin, 25.6, &[(1.0, turn, None)])
        };
        for length in [0.3, 1.0, 4.0, 7.0] {
            for entry in [0.0, 2.0, 3.5] {
                for turn in [0.3, 1.57, 2.8] {
                    let still = leg(length, entry, 0.0, turn).duration_s();
                    for share in [-1.0, -0.95, -0.5, -0.1, 0.1, 0.5, 0.95, 1.0] {
                        let spinning = leg(length, entry, share * fastest, turn);
                        let duration = spinning.duration_s();
                        let case =
                            format!("{length} m at {entry} m/s, {share} of the rate, {turn} rad");
                        assert!(
                            duration < still + 0.7,
                            "{case}: {duration} s against {still} s"
                        );
                        let end = spinning.sample(duration).target_heading_rad;
                        assert!(wrap_pi(end - turn).abs() < 1e-9, "{case}: ends at {end}");
                        if entry == 0.0 {
                            let load = module_load(&spinning);
                            assert!(load <= module.speed_mps * 1.002, "{case}: {load} m/s");
                        }
                    }
                }
            }
        }
    }

    /// A leg entered spinning that turns to several targets keeps each turn
    /// within the module speed and within its own target's rate cap, whether
    /// or not a turn ends the leg, on a bend, and into a leg that follows.
    /// Each takes at most 0.7 s longer than the leg entered without the spin,
    /// or 1.3 s where the turn accelerates at 12 rad/s^2 and the spin takes up
    /// to 0.78 s to stop, and passes every target at its heading.
    #[test]
    fn a_leg_entered_spinning_keeps_the_caps_of_every_target() {
        let straight = [[1.0, 4.0], [7.0, 4.0]];
        let bend = [[1.0, 4.0], [4.0, 5.5], [7.0, 4.0]];
        let targets: [&[(f64, f64, Option<f64>)]; 5] = [
            &[(0.5, 1.57, None), (1.0, -1.57, None)],
            &[(0.5, -2.15, Some(3.2)), (1.0, 1.15, None)],
            &[(0.5, 0.3, None), (1.0, -2.8, Some(5.0))],
            &[(0.3, 1.0, None), (0.6, 2.5, None), (1.0, 0.0, None)],
            &[(0.7, 1.57, None)],
        ];
        let legs = [(&straight[..], 0.0), (&bend[..], 0.0), (&bend[..], 2.0)];
        // the turn acceleration, the most time the spin costs and the time it
        // has stopped by
        let turns = [(25.6, 0.7, 0.45), (12.0, 1.3, 1.0)];
        for ((points, exit), (alpha, lost, stopped)) in legs
            .into_iter()
            .flat_map(|leg| turns.map(|turn| (leg, turn)))
        {
            for targets in targets {
                let still = spinning_leg(points, (0.0, exit), 0.0, alpha, targets).duration_s();
                for spin in [-9.4, -7.0, -3.0, 3.0, 7.0, 9.4] {
                    let leg = spinning_leg(points, (0.0, exit), spin, alpha, targets);
                    let case = format!(
                        "{spin} rad/s at {alpha} rad/s^2 to {targets:?} on {} points to {exit} m/s",
                        points.len()
                    );
                    let duration = leg.duration_s();
                    assert!(
                        duration < still + lost,
                        "{case}: {duration} s against {still} s"
                    );
                    let load = module_load(&leg);
                    assert!(load <= 4.0 * 1.002, "{case}: {load} m/s");
                    let mut from = stopped;
                    for &(at_fraction, angle, cap) in targets {
                        let at = leg.time_at_distance_fraction(at_fraction);
                        let heading = leg.sample(at).target_heading_rad;
                        assert!(
                            wrap_pi(heading - angle).abs() < 0.02,
                            "{case}: {heading} rad"
                        );
                        for index in 0..=100 {
                            let time = from + (at - from) * f64::from(index) / 100.0;
                            let rate = leg.angular_velocity_at(time).abs();
                            assert!(
                                rate <= cap.unwrap_or(f64::INFINITY) * 1.002,
                                "{case}: {rate} rad/s at {time} s"
                            );
                        }
                        from = at;
                    }
                }
            }
        }
    }

    /// Under the full 4 rad/s^2 a spin of 5 rad/s stops 3.125 rad on, within
    /// half a turn, and a turn that slows less while the robot drives faster
    /// stops past it. The leg takes the side with the least time, as it does
    /// for a spin of 5.02 rad/s, which stops past half a turn either way. The
    /// other side unwinds a revolution and takes 3.8 s.
    #[test]
    fn a_spin_stopping_near_half_a_turn_takes_the_faster_side() {
        let points = [[1.0, 4.0], [1.5, 4.0]];
        for spin in [5.0, 5.02] {
            for sign in [1.0, -1.0] {
                let target = [(1.0, sign * -2.9, None)];
                let leg = spinning_leg(&points, (1.0, 0.0), sign * spin, 4.0, &target);
                let duration = leg.duration_s();
                assert!(duration < 1.4, "{} rad/s: {duration} s", sign * spin);
            }
        }
    }

    /// A spin that takes half a turn or more to stop, 3.15 to 3.7 rad at 12
    /// rad/s^2, ends where it stops and turns on from there the shorter way,
    /// for less than 1.8 rad more on the way to 1.57 rad. A turn back to the
    /// heading it was entered at would add a whole revolution.
    #[test]
    fn a_spin_stopping_past_half_a_turn_does_not_turn_back() {
        let points = [[1.0, 4.0], [5.0, 4.0]];
        for spin in [8.7_f64, 9.0, 9.4] {
            let leg = spinning_leg(&points, (0.0, 0.0), spin, 12.0, &[(1.0, 1.57, None)]);
            let step = leg.duration_s() / 2000.0;
            let turned: f64 = (0..2000)
                .map(|index| {
                    leg.angular_velocity_at((f64::from(index) + 0.5) * step)
                        .abs()
                        * step
                })
                .sum();
            let stop = spin * spin / 24.0;
            assert!(
                turned < stop + 1.8 + 0.6,
                "{spin} rad/s: turned {turned} rad, the spin alone {stop}"
            );
            assert!(
                leg.duration_s() < 2.2,
                "{spin} rad/s: {} s",
                leg.duration_s()
            );
            assert!(module_load(&leg) <= 4.0 * 1.002);
        }
    }

    /// With a turn acceleration curve that falls from 14.7 rad/s^2 at rest
    /// to 2 rad/s^2 at 3 m/s, each turning stretch's angular acceleration
    /// stays within what the curve gives at the speed the robot drives at
    /// every instant, where the same leg without the curve turns at 14.7
    /// rad/s^2 at speed; the module speed still holds and the leg takes no
    /// less time.
    #[test]
    fn a_turn_keeps_within_the_angular_acceleration_the_drive_reaches_at_speed() {
        let curve =
            crate::rotation::TurnAcceleration::new(&[[0.0, 14.7], [1.5, 8.0], [3.0, 2.0]]).unwrap();
        let without = crate::rotation::ModuleSpeed {
            speed_mps: 3.2,
            radius_m: 0.38,
            turn_acceleration: None,
        };
        let with = crate::rotation::ModuleSpeed {
            turn_acceleration: Some(curve),
            ..without
        };
        let worst = |trajectory: &Trajectory| {
            let dt = trajectory.duration_s() / 4000.0;
            (1..4000)
                .map(|index| {
                    let time = index as f64 * dt;
                    let alpha = (trajectory.angular_velocity_at(time + dt)
                        - trajectory.angular_velocity_at(time - dt))
                    .abs()
                        / (2.0 * dt);
                    alpha / curve.at(trajectory.sample(time).velocity.magnitude())
                })
                .fold(0.0, f64::max)
        };
        let mut exceeded = false;
        for length in [2.0, 4.0, 8.0] {
            let plain = quarter_turn_leg(length, Some(without));
            let falling = quarter_turn_leg(length, Some(with));
            exceeded |= worst(&plain) > 1.05;
            assert!(
                worst(&falling) <= 1.0 + 1e-3,
                "{length} m: {}",
                worst(&falling)
            );
            assert!(
                falling.duration_s() >= plain.duration_s() - 1e-5,
                "{length} m: {} s against {} s",
                falling.duration_s(),
                plain.duration_s()
            );
            let dt = falling.duration_s() / 4000.0;
            for index in 0..=4000 {
                let time = index as f64 * dt;
                let load = falling.sample(time).velocity.magnitude()
                    + falling.angular_velocity_at(time).abs() * with.radius_m;
                assert!(
                    load <= with.speed_mps * (1.0 + 1e-6),
                    "{length} m: {load} m/s"
                );
            }
        }
        assert!(exceeded, "the legs without the curve turn harder at speed");
    }

    /// Facing its travel around a curve, a swerve chassis turns at
    /// `v |kappa|`, so its fastest module runs at `v (1 + |kappa| r)`: with
    /// a module speed the leg's ceilings keep that within the module, and
    /// the leg slows through the curve where without one it would not.
    #[test]
    fn a_travel_facing_leg_shares_the_module_speed_through_a_curve() {
        let spline = Spline::fit_catmull_rom(&[
            Point2d::new(1.0, 1.0),
            Point2d::new(3.0, 1.2),
            Point2d::new(4.0, 2.5),
            Point2d::new(4.2, 4.5),
        ])
        .unwrap();
        let module = crate::rotation::ModuleSpeed {
            speed_mps: 4.0,
            radius_m: 0.38,
            turn_acceleration: None,
        };
        let constraints = TrajectoryConstraints {
            max_velocity_mps: 4.0,
            max_acceleration_mps2: 8.0,
            max_centripetal_mps2: 30.0,
            ..simple_constraints()
        };
        let alone = Trajectory::build(&spline, constraints, 50, &HeadingSpec::face_travel(0.0));
        let mut heading = HeadingSpec::face_travel(0.0);
        heading.module_speed = Some(module);
        let shared = Trajectory::build(&spline, constraints, 50, &heading);
        assert!(shared.duration_s() > alone.duration_s() + 1e-3);
        let load = |trajectory: &Trajectory, t: f64| {
            trajectory.sample(t).velocity.magnitude()
                + trajectory.angular_velocity_at(t).abs() * module.radius_m
        };
        let peak = |trajectory: &Trajectory| {
            (0..=4000)
                .map(|i| load(trajectory, trajectory.duration_s() * i as f64 / 4000.0))
                .fold(0.0, f64::max)
        };
        assert!(peak(&alone) > module.speed_mps * 1.05, "{}", peak(&alone));
        assert!(
            peak(&shared) <= module.speed_mps * 1.01,
            "{}",
            peak(&shared)
        );
    }

    /// A path that doubles back can put a sample on its tip, where the
    /// curvature is about two million per meter over a micrometer of path.
    /// The heading turns by half a turn at the tip and no more, so the
    /// stretches on either side of it keep a speed that covers them.
    #[test]
    fn a_travel_facing_leg_does_not_crawl_where_its_path_doubles_back() {
        // (-(u - 0.5)^2, (u - 0.5)^3 + 0.001 (u - 0.5)) over u in 0..=1
        let ends = [Point2d::new(-0.25, -0.1255), Point2d::new(-0.25, 0.1255)];
        let tangents = [
            Some(crate::spline::Vector2d::new(1.0, 0.751)),
            Some(crate::spline::Vector2d::new(-1.0, 0.751)),
        ];
        let spline = Spline::fit_with_tangents(&ends, &tangents, &[]).unwrap();
        let constraints = TrajectoryConstraints {
            max_velocity_mps: 4.5,
            max_acceleration_mps2: 8.0,
            ..simple_constraints()
        };
        let mut heading = HeadingSpec::face_travel(0.644);
        heading.module_speed = Some(crate::rotation::ModuleSpeed {
            speed_mps: 5.0,
            radius_m: 0.46,
            turn_acceleration: None,
        });
        let plan = Trajectory::build(&spline, constraints, 50, &heading);
        assert!(
            sample_spline(&spline, Sampling::from(50))
                .iter()
                .any(|sample| sample.curvature.abs() > 1e6),
            "a sample on the tip"
        );
        assert!(plan.duration_s() < 3.0, "{} s", plan.duration_s());
    }

    #[test]
    fn angular_acceleration_preserves_an_already_feasible_translation_timeline() {
        let spline =
            Spline::fit_catmull_rom(&[Point2d::new(0.0, 0.0), Point2d::new(1.0, 0.0)]).unwrap();
        let constraints = TrajectoryConstraints {
            max_acceleration_mps2: 1.0,
            ..TrajectoryConstraints::defaults()
        };
        let mut heading = HeadingSpec::hold(0.0).with_max_angular_velocity(5.0);
        heading.keyframes.push(crate::rotation::RotationKeyframe {
            at_fraction: 1.0,
            angle_rad: 1.0,
            max_turn_rate_rad_s: None,
            max_turn_acceleration_rad_s2: None,
        });
        let legacy = Trajectory::build(&spline, constraints, 50, &heading);
        heading.max_angular_acceleration_rad_s2 = 6.0 / 1.9_f64.powi(2);
        let bounded = Trajectory::build(&spline, constraints, 50, &heading);
        assert_eq!(
            legacy.duration_s().to_bits(),
            bounded.duration_s().to_bits()
        );
        for (a, b) in legacy.samples.iter().zip(&bounded.samples) {
            assert_eq!(a.time_s.to_bits(), b.time_s.to_bits());
            assert_eq!(a.velocity, b.velocity);
        }
        assert_bounded_angular_motion(&bounded, 5.0, heading.max_angular_acceleration_rad_s2);
    }

    /// `tests/fixtures/api/fractionBasis.json`: every binding and the editor
    /// place each fraction of a sampled path at the same point.
    #[test]
    fn fractions_of_a_sampled_path_land_on_the_shared_points() {
        let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../tests/fixtures/api/fractionBasis.json");
        let fixture: serde_json::Value =
            serde_json::from_str(&std::fs::read_to_string(&path).unwrap()).unwrap();
        let tolerance = fixture["toleranceM"].as_f64().unwrap();
        for polyline in fixture["polylines"].as_array().unwrap() {
            let states: Vec<[f64; 6]> = polyline["samples"]
                .as_array()
                .unwrap()
                .iter()
                .map(|sample| {
                    let n = |i: usize| sample[i].as_f64().unwrap();
                    [n(0), n(1), n(2), 0.0, 0.0, 0.0]
                })
                .collect();
            let plan = Trajectory::from_recorded(&states, 5.0).unwrap();
            for case in polyline["cases"].as_array().unwrap() {
                let fraction = case["fraction"].as_f64().unwrap();
                let at = plan
                    .sample(plan.time_at_distance_fraction(fraction))
                    .position;
                let expected = Point2d::new(
                    case["point"][0].as_f64().unwrap(),
                    case["point"][1].as_f64().unwrap(),
                );
                assert!(
                    crate::geometry::distance(at, expected) <= tolerance,
                    "{} at {fraction}: ({}, {}) is not ({}, {})",
                    polyline["name"],
                    at.x_m,
                    at.y_m,
                    expected.x_m,
                    expected.y_m
                );
            }
        }
    }

    /// A 2 m leg turning 3 rad at 1.5 rad/s and 4 rad/s^2 needs 2.375 s for
    /// its turn, cruising at the rate cap, longer than the 1.63 s its drive
    /// takes. A cap at the leg's length over the turn time leaves the ramps
    /// at both ends below it and takes longer; the leg takes the turn's
    /// time, and its heading arrives with it. On a mecanum drive (strafe
    /// efficiency 0.7, turn radius 0.5 m) the wheels slow the leg further,
    /// and it takes no longer than the cap at length over turn time gives
    /// it.
    #[test]
    fn a_turn_longer_than_its_leg_takes_no_longer_than_the_turn() {
        let spline =
            Spline::fit_catmull_rom(&[Point2d::new(0.0, 0.0), Point2d::new(2.0, 0.0)]).unwrap();
        let mut heading = HeadingSpec::hold(0.0)
            .with_max_angular_velocity(1.5)
            .with_max_angular_acceleration(4.0);
        heading.keyframes.push(crate::rotation::RotationKeyframe {
            at_fraction: 1.0,
            angle_rad: 3.0,
            max_turn_rate_rad_s: None,
            max_turn_acceleration_rad_s2: None,
        });
        let heading = heading.normalized();
        let swerve = TrajectoryConstraints {
            max_velocity_mps: 4.0,
            max_acceleration_mps2: 3.0,
            max_centripetal_mps2: 6.0,
            start_velocity_mps: 0.0,
            end_velocity_mps: 0.0,
            max_steer_rate_radps: 0.0,
            mecanum: None,
            drive: None,
        };
        let drive = Trajectory::build(&spline, swerve, 50, &HeadingSpec::hold(0.0));
        let turn = AngularProfile::required_duration(&heading);
        assert!(
            drive.duration_s() < turn - 0.5,
            "the turn outlasts the drive"
        );
        let trajectory = Trajectory::build(&spline, swerve, 50, &heading);
        assert!(
            trajectory.has_bounded_heading(),
            "the turn keeps its profile"
        );
        assert!(
            trajectory.duration_s() >= turn,
            "the leg leaves the turn its time: {} s against {turn} s",
            trajectory.duration_s()
        );
        assert!(
            trajectory.duration_s() <= turn + 1e-4,
            "the leg takes no longer than its turn: {} s against {turn} s",
            trajectory.duration_s()
        );
        let end = trajectory.sample(trajectory.duration_s());
        assert!((end.target_heading_rad - 3.0).abs() < 1e-9);
        assert!((end.position.x_m - 2.0).abs() < 1e-9);

        let mecanum = TrajectoryConstraints {
            mecanum: Some(MecanumLimits {
                strafe_efficiency: 0.7,
                turn_radius_m: 0.5,
                reactive_heading: false,
                margin: 0.0,
            }),
            ..swerve
        };
        LENGTH_OVER_TURN_ONLY.with(|only| only.set(true));
        let length_over_turn = Trajectory::build(&spline, mecanum, 50, &heading);
        LENGTH_OVER_TURN_ONLY.with(|only| only.set(false));
        let trajectory = Trajectory::build(&spline, mecanum, 50, &heading);
        assert!(trajectory.has_bounded_heading());
        assert!(
            trajectory.duration_s() >= turn
                && trajectory.duration_s() <= length_over_turn.duration_s(),
            "a mecanum leg takes its turn's time and no longer than the cap at \
             length over turn time gives it: {} s against {} s",
            trajectory.duration_s(),
            length_over_turn.duration_s()
        );
        let end = trajectory.sample(trajectory.duration_s());
        assert!((end.target_heading_rad - 3.0).abs() < 1e-9);
    }

    /// Turn-limited legs over straight, curved and long paths, from rest
    /// and at speed, starting turned or already turning, on swerve and on a
    /// mecanum drive: none takes longer than the cap at its length over the
    /// turn time gives it, none loses its bounded heading profile, and at
    /// every sampled time its turn rate and angular acceleration keep to
    /// their limits and the heading ends on its target.
    #[test]
    fn turn_limited_legs_are_never_slower_than_at_length_over_turn_time() {
        use crate::rotation::RotationKeyframe;
        let paths: [&[(f64, f64)]; 3] = [
            &[(0.0, 0.0), (2.0, 0.0)],
            &[(0.0, 0.0), (1.0, 0.8), (2.5, 0.2)],
            &[(0.0, 0.0), (6.0, 1.0)],
        ];
        let mut capped = 0;
        for points in paths {
            let points: Vec<Point2d> = points.iter().map(|&(x, y)| Point2d::new(x, y)).collect();
            let spline = Spline::fit_catmull_rom(&points).unwrap();
            for turn in [0.2, 3.0, -3.1] {
                for (rate, acceleration) in [(0.7, 40.0), (2.0, 4.0), (8.0, 0.3)] {
                    for linear in [0.5, 3.0] {
                        for (from, to) in [(0.0, 0.0), (2.0, 2.0)] {
                            for spinning in [0.0, -2.5] {
                                for mecanum in [false, true] {
                                    for turned in [false, true] {
                                        let mut heading = HeadingSpec::hold(0.0)
                                            .with_max_angular_velocity(rate)
                                            .with_max_angular_acceleration(acceleration);
                                        heading.initial_angular_velocity_rad_s = spinning;
                                        if turned {
                                            heading.keyframes.push(RotationKeyframe {
                                                at_fraction: 0.0,
                                                angle_rad: 0.5,
                                                max_turn_rate_rad_s: None,
                                                max_turn_acceleration_rad_s2: None,
                                            });
                                        }
                                        let key_cap = (rate > 5.0).then_some(3.0);
                                        heading.keyframes.push(RotationKeyframe {
                                            at_fraction: 1.0,
                                            angle_rad: turn,
                                            max_turn_rate_rad_s: key_cap,
                                            max_turn_acceleration_rad_s2: None,
                                        });
                                        let heading = heading.normalized();
                                        let constraints = TrajectoryConstraints {
                                            max_velocity_mps: 4.0,
                                            max_acceleration_mps2: linear,
                                            max_centripetal_mps2: 6.0,
                                            start_velocity_mps: from,
                                            end_velocity_mps: to,
                                            max_steer_rate_radps: 0.0,
                                            mecanum: mecanum.then_some(MecanumLimits {
                                                strafe_efficiency: 0.7,
                                                turn_radius_m: 0.5,
                                                reactive_heading: false,
                                                margin: 0.0,
                                            }),
                                            drive: None,
                                        };
                                        let case = format!(
                                            "turn {turn} rate {rate} acceleration {acceleration} \
                                             linear {linear} speeds {from}/{to} spinning \
                                             {spinning} mecanum {mecanum} turned {turned}"
                                        );
                                        LENGTH_OVER_TURN_ONLY.with(|only| only.set(true));
                                        let old =
                                            Trajectory::build(&spline, constraints, 50, &heading);
                                        LENGTH_OVER_TURN_ONLY.with(|only| only.set(false));
                                        let new =
                                            Trajectory::build(&spline, constraints, 50, &heading);
                                        if new.duration_s() < old.duration_s() - 1e-9 {
                                            capped += 1;
                                        }
                                        assert!(
                                            new.duration_s() <= old.duration_s() + 1e-9,
                                            "{case}: {} s against {} s",
                                            new.duration_s(),
                                            old.duration_s()
                                        );
                                        assert!(
                                            !old.has_bounded_heading() || new.has_bounded_heading(),
                                            "{case}: the heading profile is lost"
                                        );
                                        let Some(profile) = &new.angular_profile else {
                                            continue;
                                        };
                                        let limit = rate
                                            .min(key_cap.unwrap_or(f64::INFINITY))
                                            .max(spinning.abs());
                                        let end = new.duration_s();
                                        let steps = 2000;
                                        let step = end / steps as f64;
                                        let mut before = profile.at(0.0).1;
                                        for i in 1..=steps {
                                            let omega = profile.at(step * i as f64).1;
                                            assert!(
                                                omega.abs() <= limit * (1.0 + 1e-6) + 1e-9,
                                                "{case}: {omega} rad/s past {limit}"
                                            );
                                            let alpha = (omega - before) / step;
                                            assert!(
                                                alpha.abs() <= acceleration * (1.0 + 1e-6) + 1e-6,
                                                "{case}: {alpha} rad/s^2 past {acceleration}"
                                            );
                                            before = omega;
                                        }
                                        let heading_at_end = new.sample(end).target_heading_rad;
                                        assert!(
                                            wrap_pi(heading_at_end - turn).abs() < 1e-6,
                                            "{case}: ends at {heading_at_end}"
                                        );
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }
        assert!(
            capped > 100,
            "the sweep reaches the fitted cap: {capped} legs"
        );
    }

    /// A turn that must fit between 60% and 70% of a 10 m leg slows only
    /// that stretch: the leg still reaches more than the speed a whole-leg
    /// cap would allow away from it, and the turn meets its deadline at 70%
    /// of the path.
    #[test]
    fn a_keyframe_speed_cap_slows_only_the_stretch_that_needs_it() {
        let spline =
            Spline::fit_catmull_rom(&[Point2d::new(0.0, 0.0), Point2d::new(10.0, 0.0)]).unwrap();
        let mut heading = HeadingSpec::hold(0.0)
            .with_max_angular_velocity(1.5)
            .with_max_angular_acceleration(0.7);
        heading.keyframes = vec![
            crate::rotation::RotationKeyframe {
                at_fraction: 0.6,
                angle_rad: 0.0,
                max_turn_rate_rad_s: None,
                max_turn_acceleration_rad_s2: None,
            },
            crate::rotation::RotationKeyframe {
                at_fraction: 0.7,
                angle_rad: 2.5,
                max_turn_rate_rad_s: None,
                max_turn_acceleration_rad_s2: None,
            },
        ];
        let heading = heading.normalized();
        let constraints = TrajectoryConstraints {
            max_velocity_mps: 4.0,
            max_acceleration_mps2: 3.0,
            max_centripetal_mps2: 6.0,
            start_velocity_mps: 0.0,
            end_velocity_mps: 0.0,
            max_steer_rate_radps: 0.0,
            mecanum: None,
            drive: None,
        };
        let trajectory = Trajectory::build(&spline, constraints, 50, &heading);
        assert!(trajectory.duration_s() > 0.0, "the plan must stand");
        let length = trajectory.arc_length_m();
        let whole_leg_cap = length / AngularProfile::required_duration(&heading);
        let fastest = |from: f64, to: f64| {
            trajectory
                .samples
                .iter()
                .filter(|s| s.arc_length_m >= from * length && s.arc_length_m <= to * length)
                .map(|s| s.velocity.magnitude())
                .fold(0.0, f64::max)
        };
        let turning = fastest(0.6, 0.7);
        assert!(
            turning < 4.0 - 0.5,
            "the turning stretch must be slowed: {turning} m/s"
        );
        assert!(
            fastest(0.0, 0.5) > whole_leg_cap + 0.5,
            "away from the turn the leg keeps its speed: {} m/s against a whole-leg cap of \
             {whole_leg_cap} m/s",
            fastest(0.0, 0.5)
        );
        let deadline = trajectory.time_at_distance_fraction(0.7);
        assert!(wrap_pi(trajectory.heading_at(deadline) - 2.5).abs() < 1e-8);
    }

    #[test]
    fn angular_acceleration_retimes_pure_turns_and_keyframe_reversals() {
        for distance in [0.0, 0.4, 5.0] {
            let spline =
                Spline::fit_catmull_rom(&[Point2d::new(0.0, 0.0), Point2d::new(distance, 0.0)])
                    .unwrap();
            let mut heading = HeadingSpec::hold(3.0)
                .with_max_angular_velocity(1.5)
                .with_max_angular_acceleration(0.7);
            heading.keyframes = vec![
                crate::rotation::RotationKeyframe {
                    at_fraction: 0.4,
                    angle_rad: -2.5,
                    max_turn_rate_rad_s: Some(0.8),
                    max_turn_acceleration_rad_s2: None,
                },
                crate::rotation::RotationKeyframe {
                    at_fraction: 1.0,
                    angle_rad: 2.0,
                    max_turn_rate_rad_s: None,
                    max_turn_acceleration_rad_s2: None,
                },
            ];
            let trajectory =
                Trajectory::build(&spline, TrajectoryConstraints::defaults(), 50, &heading);
            assert_bounded_angular_motion(&trajectory, 1.5, 0.7);
            for keyframe in &heading.keyframes {
                let time = distance_fraction_time(&trajectory.samples, keyframe.at_fraction);
                assert!(wrap_pi(trajectory.heading_at(time) - keyframe.angle_rad).abs() < 1e-8);
                assert!(trajectory.angular_velocity_at(time).abs() < 1e-8);
            }
        }
    }

    #[test]
    fn angular_acceleration_fraction_zero_turns_before_translation() {
        let spline =
            Spline::fit_catmull_rom(&[Point2d::new(0.0, 0.0), Point2d::new(2.0, 0.0)]).unwrap();
        let mut heading = HeadingSpec::hold(0.0)
            .with_max_angular_velocity(1.0)
            .with_max_angular_acceleration(0.5);
        heading.keyframes.push(crate::rotation::RotationKeyframe {
            at_fraction: 0.0,
            angle_rad: 1.0,
            max_turn_rate_rad_s: None,
            max_turn_acceleration_rad_s2: None,
        });
        let trajectory =
            Trajectory::build(&spline, TrajectoryConstraints::defaults(), 50, &heading);
        let prefix = AngularProfile::prefix_duration(&heading);
        assert!(prefix > 0.0);
        assert_eq!(trajectory.sample(0.0).target_heading_rad, 0.0);
        assert_eq!(
            trajectory.sample(prefix * 0.5).position,
            Point2d::new(0.0, 0.0)
        );
        assert_eq!(trajectory.sample(prefix * 0.5).velocity.magnitude(), 0.0);
        assert!((trajectory.heading_at(prefix) - 1.0).abs() < 1e-9);
        assert_bounded_angular_motion(&trajectory, 1.0, 0.5);
    }

    #[test]
    fn angular_acceleration_holds_brake_nonzero_initial_rate() {
        let position = Point2d::new(1.0, 1.0);
        let spline = Spline::fit_catmull_rom(&[position, position]).unwrap();
        let mut heading = HeadingSpec::hold(0.7)
            .with_max_angular_velocity(3.0)
            .with_max_angular_acceleration(1.0);
        heading.initial_angular_velocity_rad_s = 2.0;
        let trajectory =
            Trajectory::build(&spline, TrajectoryConstraints::defaults(), 50, &heading);
        assert_eq!(trajectory.angular_velocity_at(0.0), 2.0);
        assert!((trajectory.heading_at(trajectory.duration_s()) - 0.7).abs() < 1e-9);
        assert_bounded_angular_motion(&trajectory, 3.0, 1.0);
        heading.face_travel = true;
        let trajectory =
            Trajectory::build(&spline, TrajectoryConstraints::defaults(), 50, &heading);
        assert_eq!(trajectory.angular_velocity_at(0.0), 2.0);
        assert!((trajectory.heading_at(trajectory.duration_s()) - 0.7).abs() < 1e-9);
        assert_bounded_angular_motion(&trajectory, 3.0, 1.0);
    }

    #[test]
    fn angular_acceleration_face_travel_and_crossings_are_continuous() {
        let spline = Spline::fit_catmull_rom(&[
            Point2d::new(0.0, 0.0),
            Point2d::new(2.0, 0.0),
            Point2d::new(3.0, 2.0),
        ])
        .unwrap();
        let heading = HeadingSpec::face_travel(0.0)
            .with_max_angular_velocity(2.0)
            .with_max_angular_acceleration(1.0);
        let trajectory =
            Trajectory::build(&spline, TrajectoryConstraints::defaults(), 50, &heading);
        assert_bounded_angular_motion(&trajectory, 2.0, 1.0);
        let turning_knots = trajectory
            .samples
            .iter()
            .filter(|sample| trajectory.angular_velocity_at(sample.time_s).abs() > 1e-4)
            .count();
        assert!(turning_knots > trajectory.samples.len() / 3);

        let heading = HeadingSpec::hold(0.0)
            .with_max_angular_velocity(1.0)
            .with_max_angular_acceleration(0.5);
        let mut crossing =
            Trajectory::build(&spline, TrajectoryConstraints::defaults(), 50, &heading);
        crossing
            .apply_crossing_headings(&[(25, 75, Some(0.8))], &heading)
            .unwrap();
        assert_bounded_angular_motion(&crossing, 1.0, 0.5);
        let entry = crossing.samples[crossing.spline_sample_index(25).unwrap()].time_s;
        let exit = crossing.samples[crossing.spline_sample_index(75).unwrap()].time_s;
        assert!((crossing.heading_at((entry + exit) * 0.5) - 0.8).abs() < 1e-9);
        assert!(crossing.angular_velocity_at(entry).abs() < 1e-9);
        assert!(crossing.angular_velocity_at(exit).abs() < 1e-9);
    }

    #[test]
    fn angular_acceleration_face_travel_preserves_moving_start_heading_and_rate() {
        let spline =
            Spline::fit_catmull_rom(&[Point2d::new(0.0, 0.0), Point2d::new(3.0, 0.0)]).unwrap();
        let constraints = TrajectoryConstraints {
            start_velocity_mps: 1.0,
            ..TrajectoryConstraints::defaults()
        };
        let heading = HeadingSpec::face_travel(std::f64::consts::FRAC_PI_2)
            .with_max_angular_acceleration(2.0);
        let trajectory = Trajectory::build(&spline, constraints, 50, &heading);
        assert_eq!(trajectory.heading_at(0.0), heading.start_heading_rad);
        assert_bounded_angular_motion(&trajectory, f64::INFINITY, 2.0);

        let mut heading = heading.with_max_angular_velocity(1.0);
        heading.initial_angular_velocity_rad_s = 3.0;
        let trajectory = Trajectory::build(&spline, constraints, 50, &heading);
        assert_eq!(trajectory.angular_velocity_at(0.0), 3.0);
        assert_bounded_angular_motion(&trajectory, 3.0, 2.0);
        for i in 0..100 {
            let time = i as f64 / 100.0;
            assert!((trajectory.angular_velocity_at(time) - (3.0 - 2.0 * time)).abs() < 1e-8);
        }
    }

    #[test]
    fn angular_acceleration_small_limits_keep_finite_timing_and_do_not_snap() {
        for (distance, fraction, alpha) in [(0.0, 1.0, 1e-310), (1.0, 1.1e-9, 2.0)] {
            let spline =
                Spline::fit_catmull_rom(&[Point2d::new(0.0, 0.0), Point2d::new(distance, 0.0)])
                    .unwrap();
            let mut heading = HeadingSpec::hold(0.0).with_max_angular_acceleration(alpha);
            heading.keyframes.push(crate::rotation::RotationKeyframe {
                at_fraction: fraction,
                angle_rad: 1.0,
                max_turn_rate_rad_s: None,
                max_turn_acceleration_rad_s2: None,
            });
            let trajectory =
                Trajectory::build(&spline, TrajectoryConstraints::defaults(), 50, &heading);
            assert!(trajectory.duration_s().is_finite() && trajectory.duration_s() > 0.0);
            assert_eq!(trajectory.heading_at(0.0), 0.0);
            assert!((trajectory.heading_at(trajectory.duration_s()) - 1.0).abs() < 1e-8);
            assert!(
                trajectory
                    .angular_profile
                    .as_ref()
                    .unwrap()
                    .required_scale()
                    <= 1.0 + 1e-8
            );
        }
        let position = Point2d::new(0.0, 0.0);
        let spline = Spline::fit_catmull_rom(&[position, position]).unwrap();
        let mut impossible = HeadingSpec::hold(0.0).with_max_angular_acceleration(1e-310);
        impossible.initial_angular_velocity_rad_s = 1.0;
        let trajectory =
            Trajectory::build(&spline, TrajectoryConstraints::defaults(), 50, &impossible);
        assert_eq!(trajectory.duration_s(), 0.0);
        assert_eq!(trajectory.heading_at(0.0), 0.0);
        assert!(trajectory
            .samples
            .iter()
            .all(|sample| sample.time_s.is_finite()));
    }

    #[test]
    fn angular_acceleration_rejects_missing_translation_time_for_authored_turns() {
        let spline =
            Spline::fit_catmull_rom(&[Point2d::new(0.0, 0.0), Point2d::new(0.05, 0.0)]).unwrap();
        let constraints = TrajectoryConstraints {
            max_velocity_mps: 0.0,
            ..TrajectoryConstraints::defaults()
        };
        for fraction in [0.0, 1.0] {
            let mut heading = HeadingSpec::hold(0.0).with_max_angular_acceleration(2.0);
            heading.keyframes.push(crate::rotation::RotationKeyframe {
                at_fraction: fraction,
                angle_rad: 1.0,
                max_turn_rate_rad_s: None,
                max_turn_acceleration_rad_s2: None,
            });
            let trajectory = Trajectory::build(&spline, constraints, 50, &heading);
            assert!(!trajectory.has_bounded_heading());
            assert_eq!(trajectory.duration_s(), 0.0);
            assert_eq!(trajectory.heading_at(0.0), 0.0);
        }
    }

    /// A 3 m leg that holds 0 rad and turns to 3 rad at 0.5 rad/s^2 builds
    /// when the last command left a starting rate of a few nanoradians per
    /// second. The turn needs at least the 4.899 s it takes from rest, and the
    /// leg takes what it takes from rest: the same bits at 1e-9 rad/s or
    /// less, within 1e-4 of them at 1e-8 rad/s.
    #[test]
    fn a_long_turn_from_a_tiny_starting_rate_builds_its_leg() {
        let spline =
            Spline::fit_catmull_rom(&[Point2d::new(0.0, 0.0), Point2d::new(3.0, 0.0)]).unwrap();
        let leg = |initial: f64| {
            let mut heading = HeadingSpec::hold(0.0).with_max_angular_acceleration(0.5);
            heading.initial_angular_velocity_rad_s = initial;
            heading.keyframes.push(crate::rotation::RotationKeyframe {
                at_fraction: 1.0,
                angle_rad: 3.0,
                max_turn_rate_rad_s: None,
                max_turn_acceleration_rad_s2: None,
            });
            Trajectory::build(&spline, simple_constraints(), 50, &heading)
        };
        let from_rest = leg(0.0).duration_s();
        assert!(from_rest >= 2.0 * 6.0_f64.sqrt() - 1e-9, "{from_rest} s");
        for initial in [1e-9, -1e-9, 1e-8, -1e-8] {
            let trajectory = leg(initial);
            assert!(trajectory.has_bounded_heading(), "{initial} rad/s");
            let duration = trajectory.duration_s();
            if initial.abs() <= 1e-9 {
                assert_eq!(duration.to_bits(), from_rest.to_bits(), "{initial} rad/s");
            } else {
                assert!(
                    (duration - from_rest).abs() <= 1e-4 * from_rest,
                    "{initial} rad/s: {duration} s against {from_rest} s"
                );
            }
            assert!((trajectory.heading_at(duration) - 3.0).abs() < 1e-9);
        }
    }

    #[test]
    fn angular_acceleration_moving_start_excursion_does_not_grow_with_route_duration() {
        let mut heading = HeadingSpec::hold(0.0)
            .with_max_angular_velocity(3.0)
            .with_max_angular_acceleration(2.0);
        heading.initial_angular_velocity_rad_s = 2.0;
        let duration = AngularProfile::required_duration(&heading);
        let short = AngularProfile::authored(&heading, duration);
        let long = AngularProfile::authored(&heading, duration * 100.0);
        for step in 0..1000 {
            let time = step as f64 * duration / 100.0;
            assert!((short.at(time).0 - long.at(time).0).abs() < 1e-9);
            assert!((short.at(time).1 - long.at(time).1).abs() < 1e-9);
        }
    }

    #[test]
    fn crossing_turns_preserve_feasible_carry_at_different_sample_densities() {
        let spline =
            Spline::fit_catmull_rom(&[Point2d::new(0.0, 0.0), Point2d::new(10.0, 0.0)]).unwrap();
        let constraints = TrajectoryConstraints {
            max_velocity_mps: 1.0,
            start_velocity_mps: 1.0,
            end_velocity_mps: 1.0,
            ..TrajectoryConstraints::defaults()
        };
        let heading = HeadingSpec::hold(0.0)
            .with_max_angular_velocity(1.0)
            .with_max_angular_acceleration(1.0);
        for density in [20, 40, 100, 200] {
            let mut crossing = Trajectory::build(&spline, constraints, density, &heading);
            let duration = crossing.duration_s();
            crossing
                .apply_crossing_headings(&[(density / 4, 3 * density / 4, Some(0.8))], &heading)
                .expect("a smooth 0.8 rad approach fits in 2.5 seconds");
            assert!((crossing.duration_s() - duration).abs() < 1e-9);
            assert!((duration - 10.0).abs() < 1e-9);
            assert_bounded_angular_motion(&crossing, 1.0, 1.0);
            assert!((crossing.sample(0.0).velocity.magnitude() - 1.0).abs() < 1e-9);
            assert!((crossing.sample(duration).velocity.magnitude() - 1.0).abs() < 1e-9);
            for i in 0..=100 {
                let time = 2.5 + 5.0 * i as f64 / 100.0;
                assert!((crossing.heading_at(time) - 0.8).abs() < 1e-9);
                assert!(crossing.angular_velocity_at(time).abs() < 1e-9);
            }
        }
    }

    #[test]
    fn crossing_turns_preserve_heading_events_wraps_and_prefix_timing() {
        use crate::rotation::RotationKeyframe;

        let spline =
            Spline::fit_catmull_rom(&[Point2d::new(0.0, 0.0), Point2d::new(20.0, 0.0)]).unwrap();
        for prefix in [false, true] {
            let mut heading = HeadingSpec::hold(2.9)
                .with_max_angular_velocity(2.0)
                .with_max_angular_acceleration(3.0);
            if prefix {
                heading.keyframes.push(RotationKeyframe {
                    at_fraction: 0.0,
                    angle_rad: 2.5,
                    max_turn_rate_rad_s: None,
                    max_turn_acceleration_rad_s2: None,
                });
            }
            for (at_fraction, angle_rad) in [(0.15, 3.0), (0.55, -2.8), (0.95, -2.0)] {
                heading.keyframes.push(RotationKeyframe {
                    at_fraction,
                    angle_rad,
                    max_turn_rate_rad_s: None,
                    max_turn_acceleration_rad_s2: None,
                });
            }
            let mut crossing = Trajectory::build(
                &spline,
                TrajectoryConstraints {
                    max_velocity_mps: 1.0,
                    ..TrajectoryConstraints::defaults()
                },
                200,
                &heading,
            );
            let duration = crossing.duration_s();
            let events: Vec<_> = crossing
                .angular_profile
                .as_ref()
                .unwrap()
                .spans
                .iter()
                .map(|span| span.start_s + span.duration_s)
                .collect();
            let windows = [(50, 80, None), (130, 160, Some(-2.6))];
            let original = crossing.clone();
            let mut held = crossing.clone();
            held.angular_profile = None;
            held.apply_crossing_headings(&windows, &heading).unwrap();
            crossing
                .apply_crossing_headings(&windows, &heading)
                .unwrap();
            assert!((crossing.duration_s() - duration).abs() < 1e-9);
            assert_bounded_angular_motion(&crossing, 2.0, 3.0);
            let replaced_start = held.samples[held.spline_sample_index(80).unwrap()].time_s;
            let replaced_end = held.samples[held.spline_sample_index(130).unwrap()].time_s;
            for time in events {
                if time > replaced_start && time < replaced_end {
                    continue;
                }
                assert!(wrap_pi(crossing.heading_at(time) - held.heading_at(time)).abs() < 1e-9);
                // a turn's ends keep rest, and the stretches of a turn that
                // cruises at its cap keep their rate where they meet
                assert!(
                    (crossing.angular_velocity_at(time) - original.angular_velocity_at(time)).abs()
                        < 1e-9
                );
            }
            for (entry, exit, _) in windows {
                let entry = crossing.samples[crossing.spline_sample_index(entry).unwrap()].time_s;
                let exit = crossing.samples[crossing.spline_sample_index(exit).unwrap()].time_s;
                for i in 0..=100 {
                    let time = entry + (exit - entry) * i as f64 / 100.0;
                    assert!(
                        wrap_pi(crossing.heading_at(time) - held.heading_at(entry)).abs() < 1e-9
                    );
                    assert!(crossing.angular_velocity_at(time).abs() < 1e-9);
                }
            }
            assert!(wrap_pi(crossing.heading_at(duration) + 2.0).abs() < 1e-9);
        }
    }

    /// A 20 m line driven at 1 m/s from heading 0 with rotation targets as
    /// `(fraction, heading)` pairs, under a 2 rad/s turn rate and, when
    /// `bounded`, a 3 rad/s^2 angular acceleration.
    fn line_with_rotation_targets(
        targets: &[(f64, f64)],
        bounded: bool,
    ) -> (Trajectory, HeadingSpec) {
        use crate::rotation::RotationKeyframe;

        let spline =
            Spline::fit_catmull_rom(&[Point2d::new(0.0, 0.0), Point2d::new(20.0, 0.0)]).unwrap();
        let mut heading = HeadingSpec::hold(0.0).with_max_angular_velocity(2.0);
        if bounded {
            heading = heading.with_max_angular_acceleration(3.0);
        }
        for &(at_fraction, angle_rad) in targets {
            heading.keyframes.push(RotationKeyframe {
                at_fraction,
                angle_rad,
                max_turn_rate_rad_s: None,
                max_turn_acceleration_rad_s2: None,
            });
        }
        let constraints = TrajectoryConstraints {
            max_velocity_mps: 1.0,
            ..TrajectoryConstraints::defaults()
        };
        (
            Trajectory::build(&spline, constraints, 200, &heading),
            heading,
        )
    }

    /// The times a window of spline samples starts and ends at.
    fn window_times(route: &Trajectory, entry: usize, exit: usize) -> (f64, f64) {
        (
            route.samples[route.spline_sample_index(entry).unwrap()].time_s,
            route.samples[route.spline_sample_index(exit).unwrap()].time_s,
        )
    }

    fn assert_holds(route: &Trajectory, entry_s: f64, exit_s: f64) -> f64 {
        let held = route.heading_at(entry_s);
        for i in 0..=100 {
            let time = entry_s + (exit_s - entry_s) * f64::from(i) / 100.0;
            assert!(wrap_pi(route.heading_at(time) - held).abs() < 1e-9);
        }
        held
    }

    /// A rotation target due after a crossing window that names no heading
    /// is reached at its fraction of the path. The window from 30% to 50% of
    /// the line holds one heading, and the turn toward the -1.5 rad target at
    /// 75% is made before and after it in proportion to the 6 s and 5 s
    /// there, in the route's own time.
    #[test]
    fn a_rotation_target_past_a_crossing_window_is_reached_at_its_fraction() {
        for bounded in [false, true] {
            let (mut route, heading) = line_with_rotation_targets(&[(0.75, -1.5)], bounded);
            let duration = route.duration_s();
            route
                .apply_crossing_headings(&[(60, 100, None)], &heading)
                .unwrap();
            assert!((route.duration_s() - duration).abs() < 1e-9);
            let due = route.time_at_distance_fraction(0.75);
            for i in 0..=100 {
                let time = due + (duration - due) * f64::from(i) / 100.0;
                assert!(
                    wrap_pi(route.heading_at(time) + 1.5).abs() < 1e-6,
                    "bounded {bounded}: {} rad at {time} s, due at {due} s",
                    route.heading_at(time)
                );
            }
            let (entry_s, exit_s) = window_times(&route, 60, 100);
            let held = assert_holds(&route, entry_s, exit_s);
            let share = -1.5 * entry_s / (entry_s + due - exit_s);
            assert!(
                (held - share).abs() < 0.1,
                "bounded {bounded}: holds {held} rad, the turn's share is {share} rad"
            );
            if bounded {
                assert_bounded_angular_motion(&route, 2.0, 3.0);
            }
        }
    }

    /// A rotation target due inside a crossing window that names no heading
    /// is reached before the window's entry and held across it, and the turn
    /// toward the next target is made after the exit.
    #[test]
    fn a_rotation_target_inside_a_crossing_window_is_reached_before_its_entry() {
        for bounded in [false, true] {
            let (mut route, heading) =
                line_with_rotation_targets(&[(0.4, -1.5), (0.9, 0.5)], bounded);
            let duration = route.duration_s();
            route
                .apply_crossing_headings(&[(60, 100, None)], &heading)
                .unwrap();
            assert!((route.duration_s() - duration).abs() < 1e-9);
            let (entry_s, exit_s) = window_times(&route, 60, 100);
            let held = assert_holds(&route, entry_s, exit_s);
            assert!(
                wrap_pi(held + 1.5).abs() < 1e-6,
                "bounded {bounded}: holds {held} rad"
            );
            let due = route.time_at_distance_fraction(0.9);
            assert!(wrap_pi(route.heading_at(due) - 0.5).abs() < 1e-6);
            assert!(wrap_pi(route.heading_at(duration) - 0.5).abs() < 1e-6);
            if bounded {
                assert_bounded_angular_motion(&route, 2.0, 3.0);
            }
        }
    }

    /// The heading and turn rate stay put from `entry_s` to `exit_s`, read
    /// from the plan's profile and from its samples.
    fn assert_still(route: &Trajectory, entry_s: f64, exit_s: f64, held: f64, label: &str) {
        for i in 0..=200 {
            let time = entry_s + (exit_s - entry_s) * f64::from(i) / 200.0;
            let drift = wrap_pi(route.heading_at(time) - held).abs();
            assert!(drift < 1e-9, "{label}: {drift} rad off at {time} s");
            let sampled = wrap_pi(route.sample(time).target_heading_rad - held).abs();
            assert!(
                sampled < 1e-9,
                "{label}: sample {sampled} rad off at {time} s"
            );
        }
    }

    /// A crossing window that names no heading holds one heading wherever
    /// the rotation targets fall against it. A target due exactly at the
    /// exit, alone or after one inside the window, is reached before the
    /// entry like a target inside; a target due exactly at the entry is the
    /// heading held; of two targets inside, the later is held. The window
    /// runs from 30% to 50% of the line.
    #[test]
    fn a_crossing_window_holds_one_heading_with_rotation_targets_at_its_edges() {
        // name, rotation targets as (fraction, heading), heading held
        type Case = (&'static str, &'static [(f64, f64)], f64);
        let cases: [Case; 5] = [
            ("inside and at the exit", &[(0.4, -0.1), (0.5, 0.0)], 0.0),
            ("at the exit", &[(0.5, -1.0)], -1.0),
            ("at the entry", &[(0.3, -1.0), (0.8, 0.5)], -1.0),
            (
                "at the entry and the exit",
                &[(0.3, -1.0), (0.5, 0.5)],
                -1.0,
            ),
            (
                "two inside",
                &[(0.35, -0.5), (0.45, -1.0), (0.9, 0.2)],
                -1.0,
            ),
        ];
        for (name, targets, held) in cases {
            for bounded in [false, true] {
                let label = format!("{name}, bounded {bounded}");
                let (mut route, heading) = line_with_rotation_targets(targets, bounded);
                let duration = route.duration_s();
                route
                    .apply_crossing_headings(&[(60, 100, None)], &heading)
                    .unwrap_or_else(|| panic!("{label}: no plan"));
                assert!((route.duration_s() - duration).abs() < 1e-9, "{label}");
                let (entry_s, exit_s) = window_times(&route, 60, 100);
                assert_still(&route, entry_s, exit_s, held, &label);
                let &(_, last) = targets.last().unwrap();
                assert!(
                    wrap_pi(route.heading_at(duration) - last).abs() < 1e-6,
                    "{label}: ends at {} rad",
                    route.heading_at(duration)
                );
                for &(fraction, angle) in targets {
                    let due = route.time_at_distance_fraction(fraction);
                    if due >= exit_s + 1e-6 {
                        assert!(
                            wrap_pi(route.heading_at(due) - angle).abs() < 1e-6,
                            "{label}: {} rad at {fraction}",
                            route.heading_at(due)
                        );
                    }
                }
                if bounded {
                    assert_bounded_angular_motion(&route, 2.0, 3.0);
                }
            }
        }
    }

    /// A route that carries 1 m/s through both ends meets a rotation target
    /// past a crossing window at its fraction of the path where the turn
    /// fits in the route's own time: the window from 30% to 50% holds one
    /// heading, between the start heading and the -1.5 rad due at 75%.
    #[test]
    fn a_carried_route_meets_a_rotation_target_past_a_crossing_window_that_fits() {
        use crate::rotation::RotationKeyframe;

        let spline =
            Spline::fit_catmull_rom(&[Point2d::new(0.0, 0.0), Point2d::new(20.0, 0.0)]).unwrap();
        let constraints = TrajectoryConstraints {
            max_velocity_mps: 1.0,
            start_velocity_mps: 1.0,
            end_velocity_mps: 1.0,
            ..TrajectoryConstraints::defaults()
        };
        let mut heading = HeadingSpec::hold(0.0)
            .with_max_angular_velocity(2.0)
            .with_max_angular_acceleration(3.0);
        heading.keyframes.push(RotationKeyframe {
            at_fraction: 0.75,
            angle_rad: -1.5,
            max_turn_rate_rad_s: None,
            max_turn_acceleration_rad_s2: None,
        });
        let mut route = Trajectory::build(&spline, constraints, 200, &heading);
        let duration = route.duration_s();
        route
            .apply_crossing_headings(&[(60, 100, None)], &heading)
            .unwrap();
        assert!((route.duration_s() - duration).abs() < 1e-9);
        assert!((route.sample(0.0).velocity.magnitude() - 1.0).abs() < 1e-9);
        assert!((route.sample(duration).velocity.magnitude() - 1.0).abs() < 1e-9);
        let (entry_s, exit_s) = window_times(&route, 60, 100);
        let held = route.heading_at(entry_s);
        assert_still(&route, entry_s, exit_s, held, "carried");
        assert!(held < -0.6 && held > -1.1, "holds {held} rad");
        let due = route.time_at_distance_fraction(0.75);
        for i in 0..=100 {
            let time = due + (duration - due) * f64::from(i) / 100.0;
            assert!(wrap_pi(route.heading_at(time) + 1.5).abs() < 1e-6);
        }
        assert_bounded_angular_motion(&route, 2.0, 3.0);
    }

    /// A rotation target due after a crossing window that names a heading
    /// is reached at its fraction of the path: the window holds 0.8 rad and
    /// the -1.5 rad target at 75% is met there.
    #[test]
    fn a_rotation_target_past_a_headed_crossing_window_is_reached_at_its_fraction() {
        for bounded in [false, true] {
            let (mut route, heading) = line_with_rotation_targets(&[(0.75, -1.5)], bounded);
            let duration = route.duration_s();
            route
                .apply_crossing_headings(&[(60, 100, Some(0.8))], &heading)
                .unwrap();
            assert!((route.duration_s() - duration).abs() < 1e-9);
            let (entry_s, exit_s) = window_times(&route, 60, 100);
            let held = assert_holds(&route, entry_s, exit_s);
            assert!((held - 0.8).abs() < 1e-9);
            let due = route.time_at_distance_fraction(0.75);
            assert!(
                wrap_pi(route.heading_at(due) + 1.5).abs() < 1e-6,
                "bounded {bounded}: {} rad when due",
                route.heading_at(due)
            );
            assert!(wrap_pi(route.heading_at(duration) + 1.5).abs() < 1e-6);
        }
    }

    /// A turn with too little time beside a crossing window slows the route
    /// as a turn with too little path does: a 3 rad target due 0.2 m after a
    /// window that opens 1 m into the line is still reached where it is due.
    #[test]
    fn a_rotation_target_with_no_room_beside_a_crossing_window_slows_the_route() {
        let (mut route, heading) = line_with_rotation_targets(&[(0.75, 3.0)], true);
        let duration = route.duration_s();
        route
            .apply_crossing_headings(&[(10, 148, None)], &heading)
            .unwrap();
        assert!(route.duration_s() > duration);
        let (entry_s, exit_s) = window_times(&route, 10, 148);
        assert_holds(&route, entry_s, exit_s);
        let due = route.time_at_distance_fraction(0.75);
        assert!(wrap_pi(route.heading_at(due) - 3.0).abs() < 1e-6);
        assert_bounded_angular_motion(&route, 2.0, 3.0);
    }

    /// A route that carries speed through its ends cannot be slowed. Where
    /// the turn toward a rotation target fits beside a crossing window only
    /// on a slower route, the route keeps its time and its end speeds, and
    /// the heading reaches the target by the route's end.
    #[test]
    fn a_carried_route_keeps_its_time_where_a_rotation_target_has_no_room() {
        use crate::rotation::RotationKeyframe;

        let spline =
            Spline::fit_catmull_rom(&[Point2d::new(0.0, 0.0), Point2d::new(20.0, 0.0)]).unwrap();
        let constraints = TrajectoryConstraints {
            max_velocity_mps: 1.0,
            start_velocity_mps: 1.0,
            end_velocity_mps: 1.0,
            ..TrajectoryConstraints::defaults()
        };
        let mut heading = HeadingSpec::hold(0.0)
            .with_max_angular_velocity(2.0)
            .with_max_angular_acceleration(3.0);
        heading.keyframes.push(RotationKeyframe {
            at_fraction: 0.75,
            angle_rad: 2.0,
            max_turn_rate_rad_s: None,
            max_turn_acceleration_rad_s2: None,
        });
        let mut route = Trajectory::build(&spline, constraints, 200, &heading);
        let duration = route.duration_s();
        route
            .apply_crossing_headings(&[(10, 140, None)], &heading)
            .unwrap();
        assert!((route.duration_s() - duration).abs() < 1e-9);
        assert!((route.sample(duration).velocity.magnitude() - 1.0).abs() < 1e-9);
        let (entry_s, exit_s) = window_times(&route, 10, 140);
        assert_holds(&route, entry_s, exit_s);
        assert!(wrap_pi(route.heading_at(duration) - 2.0).abs() < 1e-6);
        assert_bounded_angular_motion(&route, 2.0, 3.0);
    }

    #[test]
    fn crossing_turns_replace_approach_targets_and_preserve_exit_winding() {
        use crate::rotation::RotationKeyframe;

        let spline =
            Spline::fit_catmull_rom(&[Point2d::new(0.0, 0.0), Point2d::new(10.0, 0.0)]).unwrap();
        let constraints = TrajectoryConstraints {
            max_velocity_mps: 1.0,
            start_velocity_mps: 1.0,
            end_velocity_mps: 1.0,
            ..TrajectoryConstraints::defaults()
        };
        for (fraction, angle, required, alpha) in [
            (0.24, 0.8, 1.0, 1.0),
            (1.0, -std::f64::consts::PI + 0.1, 0.5, 4.0),
        ] {
            let mut heading = HeadingSpec::hold(0.0)
                .with_max_angular_velocity(3.0)
                .with_max_angular_acceleration(alpha);
            heading.keyframes.push(RotationKeyframe {
                at_fraction: fraction,
                angle_rad: angle,
                max_turn_rate_rad_s: None,
                max_turn_acceleration_rad_s2: None,
            });
            let mut crossing = Trajectory::build(&spline, constraints, 200, &heading);
            let duration = crossing.duration_s();
            crossing
                .apply_crossing_headings(&[(50, 150, Some(required))], &heading)
                .unwrap();
            assert!((crossing.duration_s() - duration).abs() < 1e-9);
            assert_bounded_angular_motion(&crossing, 3.0, alpha);
            assert!(wrap_pi(crossing.heading_at(duration) - angle).abs() < 1e-9);
            assert!(crossing.angular_velocity_at(8.75) < 0.0);
        }
    }

    #[test]
    fn crossing_turns_preserve_initial_rotation_braking_between_samples() {
        let spline =
            Spline::fit_catmull_rom(&[Point2d::new(0.0, 0.0), Point2d::new(10.0, 0.0)]).unwrap();
        let constraints = TrajectoryConstraints {
            max_velocity_mps: 1.0,
            start_velocity_mps: 1.0,
            end_velocity_mps: 1.0,
            ..TrajectoryConstraints::defaults()
        };
        let mut heading = HeadingSpec::hold(0.0)
            .with_max_angular_velocity(2.0)
            .with_max_angular_acceleration(1.0);
        heading.initial_angular_velocity_rad_s = 1.0;
        let mut crossing = Trajectory::build(&spline, constraints, 17, &heading);
        let original = crossing.clone();
        crossing
            .apply_crossing_headings(&[(13, 15, None)], &heading)
            .unwrap();
        assert!((crossing.duration_s() - original.duration_s()).abs() < 1e-9);
        assert_bounded_angular_motion(&crossing, 2.0, 1.0);
        for i in 0..=1000 {
            let time = original.duration_s() * i as f64 / 1000.0;
            assert!(wrap_pi(crossing.heading_at(time) - original.heading_at(time)).abs() < 1e-9);
            assert!(
                (crossing.angular_velocity_at(time) - original.angular_velocity_at(time)).abs()
                    < 1e-9
            );
        }
    }

    #[test]
    fn angular_acceleration_crossing_rejects_incompatible_carry_and_initial_rotation() {
        let spline =
            Spline::fit_catmull_rom(&[Point2d::new(0.0, 0.0), Point2d::new(2.0, 0.0)]).unwrap();
        let mut heading = HeadingSpec::hold(0.0).with_max_angular_acceleration(0.01);
        let constraints = TrajectoryConstraints {
            start_velocity_mps: 1.0,
            end_velocity_mps: 1.0,
            ..TrajectoryConstraints::defaults()
        };
        let mut crossing = Trajectory::build(&spline, constraints, 50, &heading);
        assert!(crossing
            .apply_crossing_headings(&[(20, 30, Some(1.0))], &heading)
            .is_none());
        heading.initial_angular_velocity_rad_s = 1.0;
        let mut crossing =
            Trajectory::build(&spline, TrajectoryConstraints::defaults(), 50, &heading);
        assert!(crossing
            .apply_crossing_headings(&[(0, 30, Some(0.0))], &heading)
            .is_none());
    }
    use approx::assert_relative_eq;

    #[test]
    fn velocity_steps_use_longitudinal_and_lateral_limits() {
        let from = Vector2d::new(4.0, 0.0);
        assert!(velocity_step_demand(from, Vector2d::new(4.0, 0.12), 0.02, 3.0, 8.1) < 1.0);
        assert!(velocity_step_demand(from, Vector2d::new(4.08, 0.0), 0.02, 3.0, 8.1) > 1.0);
        assert!(velocity_step_demand(from, Vector2d::new(4.0, 0.17), 0.02, 3.0, 8.1) > 1.0);
        assert!(velocity_step_demand(from, Vector2d::new(4.06, 0.12), 0.02, 3.0, 8.1) > 1.0);
        assert_eq!(velocity_step_demand(from, from, 0.0, 3.0, 8.1), 0.0);
        assert!(
            velocity_step_demand(from, Vector2d::new(f64::NAN, 0.0), 0.02, 3.0, 8.1).is_infinite()
        );
    }

    fn interval_acceleration_demand(
        distance: f64,
        cosine: f64,
        sine: f64,
        first_speed: f64,
        second_speed: f64,
        inverse_longitudinal_squared: f64,
        inverse_lateral_squared: f64,
    ) -> f64 {
        interval_acceleration_demand_until(
            distance,
            cosine,
            sine,
            first_speed,
            second_speed,
            inverse_longitudinal_squared,
            inverse_lateral_squared,
            f64::INFINITY,
        )
    }

    fn reference_interval_profile(
        samples: &[SpatialSample],
        constraints: TrajectoryConstraints,
        speeds: &mut [f64],
    ) {
        let longitudinal = constraints.max_acceleration_mps2;
        let lateral = constraints.max_centripetal_mps2;
        if !longitudinal.is_finite()
            || longitudinal <= 0.0
            || !lateral.is_finite()
            || lateral <= 0.0
            || speeds.iter().any(|v| !v.is_finite() || *v < 0.0)
        {
            return;
        }
        let inverse_longitudinal_squared = 1.0 / (longitudinal * longitudinal);
        let inverse_lateral_squared = 1.0 / (lateral * lateral);
        let unit_tangent = |sample: &SpatialSample| {
            let magnitude = sample.tangent.magnitude();
            if magnitude > 1e-9 {
                sample.tangent.scale(1.0 / magnitude)
            } else {
                Vector2d::new(0.0, 0.0)
            }
        };
        let interval = |i: usize| {
            let first = unit_tangent(&samples[i - 1]);
            let second = unit_tangent(&samples[i]);
            let distance = samples[i].arc_length_m - samples[i - 1].arc_length_m;
            let cosine = first.dx_m * second.dx_m + first.dy_m * second.dy_m;
            let sine = first.dx_m * second.dy_m - first.dy_m * second.dx_m;
            move |first: f64, second: f64| {
                reference_interval_demand(
                    distance,
                    cosine,
                    sine,
                    first,
                    second,
                    inverse_longitudinal_squared,
                    inverse_lateral_squared,
                )
            }
        };
        // Equal-speed turns establish feasible lower brackets for both sweeps.
        for i in 1..samples.len() {
            let demand = interval(i);
            let slow = speeds[i - 1].min(speeds[i]);
            let equal_demand = demand(slow, slow);
            if equal_demand > 1.0 {
                let cap = slow / equal_demand.sqrt().sqrt();
                speeds[i - 1] = cap;
                speeds[i] = cap;
            }
        }
        for forward in [true, false] {
            for step in 1..samples.len() {
                let i = if forward { step } else { samples.len() - step };
                let (fast, slow) = if forward { (i, i - 1) } else { (i - 1, i) };
                let demand = interval(i);
                if speeds[fast] <= speeds[slow] || demand(speeds[i - 1], speeds[i]) <= 1.0 + 1e-9 {
                    continue;
                }
                let mut lo = speeds[slow];
                let mut hi = speeds[fast];
                for _ in 0..24 {
                    let mid = (lo + hi) * 0.5;
                    let candidate = if forward {
                        demand(speeds[slow], mid)
                    } else {
                        demand(mid, speeds[slow])
                    };
                    if candidate <= 1.0 {
                        lo = mid;
                    } else {
                        hi = mid;
                    }
                }
                speeds[fast] = lo;
            }
        }
    }

    fn reference_interval_demand(
        distance: f64,
        cosine: f64,
        sine: f64,
        first_speed: f64,
        second_speed: f64,
        inverse_longitudinal_squared: f64,
        inverse_lateral_squared: f64,
    ) -> f64 {
        let sum = first_speed + second_speed;
        if sum <= 1e-12 {
            return 0.0;
        }
        if distance <= 1e-12 {
            return if (first_speed - second_speed).abs() <= 1e-9 && cosine >= 1.0 - 1e-12 {
                0.0
            } else {
                f64::INFINITY
            };
        }
        let inverse_time = sum / (2.0 * distance);
        let at = |tangent: f64, normal: f64| {
            (tangent * tangent * inverse_longitudinal_squared
                + normal * normal * inverse_lateral_squared)
                * inverse_time
                * inverse_time
        };
        let first_tangent = second_speed * cosine - first_speed;
        let second_tangent = second_speed - first_speed * cosine;
        let mut worst = 0.0_f64;
        if first_speed > 1e-12 {
            worst = at(first_tangent, second_speed * sine);
        }
        if second_speed > 1e-12 {
            worst = worst.max(at(second_tangent, first_speed * sine));
        }
        if inverse_lateral_squared > inverse_longitudinal_squared
            && first_tangent < 0.0
            && second_tangent > 0.0
            && sine.abs() > 1e-12
        {
            let normal = second_speed * sine;
            worst = worst.max(
                (first_tangent * first_tangent + normal * normal)
                    * inverse_lateral_squared
                    * inverse_time
                    * inverse_time,
            );
        }
        worst
    }

    #[test]
    fn interval_demand_bounds_every_interpolated_velocity_direction() {
        for angle in [0.0_f64, 0.1, 0.8, 1.8, 2.9, std::f64::consts::PI] {
            let (sine, cosine) = angle.sin_cos();
            for first in [0.0_f64, 0.01, 0.5, 5.0] {
                for second in [0.0_f64, 0.01, 0.5, 5.0] {
                    for (longitudinal, lateral) in [(2.0_f64, 8.0_f64), (8.0, 2.0), (3.0, 3.0)] {
                        let bound = interval_acceleration_demand(
                            0.2,
                            cosine,
                            sine,
                            first,
                            second,
                            1.0 / longitudinal.powi(2),
                            1.0 / lateral.powi(2),
                        );
                        let inverse_time = (first + second) / 0.4;
                        let ax = (second * cosine - first) * inverse_time;
                        let ay = second * sine * inverse_time;
                        for i in 0..=1000 {
                            let fraction = i as f64 / 1000.0;
                            let vx = first + fraction * (second * cosine - first);
                            let vy = fraction * second * sine;
                            let speed = vx.hypot(vy);
                            if speed < 1e-9 {
                                continue;
                            }
                            let tangential = (ax * vx + ay * vy) / speed;
                            let normal = (ax * vy - ay * vx) / speed;
                            let actual =
                                (tangential / longitudinal).powi(2) + (normal / lateral).powi(2);
                            assert!(actual <= bound * (1.0 + 1e-12) + 1e-9,
                                "angle={angle}, speeds={first}/{second}, actual={actual}, bound={bound}");
                        }
                    }
                }
            }
        }
    }

    #[test]
    fn interval_cutoffs_preserve_full_demand_decisions() {
        for angle in [0.0_f64, 1e-12, 0.1, 0.8, 1.8, 2.9, std::f64::consts::PI] {
            let (sine, cosine) = angle.sin_cos();
            for distance in [0.0, 1e-13, 0.001, 0.2, 10.0] {
                for first in [0.0, 1e-13, 0.01, 0.5, 5.0] {
                    for second in [0.0, 1e-13, 0.01, 0.5, 5.0] {
                        for (longitudinal, lateral) in [(2.0_f64, 8.0_f64), (8.0, 2.0), (3.0, 3.0)]
                        {
                            let a = 1.0 / longitudinal.powi(2);
                            let c = 1.0 / lateral.powi(2);
                            let expected = reference_interval_demand(
                                distance, cosine, sine, first, second, a, c,
                            );
                            for cutoff in [1.0, 1.0 + 1e-9, f64::INFINITY] {
                                let actual = interval_acceleration_demand_until(
                                    distance, cosine, sine, first, second, a, c, cutoff,
                                );
                                assert_eq!(actual <= cutoff, expected <= cutoff);
                                if expected <= cutoff {
                                    assert_eq!(actual.to_bits(), expected.to_bits());
                                }
                            }
                        }
                    }
                }
            }
        }
    }

    #[test]
    fn upper_probe_preserves_threshold_and_degenerate_interval_decisions() {
        let angles = [
            0.0,
            1e-14,
            1e-12,
            1.0000001e-12,
            1e-10,
            1e-8,
            std::f64::consts::FRAC_PI_2 - 1e-12,
            std::f64::consts::FRAC_PI_2,
            std::f64::consts::FRAC_PI_2 + 1e-12,
            std::f64::consts::PI - 1e-8,
            std::f64::consts::PI,
        ];
        let mut cases = 0;
        for heading in [0.0_f64, 0.731] {
            for angle in angles {
                for magnitude in [0.0, 1e-9, 1.0000001e-9, 1.0, 1e9] {
                    let (ay, ax) = heading.sin_cos();
                    let (by, bx) = (heading + angle).sin_cos();
                    let first = Vector2d::new(ax * magnitude, ay * magnitude);
                    let second = Vector2d::new(bx * magnitude, by * magnitude);
                    let unit = |tangent: Vector2d| {
                        let length = tangent.magnitude();
                        if length > 1e-9 {
                            tangent.scale(1.0 / length)
                        } else {
                            Vector2d::new(0.0, 0.0)
                        }
                    };
                    let a = unit(first);
                    let b = unit(second);
                    let cosine = a.dx_m * b.dx_m + a.dy_m * b.dy_m;
                    let sine = a.dx_m * b.dy_m - a.dy_m * b.dx_m;
                    for (longitudinal, lateral) in [
                        (0.1, 10.0),
                        (10.0, 0.1),
                        (1.0, 1.0),
                        (3.0, 8.0),
                        (1e-6, 1e6),
                        (1e6, 1e-6),
                    ] {
                        for slow in [0.0, 1e-12, 1.0, 10.0] {
                            for ratio in [1.0 + f64::EPSILON, 1.000001, 1.01, 2.0] {
                                let fast = if slow == 0.0 { ratio } else { slow * ratio };
                                let mut probe = slow;
                                for _ in 0..8 {
                                    probe = (probe + fast) * 0.5;
                                }
                                for reversed in [false, true] {
                                    let pair = |lo, hi| {
                                        if reversed {
                                            [hi, lo]
                                        } else {
                                            [lo, hi]
                                        }
                                    };
                                    let candidate = pair(slow, probe);
                                    let boundary_distance = reference_interval_demand(
                                        1.0,
                                        cosine,
                                        sine,
                                        candidate[0],
                                        candidate[1],
                                        1.0 / (longitudinal * longitudinal),
                                        1.0 / (lateral * lateral),
                                    )
                                    .sqrt()
                                    .max(2e-12);
                                    for scale in [1.0 - 2e-12, 1.0, 1.0 + 2e-12] {
                                        let distance = boundary_distance * scale;
                                        let samples = [
                                            SpatialSample {
                                                position: Point2d::new(0.0, 0.0),
                                                tangent: first,
                                                curvature: 0.0,
                                                arc_length_m: 0.0,
                                                unit: Vector2d::new(0.0, 0.0),
                                                length: 0.0,
                                            }
                                            .with_unit(),
                                            SpatialSample {
                                                position: Point2d::new(distance, 0.0),
                                                tangent: second,
                                                curvature: 0.0,
                                                arc_length_m: distance,
                                                unit: Vector2d::new(0.0, 0.0),
                                                length: 0.0,
                                            }
                                            .with_unit(),
                                        ];
                                        let constraints = TrajectoryConstraints {
                                            max_velocity_mps: fast,
                                            max_acceleration_mps2: longitudinal,
                                            max_centripetal_mps2: lateral,
                                            ..TrajectoryConstraints::defaults()
                                        };
                                        let mut expected = pair(slow, fast);
                                        let mut actual = expected;
                                        reference_interval_profile(
                                            &samples,
                                            constraints,
                                            &mut expected,
                                        );
                                        constrain_velocity_intervals(
                                            &samples,
                                            constraints,
                                            &mut actual,
                                        );
                                        assert_eq!(actual.map(f64::to_bits), expected.map(f64::to_bits),
                                            "heading={heading}, angle={angle}, magnitude={magnitude}, A={longitudinal}, C={lateral}, slow={slow}, ratio={ratio}, reversed={reversed}, scale={scale}");
                                        cases += 1;
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }
        assert_eq!(cases, 63_360);
    }

    #[test]
    fn interval_profile_respects_caps_and_acceleration_on_uneven_grids() {
        let mut seed = 0x74c2_1e39_u64;
        let mut random = || {
            seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1);
            (seed >> 11) as f64 / ((1_u64 << 53) as f64)
        };
        for count in [2, 10, 100] {
            for _ in 0..100 {
                let constraints = TrajectoryConstraints {
                    max_acceleration_mps2: 0.1 + 15.0 * random(),
                    max_centripetal_mps2: 0.1 + 15.0 * random(),
                    ..TrajectoryConstraints::defaults()
                };
                let mut arc = 0.0;
                let samples: Vec<_> = (0..count)
                    .map(|_| {
                        arc += 0.001 + random();
                        let (sin, cos) = (random() * std::f64::consts::TAU).sin_cos();
                        SpatialSample {
                            position: Point2d::new(arc, 0.0),
                            tangent: Vector2d::new(cos, sin),
                            curvature: 0.0,
                            arc_length_m: arc,
                            unit: Vector2d::new(0.0, 0.0),
                            length: 0.0,
                        }
                        .with_unit()
                    })
                    .collect();
                let original: Vec<_> = (0..count).map(|_| random() * 5.0).collect();
                let mut expected = original.clone();
                reference_interval_profile(&samples, constraints, &mut expected);
                let mut speeds = original.clone();
                constrain_velocity_intervals(&samples, constraints, &mut speeds);
                for (actual, reference) in speeds.iter().zip(&expected) {
                    assert_eq!(actual.to_bits(), reference.to_bits());
                }
                for i in 1..count {
                    assert!(speeds[i].is_finite() && speeds[i] <= original[i]);
                    let a = samples[i - 1].tangent;
                    let b = samples[i].tangent;
                    let demand = interval_acceleration_demand(
                        samples[i].arc_length_m - samples[i - 1].arc_length_m,
                        a.dx_m * b.dx_m + a.dy_m * b.dy_m,
                        a.dx_m * b.dy_m - a.dy_m * b.dx_m,
                        speeds[i - 1],
                        speeds[i],
                        1.0 / constraints.max_acceleration_mps2.powi(2),
                        1.0 / constraints.max_centripetal_mps2.powi(2),
                    );
                    assert!(demand <= 1.0 + 1e-8, "sample {i}, demand={demand}");
                }
            }
        }
    }

    #[test]
    fn interval_profile_retains_a_feasible_acceleration_from_rest() {
        let samples = [
            SpatialSample {
                position: Point2d::new(0.0, 0.0),
                tangent: Vector2d::new(-1.0, 0.0),
                curvature: 0.0,
                arc_length_m: 0.0,
                unit: Vector2d::new(0.0, 0.0),
                length: 0.0,
            }
            .with_unit(),
            SpatialSample {
                position: Point2d::new(1.0, 0.0),
                tangent: Vector2d::new(1.0, 0.0),
                curvature: 0.0,
                arc_length_m: 1.0,
                unit: Vector2d::new(0.0, 0.0),
                length: 0.0,
            }
            .with_unit(),
        ];
        let constraints = TrajectoryConstraints {
            max_acceleration_mps2: 1.0,
            max_centripetal_mps2: 1.0,
            ..TrajectoryConstraints::defaults()
        };
        let mut speeds = [0.0, 1.0];
        constrain_velocity_intervals(&samples, constraints, &mut speeds);
        assert_eq!(speeds, [0.0, 1.0]);
    }

    fn reference_velocity_profile(
        samples: &[SpatialSample],
        constraints: TrajectoryConstraints,
        ceiling: &[f64],
    ) -> Vec<f64> {
        let n = samples.len();
        let mut forward = vec![0.0_f64; n];
        forward[0] = constraints.start_velocity_mps.min(ceiling[0]);
        for i in 1..n {
            let ds = samples[i].arc_length_m - samples[i - 1].arc_length_m;
            let available = longitudinal_accel_budget(
                constraints.max_acceleration_mps2,
                constraints.max_centripetal_mps2,
                forward[i - 1],
                samples[i].curvature,
            );
            let reachable = (forward[i - 1].powi(2) + 2.0 * available * ds).sqrt();
            forward[i] = reachable.min(ceiling[i]);
        }
        let mut backward = vec![0.0_f64; n];
        backward[n - 1] = constraints.end_velocity_mps.min(forward[n - 1]);
        for i in (0..n - 1).rev() {
            let ds = samples[i + 1].arc_length_m - samples[i].arc_length_m;
            let available = longitudinal_accel_budget(
                constraints.max_acceleration_mps2,
                constraints.max_centripetal_mps2,
                backward[i + 1],
                samples[i].curvature,
            );
            let stoppable = (backward[i + 1].powi(2) + 2.0 * available * ds).sqrt();
            backward[i] = forward[i].min(stoppable);
        }
        backward
    }

    fn assert_velocity_profile_bits(
        samples: &[SpatialSample],
        constraints: TrajectoryConstraints,
        ceiling: Vec<f64>,
    ) {
        let mut expected = reference_velocity_profile(samples, constraints, &ceiling);
        let mut actual = velocity_profile(samples, constraints, ceiling);
        assert_eq!(actual.len(), expected.len());
        for (index, (actual, expected)) in actual.iter().zip(&expected).enumerate() {
            assert_eq!(
                actual.to_bits(),
                expected.to_bits(),
                "sample {index}, constraints {constraints:?}"
            );
        }
        reference_interval_profile(samples, constraints, &mut expected);
        constrain_velocity_intervals(samples, constraints, &mut actual);
        for (index, (actual, expected)) in actual.iter().zip(&expected).enumerate() {
            assert_eq!(
                actual.to_bits(),
                expected.to_bits(),
                "interval sample {index}, constraints {constraints:?}"
            );
        }
    }

    #[test]
    fn velocity_profile_matches_three_buffer_reference_on_exceptional_inputs() {
        let values = [
            -0.0,
            0.0,
            0.2,
            3.0,
            -0.5,
            f64::NAN,
            f64::INFINITY,
            f64::NEG_INFINITY,
        ];
        for n in [1, 2, 3, 51, 501] {
            for repeated_arc in [false, true] {
                for offset in 0..values.len() {
                    let samples: Vec<_> = (0..n)
                        .map(|i| {
                            SpatialSample {
                                position: Point2d::new(i as f64, 0.0),
                                tangent: Vector2d::new(1.0, 0.0),
                                curvature: values[(i + offset) % values.len()],
                                arc_length_m: if repeated_arc {
                                    (i / 3) as f64 * 0.07
                                } else {
                                    i as f64 * 0.07
                                },
                                unit: Vector2d::new(0.0, 0.0),
                                length: 0.0,
                            }
                            .with_unit()
                        })
                        .collect();
                    let ceiling: Vec<_> = (0..n)
                        .map(|i| values[(i * 3 + offset) % values.len()])
                        .collect();
                    for endpoint in values {
                        let constraints = TrajectoryConstraints {
                            start_velocity_mps: endpoint,
                            end_velocity_mps: values[(offset + 1) % values.len()],
                            max_acceleration_mps2: values[(offset + 2) % values.len()],
                            max_centripetal_mps2: values[(offset + 3) % values.len()],
                            ..TrajectoryConstraints::defaults()
                        };
                        assert_velocity_profile_bits(&samples, constraints, ceiling.clone());
                    }
                }
            }
        }
    }

    /// a profile whose samples bend just under, at and just over the
    /// curvature the budget is free at ([`budget_free_curvature`]), at
    /// speeds up to the fastest ceiling, takes every speed the budget would
    /// give it
    #[test]
    fn velocity_profile_matches_the_reference_round_the_free_curvature() {
        let constraints = TrajectoryConstraints {
            start_velocity_mps: 0.4,
            end_velocity_mps: 0.0,
            max_velocity_mps: 4.5,
            max_acceleration_mps2: 6.0,
            max_centripetal_mps2: 8.0,
            ..TrajectoryConstraints::defaults()
        };
        let ceiling: Vec<f64> = (0..400)
            .map(|i| if i % 97 == 50 { 1.25 } else { 4.5 })
            .collect();
        let free = budget_free_curvature(constraints, &ceiling);
        assert!(free > 0.0 && free.is_finite());
        let bends = [
            0.0,
            free * 0.5,
            free,
            f64::from_bits(free.to_bits() + 1),
            free * 2.0,
            free * 1e6,
            0.3,
        ];
        let samples: Vec<_> = (0..400)
            .map(|i| {
                SpatialSample {
                    position: Point2d::new(i as f64 * 0.05, 0.0),
                    tangent: Vector2d::new(1.0, 0.0),
                    curvature: bends[i % bends.len()],
                    arc_length_m: i as f64 * 0.05,
                    unit: Vector2d::new(0.0, 0.0),
                    length: 0.0,
                }
                .with_unit()
            })
            .collect();
        assert_velocity_profile_bits(&samples, constraints, ceiling);
    }

    #[test]
    fn velocity_profile_matches_three_buffer_reference_on_splines_and_caps() {
        for segments in [1, 10, 100] {
            for stationary in [false, true] {
                let points: Vec<_> = (0..=segments)
                    .map(|i| {
                        let f = i as f64 / segments as f64;
                        if stationary {
                            Point2d::new(2.0, 2.0)
                        } else {
                            Point2d::new(2.0 + 5.0 * (6.0 * f).sin(), 2.0 + 3.0 * (6.0 * f).cos())
                        }
                    })
                    .collect();
                let spline = Spline::fit_catmull_rom(&points).unwrap();
                for density in [2, 50] {
                    let samples = sample_spline(&spline, density);
                    for track in [None, Some(0.6)] {
                        for stop in [false, true] {
                            let constraints = TrajectoryConstraints {
                                start_velocity_mps: 1.5,
                                end_velocity_mps: 0.75,
                                ..TrajectoryConstraints::defaults()
                            };
                            let mut ceiling: Vec<_> = samples
                                .iter()
                                .map(|sample| {
                                    let cap = constraints.max_velocity_mps.min(
                                        curvature_limited_velocity(
                                            sample.curvature,
                                            constraints.max_centripetal_mps2,
                                        ),
                                    );
                                    match track {
                                        Some(track) => cap.min(
                                            constraints.max_velocity_mps
                                                / (1.0 + sample.curvature.abs() * track * 0.5),
                                        ),
                                        None => cap,
                                    }
                                })
                                .collect();
                            // a regional cap followed by a single waypoint cap.
                            for value in &mut ceiling[..samples.len() / 3] {
                                *value = value.min(0.5);
                            }
                            ceiling[samples.len() / 2] = if stop { 0.0 } else { 1.0 };
                            assert_velocity_profile_bits(&samples, constraints, ceiling);
                        }
                    }
                }
            }
        }
    }

    /// bounds kept in an [`IntervalBounds`] profile as the bisection does: a
    /// curving route whose turns bind the acceleration budget, profiled for
    /// several start and end speeds and speed limits and again with its third
    /// point moved a millimetre at a time, as a routed preview and a drag
    /// profile it, gives through one store every bit of the profile made
    /// with none, though the same interval is bisected from many speeds.
    #[test]
    fn kept_interval_bounds_profile_as_the_bisection_does() {
        let bounds = IntervalBounds::default();
        let heading = HeadingSpec::hold(0.0);
        let mut bisected = 0;
        for step in 0..6 {
            let spline = Spline::fit_catmull_rom(&[
                Point2d::new(0.0, 0.0),
                Point2d::new(3.0, 1.0),
                Point2d::new(4.0, 3.5 + 0.001 * step as f64),
                Point2d::new(1.0, 5.0),
            ])
            .unwrap();
            for (start, end, top) in [
                (0.0, 0.0, 4.0),
                (0.0, 0.8, 4.0),
                (0.0, 1.6, 4.0),
                (0.9, 0.0, 4.0),
                (1.8, 0.8, 4.0),
                (0.0, 0.0, 2.2),
                (1.3, 1.6, 2.2),
            ] {
                let constraints = TrajectoryConstraints {
                    max_velocity_mps: top,
                    max_acceleration_mps2: 2.5,
                    max_centripetal_mps2: 3.0,
                    start_velocity_mps: start,
                    end_velocity_mps: end,
                    max_steer_rate_radps: 0.0,
                    mecanum: None,
                    drive: None,
                };
                let build = |kept| {
                    Trajectory::build_profiled_kept(
                        &spline,
                        constraints,
                        50,
                        &[],
                        PointSpeedCaps::Positions(&[]),
                        None,
                        &heading,
                        kept,
                        None,
                    )
                };
                let (fresh, kept) = (build(None), build(Some(&bounds)));
                assert_eq!(fresh.duration_s.to_bits(), kept.duration_s.to_bits());
                assert_eq!(fresh.samples.len(), kept.samples.len());
                for (a, b) in fresh.samples.iter().zip(&kept.samples) {
                    let bits = |s: &TrajectorySample| {
                        [
                            s.time_s,
                            s.velocity.dx_m,
                            s.velocity.dy_m,
                            s.acceleration.dx_m,
                            s.acceleration.dy_m,
                        ]
                        .map(f64::to_bits)
                    };
                    assert_eq!(
                        bits(a),
                        bits(b),
                        "step {step}, {start} -> {end} under {top}"
                    );
                }
            }
            let table = bounds.table.lock().unwrap();
            bisected = table.slots.iter().filter(|slot| slot.is_some()).count();
        }
        assert!(bisected > 100, "{bisected} bounds kept");
    }

    /// every input of a bisected speed bound is in its key: after one
    /// bisection, an interval that differs from it in one input alone (its
    /// length, the cosine or the sine of its turn, either acceleration
    /// limit, the steer rate, either end's speed or the sweep's direction)
    /// is bisected afresh.
    #[test]
    fn a_speed_bound_is_kept_apart_for_each_input() {
        let sample = |arc: f64, tangent: Vector2d| {
            SpatialSample {
                position: Point2d::new(arc, 0.0),
                tangent,
                curvature: 0.0,
                arc_length_m: arc,
                unit: Vector2d::new(0.0, 0.0),
                length: 0.0,
            }
            .with_unit()
        };
        let next = |v: f64| f64::from_bits(v.to_bits() + 1);
        let straight = Vector2d::new(1.0, 0.0);
        let turned = Vector2d::new(0.3f64.cos(), 0.3f64.sin());
        // the turn's cosine and sine as the profile forms them, from a
        // straight first tangent: the second tangent's unit components
        let turn = |t: Vector2d| {
            let unit = t.scale(1.0 / t.magnitude());
            (unit.dx_m.to_bits(), unit.dy_m.to_bits())
        };
        let nudged = |only_cosine: bool| {
            (1..64u64)
                .flat_map(|k| {
                    [
                        Vector2d::new(f64::from_bits(turned.dx_m.to_bits() + k), turned.dy_m),
                        Vector2d::new(turned.dx_m, f64::from_bits(turned.dy_m.to_bits() + k)),
                    ]
                })
                .find(|&t| {
                    let ((c, s), (c0, s0)) = (turn(t), turn(turned));
                    if only_cosine {
                        c != c0 && s == s0
                    } else {
                        c == c0 && s != s0
                    }
                })
                .expect("a tangent that moves one of the two")
        };
        let base = TrajectoryConstraints {
            max_velocity_mps: 5.0,
            max_acceleration_mps2: 2.0,
            max_centripetal_mps2: 3.0,
            start_velocity_mps: 0.0,
            end_velocity_mps: 0.0,
            max_steer_rate_radps: 4.0,
            mecanum: None,
            drive: None,
        };
        // a limit whose inverse square, as the profile forms it, is apart
        let limit_apart = |limit: f64| {
            let inverse = |a: f64| (1.0 / (a * a)).to_bits();
            (1..64u64)
                .map(|k| f64::from_bits(limit.to_bits() + k))
                .find(|&a| inverse(a) != inverse(limit))
                .expect("a limit apart")
        };
        struct Interval {
            length: f64,
            tangent: Vector2d,
            constraints: TrajectoryConstraints,
            speeds: [f64; 2],
        }
        let interval = || Interval {
            length: 0.1,
            tangent: turned,
            constraints: base,
            speeds: [0.5, 3.0],
        };
        let apart: Vec<(&str, Interval)> = vec![
            (
                "length",
                Interval {
                    length: next(0.1),
                    ..interval()
                },
            ),
            (
                "cosine",
                Interval {
                    tangent: nudged(true),
                    ..interval()
                },
            ),
            (
                "sine",
                Interval {
                    tangent: nudged(false),
                    ..interval()
                },
            ),
            (
                "acceleration limit",
                Interval {
                    constraints: TrajectoryConstraints {
                        max_acceleration_mps2: limit_apart(2.0),
                        ..base
                    },
                    ..interval()
                },
            ),
            (
                "centripetal limit",
                Interval {
                    constraints: TrajectoryConstraints {
                        max_centripetal_mps2: limit_apart(3.0),
                        ..base
                    },
                    ..interval()
                },
            ),
            (
                "steer rate",
                Interval {
                    constraints: TrajectoryConstraints {
                        max_steer_rate_radps: next(4.0),
                        ..base
                    },
                    ..interval()
                },
            ),
            (
                "slow end's speed",
                Interval {
                    speeds: [next(0.5), 3.0],
                    ..interval()
                },
            ),
            (
                "fast end's speed",
                Interval {
                    speeds: [0.5, next(3.0)],
                    ..interval()
                },
            ),
            (
                "direction",
                Interval {
                    speeds: [3.0, 0.5],
                    ..interval()
                },
            ),
        ];
        let profile = |interval: &Interval, bounds: &IntervalBounds| {
            let samples = [
                sample(0.0, straight),
                sample(interval.length, interval.tangent),
            ];
            let mut speeds = interval.speeds;
            constrain_velocity_intervals_kept(
                &samples,
                interval.constraints,
                &mut speeds,
                Some(bounds),
            );
            bounds.table.lock().unwrap().taken
        };
        for (input, apart) in &apart {
            let bounds = IntervalBounds::default();
            assert_eq!(profile(&interval(), &bounds), 1, "the interval bisects");
            assert_eq!(profile(&interval(), &bounds), 1, "a repeat takes its bound");
            assert_eq!(
                profile(apart, &bounds),
                2,
                "{input} apart is bisected afresh"
            );
        }
    }

    /// A Kraken X60 swerve at 57 A whose measured 12 V speed is 4.8 m/s
    /// ([`crate::drive_model::derive`]): 7.47 m/s^2 from rest, falling with
    /// the loss under the current limit to 3.3 m/s^2 at 4.49 m/s, where back
    /// EMF takes over, and to zero at 4.8 m/s.
    fn kraken_57a_drive() -> DriveAcceleration {
        DriveAcceleration {
            rest_mps2: 7.468433474441924,
            current_slope: 0.9251454617831256,
            voltage_slope: 10.875713864105574,
            top_mps: 4.8,
            supply: None,
            measured: None,
        }
    }

    /// Speeding up, a leg asks no more of the drive than its motors give at
    /// each speed; slowing down keeps the scalar limit, which back EMF and
    /// the loss both help. Without the curve the same leg is faster, and it
    /// accelerates past what the motors give near top speed.
    #[test]
    fn a_profile_speeds_up_within_the_drive_acceleration_at_each_speed() {
        let spline =
            Spline::fit_catmull_rom(&[Point2d::new(1.0, 4.0), Point2d::new(9.0, 4.0)]).unwrap();
        let drive = kraken_57a_drive();
        let scalar = TrajectoryConstraints {
            max_velocity_mps: 4.8,
            max_acceleration_mps2: drive.rest_mps2,
            ..simple_constraints()
        };
        let curved = TrajectoryConstraints {
            drive: Some(drive),
            ..scalar
        };
        let heading = HeadingSpec::hold(0.0);
        let plain = Trajectory::build(&spline, scalar, 50, &heading);
        let shaped = Trajectory::build(&spline, curved, 50, &heading);
        assert!(
            shaped.duration_s() > plain.duration_s() + 0.05,
            "{} s against {} s",
            shaped.duration_s(),
            plain.duration_s()
        );
        let dt = 0.002;
        let mut overdrawn = false;
        let mut braked = false;
        for k in 0..(shaped.duration_s() / dt) as usize {
            let (t0, t1) = (k as f64 * dt, (k + 1) as f64 * dt);
            let (v0, v1) = (
                shaped.sample(t0).velocity.magnitude(),
                shaped.sample(t1).velocity.magnitude(),
            );
            let a = (v1 - v0) / dt;
            if a > 0.0 {
                // the change over one step, against the curve at its start
                assert!(
                    a <= drive.at(v0) * 1.02 + 0.05,
                    "{a} m/s^2 at {v0} m/s against {}",
                    drive.at(v0)
                );
            } else if a < -0.9 * drive.rest_mps2 {
                braked = true;
            }
            let (p0, p1) = (
                plain.sample(t0).velocity.magnitude(),
                plain.sample(t1).velocity.magnitude(),
            );
            overdrawn |= (p1 - p0) / dt > drive.at(p0) + 0.5;
        }
        assert!(braked, "the leg brakes at its scalar limit");
        assert!(
            overdrawn,
            "the scalar profile asks for more than the motors give"
        );
        assert!(shaped.sample(shaped.duration_s()).velocity.magnitude() < 1e-6);
    }

    fn simple_constraints() -> TrajectoryConstraints {
        TrajectoryConstraints {
            max_velocity_mps: 5.0,
            max_acceleration_mps2: 2.0,
            max_centripetal_mps2: 100.0, // high enough to not limit
            start_velocity_mps: 0.0,
            end_velocity_mps: 0.0,
            max_steer_rate_radps: 0.0,
            mecanum: None,
            drive: None,
        }
    }

    #[test]
    fn held_heading_avoids_direction_and_profile_work() {
        let spline =
            Spline::fit_catmull_rom(&[Point2d::new(1.0, 2.0), Point2d::new(5.0, 4.0)]).unwrap();
        HEADING_WORK.with(|work| work.set((0, 0)));
        let trajectory =
            Trajectory::build(&spline, simple_constraints(), 50, &HeadingSpec::hold(0.3));
        assert!(trajectory.samples.len() > 1);
        assert_eq!(HEADING_WORK.with(std::cell::Cell::get), (0, 0));
    }

    #[test]
    fn keyframed_heading_avoids_direction_work() {
        let spline =
            Spline::fit_catmull_rom(&[Point2d::new(1.0, 2.0), Point2d::new(5.0, 4.0)]).unwrap();
        let mut heading = HeadingSpec::hold(0.3);
        heading.keyframes.push(crate::rotation::RotationKeyframe {
            at_fraction: 1.0,
            angle_rad: 1.2,
            max_turn_rate_rad_s: Some(1.0),
            max_turn_acceleration_rad_s2: None,
        });
        HEADING_WORK.with(|work| work.set((0, 0)));
        let trajectory = Trajectory::build(&spline, simple_constraints(), 50, &heading);
        assert!(trajectory.samples.len() > 1);
        assert_eq!(HEADING_WORK.with(std::cell::Cell::get), (0, 1));
    }

    /// samples baked again after some of them changed velocity, and after
    /// one went in between, face where a first bake has them face
    #[test]
    fn known_travel_headings_are_those_of_a_first_bake() {
        let heading = HeadingSpec {
            face_travel: true,
            ..HeadingSpec::hold(0.3)
        };
        let sample = |i: usize, turn: f64| TrajectorySample {
            time_s: i as f64 * 0.02,
            arc_length_m: i as f64 * 0.05,
            position: Point2d::new(i as f64, 2.0),
            velocity: if i % 5 == 0 {
                Vector2d::new(0.0, 0.0)
            } else {
                Vector2d::new((i as f64 + turn).cos(), (i as f64 + turn).sin())
            },
            acceleration: Vector2d::new(0.0, 0.0),
            target_heading_rad: 42.0,
        };
        let mut samples: Vec<_> = (0..40).map(|i| sample(i, 0.0)).collect();
        let mut known = TravelHeadings::default();
        for round in 0..4 {
            match round {
                1 => samples[7] = sample(7, 0.4),
                2 => samples.insert(12, sample(3, 0.7)),
                3 => samples.truncate(20),
                _ => {}
            }
            let mut first = samples.clone();
            bake_headings(&mut first, &heading, &mut TravelHeadings::default());
            bake_headings(&mut samples, &heading, &mut known);
            for (a, b) in samples.iter().zip(&first) {
                assert_eq!(
                    a.target_heading_rad.to_bits(),
                    b.target_heading_rad.to_bits(),
                    "round {round}"
                );
            }
        }
    }

    fn reference_bake_headings(samples: &mut [TrajectorySample], heading: &HeadingSpec) {
        let times: Vec<f64> = samples.iter().map(|s| s.time_s).collect();
        let mut travel_dirs = Vec::with_capacity(samples.len());
        let mut last_dir = heading.start_heading_rad;
        for s in samples.iter() {
            if s.velocity.magnitude() >= MIN_TRAVEL_SPEED_MPS {
                last_dir = s.velocity.dy_m.atan2(s.velocity.dx_m);
            }
            travel_dirs.push(last_dir);
        }
        let profile = compute_heading_profile(&times, &travel_dirs, heading);
        for (i, sample) in samples.iter_mut().enumerate() {
            sample.target_heading_rad = profile.headings_rad[i];
        }
    }

    #[test]
    fn heading_bake_preserves_reference_bits_across_modes_and_degenerate_samples() {
        use crate::rotation::RotationKeyframe;
        let keyframes = vec![
            RotationKeyframe {
                at_fraction: f64::NAN,
                angle_rad: -3.0,
                max_turn_rate_rad_s: Some(f64::NAN),
                max_turn_acceleration_rad_s2: None,
            },
            RotationKeyframe {
                at_fraction: 0.0,
                angle_rad: 3.0,
                max_turn_rate_rad_s: Some(0.7),
                max_turn_acceleration_rad_s2: None,
            },
            RotationKeyframe {
                at_fraction: 0.5,
                angle_rad: -3.0,
                max_turn_rate_rad_s: Some(-1.0),
                max_turn_acceleration_rad_s2: None,
            },
            RotationKeyframe {
                at_fraction: 0.5,
                angle_rad: 0.5,
                max_turn_rate_rad_s: Some(0.2),
                max_turn_acceleration_rad_s2: None,
            },
        ];
        let velocities = [
            Vector2d::new(0.0, 0.0),
            Vector2d::new(0.099999, 0.0),
            Vector2d::new(0.1, 0.0),
            Vector2d::new(-1.0, 0.0),
            Vector2d::new(0.0, -1.0),
            Vector2d::new(f64::NAN, 1.0),
            Vector2d::new(f64::INFINITY, 1.0),
        ];
        for n in [0, 1, 2, 17, 101] {
            for zero_times in [false, true] {
                let samples: Vec<_> = (0..n)
                    .map(|i| TrajectorySample {
                        time_s: if zero_times {
                            0.0
                        } else {
                            (i / 2) as f64 * 0.02
                        },
                        arc_length_m: i as f64 * 0.05,
                        position: Point2d::new(i as f64, 2.0),
                        velocity: velocities[i % velocities.len()],
                        acceleration: Vector2d::new(0.2, -0.3),
                        target_heading_rad: 42.0,
                    })
                    .collect();
                for start in [0.3, -0.0, std::f64::consts::PI, 31.0, f64::NAN] {
                    for face_travel in [false, true] {
                        for keyed in [false, true] {
                            for cap in [f64::INFINITY, 0.8] {
                                let heading = HeadingSpec {
                                    start_heading_rad: start,
                                    keyframes: if keyed { keyframes.clone() } else { Vec::new() },
                                    face_travel,
                                    max_angular_velocity_rad_s: cap,
                                    max_angular_acceleration_rad_s2: f64::INFINITY,
                                    initial_angular_velocity_rad_s: 0.0,
                                    no_narrow_turns: false,
                                    planned_aims: Vec::new(),
                                    rotation_locks: Vec::new(),
                                    free_heading: false,
                                    module_speed: None,
                                }
                                .normalized();
                                let mut expected = samples.clone();
                                reference_bake_headings(&mut expected, &heading);
                                let mut actual = samples.clone();
                                bake_headings(
                                    &mut actual,
                                    &heading,
                                    &mut TravelHeadings::default(),
                                );
                                for (a, b) in actual.iter().zip(expected.iter()) {
                                    assert_eq!(
                                        a.target_heading_rad.to_bits(),
                                        b.target_heading_rad.to_bits(),
                                        "n={n}, zero_times={zero_times}, heading={heading:?}"
                                    );
                                    assert_eq!(a.time_s.to_bits(), b.time_s.to_bits());
                                    assert_eq!(a.arc_length_m.to_bits(), b.arc_length_m.to_bits());
                                    assert_eq!(a.position.x_m.to_bits(), b.position.x_m.to_bits());
                                    assert_eq!(a.position.y_m.to_bits(), b.position.y_m.to_bits());
                                    assert_eq!(
                                        a.velocity.dx_m.to_bits(),
                                        b.velocity.dx_m.to_bits()
                                    );
                                    assert_eq!(
                                        a.velocity.dy_m.to_bits(),
                                        b.velocity.dy_m.to_bits()
                                    );
                                    assert_eq!(
                                        a.acceleration.dx_m.to_bits(),
                                        b.acceleration.dx_m.to_bits()
                                    );
                                    assert_eq!(
                                        a.acceleration.dy_m.to_bits(),
                                        b.acceleration.dy_m.to_bits()
                                    );
                                }
                            }
                        }
                    }
                }
            }
        }
    }

    #[test]
    fn waypoint_receipt_knot_times_keep_repeated_interior_occurrences() {
        let spline = Spline::fit_catmull_rom(&[
            Point2d::new(1.0, 4.0),
            Point2d::new(4.0, 6.0),
            Point2d::new(8.0, 4.0),
            Point2d::new(4.0, 6.0),
            Point2d::new(1.0, 4.0),
        ])
        .unwrap();
        let trajectory =
            Trajectory::build(&spline, simple_constraints(), 50, &HeadingSpec::hold(0.0));
        let times = trajectory
            .spline_knot_times_s(&[0, 1, 2, 3, 4], 50)
            .unwrap();
        assert!(
            times[3] > times[1],
            "the second interior visit follows the first: {times:?}"
        );
        for (knot, time) in times.iter().enumerate() {
            assert_eq!(
                time.to_bits(),
                trajectory.samples[knot * 50].time_s.to_bits()
            );
        }
    }

    #[test]
    fn waypoint_receipt_knot_times_keep_stationary_turn_time() {
        let position = Point2d::new(2.0, 5.0);
        let spline = Spline::fit_catmull_rom(&[position, position, position]).unwrap();
        let spec = HeadingSpec {
            start_heading_rad: 0.0,
            keyframes: vec![crate::rotation::RotationKeyframe {
                at_fraction: 1.0,
                angle_rad: std::f64::consts::FRAC_PI_2,
                max_turn_rate_rad_s: Some(0.5),
                max_turn_acceleration_rad_s2: None,
            }],
            face_travel: false,
            max_angular_velocity_rad_s: 0.5,
            max_angular_acceleration_rad_s2: f64::INFINITY,
            initial_angular_velocity_rad_s: 0.0,
            no_narrow_turns: false,
            planned_aims: Vec::new(),
            rotation_locks: Vec::new(),
            free_heading: false,
            module_speed: None,
        };
        let trajectory = Trajectory::build(&spline, simple_constraints(), 50, &spec);
        let times = trajectory.spline_knot_times_s(&[0, 1, 2], 50).unwrap();
        assert!(times[1] > 0.0 && times[2] > times[1], "{times:?}");
        assert_eq!(times[1].to_bits(), trajectory.samples[50].time_s.to_bits());
        assert_eq!(times[2].to_bits(), trajectory.samples[100].time_s.to_bits());
    }

    #[test]
    fn waypoint_receipt_knot_times_follow_crossing_retiming_and_leave_tail_separate() {
        let spline = Spline::fit_catmull_rom(&[
            Point2d::new(2.0, 5.0),
            Point2d::new(4.0, 5.0),
            Point2d::new(6.0, 5.0),
        ])
        .unwrap();
        let mut heading = HeadingSpec::hold(0.0);
        heading.max_angular_velocity_rad_s = 0.1;
        let mut trajectory = Trajectory::build(&spline, simple_constraints(), 50, &heading);
        let original_duration = trajectory.duration_s();
        trajectory
            .apply_crossing_headings(&[(50, 100, Some(1.0))], &heading)
            .unwrap();
        assert!(trajectory.duration_s() > original_duration);
        let times = trajectory.spline_knot_times_s(&[0, 1, 2], 50).unwrap();
        assert_eq!(times[1].to_bits(), trajectory.samples[50].time_s.to_bits());
        assert_eq!(times[2].to_bits(), trajectory.duration_s().to_bits());

        let short =
            Spline::fit_catmull_rom(&[Point2d::new(2.0, 5.0), Point2d::new(2.01, 5.0)]).unwrap();
        heading.keyframes.push(crate::rotation::RotationKeyframe {
            at_fraction: 1.0,
            angle_rad: 1.0,
            max_turn_rate_rad_s: Some(0.1),
            max_turn_acceleration_rad_s2: None,
        });
        let tail = Trajectory::build(&short, simple_constraints(), 50, &heading);
        let arrival = tail.spline_knot_times_s(&[1], 50).unwrap()[0];
        assert!(arrival < tail.duration_s());
        assert_eq!(arrival.to_bits(), tail.samples[50].time_s.to_bits());
        assert_eq!(tail.samples.len(), 52);
    }

    #[test]
    fn rotation_only_trajectory_reaches_the_authored_heading_with_a_real_timebase() {
        let position = Point2d::new(2.0, 5.0);
        let spline = Spline::fit_catmull_rom(&[position, position]).unwrap();
        for limit in [f64::INFINITY, 0.5, 2.0] {
            let spec = HeadingSpec {
                start_heading_rad: 0.0,
                keyframes: vec![crate::rotation::RotationKeyframe {
                    at_fraction: 1.0,
                    angle_rad: std::f64::consts::FRAC_PI_2,
                    max_turn_rate_rad_s: None,
                    max_turn_acceleration_rad_s2: None,
                }],
                face_travel: false,
                max_angular_velocity_rad_s: limit,
                max_angular_acceleration_rad_s2: f64::INFINITY,
                initial_angular_velocity_rad_s: 0.0,
                no_narrow_turns: false,
                planned_aims: Vec::new(),
                rotation_locks: Vec::new(),
                free_heading: false,
                module_speed: None,
            };
            let traj = Trajectory::build(&spline, simple_constraints(), 50, &spec);
            assert!(traj.duration_s().is_finite() && traj.duration_s() >= 0.02);
            if limit.is_finite() {
                assert!(traj.duration_s() >= std::f64::consts::FRAC_PI_2 / limit);
            }
            assert_relative_eq!(
                traj.heading_at(traj.duration_s()),
                std::f64::consts::FRAC_PI_2,
                epsilon = 1e-9
            );
            for i in 0..=100 {
                let t = traj.duration_s() * i as f64 / 100.0;
                let state = traj.sample(t);
                assert_eq!(state.position, position);
                assert_eq!(state.velocity, Vector2d::new(0.0, 0.0));
                assert!(
                    traj.heading_rate_from(t, state.target_heading_rad, 0.001)
                        .abs()
                        <= limit + 1e-9
                );
            }
        }
    }

    #[test]
    fn a_short_stopped_pose_finishes_its_capped_rotation_at_rest() {
        let spline =
            Spline::fit_catmull_rom(&[Point2d::new(2.0, 5.0), Point2d::new(2.01, 5.0)]).unwrap();
        let spec = HeadingSpec {
            start_heading_rad: 0.0,
            keyframes: vec![crate::rotation::RotationKeyframe {
                at_fraction: 1.0,
                angle_rad: std::f64::consts::FRAC_PI_2,
                max_turn_rate_rad_s: Some(0.2),
                max_turn_acceleration_rad_s2: None,
            }],
            face_travel: false,
            max_angular_velocity_rad_s: 0.5,
            max_angular_acceleration_rad_s2: f64::INFINITY,
            initial_angular_velocity_rad_s: 0.0,
            no_narrow_turns: false,
            planned_aims: Vec::new(),
            rotation_locks: Vec::new(),
            free_heading: false,
            module_speed: None,
        };
        let traj = Trajectory::build(&spline, simple_constraints(), 50, &spec);
        assert!(traj.duration_s() >= std::f64::consts::FRAC_PI_2 / 0.2);
        assert_relative_eq!(
            traj.heading_at(traj.duration_s()),
            std::f64::consts::FRAC_PI_2,
            epsilon = 1e-9
        );
        let tail = traj.sample(traj.duration_s() - 1.0);
        assert_relative_eq!(tail.position.x_m, 2.01, epsilon = 1e-12);
        assert_eq!(tail.velocity, Vector2d::new(0.0, 0.0));
        assert!(
            traj.heading_rate_from(traj.duration_s() - 1.0, tail.target_heading_rad, 0.02)
                .abs()
                <= 0.2 + 1e-9
        );
    }

    #[test]
    fn angular_tail_preserves_flow_through_and_zero_speed_infeasibility() {
        let spline =
            Spline::fit_catmull_rom(&[Point2d::new(2.0, 5.0), Point2d::new(2.01, 5.0)]).unwrap();
        let mut heading = HeadingSpec::hold(0.0);
        heading.keyframes.push(crate::rotation::RotationKeyframe {
            at_fraction: 1.0,
            angle_rad: std::f64::consts::FRAC_PI_2,
            max_turn_rate_rad_s: Some(0.2),
            max_turn_acceleration_rad_s2: None,
        });
        let mut constraints = simple_constraints();
        constraints.end_velocity_mps = 0.1;
        let through = Trajectory::build(&spline, constraints, 50, &heading);
        assert!(through.duration_s() < 1.0);
        assert!(through.sample(through.duration_s()).velocity.magnitude() > 0.0);
        constraints.end_velocity_mps = 0.0;
        constraints.max_velocity_mps = 0.0;
        let blocked = Trajectory::build(&spline, constraints, 50, &heading);
        assert_eq!(blocked.duration_s(), 0.0);
    }

    #[test]
    fn straight_line_trajectory_has_expected_duration() {
        // straight 10m path, max v = 5, max a = 2.
        // Accelerate 0 -> 5 over 2.5s = 6.25m
        // Decelerate 5 -> 0 over 2.5s = 6.25m (symmetric)
        // but that's 12.5m, more than the path length.
        // so it's actually a triangular profile: accel + decel = 10m total
        //   v_peak² = 2 * a * (distance / 2) = 2 * 2 * 5 = 20, v_peak ≈ 4.47 m/s
        //   time per half = v_peak / a ≈ 2.236 s, total ≈ 4.47 s
        let wps = [Point2d::new(0.0, 0.0), Point2d::new(10.0, 0.0)];
        let spline = Spline::fit_catmull_rom(&wps).unwrap();
        let traj = Trajectory::build(&spline, simple_constraints(), 50, &HeadingSpec::hold(0.0));

        assert_relative_eq!(traj.duration_s(), 4.472, epsilon = 0.05);
        assert_relative_eq!(traj.arc_length_m(), 10.0, epsilon = 0.01);
    }

    /// a leg with max velocity 0 yields a zero-duration trajectory that reports
    /// completion instantly, 4.8 m short of its target: with every ceiling at
    /// zero there is no speed to integrate and the time never advances, so the
    /// trajectory is over before it starts. `plan_route_with_head` rejects such
    /// a trajectory; this pins the shape it rejects.
    #[test]
    fn knot_caps_past_the_sample_grid_are_ignored_or_clamped_to_the_end() {
        let spline =
            Spline::fit_catmull_rom(&[Point2d::new(0.0, 0.0), Point2d::new(4.0, 0.0)]).unwrap();
        let heading = HeadingSpec::hold(0.0);
        let build = |points: &[(usize, f64)], intervals: &[(usize, usize, f64)]| {
            Trajectory::build_profiled(
                &spline,
                simple_constraints(),
                50,
                &[],
                PointSpeedCaps::Knots { points, intervals },
                None,
                &heading,
            )
        };
        let plain = Trajectory::build(&spline, simple_constraints(), 50, &heading);
        let ignored = build(&[(99, 0.0)], &[(99, 100, 0.1)]);
        assert_eq!(ignored.duration_s().to_bits(), plain.duration_s().to_bits());
        let in_range = build(&[(1, 0.0)], &[(0, 1, 0.5)]);
        let clamped = build(&[(1, 0.0), (usize::MAX, 0.0)], &[(0, 99, 0.5)]);
        assert!(in_range.duration_s() > plain.duration_s());
        assert_eq!(clamped.samples.len(), in_range.samples.len());
        for (a, b) in clamped.samples.iter().zip(&in_range.samples) {
            assert_eq!(a.time_s.to_bits(), b.time_s.to_bits());
            assert_eq!(a.velocity.dx_m.to_bits(), b.velocity.dx_m.to_bits());
        }
    }

    #[test]
    fn a_heading_outside_pi_reads_the_same_wrapped_value_everywhere() {
        let spline =
            Spline::fit_catmull_rom(&[Point2d::new(0.0, 0.0), Point2d::new(4.0, 0.0)]).unwrap();
        let traj = Trajectory::build(&spline, simple_constraints(), 50, &HeadingSpec::hold(31.0));
        let expected = wrap_pi(31.0);
        let duration = traj.duration_s();
        for t in [
            0.0,
            1e-9,
            duration * 0.5,
            duration - 1e-9,
            duration,
            f64::NAN,
        ] {
            assert_relative_eq!(traj.sample(t).target_heading_rad, expected, epsilon = 1e-12);
            assert_relative_eq!(traj.heading_at(t), expected, epsilon = 1e-12);
        }
    }

    #[test]
    fn apply_crossing_headings_rejects_malformed_windows() {
        let spline = Spline::fit_catmull_rom(&[
            Point2d::new(0.0, 0.0),
            Point2d::new(2.0, 0.0),
            Point2d::new(4.0, 0.0),
        ])
        .unwrap();
        let heading = HeadingSpec::hold(0.0);
        let base = Trajectory::build(&spline, simple_constraints(), 2, &heading);
        type Window = (usize, usize, Option<f64>);
        let rejected: [(&str, &[Window]); 5] = [
            (
                "entry before the previous exit",
                &[(2, 3, None), (1, 4, None)],
            ),
            ("exit before entry", &[(3, 2, None)]),
            ("exit past the grid", &[(2, 9, None)]),
            ("non-finite held heading", &[(1, 2, Some(f64::NAN))]),
            ("instant approach turn", &[(0, 1, Some(1.0))]),
        ];
        for (label, windows) in rejected {
            let mut trajectory = base.clone();
            assert!(
                trajectory
                    .apply_crossing_headings(windows, &heading)
                    .is_none(),
                "{label}"
            );
        }
        let mut accepted = base.clone();
        assert!(accepted
            .apply_crossing_headings(&[(2, 3, Some(0.5))], &heading)
            .is_some());

        // A time dilation cannot preserve a flow-through end's carry velocity.
        let slow = HeadingSpec::hold(0.0).with_max_angular_velocity(0.01);
        let carry = TrajectoryConstraints {
            end_velocity_mps: 1.0,
            ..simple_constraints()
        };
        let mut flowing = Trajectory::build(&spline, carry, 2, &slow);
        assert!(flowing
            .apply_crossing_headings(&[(2, 4, Some(1.0))], &slow)
            .is_none());
        let mut stopped = Trajectory::build(&spline, simple_constraints(), 2, &slow);
        let before = stopped.duration_s();
        assert!(stopped
            .apply_crossing_headings(&[(2, 4, Some(1.0))], &slow)
            .is_some());
        assert!(stopped.duration_s() > before);
    }

    #[test]
    fn closest_arc_within_clips_both_the_arc_and_the_distance() {
        let line = Trajectory::from_recorded(
            &[
                [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                [1.0, 4.0, 0.0, 0.0, 0.0, 0.0],
                [2.0, 8.0, 0.0, 0.0, 0.0, 0.0],
            ],
            4.0,
        )
        .unwrap();
        for (x, lo, hi, expected) in [
            (0.0, 1.0, 2.0, 1.0),
            (1.5, 1.0, 2.0, 1.5),
            (4.0, 1.0, 2.0, 2.0),
            (7.0, 3.0, 3.0, 3.0),
            (0.0, 4.0, 6.0, 4.0),
            (8.0, 2.0, 4.0, 4.0),
            (1.0, 3.0, 5.0, 3.0),
            (7.0, 3.0, 5.0, 5.0),
            (5.0, -2.0, -1.0, 0.0),
            (5.0, 9.0, 10.0, 8.0),
        ] {
            let (arc, distance) = line.closest_arc_within(x, 0.5, lo, hi);
            assert_eq!(arc, expected, "x={x}, window [{lo}, {hi}]");
            assert_relative_eq!(distance, (x - expected).hypot(0.5), epsilon = 1e-12);
        }
        let cold = line.closest_arc_within(3.0, 0.5, 0.0, line.arc_length_m());
        assert!(line.foot_chunks.get().is_none());
        assert_eq!(cold, line.closest_arc(3.0, 0.5));
        assert_eq!(
            cold,
            line.closest_arc_within(3.0, 0.5, 0.0, line.arc_length_m())
        );
        for (lo, hi) in [(f64::NAN, 1.0), (6.0, f64::NAN), (6.0, 1.0)] {
            assert_eq!(
                line.closest_arc_within(3.0, 0.5, lo, hi),
                line.closest_arc(3.0, 0.5)
            );
        }
    }

    #[test]
    fn closest_arc_within_ignores_an_excluded_arm_before_refining() {
        let line = Trajectory::from_recorded(
            &[
                [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                [1.0, 10.0, 0.0, 0.0, 0.0, 0.0],
                [2.0, 10.0, 1.0, 0.0, 0.0, 0.0],
                [3.0, 0.0, 1.0, 0.0, 0.0, 0.0],
            ],
            10.0,
        )
        .unwrap();
        assert_eq!(line.closest_arc_within(0.0, 0.0, 5.0, 21.0), (21.0, 1.0));
        assert_eq!(line.closest_arc_within(0.0, 1.0, 0.0, 16.0), (0.0, 1.0));
    }

    #[test]
    fn closest_arc_within_a_window_before_the_spline_start_holds_no_samples() {
        let spline =
            Spline::fit_catmull_rom(&[Point2d::new(0.0, 0.0), Point2d::new(4.0, 0.0)]).unwrap();
        let mut traj =
            Trajectory::build(&spline, simple_constraints(), 50, &HeadingSpec::hold(0.0));
        traj.prepend_stationary_heading(1.0, 1.0).unwrap();
        traj.prepend_stationary_heading(2.0, 1.0).unwrap();
        assert!(traj.spline_prefix_samples >= 2);
        for sample in &mut traj.samples {
            sample.arc_length_m += 1.0;
        }
        let (arc, distance) = traj.closest_arc_within(0.0, 0.0, 0.0, 0.5);
        assert_eq!(arc, 0.0);
        assert!(distance.is_infinite());
    }

    #[test]
    fn closest_arc_ignores_a_stationary_prefix_and_survives_nan_input() {
        let spline =
            Spline::fit_catmull_rom(&[Point2d::new(0.0, 0.0), Point2d::new(4.0, 0.0)]).unwrap();
        let mut traj =
            Trajectory::build(&spline, simple_constraints(), 50, &HeadingSpec::hold(0.0));
        let (arc_before, distance_before) = traj.closest_arc(0.03, 0.1);
        traj.prepend_stationary_heading(1.0, 1.0).unwrap();
        let (arc, distance) = traj.closest_arc(0.03, 0.1);
        assert_eq!(arc.to_bits(), arc_before.to_bits());
        assert_eq!(distance.to_bits(), distance_before.to_bits());
        // The foot point sits inside the first 0.08 m chord.
        assert!(arc > 0.0 && arc < 0.08, "{arc}");
        assert_relative_eq!(distance, 0.1, epsilon = 1e-9);

        assert_eq!(
            traj.closest_arc_within(0.03, 0.1, 0.0, f64::INFINITY),
            (arc, distance)
        );
        let (clipped, gap) = traj.closest_arc_within(0.03, 0.1, 0.04, 0.05);
        assert_eq!(clipped, 0.04);
        assert_relative_eq!(gap, 0.01_f64.hypot(0.1), epsilon = 1e-12);
        let (nan_arc, nan_distance) = traj.closest_arc(f64::NAN, 0.0);
        assert!(nan_arc.is_finite());
        assert!(nan_distance.is_infinite());
    }

    /// A bounded face-travel heading leads and trails the tangent through an
    /// S-bend's inflection, so at 20 and 40 rad/s² the route keeps the time
    /// it takes with no bound. The same S-curve turned half a turn about
    /// (8, 4), as the red alliance drives it, travels through headings on
    /// both sides of ±pi and takes the same time at every bound.
    #[test]
    fn a_bounded_face_travel_heading_bends_instead_of_slowing_the_route() {
        let blue = [
            Point2d::new(1.0, 2.0),
            Point2d::new(5.0, 6.0),
            Point2d::new(9.0, 2.0),
            Point2d::new(14.0, 6.0),
        ];
        let red = blue.map(|point| Point2d::new(16.0 - point.x_m, 8.0 - point.y_m));
        let constraints = TrajectoryConstraints {
            max_velocity_mps: 4.8,
            max_acceleration_mps2: 7.0,
            max_centripetal_mps2: 8.1,
            ..simple_constraints()
        };
        let facing = |points: &[Point2d; 4], alpha: f64| {
            let spline = Spline::fit_catmull_rom(points).unwrap();
            let start = (points[1].y_m - points[0].y_m).atan2(points[1].x_m - points[0].x_m);
            let heading = HeadingSpec::face_travel(start)
                .with_max_angular_velocity(6.0)
                .with_max_angular_acceleration(alpha);
            Trajectory::build(&spline, constraints, 50, &heading)
        };
        for alpha in [40.0, 20.0, 10.0] {
            let blue_route = facing(&blue, alpha);
            let red_route = facing(&red, alpha);
            assert!(
                (red_route.duration_s() - blue_route.duration_s()).abs()
                    <= 1e-6 * blue_route.duration_s(),
                "{alpha} rad/s²: red {} s against blue {} s",
                red_route.duration_s(),
                blue_route.duration_s()
            );
        }
        for points in [&blue, &red] {
            let free = facing(points, f64::INFINITY);
            for alpha in [40.0, 20.0] {
                let bounded = facing(points, alpha);
                assert!(bounded.has_bounded_heading());
                assert!(
                    bounded.duration_s() <= free.duration_s() * 1.001,
                    "{} s against {} s unbounded",
                    bounded.duration_s(),
                    free.duration_s()
                );
                for i in 0..=1000 {
                    let state = bounded.sample(bounded.duration_s() * i as f64 / 1000.0);
                    if state.velocity.magnitude() > 0.3 {
                        let travel = state.velocity.dy_m.atan2(state.velocity.dx_m);
                        let lead = wrap_pi(state.target_heading_rad - travel).abs();
                        assert!(lead <= FACE_TRAVEL_LEAD_RAD + 0.02, "{lead} rad off travel");
                    }
                }
            }
        }
    }

    /// the corpus robot's limits under a turn-rate cap: a 4.5 m/s leg, the
    /// 9.42 rad/s cap and the 12.57 rad/s^2 a binding writes with it
    fn capped_travel(points: &[Point2d], start_heading_rad: f64, capped: bool) -> Trajectory {
        let spline = Spline::fit_catmull_rom(points).unwrap();
        let constraints = TrajectoryConstraints {
            max_velocity_mps: 4.5,
            max_acceleration_mps2: 6.0,
            max_centripetal_mps2: 8.0,
            ..simple_constraints()
        };
        let heading = HeadingSpec::face_travel(start_heading_rad);
        let heading = if capped {
            heading
                .with_max_angular_velocity(9.42)
                .with_max_angular_acceleration(12.57)
        } else {
            heading
        };
        Trajectory::build(&spline, constraints, 50, &heading)
    }

    /// The largest angle between the planned heading and the travel heading
    /// after `from_s`, over samples moving faster than 0.3 m/s.
    fn worst_lead_after(trajectory: &Trajectory, from_s: f64) -> f64 {
        (0..=2000)
            .map(|i| trajectory.duration_s() * f64::from(i) / 2000.0)
            .filter(|&time_s| time_s >= from_s)
            .map(|time_s| trajectory.sample(time_s))
            .filter(|state| state.velocity.magnitude() > 0.3)
            .map(|state| {
                let travel = state.velocity.dy_m.atan2(state.velocity.dx_m);
                wrap_pi(state.target_heading_rad - travel).abs()
            })
            .fold(0.0, f64::max)
    }

    /// A leg that starts 2.1 rad off its travel turns onto it as it drives,
    /// within both angular caps, and keeps the time of the leg facing its
    /// travel from the start.
    #[test]
    fn a_bounded_start_turn_is_made_as_the_leg_drives() {
        let points = [
            Point2d::new(1.0, 1.0),
            Point2d::new(2.0, 1.0),
            Point2d::new(5.3, 1.0),
            Point2d::new(6.3, 1.0),
        ];
        let facing = capped_travel(&points, 0.0, false);
        let turned = capped_travel(&points, 2.1, true);
        let profile = turned.angular_profile.as_ref().expect("a bounded profile");
        assert!(profile.required_scale() <= 1.0 + 1e-9);
        assert!(
            turned.duration_s() <= facing.duration_s() * 1.01,
            "{} s against {} s facing the travel",
            turned.duration_s(),
            facing.duration_s()
        );
        assert!((turned.sample(0.0).target_heading_rad - 2.1).abs() < 1e-9);
        // a rest-to-rest 2.1 rad cubic turn takes sqrt(6 * 2.1 / 12.57) s
        let turn_s = (6.0 * 2.1 / 12.57_f64).sqrt();
        let lead = worst_lead_after(&turned, turn_s * 1.2);
        assert!(lead <= FACE_TRAVEL_LEAD_RAD + 1e-6, "{lead} rad off travel");
    }

    /// Within a [`StartTurnAtRest`] scope the same leg turns in place
    /// first, by the time-optimal rest-to-rest turn, and then drives the
    /// leg facing its travel.
    #[test]
    fn a_start_turn_at_rest_is_made_in_place_first() {
        let points = [
            Point2d::new(1.0, 1.0),
            Point2d::new(2.0, 1.0),
            Point2d::new(5.3, 1.0),
            Point2d::new(6.3, 1.0),
        ];
        let facing = capped_travel(&points, 0.0, true);
        let turned = {
            let _at_rest = StartTurnAtRest::begin();
            capped_travel(&points, 2.1, true)
        };
        assert!(start_turn_lags(), "the scope ends with its guard");
        // 2.1 rad is short of 9.42^2 / 12.57 rad, so the turn never
        // reaches the rate cap
        let turn_s = 2.0 * (2.1 / 12.57_f64).sqrt();
        assert!(
            (turned.duration_s() - facing.duration_s() - turn_s).abs() < 1e-6,
            "{} s against {} s facing the travel and a {turn_s} s turn",
            turned.duration_s(),
            facing.duration_s()
        );
        let at_rest = turned.sample(turn_s);
        let start = turned.sample(0.0).position;
        assert!(crate::geometry::distance(at_rest.position, start) < 1e-9);
        assert!(at_rest.target_heading_rad.abs() < 1e-6);
        assert!(worst_lead_after(&turned, turn_s) <= 1e-6);
    }

    /// A bend between two straights slows the leg only through the bend:
    /// it reaches the top speed of the leg facing its travel with no turn
    /// limit on both straights. The heading faces its travel within ten
    /// degrees through the quarter-turn bend, which slows the bend: 6.26 s
    /// against 4.40 s with no limit.
    #[test]
    fn a_bounded_face_travel_bend_slows_only_its_own_stretch() {
        let points = [
            Point2d::new(0.0, 1.0),
            Point2d::new(1.0, 1.0),
            Point2d::new(6.0, 1.0),
            Point2d::new(6.6, 1.6),
            Point2d::new(6.6, 6.6),
            Point2d::new(6.6, 7.6),
        ];
        let free = capped_travel(&points, 0.0, false);
        let capped = capped_travel(&points, 0.0, true);
        let profile = capped.angular_profile.as_ref().expect("a bounded profile");
        assert!(profile.required_scale() <= 1.0 + 1e-9);
        let top = |trajectory: &Trajectory, lower_y: bool| {
            trajectory
                .artifact_samples()
                .iter()
                .filter(|sample| (sample.position.y_m < 1.2) == lower_y)
                .map(|sample| sample.velocity.magnitude())
                .fold(0.0, f64::max)
        };
        for straight in [true, false] {
            assert!(
                top(&capped, straight) >= top(&free, straight) * 0.99,
                "{} m/s against {} m/s",
                top(&capped, straight),
                top(&free, straight)
            );
        }
        assert!(
            capped.duration_s() <= free.duration_s() * 1.5,
            "{} s against {} s",
            capped.duration_s(),
            free.duration_s()
        );
    }

    /// A crossing window on a bounded face-travel route holds its heading
    /// exactly from entry to exit, also when the profile goes through a
    /// sparse subset of the samples: the window's entry and exit stay anchors
    /// with zero rate. The windows start and end on odd samples, which the
    /// every-2nd spacing would skip. At 40 rad/s² the route with a window
    /// from sample 61 to 89 keeps its unbounded time, and none takes half as
    /// long again: the regular anchors next to a stop give way, so the
    /// heading settles into the window over a whole spacing.
    #[test]
    fn a_crossing_window_holds_its_heading_through_a_sparse_face_travel_profile() {
        let spline = Spline::fit_catmull_rom(&[
            Point2d::new(1.0, 2.0),
            Point2d::new(5.0, 6.0),
            Point2d::new(9.0, 2.0),
            Point2d::new(14.0, 6.0),
        ])
        .unwrap();
        let constraints = TrajectoryConstraints {
            max_velocity_mps: 4.8,
            max_acceleration_mps2: 7.0,
            max_centripetal_mps2: 8.1,
            ..simple_constraints()
        };
        let facing = |alpha: f64| {
            let heading = HeadingSpec::face_travel((6.0_f64 - 2.0).atan2(5.0 - 1.0))
                .with_max_angular_velocity(6.0)
                .with_max_angular_acceleration(alpha);
            (
                Trajectory::build(&spline, constraints, 50, &heading),
                heading,
            )
        };
        let unbounded = facing(f64::INFINITY).0.duration_s();
        for (entry, exit) in [(61, 89), (55, 95), (41, 67), (71, 103), (21, 33)] {
            for alpha in [40.0, 20.0, 10.0] {
                let (mut route, heading) = facing(alpha);
                route
                    .apply_crossing_headings(&[(entry, exit, None)], &heading)
                    .expect("the window fits");
                assert_bounded_angular_motion(&route, 6.0, alpha);
                let entry_time = route.samples[route.spline_sample_index(entry).unwrap()].time_s;
                let exit_time = route.samples[route.spline_sample_index(exit).unwrap()].time_s;
                let held = route.heading_at(entry_time);
                for i in 0..=400 {
                    let time = entry_time + (exit_time - entry_time) * i as f64 / 400.0;
                    let drift = wrap_pi(route.heading_at(time) - held).abs();
                    assert!(
                        drift < 1e-9,
                        "window {entry}-{exit} at {alpha} rad/s²: {drift} rad off at {time} s"
                    );
                    assert!(route.angular_velocity_at(time).abs() < 1e-9);
                }
                let limit = match (entry, exit, alpha) {
                    (61, 89, 40.0) => 1.001,
                    (_, _, 40.0) => 1.5,
                    _ => f64::INFINITY,
                };
                assert!(
                    route.duration_s() <= unbounded * limit,
                    "window {entry}-{exit} at {alpha} rad/s²: {} s against {unbounded} s",
                    route.duration_s()
                );
            }
        }
    }

    /// A crossing window that opens within one anchor spacing of the route's
    /// start leaves the start an anchor: a sparse face-travel profile begins
    /// at the route's start heading, at rest, and keeps its angular limits.
    #[test]
    fn a_crossing_window_next_to_the_start_keeps_the_start_an_anchor() {
        let spline = Spline::fit_catmull_rom(&[
            Point2d::new(1.0, 2.0),
            Point2d::new(5.0, 6.0),
            Point2d::new(9.0, 2.0),
            Point2d::new(14.0, 6.0),
        ])
        .unwrap();
        let constraints = TrajectoryConstraints {
            max_velocity_mps: 4.8,
            max_acceleration_mps2: 7.0,
            max_centripetal_mps2: 8.1,
            ..simple_constraints()
        };
        let start = (6.0_f64 - 2.0).atan2(5.0 - 1.0);
        for (entry, exit) in [(1, 13), (1, 29), (3, 21)] {
            for alpha in [40.0, 20.0, 10.0] {
                let heading = HeadingSpec::face_travel(start)
                    .with_max_angular_velocity(6.0)
                    .with_max_angular_acceleration(alpha);
                let mut route = Trajectory::build(&spline, constraints, 50, &heading);
                route
                    .apply_crossing_headings(&[(entry, exit, None)], &heading)
                    .expect("the window fits");
                let label = format!("window {entry}-{exit} at {alpha} rad/s²");
                assert!(
                    wrap_pi(route.heading_at(0.0) - start).abs() < 1e-12,
                    "{label}: starts at {} rad, not the start heading {start} rad",
                    route.heading_at(0.0)
                );
                assert!(route.angular_velocity_at(0.0).abs() < 1e-12, "{label}");
                assert_bounded_angular_motion(&route, 6.0, alpha);
            }
        }
    }

    /// The chunk-pruned search returns the same bits as a front-to-back scan
    /// of every sample, including on a path that doubles back over itself
    /// (equal distances to two arms) and after the samples change.
    #[test]
    fn closest_arc_matches_a_full_scan() {
        fn full_scan(traj: &Trajectory, x: f64, y: f64) -> (f64, f64) {
            let mut best_i = traj.spline_prefix_samples;
            let mut best_d2 = f64::INFINITY;
            for (i, s) in traj
                .samples
                .iter()
                .enumerate()
                .skip(traj.spline_prefix_samples)
            {
                let dx = s.position.x_m - x;
                let dy = s.position.y_m - y;
                let d2 = dx * dx + dy * dy;
                if d2 < best_d2 {
                    best_d2 = d2;
                    best_i = i;
                }
            }
            let lo = best_i.saturating_sub(1);
            let hi = (best_i + 1).min(traj.samples.len() - 1);
            let (arc, d2) = traj.refine_foot_squared(x, y, best_i, best_d2, lo, hi);
            (arc, d2.sqrt())
        }
        let routes = [
            vec![Point2d::new(0.0, 0.0), Point2d::new(4.0, 0.0)],
            vec![
                Point2d::new(1.0, 1.0),
                Point2d::new(6.0, 1.5),
                Point2d::new(8.0, 5.0),
                Point2d::new(3.0, 6.0),
                Point2d::new(1.0, 1.2),
            ],
            // out and back along the same line: every query ties two arms.
            vec![
                Point2d::new(0.0, 0.0),
                Point2d::new(5.0, 0.0),
                Point2d::new(5.0, 1e-9),
                Point2d::new(0.0, 1e-9),
            ],
        ];
        for waypoints in routes {
            let spline = Spline::fit_catmull_rom(&waypoints).unwrap();
            let mut traj =
                Trajectory::build(&spline, simple_constraints(), 50, &HeadingSpec::hold(0.0));
            for round in 0..2 {
                let mut seed = 0x9e37_79b9_7f4a_7c15_u64;
                for q in 0..2000 {
                    seed = seed
                        .wrapping_mul(6364136223846793005)
                        .wrapping_add(1442695040888963407);
                    let u = (seed >> 11) as f64 / (1u64 << 53) as f64;
                    let v = ((seed >> 7) & 0xffff) as f64 / 65535.0;
                    // on the grid of sample positions for some, off it for most.
                    let (x, y) = if q % 7 == 0 {
                        let s = traj.samples[q % traj.samples.len()].position;
                        (s.x_m, s.y_m)
                    } else {
                        (u * 14.0 - 3.0, v * 12.0 - 3.0)
                    };
                    let (arc, distance) = traj.closest_arc(x, y);
                    let (want_arc, want_distance) = full_scan(&traj, x, y);
                    assert_eq!(
                        arc.to_bits(),
                        want_arc.to_bits(),
                        "round {round} ({x}, {y})"
                    );
                    assert_eq!(distance.to_bits(), want_distance.to_bits());
                }
                for (x, y) in [(f64::NAN, 0.0), (f64::INFINITY, 1.0), (-1e300, 1e300)] {
                    let (arc, distance) = traj.closest_arc(x, y);
                    let (want_arc, want_distance) = full_scan(&traj, x, y);
                    assert_eq!(arc.to_bits(), want_arc.to_bits());
                    assert_eq!(distance.to_bits(), want_distance.to_bits());
                }
                // a stationary prefix inserts samples ahead of the grid.
                traj.prepend_stationary_heading(1.0, 1.0).unwrap();
            }
        }
    }

    #[test]
    fn two_pass_profile_respects_the_friction_ellipse_exactly() {
        let wps = [
            Point2d::new(0.0, 0.0),
            Point2d::new(4.0, 0.0),
            Point2d::new(6.0, 2.5),
            Point2d::new(6.0, 6.0),
        ];
        let spline = Spline::fit_catmull_rom(&wps).unwrap();
        let c = TrajectoryConstraints {
            max_velocity_mps: 5.0,
            max_acceleration_mps2: 6.0,
            max_centripetal_mps2: 8.1,
            start_velocity_mps: 0.0,
            end_velocity_mps: 0.0,
            max_steer_rate_radps: 0.0,
            mecanum: None,
            drive: None,
        };
        let samples = sample_spline(&spline, 120);
        let ceilings: Vec<f64> = samples
            .iter()
            .map(|s| {
                c.max_velocity_mps.min(curvature_limited_velocity(
                    s.curvature,
                    c.max_centripetal_mps2,
                ))
            })
            .collect();
        let v = velocity_profile(&samples, c, ceilings);
        let mut loaded = 0;
        for i in 1..samples.len() {
            let ds = samples[i].arc_length_m - samples[i - 1].arc_length_m;
            let a_tangential = (v[i] * v[i] - v[i - 1] * v[i - 1]) / (2.0 * ds);
            // An accelerating interval spends the budget at its upstream
            // speed and curvature; a braking interval at its downstream ones.
            let (speed, curvature) = if a_tangential >= 0.0 {
                (v[i - 1], samples[i].curvature)
            } else {
                (v[i], samples[i - 1].curvature)
            };
            let a_lateral = speed * speed * curvature;
            let demand = (a_tangential / c.max_acceleration_mps2).powi(2)
                + (a_lateral / c.max_centripetal_mps2).powi(2);
            assert!(demand <= 1.0 + 1e-9, "interval {i}: demand {demand}");
            if demand > 0.9 {
                loaded += 1;
            }
        }
        assert!(loaded > 0, "the route never loads the grip budget");
    }

    #[test]
    fn a_zero_velocity_ceiling_profiles_a_real_path_to_zero_duration() {
        let wps = [Point2d::new(0.0, 0.0), Point2d::new(4.8, 0.0)];
        let spline = Spline::fit_catmull_rom(&wps).unwrap();
        let degenerate = TrajectoryConstraints {
            max_velocity_mps: 0.0,
            max_acceleration_mps2: 4.0,
            max_centripetal_mps2: 6.0,
            start_velocity_mps: 0.0,
            end_velocity_mps: 0.0,
            max_steer_rate_radps: 0.0,
            mecanum: None,
            drive: None,
        };
        let traj = Trajectory::build(&spline, degenerate, 50, &HeadingSpec::hold(0.0));

        assert_eq!(traj.duration_s(), 0.0);
        assert_relative_eq!(traj.arc_length_m(), 4.8, epsilon = 0.01);
    }

    #[test]
    fn trajectory_starts_at_zero_velocity() {
        let wps = [Point2d::new(0.0, 0.0), Point2d::new(10.0, 0.0)];
        let spline = Spline::fit_catmull_rom(&wps).unwrap();
        let traj = Trajectory::build(&spline, simple_constraints(), 50, &HeadingSpec::hold(0.0));

        let state = traj.sample(0.0);
        assert_relative_eq!(state.velocity.dx_m, 0.0, epsilon = 1e-6);
        assert_relative_eq!(state.velocity.dy_m, 0.0, epsilon = 1e-6);
    }

    #[test]
    fn trajectory_ends_at_zero_velocity() {
        let wps = [Point2d::new(0.0, 0.0), Point2d::new(10.0, 0.0)];
        let spline = Spline::fit_catmull_rom(&wps).unwrap();
        let traj = Trajectory::build(&spline, simple_constraints(), 50, &HeadingSpec::hold(0.0));

        let state = traj.sample(traj.duration_s());
        assert_relative_eq!(state.velocity.dx_m, 0.0, epsilon = 1e-6);
        assert_relative_eq!(state.velocity.dy_m, 0.0, epsilon = 1e-6);
    }

    #[test]
    fn trajectory_starts_at_first_waypoint() {
        let wps = [Point2d::new(0.0, 0.0), Point2d::new(10.0, 0.0)];
        let spline = Spline::fit_catmull_rom(&wps).unwrap();
        let traj = Trajectory::build(&spline, simple_constraints(), 50, &HeadingSpec::hold(0.0));

        let state = traj.sample(0.0);
        assert_relative_eq!(state.position.x_m, 0.0);
        assert_relative_eq!(state.position.y_m, 0.0);
    }

    #[test]
    fn trajectory_ends_at_last_waypoint() {
        let wps = [Point2d::new(0.0, 0.0), Point2d::new(10.0, 0.0)];
        let spline = Spline::fit_catmull_rom(&wps).unwrap();
        let traj = Trajectory::build(&spline, simple_constraints(), 50, &HeadingSpec::hold(0.0));

        let state = traj.sample(traj.duration_s());
        assert_relative_eq!(state.position.x_m, 10.0, epsilon = 0.01);
        assert_relative_eq!(state.position.y_m, 0.0, epsilon = 0.01);
    }

    #[test]
    fn sample_and_heading_at_nan_time_return_the_start_state() {
        // Both NaN polarities degrade to the start state instead of reaching
        // the binary search.
        let wps = [Point2d::new(1.0, 2.0), Point2d::new(10.0, 0.0)];
        let spline = Spline::fit_catmull_rom(&wps).unwrap();
        let traj = Trajectory::build(&spline, simple_constraints(), 50, &HeadingSpec::hold(0.5));

        let start = traj.sample(0.0);
        for t in [f64::NAN, -f64::NAN] {
            let s = traj.sample(t);
            assert_relative_eq!(s.position.x_m, start.position.x_m);
            assert_relative_eq!(s.position.y_m, start.position.y_m);
            assert_relative_eq!(s.velocity.dx_m, start.velocity.dx_m);
            assert_relative_eq!(s.velocity.dy_m, start.velocity.dy_m);
            assert_relative_eq!(traj.heading_at(t), start.target_heading_rad);
        }
    }

    #[test]
    fn long_straight_line_hits_max_velocity() {
        // path longer than the accel+decel distance: must reach v_max
        // in the middle. Accel to 5 takes 6.25m, same for decel,
        // so a 20m path has a middle cruise segment at v_max.
        let wps = [Point2d::new(0.0, 0.0), Point2d::new(20.0, 0.0)];
        let spline = Spline::fit_catmull_rom(&wps).unwrap();
        let traj = Trajectory::build(&spline, simple_constraints(), 100, &HeadingSpec::hold(0.0));

        // sample at the midpoint in time, should be near max velocity
        let mid_state = traj.sample(traj.duration_s() / 2.0);
        let speed = mid_state.velocity.magnitude();
        assert_relative_eq!(speed, 5.0, epsilon = 0.1);
    }

    #[test]
    fn velocity_never_exceeds_config_max() {
        let wps = [
            Point2d::new(0.0, 0.0),
            Point2d::new(5.0, 0.0),
            Point2d::new(10.0, 0.0),
        ];
        let spline = Spline::fit_catmull_rom(&wps).unwrap();
        let traj = Trajectory::build(&spline, simple_constraints(), 50, &HeadingSpec::hold(0.0));

        // sample 100 points along the trajectory, every one's speed
        // must be at most max_velocity (+ a tiny float epsilon)
        let max_v = simple_constraints().max_velocity_mps;
        for i in 0..=100 {
            let t = traj.duration_s() * (i as f64) / 100.0;
            let state = traj.sample(t);
            let speed = state.velocity.magnitude();
            assert!(
                speed <= max_v + 1e-6,
                "speed {} exceeds max {} at t={}",
                speed,
                max_v,
                t
            );
        }
    }

    #[test]
    fn curvy_path_has_longer_duration_than_straight() {
        // an L-shaped path (going up then right) should take longer than
        // a straight diagonal of equal chord distance, because the robot
        // has to slow down through the corner.
        let straight_wps = [Point2d::new(0.0, 0.0), Point2d::new(10.0, 10.0)];
        let curvy_wps = [
            Point2d::new(0.0, 0.0),
            Point2d::new(0.0, 10.0),
            Point2d::new(10.0, 10.0),
        ];

        // use tight centripetal limit so the corner really does slow the robot
        let constraints = TrajectoryConstraints {
            max_velocity_mps: 5.0,
            max_acceleration_mps2: 2.0,
            max_centripetal_mps2: 3.0,
            start_velocity_mps: 0.0,
            end_velocity_mps: 0.0,
            max_steer_rate_radps: 0.0,
            mecanum: None,
            drive: None,
        };

        let straight_traj = Trajectory::build(
            &Spline::fit_catmull_rom(&straight_wps).unwrap(),
            constraints,
            50,
            &HeadingSpec::hold(0.0),
        );
        let curvy_traj = Trajectory::build(
            &Spline::fit_catmull_rom(&curvy_wps).unwrap(),
            constraints,
            50,
            &HeadingSpec::hold(0.0),
        );

        assert!(
            curvy_traj.duration_s() > straight_traj.duration_s(),
            "curvy path should take longer than straight (curvy={}, straight={})",
            curvy_traj.duration_s(),
            straight_traj.duration_s()
        );
    }

    #[test]
    fn steer_rate_cap_slows_tight_corners_and_is_opt_in() {
        // A tight travel-direction rate cap binds before the generous lateral limit.
        let wps = [
            Point2d::new(0.0, 0.0),
            Point2d::new(0.0, 5.0),
            Point2d::new(5.0, 5.0),
        ];
        let spline = Spline::fit_catmull_rom(&wps).unwrap();
        let base = TrajectoryConstraints {
            max_velocity_mps: 5.0,
            max_acceleration_mps2: 4.0,
            max_centripetal_mps2: 100.0, // far above the binding limit here
            start_velocity_mps: 0.0,
            end_velocity_mps: 0.0,
            max_steer_rate_radps: 0.0, // disabled
            mecanum: None,
            drive: None,
        };
        let steer_limited = TrajectoryConstraints {
            max_steer_rate_radps: 2.0, // rad/s, tight enough to bind in the corner
            ..base
        };

        let a = Trajectory::build(&spline, base, 60, &HeadingSpec::hold(0.0));
        let b = Trajectory::build(&spline, steer_limited, 60, &HeadingSpec::hold(0.0));

        // the cap must slow the corner (steer-rate binds before centripetal here).
        assert!(
            b.duration_s() > a.duration_s() + 0.1,
            "steer-rate cap should slow the corner: capped={}s vs uncapped={}s",
            b.duration_s(),
            a.duration_s()
        );

        // a disabled cap (0.0) is a no-op: identical to the baseline profile.
        let b_off = Trajectory::build(
            &spline,
            TrajectoryConstraints {
                max_steer_rate_radps: 0.0,
                ..base
            },
            60,
            &HeadingSpec::hold(0.0),
        );
        assert_relative_eq!(b_off.duration_s(), a.duration_s(), epsilon = 1e-9);
    }

    #[test]
    fn steer_rate_cap_bounds_interpolated_travel_direction() {
        let constraints = TrajectoryConstraints {
            max_velocity_mps: 5.0,
            max_acceleration_mps2: 10.0,
            max_centripetal_mps2: 20.0,
            start_velocity_mps: 0.0,
            end_velocity_mps: 0.0,
            max_steer_rate_radps: 0.4,
            mecanum: None,
            drive: None,
        };
        let mut failures = Vec::new();
        for ratio in [0.05, 0.5, 2.0] {
            for angle in [30.0_f64, 75.0, 120.0, 165.0] {
                let radians = angle.to_radians();
                let points = [
                    Point2d::new(0.0, 0.0),
                    Point2d::new(1.0, 0.0),
                    Point2d::new(1.0 + ratio * radians.cos(), ratio * radians.sin()),
                ];
                let spline = Spline::fit_catmull_rom(&points).unwrap();
                let trajectory =
                    Trajectory::build(&spline, constraints, 120, &HeadingSpec::hold(0.0));
                let dt = trajectory.duration_s() / 10000.0;
                let mut previous = trajectory.sample(0.0).velocity;
                let mut peak = 0.0_f64;
                for step in 1..=10000 {
                    let velocity = trajectory.sample(step as f64 * dt).velocity;
                    if velocity.magnitude().min(previous.magnitude()) > 0.01 {
                        let delta = wrap_pi(
                            velocity.dy_m.atan2(velocity.dx_m) - previous.dy_m.atan2(previous.dx_m),
                        );
                        peak = peak.max(delta.abs() / dt);
                    }
                    previous = velocity;
                }
                if peak > constraints.max_steer_rate_radps * 1.01 {
                    failures.push(format!("ratio={ratio},angle={angle},peak={peak}"));
                }
            }
        }
        assert!(
            failures.is_empty(),
            "{} failures: {}",
            failures.len(),
            failures.join("; ")
        );
    }

    #[test]
    fn interval_turn_rate_matches_the_velocity_derivative() {
        for angle in [0.0_f64, 1e-8, 0.2, 1.5, 3.0, std::f64::consts::PI - 1e-6] {
            let (sine, cosine) = angle.sin_cos();
            for first in [0.001, 0.1, 1.0, 5.0] {
                for second in [0.001, 0.1, 1.0, 5.0] {
                    let distance = 0.17;
                    let duration = 2.0 * distance / (first + second);
                    let delta = Vector2d::new(second * cosine - first, second * sine);
                    let projection = if delta.magnitude() > 0.0 {
                        (-first * delta.dx_m / delta.magnitude().powi(2)).clamp(0.0, 1.0)
                    } else {
                        0.0
                    };
                    let velocity =
                        Vector2d::new(first + projection * delta.dx_m, projection * delta.dy_m);
                    let acceleration = delta.scale(1.0 / duration);
                    let expected = (velocity.dx_m * acceleration.dy_m
                        - velocity.dy_m * acceleration.dx_m)
                        .abs()
                        / velocity.magnitude().powi(2);
                    let actual = interval_turn_rate(distance, cosine, sine, first, second);
                    assert_relative_eq!(actual, expected, max_relative = 1e-9, epsilon = 1e-12);
                }
            }
        }
        assert_eq!(interval_turn_rate(1.0, 0.0, 1.0, 0.0, 3.0), 0.0);
        assert_eq!(interval_turn_rate(1.0, 0.0, 1.0, 3.0, 0.0), 0.0);
        assert_eq!(interval_turn_rate(1.0, -1.0, 0.0, 2.0, 3.0), 0.0);
        assert_eq!(interval_turn_rate(0.0, 1.0, 0.0, 2.0, 2.0), 0.0);
        assert!(interval_turn_rate(0.0, 0.0, 1.0, 2.0, 2.0).is_infinite());
    }

    #[test]
    fn steering_interval_caps_preserve_starts_stops_and_collinear_reversals() {
        for directions in [[1.0, 1.0], [1.0, -1.0], [-1.0, 1.0]] {
            let samples = [
                SpatialSample {
                    position: Point2d::new(0.0, 0.0),
                    tangent: Vector2d::new(directions[0], 0.0),
                    curvature: 0.0,
                    arc_length_m: 0.0,
                    unit: Vector2d::new(0.0, 0.0),
                    length: 0.0,
                }
                .with_unit(),
                SpatialSample {
                    position: Point2d::new(1.0, 0.0),
                    tangent: Vector2d::new(directions[1], 0.0),
                    curvature: 0.0,
                    arc_length_m: 1.0,
                    unit: Vector2d::new(0.0, 0.0),
                    length: 0.0,
                }
                .with_unit(),
            ];
            for original in [[0.0, 3.0], [3.0, 0.0], [2.0, 3.0]] {
                let constraints = TrajectoryConstraints::defaults();
                let mut reference = original;
                reference_interval_profile(&samples, constraints, &mut reference);
                for rate in [0.0, -1.0, f64::NAN, f64::INFINITY, 0.4] {
                    let mut actual = original;
                    constrain_velocity_intervals(
                        &samples,
                        TrajectoryConstraints {
                            max_steer_rate_radps: rate,
                            ..constraints
                        },
                        &mut actual,
                    );
                    assert_eq!(actual.map(f64::to_bits), reference.map(f64::to_bits));
                }
            }
        }
    }

    #[test]
    fn steering_interval_caps_hold_on_seeded_uneven_grids() {
        let mut seed = 0xa91e_3572_u64;
        let mut random = || {
            seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1);
            (seed >> 11) as f64 / ((1_u64 << 53) as f64)
        };
        for count in [2, 10, 100] {
            for _ in 0..100 {
                let constraints = TrajectoryConstraints {
                    max_acceleration_mps2: 0.1 + 15.0 * random(),
                    max_centripetal_mps2: 0.1 + 15.0 * random(),
                    max_steer_rate_radps: 0.1 + 5.0 * random(),
                    ..TrajectoryConstraints::defaults()
                };
                let mut arc = 0.0;
                let samples: Vec<_> = (0..count)
                    .map(|_| {
                        arc += 0.001 + random();
                        let (sine, cosine) = (random() * std::f64::consts::TAU).sin_cos();
                        SpatialSample {
                            position: Point2d::new(arc, 0.0),
                            tangent: Vector2d::new(cosine, sine),
                            curvature: 0.0,
                            arc_length_m: arc,
                            unit: Vector2d::new(0.0, 0.0),
                            length: 0.0,
                        }
                        .with_unit()
                    })
                    .collect();
                let original: Vec<_> = (0..count).map(|_| 5.0 * random()).collect();
                let mut actual = original.clone();
                constrain_velocity_intervals(&samples, constraints, &mut actual);
                for (speed, ceiling) in actual.iter().zip(&original) {
                    assert!(speed.is_finite() && *speed >= 0.0 && speed <= ceiling);
                }
                for i in 1..count {
                    let a = samples[i - 1].tangent;
                    let b = samples[i].tangent;
                    let distance = samples[i].arc_length_m - samples[i - 1].arc_length_m;
                    let cosine = a.dx_m * b.dx_m + a.dy_m * b.dy_m;
                    let sine = a.dx_m * b.dy_m - a.dy_m * b.dx_m;
                    assert!(
                        interval_turn_rate(distance, cosine, sine, actual[i - 1], actual[i])
                            <= constraints.max_steer_rate_radps * (1.0 + 1e-8)
                    );
                    assert!(
                        interval_acceleration_demand(
                            distance,
                            cosine,
                            sine,
                            actual[i - 1],
                            actual[i],
                            1.0 / constraints.max_acceleration_mps2.powi(2),
                            1.0 / constraints.max_centripetal_mps2.powi(2)
                        ) <= 1.0 + 1e-8
                    );
                }
                for rate in [0.0, -1.0, f64::NAN, f64::INFINITY] {
                    let mut expected = original.clone();
                    let disabled = TrajectoryConstraints {
                        max_steer_rate_radps: rate,
                        ..constraints
                    };
                    reference_interval_profile(&samples, disabled, &mut expected);
                    let mut off = original.clone();
                    constrain_velocity_intervals(&samples, disabled, &mut off);
                    assert!(off
                        .iter()
                        .zip(&expected)
                        .all(|(a, b)| a.to_bits() == b.to_bits()));
                }
            }
        }
    }

    #[test]
    fn public_heading_sample_preserves_deadlines_between_spatial_samples() {
        let spline =
            Spline::fit_catmull_rom(&[Point2d::new(0.0, 0.0), Point2d::new(2.0, 0.0)]).unwrap();
        let heading = HeadingSpec {
            keyframes: vec![
                crate::rotation::RotationKeyframe {
                    at_fraction: 0.1,
                    angle_rad: 0.8,
                    max_turn_rate_rad_s: None,
                    max_turn_acceleration_rad_s2: None,
                },
                crate::rotation::RotationKeyframe {
                    at_fraction: 0.2,
                    angle_rad: -0.4,
                    max_turn_rate_rad_s: None,
                    max_turn_acceleration_rad_s2: None,
                },
                crate::rotation::RotationKeyframe {
                    at_fraction: 1.0,
                    angle_rad: 0.2,
                    max_turn_rate_rad_s: None,
                    max_turn_acceleration_rad_s2: None,
                },
            ],
            ..HeadingSpec::hold(0.0)
        };
        for density in [2, 17, 120] {
            let trajectory = Trajectory::build(
                &spline,
                TrajectoryConstraints {
                    max_velocity_mps: 1.0,
                    start_velocity_mps: 1.0,
                    end_velocity_mps: 1.0,
                    ..TrajectoryConstraints::defaults()
                },
                density,
                &heading,
            );
            for target in &heading.keyframes {
                let time = target.at_fraction * trajectory.duration_s();
                assert_relative_eq!(
                    trajectory.heading_at(time),
                    target.angle_rad,
                    epsilon = 1e-12
                );
                assert_relative_eq!(
                    trajectory.sample(time).target_heading_rad,
                    target.angle_rad,
                    epsilon = 1e-12
                );
            }
        }
    }

    #[test]
    fn heading_event_grid_preserves_capped_arrival_and_translation() {
        let spline =
            Spline::fit_catmull_rom(&[Point2d::new(0.0, 0.0), Point2d::new(4.0, 0.0)]).unwrap();
        let constraints = TrajectoryConstraints {
            max_velocity_mps: 1.0,
            start_velocity_mps: 1.0,
            end_velocity_mps: 1.0,
            ..TrajectoryConstraints::defaults()
        };
        let heading = HeadingSpec {
            keyframes: vec![crate::rotation::RotationKeyframe {
                at_fraction: 0.1,
                angle_rad: 1.0,
                max_turn_rate_rad_s: Some(1.0),
                max_turn_acceleration_rad_s2: None,
            }],
            ..HeadingSpec::hold(0.0)
        };
        for density in [2, 17, 120] {
            let baseline =
                Trajectory::build(&spline, constraints, density, &HeadingSpec::hold(0.0));
            let actual = Trajectory::build(&spline, constraints, density, &heading);
            assert_eq!(
                actual.duration_s().to_bits(),
                baseline.duration_s().to_bits()
            );
            for step in 0..=1000 {
                let time = actual.duration_s() * step as f64 / 1000.0;
                let sample = actual.sample(time);
                let reference = baseline.sample(time);
                assert_relative_eq!(sample.target_heading_rad, time.min(1.0), epsilon = 1e-12);
                assert_relative_eq!(
                    actual.heading_at(time),
                    sample.target_heading_rad,
                    epsilon = 1e-12
                );
                assert_relative_eq!(sample.position.x_m, reference.position.x_m, epsilon = 1e-12);
                assert_relative_eq!(
                    sample.velocity.dx_m,
                    reference.velocity.dx_m,
                    epsilon = 1e-12
                );
                assert_relative_eq!(
                    sample.acceleration.dx_m,
                    reference.acceleration.dx_m,
                    epsilon = 1e-12
                );
            }
        }
    }

    #[test]
    fn heading_event_grid_keeps_knot_crossing_and_prefix_indices() {
        let spline = Spline::fit_catmull_rom(&[
            Point2d::new(0.0, 0.0),
            Point2d::new(2.0, 0.0),
            Point2d::new(4.0, 0.0),
        ])
        .unwrap();
        let heading = HeadingSpec {
            keyframes: vec![crate::rotation::RotationKeyframe {
                at_fraction: 0.13,
                angle_rad: 0.8,
                max_turn_rate_rad_s: None,
                max_turn_acceleration_rad_s2: None,
            }],
            ..HeadingSpec::hold(0.0)
        };
        let base = Trajectory::build(
            &spline,
            TrajectoryConstraints::defaults(),
            2,
            &HeadingSpec::hold(0.0),
        );
        let mut actual = Trajectory::build(&spline, TrajectoryConstraints::defaults(), 2, &heading);
        assert!(!actual.spline_sample_indices.is_empty());
        let times = base.spline_knot_times_s(&[0, 1, 2], 2).unwrap();
        assert_eq!(actual.spline_knot_times_s(&[0, 1, 2], 2).unwrap(), times);
        let crossing_start = base.samples[2].time_s;
        let crossing_end = base.samples[3].time_s;
        actual
            .apply_crossing_headings(&[(2, 3, Some(0.3))], &heading)
            .unwrap();
        for step in 0..=20 {
            let time = crossing_start + (crossing_end - crossing_start) * step as f64 / 20.0;
            assert_relative_eq!(actual.heading_at(time), 0.3, epsilon = 1e-12);
        }
        let prefix = actual.prepend_stationary_heading(-0.5, 1.0).unwrap();
        assert_relative_eq!(prefix, 0.5, epsilon = 1e-12);
        let prefixed_times = actual.spline_knot_times_s(&[0, 1, 2], 2).unwrap();
        assert_eq!(prefixed_times[0], 0.0);
        for index in 1..times.len() {
            assert_relative_eq!(
                prefixed_times[index],
                times[index] + prefix,
                epsilon = 1e-12
            );
        }
        assert_relative_eq!(
            actual.heading_at(crossing_start + prefix),
            0.3,
            epsilon = 1e-12
        );
    }

    #[test]
    fn hold_and_end_heading_events_leave_the_sample_grid_unchanged() {
        let spline =
            Spline::fit_catmull_rom(&[Point2d::new(0.0, 0.0), Point2d::new(2.0, 1.0)]).unwrap();
        let mut end = HeadingSpec::hold(0.3);
        end.keyframes.push(crate::rotation::RotationKeyframe {
            at_fraction: 1.0,
            angle_rad: 0.9,
            max_turn_rate_rad_s: None,
            max_turn_acceleration_rad_s2: None,
        });
        for heading in [HeadingSpec::hold(0.3), end, HeadingSpec::face_travel(0.0)] {
            let actual =
                Trajectory::build(&spline, TrajectoryConstraints::defaults(), 17, &heading);
            assert!(actual.spline_sample_indices.is_empty());
            let mut samples = actual.samples.clone();
            assert!(insert_heading_events(&mut samples, &heading).is_empty());
            assert_eq!(samples.len(), actual.samples.len());
            for (first, second) in samples.iter().zip(&actual.samples) {
                let bits = |s: &TrajectorySample| {
                    [
                        s.time_s,
                        s.arc_length_m,
                        s.position.x_m,
                        s.position.y_m,
                        s.velocity.dx_m,
                        s.velocity.dy_m,
                        s.acceleration.dx_m,
                        s.acceleration.dy_m,
                        s.target_heading_rad,
                    ]
                    .map(f64::to_bits)
                };
                assert_eq!(bits(first), bits(second));
            }
        }
    }

    #[test]
    fn sampling_outside_time_range_clamps() {
        let wps = [Point2d::new(0.0, 0.0), Point2d::new(10.0, 0.0)];
        let spline = Spline::fit_catmull_rom(&wps).unwrap();
        let traj = Trajectory::build(&spline, simple_constraints(), 50, &HeadingSpec::hold(0.0));

        let before = traj.sample(-5.0);
        assert_relative_eq!(before.position.x_m, 0.0);
        assert_relative_eq!(before.velocity.magnitude(), 0.0);

        let after = traj.sample(traj.duration_s() + 5.0);
        assert_relative_eq!(after.position.x_m, 10.0, epsilon = 0.01);
        assert_relative_eq!(after.velocity.magnitude(), 0.0);
    }

    #[test]
    fn arc_length_monotonically_increases_with_time() {
        // sanity check: arc_length_m should never decrease as t increases.
        let wps = [
            Point2d::new(0.0, 0.0),
            Point2d::new(5.0, 2.0),
            Point2d::new(10.0, -1.0),
            Point2d::new(15.0, 3.0),
        ];
        let spline = Spline::fit_catmull_rom(&wps).unwrap();
        let traj = Trajectory::build(&spline, simple_constraints(), 50, &HeadingSpec::hold(0.0));

        let mut prev_arc = -1.0;
        for i in 0..=50 {
            let t = traj.duration_s() * (i as f64) / 50.0;
            let state = traj.sample(t);
            assert!(
                state.arc_length_m >= prev_arc - 1e-9,
                "arc length decreased from {} to {} at t={}",
                prev_arc,
                state.arc_length_m,
                t
            );
            prev_arc = state.arc_length_m;
        }
    }

    #[test]
    fn velocity_direction_follows_path() {
        // on a straight path going +X, velocity should always point in +X.
        let wps = [Point2d::new(0.0, 0.0), Point2d::new(10.0, 0.0)];
        let spline = Spline::fit_catmull_rom(&wps).unwrap();
        let traj = Trajectory::build(&spline, simple_constraints(), 50, &HeadingSpec::hold(0.0));

        // sample in the middle where speed is nonzero
        let mid = traj.sample(traj.duration_s() / 2.0);
        assert!(mid.velocity.dx_m > 0.0, "should be moving in +X");
        assert_relative_eq!(mid.velocity.dy_m, 0.0, epsilon = 0.05);
    }

    #[test]
    fn differential_straight_line_matches_holonomic() {
        // on a straight path (κ = 0) the differential wheel cap is inactive, so
        // the profile matches the ordinary build.
        let wps = [Point2d::new(0.0, 0.0), Point2d::new(10.0, 0.0)];
        let spline = Spline::fit_catmull_rom(&wps).unwrap();
        let c = simple_constraints();
        let holo = Trajectory::build(&spline, c, 50, &HeadingSpec::hold(0.0));
        let diff = Trajectory::build_differential(
            &spline,
            c,
            50,
            &[],
            0.6,
            &HeadingSpec::face_travel(0.0),
        );
        assert_relative_eq!(diff.duration_s(), holo.duration_s(), epsilon = 1e-9);
    }

    #[test]
    fn differential_slows_through_curves() {
        // a wiggly path with the centripetal cap effectively disabled: the
        // differential wheel-speed cap alone should still slow the chassis in
        // the curves, making the tank trajectory take longer than the holonomic.
        let wps = [
            Point2d::new(0.0, 0.0),
            Point2d::new(2.0, 2.0),
            Point2d::new(4.0, -2.0),
            Point2d::new(6.0, 2.0),
            Point2d::new(8.0, 0.0),
        ];
        let spline = Spline::fit_catmull_rom(&wps).unwrap();
        let c = TrajectoryConstraints {
            max_velocity_mps: 4.0,
            max_acceleration_mps2: 3.0,
            max_centripetal_mps2: 1.0e6, // disable the centripetal cap
            start_velocity_mps: 0.0,
            end_velocity_mps: 0.0,
            max_steer_rate_radps: 0.0,
            mecanum: None,
            drive: None,
        };
        let holo = Trajectory::build(&spline, c, 60, &HeadingSpec::hold(0.0));
        let diff = Trajectory::build_differential(
            &spline,
            c,
            60,
            &[],
            0.6,
            &HeadingSpec::face_travel(0.0),
        );
        assert!(
            diff.duration_s() > holo.duration_s() + 0.05,
            "differential should be slower through curves (diff={}, holo={})",
            diff.duration_s(),
            holo.duration_s()
        );
        // peak chassis speed stays under the wheel cap (≤ max_velocity).
        for i in 0..=200 {
            let t = diff.duration_s() * (i as f64) / 200.0;
            assert!(diff.sample(t).velocity.magnitude() <= 4.0 + 1e-6);
        }
    }

    #[test]
    fn speed_zone_caps_velocity_on_terrain() {
        // a long straight path with a speed zone (a "bump") across x∈[8,12].
        let wps = [Point2d::new(0.0, 0.0), Point2d::new(20.0, 0.0)];
        let spline = Spline::fit_catmull_rom(&wps).unwrap();
        let zone = Shape::Rectangle {
            min: Point2d::new(8.0, -1.0),
            max: Point2d::new(12.0, 1.0),
        };
        let traj = Trajectory::build_with_speed_zones(
            &spline,
            simple_constraints(),
            50,
            &[(zone, 1.5)],
            &HeadingSpec::hold(0.0),
        );

        let mut max_in_zone = 0.0_f64;
        let mut max_overall = 0.0_f64;
        for i in 0..=400 {
            let t = traj.duration_s() * (i as f64) / 400.0;
            let st = traj.sample(t);
            let speed = (st.velocity.dx_m.powi(2) + st.velocity.dy_m.powi(2)).sqrt();
            max_overall = max_overall.max(speed);
            // sample well inside the zone (away from the entry/exit ramps).
            if st.position.x_m >= 9.0 && st.position.x_m <= 11.0 {
                max_in_zone = max_in_zone.max(speed);
            }
        }
        assert!(
            max_in_zone <= 1.5 + 0.05,
            "speed inside the zone ({:.2}) should be capped at 1.5",
            max_in_zone
        );
        assert!(
            max_overall > 2.0,
            "off-zone speed ({:.2}) should exceed the cap",
            max_overall
        );
    }

    #[test]
    fn friction_budget_trades_lateral_for_longitudinal() {
        let max_a = 6.0;
        let max_c = 8.1;
        // no curvature -> full longitudinal budget.
        assert_relative_eq!(
            longitudinal_accel_budget(max_a, max_c, 3.0, 0.0),
            max_a,
            epsilon = 1e-9
        );
        // at the centripetal limit (a_lat = v²κ = max_c) -> no budget left.
        // v=3 => κ = max_c / 9 spends the whole lateral axis.
        assert!(longitudinal_accel_budget(max_a, max_c, 3.0, max_c / 9.0) < 1e-6);
        // half the lateral budget => a_long = max_a·√(1−0.25).
        assert_relative_eq!(
            longitudinal_accel_budget(max_a, max_c, 3.0, 0.5 * max_c / 9.0),
            max_a * 0.75_f64.sqrt(),
            epsilon = 1e-9
        );
        // Monotonic: more speed (more lateral accel at fixed κ) => less budget.
        assert!(
            longitudinal_accel_budget(max_a, max_c, 4.0, 0.3)
                < longitudinal_accel_budget(max_a, max_c, 2.0, 0.3)
        );
    }

    #[test]
    fn curved_path_stays_within_friction_ellipse() {
        // Test a curved path with the friction-limited defaults. Decompose each
        // sample's acceleration into tangential and normal components and check
        // that their combined demand stays within the grip ellipse. Independent
        // caps alone could let a curve-entry sample exceed it.
        let wps = [
            Point2d::new(0.0, 0.0),
            Point2d::new(4.0, 0.0),
            Point2d::new(6.0, 2.5),
            Point2d::new(6.0, 6.0),
        ];
        let spline = Spline::fit_catmull_rom(&wps).unwrap();
        let c = TrajectoryConstraints {
            max_velocity_mps: 5.0,
            max_acceleration_mps2: 6.0,
            max_centripetal_mps2: 8.1,
            start_velocity_mps: 0.0,
            end_velocity_mps: 0.0,
            max_steer_rate_radps: 0.0,
            mecanum: None,
            drive: None,
        };
        let traj = Trajectory::build(&spline, c, 120, &HeadingSpec::hold(0.0));
        for s in &traj.samples {
            let v = s.velocity.magnitude();
            if v < 1e-3 {
                continue;
            }
            let vhat = Vector2d::new(s.velocity.dx_m / v, s.velocity.dy_m / v);
            let a_tan = s.acceleration.dx_m * vhat.dx_m + s.acceleration.dy_m * vhat.dy_m;
            let a_nx = s.acceleration.dx_m - a_tan * vhat.dx_m;
            let a_ny = s.acceleration.dy_m - a_tan * vhat.dy_m;
            let a_norm = (a_nx * a_nx + a_ny * a_ny).sqrt();
            let demand = (a_tan / c.max_acceleration_mps2).powi(2)
                + (a_norm / c.max_centripetal_mps2).powi(2);
            // Allow slack for finite-difference accel noise at sample boundaries.
            assert!(
                demand <= 1.35,
                "friction demand {demand:.3} exceeded the grip ellipse at v={v:.2}"
            );
        }
    }

    #[test]
    fn build_bakes_the_heading_profile_into_samples() {
        let wps = [Point2d::new(0.0, 0.0), Point2d::new(5.0, 0.0)];
        let spline = Spline::fit_catmull_rom(&wps).unwrap();
        let spec = crate::rotation::HeadingSpec {
            start_heading_rad: 0.0,
            keyframes: vec![crate::rotation::RotationKeyframe {
                at_fraction: 1.0,
                angle_rad: std::f64::consts::FRAC_PI_2,
                max_turn_rate_rad_s: None,
                max_turn_acceleration_rad_s2: None,
            }],
            face_travel: false,
            max_angular_velocity_rad_s: f64::INFINITY,
            max_angular_acceleration_rad_s2: f64::INFINITY,
            initial_angular_velocity_rad_s: 0.0,
            no_narrow_turns: false,
            planned_aims: Vec::new(),
            rotation_locks: Vec::new(),
            free_heading: false,
            module_speed: None,
        };
        let traj = Trajectory::build(&spline, simple_constraints(), 50, &spec);
        let start = traj.sample(0.0);
        let end = traj.sample(traj.duration_s());
        assert!((start.target_heading_rad - 0.0).abs() < 1e-3);
        assert!((end.target_heading_rad - std::f64::consts::FRAC_PI_2).abs() < 1e-2);
    }

    #[test]
    fn build_normalizes_out_of_range_keyframe_fraction() {
        // A fraction outside [0, 1] clamps to 1.0, so the target is reached by
        // the end of the segment.
        let wps = [Point2d::new(0.0, 0.0), Point2d::new(4.0, 0.0)];
        let spline = Spline::fit_catmull_rom(&wps).unwrap();
        let spec = crate::rotation::HeadingSpec {
            start_heading_rad: 0.0,
            keyframes: vec![crate::rotation::RotationKeyframe {
                at_fraction: 1.5, // out of range; must clamp to 1.0
                angle_rad: 1.0,
                max_turn_rate_rad_s: None,
                max_turn_acceleration_rad_s2: None,
            }],
            face_travel: false,
            max_angular_velocity_rad_s: f64::INFINITY,
            max_angular_acceleration_rad_s2: f64::INFINITY,
            initial_angular_velocity_rad_s: 0.0,
            no_narrow_turns: false,
            planned_aims: Vec::new(),
            rotation_locks: Vec::new(),
            free_heading: false,
            module_speed: None,
        };
        let traj = Trajectory::build(&spline, simple_constraints(), 50, &spec);
        let end = traj.sample(traj.duration_s());
        assert!(
            (end.target_heading_rad - 1.0).abs() < 1e-2,
            "fraction 1.5 must clamp to 1.0 so the target is reached by the end, got {}",
            end.target_heading_rad
        );
    }

    fn rotating_trajectory(angle_rad: f64) -> Trajectory {
        let wps = [Point2d::new(0.0, 0.0), Point2d::new(5.0, 0.0)];
        let spline = Spline::fit_catmull_rom(&wps).unwrap();
        let spec = crate::rotation::HeadingSpec {
            start_heading_rad: 0.0,
            keyframes: vec![crate::rotation::RotationKeyframe {
                at_fraction: 1.0,
                angle_rad,
                max_turn_rate_rad_s: None,
                max_turn_acceleration_rad_s2: None,
            }],
            face_travel: false,
            max_angular_velocity_rad_s: f64::INFINITY,
            max_angular_acceleration_rad_s2: f64::INFINITY,
            initial_angular_velocity_rad_s: 0.0,
            no_narrow_turns: false,
            planned_aims: Vec::new(),
            rotation_locks: Vec::new(),
            free_heading: false,
            module_speed: None,
        };
        Trajectory::build(&spline, simple_constraints(), 50, &spec)
    }

    #[test]
    fn heading_at_matches_sample_heading() {
        // heading_at is a lightweight sample(): it must agree with sample()'s
        // target_heading_rad at arbitrary interior times.
        let traj = rotating_trajectory(1.0);
        for f in [0.0, 0.13, 0.5, 0.77, 1.0] {
            let t = traj.duration_s() * f;
            assert!(
                (traj.heading_at(t) - traj.sample(t).target_heading_rad).abs() < 1e-12,
                "heading_at disagrees with sample() at t={t}"
            );
        }
    }

    #[test]
    fn heading_rate_ff_uses_real_window_at_segment_end() {
        // Near the end the window clamps to the remaining time, so the rate
        // stays close to the mid-segment rate of a steady turn.
        let traj = rotating_trajectory(1.2);
        let dur = traj.duration_s();
        let window = 0.02;
        let r_mid = traj.heading_rate_from(dur * 0.5, traj.heading_at(dur * 0.5), window);
        let near = dur - window * 0.25; // within the window of the end
        let r_near = traj.heading_rate_from(near, traj.heading_at(near), window);
        assert!(r_mid > 0.05, "sanity: the profile is rotating mid-segment");
        assert!(
            r_near > 0.5 * r_mid,
            "near-end feedforward must not collapse: mid={r_mid:.4}, near={r_near:.4}"
        );
    }
}
