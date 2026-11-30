//! Wheel-limit certification of finished mecanum trajectories.
//!
//! A trajectory's headings and clock can change after its profile: crossing
//! headings, narrow-turn braking, merged corners, stationary alignments and
//! aim previews all write it again. [`Trajectory::certify_mecanum`] reads the
//! finished trajectory and slows it wherever a wheel would pass its speed or
//! acceleration limit, so every producer ends with it.
//!
//! The certification bounds the reference the follower interpolates over
//! every interval between samples, so nothing between two reads escapes it.
//! Within an interval the velocity is linear in time; the heading follows
//! the angular profile, read on pieces that end at its span boundaries and
//! are at most [`PROFILE_STEP_S`] long, or else turns at a constant rate.
//! Every wheel's robot-relative speed follows WPILib's
//! `MecanumDriveKinematics` with the strafe efficiency ([`MecanumLimits`]).
//! On a piece starting at heading `h0`, the robot-relative velocity differs
//! from the velocity turned by `h0` by at most the piece's turn times the
//! speed, so each wheel's speed is bounded by its value at the piece's ends
//! turned by `h0`, that rotation term, and the turn radius times the largest
//! turn rate on the piece. Its acceleration is bounded the same way: the
//! translation acceleration, the turn of the travel direction relative to
//! the robot (turn rate times speed) and the turn radius times the largest
//! turn-rate change. A turn rate that steps at a sample, or a velocity that
//! steps over no time, changes a wheel's speed at once; the follower meets
//! it within one control loop, so its size over [`LOOP_S`] is read as an
//! acceleration.
//!
//! Running the trajectory `c` times slower divides every speed and every
//! step by `c` and every smooth acceleration by `c^2`. A trajectory that
//! follows an angular profile is slowed uniformly, which keeps that profile
//! exact with every heading at its place on the path; one without is first
//! slowed stretch by stretch where its own loads need it. The slowdown then
//! repeats until the bound holds, within [`UNIFORM_ROUNDS`] rounds; a clock
//! that is not finite, a trajectory too long to check, or a bound that does
//! not converge is a certification failure, and the planner reports no
//! route.

use super::{compute_acceleration_at, MecanumLimits, Trajectory};
use crate::field::wrap_pi;
use crate::portable_math::PortableMath;
use crate::spline::Vector2d;

/// The load a certified trajectory may read, a hair over 1 so that a
/// profile built exactly at a limit does not slow for its rounding.
pub(crate) const LOAD_TOLERANCE: f64 = 1.0 + 1e-9;

/// The longest piece of an angular profile one bound covers (s).
const PROFILE_STEP_S: f64 = 0.005;

/// The longest trajectory the certification reads (s).
const MAX_DURATION_S: f64 = 600.0;

/// The most pieces one certification reads.
const MAX_PIECES: usize = 2_000_000;

/// How many forward and backward passes the retime makes before the uniform
/// slowdown finishes the certification.
const RETIME_ROUNDS: usize = 2;

/// How many uniform slowdowns a certification may make.
const UNIFORM_ROUNDS: usize = 16;

/// One control loop (s): a wheel speed that steps at once is met within it.
const LOOP_S: f64 = super::AIM_LOOP_S;

/// How many times a pass halves a node's scale looking for one that fits.
const HALVINGS: usize = 40;

/// How many bisection steps a pass refines a fitting scale with.
const BISECTIONS: usize = 30;

/// One point the certification reads.
#[derive(Debug, Clone, Copy)]
struct Node {
    time_s: f64,
    velocity: Vector2d,
    heading_rad: f64,
}

/// A mecanum drivetrain's wheel limits: the forward speed limit is the
/// wheels' speed limit and the forward acceleration limit their
/// acceleration limit.
#[derive(Debug, Clone, Copy)]
pub(crate) struct WheelLimits {
    pub(crate) mecanum: MecanumLimits,
    pub(crate) speed_mps: f64,
    pub(crate) acceleration_mps2: f64,
}

/// The new clock of a retimed trajectory: pairs of a time on the old clock
/// and the same point's time on the new one, in order.
#[derive(Debug, Clone, Default)]
pub(crate) struct TimeMap {
    knots: Vec<(f64, f64)>,
}

impl TimeMap {
    /// the new time of old time `t_s`, interpolated between knots and
    /// shifted past the last
    pub(crate) fn map(&self, t_s: f64) -> f64 {
        let knots = &self.knots;
        let Some(&(first_old, first_new)) = knots.first() else {
            return t_s;
        };
        if t_s <= first_old {
            return first_new + (t_s - first_old);
        }
        let after = knots.partition_point(|&(old, _)| old <= t_s);
        let Some(&(old_hi, new_hi)) = knots.get(after) else {
            let &(old, new) = knots.last().unwrap();
            return new + (t_s - old);
        };
        let (old_lo, new_lo) = knots[after - 1];
        if old_hi - old_lo <= 0.0 {
            return new_lo;
        }
        new_lo + (t_s - old_lo) / (old_hi - old_lo) * (new_hi - new_lo)
    }
}

impl WheelLimits {
    /// the largest wheel-speed cost of a unit of chassis speed over every
    /// direction relative to the robot: `sqrt(1 + 1 / e^2)`
    fn worst_direction_cost(self) -> f64 {
        let e = self.mecanum.strafe_efficiency;
        (1.0 + 1.0 / (e * e)).sqrt()
    }

    /// The four wheels' robot-relative speeds driving at field `velocity`
    /// with `heading_rad`, turning at `omega_rad_s`: front left, front
    /// right, back left, back right.
    fn wheels(self, velocity: Vector2d, heading_rad: f64, omega_rad_s: f64) -> [f64; 4] {
        let (sine, cosine) = heading_rad.sin_cos_p();
        let forward = cosine * velocity.dx_m + sine * velocity.dy_m;
        let left =
            (-sine * velocity.dx_m + cosine * velocity.dy_m) / self.mecanum.strafe_efficiency;
        let turn = self.mecanum.turn_radius_m * omega_rad_s;
        [
            forward - left - turn,
            forward + left + turn,
            forward + left - turn,
            forward - left + turn,
        ]
    }

    /// The fastest wheel's speed. A free heading takes the costliest
    /// direction relative to the robot.
    fn speed_load(self, velocity: Vector2d, heading_rad: f64, omega_rad_s: f64) -> f64 {
        if self.mecanum.reactive_heading {
            return velocity.magnitude() * self.worst_direction_cost()
                + self.mecanum.turn_radius_m * omega_rad_s.abs();
        }
        self.wheels(velocity, heading_rad, omega_rad_s)
            .into_iter()
            .fold(0.0, |load, wheel| load.max(wheel.abs()))
    }

    /// The largest change of any wheel's speed between two states. A free
    /// heading bounds it by the costliest direction for the change of field
    /// velocity.
    #[allow(clippy::too_many_arguments)]
    fn speed_change(
        self,
        from_velocity: Vector2d,
        from_heading_rad: f64,
        from_omega_rad_s: f64,
        to_velocity: Vector2d,
        to_heading_rad: f64,
        to_omega_rad_s: f64,
    ) -> f64 {
        if self.mecanum.reactive_heading {
            let change = Vector2d::new(
                to_velocity.dx_m - from_velocity.dx_m,
                to_velocity.dy_m - from_velocity.dy_m,
            );
            return change.magnitude() * self.worst_direction_cost()
                + self.mecanum.turn_radius_m * (to_omega_rad_s - from_omega_rad_s).abs();
        }
        let from = self.wheels(from_velocity, from_heading_rad, from_omega_rad_s);
        let to = self.wheels(to_velocity, to_heading_rad, to_omega_rad_s);
        from.iter()
            .zip(to)
            .fold(0.0, |change, (from, to)| change.max((to - from).abs()))
    }

    /// The duration of stretch `j` of `nodes` scaled by `scale`, zero for a
    /// stretch that takes no time or lies outside the nodes.
    fn duration(nodes: &[Node], scale: &[f64], j: usize) -> f64 {
        let (Some(a), Some(b)) = (nodes.get(j), nodes.get(j + 1)) else {
            return 0.0;
        };
        let elapsed = b.time_s - a.time_s;
        if elapsed <= 1e-12 {
            return 0.0;
        }
        stretch_duration(a, b, scale[j], scale[j + 1], elapsed)
    }

    /// The turn rate at node `j`: the turn of the stretches on either side
    /// of it over their time.
    fn node_omega(nodes: &[Node], scale: &[f64], j: usize) -> f64 {
        let mut turn = 0.0;
        let mut time = 0.0;
        for stretch in [j.checked_sub(1), Some(j)].into_iter().flatten() {
            let duration = Self::duration(nodes, scale, stretch);
            if duration > 0.0 {
                turn += wrap_pi(nodes[stretch + 1].heading_rad - nodes[stretch].heading_rad);
                time += duration;
            }
        }
        if time > 0.0 {
            turn / time
        } else {
            0.0
        }
    }

    /// The factor stretch `j` of `nodes` scaled by `scale` must slow by:
    /// its wheels' speeds at either end, at the stretch's own turn rate and
    /// at the node's, and their change over the stretch.
    fn stretch_load(self, nodes: &[Node], scale: &[f64], j: usize) -> f64 {
        let duration = Self::duration(nodes, scale, j);
        if duration <= 0.0 {
            return 0.0;
        }
        let (a, b) = (&nodes[j], &nodes[j + 1]);
        let omega = wrap_pi(b.heading_rad - a.heading_rad) / duration;
        let (omega_a, omega_b) = (
            Self::node_omega(nodes, scale, j),
            Self::node_omega(nodes, scale, j + 1),
        );
        let start = scaled(a.velocity, scale[j]);
        let end = scaled(b.velocity, scale[j + 1]);
        let speed = [
            self.speed_load(start, a.heading_rad, omega),
            self.speed_load(end, b.heading_rad, omega),
            self.speed_load(start, a.heading_rad, omega_a),
            self.speed_load(end, b.heading_rad, omega_b),
        ]
        .into_iter()
        .fold(0.0, f64::max);
        let change = self.speed_change(start, a.heading_rad, omega_a, end, b.heading_rad, omega_b);
        (speed / self.speed_mps).max((change / duration / self.acceleration_mps2).sqrt())
    }

    /// The largest factor any stretch in `stretches` must slow by.
    fn window_load(self, nodes: &[Node], scale: &[f64], stretches: std::ops::Range<usize>) -> f64 {
        let end = stretches.end.min(nodes.len().saturating_sub(1));
        (stretches.start..end).fold(0.0, |worst, j| {
            worst.max(self.stretch_load(nodes, scale, j))
        })
    }

    /// The scales that slow each stretch of `nodes` no more than its own
    /// loads need: a forward pass picks each node's largest scale that the
    /// stretches before it fit at, and a backward pass lowers each node's
    /// scale until the stretches after it fit, as a velocity profile's
    /// passes do. A node's scale moves the turn rates of its neighbors, so
    /// each choice reads the stretches two either side of it.
    fn retime_scales(self, nodes: &[Node]) -> Vec<f64> {
        let mut scale = vec![1.0_f64; nodes.len()];
        let fit = |scale: &mut Vec<f64>, node: usize| {
            let window = node.saturating_sub(2)..node + 2;
            let upper = scale[node];
            scale[node] = largest_fitting(upper, &mut |candidate| {
                scale[node] = candidate;
                self.window_load(nodes, scale, window.clone())
            });
        };
        for _ in 0..RETIME_ROUNDS {
            for node in 1..nodes.len() {
                fit(&mut scale, node);
            }
            for node in (0..nodes.len()).rev() {
                fit(&mut scale, node);
            }
        }
        scale
    }
}

/// The largest scale at most `upper` whose `load` fits, found by halving
/// until one fits and then bisecting; the scale with the least load when
/// none of the halvings fits.
fn largest_fitting(upper: f64, load: &mut dyn FnMut(f64) -> f64) -> f64 {
    let first = load(upper);
    if first <= LOAD_TOLERANCE {
        return upper;
    }
    let (mut best, mut best_load) = (upper, first);
    let mut above = upper;
    for _ in 0..HALVINGS {
        let below = above * 0.5;
        let reading = load(below);
        if reading <= LOAD_TOLERANCE {
            let (mut low, mut high) = (below, above);
            for _ in 0..BISECTIONS {
                let middle = 0.5 * (low + high);
                if load(middle) <= LOAD_TOLERANCE {
                    low = middle;
                } else {
                    high = middle;
                }
            }
            return low;
        }
        if reading < best_load {
            (best, best_load) = (below, reading);
        }
        above = below;
    }
    best
}

fn scaled(velocity: Vector2d, scale: f64) -> Vector2d {
    Vector2d::new(velocity.dx_m * scale, velocity.dy_m * scale)
}

/// A stretch's duration with its end speeds scaled: the distance it covers
/// over its mean speed while it moves, and its turn's time scaled by the
/// mean scale when it does not.
fn stretch_duration(a: &Node, b: &Node, scale_a: f64, scale_b: f64, elapsed: f64) -> f64 {
    let speeds = a.velocity.magnitude() + b.velocity.magnitude();
    let scaled_speeds = scale_a * a.velocity.magnitude() + scale_b * b.velocity.magnitude();
    if speeds > 1e-9 && scaled_speeds > 1e-12 {
        elapsed * speeds / scaled_speeds
    } else {
        2.0 * elapsed / (scale_a + scale_b)
    }
}

/// Why a trajectory could not be certified.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum CertifyError {
    /// a time, position, velocity or heading that is not a finite number
    NotFinite,
    /// longer than [`MAX_DURATION_S`] or more than [`MAX_PIECES`] pieces
    TooLong,
    /// still over a limit after [`UNIFORM_ROUNDS`] slowdowns
    NotConverged,
}

/// A trajectory's wheel loads as factors of the limits.
#[derive(Debug, Clone, Copy, Default)]
pub(crate) struct Load {
    /// the fastest wheel's speed over the speed limit (scales as `1 / c`)
    speed: f64,
    /// the largest smooth wheel acceleration over the acceleration limit
    /// (scales as `1 / c^2`)
    acceleration: f64,
    /// the largest wheel-speed step over one loop, over the acceleration
    /// limit (scales as `1 / c`)
    step: f64,
}

impl Load {
    /// the factor the trajectory must slow by for every load to fit
    pub(crate) fn slowdown(self) -> f64 {
        self.speed.max(self.acceleration.sqrt()).max(self.step)
    }
}

impl WheelLimits {
    /// The largest of a wheel's robot-relative speed components for field
    /// vector `vector` turned by `heading_rad`: `|forward| + |left| / e`,
    /// or the costliest direction's for a free heading.
    fn translation_load(self, vector: Vector2d, heading_rad: f64) -> f64 {
        if self.mecanum.reactive_heading {
            return vector.magnitude() * self.worst_direction_cost();
        }
        let (sine, cosine) = heading_rad.sin_cos_p();
        let forward = cosine * vector.dx_m + sine * vector.dy_m;
        let left = -sine * vector.dx_m + cosine * vector.dy_m;
        forward.abs() + left.abs() / self.mecanum.strafe_efficiency
    }
}

impl Trajectory {
    /// This trajectory's samples as nodes, for the stretch-by-stretch
    /// retime of a trajectory without an angular profile.
    fn certification_nodes(&self) -> Vec<Node> {
        self.samples
            .iter()
            .map(|sample| Node {
                time_s: sample.time_s,
                velocity: sample.velocity,
                heading_rad: sample.target_heading_rad,
            })
            .collect()
    }

    /// The bound on this trajectory's wheel loads (see the module comment),
    /// read piece by piece with no storage that grows with its length.
    fn strict_load(&self, limits: WheelLimits) -> Result<Load, CertifyError> {
        self.visit_loads(limits, |_, _, _| {})
    }

    /// [`Self::strict_load`], handing `visit` each piece's span of time and
    /// its own loads; a step reads as a piece of no length.
    pub(crate) fn visit_loads(
        &self,
        limits: WheelLimits,
        mut visit: impl FnMut(f64, f64, Load),
    ) -> Result<Load, CertifyError> {
        let duration = self.duration_s;
        if !duration.is_finite() {
            return Err(CertifyError::NotFinite);
        }
        if duration > MAX_DURATION_S {
            return Err(CertifyError::TooLong);
        }
        let k = limits.mecanum.turn_radius_m;
        let worst = limits.worst_direction_cost();
        let mut load = Load::default();
        let mut pieces = 0usize;
        // the constant turn rate of the last piece without a profile, which
        // steps at the next sample
        let mut last_rate: Option<f64> = None;
        let profile = self.angular_profile.as_ref();
        for pair in self.samples.windows(2) {
            let (a, b) = (&pair[0], &pair[1]);
            let finite = [
                a.time_s,
                a.position.x_m,
                a.position.y_m,
                a.velocity.dx_m,
                a.velocity.dy_m,
                a.target_heading_rad,
                b.time_s,
                b.position.x_m,
                b.position.y_m,
                b.velocity.dx_m,
                b.velocity.dy_m,
                b.target_heading_rad,
            ]
            .iter()
            .all(|value| value.is_finite());
            if !finite || b.time_s < a.time_s {
                return Err(CertifyError::NotFinite);
            }
            let elapsed = b.time_s - a.time_s;
            if elapsed <= 1e-12 {
                // a step over no time
                let step = (limits.translation_load(
                    Vector2d::new(
                        b.velocity.dx_m - a.velocity.dx_m,
                        b.velocity.dy_m - a.velocity.dy_m,
                    ),
                    a.target_heading_rad,
                ) + worst
                    * b.velocity.magnitude()
                    * wrap_pi(b.target_heading_rad - a.target_heading_rad).abs())
                    / LOOP_S;
                let step = step / limits.acceleration_mps2;
                visit(
                    a.time_s,
                    a.time_s,
                    Load {
                        step,
                        ..Load::default()
                    },
                );
                load.step = load.step.max(step);
                continue;
            }
            // the piece boundaries within this interval
            let mut cuts: Vec<f64> = Vec::new();
            if let Some(profile) = profile {
                cuts.extend(
                    profile
                        .span_starts()
                        .filter(|start| *start > a.time_s && *start < b.time_s),
                );
            }
            cuts.sort_by(f64::total_cmp);
            cuts.dedup();
            cuts.push(b.time_s);
            let mut from = a.time_s;
            for cut in cuts {
                let span = cut - from;
                let distance_interval = profile
                    .and_then(|profile| profile.distance.as_ref())
                    .filter(|distance| from >= distance.start_time() && cut <= distance.end_time());
                let count = if profile.is_some() && distance_interval.is_none() {
                    (span / PROFILE_STEP_S).ceil().max(1.0)
                } else {
                    1.0
                };
                if !count.is_finite() {
                    return Err(CertifyError::TooLong);
                }
                let count = count as usize;
                pieces += count;
                if pieces > MAX_PIECES {
                    return Err(CertifyError::TooLong);
                }
                for piece in 0..count {
                    let t0 = from + span * piece as f64 / count as f64;
                    let t1 = if piece + 1 == count {
                        cut
                    } else {
                        from + span * (piece + 1) as f64 / count as f64
                    };
                    let h = t1 - t0;
                    if h <= 0.0 {
                        continue;
                    }
                    let lerp = |time: f64| {
                        let share = (time - a.time_s) / elapsed;
                        Vector2d::new(
                            a.velocity.dx_m + share * (b.velocity.dx_m - a.velocity.dx_m),
                            a.velocity.dy_m + share * (b.velocity.dy_m - a.velocity.dy_m),
                        )
                    };
                    let (v0, v1) = (lerp(t0), lerp(t1));
                    let (h0, turn_bound, rate_bound, rate_change) =
                        if let Some(distance) = distance_interval {
                            distance.certificate(t0, t1)
                        } else {
                            match profile {
                                Some(profile) => {
                                    let (h0, w0) = profile.at(t0);
                                    let (_, w1) = profile.at(t1);
                                    let change = profile.acceleration_over(t0, t1);
                                    let rate = w0.abs().max(w1.abs()) + 0.5 * change * h;
                                    (h0, rate * h, rate, change)
                                }
                                None => {
                                    let share0 = (t0 - a.time_s) / elapsed;
                                    let turn = wrap_pi(b.target_heading_rad - a.target_heading_rad);
                                    let h0 = a.target_heading_rad + share0 * turn;
                                    let rate = turn / elapsed;
                                    // the turn starts from rest with the trajectory
                                    let step = k * (rate - last_rate.unwrap_or(0.0)).abs()
                                        / LOOP_S
                                        / limits.acceleration_mps2;
                                    visit(
                                        t0,
                                        t0,
                                        Load {
                                            step,
                                            ..Load::default()
                                        },
                                    );
                                    load.step = load.step.max(step);
                                    last_rate = Some(rate);
                                    (h0, (rate * h).abs(), rate.abs(), 0.0)
                                }
                            }
                        };
                    let speed = v0.magnitude().max(v1.magnitude());
                    // The translation load `|forward| + |left| / e` of a
                    // velocity turned by heading `h` changes with `h` at
                    // most `|v| (|sin| + |cos| / e) <= |v| * worst`, so over
                    // the piece's whole heading sweep, its far end included,
                    // it exceeds the load at `h0` by at most the sweep times
                    // `worst * |v|`. With `h0` fixed the load is convex in
                    // the linear velocity, so its largest is at an end.
                    let rotation = if limits.mecanum.reactive_heading {
                        0.0
                    } else {
                        worst * turn_bound
                    };
                    let wheel_speed = limits
                        .translation_load(v0, h0)
                        .max(limits.translation_load(v1, h0))
                        + rotation * speed
                        + k * rate_bound;
                    let acceleration =
                        Vector2d::new((v1.dx_m - v0.dx_m) / h, (v1.dy_m - v0.dy_m) / h);
                    let wheel_acceleration = limits.translation_load(acceleration, h0)
                        + rotation * acceleration.magnitude()
                        + worst * rate_bound * speed
                        + k * rate_change;
                    if !wheel_speed.is_finite() || !wheel_acceleration.is_finite() {
                        return Err(CertifyError::NotFinite);
                    }
                    let piece = Load {
                        speed: wheel_speed / limits.speed_mps,
                        acceleration: wheel_acceleration / limits.acceleration_mps2,
                        step: 0.0,
                    };
                    visit(t0, t1, piece);
                    load.speed = load.speed.max(piece.speed);
                    load.acceleration = load.acceleration.max(piece.acceleration);
                }
                from = cut;
            }
        }
        if let Some(last) = last_rate {
            // the turn stops with the trajectory
            let step = k * last.abs() / LOOP_S / limits.acceleration_mps2;
            visit(
                duration,
                duration,
                Load {
                    step,
                    ..Load::default()
                },
            );
            load.step = load.step.max(step);
        }
        Ok(load)
    }

    /// The largest factor by which this trajectory must slow to keep every
    /// mecanum wheel within `max_velocity_mps` and `max_acceleration_mps2`,
    /// as the certification bounds it: at most 1 when it already does, and
    /// infinite for a trajectory the certification cannot read.
    pub fn mecanum_load(
        &self,
        mecanum: MecanumLimits,
        max_velocity_mps: f64,
        max_acceleration_mps2: f64,
    ) -> f64 {
        let limits = WheelLimits {
            mecanum: mecanum.sanitized(),
            speed_mps: max_velocity_mps,
            acceleration_mps2: max_acceleration_mps2,
        };
        self.strict_load(limits)
            .map_or(f64::INFINITY, |load| load.slowdown())
    }

    /// Run this trajectory `factor` times slower, its angular profile with
    /// it.
    pub(super) fn slow_uniformly(&mut self, factor: f64) {
        let start = self.samples.first().map_or(0.0, |sample| sample.time_s);
        for sample in &mut self.samples {
            sample.time_s = start + (sample.time_s - start) * factor;
            sample.velocity = scaled(sample.velocity, 1.0 / factor);
            sample.acceleration = scaled(sample.acceleration, 1.0 / (factor * factor));
        }
        if let Some(profile) = self.angular_profile.as_mut() {
            profile.slow_down(start, factor);
        }
        self.duration_s = start + (self.duration_s - start) * factor;
        self.forget_reads();
    }

    /// Slow this trajectory wherever a wheel would pass `limits` (see the
    /// module comment). `Ok(None)` leaves a trajectory that already keeps
    /// every wheel within them untouched; `Ok(Some(map))` gives the new
    /// clock of one that slowed. A retimed trajectory keeps its path and
    /// its headings at every point of the path. An error leaves no
    /// certified trajectory: the planner reports no route.
    pub(crate) fn certify_mecanum(
        &mut self,
        limits: WheelLimits,
    ) -> Result<Option<TimeMap>, CertifyError> {
        self.forget_reads();
        if !(limits.speed_mps.is_finite()
            && limits.speed_mps > 0.0
            && limits.acceleration_mps2.is_finite()
            && limits.acceleration_mps2 > 0.0)
        {
            return Err(CertifyError::NotFinite);
        }
        if self.samples.len() < 2 {
            return Ok(None);
        }
        let load = self.strict_load(limits)?;
        if load.slowdown() <= LOAD_TOLERANCE {
            return Ok(None);
        }
        let old_times: Vec<f64> = self.samples.iter().map(|sample| sample.time_s).collect();
        if self
            .angular_profile
            .as_ref()
            .is_some_and(|profile| profile.distance.is_some())
        {
            let factor = load.slowdown();
            if !factor.is_finite() {
                return Err(CertifyError::NotFinite);
            }
            self.slow_uniformly(factor * (1.0 + 1e-6));
            if self.strict_load(limits)?.slowdown() > LOAD_TOLERANCE {
                return Err(CertifyError::NotConverged);
            }
            return Ok(Some(TimeMap {
                knots: old_times
                    .into_iter()
                    .zip(self.samples.iter().map(|sample| sample.time_s))
                    .collect(),
            }));
        }
        if self.angular_profile.is_none() {
            let nodes = self.certification_nodes();
            let scale = limits.retime_scales(&nodes);
            let mut retimed = Vec::with_capacity(nodes.len());
            let mut clock = nodes[0].time_s;
            for (j, node) in nodes.iter().enumerate() {
                if j > 0 {
                    let before = &nodes[j - 1];
                    let elapsed = node.time_s - before.time_s;
                    if elapsed > 1e-12 {
                        clock += stretch_duration(before, node, scale[j - 1], scale[j], elapsed);
                    }
                }
                retimed.push(Node {
                    time_s: clock,
                    velocity: scaled(node.velocity, scale[j]),
                    ..*node
                });
            }
            self.install_nodes(&retimed);
        }
        let mut certified = false;
        for _ in 0..UNIFORM_ROUNDS {
            let factor = self.strict_load(limits)?.slowdown();
            if !factor.is_finite() {
                return Err(CertifyError::NotFinite);
            }
            if factor <= LOAD_TOLERANCE {
                certified = true;
                break;
            }
            self.slow_uniformly(factor * (1.0 + 1e-9));
        }
        if !certified {
            return Err(CertifyError::NotConverged);
        }
        Ok(Some(TimeMap {
            knots: old_times
                .into_iter()
                .zip(self.samples.iter().map(|sample| sample.time_s))
                .collect(),
        }))
    }

    /// Replace the samples' clock and velocities with `nodes`', one node
    /// per sample.
    fn install_nodes(&mut self, nodes: &[Node]) {
        for (sample, node) in self.samples.iter_mut().zip(nodes) {
            sample.time_s = node.time_s;
            sample.velocity = node.velocity;
        }
        for i in 0..self.samples.len() {
            self.samples[i].acceleration = compute_acceleration_at(&self.samples, i);
        }
        self.duration_s = self.samples.last().map_or(0.0, |sample| sample.time_s);
        self.forget_reads();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn limits() -> WheelLimits {
        WheelLimits {
            mecanum: MecanumLimits {
                strafe_efficiency: 0.8,
                turn_radius_m: 0.5,
                margin: 0.0,
                reactive_heading: false,
            },
            speed_mps: 4.0,
            acceleration_mps2: 3.0,
        }
    }

    /// `[t, x, y, heading, vx, vy]` states at constant velocity `velocity`.
    fn cruise(times: &[f64], headings: &[f64], velocity: (f64, f64)) -> Trajectory {
        let states: Vec<[f64; 6]> = times
            .iter()
            .zip(headings)
            .map(|(&t, &h)| [t, velocity.0 * t, velocity.1 * t, h, velocity.0, velocity.1])
            .collect();
        Trajectory::from_recorded(&states, 4.0).unwrap()
    }

    /// A trajectory shorter than one 20 ms loop still has its every wheel
    /// bounded: a 15 ms turn of 0.2 rad at 3.5 m/s asks over 4 m/s.
    #[test]
    fn a_trajectory_shorter_than_a_loop_is_bounded() {
        let mut short = cruise(&[0.0, 0.015], &[0.0, 0.2], (3.5, 0.0));
        let load = short.strict_load(limits()).unwrap();
        assert!(load.slowdown() > 1.0, "{load:?}");
        assert!(short.certify_mecanum(limits()).unwrap().is_some());
        assert!(short.strict_load(limits()).unwrap().slowdown() <= LOAD_TOLERANCE);
    }

    /// Between two samples the heading sweeps through the costliest
    /// direction: both ends fit, the middle does not.
    #[test]
    fn an_overload_between_samples_is_bounded() {
        const SPEED: f64 = 2.5;
        let costliest = (1.0 / 0.8_f64).atan2_p(1.0);
        let headings = [costliest - 0.6, costliest + 0.6];
        let mut sweep = cruise(&[0.0, 1.0], &headings, (SPEED, 0.0));
        // the turn of 1.2 rad over 1 s, at either end and in the middle
        let load = |heading: f64| {
            let (sine, cosine) = heading.sin_cos_p();
            SPEED * cosine.abs() + SPEED * sine.abs() / 0.8 + 0.5 * 1.2
        };
        assert!(
            headings.iter().all(|h| load(*h) <= 4.0),
            "{:?}",
            headings.map(load)
        );
        assert!(load(costliest) > 4.0);
        assert!(sweep.strict_load(limits()).unwrap().speed > 1.0);
        assert!(sweep.certify_mecanum(limits()).unwrap().is_some());
        assert!(sweep.strict_load(limits()).unwrap().slowdown() <= LOAD_TOLERANCE);
    }

    /// Within a piece of an angular profile the turn rate can peak between
    /// the piece's ends: the bound adds half the largest rate change over
    /// the piece times its length. A turn in place by 1 rad over 0.5025 s
    /// from rest to rest peaks at 1.5 / 0.5025 rad/s in the middle, which
    /// falls inside one of its 101 pieces; with the wheels' limit just under
    /// that peak times the turn radius, only the peak overloads.
    #[test]
    fn a_turn_rate_peak_inside_a_profile_piece_is_bounded() {
        let duration = 0.5025;
        let mut turn = cruise(&[0.0, duration], &[0.0, 1.0], (0.0, 0.0));
        turn.angular_profile = Some(
            crate::rotation::angular_profile::AngularProfile::single_span_for_tests(
                0.0,
                duration,
                0.0,
                1.0,
                [0.0, 0.0],
            ),
        );
        let peak = 1.5 / duration;
        assert!((turn.angular_profile.as_ref().unwrap().at(0.5 * duration).1 - peak).abs() < 1e-9);
        let pieces = (duration / PROFILE_STEP_S).ceil();
        assert_eq!(pieces % 2.0, 1.0, "the peak falls inside a piece");
        let wheels = WheelLimits {
            speed_mps: 0.5 * peak * (1.0 - 5e-5),
            ..limits()
        };
        assert!(turn.strict_load(wheels).unwrap().speed > 1.0);
    }

    /// A turn rate that steps at a sample changes a wheel's speed at once;
    /// slowing by `c` divides the step by `c`, not `c^2`.
    #[test]
    fn a_turn_rate_step_reads_over_one_loop_and_slows_linearly() {
        let mut step = cruise(&[0.0, 0.5, 1.0], &[0.0, 0.0, 0.5], (0.5, 0.0));
        let load = step.strict_load(limits()).unwrap();
        assert!(
            (load.step - 0.5 * 1.0 / LOOP_S / 3.0).abs() < 1e-9,
            "{load:?}"
        );
        step.slow_uniformly(2.0);
        let slowed = step.strict_load(limits()).unwrap();
        assert!((slowed.step - load.step / 2.0).abs() < 1e-9);
        assert!(step.certify_mecanum(limits()).unwrap().is_some());
        assert!(step.strict_load(limits()).unwrap().slowdown() <= LOAD_TOLERANCE);
    }

    /// Retiming a trajectory with an angular profile keeps the profile,
    /// slowed with the trajectory: the replanner refuses an
    /// acceleration-bounded heading without one. Every keyframe stays at
    /// its place on the path.
    #[test]
    fn a_retimed_trajectory_keeps_its_angular_profile_and_anchors() {
        use crate::field::Point2d;
        use crate::rotation::{HeadingSpec, RotationKeyframe};
        use crate::spline::Spline;
        let spline =
            Spline::fit_catmull_rom(&[Point2d::new(1.0, 1.0), Point2d::new(9.0, 1.0)]).unwrap();
        let mut heading = HeadingSpec::hold(0.0).with_max_angular_acceleration(4.0);
        heading.keyframes.push(RotationKeyframe {
            at_fraction: 0.5,
            angle_rad: 1.5,
            max_turn_rate_rad_s: None,
            max_turn_acceleration_rad_s2: None,
        });
        heading.keyframes.push(RotationKeyframe {
            at_fraction: 1.0,
            angle_rad: 3.1,
            max_turn_rate_rad_s: None,
            max_turn_acceleration_rad_s2: None,
        });
        let constraints = super::super::TrajectoryConstraints {
            max_velocity_mps: 4.0,
            max_acceleration_mps2: 3.0,
            ..super::super::TrajectoryConstraints::defaults()
        };
        let mut trajectory = Trajectory::build(&spline, constraints, 50, &heading);
        assert!(trajectory.has_bounded_heading());
        let halfway = trajectory.heading_at(trajectory.time_at_distance_fraction(0.5));
        let before = trajectory.duration_s();
        let map = trajectory.certify_mecanum(limits()).unwrap();
        assert!(
            map.is_some(),
            "the swerve profile overloads a mecanum wheel"
        );
        assert!(trajectory.duration_s() > before);
        assert!(
            trajectory.has_bounded_heading(),
            "the retime kept the angular profile"
        );
        let after = trajectory.heading_at(trajectory.time_at_distance_fraction(0.5));
        assert!(
            (wrap_pi(after - halfway)).abs() < 1e-9,
            "{halfway} -> {after}"
        );
        let end = trajectory.heading_at(trajectory.duration_s());
        assert!(wrap_pi(end - 3.1).abs() < 1e-9);
        assert!(trajectory.strict_load(limits()).unwrap().slowdown() <= LOAD_TOLERANCE);
    }

    /// A clock that is not finite, or one too long to read, is no plan.
    #[test]
    fn unreadable_clocks_fail_certification() {
        let mut endless = cruise(&[0.0, MAX_DURATION_S + 1.0], &[0.0, 0.0], (0.001, 0.0));
        assert_eq!(
            endless.certify_mecanum(limits()).err(),
            Some(CertifyError::TooLong)
        );
        let mut broken = cruise(&[0.0, 1.0], &[0.0, 0.0], (1.0, 0.0));
        broken.duration_s = f64::NAN;
        assert_eq!(
            broken.certify_mecanum(limits()).err(),
            Some(CertifyError::NotFinite)
        );
        let mut broken = cruise(&[0.0, 1.0], &[0.0, 0.0], (1.0, 0.0));
        broken.samples[1].velocity = Vector2d::new(f64::INFINITY, 0.0);
        assert_eq!(
            broken.certify_mecanum(limits()).err(),
            Some(CertifyError::NotFinite)
        );
    }
}
