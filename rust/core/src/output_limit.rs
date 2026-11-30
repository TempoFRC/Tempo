//! The last stage of every command the auto runtime returns.
//!
//! A route's plan obeys its leg's limits, but the command a tick returns is
//! the plan's feedforward plus feedback, a blend between two plans, a coast,
//! a hold at zero or the stop after the route ends. [`OutputLimiter`] bounds
//! that final command against the one sent before it, so what reaches the
//! drivetrain obeys the active leg's limits on every tick:
//!
//! - speed: the commanded field velocity is at most the leg's velocity limit;
//! - change per tick: the step from the last command, split along and across
//!   the direction of travel, lies inside the ellipse
//!   `(dv_along / (a * dt))^2 + (dv_across / (c * dt))^2 <= 1`, with `a` the
//!   leg's acceleration limit and `c` its centripetal limit. The profiler
//!   shares acceleration through the same ellipse
//!   (`(aLong / A)^2 + (aLat / C)^2 <= 1`), so a reference tracked on plan
//!   passes unchanged: a curve the plan takes at its centripetal limit turns
//!   the velocity by `c * dt` a loop, which a plain `a * dt` cap on the
//!   whole step would cut whenever `c > a`;
//! - turn rate: at most the angular velocity limit, changing by at most the
//!   angular acceleration limit times `dt`.
//!
//! A command inside every bound is returned bit for bit. One outside them is
//! moved just far enough to meet them: the speed is scaled down along its
//! direction first, then the step from the last command is fitted inside
//! the ellipse, keeping the turn within the lateral limit while the speed
//! change is cut, then the turn rate is
//! clamped. A robot already faster than the velocity limit (a leg with a
//! lower limit starting while it moves) slows at the acceleration limit
//! rather than stepping to the new limit.
//!
//! `dt` is the time since the last command, at most 0.1 s, the follower's
//! own ceiling; before any command the robot is at rest and `dt` is one
//! nominal 20 ms loop. A second command at the time of the last replaces it
//! and is bounded against the command before it, as
//! [`crate::follower::SentHistory::record`] replaces the record.

use crate::portable_math::PortableMath;
use std::cmp::Ordering;

/// The longest step (s) one command is bounded over: a loop gap longer than
/// this counts as this long.
const MAX_STEP_S: f64 = 0.1;

/// The limits one command obeys. A bound that is infinite, zero, negative or
/// NaN is not applied, except the centripetal limit, which falls back to the
/// acceleration limit.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct OutputLimits {
    /// Field speed ceiling (m/s).
    pub max_speed_mps: f64,
    /// Acceleration along the direction of travel (m/s^2).
    pub max_acceleration_mps2: f64,
    /// Acceleration across the direction of travel (m/s^2).
    pub max_centripetal_mps2: f64,
    /// Turn rate ceiling (rad/s).
    pub max_angular_velocity_rad_s: f64,
    /// Turn rate change (rad/s^2).
    pub max_angular_acceleration_rad_s2: f64,
}

impl OutputLimits {
    /// No bound at all.
    pub const NONE: OutputLimits = OutputLimits {
        max_speed_mps: f64::INFINITY,
        max_acceleration_mps2: f64::INFINITY,
        max_centripetal_mps2: f64::INFINITY,
        max_angular_velocity_rad_s: f64::INFINITY,
        max_angular_acceleration_rad_s2: f64::INFINITY,
    };
}

fn bound(value: f64) -> Option<f64> {
    (value.is_finite() && value > 0.0).then_some(value)
}

/// A command in the field frame: velocity (m/s) and turn rate (rad/s).
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct FieldCommand {
    pub vx_mps: f64,
    pub vy_mps: f64,
    pub omega_rad_s: f64,
}

impl FieldCommand {
    pub const ZERO: FieldCommand = FieldCommand {
        vx_mps: 0.0,
        vy_mps: 0.0,
        omega_rad_s: 0.0,
    };

    fn finite_or_zero(self) -> FieldCommand {
        let keep = |v: f64| if v.is_finite() { v } else { 0.0 };
        FieldCommand {
            vx_mps: keep(self.vx_mps),
            vy_mps: keep(self.vy_mps),
            omega_rad_s: keep(self.omega_rad_s),
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
struct Sent {
    at_s: f64,
    command: FieldCommand,
    heading_rad: Option<f64>,
}

/// Bounds each command against the one sent before it ([module docs](self)).
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct OutputLimiter {
    last: Option<Sent>,
    before_last: Option<Sent>,
    /// the command the last [`Self::limit`] bounded against, and over how long
    step_from: Option<(FieldCommand, f64)>,
    step_heading_rad: Option<f64>,
}

impl OutputLimiter {
    /// Forget every command: the next is bounded from rest.
    pub fn reset(&mut self) {
        *self = OutputLimiter::default();
    }

    /// The last command returned, zero before any.
    pub fn last(&self) -> FieldCommand {
        self.last.map_or(FieldCommand::ZERO, |sent| sent.command)
    }

    /// Before any command, take `motion`, the robot's measured motion at
    /// `now_s`, as the command the next one steps from, so a robot that is
    /// already moving slows within the limits instead of being stepped
    /// from rest. Motion above the speed or turn-rate cap still seeds the
    /// full reading, so reaching the cap obeys the acceleration bounds.
    /// A non-finite component is ignored, as is any reading once a command
    /// is recorded.
    pub fn seed(&mut self, now_s: f64, motion: FieldCommand, _limits: OutputLimits) {
        let finite = motion.vx_mps.is_finite()
            && motion.vy_mps.is_finite()
            && motion.omega_rad_s.is_finite();
        if self.last.is_some() || !now_s.is_finite() || !finite {
            return;
        }
        self.last = Some(Sent {
            at_s: now_s - crate::replanner::NOMINAL_TICK_S,
            command: motion,
            heading_rad: None,
        });
    }

    /// Whether no command has been recorded since the last reset.
    pub fn is_fresh(&self) -> bool {
        self.last.is_none()
    }

    /// The command the last bound stepped from and the time it stepped
    /// over, `None` before any.
    pub fn step_from(&self) -> Option<(FieldCommand, f64)> {
        self.step_from
    }

    /// Retain the frame in which the latest field command was sent to the robot.
    pub(crate) fn record_heading(&mut self, heading_rad: f64) {
        if let Some(last) = &mut self.last {
            last.heading_rad = Some(heading_rad);
        }
    }

    /// The robot frame of the same command returned by [`Self::step_from`].
    pub(crate) fn step_heading(&self) -> Option<f64> {
        self.step_heading_rad
    }

    /// Whether the last command returned stands still: zero velocity and
    /// zero turn rate, or no command yet.
    pub fn at_rest(&self) -> bool {
        let last = self.last();
        last.vx_mps == 0.0 && last.vy_mps == 0.0 && last.omega_rad_s == 0.0
    }

    /// Move every stored time by `offset_s` (a clock jump).
    pub fn shift(&mut self, offset_s: f64) {
        for sent in [&mut self.last, &mut self.before_last]
            .into_iter()
            .flatten()
        {
            sent.at_s += offset_s;
        }
    }

    /// Record the command actually sent in place of the result at `now_s`.
    /// Returns false when that time names no current command.
    pub fn amend(&mut self, now_s: f64, command: FieldCommand) -> bool {
        if let Some(last) = self.last.as_mut().filter(|last| last.at_s == now_s) {
            last.command = command;
            true
        } else {
            false
        }
    }

    /// Bound `desired`, issued at `now_s`, against the command before it and
    /// record the result.
    pub fn limit(
        &mut self,
        now_s: f64,
        desired: FieldCommand,
        limits: OutputLimits,
    ) -> FieldCommand {
        let desired = desired.finite_or_zero();
        let previous = match self.last {
            Some(last) if last.at_s == now_s => self.before_last,
            Some(last) if last.at_s < now_s => Some(last),
            // a clock that stepped back keeps the command, bounded over one loop
            Some(last) => Some(Sent {
                at_s: now_s - crate::replanner::NOMINAL_TICK_S,
                command: last.command,
                heading_rad: last.heading_rad,
            }),
            None => None,
        };
        let (from_s, from) = previous.map_or(
            (now_s - crate::replanner::NOMINAL_TICK_S, FieldCommand::ZERO),
            |sent| (sent.at_s, sent.command),
        );
        let dt = if now_s.is_finite() && from_s.is_finite() {
            (now_s - from_s).clamp(0.0, MAX_STEP_S)
        } else {
            crate::replanner::NOMINAL_TICK_S
        };
        let out = bounded(from, desired, dt, limits);
        self.step_from = Some((from, dt));
        self.step_heading_rad = previous.and_then(|sent| sent.heading_rad);
        if self.last.is_some_and(|last| last.at_s == now_s) {
            self.last = Some(Sent {
                at_s: now_s,
                command: out,
                heading_rad: None,
            });
        } else {
            self.before_last = previous;
            self.last = Some(Sent {
                at_s: now_s,
                command: out,
                heading_rad: None,
            });
        }
        out
    }
}

/// Bisect a bracket until its midpoint rounds to an endpoint, or 64 steps.
/// `below` keeps the lower endpoint on its original side of the boundary.
fn bisect(mut low: f64, mut high: f64, mut below: impl FnMut(f64) -> bool) -> (f64, f64) {
    for _ in 0..64 {
        let middle = 0.5 * (low + high);
        if middle == low || middle == high {
            break;
        }
        if below(middle) {
            low = middle;
        } else {
            high = middle;
        }
    }
    (low, high)
}

/// Replay the original midpoint sequence, evaluating only inside a certified
/// interval. All values at or below its low end satisfy `below`, and all
/// values at or above its high end do not.
fn bisect_hint(
    low: f64,
    high: f64,
    bracket: Option<(f64, f64)>,
    mut below: impl FnMut(f64) -> bool,
) -> (f64, f64) {
    bisect(low, high, |value| {
        if let Some((low, high)) = bracket {
            if value <= low {
                return true;
            }
            if value >= high {
                return false;
            }
        }
        below(value)
    })
}

/// The point of the ellipse `(x / along)^2 + (y / across)^2 <= 1` nearest
/// to `(x, y)`: the point itself when it lies inside. The nearest boundary
/// point is `(along^2 x / (t + along^2), across^2 y / (t + across^2))` for
/// the one `t > 0` that puts it on the boundary, found by bisection, so the
/// result is the same on every target.
fn nearest_in_ellipse(
    x: f64,
    y: f64,
    along: f64,
    across: f64,
    previous_t: &mut Option<f64>,
) -> (f64, f64) {
    if matches!(
        unit_hypot_cmp(x / along, y / across),
        Some(Ordering::Less | Ordering::Equal)
    ) {
        return (x, y);
    }
    let (a2, b2) = (along * along, across * across);
    let (ax, by) = (along * x, across * y);
    let outside = |t: f64| {
        let px = ax / (t + a2);
        let py = by / (t + b2);
        px * px + py * py > 1.0
    };
    let upper = ax.hypot_p(by);
    let bracket = nearest_bracket(a2, b2, ax, by, upper, *previous_t, outside);
    let (_, high) = if let Some((low, high)) = bracket
        .filter(|(low, high)| *low >= upper / 64.0 && *high <= upper && upper <= f64::MAX / 2.0)
    {
        // Above upper/64, the original interval reaches adjacent floats
        // within 64 steps when its midpoint sum cannot overflow. Its
        // monotone predicate has a unique final pair.
        bisect(low, high, outside)
    } else {
        bisect_hint(0.0, upper, bracket, outside)
    };
    *previous_t = Some(high);
    (a2 * x / (high + a2), b2 * y / (high + b2))
}

/// A verified bracket for the rounded projection predicate. Positive
/// denominators grow with t, so each squared quotient and their sum can
/// only decrease. Midpoints outside the bracket need no divisions. The
/// bisection retains its initial interval when 64 steps might stop before
/// adjacent floats or the bracket extends beyond its original endpoint.
/// Near the Newton estimate the bracket is the adjacent pair itself.
fn nearest_bracket(
    a2: f64,
    b2: f64,
    ax: f64,
    by: f64,
    upper: f64,
    previous_t: Option<f64>,
    outside: impl Fn(f64) -> bool,
) -> Option<(f64, f64)> {
    if !(a2 > 0.0 && b2 > 0.0 && a2.is_finite() && b2.is_finite() && upper.is_finite()) {
        return None;
    }
    let mut t = previous_t
        .filter(|t| *t >= 0.0 && *t <= upper)
        .unwrap_or_else(|| {
            if by == 0.0 {
                (ax.abs() - a2).max(0.0)
            } else if ax == 0.0 {
                (by.abs() - b2).max(0.0)
            } else {
                (upper - a2.min(b2)).max(0.0)
            }
        });
    for _ in 0..6 {
        let (da, db) = (t + a2, t + b2);
        let (ia, ib) = (1.0 / da, 1.0 / db);
        let (px, py) = (ax * ia, by * ib);
        let (px2, py2) = (px * px, py * py);
        let next = t + (px2 + py2 - 1.0) / (2.0 * (px2 * ia + py2 * ib));
        if (next - t).abs() <= 8.0 * f64::EPSILON * (t + a2.max(b2)) {
            if next >= 0.0 && next <= upper {
                t = next;
            }
            break;
        }
        t = if next >= 0.0 && next <= upper {
            next
        } else {
            0.5 * t
        };
    }
    // Probe outward from the estimate, each probe twice as many floats
    // beyond the last. The first probe whose answer differs bounds the
    // transition with the probe before it, and bisecting that gap ends at
    // the predicate's one adjacent pair, so both callers' bisections then
    // need no further evaluation. Twelve probes reach 4095 floats away.
    if t >= f64::MIN_POSITIVE && t <= upper {
        let mut step = 1_u64;
        if outside(t) {
            let mut low = t;
            for _ in 0..12 {
                let high = f64::from_bits(low.to_bits() + step);
                if high > upper {
                    break;
                }
                if !outside(high) {
                    return Some(bisect(low, high, &outside));
                }
                low = high;
                step *= 2;
            }
        } else {
            let mut high = t;
            for _ in 0..12 {
                let bits = high.to_bits();
                if bits < f64::MIN_POSITIVE.to_bits() + step {
                    break;
                }
                let low = f64::from_bits(bits - step);
                if outside(low) {
                    return Some(bisect(low, high, &outside));
                }
                high = low;
                step *= 2;
            }
        }
    }
    let radius = 4.0 * f64::EPSILON * (t + a2.min(b2));
    let low = (t - radius).max(0.0);
    let high = t + radius;
    if outside(low) && !outside(high) {
        return Some((low, high));
    }
    let radius = 32.0 * f64::EPSILON * (t + a2.max(b2));
    let low = (t - radius).max(0.0);
    let high = t + radius;
    (outside(low) && !outside(high)).then_some((low, high))
}

/// State shared by fits of the same step and half-axes. An identical
/// normalized direction gives the same projection and reconstructed step.
#[derive(Default)]
struct FitCache {
    t: Option<f64>,
    unit: Option<(f64, f64)>,
    step: (f64, f64),
}

/// The step `(dx, dy)` moved to the nearest one inside the acceleration
/// ellipse over `dt`, judged along and across `direction`.
fn fit_step(
    dx: f64,
    dy: f64,
    direction: (f64, f64),
    along: f64,
    across: f64,
    cache: &mut FitCache,
) -> (f64, f64) {
    let norm = direction.0.hypot_p(direction.1);
    if norm.is_nan() || norm <= 1e-12 {
        // no direction of travel: the whole step is along it
        let length = dx.hypot_p(dy);
        if length <= along {
            return (dx, dy);
        }
        let scale = along / length;
        return (dx * scale, dy * scale);
    }
    let (ux, uy) = (direction.0 / norm, direction.1 / norm);
    if let Some(unit) = cache.unit {
        if unit.0.to_bits() == ux.to_bits() && unit.1.to_bits() == uy.to_bits() {
            return cache.step;
        }
    }
    let (along_step, across_step) = (dx * ux + dy * uy, -dx * uy + dy * ux);
    let (a, c) = nearest_in_ellipse(along_step, across_step, along, across, &mut cache.t);
    if a == along_step && c == across_step {
        return (dx, dy);
    }
    let result = (a * ux - c * uy, a * uy + c * ux);
    cache.unit = Some((ux, uy));
    cache.step = result;
    result
}

/// How far the step from `from` to `to` over `dt` fills the acceleration
/// ellipse of `limits`: 1 on its edge, 0 without an acceleration bound.
pub fn step_load(from: FieldCommand, to: FieldCommand, dt: f64, limits: OutputLimits) -> f64 {
    let Some(acceleration) = bound(limits.max_acceleration_mps2) else {
        return 0.0;
    };
    let lateral = bound(limits.max_centripetal_mps2).unwrap_or(acceleration);
    let (along, across) = (acceleration * dt, lateral * dt);
    if along <= 0.0 {
        return f64::INFINITY;
    }
    ellipse_load(
        (to.vx_mps - from.vx_mps, to.vy_mps - from.vy_mps),
        from,
        along,
        across,
    )
}

/// How far `step` from `from` fills the ellipse of half-axes `along` and
/// `across` about the mean of the two velocities: 1 on its edge.
fn ellipse_load(step: (f64, f64), from: FieldCommand, along: f64, across: f64) -> f64 {
    let (mx, my) = (2.0 * from.vx_mps + step.0, 2.0 * from.vy_mps + step.1);
    let norm = mx.hypot_p(my);
    if norm.is_nan() || norm <= 1e-12 {
        return step.0.hypot_p(step.1) / along;
    }
    let (ux, uy) = (mx / norm, my / norm);
    let (a, c) = (step.0 * ux + step.1 * uy, -step.0 * uy + step.1 * ux);
    (a / along).hypot_p(c / across)
}

/// Compare correctly rounded hypot with 1 without constructing its value.
fn unit_hypot_cmp(x: f64, y: f64) -> Option<Ordering> {
    let sum = x * x + y * y;
    if sum < 1.0 - 4.0 * f64::EPSILON {
        return Some(Ordering::Less);
    }
    if sum > 1.0 + 4.0 * f64::EPSILON {
        return Some(Ordering::Greater);
    }
    if !sum.is_finite() {
        return x.hypot_p(y).partial_cmp(&1.0);
    }
    if x == 0.0 {
        return y.abs().partial_cmp(&1.0);
    }
    if y == 0.0 {
        return x.abs().partial_cmp(&1.0);
    }
    // At least one magnitude is >= 0.5 and <= 1 + 4 epsilon. Its exact
    // square in units of 2^-126 is an integer with 20 trailing zero bits.
    // Only the other square can lose fractional bits. Rounding that square
    // to odd preserves comparison with either even integer midpoint.
    let square = |v: f64| {
        let bits = v.abs().to_bits();
        let exponent = (bits >> 52) as i32;
        let fraction = bits & ((1u64 << 52) - 1);
        let mantissa = fraction | (u64::from(exponent != 0) << 52);
        let product = u128::from(mantissa) * u128::from(mantissa);
        let shift = 2 * (exponent.max(1) - 1075) + 126;
        if shift >= 0 {
            product << shift
        } else if shift <= -128 {
            u128::from(product != 0)
        } else {
            let lost = product & ((1u128 << -shift) - 1);
            (product >> -shift) | u128::from(lost != 0)
        }
    };
    let sum = square(x) + square(y);
    // The squared midpoints around 1 are (1 - 2^-54)^2 and
    // (1 + 2^-53)^2. Both ties round to 1, whose significand is even.
    let lower = (1u128 << 126) - (1u128 << 73) + (1u128 << 18);
    let upper = (1u128 << 126) + (1u128 << 74) + (1u128 << 20);
    Some(if sum < lower {
        Ordering::Less
    } else if sum > upper {
        Ordering::Greater
    } else {
        Ordering::Equal
    })
}

/// Compare the rounded load with 1. The unnormalized dot products avoid
/// square roots when their error interval stays wholly on one side.
fn ellipse_load_cmp(
    step: (f64, f64),
    from: FieldCommand,
    along: f64,
    across: f64,
    inverse_axes: (f64, f64),
) -> Option<Ordering> {
    let (mx, my) = (2.0 * from.vx_mps + step.0, 2.0 * from.vy_mps + step.1);
    let norm2 = mx * mx + my * my;
    if norm2 > 1.000_000_000_000_001e-24
        && norm2 < 1e200
        && along > 1e-100
        && along < 1e100
        && across > 1e-100
        && across < 1e100
    {
        let (xx, yy, xy, yx) = (step.0 * mx, step.1 * my, step.0 * my, step.1 * mx);
        let (a, c) = ((xx + yy) * inverse_axes.0, (-xy + yx) * inverse_axes.1);
        let (a_bound, c_bound) = (
            (xx.abs() + yy.abs()) * inverse_axes.0,
            (xy.abs() + yx.abs()) * inverse_axes.1,
        );
        let load2 = a * a + c * c;
        // With u = 2^-53, each dot product differs from the normalized
        // evaluation, multiplied by the exact norm, by at most 12u times
        // its absolute-product sum, including the rounded reciprocal.
        // Squaring and adding, including the rounded hypot's comparison
        // with 1, costs at most 64u times the squared sums plus norm2.
        // 128u also covers rounding this bound.
        // The normal norm2 and bounded axis ratio absorb subnormal rounding
        // into that allowance. Overflow or an overlapping error interval
        // leaves the exact comparison.
        let error = 64.0 * f64::EPSILON * (a_bound * a_bound + c_bound * c_bound + norm2);
        if error.is_finite() {
            if load2 < norm2 - error {
                return Some(Ordering::Less);
            }
            if load2 > norm2 + error {
                return Some(Ordering::Greater);
            }
        }
    }
    let norm = mx.hypot_p(my);
    if norm.is_nan() || norm <= 1e-12 {
        return (step.0.hypot_p(step.1) / along).partial_cmp(&1.0);
    }
    let (ux, uy) = (mx / norm, my / norm);
    let (a, c) = (step.0 * ux + step.1 * uy, -step.0 * uy + step.1 * ux);
    unit_hypot_cmp(a / along, c / across)
}

/// An interval containing every uncertain scale decision along a short ray.
/// The command at scale 1 must already be infeasible.
/// With q = 2 from and d = step, the unrounded squared load is
/// `s^2 ((q.d + s d.d)^2 / along^2 + cross(d,q)^2 / across^2) / |q+s d|^2`.
/// Its boundary is a quartic; Newton steps estimate its root.
///
/// Let k be the larger axis divided by the smaller. The direction's angular
/// derivative is at most `|d| / (|q|-|d|)`. Thus the load's logarithmic
/// derivative is at least `1/s - k |d| / (|q|-|d|)`, positive under the
/// short-ray check below. This proves monotonicity of the real load only.
/// Rounded velocities and normalized dot products can reverse a decision
/// near 1, so bisection retains its original midpoints within the interval.
///
/// Write P = |from.x|+|from.y| and D = |d.x|+|d.y|. The short-ray check gives
/// |q+s d| > 3 max(|q.x|,|q.y|)/4. Rounding the candidate and subtracting
/// from costs at most 4u(P+D); normalizing its mean and projecting costs
/// at most 32u(P+D)/min_axis in load, with u = 2^-53. The polynomial's
/// evaluation has the same bound. `error` allows 256u, including the
/// endpoint comparisons; the exponent bounds keep underflow negligible.
fn scale_bracket(
    step: (f64, f64),
    from: FieldCommand,
    along: f64,
    across: f64,
) -> Option<(f64, f64)> {
    let (qx, qy) = (2.0 * from.vx_mps, 2.0 * from.vy_mps);
    let qmax = qx.abs().max(qy.abs());
    let dsum = step.0.abs() + step.1.abs();
    let small = along.min(across);
    let large = along.max(across);
    if !(qmax > 2e-12
        && qmax < 1e40
        && small > 1e-40
        && large < 1e40
        && dsum * large < 0.25 * qmax * small)
    {
        return None;
    }
    let error =
        128.0 * f64::EPSILON * (1.0 + (from.vx_mps.abs() + from.vy_mps.abs() + dsum) / small);
    if error >= 1e-4 {
        return None;
    }
    let q2 = qx * qx + qy * qy;
    let dot = qx * step.0 + qy * step.1;
    let d2 = step.0 * step.0 + step.1 * step.1;
    let a = dot / along;
    let b = d2 / along;
    let c = (-step.0 * qy + step.1 * qx) / across;
    let c2 = c * c;
    let terms = |s: f64| {
        let along = a + s * b;
        let load = along * along + c2;
        let norm = q2 + s * (2.0 * dot + s * d2);
        (s * s * load, norm, along, load)
    };
    let mut s = 1.0;
    for _ in 0..6 {
        let (load, norm, along, radial) = terms(s);
        let derivative = 2.0 * (s * (radial + s * along * b - d2) - dot);
        let next = (s - (load - norm) / derivative).clamp(0.0, 1.0);
        if (next - s).abs() <= 8.0 * f64::EPSILON {
            break;
        }
        s = next;
    }
    let low = (s - 16.0 * error).max(0.0);
    let high = (s + 16.0 * error).min(1.0);
    let (lo_load, lo_norm, _, _) = terms(low);
    let (hi_load, hi_norm, _, _) = terms(high);
    (lo_load < lo_norm * (1.0 - 8.0 * error)
        && (high == 1.0 || hi_load > hi_norm * (1.0 + 8.0 * error)))
        .then_some((low, high))
}

/// `desired`, bounded against `from` over `dt` ([module docs](self)).
pub fn bounded(
    from: FieldCommand,
    desired: FieldCommand,
    dt: f64,
    limits: OutputLimits,
) -> FieldCommand {
    let mut target = desired;
    if let Some(speed) = bound(limits.max_speed_mps) {
        // The squared comparison certifies speeds separated from the cap
        // by more than the rounding of two products, a sum and hypot.
        let safely_inside = speed > 1e-100
            && speed < 1e100
            && target.vx_mps * target.vx_mps + target.vy_mps * target.vy_mps
                < (speed * speed) * (1.0 - 4.0 * f64::EPSILON);
        if !safely_inside {
            let magnitude = target.vx_mps.hypot_p(target.vy_mps);
            if magnitude > speed {
                let scale = speed / magnitude;
                target.vx_mps *= scale;
                target.vy_mps *= scale;
            }
        }
    }
    if let Some(acceleration) = bound(limits.max_acceleration_mps2) {
        let lateral = bound(limits.max_centripetal_mps2).unwrap_or(acceleration);
        let (along, across) = (acceleration * dt, lateral * dt);
        let dx = target.vx_mps - from.vx_mps;
        let dy = target.vy_mps - from.vy_mps;
        // The inscribed circle fits every mean direction. The L1 bound
        // leaves eight epsilon for normalization and the rotated sums.
        let small = along.min(across);
        let safely_inside = small > 1e-100
            && small < 1e100
            && dx.abs() + dy.abs() < small * (1.0 - 8.0 * f64::EPSILON);
        let inverse_axes = if along > 0.0 && !safely_inside {
            (1.0 / along, 1.0 / across)
        } else {
            (0.0, 0.0)
        };
        if along <= 0.0 {
            target.vx_mps = from.vx_mps;
            target.vy_mps = from.vy_mps;
        } else if !safely_inside
            && ellipse_load_cmp((dx, dy), from, along, across, inverse_axes)
                == Some(Ordering::Greater)
        {
            // the step is judged across the mean of the two velocities, the
            // chord's own direction on a curve taken at constant speed. The
            // mean moves with the step that fits, so the fit is settled over
            // a few passes, each from the original step.
            let mut step = (dx, dy);
            let mut fit = FitCache::default();
            for _ in 0..4 {
                let direction = (2.0 * from.vx_mps + step.0, 2.0 * from.vy_mps + step.1);
                let next = fit_step(dx, dy, direction, along, across, &mut fit);
                if next == step {
                    break;
                }
                step = next;
            }
            // Scaling changes the mean direction and therefore the ellipse.
            // Keep a feasible lower endpoint while bisecting the scale, testing
            // the rounded command that will actually be returned.
            let candidate =
                |scale: f64| (from.vx_mps + step.0 * scale, from.vy_mps + step.1 * scale);
            let fits = |velocity: (f64, f64)| {
                matches!(
                    ellipse_load_cmp(
                        (velocity.0 - from.vx_mps, velocity.1 - from.vy_mps),
                        from,
                        along,
                        across,
                        inverse_axes,
                    ),
                    Some(Ordering::Less | Ordering::Equal)
                )
            };
            let full_candidate = candidate(1.0);
            if !fits(full_candidate) {
                let bracket = scale_bracket(step, from, along, across);
                // Distinct scales can round to the same velocity. Reuse a
                // predicate result only for identical command bits.
                let mut inside = None;
                let mut outside = [full_candidate.0.to_bits(), full_candidate.1.to_bits()];
                let (low, _) = bisect_hint(0.0, 1.0, bracket, |scale| {
                    let velocity = candidate(scale);
                    let bits = [velocity.0.to_bits(), velocity.1.to_bits()];
                    if inside == Some(bits) {
                        return true;
                    }
                    if outside == bits {
                        return false;
                    }
                    let feasible = fits(velocity);
                    if feasible {
                        inside = Some(bits);
                    } else {
                        outside = bits;
                    }
                    feasible
                });
                (target.vx_mps, target.vy_mps) = candidate(low);
            } else if step != (dx, dy) {
                (target.vx_mps, target.vy_mps) = full_candidate;
            }
        }
    }
    if let Some(rate) = bound(limits.max_angular_velocity_rad_s) {
        target.omega_rad_s = target.omega_rad_s.clamp(-rate, rate);
    }
    if let Some(alpha) = bound(limits.max_angular_acceleration_rad_s2) {
        let step = alpha * dt;
        target.omega_rad_s = target
            .omega_rad_s
            .clamp(from.omega_rad_s - step, from.omega_rad_s + step);
    }
    target
}

/// Brake while a route's runtime is being built. `history` holds the latest
/// and preceding field commands as `[time, vx, vy, omega, heading]`; NaN times mean
/// no record. `motion` seeds an empty history in the robot frame.
/// `limits` contains linear acceleration, angular acceleration, mecanum
/// strafe efficiency and turn radius, and differential track width.
/// Zero wheel parameters disable that wheel model. Braking preserves the
/// field direction where the wheel-step bounds permit it. Wheel changes
/// use each stored command's original robot frame.
pub fn brake(
    now_s: f64,
    heading_rad: f64,
    motion: [f64; 3],
    limits: [f64; 5],
    history: &mut [f64; 10],
) -> [f64; 3] {
    if !now_s.is_finite() || !heading_rad.is_finite() {
        *history = [f64::NAN; 10];
        return [0.0; 3];
    }
    let (sin_h, cos_h) = heading_rad.sin_cos_p();
    let last: [f64; 5] = history[..5].try_into().unwrap();
    let before: [f64; 5] = history[5..].try_into().unwrap();
    let mut from = if last[0] == now_s { before } else { last };
    if !from[0].is_finite() {
        let motion = if motion.iter().all(|v| v.is_finite()) {
            motion
        } else {
            [0.0; 3]
        };
        from = [
            now_s - crate::replanner::NOMINAL_TICK_S,
            motion[0] * cos_h - motion[1] * sin_h,
            motion[0] * sin_h + motion[1] * cos_h,
            motion[2],
            heading_rad,
        ];
    } else if from[0] > now_s {
        from[0] = now_s - crate::replanner::NOMINAL_TICK_S;
    }
    let dt = (now_s - from[0]).clamp(0.0, MAX_STEP_S);
    let previous = [
        from[1] * cos_h + from[2] * sin_h,
        -from[1] * sin_h + from[2] * cos_h,
        from[3],
    ];
    let remaining = |speed: f64, acceleration: f64| {
        if speed > 0.0 {
            bound(acceleration).map_or(0.0, |a| (1.0 - a * dt / speed).max(0.0))
        } else {
            0.0
        }
    };
    let mut scale =
        remaining(from[1].hypot_p(from[2]), limits[0]).max(remaining(from[3].abs(), limits[1]));
    if limits[2] > 0.0 {
        let wheel =
            previous[0].abs() + previous[1].abs() / limits[2] + limits[3] * previous[2].abs();
        scale = scale.max(remaining(wheel, limits[0]));
    } else if limits[4] > 0.0 {
        let wheel = previous[0].abs() + 0.5 * limits[4] * previous[2].abs();
        scale = scale.max(remaining(wheel, limits[0]));
    }
    let mut out = previous.map(|v| v * scale);
    if limits[2] > 0.0 || limits[4] > 0.0 {
        let (sin_before, cos_before) = from[4].sin_cos_p();
        let sent = [
            from[1] * cos_before + from[2] * sin_before,
            -from[1] * sin_before + from[2] * cos_before,
            from[3],
        ];
        let dx = out[0] - sent[0];
        let dy = if limits[2] > 0.0 {
            (out[1] - sent[1]) / limits[2]
        } else {
            0.0
        };
        let radius = if limits[2] > 0.0 {
            limits[3]
        } else {
            limits[4] * 0.5
        };
        let change = dx.abs() + dy.abs() + radius * (out[2] - sent[2]).abs();
        if let Some(acceleration) = bound(limits[0]) {
            if change > acceleration * dt {
                let slew = acceleration * dt / change;
                out = std::array::from_fn(|i| sent[i] + slew * (out[i] - sent[i]));
            }
        }
        if limits[4] > 0.0 {
            out[1] = 0.0;
        }
    }
    history[..5].copy_from_slice(&[
        now_s,
        out[0] * cos_h - out[1] * sin_h,
        out[0] * sin_h + out[1] * cos_h,
        out[2],
        heading_rad,
    ]);
    history[5..].copy_from_slice(&from);
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    const LIMITS: OutputLimits = OutputLimits {
        max_speed_mps: 2.0,
        max_acceleration_mps2: 6.0,
        max_centripetal_mps2: 8.0,
        max_angular_velocity_rad_s: 3.0,
        max_angular_acceleration_rad_s2: 6.0,
    };

    fn cmd(vx: f64, vy: f64, omega: f64) -> FieldCommand {
        FieldCommand {
            vx_mps: vx,
            vy_mps: vy,
            omega_rad_s: omega,
        }
    }

    #[test]
    fn a_command_inside_every_bound_passes_bit_for_bit() {
        let mut limiter = OutputLimiter::default();
        let first = cmd(0.1, 0.02, 0.05);
        assert_eq!(limiter.limit(0.0, first, LIMITS), first);
        let second = cmd(0.2, 0.03, 0.1);
        assert_eq!(limiter.limit(0.02, second, LIMITS), second);
    }

    #[test]
    fn from_rest_the_first_step_is_one_loop_of_acceleration() {
        let mut limiter = OutputLimiter::default();
        let out = limiter.limit(0.0, cmd(1.0, 0.0, 0.0), LIMITS);
        assert!((out.vx_mps - 6.0 * 0.02).abs() < 1e-12);
        assert_eq!(out.vy_mps, 0.0);
    }

    #[test]
    fn a_step_to_zero_ramps_at_the_acceleration_limit() {
        let mut limiter = OutputLimiter::default();
        let mut t = 0.0;
        let mut v = 0.0;
        for _ in 0..40 {
            v = limiter.limit(t, cmd(2.0, 0.0, 0.0), LIMITS).vx_mps;
            t += 0.02;
        }
        assert_eq!(v, 2.0);
        let mut ticks = 0;
        while !limiter.at_rest() {
            let out = limiter.limit(t, FieldCommand::ZERO, LIMITS);
            assert!(v - out.vx_mps <= 6.0 * 0.02 + 1e-12);
            v = out.vx_mps;
            t += 0.02;
            ticks += 1;
        }
        assert_eq!(ticks, 17);
    }

    #[test]
    fn a_turn_at_the_centripetal_limit_passes() {
        // constant speed 2 m/s on a circle with 8 m/s^2 of lateral acceleration
        let (speed, lateral, dt) = (2.0_f64, 8.0_f64, 0.02_f64);
        let rate = lateral / speed;
        let mut limiter = OutputLimiter {
            last: Some(Sent {
                at_s: 0.0,
                command: cmd(speed, 0.0, 0.0),
                heading_rad: None,
            }),
            ..OutputLimiter::default()
        };
        let turned = cmd(
            speed * (rate * dt).cos_p() * 0.999_999,
            speed * (rate * dt).sin_p() * 0.999_999,
            0.0,
        );
        assert_eq!(limiter.limit(dt, turned, LIMITS), turned);
    }

    #[test]
    fn speed_and_turn_rate_are_capped() {
        let mut limiter = OutputLimiter::default();
        let mut t = 0.0;
        let mut out = FieldCommand::ZERO;
        for _ in 0..200 {
            out = limiter.limit(t, cmd(5.0, 0.0, 10.0), LIMITS);
            t += 0.02;
        }
        assert!((out.vx_mps - 2.0).abs() < 1e-12);
        assert!((out.omega_rad_s - 3.0).abs() < 1e-12);
    }

    #[test]
    fn a_replacement_is_bounded_against_the_command_before_it() {
        let mut limiter = OutputLimiter::default();
        limiter.limit(0.0, cmd(0.1, 0.0, 0.0), LIMITS);
        let out = limiter.limit(0.02, cmd(1.0, 0.0, 0.0), LIMITS);
        assert!((out.vx_mps - 0.22).abs() < 1e-12);
        let again = limiter.limit(0.02, cmd(1.0, 0.0, 0.0), LIMITS);
        assert_eq!(again, out);
    }

    #[test]
    fn unset_bounds_do_not_apply() {
        let mut limiter = OutputLimiter::default();
        let wild = cmd(30.0, -4.0, 50.0);
        assert_eq!(limiter.limit(0.0, wild, OutputLimits::NONE), wild);
    }

    #[test]
    fn bisection_stops_at_adjacent_floats_and_keeps_its_bracket() {
        let mut calls = 0;
        let boundary = 0.7;
        let (low, high) = bisect(0.0, 1.0, |value| {
            calls += 1;
            value <= boundary
        });
        assert!(low <= boundary && high > boundary);
        assert_eq!(high.to_bits(), low.to_bits() + 1);
        assert!(calls <= 53, "{calls} evaluations for an exhausted bracket");
    }

    #[test]
    fn random_requests_stay_inside_their_own_mean_velocity_ellipse() {
        let mut state = 0x05ee_d246_u64;
        let mut random = || {
            state = state.wrapping_mul(6364136223846793005).wrapping_add(1);
            (state >> 11) as f64 / ((1_u64 << 53) as f64)
        };
        let mut worst = 0.0_f64;
        for case in 0..100_000 {
            let from = cmd(20.0 * random() - 10.0, 20.0 * random() - 10.0, 0.0);
            let desired = cmd(20.0 * random() - 10.0, 20.0 * random() - 10.0, 0.0);
            let dt = 0.005 + 0.095 * random();
            let mut limits = OutputLimits {
                max_speed_mps: 0.1 + 10.0 * random(),
                max_acceleration_mps2: 0.1 + 20.0 * random(),
                max_centripetal_mps2: 0.1 + 20.0 * random(),
                ..OutputLimits::NONE
            };
            if case % 3 == 0 {
                limits.max_acceleration_mps2 = 0.001 + random();
                limits.max_centripetal_mps2 = 100.0 + 900.0 * random();
            } else if case % 3 == 1 {
                limits.max_acceleration_mps2 = 100.0 + 900.0 * random();
                limits.max_centripetal_mps2 = 0.001 + random();
            }
            let out = bounded(from, desired, dt, limits);
            let load = step_load(from, out, dt, limits);
            worst = worst.max(load);
            assert!(
                load <= 1.0 + 1e-9,
                "case {case}: load {load}, from {from:?}, desired {desired:?}, dt {dt}, limits {limits:?}, out {out:?}"
            );
            if step_load(from, desired, dt, limits) <= 1.0
                && desired.vx_mps.hypot_p(desired.vy_mps) <= limits.max_speed_mps
            {
                assert_eq!(out, desired, "an admissible command must pass unchanged");
            }
        }
        eprintln!("maximum ellipse load over 100000 requests: {worst:.12}");
    }

    #[test]
    fn pending_build_brakes_measured_motion_and_repeated_ticks_only_once() {
        let mut history = [f64::NAN; 10];
        let limits = [1.0, 2.0, 0.0, 0.0, 0.0];
        let first = brake(0.0, 0.0, [2.0, 0.0, 0.0], limits, &mut history);
        assert_eq!(first, [1.98, 0.0, 0.0]);
        assert_eq!(brake(0.0, 0.0, first, limits, &mut history), first);
        assert_eq!(
            brake(0.02, 0.0, [9.0; 3], limits, &mut history),
            [1.96, 0.0, 0.0]
        );
        let turned = brake(
            0.04,
            std::f64::consts::FRAC_PI_2,
            [0.0; 3],
            limits,
            &mut history,
        );
        assert!(turned[0].abs() < 1e-12);
        assert!((turned[1] + 1.94).abs() < 1e-12);
    }

    #[test]
    fn pending_build_braking_bounds_turning_wheels_in_their_original_frame() {
        for wheel in [[0.8, 0.5, 0.0], [0.0, 0.0, 0.6]] {
            let limits = [1.0, 2.0, wheel[0], wheel[1], wheel[2]];
            let mut history = [f64::NAN; 10];
            let mut previous = [2.0, 0.0, 0.2];
            let mut heading = 0.0;
            let wheels = |command: [f64; 3]| {
                let lateral = if wheel[0] > 0.0 {
                    command[1] / wheel[0]
                } else {
                    0.0
                };
                let turn = if wheel[0] > 0.0 {
                    wheel[1]
                } else {
                    wheel[2] * 0.5
                } * command[2];
                [
                    command[0] - lateral - turn,
                    command[0] + lateral + turn,
                    command[0] + lateral - turn,
                    command[0] - lateral + turn,
                ]
            };
            for tick in 0..200 {
                let now = tick as f64 * 0.02;
                let out = brake(now, heading, previous, limits, &mut history);
                assert_eq!(brake(now, heading, out, limits, &mut history), out);
                for (before, after) in wheels(previous).into_iter().zip(wheels(out)) {
                    assert!(
                        (after - before).abs() <= 0.02 + 1e-12,
                        "{previous:?} -> {out:?}"
                    );
                }
                if wheel[2] > 0.0 {
                    assert_eq!(out[1], 0.0);
                }
                assert!((out[2] - previous[2]).abs() <= 0.04 + 1e-12);
                heading += out[2] * 0.02;
                previous = out;
            }
            assert_eq!(previous, [0.0; 3]);
        }
    }
}

#[cfg(test)]
#[path = "../tests/support/output_limit_oracle.rs"]
mod oracle;

#[cfg(test)]
#[path = "../tests/support/output_limit_differential.rs"]
mod differential;
