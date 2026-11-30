//! Exact-output reference for the acceleration limiter.

#![allow(dead_code)]

use super::{FieldCommand, OutputLimits};
use crate::portable_math::PortableMath;

fn bound(value: f64) -> Option<f64> {
    (value.is_finite() && value > 0.0).then_some(value)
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

/// The point of the ellipse `(x / along)^2 + (y / across)^2 <= 1` nearest
/// to `(x, y)`: the point itself when it lies inside. The nearest boundary
/// point is `(along^2 x / (t + along^2), across^2 y / (t + across^2))` for
/// the one `t > 0` that puts it on the boundary, found by bisection, so the
/// result is the same on every target.
fn nearest_in_ellipse(x: f64, y: f64, along: f64, across: f64) -> (f64, f64) {
    let load = (x / along).hypot_p(y / across);
    if load <= 1.0 {
        return (x, y);
    }
    let (a2, b2) = (along * along, across * across);
    let outside = |t: f64| {
        let px = along * x / (t + a2);
        let py = across * y / (t + b2);
        px * px + py * py > 1.0
    };
    let (_, high) = bisect(0.0, (along * x).hypot_p(across * y), outside);
    (a2 * x / (high + a2), b2 * y / (high + b2))
}

/// The step `(dx, dy)` moved to the nearest one inside the acceleration
/// ellipse over `dt`, judged along and across `direction`.
fn fit_step(dx: f64, dy: f64, direction: (f64, f64), along: f64, across: f64) -> (f64, f64) {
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
    let (along_step, across_step) = (dx * ux + dy * uy, -dx * uy + dy * ux);
    let (a, c) = nearest_in_ellipse(along_step, across_step, along, across);
    if a == along_step && c == across_step {
        return (dx, dy);
    }
    (a * ux - c * uy, a * uy + c * ux)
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

/// `desired`, bounded against `from` over `dt` ([module docs](self)).
pub fn bounded(
    from: FieldCommand,
    desired: FieldCommand,
    dt: f64,
    limits: OutputLimits,
) -> FieldCommand {
    let mut target = desired;
    if let Some(speed) = bound(limits.max_speed_mps) {
        let magnitude = target.vx_mps.hypot_p(target.vy_mps);
        if magnitude > speed {
            let scale = speed / magnitude;
            target.vx_mps *= scale;
            target.vy_mps *= scale;
        }
    }
    if let Some(acceleration) = bound(limits.max_acceleration_mps2) {
        let lateral = bound(limits.max_centripetal_mps2).unwrap_or(acceleration);
        let (along, across) = (acceleration * dt, lateral * dt);
        let dx = target.vx_mps - from.vx_mps;
        let dy = target.vy_mps - from.vy_mps;
        if along <= 0.0 {
            target.vx_mps = from.vx_mps;
            target.vy_mps = from.vy_mps;
        } else if ellipse_load((dx, dy), from, along, across) > 1.0 {
            // the step is judged across the mean of the two velocities, the
            // chord's own direction on a curve taken at constant speed. The
            // mean moves with the step that fits, so the fit is settled over
            // a few passes, each from the original step.
            let mut step = (dx, dy);
            for _ in 0..4 {
                let direction = (2.0 * from.vx_mps + step.0, 2.0 * from.vy_mps + step.1);
                let next = fit_step(dx, dy, direction, along, across);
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
                ellipse_load(
                    (velocity.0 - from.vx_mps, velocity.1 - from.vy_mps),
                    from,
                    along,
                    across,
                ) <= 1.0
            };
            if !fits(candidate(1.0)) {
                let (low, _) = bisect(0.0, 1.0, |scale| fits(candidate(scale)));
                (target.vx_mps, target.vy_mps) = candidate(low);
            } else if step != (dx, dy) {
                (target.vx_mps, target.vy_mps) = candidate(1.0);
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
