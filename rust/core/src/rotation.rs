//! deterministic per-segment rotation: a start heading plus rotation keyframes
//! ("be at this angle by this fraction of the segment"), compiled into a
//! per-sample heading + angular-velocity profile.

use serde::{Deserialize, Serialize};

use crate::field::{wrap_pi, Point2d, SymmetryKind};

pub(crate) mod angular_profile {
    //! Continuous cubic heading profiles with exact velocity and acceleration bounds.

    use crate::field::wrap_pi;
    use crate::rotation::{HeadingSpec, RotationKeyframe};

    #[derive(Clone)]
    pub(crate) struct AngularSpan {
        pub start_s: f64,
        pub duration_s: f64,
        angle: f64,
        linear: f64,
        quadratic: f64,
        cubic: f64,
        velocity_cap: f64,
        /// whether `velocity_cap` bounds this span even where the span starts
        /// at it: a stretch of a turn that cruises at its cap or slows from
        /// it. Elsewhere a span that starts at its cap is a braking span,
        /// whose cap is only the rate it starts at.
        pub(crate) held_to_cap: bool,
        roots: std::sync::OnceLock<[f64; 2]>,
    }

    // Cached extrema do not participate in profile equality or plan digests.
    impl std::fmt::Debug for AngularSpan {
        fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
            f.debug_struct("AngularSpan")
                .field("start_s", &self.start_s)
                .field("duration_s", &self.duration_s)
                .field("angle", &self.angle)
                .field("linear", &self.linear)
                .field("quadratic", &self.quadratic)
                .field("cubic", &self.cubic)
                .field("velocity_cap", &self.velocity_cap)
                .finish()
        }
    }

    impl PartialEq for AngularSpan {
        fn eq(&self, other: &Self) -> bool {
            self.start_s == other.start_s
                && self.duration_s == other.duration_s
                && self.angle == other.angle
                && self.linear == other.linear
                && self.quadratic == other.quadratic
                && self.cubic == other.cubic
                && self.velocity_cap == other.velocity_cap
                && self.held_to_cap == other.held_to_cap
        }
    }

    impl AngularSpan {
        fn new(
            start_s: f64,
            duration_s: f64,
            angle: f64,
            delta: f64,
            velocities: [f64; 2],
            velocity_cap: f64,
        ) -> Self {
            let [initial, final_velocity] = velocities;
            Self {
                start_s,
                duration_s,
                angle,
                linear: initial * duration_s,
                quadratic: 3.0 * delta - (2.0 * initial + final_velocity) * duration_s,
                cubic: -2.0 * delta + (initial + final_velocity) * duration_s,
                velocity_cap,
                held_to_cap: false,
                roots: std::sync::OnceLock::new(),
            }
        }

        // Roots use the local parameter, so shifting or stretching time keeps them valid.
        fn derivative_roots(&self) -> &[f64; 2] {
            self.roots.get_or_init(|| {
                let (a, b, c) = (3.0 * self.cubic, 2.0 * self.quadratic, self.linear);
                let mut roots = [f64::NAN; 2];
                if a.abs() > 1e-15 {
                    let disc = b * b - 4.0 * a * c;
                    if disc >= 0.0 {
                        let root = disc.sqrt();
                        roots[0] = (-b - root) / (2.0 * a);
                        roots[1] = (-b + root) / (2.0 * a);
                    }
                } else if b.abs() > 1e-15 {
                    roots[0] = -c / b;
                }
                roots
            })
        }

        fn at(&self, elapsed_s: f64) -> (f64, f64) {
            let t = (elapsed_s / self.duration_s).clamp(0.0, 1.0);
            (
                self.angle + t * (self.linear + t * (self.quadratic + t * self.cubic)),
                (self.linear + t * (2.0 * self.quadratic + 3.0 * t * self.cubic)) / self.duration_s,
            )
        }

        /// For a positive finite duration, division is monotone on nonnegative
        /// numerators. Their maximum needs one quotient, with the same rounding
        /// as the maximum of both quotients. The end's local parameter is one.
        #[inline]
        fn endpoint_velocity_bound(&self) -> f64 {
            let end = self.linear + (2.0 * self.quadratic + 3.0 * self.cubic);
            self.linear.abs().max(end.abs()) / self.duration_s
        }

        fn extrema(&self) -> (f64, f64) {
            if !self.duration_s.is_finite()
                || self.duration_s <= 0.0
                || ![self.linear, self.quadratic, self.cubic]
                    .iter()
                    .all(|value| value.is_finite())
            {
                return (f64::INFINITY, f64::INFINITY);
            }
            let mut velocity = self.endpoint_velocity_bound();
            if self.cubic != 0.0 {
                let t = -self.quadratic / (3.0 * self.cubic);
                if t > 0.0 && t < 1.0 {
                    velocity = velocity.max(self.at(t * self.duration_s).1.abs());
                }
            }
            let acceleration = (2.0 * self.quadratic)
                .abs()
                .max((2.0 * self.quadratic + 6.0 * self.cubic).abs())
                / self.duration_s
                / self.duration_s;
            (velocity, acceleration)
        }
    }

    #[derive(Clone, PartialEq)]
    pub(crate) struct AngularProfile {
        pub(crate) distance: Option<Box<crate::trajectory::aims::DistanceHeading>>,
        pub spans: Vec<AngularSpan>,
        pub acceleration_cap: f64,
        initial_angle: f64,
        final_angle: f64,
    }

    impl std::fmt::Debug for AngularProfile {
        fn fmt(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
            let mut debug = formatter.debug_struct("AngularProfile");
            debug
                .field("spans", &self.spans)
                .field("acceleration_cap", &self.acceleration_cap)
                .field("initial_angle", &self.initial_angle)
                .field("final_angle", &self.final_angle);
            if let Some(distance) = &self.distance {
                debug.field("distance", distance);
            }
            debug.finish()
        }
    }

    fn speed_cap(value: f64) -> f64 {
        if value.is_finite() && value > 0.0 {
            value
        } else {
            f64::INFINITY
        }
    }

    /// A starting turn rate at or below this magnitude is rest. The rate is
    /// seeded from the last angular command, which can leave a residue near
    /// zero; a turn from such a rate is sized, and its profile begins,
    /// exactly as one from a stop.
    const REST_RATE_RAD_S: f64 = 1e-9;

    fn initial_velocity(spec: &HeadingSpec) -> f64 {
        let velocity = spec.initial_angular_velocity_rad_s;
        if velocity.is_finite() && velocity.abs() > REST_RATE_RAD_S {
            velocity
        } else {
            0.0
        }
    }

    /// The turn from `angle`, entered at `velocity`, to `target`: the
    /// shortest one, or, for a start that needs half a turn or more to stop
    /// under `alpha_cap`, the one that ends nearest where it stops. The
    /// shortest would turn back a whole revolution from there.
    pub(crate) fn turn_from(angle: f64, target: f64, velocity: f64, alpha_cap: f64) -> f64 {
        let delta = wrap_pi(target - angle);
        let stop = 0.5 * velocity * velocity.abs() / alpha_cap;
        if stop.is_finite() && stop.abs() > std::f64::consts::PI - 1e-9 {
            stop + wrap_pi(delta - stop)
        } else {
            delta
        }
    }

    /// The angular acceleration cap of the turn that reaches `key`: the
    /// spec's, lowered to the key's own where it has one.
    fn key_acceleration(spec: &HeadingSpec, key: &RotationKeyframe) -> f64 {
        key.max_turn_acceleration_rad_s2
            .map_or(spec.max_angular_acceleration_rad_s2, |cap| {
                cap.min(spec.max_angular_acceleration_rad_s2)
            })
    }

    fn goals(spec: &HeadingSpec) -> Vec<RotationKeyframe> {
        if spec.keyframes.is_empty() {
            vec![RotationKeyframe {
                at_fraction: 1.0,
                angle_rad: spec.start_heading_rad,
                max_turn_rate_rad_s: None,
                max_turn_acceleration_rad_s2: None,
            }]
        } else {
            spec.keyframes.clone()
        }
    }

    /// How a start turning faster than the rate cap slows to it before
    /// translation starts: the time it takes, the angle it turns and the
    /// rate it leaves. A start within the cap keeps its rate and takes none.
    pub(crate) fn braking_start(spec: &HeadingSpec) -> (f64, f64, f64) {
        let velocity = initial_velocity(spec);
        let first = spec.keyframes.first().and_then(|first| {
            spec.keyframes
                .iter()
                .take_while(|key| key.at_fraction == first.at_fraction)
                .last()
        });
        let cap = speed_cap(spec.max_angular_velocity_rad_s).min(
            first
                .and_then(|key| key.max_turn_rate_rad_s)
                .map_or(f64::INFINITY, speed_cap),
        );
        let final_velocity = velocity.clamp(-cap, cap);
        let duration = (velocity - final_velocity).abs() / spec.max_angular_acceleration_rad_s2;
        (
            duration,
            (velocity + final_velocity) * 0.5 * duration,
            final_velocity,
        )
    }

    /// The least time any heading profile needs to turn through `delta`
    /// from `velocity` and stop there with acceleration within `alpha_cap`:
    /// full acceleration toward the target, then full braking. A start moving
    /// away from the target, or too fast to stop before it, brakes to rest
    /// first and then makes the rest-to-rest move back. No cubic turn is
    /// shorter.
    fn bang_bang_duration(delta: f64, velocity: f64, alpha_cap: f64) -> f64 {
        if !(alpha_cap.is_finite() && alpha_cap > 0.0) {
            return 0.0;
        }
        let toward = if delta < 0.0 { -velocity } else { velocity };
        let distance = delta.abs();
        let stopping = toward * toward / (2.0 * alpha_cap);
        if toward >= 0.0 && stopping <= distance {
            let peak = (alpha_cap * distance + 0.5 * toward * toward).sqrt();
            (2.0 * peak - toward) / alpha_cap
        } else if toward >= 0.0 {
            (toward + 2.0 * ((stopping - distance) * alpha_cap).sqrt()) / alpha_cap
        } else {
            (-toward + 2.0 * ((distance + stopping) * alpha_cap).sqrt()) / alpha_cap
        }
    }

    /// Every duration above zero at which one of the cubic's limits changes
    /// between held and broken, for a turn through `delta` from `velocity` to
    /// rest. With the turn taken toward positive angles (`d = |delta|`, `u`
    /// the starting rate signed toward the target), a duration `T` gives the
    /// acceleration `6d/T^2 - 4u/T` at the start and `2u/T - 6d/T^2` at the
    /// end, the cubic's only extremes of acceleration, so each bound on them is
    /// a quadratic in `T`:
    ///
    /// `A T^2 + 4u T - 6d >= 0`, `A T^2 - 4u T + 6d >= 0`,
    /// `A T^2 - 2u T + 6d >= 0`, `A T^2 + 2u T - 6d >= 0`.
    ///
    /// The rate starts at `u` and ends at 0. Between them it peaks at
    /// `-(uT - 3d)^2 / (3T (uT - 2d))`, where the peak's instant
    /// `(2uT - 3d) / (3(uT - 2d))` lies inside the span, so the rate bound
    /// `W` is `3W T |uT - 2d| - (uT - 3d)^2 >= 0`, a quadratic on each side of
    /// `T = 2d/u`; the peak's instant reaches the span's ends at `T = 1.5d/u`
    /// and `T = 3d/u`. Between two neighboring durations of the returned set
    /// every limit keeps one state, so the feasible durations are a union of
    /// whole gaps between them.
    fn limit_crossings(delta: f64, velocity: f64, omega_cap: f64, alpha_cap: f64) -> [f64; 15] {
        let sign = if delta != 0.0 {
            delta.signum()
        } else {
            velocity.signum()
        };
        let (d, u) = (delta * sign, velocity * sign);
        let mut crossings = [f64::NAN; 15];
        let mut count = 0;
        let mut push = |duration: f64| {
            if duration.is_finite() && duration > 0.0 {
                crossings[count] = duration;
                count += 1;
            }
        };
        let mut roots = |a: f64, b: f64, c: f64| {
            if a == 0.0 {
                if b != 0.0 {
                    push(-c / b);
                }
                return;
            }
            let discriminant = b * b - 4.0 * a * c;
            if discriminant < 0.0 {
                return;
            }
            let q = -0.5 * (b + b.signum() * discriminant.sqrt());
            if q != 0.0 {
                push(q / a);
                push(c / q);
            }
        };
        if alpha_cap.is_finite() && alpha_cap > 0.0 {
            roots(alpha_cap, 4.0 * u, -6.0 * d);
            roots(alpha_cap, -4.0 * u, 6.0 * d);
            roots(alpha_cap, -2.0 * u, 6.0 * d);
            roots(alpha_cap, 2.0 * u, -6.0 * d);
        }
        if omega_cap.is_finite() {
            let w = omega_cap;
            roots(3.0 * w * u - u * u, 6.0 * d * (u - w), -9.0 * d * d);
            roots(-3.0 * w * u - u * u, 6.0 * d * (u + w), -9.0 * d * d);
            if u != 0.0 {
                push(1.5 * d / u);
                push(2.0 * d / u);
                push(3.0 * d / u);
            }
        }
        crossings
    }

    /// The least duration at or above `bound` whose cubic keeps both caps,
    /// found from the durations where a limit changes state
    /// ([`limit_crossings`]): the bound itself when it is feasible, else the
    /// start of the first gap above it whose midpoint is. `None` when no gap
    /// is feasible, as for a starting rate over the rate cap.
    fn least_feasible_span(
        delta: f64,
        velocity: f64,
        omega_cap: f64,
        alpha_cap: f64,
        bound: f64,
        feasible: impl Fn(f64) -> bool,
    ) -> Option<f64> {
        if feasible(bound) {
            return Some(bound);
        }
        let mut crossings = limit_crossings(delta, velocity, omega_cap, alpha_cap);
        crossings.sort_unstable_by(f64::total_cmp);
        let mut left = bound;
        for right in crossings
            .iter()
            .copied()
            .filter(|&duration| duration > bound)
            .map(Some)
            .chain([None])
        {
            let probe = right.map_or(2.0 * left, |right| 0.5 * (left + right));
            if feasible(probe) {
                // the gap is feasible from its start; that start is a root,
                // held within the check's tolerance, or the bisection closes
                // on it when rounding leaves it just outside.
                let (mut short, mut long) = (left, probe);
                if feasible(short) {
                    return Some(short);
                }
                for _ in 0..64 {
                    let mid = 0.5 * (short + long);
                    if mid <= short || mid >= long {
                        break;
                    }
                    if feasible(mid) {
                        long = mid;
                    } else {
                        short = mid;
                    }
                }
                return Some(long);
            }
            match right {
                Some(right) => left = right,
                None => break,
            }
        }
        None
    }

    /// how an authored turn that starts already moving uses the time to its
    /// deadline ([`moving_turn_spread`])
    #[derive(Debug, Clone, Copy, PartialEq)]
    struct MovingTurn {
        /// a stop at the acceleration cap before the turn, when the start
        /// moves away from the target; zero otherwise
        brake_s: f64,
        brake_rad: f64,
        /// the cubic turn after the stop, from the starting rate when there
        /// is no stop
        turn_s: f64,
    }

    /// An authored turn from a moving start that takes the time to its
    /// deadline, as a turn from rest does, where its caps allow; `None`
    /// leaves it the least feasible duration ([`required_span`]).
    ///
    /// With the turn taken toward positive angles, `d = |delta|` and `u` the
    /// starting rate signed toward the target, the cubic's rate is
    /// `(1 - s) (u (1 - 3s) + 6 d s / T)` at `s = t / T`. For `u > 0` it stays
    /// at or above zero while `u T <= 3 d`, so the heading never passes the
    /// target; the turn lasts the time left, or `3 d / u` when that is
    /// shorter, and holds after. For `u < 0` (moving away, or a target at the
    /// start angle) the cubic's excursion away from the target grows with
    /// `T`, so the start brakes to rest at the acceleration cap, the least
    /// excursion any profile makes (`u^2 / (2 alpha)`), and a rest-to-rest
    /// cubic takes the time left. Either span is kept only when it holds
    /// both caps.
    fn moving_turn_spread(
        delta: f64,
        velocity: f64,
        omega_cap: f64,
        alpha_cap: f64,
        available_s: f64,
    ) -> Option<MovingTurn> {
        let feasible = |delta: f64, velocity: f64, duration: f64| {
            let span = AngularSpan::new(0.0, duration, 0.0, delta, [velocity, 0.0], omega_cap);
            let (omega, alpha) = span.extrema();
            duration > 0.0
                && omega <= omega_cap * (1.0 + 1e-12)
                && alpha <= alpha_cap * (1.0 + 1e-12)
        };
        if !(available_s.is_finite() && available_s > 0.0) {
            return None;
        }
        if delta * velocity > 0.0 {
            let turn_s = available_s.min(3.0 * delta.abs() / velocity.abs());
            return feasible(delta, velocity, turn_s).then_some(MovingTurn {
                brake_s: 0.0,
                brake_rad: 0.0,
                turn_s,
            });
        }
        if !(alpha_cap.is_finite() && alpha_cap > 0.0) {
            return None;
        }
        let brake_s = velocity.abs() / alpha_cap;
        let brake_rad = 0.5 * velocity * brake_s;
        let turn_s = available_s - brake_s;
        (turn_s > 0.0 && feasible(delta - brake_rad, 0.0, turn_s)).then_some(MovingTurn {
            brake_s,
            brake_rad,
            turn_s,
        })
    }

    /// One stretch of a turn over which the turn rate changes at a constant
    /// rate: its duration, the angle it turns and its rates at each end.
    #[derive(Debug, Clone, Copy, PartialEq)]
    struct Piece {
        duration_s: f64,
        delta: f64,
        rates: [f64; 2],
    }

    impl Piece {
        fn ramp(from: f64, to: f64, alpha_cap: f64) -> Self {
            let duration_s = (to - from).abs() / alpha_cap;
            Self {
                duration_s,
                delta: 0.5 * (from + to) * duration_s,
                rates: [from, to],
            }
        }

        fn flipped(self, sign: f64) -> Self {
            Self {
                delta: self.delta * sign,
                rates: [self.rates[0] * sign, self.rates[1] * sign],
                ..self
            }
        }
    }

    fn acceleration_bounded(alpha_cap: f64) -> bool {
        alpha_cap.is_finite() && alpha_cap > 0.0
    }

    /// The direction a turn through `delta` from `velocity` goes: toward
    /// the target, or along the starting rate for a turn that ends where it
    /// starts.
    fn turn_sign(delta: f64, velocity: f64) -> f64 {
        if delta != 0.0 {
            delta.signum()
        } else if velocity != 0.0 {
            velocity.signum()
        } else {
            1.0
        }
    }

    /// The least time any heading profile needs to turn `d >= 0` from rest
    /// and stop there with its rate within `omega_cap` and its rate change
    /// within `alpha_cap`: full acceleration to the cap (or to the peak of
    /// a triangle when the turn is too short to reach it), a cruise at the
    /// cap, and full braking.
    fn fastest_from_rest(d: f64, omega_cap: f64, alpha_cap: f64) -> f64 {
        if d <= 0.0 {
            return 0.0;
        }
        if omega_cap * omega_cap >= alpha_cap * d {
            2.0 * (d / alpha_cap).sqrt()
        } else {
            d / omega_cap + omega_cap / alpha_cap
        }
    }

    /// The least time any heading profile needs to turn through `delta`
    /// from `velocity` and stop there with its rate within the larger of
    /// `omega_cap` and the starting rate, and its rate change within
    /// `alpha_cap`, which is finite. A start moving away from the target,
    /// or too fast to stop short of it, brakes to rest at the acceleration
    /// cap and then makes the fastest move from rest to the target. Any
    /// other start reaches the cap, or the rate from which full braking
    /// stops on the target, at full acceleration (slowing to the cap from
    /// a start above it), cruises at the cap and brakes.
    fn fastest_turn(delta: f64, velocity: f64, omega_cap: f64, alpha_cap: f64) -> f64 {
        let sign = turn_sign(delta, velocity);
        let (d, u) = (delta * sign, velocity * sign);
        let stopping = u * u / (2.0 * alpha_cap);
        if u < 0.0 {
            return -u / alpha_cap + fastest_from_rest(d + stopping, omega_cap, alpha_cap);
        }
        if stopping > d {
            return u / alpha_cap + fastest_from_rest(stopping - d, omega_cap, alpha_cap);
        }
        let peak = (alpha_cap * d + 0.5 * u * u).sqrt();
        let top = peak.min(omega_cap.max(0.0));
        if top >= u {
            let cruise = (d - (2.0 * top * top - u * u) / (2.0 * alpha_cap)) / top;
            (top - u) / alpha_cap + cruise.max(0.0) + top / alpha_cap
        } else {
            // slowing from above the cap: braking from `u` stops within `d`,
            // so the cruise at the cap is never negative
            let cruise =
                (d - (u * u - top * top) / (2.0 * alpha_cap) - top * top / (2.0 * alpha_cap)) / top;
            (u - top) / alpha_cap + cruise.max(0.0) + top / alpha_cap
        }
    }

    /// A turn of `d` (either sign) from rest to rest lasting `duration_s`,
    /// at the gentlest rate change that fits: it accelerates evenly to a
    /// cruise rate `w = min(omega_cap, 2|d| / T)`, holds it and slows as
    /// evenly to rest. With ramps of `w / a` and `|d| = w (T - w / a)`, the
    /// rate change is `a = w^2 / (w T - |d|)`, least at the triangle
    /// `w = 2|d| / T` and rising as the cap lowers `w`; it equals
    /// `alpha_cap` at [`fastest_from_rest`]'s time. `None` when the turn
    /// needs more than `alpha_cap` in that time.
    fn trapezoid_from_rest(
        d: f64,
        duration_s: f64,
        omega_cap: f64,
        alpha_cap: f64,
        pieces: &mut Vec<Piece>,
    ) -> Option<()> {
        let distance = d.abs();
        if distance == 0.0 {
            if duration_s > 0.0 {
                pieces.push(Piece {
                    duration_s,
                    delta: d,
                    rates: [0.0, 0.0],
                });
            }
            return Some(());
        }
        if duration_s.is_nan() || duration_s <= 0.0 {
            return None;
        }
        let cruise_rate = omega_cap.min(2.0 * distance / duration_s);
        let excess = cruise_rate * duration_s - distance;
        if excess.is_nan() || excess <= 0.0 {
            return None;
        }
        let acceleration = cruise_rate * cruise_rate / excess;
        if acceleration > alpha_cap * (1.0 + 1e-9) {
            return None;
        }
        let ramp_s = excess / cruise_rate;
        let cruise_s = (duration_s - 2.0 * ramp_s).max(0.0);
        let ramp_rad = 0.5 * cruise_rate * ramp_s;
        let sign = d.signum();
        pieces.push(
            Piece {
                duration_s: ramp_s,
                delta: ramp_rad,
                rates: [0.0, cruise_rate],
            }
            .flipped(sign),
        );
        if cruise_s > 0.0 {
            pieces.push(
                Piece {
                    duration_s: cruise_s,
                    delta: distance - 2.0 * ramp_rad,
                    rates: [cruise_rate, cruise_rate],
                }
                .flipped(sign),
            );
        }
        pieces.push(
            Piece {
                duration_s: ramp_s,
                delta: ramp_rad,
                rates: [cruise_rate, 0.0],
            }
            .flipped(sign),
        );
        Some(())
    }

    /// A turn through `delta` from `velocity` to rest lasting exactly
    /// `duration_s`, as stretches of constant rate change within
    /// `alpha_cap`, its rate within the larger of `omega_cap` and the
    /// starting rate. `None` when `duration_s` is shorter than
    /// [`fastest_turn`] allows.
    ///
    /// From rest it is [`trapezoid_from_rest`]. A start moving away from
    /// the target, or too fast to stop short of it, brakes to rest at the
    /// cap first. Any other start (`u` toward the target, `d` left) changes
    /// its rate at the cap to a cruise rate `w`, holds it and brakes at the
    /// cap. Below the start, `d = u^2 / (2a) + w (T - u / a)`; at or above
    /// it, `w^2 / a - (T + u / a) w + d + u^2 / (2a) = 0`, whose smaller
    /// root is the slower cruise. The time falls as `w` rises on both
    /// branches, so every duration from the fastest up has one cruise rate.
    fn turn_pieces(
        delta: f64,
        velocity: f64,
        duration_s: f64,
        omega_cap: f64,
        alpha_cap: f64,
    ) -> Option<Vec<Piece>> {
        let mut pieces = Vec::with_capacity(4);
        if velocity == 0.0 {
            trapezoid_from_rest(delta, duration_s, omega_cap, alpha_cap, &mut pieces)?;
            return Some(pieces);
        }
        let sign = turn_sign(delta, velocity);
        let (d, u) = (delta * sign, velocity * sign);
        let stopping = u * u / (2.0 * alpha_cap);
        if u < 0.0 || stopping > d {
            let brake = Piece::ramp(u, 0.0, alpha_cap);
            pieces.push(brake.flipped(sign));
            trapezoid_from_rest(
                (d - brake.delta) * sign,
                duration_s - brake.duration_s,
                omega_cap,
                alpha_cap,
                &mut pieces,
            )?;
            return Some(pieces);
        }
        let below = if duration_s > u / alpha_cap {
            (d - stopping) / (duration_s - u / alpha_cap)
        } else {
            f64::INFINITY
        };
        let cruise_rate = if below <= u {
            below.max(0.0)
        } else {
            let b = alpha_cap * duration_s + u;
            let discriminant = b * b - 4.0 * alpha_cap * (d + stopping);
            if discriminant < -1e-9 * b * b {
                return None;
            }
            let rate = 0.5 * (b - discriminant.max(0.0).sqrt());
            if rate > omega_cap.max(u) * (1.0 + 1e-9) {
                return None;
            }
            rate
        };
        let change = Piece::ramp(u, cruise_rate, alpha_cap);
        let brake = Piece::ramp(cruise_rate, 0.0, alpha_cap);
        let cruise_s = duration_s - change.duration_s - brake.duration_s;
        if cruise_s < -1e-9 * duration_s.max(1.0) {
            return None;
        }
        pieces.push(change.flipped(sign));
        if cruise_s > 0.0 {
            pieces.push(
                Piece {
                    duration_s: cruise_s,
                    delta: d - change.delta - brake.delta,
                    rates: [cruise_rate, cruise_rate],
                }
                .flipped(sign),
            );
        }
        pieces.push(brake.flipped(sign));
        Some(pieces)
    }

    /// Push onto `spans` a turn from `angle` through `delta`, starting at
    /// `velocity` and ending at rest, from `start_s` for `duration_s`: one
    /// cubic where that keeps `velocity_cap` and `alpha_cap`, else the
    /// stretches of [`turn_pieces`], which reach the rate cap and hold it,
    /// where they fit. A turn neither fits keeps the cubic, which the
    /// profile's checks slow down. Returns the angle reached.
    #[allow(clippy::too_many_arguments)] // a turn's start, length, ends and caps
    fn push_turn(
        spans: &mut Vec<AngularSpan>,
        start_s: f64,
        duration_s: f64,
        angle: f64,
        delta: f64,
        velocity: f64,
        velocity_cap: f64,
        alpha_cap: f64,
    ) -> f64 {
        let cubic = AngularSpan::new(
            start_s,
            duration_s,
            angle,
            delta,
            [velocity, 0.0],
            velocity_cap,
        );
        let (omega, alpha) = cubic.extrema();
        if !acceleration_bounded(alpha_cap)
            || omega <= velocity_cap * (1.0 + 1e-12) && alpha <= alpha_cap * (1.0 + 1e-12)
        {
            spans.push(cubic);
            return angle + delta;
        }
        let Some(mut pieces) = turn_pieces(delta, velocity, duration_s, velocity_cap, alpha_cap)
        else {
            spans.push(cubic);
            return angle + delta;
        };
        // a stretch rounding leaves a few ulps long carries no turn of its
        // own: its neighbor takes its angle, its time and its outer rate,
        // so the turn still starts at `velocity` and ends at rest
        let negligible = 1e-9 * duration_s;
        let mut index = 0;
        while index < pieces.len() {
            if pieces.len() > 1 && pieces[index].duration_s <= negligible {
                let piece = pieces.remove(index);
                let neighbor = if index < pieces.len() {
                    pieces[index].rates[0] = piece.rates[0];
                    &mut pieces[index]
                } else {
                    let last = pieces.len() - 1;
                    pieces[last].rates[1] = piece.rates[1];
                    &mut pieces[last]
                };
                neighbor.delta += piece.delta;
                neighbor.duration_s += piece.duration_s;
            } else {
                index += 1;
            }
        }
        let (mut time, mut reached) = (start_s, angle);
        for piece in pieces {
            if piece.duration_s > 0.0 {
                let mut span = AngularSpan::new(
                    time,
                    piece.duration_s,
                    reached,
                    piece.delta,
                    piece.rates,
                    velocity_cap,
                );
                span.held_to_cap = true;
                spans.push(span);
            }
            time += piece.duration_s;
            reached += piece.delta;
        }
        // the stretches end on the target to rounding; the spans after
        // start from it exactly
        angle + delta
    }

    /// The least time a turn through `delta` from `velocity` to rest needs
    /// within `omega_cap` and `alpha_cap`. Under a finite acceleration cap
    /// it is [`fastest_turn`], which [`push_turn`] builds; without one, the
    /// least a single cubic needs ([`cubic_span`]).
    pub(crate) fn required_span(delta: f64, velocity: f64, omega_cap: f64, alpha_cap: f64) -> f64 {
        if delta.abs() <= 1e-12 && velocity.abs() <= 1e-12 {
            return 0.0;
        }
        if acceleration_bounded(alpha_cap) && omega_cap > 0.0 {
            let fastest = fastest_turn(delta, velocity, omega_cap.max(velocity.abs()), alpha_cap);
            if fastest.is_finite() {
                return fastest.max(1e-6) * (1.0 + 1e-12);
            }
        }
        cubic_span(delta, velocity, omega_cap, alpha_cap)
    }

    /// The least duration of a single cubic turn through `delta` from
    /// `velocity` to rest that keeps `omega_cap` and `alpha_cap`.
    fn cubic_span(delta: f64, velocity: f64, omega_cap: f64, alpha_cap: f64) -> f64 {
        if delta.abs() <= 1e-12 && velocity.abs() <= 1e-12 {
            return 0.0;
        }
        let feasible = |duration: f64| {
            let span = AngularSpan::new(0.0, duration, 0.0, delta, [velocity, 0.0], omega_cap);
            let (omega, alpha) = span.extrema();
            omega <= omega_cap * (1.0 + 1e-12) && alpha <= alpha_cap * (1.0 + 1e-12)
        };
        // from rest the rest-to-rest bounds are where the search starts. A
        // turn that begins already moving can finish sooner than that - a
        // head start toward the target shortens it - and its feasible
        // durations can form more than one range: moving toward the target
        // with more than three quarters of the remaining angle as stopping
        // distance, a short range just above the bang-bang time is followed
        // by an infeasible one. Its least feasible duration is found exactly
        // from the durations where a limit changes state, at or above bounds
        // every profile obeys (mean speed within the cap; the bang-bang time
        // under the acceleration cap). A moving turn `authored` builds lasts
        // exactly this long and then holds where no spread to its deadline
        // keeps the caps ([`moving_turn_spread`]), so a later deadline never
        // stretches it into the infeasible range.
        let moving = velocity != 0.0;
        if moving {
            let bound = (delta.abs() / omega_cap)
                .max(bang_bang_duration(delta, velocity, alpha_cap))
                .max(1e-6);
            if let Some(duration) =
                least_feasible_span(delta, velocity, omega_cap, alpha_cap, bound, feasible)
            {
                return duration * (1.0 + 1e-12);
            }
        }
        let mut duration = if moving {
            (delta.abs() / omega_cap)
                .max(bang_bang_duration(delta, velocity, alpha_cap))
                .max(1e-6)
        } else {
            ((6.0 * delta.abs()).sqrt() / alpha_cap.sqrt())
                .max(1.5 * delta.abs() / omega_cap)
                .max(1e-6)
        };
        let mut infeasible = None;
        for _ in 0..128 {
            if !duration.is_finite() {
                return f64::INFINITY;
            }
            if feasible(duration) {
                if let Some(mut short) = infeasible {
                    for _ in 0..24 {
                        let mid = 0.5 * (short + duration);
                        if feasible(mid) {
                            duration = mid;
                        } else {
                            short = mid;
                        }
                    }
                }
                return duration * (1.0 + 1e-12);
            }
            if moving {
                infeasible = Some(duration);
            }
            duration *= 1.125;
        }
        f64::INFINITY
    }

    impl AngularProfile {
        /// Everything this profile's text spells ([`std::fmt::Debug`]), onto
        /// `words`, without the text: the spans' times, coefficients and
        /// caps, the acceleration cap and the two angles by their bits, with
        /// every value that is not a number as one such, as the text spells
        /// them alike; then the distance heading, where there is one, by its
        /// text. Two profiles push the same words exactly when their texts
        /// are the same.
        pub(crate) fn push_words(&self, words: &mut Vec<u64>) {
            let bits = |value: f64| {
                if value.is_nan() {
                    f64::NAN.to_bits()
                } else {
                    value.to_bits()
                }
            };
            words.reserve(8 * self.spans.len() + 6);
            words.push(self.spans.len() as u64);
            for span in &self.spans {
                words.extend(
                    [
                        span.start_s,
                        span.duration_s,
                        span.angle,
                        span.linear,
                        span.quadratic,
                        span.cubic,
                        span.velocity_cap,
                    ]
                    .map(bits),
                );
            }
            words.extend([self.acceleration_cap, self.initial_angle, self.final_angle].map(bits));
            match &self.distance {
                None => words.push(0),
                Some(distance) => {
                    let text = format!("{distance:?}");
                    words.push(1 + text.len() as u64);
                    for chunk in text.as_bytes().chunks(8) {
                        let mut word = [0u8; 8];
                        word[..chunk.len()].copy_from_slice(chunk);
                        words.push(u64::from_le_bytes(word));
                    }
                }
            }
        }

        pub(crate) fn with_distance(
            distance: crate::trajectory::aims::DistanceHeading,
            mut head: Self,
            mut tail: Self,
        ) -> Self {
            let end = distance.end_time();
            for span in &mut tail.spans {
                span.start_s += end;
            }
            head.final_angle = tail.final_angle;
            head.spans.extend(tail.spans);
            head.distance = Some(Box::new(distance));
            head
        }

        /// Turns separated by stationary headings. Each tuple is the turn's
        /// start time, duration and destination angle; only the first can
        /// inherit a nonzero angular velocity.
        pub(crate) fn scheduled(
            spec: &HeadingSpec,
            turns: &[(f64, f64, f64)],
            duration_s: f64,
            omega_cap: f64,
        ) -> Self {
            let mut profile = Self {
                distance: None,
                spans: Vec::new(),
                acceleration_cap: spec.max_angular_acceleration_rad_s2,
                initial_angle: spec.start_heading_rad,
                final_angle: spec.start_heading_rad,
            };
            let mut time = 0.0;
            let mut angle = spec.start_heading_rad;
            let mut velocity = spec.initial_angular_velocity_rad_s;
            for &(start, duration, target) in turns {
                if start > time {
                    profile.spans.push(AngularSpan::new(
                        time,
                        start - time,
                        angle,
                        0.0,
                        [0.0, 0.0],
                        omega_cap,
                    ));
                }
                let delta = wrap_pi(target - angle);
                if duration > 0.0 {
                    push_turn(
                        &mut profile.spans,
                        start,
                        duration,
                        angle,
                        delta,
                        velocity,
                        omega_cap.max(velocity.abs()),
                        spec.max_angular_acceleration_rad_s2,
                    );
                }
                time = start + duration;
                angle += delta;
                velocity = 0.0;
            }
            if duration_s > time {
                profile.spans.push(AngularSpan::new(
                    time,
                    duration_s - time,
                    angle,
                    0.0,
                    [0.0, 0.0],
                    omega_cap,
                ));
            }
            profile.final_angle = angle;
            profile
        }

        /// The initial fraction-zero target is reached before translation starts.
        pub fn prefix_duration(spec: &HeadingSpec) -> f64 {
            let (braking_duration, braking_delta, velocity) = braking_start(spec);
            let Some(target) = spec
                .keyframes
                .iter()
                .take_while(|key| key.at_fraction <= 1e-9)
                .last()
            else {
                return braking_duration;
            };
            braking_duration
                + required_span(
                    turn_from(
                        spec.start_heading_rad + braking_delta,
                        target.angle_rad,
                        velocity,
                        key_acceleration(spec, target),
                    ),
                    velocity,
                    target
                        .max_turn_rate_rad_s
                        .map_or(speed_cap(spec.max_angular_velocity_rad_s), |cap| {
                            speed_cap(cap).min(speed_cap(spec.max_angular_velocity_rad_s))
                        }),
                    key_acceleration(spec, target),
                )
        }

        /// A fixed velocity ceiling of arc_length / required_duration preserves
        /// these time-fraction deadlines while allowing endpoint-speed negotiation.
        pub fn required_duration(spec: &HeadingSpec) -> f64 {
            let (_, braking_delta, mut velocity) = braking_start(spec);
            let mut angle = spec.start_heading_rad + braking_delta;
            let mut fraction = 0.0;
            let mut required = 0.0_f64;
            let goals = goals(spec);
            let mut keys = goals.iter().peekable();
            while let Some(key) = keys.next() {
                if keys
                    .peek()
                    .is_some_and(|next| next.at_fraction == key.at_fraction)
                {
                    continue;
                }
                if key.at_fraction <= 1e-9 {
                    angle = key.angle_rad;
                    velocity = 0.0;
                    continue;
                }
                let width = key.at_fraction - fraction;
                let cap = speed_cap(spec.max_angular_velocity_rad_s)
                    .min(key.max_turn_rate_rad_s.map_or(f64::INFINITY, speed_cap));
                let alpha_cap = key_acceleration(spec, key);
                let duration = required_span(
                    turn_from(angle, key.angle_rad, velocity, alpha_cap),
                    velocity,
                    cap,
                    alpha_cap,
                );
                required = required.max(duration / width);
                fraction = key.at_fraction;
                angle = key.angle_rad;
                velocity = 0.0;
            }
            if fraction == 0.0 && Self::prefix_duration(spec) == 0.0 {
                required = required.max(required_span(
                    0.0,
                    velocity,
                    speed_cap(spec.max_angular_velocity_rad_s),
                    spec.max_angular_acceleration_rad_s2,
                ));
            }
            required
        }

        pub fn authored(spec: &HeadingSpec, duration_s: f64) -> Self {
            let prefix = Self::prefix_duration(spec);
            let mut profile = Self {
                distance: None,
                spans: Vec::new(),
                acceleration_cap: spec.max_angular_acceleration_rad_s2,
                initial_angle: spec.start_heading_rad,
                final_angle: spec.start_heading_rad,
            };
            let (braking_duration, braking_delta, mut velocity) = braking_start(spec);
            if braking_duration > 0.0 {
                profile.spans.push(AngularSpan::new(
                    0.0,
                    braking_duration,
                    spec.start_heading_rad,
                    braking_delta,
                    [initial_velocity(spec), velocity],
                    initial_velocity(spec).abs(),
                ));
            }
            let mut angle = spec.start_heading_rad + braking_delta;
            let mut time = braking_duration;
            let goals = goals(spec);
            let mut keys = goals.iter().peekable();
            while let Some(key) = keys.next() {
                if keys
                    .peek()
                    .is_some_and(|next| next.at_fraction == key.at_fraction)
                {
                    continue;
                }
                let deadline = if key.at_fraction <= 1e-9 {
                    prefix
                } else {
                    prefix + key.at_fraction * duration_s
                };
                let alpha_cap = key_acceleration(spec, key);
                let delta = turn_from(angle, key.angle_rad, velocity, alpha_cap);
                let cap = speed_cap(spec.max_angular_velocity_rad_s)
                    .min(key.max_turn_rate_rad_s.map_or(f64::INFINITY, speed_cap));
                if deadline.is_finite() && deadline > time + 1e-12 {
                    let spread = (velocity.abs() > 1e-12 && !spec.keyframes.is_empty())
                        .then(|| {
                            moving_turn_spread(delta, velocity, cap, alpha_cap, deadline - time)
                        })
                        .flatten();
                    let turn_duration = match spread {
                        Some(spread) => {
                            if spread.brake_s > 0.0 {
                                profile.spans.push(AngularSpan::new(
                                    time,
                                    spread.brake_s,
                                    angle,
                                    spread.brake_rad,
                                    [velocity, 0.0],
                                    cap,
                                ));
                                time += spread.brake_s;
                                velocity = 0.0;
                            }
                            spread.turn_s
                        }
                        None if velocity.abs() > 1e-12 => {
                            required_span(delta, velocity, cap, alpha_cap).min(deadline - time)
                        }
                        None => deadline - time,
                    };
                    let (from, turn) = match spread {
                        Some(spread) if spread.brake_s > 0.0 => {
                            (angle + spread.brake_rad, delta - spread.brake_rad)
                        }
                        _ => (angle, delta),
                    };
                    push_turn(
                        &mut profile.spans,
                        time,
                        turn_duration,
                        from,
                        turn,
                        velocity,
                        cap,
                        alpha_cap,
                    );
                    time += turn_duration;
                    angle += delta;
                    velocity = 0.0;
                    if deadline > time + 1e-12 {
                        profile.spans.push(AngularSpan::new(
                            time,
                            deadline - time,
                            angle,
                            0.0,
                            [0.0, 0.0],
                            cap,
                        ));
                    }
                    time = deadline;
                }
            }
            let end = prefix + duration_s;
            if end.is_finite() && end > time + 1e-12 {
                profile.spans.push(AngularSpan::new(
                    time,
                    end - time,
                    angle,
                    0.0,
                    [velocity, 0.0],
                    speed_cap(spec.max_angular_velocity_rad_s),
                ));
            }
            profile.final_angle = angle;
            profile
        }

        /// Monotone shared knot derivatives avoid stopping at each geometric
        /// sample. `stops` names `(time, rate)` pairs that fix the rate at the
        /// knot at that time: zero where a heading holds, or the rate a turn
        /// cruises at between its stretches.
        pub fn interpolated(
            points: &[(f64, f64)],
            initial_omega: f64,
            alpha_cap: f64,
            omega_cap: f64,
            stops: &[(f64, f64)],
        ) -> Self {
            Self::interpolate(points, initial_omega, alpha_cap, omega_cap, stops, true)
        }

        /// Unwrapped event angles retain turns longer than pi between sparse knots.
        pub fn from_unwrapped(
            points: &[(f64, f64)],
            initial_omega: f64,
            alpha_cap: f64,
            omega_cap: f64,
            stops: &[(f64, f64)],
        ) -> Self {
            Self::interpolate(points, initial_omega, alpha_cap, omega_cap, stops, false)
        }

        fn interpolate(
            points: &[(f64, f64)],
            initial_omega: f64,
            alpha_cap: f64,
            omega_cap: f64,
            stops: &[(f64, f64)],
            wrap_deltas: bool,
        ) -> Self {
            let original_angle = points.first().map_or(0.0, |point| point.1);
            let initial_omega = if initial_omega.is_finite() {
                initial_omega
            } else {
                0.0
            };
            let bounded_omega = initial_omega.clamp(-speed_cap(omega_cap), speed_cap(omega_cap));
            let prefix = (initial_omega - bounded_omega).abs() / alpha_cap;
            let braking_delta = (initial_omega + bounded_omega) * 0.5 * prefix;
            let mut knots: Vec<(f64, f64)> = Vec::with_capacity(points.len());
            for &(time, heading) in points {
                if let Some(&(last_time, last_angle)) = knots.last() {
                    if time + prefix <= last_time + 1e-12 {
                        continue;
                    }
                    let angle = if wrap_deltas {
                        last_angle + wrap_pi(heading - last_angle)
                    } else {
                        heading
                    };
                    knots.push((time + prefix, angle));
                } else {
                    knots.push((time + prefix, heading + braking_delta));
                }
            }
            let mut rates = vec![0.0; knots.len()];
            if let Some(first) = rates.first_mut() {
                *first = bounded_omega;
            }
            for i in 1..knots.len().saturating_sub(1) {
                if let Some(&(_, rate)) = stops
                    .iter()
                    .find(|(time, _)| (*time + prefix - knots[i].0).abs() < 1e-9)
                {
                    rates[i] = rate;
                    continue;
                }
                let left_dt = knots[i].0 - knots[i - 1].0;
                let right_dt = knots[i + 1].0 - knots[i].0;
                let left = (knots[i].1 - knots[i - 1].1) / left_dt;
                let right = (knots[i + 1].1 - knots[i].1) / right_dt;
                if left * right > 0.0 {
                    let a = 2.0 * right_dt + left_dt;
                    let b = right_dt + 2.0 * left_dt;
                    rates[i] = (a + b) / (a / left + b / right);
                }
            }
            let mut spans: Vec<_> = knots
                .windows(2)
                .enumerate()
                .map(|(i, pair)| {
                    AngularSpan::new(
                        pair[0].0,
                        pair[1].0 - pair[0].0,
                        pair[0].1,
                        pair[1].1 - pair[0].1,
                        [rates[i], rates[i + 1]],
                        speed_cap(omega_cap),
                    )
                })
                .collect();
            if prefix > 0.0 {
                spans.insert(
                    0,
                    AngularSpan::new(
                        0.0,
                        prefix,
                        original_angle,
                        braking_delta,
                        [initial_omega, bounded_omega],
                        initial_omega.abs(),
                    ),
                );
            }
            Self {
                distance: None,
                spans,
                acceleration_cap: alpha_cap,
                initial_angle: original_angle,
                final_angle: knots.last().map_or(0.0, |point| point.1),
            }
        }

        pub fn duration_s(&self) -> f64 {
            self.spans
                .last()
                .map_or(0.0, |span| span.start_s + span.duration_s)
                .max(
                    self.distance
                        .as_ref()
                        .map_or(0.0, |distance| distance.end_time()),
                )
        }

        /// A profile of one cubic span from `angle` turning by `delta`
        /// between end rates `velocities`, for tests that need a turn rate
        /// that peaks inside a span.
        #[cfg(test)]
        pub(crate) fn single_span_for_tests(
            start_s: f64,
            duration_s: f64,
            angle: f64,
            delta: f64,
            velocities: [f64; 2],
        ) -> Self {
            Self {
                distance: None,
                spans: vec![AngularSpan::new(
                    start_s,
                    duration_s,
                    angle,
                    delta,
                    velocities,
                    f64::INFINITY,
                )],
                acceleration_cap: f64::INFINITY,
                initial_angle: angle,
                final_angle: angle + delta,
            }
        }

        /// The times at which one span ends and the next begins.
        pub(crate) fn span_starts(&self) -> impl Iterator<Item = f64> + '_ {
            self.spans.iter().map(|span| span.start_s).chain(
                self.distance
                    .iter()
                    .flat_map(|distance| distance.clock.iter().map(|point| point.time)),
            )
        }

        /// The largest turn-rate change (rad/s^2) over `[start_s, end_s]`,
        /// which lies within one span: the rate change is linear in time
        /// within a span, so its largest size is at an end.
        pub(crate) fn acceleration_over(&self, start_s: f64, end_s: f64) -> f64 {
            let middle = 0.5 * (start_s + end_s);
            if let Some(distance) = &self.distance {
                if middle >= distance.start_time() && middle < distance.end_time() {
                    return distance.acceleration_over(start_s, end_s);
                }
            }
            let index = self
                .spans
                .partition_point(|span| span.start_s + span.duration_s <= middle);
            let Some(span) = self.spans.get(index).filter(|span| span.start_s <= middle) else {
                return 0.0;
            };
            let at = |time_s: f64| {
                let t = ((time_s - span.start_s) / span.duration_s).clamp(0.0, 1.0);
                (2.0 * span.quadratic + 6.0 * span.cubic * t) / span.duration_s / span.duration_s
            };
            at(start_s).abs().max(at(end_s).abs())
        }

        /// This profile run `factor` times slower about `origin_s`: the same
        /// headings, each reached at its time stretched by `factor`, rates
        /// divided by it and rate changes by its square.
        pub(crate) fn slow_down(&mut self, origin_s: f64, factor: f64) {
            if let Some(distance) = &mut self.distance {
                distance.slow_down(origin_s, factor);
            }
            for span in &mut self.spans {
                span.start_s = origin_s + (span.start_s - origin_s) * factor;
                span.duration_s *= factor;
                span.velocity_cap /= factor;
            }
            self.acceleration_cap /= factor * factor;
        }

        pub fn at(&self, time_s: f64) -> (f64, f64) {
            if let Some(distance) = &self.distance {
                if time_s >= distance.start_time() && time_s <= distance.end_time() {
                    return distance.at(time_s);
                }
            }
            if time_s.is_nan() || time_s < 0.0 {
                return (
                    wrap_pi(self.initial_angle),
                    self.spans
                        .first()
                        .map_or(0.0, |span| span.linear / span.duration_s),
                );
            }
            let index = self
                .spans
                .partition_point(|span| span.start_s + span.duration_s <= time_s);
            if let Some(span) = self.spans.get(index) {
                let (angle, velocity) = span.at(time_s - span.start_s);
                (wrap_pi(angle), velocity)
            } else {
                (wrap_pi(self.final_angle), 0.0)
            }
        }

        /// Headings at successive times, with one walk over the spans for
        /// nondecreasing times. A time before the previous one starts a new
        /// binary search. Distance-paced headings use their own interpolation.
        pub(crate) fn angle_cursor(&self) -> impl FnMut(f64) -> f64 + '_ {
            let mut index = 0;
            let mut previous = f64::NEG_INFINITY;
            move |time_s| {
                if self.distance.is_some() {
                    return self.at(time_s).0;
                }
                if time_s.is_nan() || time_s < 0.0 {
                    return wrap_pi(self.initial_angle);
                }
                if time_s < previous {
                    index = self
                        .spans
                        .partition_point(|span| span.start_s + span.duration_s <= time_s);
                } else {
                    while self
                        .spans
                        .get(index)
                        .is_some_and(|span| span.start_s + span.duration_s <= time_s)
                    {
                        index += 1;
                    }
                }
                previous = time_s;
                self.spans.get(index).map_or_else(
                    || wrap_pi(self.final_angle),
                    |span| wrap_pi(span.at(time_s - span.start_s).0),
                )
            }
        }

        /// Whether the heading at any of `points`, `(time, heading)` in
        /// rising time, differs from that heading by more than `tolerance`:
        /// [`Self::at`] at each time, read with one walk over the spans.
        pub(crate) fn strays_from(&self, points: &[(f64, f64)], tolerance: f64) -> bool {
            if self.distance.is_some() {
                return points
                    .iter()
                    .any(|&(time, angle)| wrap_pi(self.at(time).0 - angle).abs() > tolerance);
            }
            let mut index = 0;
            points.iter().any(|&(time, angle)| {
                let turned = if time.is_nan() || time < 0.0 {
                    self.initial_angle
                } else {
                    while self
                        .spans
                        .get(index)
                        .is_some_and(|span| span.start_s + span.duration_s <= time)
                    {
                        index += 1;
                    }
                    match self.spans.get(index) {
                        Some(span) => span.at(time - span.start_s).0,
                        None => self.final_angle,
                    }
                };
                // angles unwrapped alike are as near as they read, and the
                // turns taken off below move the difference by rounding alone
                if (turned - angle).abs() < tolerance - 1e-6 && angle.abs() < 1e6 {
                    return false;
                }
                wrap_pi(wrap_pi(turned) - angle).abs() > tolerance
            })
        }

        /// The greatest turn rate and angular acceleration the profile
        /// reaches over `start_s..=end_s`, each span's own bound; held at
        /// its final heading past the last span. None where a heading paced
        /// by distance runs in the interval, whose rate follows the travel.
        pub(crate) fn rate_and_acceleration_within(
            &self,
            start_s: f64,
            end_s: f64,
        ) -> Option<(f64, f64)> {
            if self.distance.as_ref().is_some_and(|distance| {
                distance.start_time() <= end_s && distance.end_time() >= start_s
            }) {
                return None;
            }
            let first = self
                .spans
                .partition_point(|span| span.start_s + span.duration_s <= start_s);
            Some(
                self.spans[first..]
                    .iter()
                    .take_while(|span| span.start_s <= end_s)
                    .map(AngularSpan::extrema)
                    .fold((0.0f64, 0.0f64), |(rate, acceleration), (r, a)| {
                        (rate.max(r), acceleration.max(a))
                    }),
            )
        }

        /// Upper bound on the total turn over an interval, including extrema
        /// between heading samples and turns that reverse direction.
        pub(crate) fn motion_bound(&self, start_s: f64, end_s: f64) -> f64 {
            let distance_turn = self
                .distance
                .as_ref()
                .map_or(0.0, |distance| distance.motion_bound(start_s, end_s));
            let first = self
                .spans
                .partition_point(|span| span.start_s + span.duration_s <= start_s);
            self.spans[first..]
                .iter()
                .take_while(|span| span.start_s < end_s)
                .map(|span| {
                    let overlap =
                        end_s.min(span.start_s + span.duration_s) - start_s.max(span.start_s);
                    if overlap > 0.0 {
                        overlap * span.extrema().0
                    } else {
                        0.0
                    }
                })
                .sum::<f64>()
                + distance_turn
        }

        /// The least and greatest heading over `start_s..=end_s`, unwrapped
        /// and relative to the heading at `start_s`, and the heading at
        /// `end_s` on the same terms: each span's own cubic at the
        /// interval's ends and at every turning point between, its ends
        /// joined to the span before it by the shortest turn. `start_s`
        /// comes first in time.
        pub(crate) fn excursion(&self, start_s: f64, end_s: f64) -> (f64, f64, f64) {
            let reference = self.at(start_s).0;
            let (mut low, mut high) = (0.0f64, 0.0f64);
            // the unwrapped heading the walk has reached, relative to the
            // reference, and the native heading it stands for
            let mut reached = (0.0f64, reference);
            let spans = if start_s.is_finite() && end_s.is_finite() {
                let first = self
                    .spans
                    .partition_point(|span| span.start_s + span.duration_s <= start_s);
                let remaining = &self.spans[first..];
                let count = remaining.partition_point(|span| span.start_s < end_s);
                &remaining[..count]
            } else {
                &self.spans
            };
            for span in spans {
                let from = start_s.max(span.start_s);
                let to = end_s.min(span.start_s + span.duration_s);
                if to <= from || to.is_nan() || from.is_nan() || span.duration_s <= 0.0 {
                    continue;
                }
                let native = |t: f64| span.at(t - span.start_s).0;
                let entry = native(from);
                let offset = reached.0 + wrap_pi(entry - reached.1) - entry;
                let mut times = [from, to, 0.0, 0.0];
                let mut count = 2;
                for &tau in span.derivative_roots() {
                    let t = span.start_s + tau * span.duration_s;
                    if t > from && t < to {
                        times[count] = t;
                        count += 1;
                    }
                }
                for &t in &times[..count] {
                    let value = native(t) + offset;
                    low = low.min(value);
                    high = high.max(value);
                }
                reached = (native(to) + offset, native(to));
            }
            let last = reached.0 + wrap_pi(self.at(end_s).0 - reached.1);
            (low.min(last), high.max(last), last)
        }

        #[cfg(test)]
        pub(crate) fn excursion_uncached(&self, start_s: f64, end_s: f64) -> (f64, f64, f64) {
            let reference = self.at(start_s).0;
            let (mut low, mut high) = (0.0f64, 0.0f64);
            // the unwrapped heading the walk has reached, relative to the
            // reference, and the native heading it stands for
            let mut reached = (0.0f64, reference);
            for span in &self.spans {
                let from = start_s.max(span.start_s);
                let to = end_s.min(span.start_s + span.duration_s);
                if to <= from || to.is_nan() || from.is_nan() || span.duration_s <= 0.0 {
                    continue;
                }
                let native = |t: f64| span.at(t - span.start_s).0;
                let entry = native(from);
                let offset = reached.0 + wrap_pi(entry - reached.1) - entry;
                let mut times = vec![from, to];
                // v(tau) is proportional to 3 c tau^2 + 2 q tau + l
                let (a, b, c) = (3.0 * span.cubic, 2.0 * span.quadratic, span.linear);
                let mut roots = Vec::new();
                if a.abs() > 1e-15 {
                    let disc = b * b - 4.0 * a * c;
                    if disc >= 0.0 {
                        let root = disc.sqrt();
                        roots.push((-b - root) / (2.0 * a));
                        roots.push((-b + root) / (2.0 * a));
                    }
                } else if b.abs() > 1e-15 {
                    roots.push(-c / b);
                }
                for tau in roots {
                    let t = span.start_s + tau * span.duration_s;
                    if t > from && t < to {
                        times.push(t);
                    }
                }
                for t in times {
                    let value = native(t) + offset;
                    low = low.min(value);
                    high = high.max(value);
                }
                reached = (native(to) + offset, native(to));
            }
            let last = reached.0 + wrap_pi(self.at(end_s).0 - reached.1);
            (low.min(last), high.max(last), last)
        }

        pub fn required_scale(&self) -> f64 {
            if !(self.acceleration_cap.is_finite() && self.acceleration_cap > 0.0) {
                return self.spans.iter().fold(1.0_f64, |scale, span| {
                    let (omega, alpha) = span.extrema();
                    scale
                        .max(omega / span.velocity_cap)
                        .max((alpha / self.acceleration_cap).sqrt())
                });
            }
            // Division by a positive finite cap and square root are monotone.
            // The largest acceleration needs one division and root for the profile.
            let (mut scale, mut acceleration) = (1.0_f64, 0.0_f64);
            for span in &self.spans {
                let (omega, alpha) = span.extrema();
                scale = scale.max(omega / span.velocity_cap);
                acceleration = acceleration.max(alpha);
            }
            scale.max((acceleration / self.acceleration_cap).sqrt())
        }

        /// Each span's start, end and the slowdown its own turn needs to
        /// keep the angular caps, as in [`Self::required_scale`].
        pub(crate) fn span_scales(&self) -> impl Iterator<Item = (f64, f64, f64)> + '_ {
            self.spans.iter().map(|span| {
                let (omega, alpha) = span.extrema();
                (
                    span.start_s,
                    span.start_s + span.duration_s,
                    (omega / span.velocity_cap)
                        .max((alpha / self.acceleration_cap).sqrt())
                        .max(1.0),
                )
            })
        }

        /// Slowdown required by the angular caps on spans touching this interval.
        pub(crate) fn interval_scale(&self, start: f64, end: f64) -> f64 {
            let first = self
                .spans
                .partition_point(|span| span.start_s + span.duration_s <= start);
            self.spans[first..]
                .iter()
                .take_while(|span| span.start_s < end)
                .fold(1.0_f64, |scale, span| {
                    let (omega, alpha) = span.extrema();
                    scale
                        .max(omega / span.velocity_cap)
                        .max((alpha / self.acceleration_cap).sqrt())
                })
        }

        /// Turn at rest from `start_angle`, entered turning at `start_rate`,
        /// to the initial angle before the profile begins, within `omega_cap`
        /// and the profile's acceleration cap. Returns the turn's duration.
        pub fn prepend(&mut self, start_angle: f64, start_rate: f64, omega_cap: f64) -> f64 {
            let duration = required_span(
                wrap_pi(self.initial_angle - start_angle),
                start_rate,
                speed_cap(omega_cap),
                self.acceleration_cap,
            );
            if duration <= 0.0 {
                return 0.0;
            }
            for span in &mut self.spans {
                span.start_s += duration;
            }
            if let Some(distance) = &mut self.distance {
                for point in &mut distance.clock {
                    point.time += duration;
                }
            }
            let mut turn = Vec::with_capacity(3);
            push_turn(
                &mut turn,
                0.0,
                duration,
                start_angle,
                wrap_pi(self.initial_angle - start_angle),
                start_rate,
                speed_cap(omega_cap),
                self.acceleration_cap,
            );
            self.spans.splice(0..0, turn);
            self.initial_angle = start_angle;
            duration
        }

        /// Turn at rest from the final angle to `end_angle` once `at_s` has
        /// passed, rest to rest within `omega_cap` and the profile's
        /// acceleration cap. Returns the turn's duration.
        pub fn append(&mut self, end_angle: f64, omega_cap: f64, at_s: f64) -> f64 {
            let delta = wrap_pi(end_angle - self.final_angle);
            let duration = required_span(delta, 0.0, speed_cap(omega_cap), self.acceleration_cap);
            if duration <= 0.0 {
                return 0.0;
            }
            let start_s = self
                .spans
                .last()
                .map_or(at_s, |span| at_s.max(span.start_s + span.duration_s));
            push_turn(
                &mut self.spans,
                start_s,
                duration,
                self.final_angle,
                delta,
                0.0,
                speed_cap(omega_cap),
                self.acceleration_cap,
            );
            self.final_angle = end_angle;
            start_s + duration - at_s
        }

        /// A profile that follows `head` until `head_end_s`, then `tail`
        /// from `tail_from_s` onward, every tail time moved by `shift_s`:
        /// the plan of a connector that joins a planned line partway along
        /// it ([`crate::trajectory::Trajectory::rejoin_line`]). `head` is
        /// `None` when nothing leads onto the line, and the profile starts
        /// at `start` (heading and turn rate) at time 0.
        ///
        /// `meet` says how the two join ([`Meet`]). `None` when either
        /// profile places headings by distance, or when the join does not
        /// hold.
        #[allow(clippy::too_many_arguments)] // the two plans, their meeting and the caps
        pub(crate) fn rejoined(
            head: Option<(&Self, f64)>,
            start: (f64, f64),
            tail: &Self,
            tail_from_s: f64,
            shift_s: f64,
            meet: Meet,
            omega_cap: f64,
            alpha_cap: f64,
        ) -> Option<Self> {
            const MATCH: f64 = 1e-6;
            if tail.distance.is_some()
                || head.is_some_and(|(profile, _)| profile.distance.is_some())
                || !tail_from_s.is_finite()
                || !shift_s.is_finite()
            {
                return None;
            }
            let (head_end_s, initial_angle, (angle, rate)) = match head {
                Some((profile, end_s)) => (end_s, profile.initial_angle, profile.at(end_s)),
                None => (0.0, start.0, start),
            };
            let mut spans: Vec<AngularSpan> = Vec::new();
            if let Some((profile, end_s)) = head {
                for span in &profile.spans {
                    if span.start_s >= end_s {
                        break;
                    }
                    let clipped = if span.start_s + span.duration_s > end_s {
                        span.before_time(end_s)
                    } else {
                        span.clone()
                    };
                    if clipped.duration_s > 1e-12 {
                        spans.push(clipped);
                    }
                }
            }
            let resume_s = match meet {
                Meet::Exact => {
                    let (tail_angle, tail_rate) = tail.at(tail_from_s);
                    if wrap_pi(tail_angle - angle).abs() > MATCH || (tail_rate - rate).abs() > MATCH
                    {
                        return None;
                    }
                    tail_from_s
                }
                Meet::Cubic(meet_s) => {
                    let duration = meet_s + shift_s - head_end_s;
                    if duration.is_nan() || duration <= 1e-6 || meet_s < tail_from_s {
                        return None;
                    }
                    // the tail's own turn from where the line is joined to
                    // where the cubic meets it, unwrapped, so a turn of more
                    // than half a revolution keeps its direction
                    let (from_angle, _) = tail.at(tail_from_s);
                    let (_, _, turned) = tail.excursion(tail_from_s, meet_s);
                    let delta = wrap_pi(from_angle - angle) + turned;
                    let (_, meet_rate) = tail.at(meet_s);
                    // the cubic stands in for the tail's spans it overlaps,
                    // so it keeps under their own caps, a rotation target's
                    // turn-rate cap among them, as well as the leg's. A span
                    // whose cap is the rate it starts at, a braking span, is
                    // capped by its start, not by a limit.
                    let spans_cap = tail
                        .spans
                        .iter()
                        .filter(|span| {
                            span.start_s < meet_s
                                && span.start_s + span.duration_s > tail_from_s
                                && (span.held_to_cap
                                    || span.at(0.0).1.abs() < span.velocity_cap * (1.0 - 1e-9))
                        })
                        .fold(f64::INFINITY, |cap, span| cap.min(span.velocity_cap));
                    let cap = speed_cap(omega_cap)
                        .min(spans_cap)
                        .max(rate.abs())
                        .max(meet_rate.abs());
                    let junction = AngularSpan::new(
                        head_end_s,
                        duration,
                        angle,
                        delta,
                        [rate, meet_rate],
                        cap,
                    );
                    let (peak_rate, peak_acceleration) = junction.extrema();
                    let alpha = if alpha_cap.is_finite() && alpha_cap > 0.0 {
                        alpha_cap
                    } else {
                        f64::INFINITY
                    };
                    let within = |value: f64, limit: f64| value <= limit * (1.0 + 1e-9);
                    if !within(peak_rate, cap) || !within(peak_acceleration, alpha) {
                        return None;
                    }
                    spans.push(junction);
                    meet_s
                }
            };
            for span in &tail.spans {
                if span.start_s + span.duration_s <= resume_s {
                    continue;
                }
                let mut moved = if span.start_s < resume_s {
                    span.after_time(resume_s)
                } else {
                    span.clone()
                };
                if moved.duration_s <= 1e-12 {
                    continue;
                }
                moved.start_s += shift_s;
                spans.push(moved);
            }
            Some(Self {
                distance: None,
                spans,
                acceleration_cap: tail.acceleration_cap,
                initial_angle,
                final_angle: tail.final_angle,
            })
        }
    }

    /// How [`AngularProfile::rejoined`] passes from its head to its tail.
    #[derive(Debug, Clone, Copy, PartialEq)]
    pub(crate) enum Meet {
        /// The head's end and the tail's start already agree in heading and
        /// turn rate.
        Exact,
        /// The heading leaves the head's end, or the start, on one cubic
        /// that meets the tail at the tail's time given, with the tail's
        /// heading and turn rate there, and follows the tail from then on.
        /// The cubic is kept only within the turn-rate cap (or the larger
        /// rate at either end) and the turn-rate change cap.
        Cubic(f64),
    }

    impl AngularSpan {
        /// The stretch of this span from `at_s` to its end, as a span of its
        /// own on the same cubic.
        fn after_time(&self, at_s: f64) -> Self {
            let tau = ((at_s - self.start_s) / self.duration_s).clamp(0.0, 1.0);
            let rest = 1.0 - tau;
            let (l, q, c) = (self.linear, self.quadratic, self.cubic);
            Self {
                start_s: self.start_s + tau * self.duration_s,
                duration_s: self.duration_s * rest,
                angle: self.angle + tau * (l + tau * (q + tau * c)),
                linear: rest * (l + tau * (2.0 * q + 3.0 * c * tau)),
                quadratic: rest * rest * (q + 3.0 * c * tau),
                cubic: rest * rest * rest * c,
                velocity_cap: self.velocity_cap,
                held_to_cap: self.held_to_cap,
                roots: std::sync::OnceLock::new(),
            }
        }

        /// The stretch of this span from its start to `at_s`, as a span of
        /// its own on the same cubic.
        fn before_time(&self, at_s: f64) -> Self {
            let tau = ((at_s - self.start_s) / self.duration_s).clamp(0.0, 1.0);
            Self {
                start_s: self.start_s,
                duration_s: self.duration_s * tau,
                angle: self.angle,
                linear: tau * self.linear,
                quadratic: tau * tau * self.quadratic,
                cubic: tau * tau * tau * self.cubic,
                velocity_cap: self.velocity_cap,
                held_to_cap: self.held_to_cap,
                roots: std::sync::OnceLock::new(),
            }
        }
    }

    #[cfg(test)]
    mod tests {
        use super::*;
        use crate::rotation::RotationKeyframe;

        #[test]
        fn heading_cursor_matches_queries_at_boundaries_and_reversed_times() {
            let profiles = [
                AngularProfile::interpolated(&[], 0.0, 3.0, 2.0, &[]),
                AngularProfile::interpolated(
                    &[(0.0, 3.1), (0.3, -3.0), (0.8, 0.2), (1.4, -0.6)],
                    0.4,
                    3.0,
                    2.0,
                    &[],
                ),
                AngularProfile::interpolated(
                    &[(0.0, 0.3), (0.4, 0.9), (1.1, -0.3), (2.0, 0.2)],
                    4.0,
                    3.0,
                    2.0,
                    &[],
                ),
            ];
            for profile in profiles {
                let mut times = vec![-1.0, -0.0, 0.0];
                for span in &profile.spans {
                    let end = span.start_s + span.duration_s;
                    times.extend([span.start_s, end - 1e-12, end, end + 1e-12]);
                }
                times.sort_by(f64::total_cmp);
                times.extend([f64::INFINITY, f64::NAN]);
                let reverse: Vec<_> = times.iter().copied().rev().collect();
                times.extend(reverse);
                times.extend([0.0, 0.5, 1.5, 0.2]);
                let mut angle = profile.angle_cursor();
                for time in times {
                    assert_eq!(
                        angle(time).to_bits(),
                        profile.at(time).0.to_bits(),
                        "{time}"
                    );
                }
            }
        }

        /// a heading strays where [`AngularProfile::at`] reads it further
        /// away than the tolerance, for headings a turn or more apart too
        #[test]
        fn straying_is_read_like_a_query_at_each_time() {
            let points = [(0.0, 3.1), (0.3, -3.0), (0.8, 0.2), (1.4, -0.6)];
            let profile = AngularProfile::interpolated(&points, 0.4, 3.0, 2.0, &[]);
            let tolerance = 0.01;
            let mut strayed = 0;
            for step in -5..200 {
                let time = f64::from(step) * 0.01;
                let heading = profile.at(time).0;
                for off in [0.0, 0.0099, 0.0101, -0.0099, -0.0101, 0.5, 3.0] {
                    for turns in -2..=2 {
                        let angle = heading + off + f64::from(turns) * std::f64::consts::TAU;
                        let strays = profile.strays_from(&[(time, angle)], tolerance);
                        assert_eq!(strays, off.abs() > tolerance, "{time} {off} {turns}");
                        strayed += u32::from(strays);
                    }
                }
            }
            assert!(strayed > 0);
        }

        #[test]
        fn endpoint_bound_preserves_both_rounded_quotients() {
            let mut seed = 0x64e2_93ac_817d_b0f5_u64;
            let mut next = || {
                seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1);
                f64::from_bits(seed & 0xffef_ffff_ffff_ffff)
            };
            for case in 0..10_008 {
                let coefficients = match case {
                    0 => [0.0, 0.0, 0.0],
                    1 => [-0.0, -0.0, -0.0],
                    2 => [0.0, f64::MAX, -f64::MAX],
                    3 => [0.0, -f64::MAX, f64::MAX],
                    4 => [f64::MAX, f64::MAX, f64::MAX],
                    5 => [-f64::MAX, -f64::MAX, -f64::MAX],
                    6 => [f64::from_bits(1), -f64::from_bits(1), 0.0],
                    7 => [f64::MIN_POSITIVE, -f64::MIN_POSITIVE, f64::MIN_POSITIVE],
                    _ => [next(), next(), next()],
                };
                let random_duration = next().abs().max(f64::from_bits(1));
                for duration in [
                    f64::from_bits(1),
                    f64::MIN_POSITIVE,
                    0.03,
                    1.0,
                    f64::MAX,
                    random_duration,
                ] {
                    let mut span = AngularSpan::new(0.0, duration, 0.0, 0.0, [0.0; 2], 1.0);
                    [span.linear, span.quadratic, span.cubic] = coefficients;
                    let reference = (span.linear / duration)
                        .abs()
                        .max(span.at(duration).1.abs());
                    assert_eq!(
                        span.endpoint_velocity_bound().to_bits(),
                        reference.to_bits()
                    );
                }
            }
        }

        #[test]
        fn profile_scale_fold_preserves_per_span_rounding() {
            for count in [0, 1, 2, 5, 50, 500, 5300] {
                let points: Vec<_> = (0..count)
                    .map(|i| (i as f64 * 0.02, (i as f64 * 0.17).sin() * 3.2))
                    .collect();
                for initial in [0.0, 0.7, -0.7, 4.0] {
                    let mut profile = AngularProfile::interpolated(&points, initial, 3.0, 2.0, &[]);
                    for cap in [
                        0.0,
                        f64::MIN_POSITIVE,
                        0.1,
                        3.0,
                        f64::MAX,
                        f64::INFINITY,
                        f64::NAN,
                        -1.0,
                    ] {
                        profile.acceleration_cap = cap;
                        let reference = profile.spans.iter().fold(1.0_f64, |scale, span| {
                            let (omega, alpha) = span.extrema();
                            scale
                                .max(omega / span.velocity_cap)
                                .max((alpha / cap).sqrt())
                        });
                        assert_eq!(profile.required_scale().to_bits(), reference.to_bits());
                    }
                }
            }
        }

        /// Profiles differing in one number of one span, in a cap or an
        /// angle, by a sign of zero or between two values that are not
        /// numbers push the same words exactly when their texts are the same.
        #[test]
        fn a_profile_pushes_the_same_words_as_another_when_their_texts_match() {
            let base = || {
                let mut profile = AngularProfile::interpolated(
                    &[(0.0, 0.1), (0.4, 0.9), (1.1, -0.3), (2.0, 0.2)],
                    0.3,
                    9.0,
                    6.0,
                    &[],
                );
                profile.spans[1].held_to_cap = true;
                profile
            };
            let values = [
                0.0,
                -0.0,
                0.25,
                f64::from_bits(0.25f64.to_bits() + 1),
                -3.5,
                f64::INFINITY,
                f64::NEG_INFINITY,
                f64::NAN,
                -f64::NAN,
                f64::from_bits(0x7ff8_0000_0000_0123),
            ];
            let spans = base().spans.len();
            let mut profiles = vec![base()];
            for &value in &values {
                for at in 0..7 * spans + 3 {
                    let mut profile = base();
                    if at < 7 * spans {
                        let span = &mut profile.spans[at / 7];
                        *[
                            &mut span.start_s,
                            &mut span.duration_s,
                            &mut span.angle,
                            &mut span.linear,
                            &mut span.quadratic,
                            &mut span.cubic,
                            &mut span.velocity_cap,
                        ][at % 7] = value;
                    } else {
                        *[
                            &mut profile.acceleration_cap,
                            &mut profile.initial_angle,
                            &mut profile.final_angle,
                        ][at - 7 * spans] = value;
                    }
                    profiles.push(profile);
                }
            }
            let mut shorter = base();
            shorter.spans.pop();
            profiles.push(shorter);
            let mut cruising = base();
            cruising.spans[0].held_to_cap = true;
            profiles.push(cruising);
            let read: Vec<(String, Vec<u64>)> = profiles
                .iter()
                .map(|profile| {
                    let mut words = Vec::new();
                    profile.push_words(&mut words);
                    (format!("{profile:?}"), words)
                })
                .collect();
            let (mut same, mut apart) = (0, 0);
            for (i, a) in read.iter().enumerate() {
                for b in &read[i + 1..] {
                    assert_eq!(a.0 == b.0, a.1 == b.1, "{} and {}", a.0, b.0);
                    if a.0 == b.0 {
                        same += 1;
                    } else {
                        apart += 1;
                    }
                }
            }
            assert!(same > 50 && apart > 10_000, "{same} same, {apart} apart");
        }

        #[test]
        fn a_split_span_keeps_its_cubic() {
            let span = AngularSpan::new(1.0, 2.0, 0.3, 1.1, [0.4, -0.2], f64::INFINITY);
            for at in [1.0, 1.3, 2.0, 2.9, 3.0] {
                let before = span.before_time(at);
                let after = span.after_time(at);
                for t in [1.0, 1.2, 1.7, 2.4, 2.95, 3.0] {
                    let whole = span.at(t - span.start_s);
                    let part = if t <= at {
                        if before.duration_s <= 0.0 {
                            continue;
                        }
                        before.at(t - before.start_s)
                    } else {
                        after.at(t - after.start_s)
                    };
                    assert!((whole.0 - part.0).abs() < 1e-12, "{at} {t}");
                    assert!((whole.1 - part.1).abs() < 1e-9, "{at} {t}");
                }
            }
        }

        #[test]
        fn a_rejoined_profile_follows_the_head_then_the_shifted_tail() {
            let head = AngularProfile::single_span_for_tests(0.0, 1.0, 0.0, 0.5, [0.0, 0.0]);
            let mut tail = AngularProfile::single_span_for_tests(0.0, 1.0, 0.5, 0.0, [0.0, 0.0]);
            tail.spans.push(AngularSpan::new(
                1.0,
                2.0,
                0.5,
                1.0,
                [0.0, 0.0],
                f64::INFINITY,
            ));
            tail.final_angle = 1.5;
            let exact = AngularProfile::rejoined(
                Some((&head, 1.0)),
                (0.0, 0.0),
                &tail,
                0.5,
                0.5,
                Meet::Exact,
                9.0,
                9.0,
            )
            .unwrap();
            for t in [0.0, 0.4, 1.0, 1.5, 2.2, 3.5] {
                let expected = if t <= 1.0 {
                    head.at(t)
                } else {
                    tail.at(t - 0.5)
                };
                assert!((exact.at(t).0 - expected.0).abs() < 1e-12, "{t}");
            }
            // joined mid-turn: the cubic meets the tail at its time 3 with
            // its heading and rate, and the tail holds from there
            let joined = AngularProfile::rejoined(
                Some((&head, 1.0)),
                (0.0, 0.0),
                &tail,
                1.5,
                -0.5,
                Meet::Cubic(3.0),
                9.0,
                9.0,
            )
            .unwrap();
            assert!((joined.at(1.0).0 - 0.5).abs() < 1e-12);
            assert!((joined.at(2.5).0 - 1.5).abs() < 1e-12);
            assert!((joined.at(4.0).0 - 1.5).abs() < 1e-12);
            assert!(AngularProfile::rejoined(
                Some((&head, 1.0)),
                (0.0, 0.0),
                &tail,
                1.5,
                -0.5,
                Meet::Cubic(3.0),
                9.0,
                0.1,
            )
            .is_none());
        }

        #[test]
        fn a_rejoin_keeps_under_the_cap_of_the_turn_it_joins() {
            // a 2 rad turn over 10 s capped at 0.3 rad/s, joined halfway on
            // its clock from heading 0 turning at 0.3 rad/s: the cubic that
            // makes up the turn would peak near 0.54 rad/s, under the leg's
            // 5 rad/s but over the turn's own cap
            let tail = AngularProfile {
                distance: None,
                spans: vec![AngularSpan::new(0.0, 10.0, 0.0, 2.0, [0.0, 0.0], 0.3)],
                acceleration_cap: 10.0,
                initial_angle: 0.0,
                final_angle: 2.0,
            };
            assert!(tail.spans[0].extrema().0 <= 0.3 + 1e-9);
            let joined = AngularProfile::rejoined(
                None,
                (0.0, 0.3),
                &tail,
                5.0,
                -5.0,
                Meet::Cubic(10.0),
                5.0,
                10.0,
            );
            assert!(
                joined.is_none(),
                "the join peaks at {:?} rad/s",
                joined.map(|p| p.spans.iter().map(|s| s.extrema().0).fold(0.0, f64::max))
            );
            // a join the turn's cap allows is kept: from the tail's own
            // heading and rate halfway, the cubic is the tail itself
            let (angle, rate) = tail.at(5.0);
            assert!(AngularProfile::rejoined(
                None,
                (angle, rate),
                &tail,
                5.0,
                -5.0,
                Meet::Cubic(10.0),
                5.0,
                10.0,
            )
            .is_some());
        }

        #[test]
        fn a_rejoin_is_not_held_to_the_start_rate_of_a_braking_span() {
            // a braking span from 1 rad/s to rest carries its start rate as
            // its cap: a join across it turning faster, within the leg's
            // 5 rad/s, is kept
            let tail = AngularProfile {
                distance: None,
                spans: vec![AngularSpan::new(0.0, 1.0, 0.0, 0.5, [1.0, 0.0], 1.0)],
                acceleration_cap: 100.0,
                initial_angle: 0.0,
                final_angle: 0.5,
            };
            let joined = AngularProfile::rejoined(
                None,
                (-0.6, 0.0),
                &tail,
                0.0,
                0.0,
                Meet::Cubic(1.0),
                5.0,
                100.0,
            )
            .expect("the join turns within the leg's cap");
            let peak = joined.spans[0].extrema().0;
            assert!(peak > 1.0 && peak < 5.0, "the join peaks at {peak} rad/s");
        }

        #[test]
        fn motion_bound_covers_a_turn_between_equal_endpoint_headings() {
            let profile = AngularProfile {
                distance: None,
                spans: vec![AngularSpan::new(0.0, 1.0, 0.0, 0.0, [1.0, -1.0], 2.0)],
                acceleration_cap: 4.0,
                initial_angle: 0.0,
                final_angle: 0.0,
            };
            assert_eq!(profile.at(0.0).0, profile.at(1.0).0);
            assert_eq!(profile.at(0.5).0, 0.25);
            assert!(profile.motion_bound(0.0, 0.5) >= 0.25);
            assert!(profile.motion_bound(0.5, 1.0) >= 0.25);
            assert_eq!(profile.motion_bound(1.0, 2.0), 0.0);
        }

        fn turn_to(target: f64, initial: f64, omega_cap: f64, alpha_cap: f64) -> HeadingSpec {
            let mut spec = HeadingSpec::hold(0.0)
                .with_max_angular_velocity(omega_cap)
                .with_max_angular_acceleration(alpha_cap);
            spec.initial_angular_velocity_rad_s = initial;
            spec.keyframes.push(RotationKeyframe {
                at_fraction: 1.0,
                angle_rad: target,
                max_turn_rate_rad_s: None,
                max_turn_acceleration_rad_s2: None,
            });
            spec
        }

        /// the least and greatest angle, the greatest rate and acceleration,
        /// and the angle at `at_s`, of `profile` sampled every millisecond
        /// over `duration_s`
        fn sampled(profile: &AngularProfile, duration_s: f64, at_s: f64) -> [f64; 5] {
            let (mut low, mut high, mut rate) = (f64::INFINITY, f64::NEG_INFINITY, 0.0_f64);
            for step in 0..=(duration_s * 1000.0).round() as usize {
                let (angle, omega) = profile.at(step as f64 * 1e-3);
                (low, high, rate) = (low.min(angle), high.max(angle), rate.max(omega.abs()));
            }
            let alpha = profile
                .spans
                .iter()
                .map(|span| span.extrema().1)
                .fold(0.0, f64::max);
            [low, high, rate, alpha, profile.at(at_s).0]
        }

        /// A leg seeded with a turn rate turns until its deadline, as a leg
        /// from rest does, instead of turning as fast as its caps allow and
        /// holding. A 2 rad turn over 4 s at 4 rad/s and 3 rad/s^2 from
        /// 0.3 rad/s toward the target peaks near 1.5 * 2 / 4 = 0.75 rad/s
        /// (the fastest turn accelerates to sqrt(3 * 2 + 0.3^2 / 2) rad/s
        /// and brakes, in about 1.539 s), never passes the target and is
        /// still short of it at 3.5 s. From
        /// 0.5 rad/s away from the target it first stops at the acceleration
        /// cap, 0.5^2 / (2 * 3) = 0.042 rad back, the least any profile
        /// moves away, and then turns until the deadline.
        #[test]
        fn a_moving_start_turns_until_its_deadline() {
            let least = AngularProfile::required_duration(&turn_to(2.0, 0.3, 4.0, 3.0));
            let peak = (3.0_f64 * 2.0 + 0.5 * 0.3 * 0.3).sqrt();
            assert!((least - (2.0 * peak - 0.3) / 3.0).abs() < 1e-9, "{least} s");
            for (initial, excursion) in [(0.3, 0.0), (-0.5, 0.25 / 6.0)] {
                let profile = AngularProfile::authored(&turn_to(2.0, initial, 4.0, 3.0), 4.0);
                let [low, high, rate, alpha, late] = sampled(&profile, 4.0, 3.5);
                assert!((profile.at(0.0).1 - initial).abs() < 1e-12);
                assert!((low + excursion).abs() < 1e-6, "{initial}: {low} rad");
                assert!(high <= 2.0 + 1e-12 && (profile.at(4.0).0 - 2.0).abs() < 1e-12);
                assert!(late < 2.0 - 0.01, "{initial}: {late} rad at 3.5 s");
                assert!(
                    rate < 0.85 && alpha <= 3.0 * (1.0 + 1e-12),
                    "{rate} / {alpha}"
                );
            }
        }

        /// A start that takes more than half a turn to stop, 9^2 / (2 * 12) =
        /// 3.375 rad, reaches a target at 1.57 rad by turning back 1.8 rad
        /// from there, and one at -2 rad by turning on 0.91 rad. A start that
        /// stops within half a turn takes the shortest turn.
        #[test]
        fn a_start_past_half_a_turn_ends_nearest_where_it_stops() {
            let stop = 9.0_f64 * 9.0 / 24.0;
            for sign in [1.0, -1.0] {
                for (target, initial, turn) in [
                    (1.57, 9.0, 1.57),
                    (-2.0, 9.0, std::f64::consts::TAU - 2.0),
                    (-3.0, 8.0, -3.0),
                    (-3.0, 0.0, -3.0),
                ] {
                    let spec = turn_to(sign * target, sign * initial, 20.0, 12.0);
                    let least = AngularProfile::required_duration(&spec);
                    let profile = AngularProfile::authored(&spec, least);
                    let turned: f64 = (0..1000)
                        .map(|step| {
                            let time = (f64::from(step) + 0.5) * least * 1e-3;
                            profile.at(time).1 * least * 1e-3
                        })
                        .sum();
                    assert!(
                        (turned - sign * turn).abs() < 1e-3,
                        "{initial} rad/s to {target}: {turned} rad, stopping at {stop}"
                    );
                    assert!(wrap_pi(profile.at(least).0 - sign * target).abs() < 1e-9);
                }
            }
        }

        /// From 1 rad/s toward a target 0.3 rad away, a cubic over the 4 s
        /// left would pass the target and come back: its rate turns negative
        /// for any duration over 3 * 0.3 / 1 = 0.9 s. The turn takes 0.9 s,
        /// stops at the target with no acceleration left, and holds.
        #[test]
        fn a_moving_start_near_its_target_never_passes_it() {
            let profile = AngularProfile::authored(&turn_to(0.3, 1.0, 4.0, 3.0), 4.0);
            let [low, high, rate, alpha, held] = sampled(&profile, 4.0, 2.0);
            assert!(low >= 0.0 && high <= 0.3 + 1e-12, "{low} to {high} rad");
            assert!((profile.spans[0].duration_s - 0.9).abs() < 1e-12);
            assert!((held - 0.3).abs() < 1e-12 && rate <= 1.0 + 1e-12 && alpha <= 3.0);
        }

        /// A starting rate of 1e-9 rad/s or less is rest: the turn gets the
        /// rest-to-rest duration bit for bit, with or without a rate cap. A
        /// 3 rad turn at 0.5 rad/s^2 takes 2 * sqrt(3 / 0.5) = 4.899 s.
        #[test]
        fn a_negligible_starting_rate_turns_as_from_rest() {
            for omega_cap in [f64::INFINITY, 4.0, 0.6] {
                for target in [3.0, -3.0, 0.2] {
                    let from_rest =
                        AngularProfile::required_duration(&turn_to(target, 0.0, omega_cap, 0.5));
                    assert!(from_rest.is_finite() && from_rest > 0.0);
                    for initial in [1e-9, -1e-9, 1e-12, -3e-10, 0.0, -0.0] {
                        let spec = turn_to(target, initial, omega_cap, 0.5);
                        let duration = AngularProfile::required_duration(&spec);
                        assert_eq!(
                            duration.to_bits(),
                            from_rest.to_bits(),
                            "{initial} rad/s, cap {omega_cap}, target {target}"
                        );
                        let profile = AngularProfile::authored(&spec, duration);
                        assert!(profile.required_scale() <= 1.0 + 1e-12);
                        assert!(wrap_pi(profile.at(duration).0 - target).abs() < 1e-9);
                    }
                }
            }
            let uncapped =
                AngularProfile::required_duration(&turn_to(3.0, 1e-9, f64::INFINITY, 0.5));
            assert!(
                (uncapped - 2.0 * 6.0_f64.sqrt()).abs() < 1e-9,
                "{uncapped} s"
            );
        }

        /// Every turn from a nonzero starting rate gets a finite duration that
        /// its cubic keeps within both caps, however small the rate and however
        /// long the turn.
        #[test]
        fn every_turn_from_a_moving_start_is_found() {
            for alpha_cap in [0.5, 3.0, 40.0] {
                for omega_cap in [f64::INFINITY, 4.0, 0.6] {
                    for target in [3.0, -3.0, 0.2, -0.2, 0.0] {
                        for initial in [2e-9, -2e-9, 1e-6, -1e-6, 1e-3, -1e-3, 0.3, -0.3, 0.6, -0.6]
                        {
                            let spec = turn_to(target, initial, omega_cap, alpha_cap);
                            let duration = AngularProfile::required_duration(&spec);
                            let rest = AngularProfile::required_duration(&turn_to(
                                target, 0.0, omega_cap, alpha_cap,
                            ));
                            let label = format!(
                                "{initial} rad/s to {target} rad, caps {omega_cap} / {alpha_cap}"
                            );
                            assert!(duration.is_finite(), "{label}: {duration}");
                            let profile = AngularProfile::authored(&spec, duration);
                            assert!(profile.required_scale() <= 1.0 + 1e-9, "{label}");
                            assert!(
                                wrap_pi(profile.at(profile.duration_s()).0 - target).abs() < 1e-9,
                                "{label}"
                            );
                            // a small rate changes the turn by little.
                            if initial.abs() <= 1e-6 && target != 0.0 {
                                assert!(
                                    (duration - rest).abs() <= 1e-4 * rest,
                                    "{label}: {duration} s against {rest} s"
                                );
                            }
                        }
                    }
                }
            }
        }

        /// A turn to 3 rad at 0.5 rad/s^2 with no rate cap, from a starting
        /// rate of a few nanoradians per second, needs about the 4.899 s the
        /// turn takes from rest.
        #[test]
        fn a_long_turn_from_a_tiny_starting_rate_plans() {
            for initial in [1e-9, -1e-9, 1e-8, -1e-8] {
                let duration =
                    AngularProfile::required_duration(&turn_to(3.0, initial, f64::INFINITY, 0.5));
                assert!(
                    (duration - 2.0 * 6.0_f64.sqrt()).abs() < 1e-3,
                    "{initial} rad/s: {duration} s"
                );
            }
        }

        /// whether a cubic of `duration` from `velocity` through `delta` to rest
        /// keeps both caps, by the check `cubic_span` makes.
        fn keeps_caps(delta: f64, velocity: f64, omega_cap: f64, alpha_cap: f64, t: f64) -> bool {
            let span = AngularSpan::new(0.0, t, 0.0, delta, [velocity, 0.0], omega_cap);
            let (omega, alpha) = span.extrema();
            omega <= omega_cap * (1.0 + 1e-12) && alpha <= alpha_cap * (1.0 + 1e-12)
        }

        /// the least duration that keeps both caps, found by scanning up from
        /// the bang-bang bound in steps of 0.05 % and bisecting the first
        /// step that turns feasible. A feasible range narrower than one step
        /// can go unseen.
        fn scanned_span(delta: f64, velocity: f64, omega_cap: f64, alpha_cap: f64) -> f64 {
            let bound = (delta.abs() / omega_cap)
                .max(bang_bang_duration(delta, velocity, alpha_cap))
                .max(1e-6);
            let keeps = |t: f64| keeps_caps(delta, velocity, omega_cap, alpha_cap, t);
            if keeps(bound) {
                return bound;
            }
            let mut short = bound;
            let mut long = bound * 1.0005;
            while !keeps(long) {
                short = long;
                long *= 1.0005;
                assert!(long < 1e3 * bound, "no feasible duration found");
            }
            for _ in 0..60 {
                let mid = 0.5 * (short + long);
                if keeps(mid) {
                    long = mid;
                } else {
                    short = mid;
                }
            }
            long
        }

        /// the remaining angle and turn rate a replan sees at `fraction` of
        /// the time of a turn through `delta` from rest.
        fn mid_turn(delta: f64, fraction: f64, omega_cap: f64, alpha_cap: f64) -> (f64, f64) {
            let duration = cubic_span(delta, 0.0, omega_cap, alpha_cap);
            let span = AngularSpan::new(0.0, duration, 0.0, delta, [0.0, 0.0], omega_cap);
            let (angle, rate) = span.at(fraction * duration);
            (delta - angle, rate)
        }

        /// A replan at 93 % of a single-cubic 2 rad turn from rest at 3 rad/s^2
        /// with no rate cap sees 0.028 rad left at 0.3906 rad/s. Its stopping
        /// distance is over three quarters of what is left, so the cubic
        /// durations that keep the acceleration cap are 0.1400 to 0.1520 s
        /// and from 0.3738 s on;
        /// the least of them, 0.1400 s, is the one found. At 99 % the same
        /// holds. The other turns reach the same shape with and without rate
        /// caps.
        #[test]
        fn a_replan_late_in_a_turn_takes_the_short_range_of_durations() {
            let (remaining, rate) = mid_turn(2.0, 0.93, f64::INFINITY, 3.0);
            assert!((remaining - 0.028).abs() < 1e-4 && (rate - 0.3906).abs() < 1e-4);
            let duration = cubic_span(remaining, rate, f64::INFINITY, 3.0);
            assert!((duration - 0.1400).abs() < 1e-4, "{duration} s");
            for (delta, fraction, omega_cap, alpha_cap) in [
                (2.0, 0.93, f64::INFINITY, 3.0),
                (2.0, 0.99, f64::INFINITY, 3.0),
                (3.0, 0.93, f64::INFINITY, 0.5),
                (1.0, 0.93, 4.0, 6.0),
                (2.5, 0.93, 2.0, 2.0),
                (-2.0, 0.95, f64::INFINITY, 3.0),
            ] {
                let (remaining, rate) = mid_turn(delta, fraction, omega_cap, alpha_cap);
                let duration = cubic_span(remaining, rate, omega_cap, alpha_cap);
                let scanned = scanned_span(remaining, rate, omega_cap, alpha_cap);
                assert!(
                    (duration - scanned).abs() <= 1e-6 * scanned,
                    "{delta} rad at {fraction}, caps {omega_cap} / {alpha_cap}: \
                     {duration} s against {scanned} s"
                );
                assert!(keeps_caps(remaining, rate, omega_cap, alpha_cap, duration));
            }
        }

        /// A fixed-seed sweep of turns within half a turn, starting rates from
        /// 1e-8 to 10 rad/s (clamped to the rate cap), rate caps from 0.03 to 30
        /// rad/s or none, and acceleration caps from 0.01 to 100 rad/s^2, and of
        /// replans at 50 to 100 % of a turn from rest. Every single-cubic turn
        /// is found, keeps both caps, and is no longer than a fine scan up from
        /// the bang-bang bound finds, to one part in a million.
        #[test]
        fn a_moving_start_sweep_finds_the_least_duration_of_every_cubic_turn() {
            let mut state: u64 = 12345;
            let mut uniform = || {
                state = state
                    .wrapping_mul(6_364_136_223_846_793_005)
                    .wrapping_add(1_442_695_040_888_963_407);
                (state >> 11) as f64 / (1u64 << 53) as f64
            };
            for case in 0..20_000 {
                let alpha_cap = 10f64.powf(-2.0 + 4.0 * uniform());
                let omega_cap = if uniform() < 0.3 {
                    f64::INFINITY
                } else {
                    10f64.powf(-1.5 + 3.0 * uniform())
                };
                let angle = (2.0 * uniform() - 1.0) * std::f64::consts::PI;
                let (delta, velocity) = if case % 2 == 0 {
                    let magnitude = 10f64.powf(-8.0 + 9.0 * uniform());
                    let velocity =
                        ((2.0 * uniform() - 1.0) * magnitude).clamp(-omega_cap, omega_cap);
                    (angle, velocity)
                } else {
                    mid_turn(angle, 0.5 + 0.5 * uniform(), omega_cap, alpha_cap)
                };
                if velocity.abs() <= 1e-12 {
                    continue;
                }
                let duration = cubic_span(delta, velocity, omega_cap, alpha_cap);
                let label =
                    format!("{delta} rad from {velocity} rad/s, caps {omega_cap} / {alpha_cap}");
                assert!(duration.is_finite(), "{label}");
                assert!(
                    keeps_caps(delta, velocity, omega_cap, alpha_cap, duration),
                    "{label}: {duration} s breaks a cap"
                );
                let scanned = scanned_span(delta, velocity, omega_cap, alpha_cap);
                assert!(
                    duration <= scanned * (1.0 + 1e-6),
                    "{label}: {duration} s against {scanned} s"
                );
            }
        }

        #[test]
        fn a_head_start_toward_the_target_never_lengthens_the_turn() {
            // a 2 rad turn already spinning toward its target needs no longer
            // than the 2.66 s the same turn takes from rest.
            let turn = |initial: f64| {
                let mut spec = HeadingSpec::hold(0.0)
                    .with_max_angular_velocity(4.0)
                    .with_max_angular_acceleration(3.0);
                spec.initial_angular_velocity_rad_s = initial;
                spec.keyframes.push(RotationKeyframe {
                    at_fraction: 1.0,
                    angle_rad: 2.0,
                    max_turn_rate_rad_s: None,
                    max_turn_acceleration_rad_s2: None,
                });
                AngularProfile::required_duration(&spec)
            };
            let from_rest = turn(0.0);
            for initial in [0.25, 0.5, 1.0, 2.0] {
                let moving = turn(initial);
                assert!(
                    moving <= from_rest,
                    "{initial} rad/s toward the target: {moving} s, from rest {from_rest} s"
                );
            }
        }

        /// the greatest rate and rate change of `profile` over `[0, end_s]`:
        /// each span's own extrema, and its rates at the ends of every
        /// millisecond, so a step between spans shows as a rate change
        fn rate_bounds(profile: &AngularProfile, end_s: f64) -> (f64, f64) {
            let (mut rate, mut change) = (0.0_f64, 0.0_f64);
            for span in &profile.spans {
                let (omega, alpha) = span.extrema();
                (rate, change) = (rate.max(omega), change.max(alpha));
            }
            let steps = (end_s * 1000.0).ceil().max(1.0) as usize;
            let step = end_s / steps as f64;
            let mut last = profile.at(0.0).1;
            for i in 1..=steps {
                let now = profile.at(i as f64 * step).1;
                change = change.max((now - last).abs() / step);
                last = now;
            }
            (rate, change)
        }

        /// A 90 degree turn from rest to rest at 1.5 rad/s and 14.7 rad/s^2
        /// cruises at the cap: it takes `d / w + w / a` = 1.149 s, against the
        /// 1.571 s a single cubic needs to keep its 1.5 d / T peak under the
        /// cap. Built over that time, and over any longer one, it keeps both
        /// caps at every millisecond and stops on the target.
        #[test]
        fn a_turn_from_rest_cruises_at_its_rate_cap() {
            let delta = std::f64::consts::FRAC_PI_2;
            let (omega_cap, alpha_cap) = (1.5, 14.7);
            let fastest = required_span(delta, 0.0, omega_cap, alpha_cap);
            assert!(
                (fastest - (delta / omega_cap + omega_cap / alpha_cap)).abs() < 1e-9,
                "{fastest} s"
            );
            assert!(cubic_span(delta, 0.0, omega_cap, alpha_cap) > 1.5 * delta / omega_cap - 1e-9);
            for stretch in [1.0, 1.05, 1.3, 1.6, 4.0] {
                let duration = fastest * stretch;
                let spec = turn_to(delta, 0.0, omega_cap, alpha_cap);
                let profile = AngularProfile::authored(&spec, duration);
                let (rate, change) = rate_bounds(&profile, duration);
                assert!(rate <= omega_cap * (1.0 + 1e-9), "x{stretch}: {rate} rad/s");
                assert!(
                    change <= alpha_cap * (1.0 + 1e-6),
                    "x{stretch}: {change} rad/s^2"
                );
                assert!(profile.required_scale() <= 1.0 + 1e-9, "x{stretch}");
                assert!((profile.at(duration).0 - delta).abs() < 1e-12, "x{stretch}");
                assert!(profile.at(duration).1.abs() < 1e-12, "x{stretch}");
            }
        }

        /// A fixed-seed sweep of turns within half a turn, from rest and from
        /// starting rates up to the rate cap either way, rate caps from 0.03
        /// to 30 rad/s or none, and acceleration caps from 0.01 to 100
        /// rad/s^2. The fastest turn is never longer than the least single
        /// cubic, nor shorter than the mean rate within the cap or the
        /// bang-bang time allow; built over that time and over longer ones up
        /// to three times it, the turn keeps both caps, lasts exactly its
        /// time and stops on its target.
        #[test]
        fn every_fastest_turn_keeps_its_caps_and_beats_the_cubic() {
            let mut state: u64 = 2556;
            let mut uniform = || {
                state = state
                    .wrapping_mul(6_364_136_223_846_793_005)
                    .wrapping_add(1_442_695_040_888_963_407);
                (state >> 11) as f64 / (1u64 << 53) as f64
            };
            for case in 0..20_000 {
                let alpha_cap = 10f64.powf(-2.0 + 4.0 * uniform());
                let omega_cap = if uniform() < 0.3 {
                    f64::INFINITY
                } else {
                    10f64.powf(-1.5 + 3.0 * uniform())
                };
                let delta = (2.0 * uniform() - 1.0) * std::f64::consts::PI;
                let velocity = if case % 3 == 0 {
                    0.0
                } else {
                    ((2.0 * uniform() - 1.0) * 10f64.powf(-3.0 + 4.0 * uniform()))
                        .clamp(-omega_cap, omega_cap)
                };
                let label =
                    format!("{delta} rad from {velocity} rad/s, caps {omega_cap} / {alpha_cap}");
                let fastest = required_span(delta, velocity, omega_cap, alpha_cap);
                assert!(fastest.is_finite() && fastest > 0.0, "{label}: {fastest}");
                let cubic = cubic_span(delta, velocity, omega_cap, alpha_cap);
                assert!(
                    fastest <= cubic * (1.0 + 1e-9),
                    "{label}: {fastest} against {cubic}"
                );
                let floor =
                    (delta.abs() / omega_cap).max(bang_bang_duration(delta, velocity, alpha_cap));
                assert!(
                    fastest >= floor * (1.0 - 1e-9),
                    "{label}: {fastest} against {floor}"
                );
                for stretch in [1.0, 1.0 + 1e-6, 1.2, 3.0] {
                    let duration = fastest * stretch;
                    let mut spans = Vec::new();
                    let reached = push_turn(
                        &mut spans, 0.0, duration, 0.0, delta, velocity, omega_cap, alpha_cap,
                    );
                    assert_eq!(reached, delta, "{label}");
                    let last = spans.last().expect("a turn");
                    let end = last.start_s + last.duration_s;
                    assert!(
                        (end - duration).abs() <= 1e-12 * duration.max(1.0),
                        "{label}"
                    );
                    let (angle, rate) = last.at(last.duration_s);
                    assert!((angle - delta).abs() <= 1e-9, "{label} x{stretch}: {angle}");
                    assert!(
                        rate.abs() <= 1e-9 * omega_cap.clamp(1.0, 1e3),
                        "{label}: {rate}"
                    );
                    assert!((spans[0].at(0.0).1 - velocity).abs() <= 1e-12, "{label}");
                    let mut previous: Option<(f64, f64, f64)> = None;
                    for span in &spans {
                        let (omega, alpha) = span.extrema();
                        assert!(
                            omega <= omega_cap.max(velocity.abs()) * (1.0 + 1e-9),
                            "{label} x{stretch}: {omega} rad/s"
                        );
                        assert!(
                            alpha <= alpha_cap * (1.0 + 1e-6),
                            "{label} x{stretch}: {alpha}"
                        );
                        let (start_angle, start_rate) = span.at(0.0);
                        if let Some((end_s, end_angle, end_rate)) = previous {
                            assert!((span.start_s - end_s).abs() <= 1e-12 * duration.max(1.0));
                            assert!((start_angle - end_angle).abs() <= 1e-9, "{label}");
                            assert!(
                                (start_rate - end_rate).abs() <= 1e-9 * omega_cap.clamp(1.0, 1e3),
                                "{label}"
                            );
                        }
                        let (end_angle, end_rate) = span.at(span.duration_s);
                        previous = Some((span.start_s + span.duration_s, end_angle, end_rate));
                    }
                }
            }
        }

        #[test]
        fn turns_bound_continuous_derivatives_and_stop_at_targets() {
            for initial in [-2.0, 0.0, 2.0] {
                for delta in [-3.0, -0.1, 0.0, 0.1, 3.0] {
                    let mut spec = HeadingSpec::hold(0.0)
                        .with_max_angular_velocity(3.0)
                        .with_max_angular_acceleration(2.0);
                    spec.initial_angular_velocity_rad_s = initial;
                    spec.keyframes.push(RotationKeyframe {
                        at_fraction: 1.0,
                        angle_rad: delta,
                        max_turn_rate_rad_s: None,
                        max_turn_acceleration_rad_s2: None,
                    });
                    let duration = AngularProfile::required_duration(&spec);
                    let profile = AngularProfile::authored(&spec, duration);
                    assert!(profile.required_scale() <= 1.0 + 1e-9);
                    assert!((profile.at(0.0).1 - initial).abs() < 1e-9);
                    for time in [-1.0, f64::NAN] {
                        assert!((profile.at(time).1 - initial).abs() < 1e-9);
                    }
                    assert!(wrap_pi(profile.at(duration).0 - delta).abs() < 1e-9);
                    assert!(profile.at(duration).1.abs() < 1e-12);
                    let step = duration / 1000.0;
                    if step > 0.0 {
                        for i in 1..1000 {
                            let previous = profile.at((i - 1) as f64 * step);
                            let current = profile.at(i as f64 * step);
                            assert!((current.1 - previous.1).abs() <= 2.0 * step + 1e-8);
                            assert!(current.1.abs() <= 3.0 + 1e-8);
                        }
                    }
                }
            }
        }

        #[test]
        fn interpolated_tangent_keeps_shared_nonzero_rates() {
            let profile = AngularProfile::interpolated(
                &[(0.0, 0.0), (1.0, 0.2), (2.0, 0.5), (3.0, 0.8)],
                0.0,
                4.0,
                2.0,
                &[],
            );
            assert!(profile.at(1.0).1 > 0.0);
            assert!(profile.at(2.0).1 > 0.0);
            assert!(profile.required_scale() <= 1.0);
            for boundary in [1.0, 2.0] {
                assert!(
                    (profile.at(boundary - 1e-8).1 - profile.at(boundary + 1e-8).1).abs() < 1e-6
                );
            }
        }
    }
}

/// One deterministic rotation goal along a segment.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct RotationKeyframe {
    /// where along the segment this angle should be reached, in [0, 1]: the
    /// fraction of distance along the planned path, 0 leaving the previous
    /// waypoint and 1 arriving. A turn in place, which covers no distance,
    /// reads it as a fraction of its duration. The angular profiles in this
    /// module schedule on a clock and read a copy whose fractions the
    /// trajectory builder has already placed in time
    /// (`trajectory::keyframes_in_time`).
    pub at_fraction: f64,
    /// target heading in the field frame (radians, already alliance-mirrored).
    pub angle_rad: f64,
    /// optional cap on angular speed used to reach this keyframe (rad/s).
    /// `None` = no cap (arrive exactly by `at_fraction`).
    pub max_turn_rate_rad_s: Option<f64>,
    /// optional cap on the angular acceleration of the turn that reaches
    /// this keyframe (rad/s^2), under the leg's own. A swerve leg's module
    /// speed coupling sets it to what the drive reaches at the translational
    /// speed of the keyframe's stretch ([`ModuleSpeed::turn_acceleration_at`]).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_turn_acceleration_rad_s2: Option<f64>,
}

/// A fixed aim whose activation depends only on distance along the path.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PlannedAim {
    /// Bearing holds inside this distance from the target point.
    #[serde(default)]
    pub freeze_radius_m: f64,
    pub point: Option<Point2d>,
    pub angle_rad: f64,
    pub from_fraction: f64,
    pub until_fraction: Option<f64>,
    pub turn_rate_rad_s: Option<f64>,
}

/// a segment's deterministic rotation: the heading at fraction 0 plus the
/// keyframes to hit. `face_travel` faces the path tangent until the first
/// keyframe, and from that keyframe on the keyframes set the heading as on
/// any leg ([`travel_then_targets`]). A differential drive's heading is its
/// travel, whatever keyframes its spec carries.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct HeadingSpec {
    pub start_heading_rad: f64,
    /// keyframes sorted ascending by `at_fraction`; the end rotation is just the
    /// keyframe at fraction 1.0. Empty = hold `start_heading_rad`.
    pub keyframes: Vec<RotationKeyframe>,
    pub face_travel: bool,
    /// Robot-wide cap on how fast the reference heading may change (rad/s), the
    /// chassis's max angular velocity. Keeps the heading reference trackable: a
    /// `face_travel` reversal at a sharp node (or a keyframe with no per-frame cap)
    /// otherwise jumps in one sample, and the chassis can't rotate instantly. `INFINITY`
    /// (the default / holonomic-unset case) applies no cap. Non-holonomic
    /// drives (tank) leave this `INFINITY` so heading stays
    /// exactly coupled to travel.
    ///
    /// Serialized via `finite_or_infinite_f64` so `INFINITY` round-trips.
    #[serde(with = "finite_or_infinite_f64")]
    pub max_angular_velocity_rad_s: f64,
    /// Maximum magnitude of chassis angular acceleration (rad/s²).
    /// Infinity retains the velocity-only heading profile.
    #[serde(
        default = "unbounded_angular_acceleration",
        with = "finite_or_infinite_f64",
        skip_serializing_if = "angular_acceleration_is_unbounded"
    )]
    pub max_angular_acceleration_rad_s2: f64,
    /// Initial angular velocity for an acceleration-bounded heading profile.
    #[serde(default, skip_serializing_if = "angular_velocity_is_zero")]
    pub initial_angular_velocity_rad_s: f64,
    /// Hold heading where the effective footprint cannot rotate clear of the field.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub no_narrow_turns: bool,
    /// Fixed aims evaluated on the planned position and distance clock.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub planned_aims: Vec<PlannedAim>,
    /// Stretches of this leg where a Rotation Lock holds the heading, in
    /// order, as fractions of the leg's path distance. A leg with any span
    /// plans through the narrow-span heading scheduler, which also holds in
    /// every span.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub rotation_locks: Vec<crate::rotation_locks::LockSpan>,
    /// The leg's waypoint names no heading: the route chooses one
    /// ([`crate::free_heading`]). Set on routes as authored; the pass that
    /// resolves it before anything plans keeps it only on a leg that turns
    /// by the route's choice, which may hold its start heading instead.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub free_heading: bool,
    /// The wheel speed a swerve module shares between driving and turning
    /// the chassis; `None` plans the turn against the angular caps alone.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub module_speed: Option<ModuleSpeed>,
}

/// A swerve module's speed limit and its distance from the chassis center.
/// A module at offset `r` moves at the chassis velocity plus `omega x r`, so
/// with the chassis turning at `omega` and translating at `v` its fastest
/// module runs at up to `v + |omega| r`, which must stay within
/// `speed_mps` ([WPILib's swerve kinematics](https://github.com/wpilibsuite/allwpilib/blob/v2026.2.2/wpimath/src/main/java/edu/wpi/first/math/kinematics/SwerveDriveKinematics.java)).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct ModuleSpeed {
    /// the fastest a module's wheel drives (m/s)
    pub speed_mps: f64,
    /// the farthest module's distance from the chassis center (m)
    pub radius_m: f64,
    /// the angular acceleration the drive reaches at each translational
    /// speed; `None` turns at the leg's angular acceleration cap at any speed
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub turn_acceleration: Option<TurnAcceleration>,
}

/// The angular acceleration (rad/s^2) a swerve drive reaches while it
/// translates at a speed (m/s), as `(speed, acceleration)` points sorted by
/// speed: linear between them, the slowest point's below them, and the last
/// stretch's line beyond the fastest, never below a tenth of the fastest
/// point's acceleration. The wheel force a module adds to the chassis' turn
/// falls as its wheel speed rises toward the drive's top speed (back EMF and
/// the loss that grows with speed), so the turn a robot can start while it
/// drives fast is gentler than one it starts at rest.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct TurnAcceleration {
    points: [[f64; 2]; TurnAcceleration::CAPACITY],
    len: usize,
}

impl TurnAcceleration {
    /// The most points a curve keeps; a longer curve keeps evenly spaced ones
    /// and its fastest.
    pub const CAPACITY: usize = 12;

    /// The curve through `points`, keeping those with a finite speed of zero
    /// or more and a finite positive acceleration; `None` where none is left.
    pub fn new(points: &[[f64; 2]]) -> Option<Self> {
        let mut kept: Vec<[f64; 2]> = points
            .iter()
            .copied()
            .filter(|p| p[0].is_finite() && p[0] >= 0.0 && p[1].is_finite() && p[1] > 0.0)
            .collect();
        if kept.is_empty() {
            return None;
        }
        kept.sort_by(|a, b| a[0].total_cmp(&b[0]));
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

    /// The angular acceleration at translational speed `speed_mps`.
    pub fn at(&self, speed_mps: f64) -> f64 {
        let p = self.points();
        let v = speed_mps.abs();
        if p.len() == 1 || v <= p[0][0] {
            return p[0][1];
        }
        let i = p
            .windows(2)
            .position(|w| v <= w[1][0])
            .unwrap_or(p.len() - 2);
        let (a, b) = (p[i], p[i + 1]);
        let span = b[0] - a[0];
        let f = if span > 1e-9 { (v - a[0]) / span } else { 1.0 };
        (a[1] + f * (b[1] - a[1])).max(0.1 * p[p.len() - 1][1])
    }
}

impl ModuleSpeed {
    /// The angular acceleration the drive reaches while translating at
    /// `speed_mps`, `None` without a curve.
    pub fn turn_acceleration_at(&self, speed_mps: f64) -> Option<f64> {
        self.turn_acceleration.map(|curve| curve.at(speed_mps))
    }

    /// Whether both values are finite and positive: anything else couples
    /// nothing.
    pub fn is_usable(&self) -> bool {
        self.speed_mps.is_finite()
            && self.speed_mps > 0.0
            && self.radius_m.is_finite()
            && self.radius_m > 0.0
    }
}

fn unbounded_angular_acceleration() -> f64 {
    f64::INFINITY
}

fn angular_acceleration_is_unbounded(value: &f64) -> bool {
    *value == f64::INFINITY
}

fn angular_velocity_is_zero(value: &f64) -> bool {
    *value == 0.0
}

/// Serde (de)serialization for an `f64` that may legitimately be
/// non-finite (`INFINITY`/`-INFINITY`/`NaN`). Finite values serialize as a
/// normal JSON number; non-finite values serialize as the strings `"inf"`,
/// `"-inf"`, `"nan"` instead of falling through to `serde_json`'s default
/// (silent, unrecoverable) `null` encoding.
mod finite_or_infinite_f64 {
    use serde::{de::Error as _, Deserialize, Deserializer, Serialize, Serializer};

    pub fn serialize<S>(value: &f64, serializer: S) -> Result<S::Ok, S::Error>
    where
        S: Serializer,
    {
        if value.is_finite() {
            value.serialize(serializer)
        } else if value.is_nan() {
            serializer.serialize_str("nan")
        } else if *value > 0.0 {
            serializer.serialize_str("inf")
        } else {
            serializer.serialize_str("-inf")
        }
    }

    #[derive(Deserialize)]
    #[serde(untagged)]
    enum NumOrSentinel {
        Num(f64),
        Sentinel(String),
    }

    pub fn deserialize<'de, D>(deserializer: D) -> Result<f64, D::Error>
    where
        D: Deserializer<'de>,
    {
        match NumOrSentinel::deserialize(deserializer)? {
            NumOrSentinel::Num(n) => Ok(n),
            NumOrSentinel::Sentinel(s) => match s.as_str() {
                "inf" => Ok(f64::INFINITY),
                "-inf" => Ok(f64::NEG_INFINITY),
                "nan" => Ok(f64::NAN),
                other => Err(D::Error::custom(format!(
                    "invalid float sentinel '{other}' (expected \"inf\", \"-inf\", or \"nan\")"
                ))),
            },
        }
    }
}

impl HeadingSpec {
    /// a spec that holds `start_heading_rad` for the whole segment.
    pub fn hold(start_heading_rad: f64) -> Self {
        Self {
            start_heading_rad,
            keyframes: Vec::new(),
            face_travel: false,
            max_angular_velocity_rad_s: f64::INFINITY,
            max_angular_acceleration_rad_s2: f64::INFINITY,
            initial_angular_velocity_rad_s: 0.0,
            no_narrow_turns: false,
            planned_aims: Vec::new(),
            rotation_locks: Vec::new(),
            free_heading: false,
            module_speed: None,
        }
    }

    /// a spec for a differential drive: face the path tangent throughout.
    pub fn face_travel(start_heading_rad: f64) -> Self {
        Self {
            start_heading_rad,
            keyframes: Vec::new(),
            face_travel: true,
            max_angular_velocity_rad_s: f64::INFINITY,
            max_angular_acceleration_rad_s2: f64::INFINITY,
            initial_angular_velocity_rad_s: 0.0,
            no_narrow_turns: false,
            planned_aims: Vec::new(),
            rotation_locks: Vec::new(),
            free_heading: false,
            module_speed: None,
        }
    }

    /// Builder-style setter for the chassis angular-velocity cap (rad/s). Values
    /// `<= 0` or non-finite are treated as "no cap" (`INFINITY`).
    pub fn with_max_angular_velocity(mut self, rad_s: f64) -> Self {
        self.max_angular_velocity_rad_s = if rad_s.is_finite() && rad_s > 0.0 {
            rad_s
        } else {
            f64::INFINITY
        };
        self
    }

    /// Set the angular-acceleration cap. Nonpositive and nonfinite values disable it.
    pub fn with_max_angular_acceleration(mut self, rad_s2: f64) -> Self {
        self.max_angular_acceleration_rad_s2 = if rad_s2.is_finite() && rad_s2 > 0.0 {
            rad_s2
        } else {
            f64::INFINITY
        };
        self
    }

    /// What sets the leg's headings past the one it starts at, as a message
    /// names it, and whether that is more than one thing: rotation targets
    /// (headings due part way along the leg), a waypoint heading (one due at
    /// its end) and Rotation Locks. `None` for a leg that names none.
    pub fn marks(&self) -> Option<(String, bool)> {
        let targets = self
            .keyframes
            .iter()
            .filter(|key| key.at_fraction < 1.0)
            .count();
        let mut named = Vec::new();
        match targets {
            0 => {}
            1 => named.push("rotation target"),
            _ => named.push("rotation targets"),
        }
        if self.keyframes.len() > targets {
            named.push("waypoint heading");
        }
        match self.rotation_locks.len() {
            0 => {}
            1 => named.push("Rotation Lock"),
            _ => named.push("Rotation Locks"),
        }
        let several = named.len() > 1 || targets > 1 || self.rotation_locks.len() > 1;
        let text = match named.as_slice() {
            [] => return None,
            [one] => (*one).to_owned(),
            [first, second] => format!("{first} and {second}"),
            [first, second, third] => format!("{first}, {second} and {third}"),
            _ => unreachable!(),
        };
        Some((text, several))
    }

    /// The message for legs `first` to `last` (counted from 1) whose path
    /// is clear and whose headings no plan could keep
    /// ([`crate::replanner::Replanner::headings_block_route`]), without the
    /// prefix its reader gives it. `None` for a leg that names no heading.
    pub fn blocked_line(&self, first: usize, last: usize) -> Option<String> {
        let (marks, several) = self.marks()?;
        let (legs, its) = if first == last {
            (format!("leg {first} has"), "its")
        } else {
            (format!("legs {first}-{last} have"), "their")
        };
        let fix = if several {
            "Move or remove one of them."
        } else {
            "Move or remove it."
        };
        Some(format!(
            "{legs} a clear path but not with {its} {marks}. {fix}"
        ))
    }

    /// Whether this leg plans through the narrow-span heading scheduler: its
    /// narrow-spot switch is on, or a Rotation Lock holds part of it.
    pub fn holds_enabled(&self) -> bool {
        self.no_narrow_turns || !self.rotation_locks.is_empty()
    }

    /// Whether the leg holds its heading at `fraction` of its path
    /// distance: inside a Rotation Lock span, which every accepted plan holds
    /// from exactly the Lock to exactly the Key, or anywhere on a leg with the
    /// narrow-spot switch on, whose holds sit wherever the path is too narrow
    /// to turn. A leg-level check reads [`Self::holds_enabled`].
    pub fn holds_heading_at(&self, fraction: f64) -> bool {
        self.no_narrow_turns || crate::rotation_locks::locked_at(&self.rotation_locks, fraction)
    }

    pub(crate) fn acceleration_is_bounded(&self) -> bool {
        self.max_angular_acceleration_rad_s2.is_finite()
            && self.max_angular_acceleration_rad_s2 > 0.0
    }

    /// Whether the leg faces its travel only until its first rotation
    /// target: it faces its travel and names a target, which takes over the
    /// heading from its fraction on.
    pub(crate) fn turns_from_travel(&self) -> bool {
        self.face_travel && !self.keyframes.is_empty()
    }

    /// Whether the leg faces its travel all the way to its end, which it
    /// then ends on: it faces its travel and names no rotation target. A
    /// leg that names one ends on its last target, as a leg that does not
    /// face its travel does.
    pub(crate) fn faces_travel_to_its_end(&self) -> bool {
        self.face_travel && self.keyframes.is_empty()
    }

    /// Whether a rotation target at the leg's start leaves it no
    /// travel-facing stretch, so its targets set the heading throughout, as
    /// on a leg that does not face its travel.
    pub(crate) fn targets_from_its_start(&self) -> bool {
        self.face_travel && self.keyframes.iter().any(|key| key.at_fraction <= 1e-9)
    }

    /// On a normalized spec, the last authored keyframe at each fraction
    /// supplies both the heading and turn-rate cap for that deadline.
    pub(crate) fn winning_keyframes(&self) -> impl Iterator<Item = &RotationKeyframe> {
        self.keyframes.iter().enumerate().filter_map(|(i, key)| {
            (!self
                .keyframes
                .get(i + 1)
                .is_some_and(|next| next.at_fraction == key.at_fraction))
            .then_some(key)
        })
    }

    /// Sort keyframes by fraction and sanitize fields. Call after constructing
    /// from untrusted input (e.g. the FFI boundary): drops keyframes whose
    /// angle is not finite, clamps fractions into [0, 1], coerces a NaN
    /// fraction to 1.0 (so it can be ordered and still applied by the end),
    /// and drops any non-positive / NaN turn-rate or turn-acceleration cap to
    /// "no cap" (a 0 cap would freeze rotation; a negative cap would drive it
    /// the wrong way).
    pub fn normalized(mut self) -> Self {
        self.keyframes.retain(|kf| kf.angle_rad.is_finite());
        for kf in &mut self.keyframes {
            kf.at_fraction = if kf.at_fraction.is_nan() {
                1.0
            } else {
                kf.at_fraction.clamp(0.0, 1.0)
            };
            if let Some(cap) = kf.max_turn_rate_rad_s {
                if cap.is_nan() || cap <= 0.0 {
                    kf.max_turn_rate_rad_s = None;
                }
            }
            if let Some(cap) = kf.max_turn_acceleration_rad_s2 {
                if cap.is_nan() || cap <= 0.0 {
                    kf.max_turn_acceleration_rad_s2 = None;
                }
            }
        }
        self.keyframes.sort_by(|a, b| {
            a.at_fraction
                .partial_cmp(&b.at_fraction)
                .unwrap_or(std::cmp::Ordering::Equal)
        });
        self
    }

    /// whether [`normalized`](Self::normalized) would return this spec
    /// unchanged.
    pub fn is_normalized(&self) -> bool {
        self.keyframes.iter().all(|kf| {
            kf.angle_rad.is_finite()
                && (0.0..=1.0).contains(&kf.at_fraction)
                && !matches!(kf.max_turn_rate_rad_s, Some(cap) if cap.is_nan() || cap <= 0.0)
                && !matches!(
                    kf.max_turn_acceleration_rad_s2,
                    Some(cap) if cap.is_nan() || cap <= 0.0
                )
        }) && self
            .keyframes
            .windows(2)
            .all(|pair| pair[0].at_fraction <= pair[1].at_fraction)
    }

    /// Alliance-mirror this `HeadingSpec` with the rotational (`centerRotate`)
    /// flip: `start_heading_rad` and every keyframe angle move by π and wrap.
    /// A `symmetry = "mirror"` pack needs `θ' = π − θ` instead, which
    /// [`HeadingSpec::mirrored_for`] applies from the pack's
    /// [`SymmetryKind`]; that method also documents the fields both leave
    /// unchanged and the unused `center`.
    pub fn mirrored(&self, center: Point2d) -> HeadingSpec {
        self.mirrored_for(center, SymmetryKind::Rotational)
    }

    /// [`HeadingSpec::mirrored`] generalized to the pack's declared
    /// [`SymmetryKind`], the `SegmentRotation.flip` analog that agrees with
    /// `GamePack::mirror_pose`:
    ///
    /// - `Rotational` maps angles `θ -> θ + π`. `None` defaults to this
    ///   centerRotate behavior because it defines no flip.
    /// - `Mirror` (reflection across the vertical center line) maps
    ///   `θ -> π − θ`: a direction `(cos θ, sin θ)` reflected becomes
    ///   `(−cos θ, sin θ)`.
    ///
    /// Point aims transform about `center`; angle transforms are pivot-independent.
    /// `at_fraction` / `max_turn_rate_rad_s` are copied verbatim, keyframe
    /// order is preserved, and `face_travel` /
    /// `max_angular_velocity_rad_s` are unchanged (a face-travel segment
    /// derives its heading from the already-mirrored path geometry).
    pub fn mirrored_for(&self, center: Point2d, symmetry: SymmetryKind) -> HeadingSpec {
        use std::f64::consts::PI;
        let flip = |angle_rad: f64| -> f64 {
            match symmetry {
                SymmetryKind::Mirror => wrap_pi(PI - angle_rad),
                SymmetryKind::Rotational | SymmetryKind::None => wrap_pi(angle_rad + PI),
            }
        };
        HeadingSpec {
            start_heading_rad: flip(self.start_heading_rad),
            keyframes: self
                .keyframes
                .iter()
                .map(|kf| RotationKeyframe {
                    at_fraction: kf.at_fraction,
                    angle_rad: flip(kf.angle_rad),
                    max_turn_rate_rad_s: kf.max_turn_rate_rad_s,
                    max_turn_acceleration_rad_s2: None,
                })
                .collect(),
            face_travel: self.face_travel,
            max_angular_velocity_rad_s: self.max_angular_velocity_rad_s,
            max_angular_acceleration_rad_s2: self.max_angular_acceleration_rad_s2,
            no_narrow_turns: self.no_narrow_turns,
            planned_aims: self
                .planned_aims
                .iter()
                .map(|aim| PlannedAim {
                    point: aim.point.map(|point| {
                        Point2d::new(
                            2.0 * center.x_m - point.x_m,
                            if matches!(symmetry, SymmetryKind::Mirror) {
                                point.y_m
                            } else {
                                2.0 * center.y_m - point.y_m
                            },
                        )
                    }),
                    angle_rad: flip(aim.angle_rad),
                    ..aim.clone()
                })
                .collect(),
            rotation_locks: self.rotation_locks.clone(),
            free_heading: self.free_heading,
            module_speed: self.module_speed,
            initial_angular_velocity_rad_s: match symmetry {
                SymmetryKind::Mirror => -self.initial_angular_velocity_rad_s,
                _ => self.initial_angular_velocity_rad_s,
            },
        }
    }
}

/// per-sample heading profile output.
#[derive(Debug, Clone, PartialEq)]
pub struct HeadingProfile {
    pub headings_rad: Vec<f64>,
}

/// The headings a travel-facing leg with rotation targets asks for at each
/// sample, before any rate limit: the travel direction until the first
/// target, and from that target's deadline on the targets' own schedule,
/// each reached by its deadline along the shorter way and the last held to
/// the end. The leg leaves its travel direction in time to face the first
/// target by its deadline: `tau` seconds before the deadline the heading is
/// no further from the target than a turn from rest to rest covers in `tau`
/// under the spec's angular velocity and acceleration limits and the
/// target's own caps. With no finite limit the heading steps onto the target
/// at its deadline. A target at fraction 0 leaves no travel-facing stretch.
///
/// `spec` is normalized and its keyframes carry fractions of the samples'
/// duration. A sample without an entry in `travel_dirs_rad` holds the
/// previous direction.
pub(crate) fn travel_then_targets(
    times_s: &[f64],
    travel_dirs_rad: &[f64],
    spec: &HeadingSpec,
) -> Vec<f64> {
    let duration = times_s.last().copied().unwrap_or(0.0);
    let keys: Vec<&RotationKeyframe> = spec.winning_keyframes().collect();
    let due = |key: &RotationKeyframe| key.at_fraction * duration;
    let mut travel = spec.start_heading_rad;
    let Some(first) = keys.first() else {
        return (0..times_s.len())
            .map(|i| {
                if let Some(dir) = travel_dirs_rad.get(i) {
                    travel = wrap_pi(*dir);
                }
                travel
            })
            .collect();
    };
    let first_due = due(first);
    let first_angle = wrap_pi(first.angle_rad);
    let rate = first
        .max_turn_rate_rad_s
        .unwrap_or(f64::INFINITY)
        .min(spec.max_angular_velocity_rad_s);
    let acceleration = first
        .max_turn_acceleration_rad_s2
        .unwrap_or(f64::INFINITY)
        .min(spec.max_angular_acceleration_rad_s2);
    let rate_limited = rate.is_finite() && rate > 0.0;
    let acceleration_limited = acceleration.is_finite() && acceleration > 0.0;
    // The angle a turn from rest to rest covers in `tau` seconds.
    let reach = |tau: f64| {
        if tau <= 0.0 {
            0.0
        } else if acceleration_limited && (!rate_limited || tau <= 2.0 * rate / acceleration) {
            acceleration * tau * tau / 4.0
        } else if acceleration_limited {
            rate * (tau - rate / acceleration)
        } else if rate_limited {
            rate * tau
        } else {
            f64::INFINITY
        }
    };
    // The way the turn onto the first target goes, kept while it lasts so a
    // travel direction passing the target's opposite does not reverse it.
    let mut side: Option<f64> = None;
    times_s
        .iter()
        .enumerate()
        .map(|(i, &time)| {
            if let Some(dir) = travel_dirs_rad.get(i) {
                travel = wrap_pi(*dir);
            }
            if time >= first_due - 1e-12 {
                let passed = keys.partition_point(|key| due(key) <= time + 1e-12).max(1);
                let from = keys[passed - 1];
                let held = wrap_pi(from.angle_rad);
                return match keys.get(passed) {
                    Some(to) if due(to) - due(from) > 1e-12 => {
                        let share = (time - due(from)) / (due(to) - due(from));
                        wrap_pi(held + wrap_pi(to.angle_rad - held) * share.clamp(0.0, 1.0))
                    }
                    _ => held,
                };
            }
            let off = wrap_pi(travel - first_angle);
            let within = reach(first_due - time);
            if off.abs() <= within {
                side = None;
                return travel;
            }
            let way = *side.get_or_insert(if off < 0.0 { -1.0 } else { 1.0 });
            wrap_pi(first_angle + way * within)
        })
        .collect()
}

/// Compute the heading profile for a segment.
///
/// This intermediate sample-baking step bounds heading velocity. Trajectory
/// construction applies continuous heading interpolation, angular-acceleration
/// limits, and any required timing changes.
///
/// - `times_s`: per-sample time from segment start (monotonic non-decreasing).
/// - `travel_dirs_rad`: per-sample path tangent heading (used iff `face_travel`).
///   A sample without an entry holds the previous direction. A travel-facing
///   spec with keyframes follows [`travel_then_targets`].
/// - `spec`: the (already `normalized()`) rotation spec.
///
/// a keyframe is the time by which its angle must be reached. A keyframe at
/// fraction 0 (or tied fractions) is effectively the start state; the latest
/// of a tied group wins.
pub fn compute_heading_profile(
    times_s: &[f64],
    travel_dirs_rad: &[f64],
    spec: &HeadingSpec,
) -> HeadingProfile {
    let n = times_s.len();
    let mut headings = vec![spec.start_heading_rad; n];

    if n == 0 {
        return HeadingProfile {
            headings_rad: headings,
        };
    }

    // face the path tangent. `travel_dirs_rad` is already guarded against
    // near-zero-velocity samples by the caller, so this does not snap to field
    // +X where the path momentarily has no velocity.
    if spec.face_travel {
        let towards_targets;
        let travel_dirs_rad = if spec.turns_from_travel() {
            towards_targets = travel_then_targets(times_s, travel_dirs_rad, spec);
            &towards_targets
        } else {
            travel_dirs_rad
        };
        let cap = spec.max_angular_velocity_rad_s;
        if cap.is_finite() && cap > 0.0 {
            // holonomic face-travel (e.g. a tight back-and-forth auto): the travel direction
            // can reverse at a sharp / stop-and-go node, which would step the
            // reference. Slew the reference toward the tangent at no more than the
            // chassis angular-velocity cap so it stays trackable (start from the
            // segment's handoff heading for cross-segment continuity).
            let mut cur = spec.start_heading_rad;
            for i in 0..n {
                let dt = if i == 0 {
                    0.0
                } else {
                    times_s[i] - times_s[i - 1]
                };
                let target = travel_dirs_rad.get(i).map_or(cur, |dir| wrap_pi(*dir));
                let delta = wrap_pi(target - cur);
                let step = (cap * dt).min(delta.abs());
                if delta.abs() > 1e-9 {
                    cur = wrap_pi(cur + step * delta.signum());
                }
                headings[i] = cur;
            }
        } else {
            // non-holonomic (tank): heading is exactly coupled to
            // travel, the trajectory's curvature already bounds the turn rate.
            let mut cur = spec.start_heading_rad;
            for (i, heading) in headings.iter_mut().enumerate() {
                if let Some(dir) = travel_dirs_rad.get(i) {
                    cur = wrap_pi(*dir);
                }
                *heading = cur;
            }
        }
        return HeadingProfile {
            headings_rad: headings,
        };
    }

    // hold the start heading when there's nothing to do.
    if spec.keyframes.is_empty() {
        return HeadingProfile {
            headings_rad: headings,
        };
    }

    let duration = *times_s.last().unwrap();
    if duration <= 0.0 {
        // degenerate (zero-length / single-sample) segment: nothing to profile;
        // hold the start heading.
        return HeadingProfile {
            headings_rad: headings,
        };
    }
    let mut start_angle = spec.start_heading_rad;
    let mut k = 0;
    // A tied deadline names one target; its final authored value wins.
    let last_tied = |mut index: usize| {
        while index + 1 < spec.keyframes.len()
            && spec.keyframes[index + 1].at_fraction == spec.keyframes[index].at_fraction
        {
            index += 1;
        }
        index
    };
    k = last_tied(k);
    while spec.keyframes[k].at_fraction <= 1e-9 {
        start_angle = wrap_pi(spec.keyframes[k].angle_rad);
        if k + 1 == spec.keyframes.len() {
            break;
        }
        k = last_tied(k + 1);
    }

    // The turn toward keyframe `k` from the heading and time it starts at.
    // Fixed until the profile advances to the next keyframe.
    struct Turn {
        k: usize,
        start_angle: f64,
        start_time: f64,
        deadline: f64,
        delta: f64,
        rate: f64,
    }
    impl Turn {
        fn angle_at(&self, t: f64) -> f64 {
            let elapsed = (t - self.start_time).max(0.0);
            if self.delta.abs() <= 1e-9 || elapsed == 0.0 {
                self.start_angle
            } else {
                wrap_pi(
                    self.start_angle
                        + (self.rate * elapsed).min(self.delta.abs()) * self.delta.signum(),
                )
            }
        }
    }
    let turn = |k: usize, start_angle: f64, start_time: f64| {
        let keyframe = &spec.keyframes[k];
        let deadline = keyframe.at_fraction * duration;
        let delta = wrap_pi(keyframe.angle_rad - start_angle);
        let cap = keyframe
            .max_turn_rate_rad_s
            .unwrap_or(f64::INFINITY)
            .min(spec.max_angular_velocity_rad_s);
        let rate = if deadline > start_time {
            delta.abs() / (deadline - start_time)
        } else {
            f64::INFINITY
        }
        .min(cap);
        Turn {
            k,
            start_angle,
            start_time,
            deadline,
            delta,
            rate,
        }
    };
    let mut active = turn(k, start_angle, 0.0);

    for (i, &time) in times_s.iter().enumerate() {
        loop {
            if time >= active.deadline {
                let at_deadline = active.angle_at(active.deadline);
                if active.k + 1 < spec.keyframes.len() {
                    // Carry the attained heading through every deadline inside this sample.
                    active = turn(last_tied(active.k + 1), at_deadline, active.deadline);
                    continue;
                }
            }
            headings[i] = active.angle_at(time);
            break;
        }
    }

    HeadingProfile {
        headings_rad: headings,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use approx::assert_relative_eq;

    #[test]
    fn angular_acceleration_serialization_preserves_legacy_defaults_and_mirrors_rates() {
        let legacy = r#"{"start_heading_rad":0.0,"keyframes":[],"face_travel":false,"max_angular_velocity_rad_s":"inf"}"#;
        let heading: HeadingSpec = serde_json::from_str(legacy).unwrap();
        assert_eq!(heading.max_angular_acceleration_rad_s2, f64::INFINITY);
        assert_eq!(heading.initial_angular_velocity_rad_s, 0.0);
        assert_eq!(serde_json::to_string(&heading).unwrap(), legacy);
        let mut bounded = heading.with_max_angular_acceleration(2.5);
        bounded.initial_angular_velocity_rad_s = 0.75;
        let text = serde_json::to_string(&bounded).unwrap();
        assert_eq!(serde_json::from_str::<HeadingSpec>(&text).unwrap(), bounded);
        let mirrored = bounded.mirrored_for(Point2d::new(0.0, 0.0), SymmetryKind::Mirror);
        assert_eq!(mirrored.max_angular_acceleration_rad_s2, 2.5);
        assert_eq!(mirrored.initial_angular_velocity_rad_s, -0.75);
    }

    #[test]
    fn normalized_sorts_and_clamps() {
        let spec = HeadingSpec {
            start_heading_rad: 0.0,
            keyframes: vec![
                RotationKeyframe {
                    at_fraction: 1.5,
                    angle_rad: 1.0,
                    max_turn_rate_rad_s: None,
                    max_turn_acceleration_rad_s2: None,
                },
                RotationKeyframe {
                    at_fraction: 0.5,
                    angle_rad: 2.0,
                    max_turn_rate_rad_s: None,
                    max_turn_acceleration_rad_s2: None,
                },
            ],
            face_travel: false,
            max_angular_velocity_rad_s: f64::INFINITY,
            max_angular_acceleration_rad_s2: f64::INFINITY,
            initial_angular_velocity_rad_s: 0.0,
            no_narrow_turns: false,
            planned_aims: Vec::new(),
            rotation_locks: Vec::new(),
            free_heading: false,
            module_speed: None,
        }
        .normalized();
        assert_eq!(spec.keyframes[0].at_fraction, 0.5);
        assert_eq!(spec.keyframes[1].at_fraction, 1.0); // clamped from 1.5
    }

    // Evenly spaced times 0..1s over `n` samples.
    fn times(n: usize) -> Vec<f64> {
        (0..n).map(|i| i as f64 / (n - 1) as f64).collect()
    }

    #[test]
    fn empty_keyframes_holds_start_heading() {
        let t = times(11);
        let spec = HeadingSpec::hold(0.5);
        let p = compute_heading_profile(&t, &[0.0; 11], &spec);
        assert!(p.headings_rad.iter().all(|h| (h - 0.5).abs() < 1e-12));
    }

    #[test]
    fn single_end_keyframe_arrives_at_the_end() {
        let t = times(101);
        let spec = HeadingSpec {
            start_heading_rad: 0.0,
            keyframes: vec![RotationKeyframe {
                at_fraction: 1.0,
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
        let p = compute_heading_profile(&t, &[0.0; 101], &spec);
        assert!((p.headings_rad[0] - 0.0).abs() < 1e-6);
        assert!(
            (p.headings_rad[100] - 1.0).abs() < 1e-3,
            "ends at the target"
        );
        assert!(
            p.headings_rad[50] > 0.2 && p.headings_rad[50] < 0.8,
            "halfway ~ partway there"
        );
    }

    #[test]
    fn keyframe_rate_uses_the_full_elapsed_interval() {
        let mut spec = HeadingSpec::hold(0.0);
        spec.keyframes.push(RotationKeyframe {
            at_fraction: 1.0,
            angle_rad: 1.0,
            max_turn_rate_rad_s: None,
            max_turn_acceleration_rad_s2: None,
        });
        for sample_times in [vec![0.0, 0.5, 1.0], vec![0.0, 0.1, 0.7, 1.0], times(101)] {
            let profile = compute_heading_profile(&sample_times, &[], &spec);
            for (&time, &angle) in sample_times.iter().zip(&profile.headings_rad) {
                assert!((angle - time).abs() < 1e-12, "t={time}, heading={angle}");
            }
        }
    }

    #[test]
    fn keyframe_deadlines_inside_one_sample_keep_their_authored_timing() {
        let mut spec = HeadingSpec::hold(0.0);
        spec.keyframes = [(0.2, 0.6), (0.6, -0.3), (1.0, 0.9)]
            .into_iter()
            .map(|(at_fraction, angle_rad)| RotationKeyframe {
                at_fraction,
                angle_rad,
                max_turn_rate_rad_s: None,
                max_turn_acceleration_rad_s2: None,
            })
            .collect();
        let profile = compute_heading_profile(&[0.0, 0.4, 0.8, 1.0], &[], &spec);
        for (actual, expected) in profile.headings_rad.iter().zip([0.0, 0.15, 0.3, 0.9]) {
            assert!((actual - expected).abs() < 1e-12, "{actual} != {expected}");
        }
    }

    #[test]
    fn capped_keyframe_deadlines_are_independent_of_the_sample_grid() {
        let grids = [times(101), vec![0.0, 0.03, 0.41, 0.69, 1.0], vec![0.0, 1.0]];
        for direction in [-1.0, 1.0] {
            for start in [0.0, 3.0, -3.0] {
                let mut spec = HeadingSpec::hold(start).with_max_angular_velocity(0.8);
                spec.keyframes = [(0.2, 1.0, 0.5), (0.6, -1.0, 2.0), (1.0, 0.3, 2.0)]
                    .into_iter()
                    .map(|(at_fraction, angle, cap)| RotationKeyframe {
                        at_fraction,
                        angle_rad: wrap_pi(start + direction * angle),
                        max_turn_rate_rad_s: Some(cap),
                        max_turn_acceleration_rad_s2: None,
                    })
                    .collect();
                for grid in &grids {
                    let profile = compute_heading_profile(grid, &[], &spec);
                    for (&time, &actual) in grid.iter().zip(&profile.headings_rad) {
                        let delta = if time <= 0.2 {
                            0.5 * time
                        } else if time <= 0.6 {
                            0.1 - 0.8 * (time - 0.2)
                        } else {
                            -0.22 + 0.8 * (time - 0.6)
                        };
                        assert!(wrap_pi(actual - start - direction * delta).abs() < 1e-12);
                    }
                }
            }
        }
    }

    #[test]
    fn tied_keyframes_keep_only_the_last_target_at_each_deadline() {
        let mut spec = HeadingSpec::hold(0.0);
        spec.keyframes = [(0.0, 0.3), (0.0, 0.6), (0.5, 1.0), (0.5, -0.4), (1.0, 0.2)]
            .into_iter()
            .map(|(at_fraction, angle_rad)| RotationKeyframe {
                at_fraction,
                angle_rad,
                max_turn_rate_rad_s: None,
                max_turn_acceleration_rad_s2: None,
            })
            .collect();
        let profile = compute_heading_profile(&[0.0, 0.25, 0.5, 0.75, 1.0], &[], &spec);
        for (actual, expected) in profile.headings_rad.iter().zip([0.6, 0.1, -0.4, -0.1, 0.2]) {
            assert!((actual - expected).abs() < 1e-12);
        }
    }

    #[test]
    fn mid_keyframe_arrives_by_fraction_then_holds() {
        let t = times(101);
        let spec = HeadingSpec {
            start_heading_rad: 0.0,
            keyframes: vec![RotationKeyframe {
                at_fraction: 0.5,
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
        let p = compute_heading_profile(&t, &[0.0; 101], &spec);
        assert!((p.headings_rad[50] - 1.0).abs() < 1e-2, "reached by 50%");
        assert!((p.headings_rad[100] - 1.0).abs() < 1e-2, "held to the end");
    }

    #[test]
    fn turn_rate_cap_too_low_arrives_late_and_warns() {
        let t = times(101); // duration 1.0s
        let spec = HeadingSpec {
            start_heading_rad: 0.0,
            keyframes: vec![RotationKeyframe {
                at_fraction: 0.1,
                angle_rad: 2.0,
                max_turn_rate_rad_s: Some(1.0),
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
        let p = compute_heading_profile(&t, &[0.0; 101], &spec);
        assert!(
            p.headings_rad[10] < 0.2,
            "still far from target at the deadline"
        );
        // the cap holds: no single step turns faster than 1.0 rad/s.
        for (tw, hw) in t.windows(2).zip(p.headings_rad.windows(2)) {
            let dt = tw[1] - tw[0];
            assert!(
                wrap_pi(hw[1] - hw[0]).abs() <= 1.0 * dt + 1e-9,
                "step within cap"
            );
        }
    }

    #[test]
    fn face_travel_steps_without_a_cap_but_ramps_with_one() {
        // the travel direction is π from the very first sample (a reversal at the
        // segment start, e.g. a stop-and-go node). Start heading is 0.
        let t = times(101); // duration 1.0 s, dt = 0.01
        let tangents = vec![std::f64::consts::PI; 101];

        // no cap (INFINITY): the reference steps straight to the tangent.
        let uncapped = HeadingSpec {
            start_heading_rad: 0.0,
            keyframes: vec![],
            face_travel: true,
            max_angular_velocity_rad_s: f64::INFINITY,
            max_angular_acceleration_rad_s2: f64::INFINITY,
            initial_angular_velocity_rad_s: 0.0,
            no_narrow_turns: false,
            planned_aims: Vec::new(),
            rotation_locks: Vec::new(),
            free_heading: false,
            module_speed: None,
        };
        let pu = compute_heading_profile(&t, &tangents, &uncapped);
        assert!(
            (pu.headings_rad[0] - std::f64::consts::PI).abs() < 1e-9,
            "uncapped face-travel jumps to the tangent on sample 0"
        );

        // Capped at 1.0 rad/s: the reference ramps, no step exceeds cap·dt, and it
        // starts from the handoff heading (cross-segment continuity).
        let capped = uncapped.clone().with_max_angular_velocity(1.0);
        let pc = compute_heading_profile(&t, &tangents, &capped);
        assert!(
            pc.headings_rad[0].abs() < 1e-9,
            "capped starts at the handoff heading"
        );
        for (tw, hw) in t.windows(2).zip(pc.headings_rad.windows(2)) {
            let dt = tw[1] - tw[0];
            assert!(
                wrap_pi(hw[1] - hw[0]).abs() <= 1.0 * dt + 1e-9,
                "capped face-travel never steps faster than the chassis omega"
            );
        }
        // Over 1.0 s at 1.0 rad/s it advances ~1.0 rad toward π (not all the way).
        assert!((pc.headings_rad[100] - 1.0).abs() < 0.05);
    }

    #[test]
    fn face_travel_with_a_short_travel_direction_slice_holds_the_last_direction() {
        let t = times(5);
        for cap in [f64::INFINITY, 1.0] {
            let spec = HeadingSpec::face_travel(0.25).with_max_angular_velocity(cap);
            let empty = compute_heading_profile(&t, &[], &spec);
            assert!(
                empty.headings_rad.iter().all(|h| (h - 0.25).abs() < 1e-12),
                "cap {cap}: {:?}",
                empty.headings_rad
            );
            let short = compute_heading_profile(&t, &[0.1, 0.2], &spec);
            assert!((short.headings_rad[1] - 0.2).abs() < 1e-12);
            assert!(
                short.headings_rad[2..]
                    .iter()
                    .all(|h| (h - 0.2).abs() < 1e-12),
                "cap {cap}: {:?}",
                short.headings_rad
            );
        }
    }

    #[test]
    fn global_omega_cap_limits_an_uncapped_keyframe() {
        // a keyframe with no per-frame turn cap would otherwise ramp at whatever rate
        // hits its deadline; the chassis omega cap must still bound it.
        let t = times(101); // 1.0 s
        let spec = HeadingSpec {
            start_heading_rad: 0.0,
            keyframes: vec![RotationKeyframe {
                at_fraction: 0.1, // wants 2.0 rad in 0.1 s = 20 rad/s, impossible
                angle_rad: 2.0,
                max_turn_rate_rad_s: None,
                max_turn_acceleration_rad_s2: None,
            }],
            face_travel: false,
            max_angular_velocity_rad_s: 2.0, // chassis can do 2 rad/s
            max_angular_acceleration_rad_s2: f64::INFINITY,
            initial_angular_velocity_rad_s: 0.0,
            no_narrow_turns: false,
            planned_aims: Vec::new(),
            rotation_locks: Vec::new(),
            free_heading: false,
            module_speed: None,
        };
        let p = compute_heading_profile(&t, &[0.0; 101], &spec);
        for (tw, hw) in t.windows(2).zip(p.headings_rad.windows(2)) {
            let dt = tw[1] - tw[0];
            assert!(
                wrap_pi(hw[1] - hw[0]).abs() <= 2.0 * dt + 1e-9,
                "keyframe rotation respects the chassis omega cap"
            );
        }
    }

    #[test]
    fn shortest_angle_wraps_the_short_way() {
        let t = times(101);
        let spec = HeadingSpec {
            start_heading_rad: 170f64.to_radians(),
            keyframes: vec![RotationKeyframe {
                at_fraction: 1.0,
                angle_rad: (-170f64).to_radians(),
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
        let p = compute_heading_profile(&t, &[0.0; 101], &spec);
        // each step turns the short way (CCW through 180°, never negative) ...
        for hw in p.headings_rad.windows(2) {
            assert!(wrap_pi(hw[1] - hw[0]) >= -1e-6, "monotonic the short way");
        }
        // ... and the total swept angle is ~20°, not ~340° the long way.
        let total: f64 = p
            .headings_rad
            .windows(2)
            .map(|hw| wrap_pi(hw[1] - hw[0]).abs())
            .sum();
        assert!(total < 30f64.to_radians(), "took the short way, ~20°");
    }

    fn facing_travel(keyframes: &[(f64, f64)], rate_rad_s: f64) -> HeadingSpec {
        let mut spec = HeadingSpec::face_travel(0.0).with_max_angular_velocity(rate_rad_s);
        spec.keyframes = keyframes
            .iter()
            .map(|&(at_fraction, angle_rad)| RotationKeyframe {
                at_fraction,
                angle_rad,
                max_turn_rate_rad_s: None,
                max_turn_acceleration_rad_s2: None,
            })
            .collect();
        spec
    }

    #[test]
    fn face_travel_follows_the_tangent_until_a_target_is_due() {
        let t = times(5);
        let tangents = vec![0.0, 0.25, 0.5, 0.75, 1.0];
        let spec = facing_travel(&[(1.0, 3.0)], f64::INFINITY);
        let p = compute_heading_profile(&t, &tangents, &spec);
        for (got, want) in p.headings_rad.iter().zip(&tangents[..4]) {
            assert!((got - want).abs() < 1e-9, "faces the path tangent");
        }
        assert!((p.headings_rad[4] - 3.0).abs() < 1e-9, "ends on the target");
        let pure = compute_heading_profile(&t, &tangents, &HeadingSpec::face_travel(0.0));
        assert_eq!(pure.headings_rad, tangents);
    }

    #[test]
    fn a_travel_facing_leg_leaves_its_travel_in_time_for_the_first_target() {
        let t: Vec<f64> = (0..=10).map(f64::from).collect();
        let travel = vec![0.0; t.len()];
        // due at 6 s, 1 rad from the travel, at 0.5 rad/s: the turn takes 2 s
        let spec = facing_travel(&[(0.6, 1.0)], 0.5);
        let asked = travel_then_targets(&t, &travel, &spec);
        let want = [0.0, 0.0, 0.0, 0.0, 0.0, 0.5, 1.0, 1.0, 1.0, 1.0, 1.0];
        for (i, (got, want)) in asked.iter().zip(want).enumerate() {
            assert!((got - want).abs() < 1e-9, "sample {i}: {got} for {want}");
        }
        // the rate-limited profile keeps to it
        let profile = compute_heading_profile(&t, &travel, &spec);
        for (i, (got, want)) in profile.headings_rad.iter().zip(want).enumerate() {
            assert!((got - want).abs() < 1e-9, "sample {i}: {got} for {want}");
        }
    }

    #[test]
    fn targets_after_the_first_are_scheduled_as_on_any_leg() {
        let t: Vec<f64> = (0..=10).map(f64::from).collect();
        let travel = vec![0.3; t.len()];
        let spec = facing_travel(&[(0.2, 1.0), (0.6, 2.0)], f64::INFINITY);
        let asked = travel_then_targets(&t, &travel, &spec);
        let want = [0.3, 0.3, 1.0, 1.25, 1.5, 1.75, 2.0, 2.0, 2.0, 2.0, 2.0];
        for (i, (got, want)) in asked.iter().zip(want).enumerate() {
            assert!((got - want).abs() < 1e-9, "sample {i}: {got} for {want}");
        }
    }

    #[test]
    fn a_target_at_fraction_zero_leaves_no_travel_facing_stretch() {
        let t = times(5);
        let travel = vec![0.4; t.len()];
        let spec = facing_travel(&[(0.0, 1.0)], f64::INFINITY);
        assert!(spec.targets_from_its_start());
        for heading in travel_then_targets(&t, &travel, &spec) {
            assert!((heading - 1.0).abs() < 1e-9, "{heading}");
        }
        assert!(!facing_travel(&[(0.5, 1.0)], 1.0).targets_from_its_start());
        assert!(!facing_travel(&[], 1.0).targets_from_its_start());
    }

    #[test]
    fn the_turn_onto_a_target_keeps_its_way_past_the_targets_opposite() {
        let t: Vec<f64> = (0..=10).map(f64::from).collect();
        // the travel direction swings across the opposite of the target
        // while the turn is under way
        let travel: Vec<f64> = (0..t.len())
            .map(|i| if i % 2 == 0 { 3.1 } else { -3.1 })
            .collect();
        let spec = facing_travel(&[(1.0, 0.0)], 0.5);
        let asked = travel_then_targets(&t, &travel, &spec);
        // the reach is under the 3.1 rad from 4 s on: 3.0, 2.5, ... 0.0
        for (i, heading) in asked.iter().enumerate().skip(4) {
            let want = 0.5 * (10 - i) as f64;
            assert!(
                (heading - want).abs() < 1e-9,
                "sample {i}: {heading} for {want}"
            );
        }
    }

    #[test]
    fn coarse_sampling_keeps_headings_physical() {
        // a coarse sampling where a sample lands exactly on the keyframe time,
        // the arrangement that can drive ω to ~1e6 rad/s. The baked headings
        // must stay physical: no single step jumps wildly, and the segment
        // still reaches its target by the keyframe fraction.
        let t = vec![0.0, 0.5, 1.0];
        let spec = HeadingSpec {
            start_heading_rad: 0.0,
            keyframes: vec![RotationKeyframe {
                at_fraction: 0.5,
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
        let p = compute_heading_profile(&t, &[0.0; 3], &spec);
        // no single step exceeds the total angle to turn (~1.0 rad) by much.
        for hw in p.headings_rad.windows(2) {
            assert!(
                wrap_pi(hw[1] - hw[0]).abs() < 1.2,
                "no heading blowup, got {:?}",
                p.headings_rad
            );
        }
        // reaches the target by the keyframe's fraction (0.5 -> index 1).
        assert!(
            (p.headings_rad[1] - 1.0).abs() < 1e-2,
            "reached target by 50%"
        );
    }

    #[test]
    fn degenerate_inputs_do_not_explode() {
        // n == 1 and zero-duration must not produce huge ω.
        let spec = HeadingSpec {
            start_heading_rad: 0.3,
            keyframes: vec![RotationKeyframe {
                at_fraction: 1.0,
                angle_rad: 2.0,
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
        let p1 = compute_heading_profile(&[0.0], &[0.0], &spec);
        assert_eq!(p1.headings_rad, vec![0.3]);

        // zero-duration: hold the start heading, no blowup.
        let p2 = compute_heading_profile(&[0.0, 0.0, 0.0], &[0.0; 3], &spec);
        assert!(p2.headings_rad.iter().all(|h| (h - 0.3).abs() < 1e-9));
    }

    #[test]
    fn two_keyframes_ramp_through_both() {
        let t = times(101);
        let spec = HeadingSpec {
            start_heading_rad: 0.0,
            keyframes: vec![
                RotationKeyframe {
                    at_fraction: 0.5,
                    angle_rad: 1.0,
                    max_turn_rate_rad_s: None,
                    max_turn_acceleration_rad_s2: None,
                },
                RotationKeyframe {
                    at_fraction: 1.0,
                    angle_rad: -1.0,
                    max_turn_rate_rad_s: None,
                    max_turn_acceleration_rad_s2: None,
                },
            ],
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
        let p = compute_heading_profile(&t, &[0.0; 101], &spec);
        assert!(
            (p.headings_rad[50] - 1.0).abs() < 5e-2,
            "reaches first kf by 50%"
        );
        assert!(
            (p.headings_rad[100] - (-1.0)).abs() < 5e-2,
            "reaches second kf by end"
        );
    }

    #[test]
    fn fraction_zero_keyframe_sets_start_state() {
        // a keyframe at fraction 0 defines sample 0's heading directly (not the
        // separate start_heading_rad), then holds it.
        let t = times(11);
        let spec = HeadingSpec {
            start_heading_rad: 0.0,
            keyframes: vec![RotationKeyframe {
                at_fraction: 0.0,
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
        let p = compute_heading_profile(&t, &[0.0; 11], &spec);
        assert!(
            (p.headings_rad[0] - 1.0).abs() < 1e-9,
            "sample 0 is the fraction-0 angle"
        );
        assert!(
            p.headings_rad.iter().all(|h| (h - 1.0).abs() < 1e-9),
            "then holds it"
        );
    }

    #[test]
    fn non_positive_turn_rate_cap_is_dropped() {
        // normalized() drops a 0 / negative cap to "no cap" so rotation neither
        // freezes (cap 0) nor reverses (cap < 0).
        let spec = HeadingSpec {
            start_heading_rad: 0.0,
            keyframes: vec![RotationKeyframe {
                at_fraction: 1.0,
                angle_rad: 1.0,
                max_turn_rate_rad_s: Some(0.0),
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
        }
        .normalized();
        assert_eq!(spec.keyframes[0].max_turn_rate_rad_s, None);
        let t = times(101);
        let p = compute_heading_profile(&t, &[0.0; 101], &spec);
        assert!(
            (p.headings_rad[100] - 1.0).abs() < 1e-2,
            "still reaches the target"
        );
    }

    #[test]
    fn non_finite_keyframe_angles_are_dropped() {
        for angle_rad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            let spec = HeadingSpec {
                start_heading_rad: 0.0,
                keyframes: vec![
                    RotationKeyframe {
                        at_fraction: 0.5,
                        angle_rad,
                        max_turn_rate_rad_s: None,
                        max_turn_acceleration_rad_s2: None,
                    },
                    RotationKeyframe {
                        at_fraction: 1.0,
                        angle_rad: 1.0,
                        max_turn_rate_rad_s: None,
                        max_turn_acceleration_rad_s2: None,
                    },
                ],
                face_travel: false,
                max_angular_velocity_rad_s: f64::INFINITY,
                max_angular_acceleration_rad_s2: f64::INFINITY,
                initial_angular_velocity_rad_s: 0.0,
                no_narrow_turns: false,
                planned_aims: Vec::new(),
                rotation_locks: Vec::new(),
                free_heading: false,
                module_speed: None,
            }
            .normalized();
            assert_eq!(spec.keyframes.len(), 1);
            assert_eq!(spec.keyframes[0].angle_rad, 1.0);
            // With the dropped keyframe gone, the turn ramps over the whole segment.
            let p = compute_heading_profile(&times(101), &[], &spec);
            assert!(
                (p.headings_rad[50] - 0.5).abs() < 1e-9,
                "{}",
                p.headings_rad[50]
            );
        }
    }

    #[test]
    fn nan_fraction_is_applied_at_the_end() {
        // A NaN fraction normalizes to 1.0 and is applied at the end.
        let spec = HeadingSpec {
            start_heading_rad: 0.0,
            keyframes: vec![RotationKeyframe {
                at_fraction: f64::NAN,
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
        }
        .normalized();
        assert_eq!(spec.keyframes[0].at_fraction, 1.0);
        let t = times(101);
        let p = compute_heading_profile(&t, &[0.0; 101], &spec);
        assert!(
            (p.headings_rad[100] - 1.0).abs() < 1e-2,
            "reached by the end"
        );
    }

    #[test]
    fn mirrored_hold_flips_start_heading_and_keeps_no_keyframes() {
        let center = Point2d::new(4.0, 3.0);
        let spec = HeadingSpec::hold(0.0);
        let mirrored = spec.mirrored(center);
        assert_relative_eq!(mirrored.start_heading_rad, wrap_pi(std::f64::consts::PI));
        assert!(mirrored.keyframes.is_empty());
    }

    #[test]
    fn mirrored_flips_each_keyframe_angle_and_preserves_other_fields() {
        use std::f64::consts::PI;
        let center = Point2d::new(4.0, 3.0);
        let spec = HeadingSpec {
            start_heading_rad: PI / 4.0,
            keyframes: vec![
                RotationKeyframe {
                    at_fraction: 0.25,
                    angle_rad: 0.0,
                    max_turn_rate_rad_s: Some(2.0),
                    max_turn_acceleration_rad_s2: None,
                },
                RotationKeyframe {
                    at_fraction: 0.75,
                    angle_rad: PI / 2.0,
                    max_turn_rate_rad_s: None,
                    max_turn_acceleration_rad_s2: None,
                },
            ],
            face_travel: false,
            max_angular_velocity_rad_s: 3.5,
            max_angular_acceleration_rad_s2: f64::INFINITY,
            initial_angular_velocity_rad_s: 0.0,
            no_narrow_turns: false,
            planned_aims: Vec::new(),
            rotation_locks: Vec::new(),
            free_heading: false,
            module_speed: None,
        };
        let mirrored = spec.mirrored(center);

        assert_relative_eq!(mirrored.start_heading_rad, wrap_pi(PI / 4.0 + PI));
        assert_eq!(mirrored.keyframes.len(), 2);
        // Order preserved.
        assert_relative_eq!(mirrored.keyframes[0].at_fraction, 0.25);
        assert_relative_eq!(mirrored.keyframes[0].angle_rad, wrap_pi(PI));
        assert_eq!(mirrored.keyframes[0].max_turn_rate_rad_s, Some(2.0));
        assert_relative_eq!(mirrored.keyframes[1].at_fraction, 0.75);
        assert_relative_eq!(mirrored.keyframes[1].angle_rad, wrap_pi(PI / 2.0 + PI));
        assert_eq!(mirrored.keyframes[1].max_turn_rate_rad_s, None);
        // face_travel and max_angular_velocity_rad_s preserved unchanged.
        assert_eq!(mirrored.face_travel, spec.face_travel);
        assert_relative_eq!(
            mirrored.max_angular_velocity_rad_s,
            spec.max_angular_velocity_rad_s
        );
    }

    #[test]
    fn mirrored_double_mirror_is_identity() {
        use std::f64::consts::PI;
        let center = Point2d::new(4.0, 3.0);
        let spec = HeadingSpec {
            start_heading_rad: PI / 3.0,
            keyframes: vec![RotationKeyframe {
                at_fraction: 0.5,
                angle_rad: -PI / 6.0,
                max_turn_rate_rad_s: Some(1.5),
                max_turn_acceleration_rad_s2: None,
            }],
            face_travel: true,
            max_angular_velocity_rad_s: 4.0,
            max_angular_acceleration_rad_s2: f64::INFINITY,
            initial_angular_velocity_rad_s: 0.0,
            no_narrow_turns: false,
            planned_aims: Vec::new(),
            rotation_locks: Vec::new(),
            free_heading: false,
            module_speed: None,
        };
        let twice = spec.mirrored(center).mirrored(center);

        assert_relative_eq!(
            twice.start_heading_rad,
            spec.start_heading_rad,
            epsilon = 1e-9
        );
        assert_eq!(twice.keyframes.len(), spec.keyframes.len());
        assert_relative_eq!(
            twice.keyframes[0].angle_rad,
            spec.keyframes[0].angle_rad,
            epsilon = 1e-9
        );
        assert_eq!(
            twice.keyframes[0].at_fraction,
            spec.keyframes[0].at_fraction
        );
        assert_eq!(
            twice.keyframes[0].max_turn_rate_rad_s,
            spec.keyframes[0].max_turn_rate_rad_s
        );
        assert_eq!(twice.face_travel, spec.face_travel);
        assert_relative_eq!(
            twice.max_angular_velocity_rad_s,
            spec.max_angular_velocity_rad_s
        );
    }

    #[test]
    fn mirrored_for_mirror_symmetry_reflects_headings() {
        // on a symmetry = "mirror" pack the heading transform is θ' = π − θ
        // (reflection across the vertical center line), not the rotational
        // θ + π.
        use std::f64::consts::PI;
        let center = Point2d::new(8.0, 4.0);
        let spec = HeadingSpec {
            start_heading_rad: 0.3,
            keyframes: vec![RotationKeyframe {
                at_fraction: 0.5,
                angle_rad: -PI / 6.0,
                max_turn_rate_rad_s: Some(1.5),
                max_turn_acceleration_rad_s2: None,
            }],
            face_travel: false,
            max_angular_velocity_rad_s: 4.0,
            max_angular_acceleration_rad_s2: f64::INFINITY,
            initial_angular_velocity_rad_s: 0.0,
            no_narrow_turns: false,
            planned_aims: Vec::new(),
            rotation_locks: Vec::new(),
            free_heading: false,
            module_speed: None,
        };
        let m = spec.mirrored_for(center, SymmetryKind::Mirror);
        assert_relative_eq!(m.start_heading_rad, wrap_pi(PI - 0.3));
        assert_relative_eq!(m.keyframes[0].angle_rad, wrap_pi(PI + PI / 6.0));
        assert_eq!(m.keyframes[0].at_fraction, 0.5);
        assert_eq!(m.keyframes[0].max_turn_rate_rad_s, Some(1.5));
        // a reflection is an involution: applying it twice is identity.
        let twice = m.mirrored_for(center, SymmetryKind::Mirror);
        assert_relative_eq!(twice.start_heading_rad, 0.3, epsilon = 1e-9);
        assert_relative_eq!(twice.keyframes[0].angle_rad, -PI / 6.0, epsilon = 1e-9);
        // rotational via mirrored_for matches mirrored() exactly.
        let rot_a = spec.mirrored(center);
        let rot_b = spec.mirrored_for(center, SymmetryKind::Rotational);
        assert_relative_eq!(rot_a.start_heading_rad, rot_b.start_heading_rad);
        assert_relative_eq!(rot_a.keyframes[0].angle_rad, rot_b.keyframes[0].angle_rad);
    }

    #[test]
    fn a_capped_final_keyframe_keeps_turning_past_its_deadline() {
        // a turn-rate cap too low to reach the target by its fraction leaves
        // the heading short there, and the turn goes on at the cap.
        let t = times(101);
        let spec = HeadingSpec {
            start_heading_rad: 0.0,
            keyframes: vec![RotationKeyframe {
                at_fraction: 0.2,
                angle_rad: 3.0,
                max_turn_rate_rad_s: Some(0.1),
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
        let p = compute_heading_profile(&t, &[0.0; 101], &spec);
        assert!(
            p.headings_rad[20] < 3.0,
            "short of the target at its fraction"
        );
        assert!(
            p.headings_rad[100] > p.headings_rad[20],
            "the turn continues after the fraction"
        );
        for pair in p.headings_rad.windows(2) {
            assert!(pair[1] - pair[0] <= 0.1 * (t[1] - t[0]) + 1e-12);
        }
    }

    #[test]
    fn infinite_max_angular_velocity_round_trips_through_json() {
        // The holonomic-unset default leaves this field at INFINITY, which
        // serde_json would otherwise encode as null.
        let spec = HeadingSpec::hold(0.5);
        assert_eq!(spec.max_angular_velocity_rad_s, f64::INFINITY);

        let json = serde_json::to_string(&spec).expect("HeadingSpec must serialize");
        assert!(
            json.contains("\"inf\""),
            "infinity must serialize as the \"inf\" sentinel, not null: {json}"
        );
        let round_tripped: HeadingSpec =
            serde_json::from_str(&json).expect("HeadingSpec must deserialize");
        assert_eq!(round_tripped.max_angular_velocity_rad_s, f64::INFINITY);
        assert_eq!(round_tripped.start_heading_rad, 0.5);
    }

    #[test]
    fn negative_infinity_and_nan_sentinels_round_trip_and_unknown_ones_fail() {
        let mut spec = HeadingSpec::hold(0.0);
        spec.max_angular_velocity_rad_s = f64::NEG_INFINITY;
        let json = serde_json::to_string(&spec).unwrap();
        assert!(json.contains("\"-inf\""), "{json}");
        let back: HeadingSpec = serde_json::from_str(&json).unwrap();
        assert_eq!(back.max_angular_velocity_rad_s, f64::NEG_INFINITY);

        spec.max_angular_velocity_rad_s = f64::NAN;
        let json = serde_json::to_string(&spec).unwrap();
        assert!(json.contains("\"nan\""), "{json}");
        let back: HeadingSpec = serde_json::from_str(&json).unwrap();
        assert!(back.max_angular_velocity_rad_s.is_nan());

        let bogus = json.replace("\"nan\"", "\"bogus\"");
        let error = serde_json::from_str::<HeadingSpec>(&bogus)
            .unwrap_err()
            .to_string();
        assert!(error.contains("invalid float sentinel 'bogus'"), "{error}");
    }

    #[test]
    fn finite_max_angular_velocity_round_trips_as_a_plain_number() {
        let spec = HeadingSpec::hold(0.0).with_max_angular_velocity(3.5);
        let json = serde_json::to_string(&spec).expect("HeadingSpec must serialize");
        assert!(
            json.contains("3.5"),
            "a finite value should serialize as a plain JSON number: {json}"
        );
        let round_tripped: HeadingSpec =
            serde_json::from_str(&json).expect("HeadingSpec must deserialize");
        assert_eq!(round_tripped.max_angular_velocity_rad_s, 3.5);
    }
}

#[cfg(test)]
mod excursion_identity_tests {
    use super::angular_profile::AngularProfile;
    #[test]
    fn extrema_cache_keeps_retimed_interval_bits() {
        for velocities in [[0.0, 0.0], [4.0, -3.0], [-5.0, 2.0]] {
            let mut profile = AngularProfile::single_span_for_tests(0.2, 1.3, 0.7, 2.1, velocities);
            for _ in 0..3 {
                let times: Vec<_> = (0..24)
                    .map(|i| i as f64 * 0.13)
                    .chain([
                        0.2,
                        1.5,
                        f64::from_bits(1.5f64.to_bits() - 1),
                        f64::from_bits(1.5f64.to_bits() + 1),
                        f64::NEG_INFINITY,
                        f64::INFINITY,
                        f64::NAN,
                    ])
                    .collect();
                for &start in &times {
                    for &end in &times {
                        let actual = profile.excursion(start, end);
                        let expected = profile.excursion_uncached(start, end);
                        assert_eq!(
                            [actual.0.to_bits(), actual.1.to_bits(), actual.2.to_bits()],
                            [
                                expected.0.to_bits(),
                                expected.1.to_bits(),
                                expected.2.to_bits()
                            ]
                        );
                    }
                }
                profile.slow_down(0.0, 1.4);
                profile.prepend(-0.2, 0.0, 3.0);
            }
        }
    }

    /// A turn put before a profile opens at the rate it is entered with,
    /// ends at rest where the profile starts, and keeps to the caps.
    #[test]
    fn a_prepended_turn_opens_at_the_rate_it_is_entered_with() {
        let (rate_cap, acceleration_cap) = (3.0, 6.0);
        for start_rate in [-2.5, -0.4, 0.4, 2.5] {
            for start_angle in [-0.3, 0.0, 0.3] {
                let mut profile =
                    AngularProfile::single_span_for_tests(0.0, 0.5, 0.0, 0.0, [0.0, 0.0]);
                profile.acceleration_cap = acceleration_cap;
                let duration = profile.prepend(start_angle, start_rate, rate_cap);
                let case = format!("{start_angle} at {start_rate}");
                assert!(duration >= start_rate.abs() / acceleration_cap, "{case}");
                let rate = |time: f64| profile.at(time).1;
                let angle = |time: f64| profile.at(time).0;
                assert!((angle(0.0) - start_angle).abs() < 1e-9, "{case}");
                assert!((rate(0.0) - start_rate).abs() < 1e-9, "{case}");
                assert!(super::wrap_pi(angle(duration)).abs() < 1e-9, "{case}");
                let step = duration / 400.0;
                for i in 0..400 {
                    let time = f64::from(i) * step;
                    assert!(rate(time).abs() <= rate_cap + 1e-6, "{case}");
                    let next = if i == 399 { 0.0 } else { rate(time + step) };
                    let change = (next - rate(time)).abs() / step;
                    assert!(change <= acceleration_cap * 1.02, "{case}: {change}");
                }
            }
        }
    }
}
