//! Distance-domain aim geometry on the translation profile's original grid.

use super::{MecanumLimits, MecanumPass, SpatialSample, TrajectoryConstraints};
use crate::field::{wrap_pi, Point2d};
use crate::portable_math::PortableMath;
use crate::rotation::{HeadingSpec, PlannedAim};
use crate::spline::{Sampling, Spline, Vector2d};

#[cfg(test)]
thread_local! { static MOTION_BOUND_INTERVALS: std::cell::Cell<usize> = const { std::cell::Cell::new(0) }; }

#[derive(Debug, Clone, PartialEq)]
pub(crate) struct ClockPoint {
    pub time: f64,
    pub arc: f64,
    pub speed: f64,
    pub position: Point2d,
    pub unit: Vector2d,
    pub second: Vector2d,
}

#[derive(Debug, Clone, PartialEq)]
struct Event {
    start: f64,
    length: f64,
    aim: Option<PlannedAim>,
    frozen: Option<f64>,
    correction: [f64; 2],
    cap: f64,
}

#[derive(Debug, Clone, PartialEq)]
pub(crate) struct DistanceHeading {
    pub clock: Vec<ClockPoint>,
    events: Vec<Event>,
    bounds: Vec<(f64, f64)>,
    base: HeadingSpec,
    pub head_angle: f64,
    pub head_cap: f64,
}

fn polynomial(coefficients: &[f64], x: f64) -> f64 {
    coefficients
        .iter()
        .rev()
        .fold(0.0, |value, coefficient| value * x + coefficient)
}

impl Event {
    fn coefficients(&self, x: f64) -> [f64; 6] {
        let [a, b] = self.correction;
        if x <= 0.5 {
            [a, b, -2.0 * a - 2.0 * b, b, 0.0, 0.0]
        } else {
            [2.0 * a, b - 4.0 * a, 2.0 * a - 2.0 * b, b, 0.0, 0.0]
        }
    }

    fn correction(&self, arc: f64) -> [f64; 3] {
        if self.length <= 0.0 || arc >= self.start + self.length {
            return [0.0; 3];
        }
        let x = ((arc - self.start) / self.length).clamp(0.0, 1.0);
        let c = self.coefficients(x);
        [
            polynomial(&c, x),
            polynomial(&[c[1], 2.0 * c[2], 3.0 * c[3], 4.0 * c[4], 5.0 * c[5]], x) / self.length,
            polynomial(&[2.0 * c[2], 6.0 * c[3], 12.0 * c[4], 20.0 * c[5]], x)
                / self.length.powi(2),
        ]
    }
}

impl DistanceHeading {
    pub(super) fn new(
        spline: &Spline,
        samples_per_segment: Sampling,
        samples: &[SpatialSample],
        spec: &HeadingSpec,
        constraints: TrajectoryConstraints,
        ceilings: &[f64],
    ) -> Self {
        // each sample's spline parameter. A uniform grid's is its index over
        // the samples a segment takes; a spaced one's is its segment plus its
        // share of that segment's samples, and the spline's end for the last.
        let parameters: Vec<f64> = match samples_per_segment {
            Sampling::Uniform(per_segment) => (0..samples.len())
                .map(|index| index as f64 / per_segment.max(2) as f64)
                .collect(),
            Sampling::Spaced => spline
                .segments()
                .iter()
                .enumerate()
                .flat_map(|(segment, _)| {
                    let count = samples_per_segment.count_in(spline, segment);
                    (0..count).map(move |i| segment as f64 + i as f64 / count as f64)
                })
                .chain(std::iter::once(spline.segment_count() as f64))
                .collect(),
        };
        let clock: Vec<_> = samples
            .iter()
            .enumerate()
            .map(|(index, sample)| {
                let second = spline.second_derivative_at(
                    parameters
                        .get(index)
                        .copied()
                        .unwrap_or(spline.segment_count() as f64),
                );
                let projection = second.dx_m * sample.unit.dx_m + second.dy_m * sample.unit.dy_m;
                let second = if sample.length > 1e-9 {
                    Vector2d::new(
                        (second.dx_m - sample.unit.dx_m * projection) / sample.length.powi(2),
                        (second.dy_m - sample.unit.dy_m * projection) / sample.length.powi(2),
                    )
                } else {
                    Vector2d::new(0.0, 0.0)
                };
                ClockPoint {
                    time: 0.0,
                    arc: sample.arc_length_m,
                    speed: 0.0,
                    position: sample.position,
                    unit: sample.unit,
                    second,
                }
            })
            .collect();
        let total = samples.last().map_or(0.0, |sample| sample.arc_length_m);
        let mut model = Self {
            clock,
            events: Vec::new(),
            bounds: Vec::new(),
            base: spec.clone(),
            head_angle: spec.start_heading_rad,
            head_cap: spec.max_angular_velocity_rad_s,
        };
        let mut boundaries = vec![0.0];
        for aim in &spec.planned_aims {
            boundaries.push(aim.from_fraction * total);
            if let Some(until) = aim.until_fraction {
                boundaries.push(until * total);
            }
        }
        let holds: Vec<_> = spec
            .planned_aims
            .iter()
            .map(|aim| model.point_holds(aim))
            .collect();
        for spans in &holds {
            for &(from, to, _) in spans {
                boundaries.push(from);
                if to < total {
                    boundaries.push(to);
                }
            }
        }
        boundaries.sort_by(f64::total_cmp);
        boundaries.dedup();
        let mut selected = None;
        let mut outgoing = None;
        for start in boundaries {
            let active = spec
                .planned_aims
                .iter()
                .enumerate()
                .filter(|(_, aim)| {
                    aim.from_fraction * total <= start
                        && aim.until_fraction.map_or(true, |end| start < end * total)
                })
                .max_by(|(a, left), (b, right)| {
                    left.from_fraction
                        .total_cmp(&right.from_fraction)
                        .then(a.cmp(b))
                })
                .map(|(index, _)| index);
            let frozen = active.and_then(|index| {
                holds[index]
                    .iter()
                    .find(|&&(from, to, _)| start >= from && (start < to || to == total))
                    .map(|&(_, _, angle)| angle)
            });
            if active == selected
                && start > 0.0
                && model
                    .events
                    .last()
                    .is_some_and(|event| event.frozen == frozen)
            {
                continue;
            }
            let mut before = model.spatial(start);
            if start == 0.0 && constraints.start_velocity_mps > 1e-9 {
                before[1] = spec.initial_angular_velocity_rad_s / constraints.start_velocity_mps;
            }
            let aim = active.map(|index| spec.planned_aims[index].clone());
            let incoming = aim.as_ref().and_then(|aim| aim.turn_rate_rad_s);
            let cap = incoming
                .or(outgoing)
                .unwrap_or(f64::INFINITY)
                .min(spec.max_angular_velocity_rad_s);
            outgoing = incoming;
            let mut event = Event {
                start,
                length: 0.0,
                aim,
                frozen,
                correction: [0.0; 2],
                cap,
            };
            let target = model.target(&event, start);
            if start == 0.0 && constraints.start_velocity_mps <= 1e-9 {
                model.head_angle = target[0];
                model.head_cap = cap.min(model.keyframe_cap(start, start));
            } else {
                let delta = wrap_pi(before[0] - target[0]);
                let duration = (2.0 * delta.abs() / cap)
                    .max((4.0 * delta.abs() / spec.max_angular_acceleration_rad_s2).sqrt());
                let node = samples
                    .partition_point(|sample| sample.arc_length_m < start)
                    .min(samples.len() - 1);
                let nominal = if start == 0.0 && constraints.start_velocity_mps > 0.0 {
                    constraints.start_velocity_mps
                } else {
                    ceilings[node].min(constraints.max_velocity_mps * 0.5)
                };
                // The slope correction adds at most 4*|delta_slope|/length to theta''.
                let rate_distance = 4.0 * (before[1] - target[1]).abs() * nominal.powi(2)
                    / spec.max_angular_acceleration_rad_s2;
                let length = (duration * nominal).max(rate_distance).max(1e-6);
                let a = delta;
                let b = (before[1] - target[1]) * length;
                event.length = length;
                event.correction = [a, b];
            }
            model.events.push(event);
            selected = active;
        }
        model.bounds = model
            .clock
            .windows(2)
            .map(|pair| model.bounds(pair[0].arc, pair[1].arc))
            .collect();
        model
    }

    fn coefficients(&self, arc: f64) -> ([[f64; 6]; 2], f64, f64) {
        let index = self
            .clock
            .partition_point(|point| point.arc <= arc)
            .saturating_sub(1)
            .min(self.clock.len().saturating_sub(2));
        let a = &self.clock[index];
        let b = &self.clock[index + 1];
        let ds = (b.arc - a.arc).max(1e-12);
        let axis = |p: f64, q: f64, u: f64, v: f64, a: f64, b: f64| {
            let delta = q - p;
            let u = u * ds;
            let v = v * ds;
            let a = a * ds * ds;
            let b = b * ds * ds;
            [
                p,
                u / ds,
                a / (2.0 * ds * ds),
                (10.0 * delta - 6.0 * u - 4.0 * v - 1.5 * a + 0.5 * b) / ds.powi(3),
                (-15.0 * delta + 8.0 * u + 7.0 * v + 1.5 * a - b) / ds.powi(4),
                (6.0 * delta - 3.0 * u - 3.0 * v - 0.5 * a + 0.5 * b) / ds.powi(5),
            ]
        };
        (
            [
                axis(
                    a.position.x_m,
                    b.position.x_m,
                    a.unit.dx_m,
                    b.unit.dx_m,
                    a.second.dx_m,
                    b.second.dx_m,
                ),
                axis(
                    a.position.y_m,
                    b.position.y_m,
                    a.unit.dy_m,
                    b.unit.dy_m,
                    a.second.dy_m,
                    b.second.dy_m,
                ),
            ],
            a.arc,
            ds,
        )
    }

    fn geometry(&self, arc: f64) -> (Point2d, Vector2d, Vector2d) {
        let (c, start, length) = self.coefficients(arc);
        let x = (arc - start).clamp(0.0, length);
        let axis = |c: [f64; 6]| {
            [
                polynomial(&c, x),
                polynomial(&[c[1], 2.0 * c[2], 3.0 * c[3], 4.0 * c[4], 5.0 * c[5]], x),
                polynomial(&[2.0 * c[2], 6.0 * c[3], 12.0 * c[4], 20.0 * c[5]], x),
            ]
        };
        let a = axis(c[0]);
        let b = axis(c[1]);
        (
            Point2d::new(a[0], b[0]),
            Vector2d::new(a[1], b[1]),
            Vector2d::new(a[2], b[2]),
        )
    }

    fn point_holds(&self, aim: &PlannedAim) -> Vec<(f64, f64, f64)> {
        let Some(point) = aim.point else {
            return Vec::new();
        };
        let radius = aim.freeze_radius_m.max(1e-8);
        let total = self.clock.last().unwrap().arc;
        let from = aim.from_fraction * total;
        let until = aim.until_fraction.unwrap_or(1.0) * total;
        let mut spans = Vec::new();
        let mut held = None;
        for pair in self.clock.windows(2) {
            let low = pair[0].arc.max(from);
            let high = pair[1].arc.min(until);
            if high <= low {
                continue;
            }
            let (c, start, _) = self.coefficients(low);
            let x = Interval::constant(point.x_m)
                - polynomial_interval(&c[0], low - start, high - start);
            let y = Interval::constant(point.y_m)
                - polynomial_interval(&c[1], low - start, high - start);
            let near = x.minimum_abs().hypot_p(y.minimum_abs()) <= radius;
            match (near, held) {
                (true, None) => {
                    let position = self.geometry(low).0;
                    let dx = point.x_m - position.x_m;
                    let dy = point.y_m - position.y_m;
                    let angle = if dx.hypot_p(dy) > radius {
                        dy.atan2_p(dx)
                    } else if let Some(previous) = self.clock.iter().rev().find(|sample| {
                        sample.arc < low
                            && (point.x_m - sample.position.x_m)
                                .hypot_p(point.y_m - sample.position.y_m)
                                > radius
                    }) {
                        (point.y_m - previous.position.y_m)
                            .atan2_p(point.x_m - previous.position.x_m)
                    } else {
                        self.base.start_heading_rad
                    };
                    held = Some((low, angle));
                }
                (false, Some((begin, angle))) => {
                    spans.push((begin, low, angle));
                    held = None;
                }
                _ => {}
            }
        }
        if let Some((begin, angle)) = held {
            spans.push((begin, total, angle));
        }
        spans
    }

    fn target(&self, event: &Event, arc: f64) -> [f64; 3] {
        if let Some(angle) = event.frozen {
            return [angle, 0.0, 0.0];
        }
        if let Some(aim) = &event.aim {
            if let Some(point) = aim.point {
                let (position, unit, second) = self.geometry(arc);
                let dx = point.x_m - position.x_m;
                let dy = point.y_m - position.y_m;
                let squared = dx * dx + dy * dy;
                if squared <= 1e-16 {
                    return [self.base.start_heading_rad, 0.0, 0.0];
                }
                let cross = dy * unit.dx_m - dx * unit.dy_m;
                return [
                    dy.atan2_p(dx),
                    cross / squared,
                    (dy * second.dx_m - dx * second.dy_m) / squared
                        + 2.0 * cross * (dx * unit.dx_m + dy * unit.dy_m) / (squared * squared),
                ];
            }
            return [aim.angle_rad, 0.0, 0.0];
        }
        let total = self.clock.last().map_or(0.0, |point| point.arc);
        let fraction = if total > 0.0 { arc / total } else { 0.0 };
        let mut previous = (0.0, self.base.start_heading_rad);
        for key in &self.base.keyframes {
            if fraction <= key.at_fraction {
                let length = (key.at_fraction - previous.0) * total;
                if length <= 0.0 {
                    return [key.angle_rad, 0.0, 0.0];
                }
                let x = ((arc - previous.0 * total) / length).clamp(0.0, 1.0);
                let delta = wrap_pi(key.angle_rad - previous.1);
                return [
                    previous.1 + delta * x * x * (3.0 - 2.0 * x),
                    delta * 6.0 * x * (1.0 - x) / length,
                    delta * (6.0 - 12.0 * x) / length.powi(2),
                ];
            }
            previous = (key.at_fraction, key.angle_rad);
        }
        [previous.1, 0.0, 0.0]
    }

    pub(super) fn spatial(&self, arc: f64) -> [f64; 3] {
        let index = self.events.partition_point(|event| event.start <= arc);
        let Some(event) = index.checked_sub(1).map(|index| &self.events[index]) else {
            return [self.base.start_heading_rad, 0.0, 0.0];
        };
        let target = self.target(event, arc);
        let correction = event.correction(arc);
        [
            wrap_pi(target[0] + correction[0]),
            target[1] + correction[1],
            target[2] + correction[2],
        ]
    }

    pub(crate) fn position_and_arc(&self, time: f64) -> (Point2d, f64) {
        let time = if time.is_nan() {
            self.start_time()
        } else {
            time
        };
        let arc = self.arc_speed_acceleration(time).0;
        (self.geometry(arc).0, arc)
    }

    pub(crate) fn time_at_fraction(&self, fraction: f64) -> f64 {
        if fraction <= 0.0 {
            return 0.0;
        }
        let arc = fraction * self.clock.last().unwrap().arc;
        let index = self
            .clock
            .partition_point(|point| point.arc <= arc)
            .saturating_sub(1)
            .min(self.clock.len() - 2);
        let a = &self.clock[index];
        let b = &self.clock[index + 1];
        let acceleration = (b.speed - a.speed) / (b.time - a.time);
        let squared = a.speed * a.speed + 2.0 * acceleration * (arc - a.arc);
        let sum = a.speed + squared.max(0.0).sqrt();
        a.time
            + if sum > 0.0 {
                2.0 * (arc - a.arc) / sum
            } else {
                0.0
            }
    }

    pub(crate) fn start_time(&self) -> f64 {
        self.clock[0].time
    }
    pub(crate) fn end_time(&self) -> f64 {
        self.clock.last().unwrap().time
    }
    pub(crate) fn at(&self, time: f64) -> (f64, f64) {
        let index = self
            .clock
            .partition_point(|point| point.time <= time)
            .saturating_sub(1)
            .min(self.clock.len() - 2);
        let a = &self.clock[index];
        let b = &self.clock[index + 1];
        let duration = b.time - a.time;
        let dt = (time - a.time).clamp(0.0, duration.max(0.0));
        let acceleration = if duration > 0.0 {
            (b.speed - a.speed) / duration
        } else {
            0.0
        };
        let arc = a.arc + a.speed * dt + 0.5 * acceleration * dt * dt;
        let heading = self.spatial(arc);
        (heading[0], heading[1] * (a.speed + acceleration * dt))
    }

    fn arc_speed_acceleration(&self, time: f64) -> (f64, f64, f64) {
        let index = self
            .clock
            .partition_point(|point| point.time <= time)
            .saturating_sub(1)
            .min(self.clock.len() - 2);
        let a = &self.clock[index];
        let b = &self.clock[index + 1];
        let duration = b.time - a.time;
        let dt = (time - a.time).clamp(0.0, duration.max(0.0));
        let acceleration = if duration > 0.0 {
            (b.speed - a.speed) / duration
        } else {
            0.0
        };
        (
            a.arc + a.speed * dt + 0.5 * acceleration * dt * dt,
            a.speed + acceleration * dt,
            acceleration,
        )
    }

    pub(crate) fn certificate(&self, start: f64, end: f64) -> (f64, f64, f64, f64) {
        let index = self
            .clock
            .partition_point(|point| point.time <= start)
            .saturating_sub(1)
            .min(self.clock.len() - 2);
        let (from, v0, a) = self.arc_speed_acceleration(start);
        let (to, v1, _) = self.arc_speed_acceleration(end);
        let (prime, second) = self.bounds[index];
        let speed = v0.abs().max(v1.abs());
        (
            self.at(start).0,
            prime * (to - from).abs(),
            prime * speed,
            second * speed * speed + prime * a.abs(),
        )
    }

    pub(crate) fn acceleration_over(&self, start: f64, end: f64) -> f64 {
        let (from, v0, a) = self.arc_speed_acceleration(start);
        let (to, v1, _) = self.arc_speed_acceleration(end);
        let index = self
            .clock
            .partition_point(|point| point.time <= start)
            .saturating_sub(1)
            .min(self.clock.len() - 2);
        let (prime, second) = self.bounds[index];
        let _ = (from, to);
        second * v0.abs().max(v1.abs()).powi(2) + prime * a.abs()
    }

    fn bounds(&self, from: f64, to: f64) -> (f64, f64) {
        let mut bound = (0.0_f64, 0.0_f64);
        for (index, event) in self.events.iter().enumerate() {
            let low = from.max(event.start);
            let high = to.min(
                self.events
                    .get(index + 1)
                    .map_or(f64::INFINITY, |next| next.start),
            );
            if high < low {
                continue;
            }
            let mut prime = 0.0;
            let mut second = 0.0;
            if let Some(point) = event
                .aim
                .as_ref()
                .and_then(|aim| aim.point)
                .filter(|_| event.frozen.is_none())
            {
                let (c, start, _) = self.coefficients(low);
                let a = low - start;
                let b = high - start;
                let x = Interval::constant(point.x_m) - polynomial_interval(&c[0], a, b);
                let y = Interval::constant(point.y_m) - polynomial_interval(&c[1], a, b);
                let derivative = |c: [f64; 6]| {
                    polynomial_interval(
                        &[c[1], 2.0 * c[2], 3.0 * c[3], 4.0 * c[4], 5.0 * c[5]],
                        a,
                        b,
                    )
                };
                let curvature = |c: [f64; 6]| {
                    polynomial_interval(&[2.0 * c[2], 6.0 * c[3], 12.0 * c[4], 20.0 * c[5]], a, b)
                };
                let dx = derivative(c[0]);
                let dy = derivative(c[1]);
                let cross = y * dx - x * dy;
                let cross_second = y * curvature(c[0]) - x * curvature(c[1]);
                let squared = x.minimum_abs().powi(2) + y.minimum_abs().powi(2);
                let squared = squared.max(
                    event
                        .aim
                        .as_ref()
                        .unwrap()
                        .freeze_radius_m
                        .max(1e-8)
                        .powi(2),
                );
                prime = cross.maximum_abs() / squared;
                second = cross_second.maximum_abs() / squared
                    + 2.0 * cross.maximum_abs() * (x * dx + y * dy).maximum_abs()
                        / (squared * squared);
            } else if event.aim.is_none() {
                let total = self.clock.last().unwrap().arc;
                let mut previous = (0.0, self.base.start_heading_rad);
                for key in &self.base.keyframes {
                    let length = (key.at_fraction - previous.0) * total;
                    if length > 0.0 && low <= key.at_fraction * total && high >= previous.0 * total
                    {
                        let delta = wrap_pi(key.angle_rad - previous.1).abs();
                        prime = prime.max(1.5 * delta / length);
                        second = second.max(6.0 * delta / length.powi(2));
                    }
                    previous = (key.at_fraction, key.angle_rad);
                }
            }
            if event.length > 0.0 && low < event.start + event.length {
                let a = ((low - event.start) / event.length).clamp(0.0, 1.0);
                let b = ((high - event.start) / event.length).clamp(0.0, 1.0);
                let mut first = 0.0_f64;
                let mut second_bound = 0.0_f64;
                for (low, high) in [(a, b.min(0.5)), (a.max(0.5), b)] {
                    if high < low {
                        continue;
                    }
                    let c = event.coefficients((low + high) * 0.5);
                    first = first.max(
                        polynomial_bound(&[c[1], 2.0 * c[2], 3.0 * c[3]], low, high) / event.length,
                    );
                    second_bound = second_bound.max(
                        polynomial_bound(&[2.0 * c[2], 6.0 * c[3]], low, high)
                            / event.length.powi(2),
                    );
                }
                prime += first;
                second += second_bound;
            }
            bound.0 = bound.0.max(prime);
            bound.1 = bound.1.max(second);
        }
        bound
    }

    pub(super) fn final_target(&self) -> (f64, f64) {
        let last = self.clock.last().unwrap().arc;
        self.events.last().map_or(
            (
                self.base.start_heading_rad,
                self.base.max_angular_velocity_rad_s,
            ),
            |event| {
                (
                    self.target(event, last)[0],
                    event.cap.min(self.keyframe_cap(last, last)),
                )
            },
        )
    }

    pub(crate) fn held_bytes(&self) -> usize {
        std::mem::size_of::<Self>()
            + self.clock.capacity() * std::mem::size_of::<ClockPoint>()
            + self.events.capacity() * std::mem::size_of::<Event>()
            + self.bounds.capacity() * std::mem::size_of::<(f64, f64)>()
            + self.base.keyframes.capacity()
                * std::mem::size_of::<crate::rotation::RotationKeyframe>()
            + self.base.planned_aims.capacity() * std::mem::size_of::<PlannedAim>()
    }

    fn clock_range(&self, start: f64, end: f64) -> std::ops::Range<usize> {
        let first = self
            .clock
            .partition_point(|point| point.time <= start)
            .saturating_sub(1)
            .min(self.bounds.len());
        let last = self
            .clock
            .partition_point(|point| point.time < end)
            .min(self.bounds.len());
        first..last.max(first)
    }

    pub(crate) fn motion_bound(&self, start: f64, end: f64) -> f64 {
        self.clock_range(start, end)
            .map(|index| {
                #[cfg(test)]
                MOTION_BOUND_INTERVALS.with(|count| count.set(count.get() + 1));
                let from = start.max(self.clock[index].time);
                let to = end.min(self.clock[index + 1].time);
                if to <= from {
                    return 0.0;
                }
                self.bounds[index].0
                    * (self.arc_speed_acceleration(to).0 - self.arc_speed_acceleration(from).0)
                        .abs()
            })
            .sum()
    }

    fn keyframe_cap(&self, start: f64, end: f64) -> f64 {
        let total = self.clock.last().unwrap().arc;
        let mut previous = 0.0;
        let mut cap = self.base.max_angular_velocity_rad_s;
        for key in &self.base.keyframes {
            let next = key.at_fraction * total;
            if end >= previous && start <= next {
                if let Some(rate) = key.max_turn_rate_rad_s.filter(|rate| *rate > 0.0) {
                    cap = cap.min(rate);
                }
            }
            previous = next;
        }
        cap
    }

    pub(crate) fn slow_down(&mut self, origin: f64, factor: f64) {
        for point in &mut self.clock {
            point.time = origin + (point.time - origin) * factor;
            point.speed /= factor;
        }
    }

    pub(super) fn pass(
        &self,
        samples: &[SpatialSample],
        constraints: TrajectoryConstraints,
        mecanum: MecanumLimits,
    ) -> MecanumPass {
        let mut ceiling = Vec::with_capacity(samples.len());
        let mut acceleration_scale = Vec::with_capacity(samples.len());
        let mut acceleration_bounds = Vec::with_capacity(samples.len() - 1);
        let worst = (1.0 + 1.0 / mecanum.strafe_efficiency.powi(2)).sqrt();
        ceiling.resize(samples.len(), constraints.max_velocity_mps);
        acceleration_scale.resize(samples.len(), 1.0_f64);
        for (index, pair) in samples.windows(2).enumerate() {
            let (prime, second) = self.bounds[index];
            let start = pair[0].arc_length_m;
            let end = pair[1].arc_length_m;
            let angle = self.spatial(start)[0];
            let sweep = prime * (end - start);
            let cost = pair
                .iter()
                .map(|sample| {
                    mecanum.direction_cost(sample.unit.dy_m.atan2_p(sample.unit.dx_m) - angle)
                })
                .fold(0.0, f64::max)
                + worst * sweep;
            let coefficient = cost + mecanum.turn_radius_m * prime;
            let curve = worst * (pair[0].curvature.max(pair[1].curvature) + prime)
                + mecanum.turn_radius_m * second;
            let cap = self
                .events
                .iter()
                .enumerate()
                .filter(|(i, event)| {
                    event.start <= end
                        && self
                            .events
                            .get(i + 1)
                            .map_or(true, |next| next.start >= start)
                })
                .map(|(_, event)| event.cap)
                .fold(self.keyframe_cap(start, end), f64::min);
            let mut speed = constraints.max_velocity_mps / coefficient;
            if prime > 1e-12 {
                speed = speed.min(cap / prime);
            }
            let alpha = self.base.max_angular_acceleration_rad_s2;
            if curve > 1e-12 {
                speed = speed.min((constraints.max_acceleration_mps2 / curve).sqrt());
            }
            if second > 1e-12 {
                speed = speed.min((alpha / second).sqrt());
            }
            acceleration_bounds.push(AccelerationBound {
                coefficient,
                curve,
                prime,
                second,
                alpha,
            });
            for node in index..=index + 1 {
                ceiling[node] = ceiling[node].min(speed);
                acceleration_scale[node] = acceleration_scale[node].min(1.0 / coefficient);
            }
        }
        MecanumPass {
            ceiling,
            acceleration_scale,
            acceleration_bounds,
        }
    }
}

/// A polynomial's Bernstein control hull bounds it throughout the interval.
fn polynomial_interval(coefficients: &[f64], low: f64, high: f64) -> Interval {
    const CHOOSE: [[f64; 6]; 6] = [
        [1.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        [1.0, 1.0, 0.0, 0.0, 0.0, 0.0],
        [1.0, 2.0, 1.0, 0.0, 0.0, 0.0],
        [1.0, 3.0, 3.0, 1.0, 0.0, 0.0],
        [1.0, 4.0, 6.0, 4.0, 1.0, 0.0],
        [1.0, 5.0, 10.0, 10.0, 5.0, 1.0],
    ];
    let degree = coefficients.len() - 1;
    let mut power = [0.0; 6];
    for (j, value) in power.iter_mut().enumerate().take(degree + 1) {
        for k in j..=degree {
            *value += coefficients[k]
                * CHOOSE[k][j]
                * low.powi((k - j) as i32)
                * (high - low).powi(j as i32);
        }
    }
    (0..=degree)
        .map(|i| {
            (0..=i)
                .map(|j| power[j] * CHOOSE[i][j] / CHOOSE[degree][j])
                .sum::<f64>()
        })
        .fold(
            Interval(f64::INFINITY, f64::NEG_INFINITY),
            |range, value| Interval(range.0.min(value), range.1.max(value)),
        )
}

fn polynomial_bound(c: &[f64], a: f64, b: f64) -> f64 {
    polynomial_interval(c, a, b).maximum_abs()
}

#[derive(Clone, Copy)]
struct Interval(f64, f64);
impl Interval {
    fn constant(value: f64) -> Self {
        Self(value, value)
    }
    fn maximum_abs(self) -> f64 {
        self.0.abs().max(self.1.abs())
    }
    fn minimum_abs(self) -> f64 {
        if self.0 <= 0.0 && self.1 >= 0.0 {
            0.0
        } else {
            self.0.abs().min(self.1.abs())
        }
    }
}
impl std::ops::Add for Interval {
    type Output = Self;
    fn add(self, other: Self) -> Self {
        Self(self.0 + other.0, self.1 + other.1)
    }
}
impl std::ops::Sub for Interval {
    type Output = Self;
    fn sub(self, other: Self) -> Self {
        Self(self.0 - other.1, self.1 - other.0)
    }
}
impl std::ops::Mul for Interval {
    type Output = Self;
    fn mul(self, other: Self) -> Self {
        let values = [
            self.0 * other.0,
            self.0 * other.1,
            self.1 * other.0,
            self.1 * other.1,
        ];
        Self(
            values.into_iter().fold(f64::INFINITY, f64::min),
            values.into_iter().fold(f64::NEG_INFINITY, f64::max),
        )
    }
}

pub(super) struct AccelerationBound {
    coefficient: f64,
    curve: f64,
    prime: f64,
    second: f64,
    alpha: f64,
}

impl AccelerationBound {
    /// Reachability substitutes v_next^2 = v^2 + 2*a*ds into each linear bound.
    pub(super) fn at(&self, speed: f64, distance: f64, limit: f64) -> f64 {
        let squared = speed * speed;
        let wheel = (limit - self.curve * squared).max(0.0)
            / (self.coefficient + 2.0 * self.curve * distance);
        let angular_coefficient = self.prime + 2.0 * self.second * distance;
        if angular_coefficient > 0.0 {
            wheel.min((self.alpha - self.second * squared).max(0.0) / angular_coefficient)
        } else {
            wheel
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::trajectory::{sample_spline, Trajectory};

    fn model(cap: f64) -> (DistanceHeading, Vec<SpatialSample>, TrajectoryConstraints) {
        let spline =
            Spline::fit_catmull_rom(&[Point2d::new(0.0, 0.0), Point2d::new(4.0, 0.0)]).unwrap();
        let mut heading = HeadingSpec::hold(0.0)
            .with_max_angular_velocity(8.0)
            .with_max_angular_acceleration(12.0);
        heading.planned_aims.push(PlannedAim {
            freeze_radius_m: 0.05,
            point: Some(Point2d::new(2.0, 1.0)),
            angle_rad: 0.0,
            from_fraction: 0.0,
            until_fraction: None,
            turn_rate_rad_s: Some(cap),
        });
        let constraints = TrajectoryConstraints {
            max_velocity_mps: 4.0,
            max_acceleration_mps2: 6.0,
            mecanum: Some(MecanumLimits {
                strafe_efficiency: 0.8,
                turn_radius_m: 0.5,
                margin: 0.0,
                reactive_heading: false,
            }),
            ..TrajectoryConstraints::defaults()
        };
        let samples = sample_spline(&spline, 40);
        let model = DistanceHeading::new(
            &spline,
            Sampling::Uniform(40),
            &samples,
            &heading,
            constraints,
            &vec![4.0; samples.len()],
        );
        (model, samples, constraints)
    }

    #[test]
    fn stationary_point_aim_inside_radius_preserves_heading() {
        let spline =
            Spline::fit_catmull_rom(&[Point2d::new(0.0, 0.0), Point2d::new(0.0, 0.0)]).unwrap();
        let (model, _, constraints) = model(8.0);
        let mut heading = model.base;
        heading.start_heading_rad = 1.2;
        heading.planned_aims[0].point = Some(Point2d::new(0.0, 0.0));
        let plan = Trajectory::build(&spline, constraints, 40, &heading);
        assert!((plan.heading_at(plan.duration_s()) - 1.2).abs() < 1e-12);
    }

    #[test]
    fn planned_aim_certification_failure_refuses_a_moving_plan() {
        certification_failure(4.0);
    }

    #[test]
    fn planned_aim_certification_failure_refuses_a_stationary_plan() {
        certification_failure(0.0);
    }

    fn certification_failure(length: f64) {
        let spline =
            Spline::fit_catmull_rom(&[Point2d::new(0.0, 0.0), Point2d::new(length, 0.0)]).unwrap();
        let (model, _, constraints) = model(0.0001);
        let mut heading = model.base;
        heading.planned_aims[0].point = None;
        heading.planned_aims[0].angle_rad = 1.0;
        let plan = Trajectory::try_build_profiled_kept(
            &spline,
            constraints,
            40,
            &[],
            super::super::PointSpeedCaps::Positions(&[]),
            None,
            &heading,
            None,
            None,
        );
        assert!(plan.is_err(), "uncertified plan was accepted");
    }

    fn near_point_plan(end: bool) {
        let spline =
            Spline::fit_catmull_rom(&[Point2d::new(0.0, 0.0), Point2d::new(0.0, 4.0)]).unwrap();
        let (model, _, constraints) = model(8.0);
        let mut heading = model.base;
        heading.start_heading_rad = 0.0;
        heading.planned_aims[0].point = Some(if end {
            Point2d::new(0.0, 4.0)
        } else {
            Point2d::new(0.02, 2.0)
        });
        heading.planned_aims[0].freeze_radius_m = 0.5;
        let plan = Trajectory::build(&spline, constraints, 40, &heading);
        assert!(
            plan.duration_s().is_finite() && plan.duration_s() >= 1.0,
            "{}",
            plan.duration_s()
        );
        let distance = plan
            .angular_profile
            .as_ref()
            .unwrap()
            .distance
            .as_ref()
            .unwrap();
        for pair in distance.clock.windows(2) {
            assert!(pair[1].time > pair[0].time, "zero-time interval: {pair:?}");
        }
        let point = heading.planned_aims[0].point.unwrap();
        for tick in 0..=(plan.duration_s() / 0.02).ceil() as usize {
            let t = (tick as f64 * 0.02).min(plan.duration_s());
            let state = plan.sample(t);
            assert!(state.target_heading_rad.is_finite());
            if (state.position.x_m - point.x_m).hypot_p(state.position.y_m - point.y_m) < 0.4 {
                assert!(
                    wrap_pi(state.target_heading_rad - std::f64::consts::FRAC_PI_2).abs() < 0.15,
                    "near-point heading at {t}: {}",
                    state.target_heading_rad
                );
            }
        }
        if end {
            assert!(
                (plan.heading_at(plan.duration_s()) - std::f64::consts::FRAC_PI_2).abs() < 1e-9
            );
        }
    }

    #[test]
    fn point_aim_at_leg_end_holds_the_approach_bearing() {
        near_point_plan(true);
    }

    #[test]
    fn point_aim_two_centimeters_from_path_has_a_finite_clock() {
        near_point_plan(false);
    }

    #[test]
    fn motion_bound_visits_only_overlapping_clock_intervals() {
        let (mut model, _, _) = model(8.0);
        for (index, point) in model.clock.iter_mut().enumerate() {
            point.time = index as f64 * 0.1;
            point.speed = 1.0;
        }
        for i in 1..model.clock.len() - 2 {
            let start = model.clock[i].time + 0.01;
            let end = model.clock[i + 1].time - 0.01;
            assert_eq!(model.clock_range(start, end), i..i + 1);
            let expected = model.bounds[i].0
                * (model.arc_speed_acceleration(end).0 - model.arc_speed_acceleration(start).0)
                    .abs();
            MOTION_BOUND_INTERVALS.with(|count| count.set(0));
            assert!((model.motion_bound(start, end) - expected).abs() < 1e-12);
            assert_eq!(MOTION_BOUND_INTERVALS.with(|count| count.get()), 1);
        }
    }

    #[test]
    fn planned_aim_obeys_the_keyframe_turn_cap() {
        let (mut model, samples, mut constraints) = model(8.0);
        constraints.max_velocity_mps = 100.0;
        constraints.max_acceleration_mps2 = 1000.0;
        model
            .base
            .keyframes
            .push(crate::rotation::RotationKeyframe {
                at_fraction: 1.0,
                angle_rad: 0.0,
                max_turn_rate_rad_s: Some(0.1),
                max_turn_acceleration_rad_s2: None,
            });
        let pass = model.pass(&samples, constraints, constraints.mecanum.unwrap());
        for (index, sample) in samples.iter().enumerate() {
            assert!(
                model.spatial(sample.arc_length_m)[1].abs() * pass.ceiling[index] <= 0.1 + 1e-12
            );
        }
    }

    #[test]
    fn point_bearing_derivatives_and_interval_bounds_follow_geometry() {
        let (model, samples, _) = model(8.0);
        for pair in samples.windows(2) {
            let from = pair[0].arc_length_m;
            let to = pair[1].arc_length_m;
            let bounds = model.bounds(from, to);
            for index in 1..10 {
                let arc = from + (to - from) * index as f64 / 10.0;
                let theta = model.spatial(arc);
                let h = 1e-5;
                let before = model.spatial(arc - h);
                let after = model.spatial(arc + h);
                assert!((wrap_pi(after[0] - before[0]) / (2.0 * h) - theta[1]).abs() < 1e-8);
                assert!(((after[1] - before[1]) / (2.0 * h) - theta[2]).abs() < 1e-8);
                assert!(theta[1].abs() <= bounds.0 + 1e-12);
                assert!(theta[2].abs() <= bounds.1 + 1e-12);
            }
        }
    }

    #[test]
    fn point_aim_speed_caps_include_wheel_turn_and_own_rate() {
        for cap in [0.1, 8.0] {
            let (model, samples, constraints) = model(cap);
            let limits = constraints.mecanum.unwrap();
            let pass = model.pass(&samples, constraints, limits);
            for (index, sample) in samples.iter().enumerate() {
                let [angle, prime, _] = model.spatial(sample.arc_length_m);
                let speed = pass.ceiling[index];
                let load = limits.direction_cost(-angle) + limits.turn_radius_m * prime.abs();
                assert!(speed * load <= constraints.max_velocity_mps + 1e-12);
                assert!(speed * prime.abs() <= cap + 1e-12);
            }
        }
    }

    #[test]
    fn point_aim_curvature_speed_caps_keep_constant_speed_feasible() {
        for (wheel, angular) in [(1.0, 1e6), (1e6, 0.1)] {
            let (mut model, samples, mut constraints) = model(8.0);
            constraints.max_velocity_mps = 100.0;
            constraints.max_acceleration_mps2 = wheel;
            model.base.max_angular_acceleration_rad_s2 = angular;
            let pass = model.pass(&samples, constraints, constraints.mecanum.unwrap());
            for (index, bound) in pass.acceleration_bounds.iter().enumerate() {
                for speed in &pass.ceiling[index..=index + 1] {
                    assert!(bound.curve * speed * speed <= wheel + 1e-9);
                    assert!(bound.second * speed * speed <= angular + 1e-9);
                }
            }
        }
    }

    #[test]
    fn a_leg_angular_rate_cap_also_bounds_point_aim_speed() {
        let (mut model, samples, mut constraints) = model(8.0);
        constraints.max_velocity_mps = 100.0;
        constraints.max_acceleration_mps2 = 1000.0;
        model.base.max_angular_velocity_rad_s = 0.2;
        let pass = model.pass(&samples, constraints, constraints.mecanum.unwrap());
        for (index, sample) in samples.iter().enumerate() {
            assert!(
                model.spatial(sample.arc_length_m)[1].abs() * pass.ceiling[index] <= 0.2 + 1e-12
            );
        }
    }

    #[test]
    fn wheel_acceleration_reachability_includes_heading_curvature() {
        let bound = AccelerationBound {
            coefficient: 1.8,
            curve: 0.7,
            prime: 0.4,
            second: 0.3,
            alpha: 100.0,
        };
        let acceleration = bound.at(1.3, 0.2, 6.0);
        let next_squared = 1.3_f64.powi(2) + 2.0 * acceleration * 0.2;
        assert!((1.8 * acceleration + 0.7 * next_squared - 6.0).abs() < 1e-12);
    }

    #[test]
    fn angular_acceleration_reachability_includes_heading_curvature() {
        let bound = AccelerationBound {
            coefficient: 1.8,
            curve: 0.7,
            prime: 0.4,
            second: 0.3,
            alpha: 1.0,
        };
        let acceleration = bound.at(1.3, 0.2, 100.0);
        let next_squared = 1.3_f64.powi(2) + 2.0 * acceleration * 0.2;
        assert!((0.4 * acceleration + 0.3 * next_squared - 1.0).abs() < 1e-12);
    }

    #[test]
    fn an_aligned_moving_aim_has_distance_to_match_its_bearing_rate() {
        let spline =
            Spline::fit_catmull_rom(&[Point2d::new(0.0, 0.0), Point2d::new(4.0, 0.0)]).unwrap();
        let (model, _, mut constraints) = model(8.0);
        constraints.start_velocity_mps = 2.0;
        let mut heading = model.base;
        heading.start_heading_rad = 1.0_f64.atan2_p(2.0);
        let plan = Trajectory::build(&spline, constraints, 40, &heading);
        eprintln!("aligned moving point aim: {:.6} s", plan.duration_s());
        assert!(plan.duration_s() < 6.0, "{} s", plan.duration_s());
        assert!(plan.sample(0.0).velocity.magnitude() > 1.0);
        assert!((plan.heading_at(0.0) - heading.start_heading_rad).abs() < 1e-12);
        assert!(plan.angular_velocity_at(0.0).abs() < 1e-12);
    }

    #[test]
    fn a_late_planned_aim_finishes_in_a_stationary_tail() {
        let spline =
            Spline::fit_catmull_rom(&[Point2d::new(0.0, 0.0), Point2d::new(0.1, 0.0)]).unwrap();
        let (mut model, _, constraints) = model(0.7);
        model.base.planned_aims[0].from_fraction = 0.99;
        model.base.planned_aims[0].point = None;
        model.base.planned_aims[0].angle_rad = 1.5;
        let plan = Trajectory::build(&spline, constraints, 40, &model.base);
        let distance = plan
            .angular_profile
            .as_ref()
            .unwrap()
            .distance
            .as_ref()
            .unwrap();
        assert!(plan.duration_s() > distance.end_time() + 0.1);
        let middle = (plan.duration_s() + distance.end_time()) * 0.5;
        assert_eq!(plan.sample(middle).position, Point2d::new(0.1, 0.0));
        assert_eq!(plan.sample(middle).velocity.magnitude(), 0.0);
        assert!((plan.heading_at(plan.duration_s()) - 1.5).abs() < 1e-9);
    }

    #[test]
    fn planned_aim_keeps_the_original_grid_and_slews_before_translation() {
        let spline =
            Spline::fit_catmull_rom(&[Point2d::new(0.0, 0.0), Point2d::new(4.0, 0.0)]).unwrap();
        let (model, _, constraints) = model(2.0);
        let plan = Trajectory::build(&spline, constraints, 40, &model.base);
        assert!(plan.samples.len() <= 43, "{} samples", plan.samples.len());
        let angular = plan.angular_profile.as_ref().unwrap();
        assert!(angular.spans.len() < 10);
        let distance = angular.distance.as_ref().unwrap();
        assert_eq!(distance.clock.len(), 41);
        let head = distance.start_time();
        assert!(head > 0.1);
        assert_eq!(plan.sample(head * 0.5).position, Point2d::new(0.0, 0.0));
        assert_eq!(plan.sample(head * 0.5).velocity.magnitude(), 0.0);
        assert!(plan.heading_at(head * 0.5) > 0.1);
        assert!((plan.heading_at(head) - model.head_angle).abs() < 1e-9);
    }
}
