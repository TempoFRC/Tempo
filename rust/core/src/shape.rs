//! The fastest smooth curve through a route's waypoints.
//!
//! A cubic Hermite leg is fixed by the tangents at its ends. The stock fit
//! gives every waypoint one tangent drawn from its neighbors, which decides
//! the corner's radius and so the speed the robot can hold through it. This
//! module searches the tangents instead: at each waypoint one direction, and
//! one length for the leg arriving and one for the leg leaving, for the least
//! time under each leg's speed, acceleration and centripetal limits.
//!
//! The time is a two-pass velocity profile over a few samples a leg, and its
//! gradient comes from the same pass run backward, so one step of the search
//! costs about two profiles whatever the number of waypoints. The search is a
//! bounded BFGS descent: at most [`MAX_STEPS`] steps of [`MAX_TRIES`] profiles.

use crate::field::{Point2d, Shape};
use crate::geometry::{distance, distance_point_to_segment, point_in_shape};
use crate::spline::{segment_curvature_within, Spline, SplineSegment, Vector2d};

/// Profile samples a leg.
const SAMPLES: usize = 10;
/// Most descent steps, and most profiles tried in one.
const MAX_STEPS: usize = 40;
const MAX_TRIES: usize = 9;
/// The search ends after two steps that each gain less than this share.
const LEAST_GAIN: f64 = 1e-3;
/// The largest change of a tangent in one step, in chords.
const LARGEST_STEP: f64 = 0.35;
/// First guess of the inverse curvature of the time in the tangents.
const FIRST_SCALE: f64 = 0.15;
/// The shortest and longest tangent a leg takes, in its own chords. A
/// shorter one turns the corner between two samples, where the profile does
/// not see how slow it is.
const SHORTEST_TANGENT: f64 = 0.25;
const LONGEST_TANGENT: f64 = 4.0;
/// How far past its clearance the search starts to keep a curve from an
/// obstacle, and what a squared meter nearer costs, in seconds a meter driven
/// there. The samples miss up to about 2 cm of a curve that rounds a corner.
const MARGIN_M: f64 = 0.03;
const NEARNESS_COST: f64 = 400.0;
/// What a squared meter inside the preferred gap costs, in seconds a meter
/// driven there: a preference the curve trades for time, where the clearance
/// is a limit.
const GAP_COST: f64 = 350.0;
/// How far a robot runs wide of a turn, in meters for each m/s² it turns at,
/// where the gap is measured from, and the most it is taken to turn at.
/// Tempo's follower and a drivetrain with a 40 ms motor lag gave from 0.0015 to
/// 0.009. Counting harder turns whole put the curve against the inside of a
/// narrow passage.
const WIDE_OF_TURN_S2: f64 = 0.009;
const MOST_TURNING_MPS2: f64 = 4.0;
/// Most searches, each with more margin where the last one's curve came too
/// near, and the points a leg is checked at after each.
const MAX_SEARCHES: usize = 2;
const CHECKS: usize = 48;
const CHECKS_NEAR: usize = 8;
/// The least a corner of the planner's own moves the legs beside it down to,
/// in their first lengths.
const SHORTEST_LEG: f64 = 0.3;

/// The most of a leg a robot handed it is past its start, or short of it.
const NEAR_START: f64 = 0.25;

/// The radius a leg that comes to a point turns tighter than.
const SHARPEST_TURN_M: f64 = 1e-3;

/// The tangents a shaped route takes at one of its waypoints. The two share
/// a direction wherever the robot carries speed through the waypoint.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ShapeKnot {
    pub point: Point2d,
    /// the tangent of the leg that ends here
    pub arriving: Vector2d,
    /// the tangent of the leg that starts here
    pub leaving: Vector2d,
    /// whether this is a point the search put beside an obstacle rather than
    /// one of the route's own
    pub added: bool,
}

/// A waypoint of the route to shape.
#[derive(Debug, Clone, Copy)]
pub(crate) struct Knot {
    pub point: Point2d,
    /// the tangent the route has to take here, where it is not free
    pub fixed: Option<Vector2d>,
    /// the most speed the robot carries through here
    pub speed_cap_mps: f64,
    /// whether this is a corner of the planned way around an obstacle, which
    /// the search moves, rather than one of the route's own points
    pub added: bool,
}

/// What the curve keeps clear of.
pub(crate) struct Around<'a> {
    /// the obstacles, with the box each fills
    obstacles: Vec<(&'a Shape, (Point2d, Point2d))>,
    /// the lowest and highest coordinates the robot's center takes
    walls: (Point2d, Point2d),
    /// by leg, the obstacles near it and the clearance the leg keeps to each
    near: Vec<Vec<(usize, f64)>>,
    /// by leg, how much nearer the walls than `walls` it runs
    past_walls: Vec<f64>,
    /// the space the curve prefers to leave past its clearance
    gap: f64,
}

impl<'a> Around<'a> {
    /// The obstacles of `shapes` near each leg, for a robot that reaches
    /// `radius` from its center on a field from `field.0` to `field.1`. `ways`
    /// is by leg the planned way it goes, straight from point to point. A leg
    /// whose way runs nearer an obstacle than `radius` keeps the way's
    /// clearance to it. `gap` is the space it prefers past that.
    pub fn new(
        ways: &[&[Point2d]],
        shapes: impl Iterator<Item = &'a Shape>,
        radius: f64,
        gap: f64,
        field: (Point2d, Point2d),
    ) -> Self {
        let obstacles: Vec<_> = shapes
            .map(|shape| (shape, crate::field::shape_aabb(shape)))
            .collect();
        let walls = (
            Point2d::new(field.0.x_m + radius, field.0.y_m + radius),
            Point2d::new(field.1.x_m - radius, field.1.y_m - radius),
        );
        let clearance = |way: &[Point2d], shape: &Shape| {
            way.windows(2)
                .map(|pair| chord_clearance(pair[0], pair[1], shape))
                .fold(radius, f64::min)
        };
        let near = |way: &[Point2d]| {
            let length: f64 = way.windows(2).map(|pair| distance(pair[0], pair[1])).sum();
            let room = radius + gap + 0.5 * length;
            let (low, high) = way.iter().fold((way[0], way[0]), |(low, high), p| {
                (
                    Point2d::new(low.x_m.min(p.x_m), low.y_m.min(p.y_m)),
                    Point2d::new(high.x_m.max(p.x_m), high.y_m.max(p.y_m)),
                )
            });
            obstacles
                .iter()
                .enumerate()
                .filter(|(_, (_, (min, max)))| {
                    low.x_m < max.x_m + room
                        && high.x_m > min.x_m - room
                        && low.y_m < max.y_m + room
                        && high.y_m > min.y_m - room
                })
                .map(|(i, (shape, _))| (i, clearance(way, shape)))
                .collect()
        };
        Self {
            near: ways.iter().map(|way| near(way)).collect(),
            past_walls: ways
                .iter()
                .map(|way| way.iter().map(|&p| outside(p, walls)).fold(0.0, f64::max))
                .collect(),
            obstacles,
            walls,
            gap,
        }
    }

    /// Nothing to keep clear of, over `legs` legs.
    #[cfg(test)]
    fn nothing(legs: usize) -> Self {
        let far = f64::INFINITY;
        Self {
            obstacles: Vec::new(),
            walls: (Point2d::new(-far, -far), Point2d::new(far, far)),
            near: vec![Vec::new(); legs],
            past_walls: vec![0.0; legs],
            gap: 0.0,
        }
    }

    /// How far `p` on `leg` is nearer than its clearance and `margin` to each
    /// thing it is too near, with the direction away from it.
    fn nearness(&self, leg: usize, p: Point2d, margin: f64, mut note: impl FnMut(f64, [f64; 2])) {
        for &(i, clearance) in &self.near[leg] {
            let (shape, (min, max)) = &self.obstacles[i];
            let keep = clearance + margin;
            if p.x_m <= min.x_m - keep
                || p.x_m >= max.x_m + keep
                || p.y_m <= min.y_m - keep
                || p.y_m >= max.y_m + keep
            {
                continue;
            }
            let (clear, away) = clearance_and_direction(p, shape);
            if clear < keep {
                note(keep - clear, away);
            }
        }
        let slack = self.past_walls[leg] - margin;
        let (min, max) = self.walls;
        for (over, away) in [
            (min.x_m - p.x_m, [1.0, 0.0]),
            (p.x_m - max.x_m, [-1.0, 0.0]),
            (min.y_m - p.y_m, [0.0, 1.0]),
            (p.y_m - max.y_m, [0.0, -1.0]),
        ] {
            if over > slack {
                note(over - slack, away);
            }
        }
    }
}

/// How far `p` is outside the box `walls`.
fn outside(p: Point2d, (min, max): (Point2d, Point2d)) -> f64 {
    (min.x_m - p.x_m)
        .max(p.x_m - max.x_m)
        .max(min.y_m - p.y_m)
        .max(p.y_m - max.y_m)
        .max(0.0)
}

/// The corners of a shape with straight sides, in order.
fn corner_count(shape: &Shape) -> usize {
    match shape {
        Shape::Rectangle { .. } => 4,
        Shape::Polygon { vertices } => vertices.len(),
        Shape::Circle { .. } => 0,
    }
}

fn corner(shape: &Shape, i: usize) -> Point2d {
    match shape {
        Shape::Rectangle { min, max } => match i {
            0 => *min,
            1 => Point2d::new(max.x_m, min.y_m),
            2 => *max,
            _ => Point2d::new(min.x_m, max.y_m),
        },
        Shape::Polygon { vertices } => vertices[i],
        Shape::Circle { center, .. } => *center,
    }
}

/// The distance between `shape` and the segment from `a` to `b`, which does
/// not cross it.
fn chord_clearance(a: Point2d, b: Point2d, shape: &Shape) -> f64 {
    if let Shape::Circle { center, radius_m } = shape {
        return (distance_point_to_segment(*center, a, b) - radius_m).max(0.0);
    }
    let ends = clearance_and_direction(a, shape)
        .0
        .min(clearance_and_direction(b, shape).0);
    (0..corner_count(shape))
        .map(|i| distance_point_to_segment(corner(shape, i), a, b))
        .fold(ends, f64::min)
        .max(0.0)
}

/// The distance from `p` to `shape`, negative inside it, and the direction it
/// grows in.
fn clearance_and_direction(p: Point2d, shape: &Shape) -> (f64, [f64; 2]) {
    let away = |from: Point2d, length: f64| {
        let length = length.max(1e-9);
        [(p.x_m - from.x_m) / length, (p.y_m - from.y_m) / length]
    };
    if let Shape::Circle { center, radius_m } = shape {
        let length = distance(p, *center);
        return (length - radius_m, away(*center, length));
    }
    let count = corner_count(shape);
    // the nearest side: the square of its distance, the point on it, and the
    // side with the square of its length
    let mut best = f64::INFINITY;
    let mut nearest = p;
    let mut side = ([0.0; 2], 1.0);
    for i in 0..count {
        let (a, b) = (corner(shape, i), corner(shape, (i + 1) % count));
        let along = [b.x_m - a.x_m, b.y_m - a.y_m];
        let square = (along[0] * along[0] + along[1] * along[1]).max(1e-18);
        let share =
            (((p.x_m - a.x_m) * along[0] + (p.y_m - a.y_m) * along[1]) / square).clamp(0.0, 1.0);
        let q = Point2d::new(a.x_m + share * along[0], a.y_m + share * along[1]);
        let (dx, dy) = (p.x_m - q.x_m, p.y_m - q.y_m);
        let apart = dx * dx + dy * dy;
        if apart < best {
            (best, nearest, side) = (apart, q, (along, square));
        }
    }
    let best = best.sqrt();
    let direction = if best > 1e-9 {
        away(nearest, best)
    } else {
        let (along, square) = side;
        let length = square.sqrt();
        [along[1] / length, -along[0] / length]
    };
    if point_in_shape(p, shape) {
        (-best, direction.map(|a| -a))
    } else {
        (best, direction)
    }
}

/// The limits of one leg.
#[derive(Debug, Clone, Copy)]
pub(crate) struct LegLimits {
    pub speed_mps: f64,
    pub acceleration_mps2: f64,
    pub centripetal_mps2: f64,
}

impl LegLimits {
    fn usable(&self) -> bool {
        let positive = |x: f64| x > 0.0 && !x.is_nan();
        positive(self.speed_mps)
            && self.speed_mps.is_finite()
            && positive(self.acceleration_mps2)
            && self.acceleration_mps2.is_finite()
            && positive(self.centripetal_mps2)
    }
}

/// The tangents that drive `knots` fastest under `legs` and the time the
/// profile takes over them, in seconds, or none where the
/// route has no corner to shape, a limit the profile cannot use or no curve
/// found that is clear of what is `around` it.
pub(crate) fn fastest_tangents(
    knots: &[Knot],
    legs: &[LegLimits],
    around: &Around<'_>,
) -> Option<(Vec<ShapeKnot>, f64)> {
    if knots.len() < 2
        || legs.len() + 1 != knots.len()
        || !legs.iter().all(LegLimits::usable)
        || (knots.len() == 2 && knots.iter().all(|knot| knot.fixed.is_none()))
        || knots.windows(2).any(|pair| {
            let chord = distance(pair[0].point, pair[1].point);
            chord.is_nan() || chord <= 1e-3
        })
    {
        return None;
    }
    let mut search = Search::new(knots, legs, around);
    let mut margin = MARGIN_M;
    for _ in 0..MAX_SEARCHES {
        search.profile.margin = margin;
        if !search.run() {
            return None;
        }
        let near = search.profile.nearest(&search.tangents);
        if near <= 0.0 {
            let shape = search.shape()?;
            return Some((shape, search.drive_s));
        }
        margin += near + 0.005;
        // the room kept for running wide can hold the curve against what is on
        // the other side of it
        search.profile.wide_s2 = 0.0;
    }
    None
}

/// The curve `shape` draws through `points`, a plan's start and the route's
/// own waypoints it has left, and which of its knots each of them is, or none
/// where they are not the shape's last ones or a leg the plan bends off the
/// shape comes to a point ([`comes_to_a_point`]). `ends` are the tangents the
/// plan has to start and end on, where it has any.
///
/// A plan that starts off the shape's own waypoint, as one made after a shove
/// does, leaves along its own velocity, or from rest along a curve that meets
/// the next knot's tangent, past the added knots it has left behind; the rest
/// of the route keeps its shape.
pub(crate) fn curve_through(
    shape: &[ShapeKnot],
    points: &[Point2d],
    ends: [Option<Vector2d>; 2],
) -> Option<(Spline, Vec<usize>)> {
    let near = |a: Point2d, b: Point2d| distance(a, b) <= 1e-9;
    points.len().checked_sub(2)?;
    let own: Vec<usize> = (0..shape.len()).filter(|&k| !shape[k].added).collect();
    let own = &own[own.len().checked_sub(points.len())?..];
    if !points[1..]
        .iter()
        .zip(&own[1..])
        .all(|(&point, &k)| near(point, shape[k].point))
    {
        return None;
    }
    let left = &shape[own[0]..];
    let start = points[0];
    let off = !near(start, left[0].point);
    // the knot the first leg ends at, and the leg of the shape it is part of
    let next = if off {
        let legs = own[1] - own[0];
        let apart =
            |leg: usize| distance_point_to_segment(start, left[leg].point, left[leg + 1].point);
        let on = (1..legs).fold(0, |on, leg| if apart(leg) < apart(on) { leg } else { on });
        on + 1 + usize::from(on + 1 < legs && passed(left, on + 1, start))
    } else {
        1
    };
    let kept = &left[next..];
    let mut knots: Vec<Point2d> = std::iter::once(start)
        .chain(kept.iter().map(|knot| knot.point))
        .collect();
    let mut tangents: Vec<[Vector2d; 2]> = std::iter::once(&left[0])
        .chain(kept)
        .map(|knot| [knot.arriving, knot.leaving])
        .collect();
    let last = knots.len() - 1;
    knots[last] = *points.last()?;
    let within = |tangent: Vector2d, chord: f64| {
        let length = tangent.magnitude();
        if length > chord {
            tangent.scale(chord / length)
        } else {
            tangent
        }
    };
    let first_chord = distance(knots[0], knots[1]);
    // whether the first leg and the last are bent off the shape's own
    let mut bent = [off, false];
    if off {
        // what is left of the leg takes that share of its last tangent, as
        // the rest of one cubic does
        let share = (first_chord / distance(left[next - 1].point, left[next].point)).min(1.0);
        tangents[1][0] = tangents[1][0].scale(share);
        let far = tangents[1][0];
        tangents[0][1] = Vector2d::new(
            1.5 * (knots[1].x_m - knots[0].x_m) - 0.5 * far.dx_m,
            1.5 * (knots[1].y_m - knots[0].y_m) - 0.5 * far.dy_m,
        );
    }
    if let Some(given) = ends[0].filter(|given| *given != tangents[0][1]) {
        // a robot handed the leg on its own line, a loop past the waypoint,
        // drives on along the curve it was shaped
        let rest = (next == 1 && given == left[0].leaving)
            .then(|| rest_of_leg(&left[0], &left[1], start))
            .flatten();
        bent[0] |= rest.is_none();
        (tangents[0][1], tangents[1][0]) =
            rest.unwrap_or_else(|| (within(given, first_chord), tangents[1][0]));
    }
    if let Some(end) = ends[1].filter(|end| *end != tangents[last][0]) {
        tangents[last][0] = within(end, distance(knots[last - 1], knots[last]));
        bent[1] = true;
    }
    let places = std::iter::once(0)
        .chain(own[1..].iter().map(|&k| k - own[0] - next + 1))
        .collect();
    let segments: Vec<_> = (0..last)
        .map(|leg| SplineSegment {
            p0: knots[leg],
            p1: knots[leg + 1],
            t0: tangents[leg][1],
            t1: tangents[leg + 1][0],
        })
        .collect();
    let pointed = bent[0] && comes_to_a_point(&segments[0])
        || bent[1] && comes_to_a_point(&segments[last - 1]);
    (!pointed).then(|| (Spline::from_segments(segments), places))
}

/// Whether a leg turns tighter than [`SHARPEST_TURN_M`], where the robot all
/// but stops. The search draws such a leg where the robot has to turn back.
fn comes_to_a_point(leg: &SplineSegment) -> bool {
    !segment_curvature_within(leg, 1.0 / SHARPEST_TURN_M)
}

/// Whether a leg of `shape` comes to a point.
pub(crate) fn turns_back(shape: &[ShapeKnot]) -> bool {
    shape.windows(2).any(|leg| {
        comes_to_a_point(&SplineSegment {
            p0: leg[0].point,
            p1: leg[1].point,
            t0: leg[0].leaving,
            t1: leg[1].arriving,
        })
    })
}

/// The tangents of the rest of the leg from `from` to `to` for a robot at
/// `at` near its start: the leg's own, cut where the robot is along it.
/// `None` for a robot more than [`NEAR_START`] of the leg from its start.
fn rest_of_leg(from: &ShapeKnot, to: &ShapeKnot, at: Point2d) -> Option<(Vector2d, Vector2d)> {
    let (p, q) = (from.point, to.point);
    let (t0, t1) = (from.leaving, to.arriving);
    let chord = Vector2d::new(q.x_m - p.x_m, q.y_m - p.y_m);
    let place = |u: f64| {
        let b = hermite(u);
        (
            p.x_m + b[1] * t0.dx_m + b[2] * chord.dx_m + b[3] * t1.dx_m,
            p.y_m + b[1] * t0.dy_m + b[2] * chord.dy_m + b[3] * t1.dy_m,
        )
    };
    let slope = |u: f64| {
        let u2 = u * u;
        let (a, b, c) = (
            3.0 * u2 - 4.0 * u + 1.0,
            6.0 * u - 6.0 * u2,
            3.0 * u2 - 2.0 * u,
        );
        Vector2d::new(
            a * t0.dx_m + b * chord.dx_m + c * t1.dx_m,
            a * t0.dy_m + b * chord.dy_m + c * t1.dy_m,
        )
    };
    // the nearest place on the leg, each step along the curve's own line there
    let mut u = 0.0_f64;
    for _ in 0..3 {
        let (x, y) = place(u);
        let along = slope(u);
        let square = along.dx_m * along.dx_m + along.dy_m * along.dy_m;
        u += ((at.x_m - x) * along.dx_m + (at.y_m - y) * along.dy_m) / square.max(1e-12);
        if u.is_nan() || u.abs() > NEAR_START {
            return None;
        }
    }
    Some((slope(u).scale(1.0 - u), t1.scale(1.0 - u)))
}

/// Whether a robot at `at` is past `shape`'s knot `k`: beyond the line across
/// the curve there, or so near it that no curve is left to drive.
fn passed(shape: &[ShapeKnot], k: usize, at: Point2d) -> bool {
    let knot = &shape[k];
    let along = knot.leaving;
    let ahead = (knot.point.x_m - at.x_m) * along.dx_m + (knot.point.y_m - at.y_m) * along.dy_m;
    ahead <= 0.25 * distance(knot.point, shape[k + 1].point).min(1.0) * along.magnitude()
}

/// One sample of a leg: the arc length of its interval, and the curve there.
#[derive(Clone, Copy)]
struct Sample {
    length: f64,
    curvature: f64,
    first: [f64; 2],
    second: [f64; 2],
    rate: f64,
}

/// What set the speed at a sample edge, for the backward pass.
#[derive(Clone, Copy, PartialEq)]
enum Bound {
    /// a speed limit
    Speed,
    /// the centripetal limit at this sample
    Curvature(usize),
    /// the acceleration reachable from the neighboring edge
    Reach,
}

/// The squared speed reachable across an interval of `length` and curvature
/// `k` from the squared speed `w`, with the acceleration and centripetal
/// demand inside the friction ellipse at the interval's middle.
fn reach(w: f64, length: f64, k: f64, leg: &LegLimits) -> f64 {
    // the gain on a straight line, and the share of the ellipse the turn takes
    let gain = 2.0 * length * leg.acceleration_mps2;
    let q = k / (2.0 * leg.centripetal_mps2);
    let q2 = q * q;
    let turn = q2 * gain * gain;
    let under = 1.0 + turn - 4.0 * q2 * w * w;
    ((1.0 - turn) * w + gain * under.max(0.0).sqrt()) / (1.0 + turn)
}

/// [`reach`]'s derivatives by `w`, `length` and `k`.
fn reach_gradient(w: f64, length: f64, k: f64, leg: &LegLimits) -> [f64; 3] {
    let p = 1.0 / (2.0 * length * leg.acceleration_mps2);
    let q = k / (2.0 * leg.centripetal_mps2);
    let (p2, q2) = (p * p, q * q);
    let sum = p2 + q2;
    let under = sum - 4.0 * p2 * q2 * w * w;
    let root = under.max(1e-18).sqrt();
    let live = if under > 0.0 { 1.0 } else { 0.0 };
    let value = ((p2 - q2) * w + root) / sum;
    let by_w = ((p2 - q2) - live * 4.0 * p2 * q2 * w / root) / sum;
    let by_p2 = (w + live * (1.0 - 4.0 * q2 * w * w) / (2.0 * root) - value) / sum;
    let by_q2 = (-w + live * (1.0 - 4.0 * p2 * w * w) / (2.0 * root) - value) / sum;
    [
        by_w,
        by_p2 * 2.0 * p * (-p / length),
        by_q2 * 2.0 * q / (2.0 * leg.centripetal_mps2),
    ]
}

/// The Hermite basis at `u`, by start point, start tangent, end point and end
/// tangent.
fn hermite(u: f64) -> [f64; 4] {
    let (u2, u3) = (u * u, u * u * u);
    [
        2.0 * u3 - 3.0 * u2 + 1.0,
        u3 - 2.0 * u2 + u,
        3.0 * u2 - 2.0 * u3,
        u3 - u2,
    ]
}

/// The Hermite basis' first and second derivatives at the samples' middles,
/// by start point, start tangent, end point and end tangent.
fn basis() -> [[f64; 8]; SAMPLES] {
    std::array::from_fn(|i| {
        let u = (i as f64 + 0.5) / SAMPLES as f64;
        let u2 = u * u;
        [
            6.0 * u2 - 6.0 * u,
            3.0 * u2 - 4.0 * u + 1.0,
            -6.0 * u2 + 6.0 * u,
            3.0 * u2 - 2.0 * u,
            12.0 * u - 6.0,
            6.0 * u - 4.0,
            -12.0 * u + 6.0,
            6.0 * u - 2.0,
        ]
    })
}

/// The profile's working arrays, kept between evaluations.
struct Profile<'a> {
    knots: Vec<Knot>,
    legs: &'a [LegLimits],
    around: &'a Around<'a>,
    /// how far past its clearance a curve is kept
    margin: f64,
    /// how far wide of a turn the gap is measured from, for each m/s²
    wide_s2: f64,
    basis: [[f64; 8]; SAMPLES],
    places: [[f64; 4]; SAMPLES],
    samples: Vec<Sample>,
    /// by edge, the highest squared speed and what sets it
    ceiling: Vec<(f64, Bound)>,
    forward: Vec<(f64, Bound)>,
    backward: Vec<(f64, bool)>,
    /// by sample, what a meter of the curve costs in nearness, and a move of it
    near_cost: Vec<f64>,
    by_place: Vec<[f64; 2]>,
    /// by sample, what that costs by how hard the robot turns there, and by
    /// the way the curve faces
    by_turning: Vec<f64>,
    by_facing: Vec<[f64; 2]>,
    by_length: Vec<f64>,
    by_curvature: Vec<f64>,
    by_backward: Vec<f64>,
    by_forward: Vec<f64>,
    /// the part of the last [`Self::time`] that is driving, in seconds
    drive_s: f64,
}

impl<'a> Profile<'a> {
    fn new(knots: &[Knot], legs: &'a [LegLimits], around: &'a Around<'a>) -> Self {
        let count = legs.len() * SAMPLES;
        Self {
            knots: knots.to_vec(),
            legs,
            around,
            margin: MARGIN_M,
            wide_s2: WIDE_OF_TURN_S2,
            basis: basis(),
            places: std::array::from_fn(|i| hermite((i as f64 + 0.5) / SAMPLES as f64)),
            near_cost: vec![0.0; count],
            by_place: vec![[0.0; 2]; count],
            by_turning: vec![0.0; count],
            by_facing: vec![[0.0; 2]; count],
            samples: Vec::with_capacity(count),
            ceiling: Vec::with_capacity(count + 1),
            forward: Vec::with_capacity(count + 1),
            backward: vec![(0.0, false); count + 1],
            by_length: vec![0.0; count],
            by_curvature: vec![0.0; count],
            by_backward: vec![0.0; count + 1],
            by_forward: vec![0.0; count + 1],
            drive_s: 0.0,
        }
    }

    /// The point on `leg` where the Hermite basis is `b`.
    fn place(&self, tangents: &[[[f64; 2]; 2]], leg: usize, b: &[f64; 4]) -> Point2d {
        let (p, q) = (self.knots[leg].point, self.knots[leg + 1].point);
        let (start, end) = (tangents[leg][1], tangents[leg + 1][0]);
        Point2d::new(
            b[0] * p.x_m + b[1] * start[0] + b[2] * q.x_m + b[3] * end[0],
            b[0] * p.y_m + b[1] * start[1] + b[2] * q.y_m + b[3] * end[1],
        )
    }

    /// The most the curve comes nearer anything than the clearance it keeps.
    fn nearest(&self, tangents: &[[[f64; 2]; 2]]) -> f64 {
        let near = |leg: usize, u: f64, margin: f64| {
            let p = self.place(tangents, leg, &hermite(u));
            let mut most = 0.0_f64;
            self.around
                .nearness(leg, p, margin, |near, _| most = most.max(near));
            most
        };
        let mut most = 0.0_f64;
        for leg in 0..self.legs.len() {
            for i in 0..CHECKS {
                let u = (i as f64 + 0.5) / CHECKS as f64;
                // between two checks a curve comes little nearer than at them
                if near(leg, u, 0.01) == 0.0 {
                    continue;
                }
                for part in 0..CHECKS_NEAR {
                    let part = (part as f64 + 0.5) / CHECKS_NEAR as f64 - 0.5;
                    // a chord against an obstacle clears it by what rounding leaves
                    most = most.max(near(leg, u + part / CHECKS as f64, -1e-6));
                }
            }
        }
        most
    }

    /// The time to drive the legs with `tangents` (arriving and leaving, by
    /// knot), and what the curve's nearness to anything costs.
    fn time(&mut self, tangents: &[[[f64; 2]; 2]]) -> f64 {
        let count = self.legs.len() * SAMPLES;
        self.samples.clear();
        for (leg, pair) in self.knots.windows(2).enumerate() {
            let (start, end) = (tangents[leg][1], tangents[leg + 1][0]);
            let chord = [
                pair[1].point.x_m - pair[0].point.x_m,
                pair[1].point.y_m - pair[0].point.y_m,
            ];
            for b in &self.basis {
                let first: [f64; 2] =
                    std::array::from_fn(|a| b[2] * chord[a] + b[1] * start[a] + b[3] * end[a]);
                let second: [f64; 2] =
                    std::array::from_fn(|a| b[6] * chord[a] + b[5] * start[a] + b[7] * end[a]);
                let rate = (first[0] * first[0] + first[1] * first[1]).sqrt().max(1e-6);
                self.samples.push(Sample {
                    length: rate / SAMPLES as f64,
                    curvature: (first[0] * second[1] - first[1] * second[0]) / (rate * rate * rate),
                    first,
                    second,
                    rate,
                });
            }
        }
        self.ceiling.clear();
        self.ceiling
            .resize(count + 1, (f64::INFINITY, Bound::Speed));
        for (edges, leg) in (0..count).step_by(SAMPLES).zip(self.legs) {
            let top = leg.speed_mps * leg.speed_mps;
            for ceiling in &mut self.ceiling[edges..=edges + SAMPLES] {
                ceiling.0 = ceiling.0.min(top);
            }
        }
        for (ceiling, knot) in self.ceiling.iter_mut().step_by(SAMPLES).zip(&self.knots) {
            let cap = knot.speed_cap_mps.max(0.0);
            ceiling.0 = ceiling.0.min(cap * cap);
        }
        for (i, sample) in self.samples.iter().enumerate() {
            let turn = sample.curvature.abs().max(1e-9);
            let held = self.legs[i / SAMPLES].centripetal_mps2 / turn;
            for ceiling in &mut self.ceiling[i..=i + 1] {
                if held < ceiling.0 {
                    *ceiling = (held, Bound::Curvature(i));
                }
            }
        }
        self.forward.clear();
        self.forward.push(self.ceiling[0]);
        for i in 0..count {
            let sample = self.samples[i];
            let reached = reach(
                self.forward[i].0,
                sample.length,
                sample.curvature.abs(),
                &self.legs[i / SAMPLES],
            )
            .max(0.0);
            self.forward.push(if reached < self.ceiling[i + 1].0 {
                (reached, Bound::Reach)
            } else {
                self.ceiling[i + 1]
            });
        }
        let mut time = 0.0;
        self.backward[count] = (self.forward[count].0, false);
        let mut after = self.backward[count].0.sqrt();
        for i in (0..count).rev() {
            let sample = self.samples[i];
            let reached = reach(
                self.backward[i + 1].0,
                sample.length,
                sample.curvature.abs(),
                &self.legs[i / SAMPLES],
            )
            .max(0.0);
            self.backward[i] = if reached < self.forward[i].0 {
                (reached, true)
            } else {
                (self.forward[i].0, false)
            };
            let before = self.backward[i].0.sqrt();
            time += 2.0 * sample.length / (before + after).max(1e-9);
            after = before;
        }
        self.drive_s = time;
        for leg in 0..self.legs.len() {
            for i in 0..SAMPLES {
                let p = self.place(tangents, leg, &self.places[i]);
                let mut cost = 0.0;
                let mut slope = [0.0; 2];
                let mut by_outward = [0.0; 2];
                // the gap is kept from where the robot runs, outward of the
                // curve in a turn
                let at = leg * SAMPLES + i;
                let sample = &self.samples[at];
                let speed2 = 0.5 * (self.backward[at].0 + self.backward[at + 1].0);
                let turning = sample.curvature * speed2;
                let most = MOST_TURNING_MPS2;
                let wide = self.wide_s2 * turning.clamp(-most, most);
                let (across, gap) = (wide / sample.rate, self.around.gap);
                let outward = [across * sample.first[1], -across * sample.first[0]];
                let keep = self.margin.max(gap + wide.abs());
                self.around.nearness(leg, p, keep, |near, away| {
                    let inside = (near - (keep - self.margin)).max(0.0);
                    let clearer = outward[0] * away[0] + outward[1] * away[1];
                    let into_gap = (near - (keep - gap) - clearer).max(0.0);
                    cost += NEARNESS_COST * inside * inside + GAP_COST * into_gap * into_gap;
                    let steep = NEARNESS_COST * inside + GAP_COST * into_gap;
                    for a in 0..2 {
                        slope[a] -= 2.0 * steep * away[a];
                        by_outward[a] -= 2.0 * GAP_COST * into_gap * away[a];
                    }
                });
                // by the meter, so that a curve gains nothing from passing with
                // fewer of its samples there
                let length = sample.length;
                time += cost * length;
                self.near_cost[at] = cost;
                self.by_place[at] = slope.map(|by| by * length);
                // a turn driven harder, or turned to face elsewhere, moves the
                // robot too; that a corner's direction turns as the curve moves
                // past it is left out
                let [x, y] = by_outward.map(|by| by * length / sample.rate);
                let by_wide = x * sample.first[1] - y * sample.first[0];
                self.by_turning[at] = if turning.abs() < most {
                    self.wide_s2 * by_wide
                } else {
                    0.0
                };
                let turn = across * (x * sample.first[0] + y * sample.first[1]) / sample.rate;
                self.by_facing[at] = [-turn * sample.first[1], turn * sample.first[0]];
            }
        }
        time
    }

    /// The derivatives by every tangent, and by every knot's point, of the
    /// time [`Self::time`] last gave.
    fn gradient(&mut self, out: &mut [[[f64; 2]; 2]], points: &mut [[f64; 2]]) {
        let count = self.legs.len() * SAMPLES;
        self.by_backward.fill(0.0);
        self.by_forward.fill(0.0);
        self.by_curvature.fill(0.0);
        for i in 0..count {
            let before = self.backward[i].0.sqrt();
            let after = self.backward[i + 1].0.sqrt();
            let sum = (before + after).max(1e-9);
            self.by_length[i] = 2.0 / sum + self.near_cost[i];
            let by_speed = -2.0 * self.samples[i].length / (sum * sum);
            if before > 1e-9 {
                self.by_backward[i] += by_speed * 0.5 / before;
            }
            if after > 1e-9 {
                self.by_backward[i + 1] += by_speed * 0.5 / after;
            }
            let by_turning = self.by_turning[i];
            if by_turning != 0.0 {
                let curvature = self.samples[i].curvature;
                let speed2 = 0.5 * (self.backward[i].0 + self.backward[i + 1].0);
                self.by_curvature[i] += by_turning * speed2;
                self.by_backward[i] += 0.5 * by_turning * curvature;
                self.by_backward[i + 1] += 0.5 * by_turning * curvature;
            }
        }
        for i in 0..=count {
            let share = self.by_backward[i];
            if share == 0.0 {
                continue;
            }
            if self.backward[i].1 {
                let sample = self.samples[i];
                let [by_w, by_length, by_curvature] = reach_gradient(
                    self.backward[i + 1].0,
                    sample.length,
                    sample.curvature.abs(),
                    &self.legs[i / SAMPLES],
                );
                self.by_backward[i + 1] += share * by_w;
                self.by_length[i] += share * by_length;
                self.by_curvature[i] += share * by_curvature * sample.curvature.signum();
            } else {
                self.by_forward[i] += share;
            }
        }
        for i in (0..=count).rev() {
            let share = self.by_forward[i];
            if share == 0.0 {
                continue;
            }
            match self.forward[i].1 {
                Bound::Reach => {
                    let sample = self.samples[i - 1];
                    let [by_w, by_length, by_curvature] = reach_gradient(
                        self.forward[i - 1].0,
                        sample.length,
                        sample.curvature.abs(),
                        &self.legs[(i - 1) / SAMPLES],
                    );
                    self.by_forward[i - 1] += share * by_w;
                    self.by_length[i - 1] += share * by_length;
                    self.by_curvature[i - 1] += share * by_curvature * sample.curvature.signum();
                }
                Bound::Curvature(at) => {
                    let k = self.samples[at].curvature;
                    let limit = self.legs[at / SAMPLES].centripetal_mps2;
                    self.by_curvature[at] -= share * limit / (k * k) * k.signum();
                }
                Bound::Speed => {}
            }
        }
        out.fill([[0.0; 2]; 2]);
        points.fill([0.0; 2]);
        for i in 0..count {
            let sample = self.samples[i];
            let b = &self.basis[i % SAMPLES];
            let leg = i / SAMPLES;
            let turn = self.by_curvature[i] / (sample.rate * sample.rate * sample.rate);
            let along = self.by_length[i] / (SAMPLES as f64 * sample.rate)
                - 3.0 * self.by_curvature[i] * sample.curvature / (sample.rate * sample.rate);
            let by_first = [
                along * sample.first[0] + turn * sample.second[1] + self.by_facing[i][0],
                along * sample.first[1] - turn * sample.second[0] + self.by_facing[i][1],
            ];
            let by_second = [-turn * sample.first[1], turn * sample.first[0]];
            let (h, by_place) = (&self.places[i % SAMPLES], self.by_place[i]);
            for a in 0..2 {
                let by = |at: usize| {
                    b[at] * by_first[a] + b[at + 4] * by_second[a] + h[at] * by_place[a]
                };
                points[leg][a] += by(0);
                out[leg][1][a] += by(1);
                points[leg + 1][a] += by(2);
                out[leg + 1][0][a] += by(3);
            }
        }
    }
}

/// The descent. Each knot whose tangent is free has three unknowns: the
/// leaving tangent in chords, and the arriving tangent's length as a share of
/// it. An added knot has two more, its point's move in chords.
struct Search<'a> {
    profile: Profile<'a>,
    /// by knot, where its unknowns start and how many it has
    unknowns: Vec<(usize, usize)>,
    /// by knot, where the route put it
    points: Vec<Point2d>,
    /// by leg, its chord as the route put it
    chords: Vec<f64>,
    scales: Vec<f64>,
    tangents: Vec<[[f64; 2]; 2]>,
    /// how long the curve takes to drive, in seconds
    drive_s: f64,
    by_tangent: Vec<[[f64; 2]; 2]>,
    by_point: Vec<[f64; 2]>,
}

impl<'a> Search<'a> {
    fn new(knots: &[Knot], legs: &'a [LegLimits], around: &'a Around<'a>) -> Self {
        let chords: Vec<f64> = knots
            .windows(2)
            .map(|pair| distance(pair[0].point, pair[1].point))
            .collect();
        let last = knots.len() - 1;
        let scales = (0..=last)
            .map(|k| {
                let before = chords[k.saturating_sub(1)];
                let after = chords[k.min(last - 1)];
                (before * after).sqrt()
            })
            .collect();
        let tangents = first_guess(knots, &chords);
        let mut unknowns = Vec::with_capacity(knots.len());
        let mut from = 0;
        for knot in knots {
            let count = match (knot.fixed, knot.added) {
                (Some(_), _) => 0,
                (None, false) => 3,
                (None, true) => 5,
            };
            unknowns.push((from, count));
            from += count;
        }
        Self {
            profile: Profile::new(knots, legs, around),
            unknowns,
            points: knots.iter().map(|knot| knot.point).collect(),
            chords,
            scales,
            drive_s: 0.0,
            by_tangent: tangents.clone(),
            by_point: vec![[0.0; 2]; knots.len()],
            tangents,
        }
    }

    /// Set the curve from the unknowns, with a tangent too long or too short
    /// brought to its bound; false where an added knot is out of bounds.
    fn place(&mut self, x: &mut [f64]) -> bool {
        for (k, &(at, count)) in self.unknowns.iter().enumerate() {
            if count == 5 {
                let (from, scale) = (self.points[k], self.scales[k]);
                self.profile.knots[k].point =
                    Point2d::new(from.x_m + scale * x[at + 3], from.y_m + scale * x[at + 4]);
            }
        }
        let knots = &self.profile.knots;
        let last = knots.len() - 1;
        let chord = |leg: usize| {
            if knots[leg].added || knots[leg + 1].added {
                distance(knots[leg].point, knots[leg + 1].point)
            } else {
                self.chords[leg]
            }
        };
        if (0..last).any(|leg| chord(leg) < SHORTEST_LEG * self.chords[leg]) {
            return false;
        }
        for (k, &(at, count)) in self.unknowns.iter().enumerate() {
            if count == 0 {
                continue;
            }
            let scale = self.scales[k];
            let bounds = |chord: f64| (SHORTEST_TANGENT * chord, LONGEST_TANGENT * chord);
            let length = scale * (x[at] * x[at] + x[at + 1] * x[at + 1]).sqrt();
            if !length.is_finite() || length <= 0.0 || !x[at + 2].is_finite() {
                return false;
            }
            let (low, high) = bounds(if k < last { chord(k) } else { chord(k - 1) });
            let kept = length.clamp(low, high);
            if kept != length {
                x[at] *= kept / length;
                x[at + 1] *= kept / length;
            }
            if k > 0 && k < last {
                let (low, high) = bounds(chord(k - 1));
                x[at + 2] = x[at + 2].clamp(low / kept, high / kept);
            }
            let share = x[at + 2];
            let leaving = [x[at] * scale, x[at + 1] * scale];
            self.tangents[k] = [[leaving[0] * share, leaving[1] * share], leaving];
        }
        true
    }

    /// The time's gradient by the unknowns.
    fn slope(&mut self, x: &[f64], out: &mut [f64]) {
        self.profile
            .gradient(&mut self.by_tangent, &mut self.by_point);
        let last = self.points.len() - 1;
        for (k, &(at, count)) in self.unknowns.iter().enumerate() {
            if count == 0 {
                continue;
            }
            let [arriving, leaving] = self.by_tangent[k];
            let scale = self.scales[k];
            let [tx, ty, share] = [x[at], x[at + 1], x[at + 2]];
            out[at] = scale * (leaving[0] + share * arriving[0]);
            out[at + 1] = scale * (leaving[1] + share * arriving[1]);
            out[at + 2] = if k > 0 && k < last {
                scale * (tx * arriving[0] + ty * arriving[1])
            } else {
                0.0
            };
            if count == 5 {
                out[at + 3] = scale * self.by_point[k][0];
                out[at + 4] = scale * self.by_point[k][1];
            }
        }
    }

    /// Descend from the curve the search holds; false where that one is out
    /// of bounds.
    fn run(&mut self) -> bool {
        let n = self.unknowns.last().map_or(0, |&(at, count)| at + count);
        let mut x = vec![0.0; n];
        for (k, &(at, count)) in self.unknowns.iter().enumerate() {
            if count == 0 {
                continue;
            }
            let [arriving, leaving] = self.tangents[k];
            let length = |t: [f64; 2]| (t[0] * t[0] + t[1] * t[1]).sqrt();
            x[at] = leaving[0] / self.scales[k];
            x[at + 1] = leaving[1] / self.scales[k];
            x[at + 2] = length(arriving) / length(leaving);
            if count == 5 {
                let (point, from) = (self.profile.knots[k].point, self.points[k]);
                x[at + 3] = (point.x_m - from.x_m) / self.scales[k];
                x[at + 4] = (point.y_m - from.y_m) / self.scales[k];
            }
        }
        if !self.place(&mut x) {
            return false;
        }
        let mut time = self.profile.time(&self.tangents);
        self.drive_s = self.profile.drive_s;
        let mut slope = vec![0.0; n];
        self.slope(&x, &mut slope);
        let mut inverse = vec![0.0; n * n];
        let reset = |inverse: &mut [f64], scale: f64| {
            inverse.fill(0.0);
            for a in 0..n {
                inverse[a * n + a] = scale;
            }
        };
        reset(&mut inverse, FIRST_SCALE);
        let mut fresh = true;
        let mut small = 0;
        let (mut from, mut from_slope) = (x.clone(), slope.clone());
        let mut step = vec![0.0; n];
        let mut turned = vec![0.0; n];
        for _ in 0..MAX_STEPS {
            for a in 0..n {
                step[a] = -dot(&inverse[a * n..(a + 1) * n], &slope);
            }
            let mut descent = dot(&step, &slope);
            if descent.is_nan() || descent >= 0.0 {
                reset(&mut inverse, FIRST_SCALE);
                for a in 0..n {
                    step[a] = -FIRST_SCALE * slope[a];
                }
                descent = dot(&step, &slope);
                fresh = true;
            }
            let largest = step.iter().fold(0.0_f64, |most, s| most.max(s.abs()));
            let mut share = if largest > LARGEST_STEP {
                LARGEST_STEP / largest
            } else {
                1.0
            };
            from.copy_from_slice(&x);
            from_slope.copy_from_slice(&slope);
            let mut taken = None;
            for _ in 0..MAX_TRIES {
                for a in 0..n {
                    x[a] = from[a] + share * step[a];
                }
                if self.place(&mut x) {
                    let tried = self.profile.time(&self.tangents);
                    if tried < time + 1e-4 * share * descent {
                        taken = Some(tried);
                        break;
                    }
                    // on to the lowest point of the parabola through the two
                    // times and the slope at the first
                    let first = share * descent;
                    let lowest = -0.5 * first / (tried - time - first);
                    share *= if lowest.is_finite() {
                        lowest.clamp(0.1, 0.5)
                    } else {
                        0.4
                    };
                    continue;
                }
                share *= 0.4;
            }
            let Some(tried) = taken else {
                x.copy_from_slice(&from);
                if fresh {
                    break;
                }
                reset(&mut inverse, 0.3 * FIRST_SCALE);
                fresh = true;
                continue;
            };
            self.slope(&x, &mut slope);
            // the BFGS update of the inverse, from the step taken and the
            // change of slope across it
            for a in 0..n {
                from[a] = x[a] - from[a];
                from_slope[a] = slope[a] - from_slope[a];
            }
            let along = dot(&from, &from_slope);
            if along > 1e-10 {
                for a in 0..n {
                    turned[a] = dot(&inverse[a * n..(a + 1) * n], &from_slope);
                }
                let grown = (1.0 + dot(&from_slope, &turned) / along) / along;
                for a in 0..n {
                    for b in 0..n {
                        inverse[a * n + b] += grown * from[a] * from[b]
                            - (turned[a] * from[b] + from[a] * turned[b]) / along;
                    }
                }
            }
            fresh = false;
            small = if time - tried < LEAST_GAIN * time {
                small + 1
            } else {
                0
            };
            time = tried;
            self.drive_s = self.profile.drive_s;
            if small >= 2 {
                break;
            }
        }
        self.place(&mut x)
    }

    /// The tangents the search ended on.
    fn shape(&self) -> Option<Vec<ShapeKnot>> {
        let vector = |t: [f64; 2]| Vector2d::new(t[0], t[1]);
        let shaped: Vec<ShapeKnot> = self
            .profile
            .knots
            .iter()
            .zip(&self.tangents)
            .map(|(knot, [arriving, leaving])| ShapeKnot {
                point: knot.point,
                arriving: vector(*arriving),
                leaving: vector(*leaving),
                added: knot.added,
            })
            .collect();
        shaped
            .iter()
            .all(|knot| {
                knot.arriving.magnitude().is_finite()
                    && knot.leaving.magnitude().is_finite()
                    && knot.point.x_m.is_finite()
                    && knot.point.y_m.is_finite()
            })
            .then_some(shaped)
    }
}

fn dot(a: &[f64], b: &[f64]) -> f64 {
    a.iter().zip(b).map(|(a, b)| a * b).sum()
}

/// Where the search starts: each free waypoint on its corner's bisector with
/// each side's own chord as its length, and each free end curving with the
/// tangent at the leg's far end.
fn first_guess(knots: &[Knot], chords: &[f64]) -> Vec<[[f64; 2]; 2]> {
    let last = knots.len() - 1;
    let unit = |k: usize| {
        [
            (knots[k + 1].point.x_m - knots[k].point.x_m) / chords[k],
            (knots[k + 1].point.y_m - knots[k].point.y_m) / chords[k],
        ]
    };
    let mut tangents = vec![[[0.0; 2]; 2]; knots.len()];
    for (k, tangent) in tangents.iter_mut().enumerate() {
        if let Some(fixed) = knots[k].fixed {
            let length = fixed.magnitude().max(1e-9);
            let side = |chord: f64| {
                let share = length.min(chord) / length;
                [fixed.dx_m * share, fixed.dy_m * share]
            };
            *tangent = [
                side(chords[k.saturating_sub(1)]),
                side(chords[k.min(last - 1)]),
            ];
        } else if k > 0 && k < last {
            let (into, out) = (unit(k - 1), unit(k));
            let mut along = [into[0] + out[0], into[1] + out[1]];
            let mut length = (along[0] * along[0] + along[1] * along[1]).sqrt();
            if length < 0.05 {
                // a full reversal turns about the waypoint, to its own side
                let side = if into[0] * out[1] - into[1] * out[0] >= 0.0 {
                    1.0
                } else {
                    -1.0
                };
                along = [-side * into[1], side * into[0]];
                length = 1.0;
            }
            let along = [along[0] / length, along[1] / length];
            *tangent = [
                along.map(|a| a * chords[k - 1]),
                along.map(|a| a * chords[k]),
            ];
        }
    }
    for (end, near, side) in [(0, 1, 0), (last, last - 1, 1)] {
        if knots[end].fixed.is_some() {
            continue;
        }
        let leg = end.min(near);
        let chord = unit(leg).map(|a| a * chords[leg]);
        let far = if knots.len() == 2 && knots[near].fixed.is_none() {
            chord
        } else {
            tangents[near][side]
        };
        let tangent = std::array::from_fn(|a| 1.5 * chord[a] - 0.5 * far[a]);
        tangents[end] = [tangent; 2];
    }
    tangents
}

#[cfg(test)]
mod tests {
    use super::*;

    fn route(points: &[(f64, f64)]) -> (Vec<Knot>, Vec<LegLimits>) {
        let last = points.len() - 1;
        let knots = points
            .iter()
            .enumerate()
            .map(|(k, &(x, y))| Knot {
                point: Point2d::new(x, y),
                fixed: None,
                speed_cap_mps: if k == 0 || k == last {
                    0.0
                } else {
                    f64::INFINITY
                },
                added: false,
            })
            .collect();
        let leg = LegLimits {
            speed_mps: 4.0,
            acceleration_mps2: 6.0,
            centripetal_mps2: 6.0,
        };
        (knots, vec![leg; last])
    }

    /// A route past a square post, with the planner's corner beside it.
    fn past_a_post() -> (Vec<Knot>, Vec<LegLimits>, Shape, [&'static [Point2d]; 3]) {
        let (mut knots, legs) = route(&[(0.0, 0.0), (2.0, 0.0), (2.55, 1.0), (2.2, 2.5)]);
        knots[2].added = true;
        let post = Shape::Rectangle {
            min: Point2d::new(1.9, 1.0),
            max: Point2d::new(2.05, 1.15),
        };
        const WAY: [Point2d; 5] = [
            Point2d { x_m: 0.0, y_m: 0.0 },
            Point2d { x_m: 2.0, y_m: 0.0 },
            Point2d { x_m: 2.6, y_m: 0.7 },
            Point2d { x_m: 2.6, y_m: 1.1 },
            Point2d { x_m: 2.2, y_m: 2.5 },
        ];
        (knots, legs, post, [&WAY[..2], &WAY[1..], &WAY[1..]])
    }

    const FIELD: (Point2d, Point2d) = (
        Point2d {
            x_m: -5.0,
            y_m: -5.0,
        },
        Point2d { x_m: 5.0, y_m: 5.0 },
    );

    #[test]
    fn the_gradient_is_the_slope_of_the_time() {
        let (mut knots, mut legs, post, ways) = past_a_post();
        knots[1].speed_cap_mps = 1.6;
        legs[1].centripetal_mps2 = 4.0;
        // outside the turn, where the robot runs wide into the gap
        let wall = Shape::Rectangle {
            min: Point2d::new(3.2, -5.0),
            max: Point2d::new(3.4, 5.0),
        };
        for (obstacle, gap) in [(&post, 0.0), (&wall, 0.3)] {
            let around = Around::new(&ways, [obstacle].into_iter(), 0.5, gap, FIELD);
            let mut search = Search::new(&knots, &legs, &around);
            let mut at = search.tangents.clone();
            at[1][0][0] *= 0.8;
            at[2][1][1] += 0.3;
            search.profile.margin = 0.1;
            assert!(search.profile.time(&at) > 0.0);
            assert!(search.profile.near_cost.iter().any(|&cost| cost > 0.0));
            let mut slope = at.clone();
            let mut by_point = search.by_point.clone();
            search.profile.gradient(&mut slope, &mut by_point);
            for k in 0..at.len() {
                for side in 0..2 {
                    for a in 0..2 {
                        let mut moved = at.clone();
                        moved[k][side][a] += 1e-6;
                        let up = search.profile.time(&moved);
                        moved[k][side][a] -= 2e-6;
                        let down = search.profile.time(&moved);
                        let measured = (up - down) / 2e-6;
                        assert!(
                            (measured - slope[k][side][a]).abs() < 1e-6,
                            "knot {k} side {side} axis {a}: {measured} against {}",
                            slope[k][side][a]
                        );
                    }
                }
            }
            for (a, slope) in by_point[2].iter().enumerate() {
                let from = search.profile.knots[2].point;
                let mut time_at = |step: f64| {
                    let point = &mut search.profile.knots[2].point;
                    *point = if a == 0 {
                        Point2d::new(from.x_m + step, from.y_m)
                    } else {
                        Point2d::new(from.x_m, from.y_m + step)
                    };
                    search.profile.time(&at)
                };
                let measured = (time_at(1e-6) - time_at(-1e-6)) / 2e-6;
                time_at(0.0);
                assert!(
                    (measured - slope).abs() < 1e-6,
                    "axis {a}: {measured} against {slope}"
                );
            }
        }
    }

    fn place(segment: &SplineSegment, u: f64) -> Point2d {
        let b = hermite(u);
        let (p, q, t0, t1) = (segment.p0, segment.p1, segment.t0, segment.t1);
        Point2d::new(
            b[0] * p.x_m + b[1] * t0.dx_m + b[2] * q.x_m + b[3] * t1.dx_m,
            b[0] * p.y_m + b[1] * t0.dy_m + b[2] * q.y_m + b[3] * t1.dy_m,
        )
    }

    #[test]
    fn a_curve_past_a_post_clears_it() {
        let (knots, legs, post, ways) = past_a_post();
        let around = Around::new(&ways, [&post].into_iter(), 0.5, 0.0, FIELD);
        let (shaped, _) = fastest_tangents(&knots, &legs, &around).unwrap();
        let points = [knots[0].point, knots[1].point, knots[3].point];
        let (curve, places) = curve_through(&shaped, &points, [None; 2]).unwrap();
        assert_eq!(places, [0, 1, 3]);
        let mut nearest = f64::INFINITY;
        for segment in curve.segments() {
            for i in 0..=200 {
                let p = place(segment, f64::from(i) / 200.0);
                nearest = nearest.min(clearance_and_direction(p, &post).0);
            }
        }
        assert!(nearest > 0.5 - 1e-6, "{nearest}");
        // from beyond the added corner, the curve goes straight on to the end
        let late = Point2d::new(2.7, 1.8);
        let (_, places) = curve_through(&shaped, &[late, points[2]], [None; 2]).unwrap();
        assert_eq!(places, [0, 1]);
        let early = Point2d::new(2.1, 0.1);
        let (_, places) = curve_through(&shaped, &[early, points[2]], [None; 2]).unwrap();
        assert_eq!(places, [0, 2]);
    }

    #[test]
    fn a_distance_grows_along_its_direction() {
        let shapes = [
            Shape::Rectangle {
                min: Point2d::new(0.0, 0.0),
                max: Point2d::new(2.0, 1.0),
            },
            Shape::Polygon {
                vertices: vec![
                    Point2d::new(0.0, 0.0),
                    Point2d::new(0.4, 1.2),
                    Point2d::new(2.0, 0.2),
                ],
            },
            Shape::Circle {
                center: Point2d::new(0.5, 0.5),
                radius_m: 0.7,
            },
        ];
        for shape in &shapes {
            for (x, y) in [
                (-0.4, 0.3),
                (0.5, 0.3),
                (2.3, 1.4),
                (1.0, -0.2),
                (0.6, 0.35),
            ] {
                let p = Point2d::new(x, y);
                let (d, [ax, ay]) = clearance_and_direction(p, shape);
                let step = 1e-4;
                let (further, _) =
                    clearance_and_direction(Point2d::new(x + step * ax, y + step * ay), shape);
                assert!((further - d - step).abs() < 1e-9, "{shape:?} at {p:?}");
            }
        }
    }

    #[test]
    fn a_corner_is_faster_shaped_than_guessed() {
        let (knots, legs) = route(&[(0.0, 0.0), (2.0, 0.0), (2.0, 2.0), (4.5, 2.4)]);
        let around = Around::nothing(legs.len());
        let mut search = Search::new(&knots, &legs, &around);
        let guess = search.tangents.clone();
        let before = search.profile.time(&guess);
        let (shaped, _) = fastest_tangents(&knots, &legs, &around).unwrap();
        let tangents: Vec<_> = shaped
            .iter()
            .map(|knot| [knot.arriving, knot.leaving].map(|tangent| [tangent.dx_m, tangent.dy_m]))
            .collect();
        let after = search.profile.time(&tangents);
        assert!(after < 0.985 * before, "{after} against {before}");
        for knot in &shaped {
            let cross =
                knot.arriving.dx_m * knot.leaving.dy_m - knot.arriving.dy_m * knot.leaving.dx_m;
            assert!(
                cross.abs() < 1e-9,
                "both sides leave along one line: {knot:?}"
            );
        }
    }

    #[test]
    fn a_fixed_tangent_and_a_straight_leg_are_left_alone() {
        let (knots, legs) = route(&[(0.0, 0.0), (3.0, 0.0)]);
        let around = Around::nothing(legs.len());
        assert!(fastest_tangents(&knots, &legs, &around).is_none());
        let (mut knots, legs) = route(&[(0.0, 0.0), (2.0, 0.0), (3.0, 1.5)]);
        let kept = Vector2d::new(1.0, 0.2);
        knots[1].fixed = Some(kept);
        let around = Around::nothing(legs.len());
        let (shaped, _) = fastest_tangents(&knots, &legs, &around).unwrap();
        assert_eq!(shaped[1].arriving, kept);
        assert_eq!(shaped[1].leaving, kept);
    }

    #[test]
    fn limits_the_profile_cannot_use_give_no_shape() {
        let (knots, mut legs) = route(&[(0.0, 0.0), (2.0, 0.0), (2.0, 2.0)]);
        let around = Around::nothing(legs.len());
        legs[0].acceleration_mps2 = f64::INFINITY;
        assert!(fastest_tangents(&knots, &legs, &around).is_none());
        legs[0].acceleration_mps2 = 0.0;
        assert!(fastest_tangents(&knots, &legs, &around).is_none());
    }

    /// The robot runs wide of a turn, so an obstacle just past the gap costs
    /// outside the turn and not inside it.
    #[test]
    fn the_gap_is_kept_from_where_a_turning_robot_runs() {
        let (knots, legs) = route(&[(0.0, 0.0), (2.0, 1.0), (4.0, 0.0)]);
        let ends: Vec<Point2d> = knots.iter().map(|knot| knot.point).collect();
        let ways: Vec<&[Point2d]> = ends.windows(2).collect();
        let arch = vec![[[1.5, 1.5]; 2], [[2.0, 0.0]; 2], [[1.5, -1.5]; 2]];
        let cost = |y: f64, wide_s2: f64| {
            let post = Shape::Circle {
                center: Point2d::new(2.0, y),
                radius_m: 0.05,
            };
            let around = Around::new(&ways, [&post].into_iter(), 0.5, 0.1, FIELD);
            let mut search = Search::new(&knots, &legs, &around);
            search.profile.wide_s2 = wide_s2;
            search.profile.time(&arch);
            search.profile.near_cost.iter().sum::<f64>()
        };
        let (outside, inside) = (1.0 + 0.66, 1.0 - 0.66);
        assert!(cost(outside, WIDE_OF_TURN_S2) > 0.0);
        assert_eq!(cost(outside, 0.0), 0.0);
        assert_eq!(cost(inside, WIDE_OF_TURN_S2), 0.0);
    }

    /// A plan that has to end on another tangent can pull its last leg to a
    /// point, where the robot would crawl. A shape that turns back by itself
    /// is drawn as it was found.
    #[test]
    fn a_leg_bent_to_a_point_is_not_drawn() {
        let shape = |leaving: Vector2d, arriving: Vector2d| {
            [0.0, 1.0].map(|x| ShapeKnot {
                point: Point2d::new(x, 0.0),
                arriving,
                leaving,
                added: false,
            })
        };
        let drawn = |shape: &[ShapeKnot; 2], end: Option<Vector2d>| {
            curve_through(shape, &shape.map(|knot| knot.point), [None, end]).is_some()
        };
        let leaving = Vector2d::new(3.0, 1.0);
        let gentle = shape(leaving, Vector2d::new(1.0, -1.0));
        assert!(!turns_back(&gentle));
        assert!(drawn(&gentle, None));
        assert!(drawn(&gentle, Some(Vector2d::new(0.5, -0.5))));
        assert!(!drawn(&gentle, Some(Vector2d::new(-0.375, 0.875))));
        let pointed = shape(leaving, Vector2d::new(3.0, -1.0));
        assert!(turns_back(&pointed));
        assert!(drawn(&pointed, None));
    }

    fn turning_leg(knots: &[(f64, f64, f64, f64, bool)]) -> Vec<ShapeKnot> {
        knots
            .iter()
            .map(|&(x, y, dx, dy, added)| ShapeKnot {
                point: Point2d::new(x, y),
                arriving: Vector2d::new(dx, dy),
                leaving: Vector2d::new(dx, dy),
                added,
            })
            .collect()
    }

    /// A robot arrives a loop past the waypoint: with a point the search added
    /// close ahead, the tangent of the leg is longer than what is left of the
    /// chord, and cutting it to that would tighten the curve.
    #[test]
    fn a_robot_handed_a_leg_on_its_own_line_keeps_the_curve() {
        let shape = turning_leg(&[
            (0.0, 0.0, 2.0, 0.0, false),
            (1.0, 0.3, 1.0, 1.0, true),
            (1.5, 2.0, 0.0, 2.0, false),
        ]);
        let first = SplineSegment {
            p0: shape[0].point,
            p1: shape[1].point,
            t0: shape[0].leaving,
            t1: shape[1].arriving,
        };
        for (along, off) in [(0.1, 0.0), (0.1, 0.02), (0.02, -0.03)] {
            let on = place(&first, along);
            let start = Point2d::new(on.x_m, on.y_m + off);
            let handed = [start, shape[2].point];
            let given = Some(shape[0].leaving);
            let (curve, places) = curve_through(&shape, &handed, [given, None]).unwrap();
            assert_eq!(places, [0, 2]);
            for i in 0..=20 {
                let u = f64::from(i) / 20.0;
                let there = place(&curve.segments()[0], u);
                let own = place(&first, along + u * (1.0 - along));
                let apart = distance(there, own);
                assert!(
                    apart <= f64::abs(off) + 0.003,
                    "{along} {off}: {apart} at {u}"
                );
            }
        }
        // any other motion gets no more than the chord that is left
        let handed = [Point2d::new(0.05, 0.0), shape[2].point];
        let other = Some(Vector2d::new(3.0, 0.5));
        let (curve, _) = curve_through(&shape, &handed, [other, None]).unwrap();
        let length = curve.segments()[0].t0.magnitude();
        assert!((length - distance(handed[0], shape[1].point)).abs() < 1e-12);
    }

    /// The end of a leg that turns back heads for the start again, so a robot
    /// at the start is beyond the lines across the curve there without having
    /// driven any of it.
    #[test]
    fn a_robot_at_the_start_of_a_leg_that_turns_back_keeps_all_of_it() {
        let shape = turning_leg(&[
            (0.0, 0.0, 0.0, 2.0, false),
            (1.5, 2.0, 2.0, 1.0, true),
            (4.0, 2.5, 2.0, 0.0, true),
            (6.0, 1.8, 0.0, -1.0, true),
            (6.0, 1.0, 0.0, -1.0, false),
        ]);
        for start in [Point2d::new(0.01, 0.05), Point2d::new(0.3, -0.2)] {
            let points = [start, shape[4].point];
            let (_, places) = curve_through(&shape, &points, [None; 2]).unwrap();
            assert_eq!(places, [0, 4]);
        }
    }

    /// The cost is by the meter driven, so a leg gains nothing from passing an
    /// obstacle with fewer or faster samples.
    #[test]
    fn a_way_inside_the_gap_costs_the_same_in_one_leg_as_in_two() {
        let wall = Shape::Rectangle {
            min: Point2d::new(-4.0, -1.55),
            max: Point2d::new(4.5, -0.55),
        };
        let cost = |points: &[(f64, f64)]| {
            let (knots, legs) = route(points);
            let ends: Vec<Point2d> = knots.iter().map(|knot| knot.point).collect();
            let ways: Vec<&[Point2d]> = ends.windows(2).collect();
            let around = Around::new(&ways, [&wall].into_iter(), 0.5, 0.1, FIELD);
            let mut search = Search::new(&knots, &legs, &around);
            let straight: Vec<_> = (0..knots.len())
                .map(|k| {
                    let side = |leg: usize| [distance(ends[leg], ends[leg + 1]), 0.0];
                    [side(k.saturating_sub(1)), side(k.min(legs.len() - 1))]
                })
                .collect();
            search.profile.time(&straight);
            let samples = search.profile.samples.iter();
            samples
                .zip(&search.profile.near_cost)
                .map(|(sample, cost)| sample.length * cost)
                .sum::<f64>()
        };
        let whole = cost(&[(-3.0, 0.0), (1.0, 0.0)]);
        // 5 cm into the 10 cm gap over 4 m
        assert!(
            (whole - 4.0 * GAP_COST * 0.05 * 0.05).abs() < 1e-6,
            "{whole}"
        );
        let split = cost(&[(-3.0, 0.0), (-2.0, 0.0), (1.0, 0.0)]);
        assert!((whole - split).abs() < 1e-6, "{whole} against {split}");
    }
}
