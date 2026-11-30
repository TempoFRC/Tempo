//! per-crossing traversal geometry for ordered terrain crossings
//! (`.cross(id, allowance)`). The replanner decomposes a segment into an ordered
//! anchor chain and stitches it with `find_path`; this module decides, for one
//! crossing, which point(s) the path threads through its terrain: minimal clip at
//! `allowance_m == 0`, deeper toward the terrain interior as the allowance (a
//! detour budget in meters) grows.

use crate::field::{Point2d, Shape};
use crate::geometry::point_in_shape;
use crate::portable_math::PortableMath;

/// One ordered terrain crossing: which terrain (index into `pack.terrain[]`) and
/// how many extra meters of detour the traversal may spend going deeper than a
/// minimal clip. `allowance_m == 0.0` is minimal clip.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Crossing {
    pub terrain_index: u32,
    pub allowance_m: f64,
    /// whether replans still thread via anchors for this crossing. Starts `true`;
    /// the Replanner clears it once the robot has physically crossed the terrain
    /// (entered any same-id copy, then exited). Without this, a mid-route replan
    /// from a post-cross pose re-anchors the route backward through the terrain,
    /// or onto the opposite alliance's mirror copy, a cross-field excursion that
    /// reads as a mirrored wrong-frame plan. The cross mask and speed
    /// caps stay active regardless of this flag, so a robot shoved back onto the
    /// terrain can still plan from where it stands.
    pub anchor: bool,
    /// a required point and optional fixed robot heading, in the planning frame.
    pub target: Option<CrossingTarget>,
}

/// a terrain crossing through a specific position. An unset heading holds the
/// heading at entry; a pose used as a target supplies its translation only.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CrossingTarget {
    pub position: Point2d,
    pub heading_rad: Option<f64>,
    pub(crate) travel_heading_rad: Option<f64>,
    pub(crate) entry_reached: bool,
    pub(crate) target_reached: bool,
}

impl CrossingTarget {
    pub fn new(position: Point2d, heading_rad: Option<f64>) -> Self {
        Self {
            position,
            heading_rad,
            travel_heading_rad: None,
            entry_reached: false,
            target_reached: false,
        }
    }

    pub fn is_valid(&self) -> bool {
        self.position.x_m.is_finite()
            && self.position.y_m.is_finite()
            && self.heading_rad.map_or(true, f64::is_finite)
    }

    /// the straight travel direction is independent of the robot's facing.
    pub(crate) fn direction(&self, from: Point2d, to: Point2d) -> f64 {
        self.travel_heading_rad
            .unwrap_or_else(|| (to.y_m - from.y_m).atan2_p(to.x_m - from.x_m))
    }
}

/// straight entry, target and exit between support planes normal to travel.
/// Expanding the terrain's projection by the body radius keeps the entire
/// footprint clear at both endpoints, including oblique and grazing crossings.
pub(crate) fn targeted_crossing_vias(
    target: &CrossingTarget,
    from: Point2d,
    to: Point2d,
    shape: &Shape,
    reach_m: f64,
) -> Option<[Point2d; 3]> {
    let (at, lo, hi) = support_span(target, from, to, shape)?;
    let clearance = reach_m.max(0.0) + EDGE_MARGIN_M;
    Some([at(lo - clearance), target.position, at(hi + clearance)])
}

/// The point a targeted crossing is complete past: just beyond the far
/// support plane of the terrain along the crossing's line. A crossing is
/// measured at the robot's center, so this is the far edge itself, without
/// the body reach the planned exit of [`targeted_crossing_vias`] keeps.
pub(crate) fn targeted_crossing_far_edge(
    target: &CrossingTarget,
    from: Point2d,
    to: Point2d,
    shape: &Shape,
) -> Option<Point2d> {
    let (at, _, hi) = support_span(target, from, to, shape)?;
    Some(at(hi + EDGE_MARGIN_M))
}

/// How far past a support plane a crossing point sits, so a center on the
/// point is off the terrain's edge.
const EDGE_MARGIN_M: f64 = 0.02;

/// The terrain's projection onto the crossing's line through the target:
/// the point at a signed distance along the line, and the near and far
/// support planes as distances from the target.
fn support_span(
    target: &CrossingTarget,
    from: Point2d,
    to: Point2d,
    shape: &Shape,
) -> Option<(impl Fn(f64) -> Point2d, f64, f64)> {
    if !target.is_valid() || !point_in_shape(target.position, shape) {
        return None;
    }
    let direction = target.direction(from, to);
    let (dy, dx) = direction.sin_cos_p();
    let p = target.position;
    let project = |v: Point2d| (v.x_m - p.x_m) * dx + (v.y_m - p.y_m) * dy;
    let bounds = |vertices: &[Point2d]| {
        vertices
            .iter()
            .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), v| {
                let t = project(*v);
                (lo.min(t), hi.max(t))
            })
    };
    let (lo, hi) = match shape {
        Shape::Rectangle { min, max } => bounds(&[
            *min,
            Point2d::new(min.x_m, max.y_m),
            *max,
            Point2d::new(max.x_m, min.y_m),
        ]),
        Shape::Circle { center, radius_m } => {
            let t = project(*center);
            (t - radius_m, t + radius_m)
        }
        Shape::Polygon { vertices } => bounds(vertices),
    };
    if !lo.is_finite() || !hi.is_finite() || hi - lo <= 1e-9 {
        return None;
    }
    Some((
        move |t: f64| Point2d::new(p.x_m + dx * t, p.y_m + dy * t),
        lo,
        hi,
    ))
}

/// Choose a shorter approach with less turning around the straight crossing.
/// each radian of approach/departure bend costs one body radius in addition
/// to the anchor-chain length. Candidates must clear the complete approach,
/// crossing and departure. Feasible candidates outrank an obstructed base;
/// the leg direction remains the fallback when no candidate is admitted.
pub(crate) fn aligned_targeted_crossing_vias(
    target: &CrossingTarget,
    from: Point2d,
    to: Point2d,
    shape: &Shape,
    reach_m: f64,
    mut admits: impl FnMut([Point2d; 3]) -> bool,
) -> Option<[Point2d; 3]> {
    use crate::geometry::distance;
    use std::f64::consts::{FRAC_PI_2, PI};

    let base = targeted_crossing_vias(target, from, to, shape, reach_m)?;
    if target.travel_heading_rad.is_some() || target.entry_reached || target.target_reached {
        return Some(base);
    }
    let direction = target.direction(from, to);
    let score = |points: [Point2d; 3], angle: f64| {
        let [entry, _, exit] = points;
        let bend = |a: Point2d, b: Point2d| {
            if distance(a, b) <= 1e-9 {
                0.0
            } else {
                crate::field::wrap_pi((b.y_m - a.y_m).atan2_p(b.x_m - a.x_m) - angle).abs()
            }
        };
        distance(from, entry)
            + distance(entry, exit)
            + distance(exit, to)
            + reach_m.max(0.0) * (bend(from, entry) + bend(exit, to))
    };
    let mut best = (direction, base, score(base, direction));
    let mut best_admitted = admits(base);
    let mut consider = |angle: f64, best: &mut (f64, [Point2d; 3], f64)| {
        if crate::field::wrap_pi(angle - direction).abs() >= FRAC_PI_2 {
            return;
        }
        let fixed = CrossingTarget {
            travel_heading_rad: Some(angle),
            ..*target
        };
        let Some(points) = targeted_crossing_vias(&fixed, from, to, shape, reach_m) else {
            return;
        };
        let cost = score(points, angle);
        if (!best_admitted || cost < best.2 - 1e-9) && admits(points) {
            *best = (angle, points, cost);
            best_admitted = true;
        }
    };
    for angle in [
        (target.position.y_m - from.y_m).atan2_p(target.position.x_m - from.x_m),
        (to.y_m - target.position.y_m).atan2_p(to.x_m - target.position.x_m),
    ] {
        consider(angle, &mut best);
    }
    // face normals include the projection-width minima of rectangular and
    // polygonal terrain, which an angular grid can step over.
    match shape {
        Shape::Rectangle { .. } => {
            for i in 0..4 {
                consider(i as f64 * FRAC_PI_2, &mut best);
            }
        }
        Shape::Polygon { vertices } => {
            for (a, b) in vertices.iter().zip(vertices.iter().cycle().skip(1)) {
                let normal = (b.y_m - a.y_m).atan2_p(b.x_m - a.x_m) + FRAC_PI_2;
                consider(normal, &mut best);
                consider(normal + PI, &mut best);
            }
        }
        Shape::Circle { .. } => {}
    }
    let mut step = PI / 12.0;
    for i in -5..=5 {
        consider(direction + i as f64 * step, &mut best);
    }
    for _ in 0..5 {
        step *= 0.5;
        let angle = best.0;
        consider(angle - step, &mut best);
        consider(angle + step, &mut best);
    }
    Some(best.1)
}

/// ordered anchor point(s) the path should thread through for one crossing, given
/// the current leg from `from` toward `to`. Two points when the straight leg
/// already traverses the terrain (entry + exit); one via otherwise (minimal clip,
/// deepened by `allowance_m`).
pub fn crossing_vias(from: Point2d, to: Point2d, shape: &Shape, allowance_m: f64) -> Vec<Point2d> {
    if let Some((entry, exit)) = segment_shape_intersection(from, to, shape) {
        // a single inside sample (a strip thinner than the 1/200 stride) is
        // one anchor; two coincident ones would make a zero-length leg.
        if entry == exit {
            return vec![entry];
        }
        return vec![entry, exit];
    }
    let base = closest_boundary_point(from, to, shape);
    if allowance_m <= 0.0 {
        return vec![base];
    }
    let ctr = shape_centroid(shape);
    let (dx, dy) = (ctr.x_m - base.x_m, ctr.y_m - base.y_m);
    let to_ctr = (dx * dx + dy * dy).sqrt();
    if to_ctr <= 1e-9 {
        return vec![base];
    }
    // round-trip detour off the direct leg is ~2x the depth; spend at most the
    // allowance, and never push past the centroid.
    let reach = (allowance_m * 0.5).min(to_ctr);
    vec![Point2d::new(
        base.x_m + dx / to_ctr * reach,
        base.y_m + dy / to_ctr * reach,
    )]
}

/// interior samples per leg for the crossing scans: 201 points, one every
/// 1/200 of the leg.
const SCAN_STEPS: usize = 200;

/// the `i`th of the 201 samples along `from`->`to`. One expression for every
/// scan, so an anchor is the same bits whichever scan found it.
#[inline]
fn sample_at(from: Point2d, to: Point2d, i: usize) -> Point2d {
    let t = i as f64 / SCAN_STEPS as f64;
    Point2d::new(
        from.x_m + (to.x_m - from.x_m) * t,
        from.y_m + (to.y_m - from.y_m) * t,
    )
}

/// the inclusive range of sample indices that can lie inside `shape` at all:
/// a point outside the shape's bounding box is outside the shape, so only the
/// samples whose parameter puts them in that box (padded by 1e-6 m, then
/// widened by one stride each side, so rounding cannot drop a sample) are
/// worth testing. `None` when no sample can be inside. Non-finite input keeps
/// every sample, which is what a full scan would have tested.
fn candidate_samples(from: Point2d, to: Point2d, shape: &Shape) -> Option<(usize, usize)> {
    const PAD_M: f64 = 1e-6;
    let (min, max) = crate::field::shape_aabb(shape);
    let finite = [from, to, min, max]
        .iter()
        .all(|p| p.x_m.is_finite() && p.y_m.is_finite());
    if !finite {
        return Some((0, SCAN_STEPS));
    }
    let mut t0 = 0.0f64;
    let mut t1 = 1.0f64;
    for (p0, d, lo, hi) in [
        (
            from.x_m,
            to.x_m - from.x_m,
            min.x_m - PAD_M,
            max.x_m + PAD_M,
        ),
        (
            from.y_m,
            to.y_m - from.y_m,
            min.y_m - PAD_M,
            max.y_m + PAD_M,
        ),
    ] {
        if d == 0.0 {
            if p0 < lo || p0 > hi {
                return None;
            }
            continue;
        }
        let (enter, exit) = ((lo - p0) / d, (hi - p0) / d);
        t0 = t0.max(enter.min(exit));
        t1 = t1.min(enter.max(exit));
        if t0 > t1 {
            return None;
        }
    }
    let n = SCAN_STEPS as f64;
    let first = ((t0 * n).floor() as usize).saturating_sub(1);
    let last = ((t1 * n).ceil() as usize + 1).min(SCAN_STEPS);
    Some((first, last))
}

/// Entry/exit where segment `from`->`to` first and last lie inside `shape`.
/// Sampled at 201 points so any shape works; `None` if no sample is inside.
pub(crate) fn segment_shape_intersection(
    from: Point2d,
    to: Point2d,
    shape: &Shape,
) -> Option<(Point2d, Point2d)> {
    let (lo, hi) = candidate_samples(from, to, shape)?;
    let inside = |i: usize| point_in_shape(sample_at(from, to, i), shape);
    let first = (lo..=hi).find(|&i| inside(i))?;
    let last = (first..=hi).rev().find(|&i| inside(i))?;
    Some((sample_at(from, to, first), sample_at(from, to, last)))
}

/// Existence-only form of [`segment_shape_intersection`]: same 201-point
/// sampling rule, but returns at the first inside sample. For callers that
/// only ask `.is_some()` (the per-tick crossing-progress check) the answer is
/// identical and the scan is cut short.
pub(crate) fn segment_intersects_shape_sampled(from: Point2d, to: Point2d, shape: &Shape) -> bool {
    let Some((lo, hi)) = candidate_samples(from, to, shape) else {
        return false;
    };
    (lo..=hi).any(|i| point_in_shape(sample_at(from, to, i), shape))
}

/// The point of the polyline `route` deepest inside `shape`, with its depth,
/// the distance from it to the shape's nearest edge. Read at samples at most
/// [`ROUTE_SAMPLE_M`] apart; `None` when no sample lies on the shape.
pub(crate) fn deepest_route_point(route: &[Point2d], shape: &Shape) -> Option<(Point2d, f64)> {
    let mut deepest: Option<(Point2d, f64)> = None;
    for pair in route.windows(2) {
        let length = crate::geometry::distance(pair[0], pair[1]);
        let steps = ((length / ROUTE_SAMPLE_M).ceil() as usize).max(1);
        for i in 0..=steps {
            let t = i as f64 / steps as f64;
            let p = Point2d::new(
                pair[0].x_m + (pair[1].x_m - pair[0].x_m) * t,
                pair[0].y_m + (pair[1].y_m - pair[0].y_m) * t,
            );
            if !point_in_shape(p, shape) {
                continue;
            }
            let depth = depth_in_shape(p, shape);
            if deepest.map_or(true, |(_, known)| depth > known) {
                deepest = Some((p, depth));
            }
        }
    }
    deepest
}

/// Spacing of the samples [`deepest_route_point`] reads a route at.
const ROUTE_SAMPLE_M: f64 = 0.02;

/// Distance from `p`, a point on `shape`, to the shape's nearest edge.
pub(crate) fn depth_in_shape(p: Point2d, shape: &Shape) -> f64 {
    match shape {
        Shape::Rectangle { min, max } => (p.x_m - min.x_m)
            .min(max.x_m - p.x_m)
            .min(p.y_m - min.y_m)
            .min(max.y_m - p.y_m)
            .max(0.0),
        Shape::Circle { center, radius_m } => {
            (radius_m - crate::geometry::distance(p, *center)).max(0.0)
        }
        Shape::Polygon { vertices } => (0..vertices.len())
            .map(|i| {
                let (a, b) = (vertices[i], vertices[(i + 1) % vertices.len()]);
                crate::geometry::distance(p, closest_point_on_segment(p, a, b))
            })
            .fold(f64::INFINITY, f64::min),
    }
}

/// the point on/in `shape` nearest the segment `from`->`to` (minimal clip anchor).
fn closest_boundary_point(from: Point2d, to: Point2d, shape: &Shape) -> Point2d {
    let ctr = shape_centroid(shape);
    let m = closest_point_on_segment(ctr, from, to);
    clamp_to_shape(m, shape)
}

fn shape_centroid(shape: &Shape) -> Point2d {
    match shape {
        Shape::Rectangle { min, max } => {
            Point2d::new((min.x_m + max.x_m) * 0.5, (min.y_m + max.y_m) * 0.5)
        }
        Shape::Circle { center, .. } => *center,
        Shape::Polygon { vertices } => {
            let n = vertices.len().max(1) as f64;
            let (sx, sy) = vertices
                .iter()
                .fold((0.0, 0.0), |(ax, ay), v| (ax + v.x_m, ay + v.y_m));
            Point2d::new(sx / n, sy / n)
        }
    }
}

fn clamp_to_shape(p: Point2d, shape: &Shape) -> Point2d {
    match shape {
        Shape::Rectangle { min, max } => {
            Point2d::new(p.x_m.clamp(min.x_m, max.x_m), p.y_m.clamp(min.y_m, max.y_m))
        }
        Shape::Circle { center, radius_m } => {
            let (dx, dy) = (p.x_m - center.x_m, p.y_m - center.y_m);
            let d = (dx * dx + dy * dy).sqrt();
            if d <= *radius_m || d <= 1e-9 {
                p
            } else {
                Point2d::new(
                    center.x_m + dx / d * radius_m,
                    center.y_m + dy / d * radius_m,
                )
            }
        }
        Shape::Polygon { vertices } => {
            // nearest point on any edge.
            let mut best = vertices[0];
            let mut best_d = f64::INFINITY;
            for i in 0..vertices.len() {
                let a = vertices[i];
                let b = vertices[(i + 1) % vertices.len()];
                let q = closest_point_on_segment(p, a, b);
                let d = (q.x_m - p.x_m).powi(2) + (q.y_m - p.y_m).powi(2);
                if d < best_d {
                    best_d = d;
                    best = q;
                }
            }
            best
        }
    }
}

fn closest_point_on_segment(p: Point2d, a: Point2d, b: Point2d) -> Point2d {
    let (abx, aby) = (b.x_m - a.x_m, b.y_m - a.y_m);
    let len2 = abx * abx + aby * aby;
    if len2 <= 1e-12 {
        return a;
    }
    let t = (((p.x_m - a.x_m) * abx + (p.y_m - a.y_m) * aby) / len2).clamp(0.0, 1.0);
    Point2d::new(a.x_m + abx * t, a.y_m + aby * t)
}

/// The console text for a terrain crossing (`.cross()`) that cannot be
/// planned, fails while the robot drives it, or is still owed when its leg
/// ends. Each cause is one the planner or the replanner observed; the runtime
/// names the leg (counted from 1), its target and the terrain id around it.
pub mod notice {
    use crate::field::Point2d;

    /// A point of a crossing's straight line through its target.
    #[derive(Debug, Clone, Copy, PartialEq, Eq)]
    pub enum CrossingPoint {
        Entry,
        Target,
        Exit,
    }

    impl CrossingPoint {
        fn name(self) -> &'static str {
            match self {
                Self::Entry => "entry",
                Self::Target => "target",
                Self::Exit => "exit",
            }
        }
    }

    /// What keeps the robot's body from sitting at a crossing point.
    #[derive(Debug, Clone, PartialEq)]
    pub enum Blocker {
        /// a field element closer than the body reach, by its pack id
        Obstacle(String),
        /// the field boundary closer than the body reach
        FieldWall,
        /// the body reach crosses the edge of a `stayWithin` region
        KeepIn,
        /// the point is inside a region the route avoids
        AvoidRegion,
    }

    /// Why a leg cannot be planned through one of its crossings, found by
    /// re-asking the planner's own checks after the plan failed.
    #[derive(Debug, Clone, PartialEq)]
    pub enum CrossingProblem {
        /// the target lies on no copy of the named terrain
        TargetOffTerrain,
        /// no point of the terrain is `reach_m` clear of the obstacles around it,
        /// the room the body needs to sit there at any heading
        NoRoomOnTerrain { reach_m: f64 },
        /// the body does not fit at one point of a targeted crossing's line
        NoRoomAt {
            point: CrossingPoint,
            at: Point2d,
            blocker: Blocker,
            reach_m: f64,
        },
        /// no route leads from the leg's start, or the crossing before, to the
        /// crossing's first point
        NoRouteToEntry { at: Point2d, single: bool },
        /// no route leads from the crossing's last point to the leg's target
        NoRouteFromExit { at: Point2d, single: bool },
    }

    fn point(p: Point2d) -> String {
        format!("({:.2}, {:.2})", p.x_m, p.y_m)
    }

    impl CrossingProblem {
        /// The cause in plain words.
        pub fn reason(&self) -> String {
            match self {
                Self::TargetOffTerrain => "its target is not on the terrain".to_string(),
                Self::NoRoomOnTerrain { reach_m } => format!(
                    "the robot needs {reach_m:.2} m clear around its center to sit at any heading, \
                     and no spot on the terrain has that much room from the obstacles beside it"
                ),
                Self::NoRoomAt {
                    point: which,
                    at,
                    blocker,
                    reach_m,
                } => {
                    let why = match blocker {
                        Blocker::Obstacle(id) => {
                            format!("it would come within {reach_m:.2} m of '{id}'")
                        }
                        Blocker::FieldWall => {
                            format!("it would come within {reach_m:.2} m of the field wall")
                        }
                        Blocker::KeepIn => "it would reach outside a stayWithin region".to_string(),
                        Blocker::AvoidRegion => {
                            "it is inside a region the route avoids".to_string()
                        }
                    };
                    format!(
                        "the robot does not fit at the crossing's {} {}: {why}",
                        which.name(),
                        point(*at)
                    )
                }
                Self::NoRouteToEntry { at, single } => format!(
                    "no route reaches the crossing's {} at {}",
                    if *single { "point" } else { "entry" },
                    point(*at)
                ),
                Self::NoRouteFromExit { at, single } => format!(
                    "no route leads from the crossing's {} at {} to the leg's target",
                    if *single { "point" } else { "exit" },
                    point(*at)
                ),
            }
        }
    }

    /// A plan that left its leg's crossings out because no route through
    /// them was found: the crossing's index in the leg's crossings when the
    /// leg anchors only one, and where the plan started, for the report that
    /// asks why.
    #[derive(Debug, Clone, Copy, PartialEq)]
    pub struct DroppedCrossing {
        pub index: Option<usize>,
        pub from: Point2d,
    }

    /// A crossing the robot gave up on while driving it.
    #[derive(Debug, Clone, Copy, PartialEq)]
    pub enum CrossingFailure {
        /// the heading stopped closing on the crossing's heading before the
        /// robot reached the terrain
        AlignmentStalled,
        /// the robot moved off before it had turned to the crossing's heading
        MovedBeforeAligned,
        /// the heading was off the crossing's heading on the terrain
        HeadingLeft,
        /// the robot reached the terrain `off_m` beside the crossing's line
        /// before it entered the crossing, which it enters only within
        /// 0.10 m of the crossing's line
        OffLine { off_m: f64 },
        /// the robot reached the terrain on the crossing's line and at its
        /// heading without passing through the crossing's entry
        BeforeEntry,
    }

    impl CrossingFailure {
        /// The cause in plain words.
        pub fn reason(self) -> String {
            match self {
                Self::AlignmentStalled => {
                    "the robot stopped turning toward the crossing's heading before it reached the \
                     terrain"
                        .to_string()
                }
                Self::MovedBeforeAligned => {
                    "the robot moved off before it had turned to the crossing's heading".to_string()
                }
                Self::HeadingLeft => {
                    "the robot's heading was more than 2.9 deg off the crossing's heading while it \
                     was on the terrain"
                        .to_string()
                }
                // rounded up to the centimeter, so a distance just past the
                // 0.10 m allowance never prints as 0.10 m
                Self::OffLine { off_m } => format!(
                    "the robot reached the terrain {:.2} m beside the crossing's line, more \
                     than the 0.10 m the line allows, so it never entered the crossing",
                    (off_m * 100.0 - 1e-9).ceil() / 100.0
                ),
                Self::BeforeEntry => {
                    "the robot reached the terrain without passing through the crossing's entry"
                        .to_string()
                }
            }
        }
    }

    /// How far a crossing got before its leg ended without it.
    #[derive(Debug, Clone, Copy, PartialEq)]
    pub enum CrossingShortfall {
        /// a crossing without a target: the robot's center never went onto the
        /// terrain
        NeverOnTerrain,
        /// the robot never reached the start of the crossing's line
        EntryNotReached,
        /// the robot reached the entry but not the target point
        TargetMissed,
        /// the robot passed the target but its center did not pass the
        /// terrain's far edge, which lies `by_m` past the leg's target along
        /// the line
        ExitPastEnd { by_m: f64 },
        /// the robot passed the target but its center did not pass the
        /// terrain's far edge
        ExitNotReached,
    }

    impl CrossingShortfall {
        /// The cause in plain words.
        pub fn reason(self) -> String {
            match self {
                Self::NeverOnTerrain => "the robot never drove onto the terrain".to_string(),
                Self::EntryNotReached => "the robot never reached the crossing's entry".to_string(),
                Self::TargetMissed => {
                    "the robot reached the crossing's entry but did not pass through its target"
                        .to_string()
                }
                Self::ExitPastEnd { by_m } => format!(
                    "the terrain's far edge lies {by_m:.2} m past the leg's target, and the \
                     robot's center did not pass it before the leg ended"
                ),
                Self::ExitNotReached => {
                    "the robot passed the target but its center did not pass the terrain's far edge"
                        .to_string()
                }
            }
        }
    }

    /// How a leg with a crossing still owed came to end.
    #[derive(Debug, Clone, Copy, PartialEq, Eq)]
    pub enum LegEnd {
        Arrived,
        TimedOut,
        Until,
    }

    impl LegEnd {
        fn phrase(self) -> &'static str {
            match self {
                Self::Arrived => "the leg reached its target",
                Self::TimedOut => "the leg timed out",
                Self::Until => "the leg's until condition ended it",
            }
        }
    }

    /// `leg N (target x, y): crossing 'id'`, the leg counted from 1.
    pub fn subject(leg: usize, target: Point2d, terrain: &str) -> String {
        format!(
            "leg {leg} (target {:.2}, {:.2}): crossing '{terrain}'",
            target.x_m, target.y_m
        )
    }

    /// [`subject`] for a leg whose crossings `terrains` include the one
    /// meant, when which one is not known: `one of crossings 'a', 'b'`.
    pub fn subject_among(leg: usize, target: Point2d, terrains: &[&str]) -> String {
        let named = terrains
            .iter()
            .map(|terrain| format!("'{terrain}'"))
            .collect::<Vec<_>>()
            .join(", ");
        format!(
            "leg {leg} (target {:.2}, {:.2}): one of crossings {named}",
            target.x_m, target.y_m
        )
    }

    /// A crossing the plan of a leg left out, with the leg driving on.
    pub fn dropped(subject: &str, problem: Option<&CrossingProblem>) -> String {
        match problem {
            Some(problem) => format!(
                "[Tempo] {subject} cannot be reached: {}; the leg drives to its target without \
                 crossing it",
                problem.reason()
            ),
            None => format!(
                "[Tempo] {subject} cannot be reached; the leg drives to its target without crossing \
                 it"
            ),
        }
    }

    /// [`dropped`] as a routed preview warns it, for the leg counted from 1:
    /// `Leg N: crossing 'id' cannot be reached...`, the shape of the other
    /// plan warnings, which the editor reads the leg's waypoint from.
    /// `terrains` holds the one crossing meant, or all the leg's when which
    /// one is not known.
    pub fn dropped_in_preview(
        leg: usize,
        terrains: &[&str],
        problem: Option<&CrossingProblem>,
    ) -> String {
        let named = terrains
            .iter()
            .map(|terrain| format!("'{terrain}'"))
            .collect::<Vec<_>>()
            .join(", ");
        let subject = if terrains.len() == 1 {
            format!("Leg {leg}: crossing {named}")
        } else {
            format!("Leg {leg}: one of crossings {named}")
        };
        let line = dropped(&subject, problem);
        format!("{}.", line.strip_prefix("[Tempo] ").unwrap_or(&line))
    }

    /// A targeted crossing no plan reaches, which leaves its leg without a route.
    pub fn unplannable(subject: &str, problem: &CrossingProblem) -> String {
        format!(
            "[Tempo] {subject} cannot be reached: {}; a crossing with a target has no fallback, so \
             the leg has no route",
            problem.reason()
        )
    }

    /// A crossing that failed while the robot drove it.
    pub fn failed(subject: &str, failure: CrossingFailure) -> String {
        format!(
            "[Tempo] {subject} failed: {}; the leg fails",
            failure.reason()
        )
    }

    /// A crossing still owed when its leg ended.
    pub fn incomplete(subject: &str, end: LegEnd, shortfall: CrossingShortfall) -> String {
        format!(
            "[Tempo] {subject} was not completed when {}: {}; the leg fails",
            end.phrase(),
            shortfall.reason()
        )
    }

    #[cfg(test)]
    mod tests {
        use super::*;

        #[test]
        fn a_message_names_the_leg_from_one_its_target_the_terrain_and_the_cause() {
            let subject = subject(2, Point2d::new(5.6, 5.55), "bumpLeft");
            assert_eq!(
                unplannable(
                    &subject,
                    &CrossingProblem::NoRoomAt {
                        point: CrossingPoint::Exit,
                        at: Point2d::new(5.84, 5.56),
                        blocker: Blocker::Obstacle("hub".into()),
                        reach_m: 0.55,
                    },
                ),
                "[Tempo] leg 2 (target 5.60, 5.55): crossing 'bumpLeft' cannot be reached: the robot \
                 does not fit at the crossing's exit (5.84, 5.56): it would come within 0.55 m of \
                 'hub'; a crossing with a target has no fallback, so the leg has no route"
            );
            assert_eq!(
                incomplete(
                    &subject,
                    LegEnd::Arrived,
                    CrossingShortfall::ExitPastEnd { by_m: 0.24 }
                ),
                "[Tempo] leg 2 (target 5.60, 5.55): crossing 'bumpLeft' was not completed when the \
                 leg reached its target: the terrain's far edge lies 0.24 m past the leg's target, \
                 and the robot's center did not pass it before the leg ended; the leg fails"
            );
            assert_eq!(
                dropped(
                    &subject,
                    Some(&CrossingProblem::NoRouteToEntry {
                        at: Point2d::new(4.0, 5.55),
                        single: false
                    })
                ),
                "[Tempo] leg 2 (target 5.60, 5.55): crossing 'bumpLeft' cannot be reached: no route \
                 reaches the crossing's entry at (4.00, 5.55); the leg drives to its target without \
                 crossing it"
            );
            assert_eq!(
                failed(&subject, CrossingFailure::HeadingLeft),
                "[Tempo] leg 2 (target 5.60, 5.55): crossing 'bumpLeft' failed: the robot's heading \
                 was more than 2.9 deg off the crossing's heading while it was on the terrain; the \
                 leg fails"
            );
            assert_eq!(
                failed(&subject, CrossingFailure::OffLine { off_m: 0.197 }),
                "[Tempo] leg 2 (target 5.60, 5.55): crossing 'bumpLeft' failed: the robot reached \
                 the terrain 0.20 m beside the crossing's line, more than the 0.10 m the line \
                 allows, so it never entered the crossing; the leg fails"
            );
            assert!(failed(&subject, CrossingFailure::OffLine { off_m: 0.1004 })
                .contains("reached the terrain 0.11 m beside"));
            assert_eq!(
                failed(&subject, CrossingFailure::BeforeEntry),
                "[Tempo] leg 2 (target 5.60, 5.55): crossing 'bumpLeft' failed: the robot reached \
                 the terrain without passing through the crossing's entry; the leg fails"
            );
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_deepest_route_point_is_the_one_farthest_inside_the_edge() {
        let shape = Shape::Rectangle {
            min: Point2d::new(2.0, 0.0),
            max: Point2d::new(6.0, 2.0),
        };
        let route = [Point2d::new(0.0, 1.0), Point2d::new(8.0, 1.0)];
        let (point, depth) = deepest_route_point(&route, &shape).unwrap();
        assert!((depth - 1.0).abs() < 1e-9, "{depth}");
        assert!((point.y_m - 1.0).abs() < 1e-9);
        assert!(point.x_m >= 3.0 && point.x_m <= 5.0, "{point:?}");

        let beside = [Point2d::new(0.0, 3.0), Point2d::new(8.0, 3.0)];
        assert!(deepest_route_point(&beside, &shape).is_none());
    }

    #[test]
    fn depth_is_the_distance_to_the_nearest_edge_of_every_shape() {
        let p = Point2d::new(1.0, 1.0);
        let rectangle = Shape::Rectangle {
            min: Point2d::new(0.0, 0.5),
            max: Point2d::new(4.0, 4.0),
        };
        assert!((depth_in_shape(p, &rectangle) - 0.5).abs() < 1e-12);
        let circle = Shape::Circle {
            center: Point2d::new(1.0, 2.0),
            radius_m: 3.0,
        };
        assert!((depth_in_shape(p, &circle) - 2.0).abs() < 1e-12);
        let polygon = Shape::Polygon {
            vertices: vec![
                Point2d::new(0.0, 0.0),
                Point2d::new(4.0, 0.0),
                Point2d::new(0.0, 4.0),
            ],
        };
        let expected = (4.0 - 2.0) / std::f64::consts::SQRT_2;
        assert!((depth_in_shape(p, &polygon) - expected.min(1.0)).abs() < 1e-12);
    }
    use crate::field::{Point2d, Shape};
    use crate::geometry::point_in_shape;

    fn rect(x0: f64, y0: f64, x1: f64, y1: f64) -> Shape {
        Shape::Rectangle {
            min: Point2d::new(x0, y0),
            max: Point2d::new(x1, y1),
        }
    }

    #[test]
    fn target_support_planes_cover_thin_circular_and_polygon_terrain() {
        let target = CrossingTarget::new(Point2d::new(5.0, 4.0), Some(1.0));
        for shape in [
            rect(4.999, 3.0, 5.001, 5.0),
            Shape::Circle {
                center: target.position,
                radius_m: 0.4,
            },
            Shape::Polygon {
                vertices: vec![
                    Point2d::new(4.0, 4.0),
                    Point2d::new(5.0, 3.0),
                    Point2d::new(6.0, 4.0),
                    Point2d::new(5.0, 5.0),
                ],
            },
        ] {
            let points = targeted_crossing_vias(
                &target,
                Point2d::new(1.0, 4.0),
                Point2d::new(9.0, 4.0),
                &shape,
                0.3,
            )
            .unwrap();
            assert_eq!(points[1], target.position);
            assert!(points.iter().all(|p| (p.y_m - 4.0).abs() < 1e-10));
            assert!(points[0].x_m < 4.7 && points[2].x_m > 5.3);
            assert!(!point_in_shape(points[0], &shape));
            assert!(!point_in_shape(points[2], &shape));
        }
    }

    #[test]
    fn oblique_target_endpoints_clear_the_entire_robot() {
        let shape = rect(4.0, 2.0, 6.0, 6.0);
        for i in 0..36 {
            let angle = std::f64::consts::TAU * i as f64 / 36.0;
            let (dy, dx) = angle.sin_cos();
            let target = CrossingTarget::new(Point2d::new(4.1, 2.1), None);
            let points = targeted_crossing_vias(
                &target,
                Point2d::new(4.1 - dx, 2.1 - dy),
                Point2d::new(4.1 + dx, 2.1 + dy),
                &shape,
                0.45,
            )
            .unwrap();
            for point in [points[0], points[2]] {
                assert!(crate::visibility_graph::point_shape_distance(point, &shape) >= 0.45);
            }
        }
    }

    #[test]
    fn target_validation_rejects_outside_and_nonfinite_values() {
        let shape = rect(4.0, 3.0, 6.0, 5.0);
        for target in [
            CrossingTarget::new(Point2d::new(3.0, 4.0), None),
            CrossingTarget::new(Point2d::new(f64::NAN, 4.0), None),
            CrossingTarget::new(Point2d::new(5.0, 4.0), Some(f64::INFINITY)),
        ] {
            assert!(targeted_crossing_vias(
                &target,
                Point2d::new(1.0, 4.0),
                Point2d::new(9.0, 4.0),
                &shape,
                0.3
            )
            .is_none());
        }
    }

    #[test]
    fn aligned_target_crossings_preserve_support_clearance_and_rotational_symmetry() {
        let center = Point2d::new(6.0, 4.0);
        for circle in [false, true] {
            for i in 0..24 {
                let angle = std::f64::consts::TAU * i as f64 / 24.0;
                let (dy, dx) = angle.sin_cos();
                let rotate =
                    |x, y| Point2d::new(center.x_m + x * dx - y * dy, center.y_m + x * dy + y * dx);
                let shape = if circle {
                    Shape::Circle {
                        center,
                        radius_m: 0.5,
                    }
                } else {
                    Shape::Polygon {
                        vertices: vec![
                            rotate(-0.55, -0.9),
                            rotate(0.55, -0.9),
                            rotate(0.55, 0.9),
                            rotate(-0.55, 0.9),
                        ],
                    }
                };
                let target = CrossingTarget::new(center, Some(-0.4));
                let from = rotate(-1.94, 0.207);
                let to = rotate(3.126, 2.061);
                let points =
                    aligned_targeted_crossing_vias(&target, from, to, &shape, 0.56, |_| true)
                        .unwrap();
                assert_eq!(points[1], center);
                for point in [points[0], points[2]] {
                    assert!(crate::visibility_graph::point_shape_distance(point, &shape) >= 0.56);
                }
                let turn = (points[2].y_m - points[0].y_m).atan2(points[2].x_m - points[0].x_m);
                if !circle {
                    assert!(crate::field::wrap_pi(turn - angle).abs() < 1e-8);
                }
                let mut fixed = target;
                fixed.travel_heading_rad = Some(turn);
                let continued = aligned_targeted_crossing_vias(
                    &fixed,
                    rotate(-0.2, 0.0),
                    rotate(5.0, -3.0),
                    &shape,
                    0.56,
                    |_| panic!("latched crossing cannot be reselected"),
                )
                .unwrap();
                for (a, b) in points.iter().zip(continued) {
                    assert!(crate::geometry::distance(*a, b) < 1e-8);
                }
            }
        }
    }

    #[test]
    fn target_alignment_retains_the_leg_direction_when_candidates_are_blocked() {
        let shape = rect(4.061, 1.5843, 5.19, 3.4413);
        let target = CrossingTarget::new(Point2d::new(4.626, 2.51), None);
        let from = Point2d::new(2.686, 2.717);
        let to = Point2d::new(7.752, 4.571);
        assert_eq!(
            aligned_targeted_crossing_vias(&target, from, to, &shape, 0.56, |_| false),
            targeted_crossing_vias(&target, from, to, &shape, 0.56),
        );
    }

    #[test]
    fn target_alignment_prefers_a_longer_feasible_line_to_an_obstructed_base() {
        let shape = rect(4.0, 3.0, 6.0, 5.0);
        let target = CrossingTarget::new(Point2d::new(5.0, 4.0), None);
        let from = Point2d::new(2.0, 4.0);
        let to = Point2d::new(8.0, 4.0);
        let base = targeted_crossing_vias(&target, from, to, &shape, 0.2).unwrap();
        let points = aligned_targeted_crossing_vias(&target, from, to, &shape, 0.2, |points| {
            points[0].y_m < 3.7
        })
        .unwrap();
        assert!(points[0].y_m < 3.7);
        assert_eq!(points[1], target.position);
        assert!(
            crate::geometry::distance(from, points[0])
                + crate::geometry::distance(points[0], points[2])
                + crate::geometry::distance(points[2], to)
                > crate::geometry::distance(from, base[0])
                    + crate::geometry::distance(base[0], base[2])
                    + crate::geometry::distance(base[2], to)
        );
    }

    // straight leg already passes through the box -> entry + exit, both inside.
    #[test]
    fn online_returns_entry_and_exit_inside() {
        let s = rect(4.0, 4.0, 6.0, 6.0);
        let vias = crossing_vias(Point2d::new(0.0, 5.0), Point2d::new(10.0, 5.0), &s, 0.0);
        assert_eq!(vias.len(), 2, "on-line crossing yields entry+exit");
        for v in &vias {
            assert!(point_in_shape(*v, &s), "via {:?} should be in the shape", v);
        }
        assert!(
            vias[0].x_m < vias[1].x_m,
            "entry precedes exit along travel"
        );
    }

    // off to the side, no allowance -> a single minimal-clip via touching the box.
    #[test]
    fn offline_minimal_clip_touches_shape() {
        let s = rect(4.0, 1.0, 6.0, 3.0); // below the y=5 leg
        let vias = crossing_vias(Point2d::new(0.0, 5.0), Point2d::new(10.0, 5.0), &s, 0.0);
        assert_eq!(vias.len(), 1);
        let v = vias[0];
        // on the boundary (within eps): clamped point sits on the top edge y=3.
        assert!(
            (v.y_m - 3.0).abs() < 1e-6,
            "minimal clip touches nearest edge, got {:?}",
            v
        );
    }

    // exactly one of the 201 samples lands inside a thin strip: the crossing
    // is one anchor, not two coincident ones.
    #[test]
    fn a_single_inside_sample_yields_one_via() {
        let strip = rect(5.0, 0.0, 5.01, 8.0);
        let vias = crossing_vias(Point2d::new(0.0, 4.0), Point2d::new(10.0, 4.0), &strip, 0.0);
        assert_eq!(vias.len(), 1, "{vias:?}");
        assert!(point_in_shape(vias[0], &strip));
    }

    /// the 201-sample rule, scanned in full: first and last inside sample.
    fn full_scan(from: Point2d, to: Point2d, shape: &Shape) -> Option<(Point2d, Point2d)> {
        let mut first = None;
        let mut last = None;
        for i in 0..=200 {
            let t = i as f64 / 200.0;
            let p = Point2d::new(
                from.x_m + (to.x_m - from.x_m) * t,
                from.y_m + (to.y_m - from.y_m) * t,
            );
            if point_in_shape(p, shape) {
                first.get_or_insert(p);
                last = Some(p);
            }
        }
        Some((first?, last?))
    }

    fn bits(p: Point2d) -> (u64, u64) {
        (p.x_m.to_bits(), p.y_m.to_bits())
    }

    #[test]
    fn sampled_scans_match_the_full_scan_over_seeded_legs() {
        let hexagon = Shape::Polygon {
            vertices: (0..6)
                .map(|i| {
                    let a = std::f64::consts::TAU * i as f64 / 6.0;
                    Point2d::new(6.0 + a.cos(), 4.0 + a.sin())
                })
                .collect(),
        };
        let notch = Shape::Polygon {
            vertices: vec![
                Point2d::new(8.0, 1.0),
                Point2d::new(11.0, 1.0),
                Point2d::new(11.0, 3.0),
                Point2d::new(9.5, 1.5),
                Point2d::new(8.0, 3.0),
            ],
        };
        let shapes = [
            rect(4.0, 4.0, 6.0, 6.0),
            rect(5.0, 0.0, 5.01, 8.0),
            Shape::Circle {
                center: Point2d::new(3.0, 6.0),
                radius_m: 0.75,
            },
            hexagon,
            notch,
        ];
        let mut seed = 0x5eed_1234_abcd_0001u64;
        let mut random = || {
            seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1);
            (seed >> 11) as f64 / (1u64 << 53) as f64
        };
        let mut legs: Vec<(Point2d, Point2d)> = (0..4000)
            .map(|_| {
                (
                    Point2d::new(random() * 14.0 - 1.0, random() * 10.0 - 1.0),
                    Point2d::new(random() * 14.0 - 1.0, random() * 10.0 - 1.0),
                )
            })
            .collect();
        // legs that touch an edge of a shape's box exactly, and legs that are
        // no legs at all.
        legs.extend([
            (Point2d::new(0.0, 4.0), Point2d::new(4.0, 4.0)),
            (Point2d::new(6.0, 7.0), Point2d::new(6.0, 3.0)),
            (Point2d::new(5.0, 5.0), Point2d::new(5.0, 5.0)),
            (Point2d::new(f64::NAN, 4.0), Point2d::new(10.0, 4.0)),
            (Point2d::new(0.0, 4.0), Point2d::new(f64::INFINITY, 4.0)),
            (Point2d::new(-1e300, 4.0), Point2d::new(1e300, 4.0)),
        ]);
        let mut entered = 0;
        for shape in &shapes {
            for &(from, to) in &legs {
                let want = full_scan(from, to, shape);
                let got = segment_shape_intersection(from, to, shape);
                assert_eq!(
                    got.map(|(a, b)| (bits(a), bits(b))),
                    want.map(|(a, b)| (bits(a), bits(b))),
                    "{from:?} -> {to:?} through {shape:?}"
                );
                assert_eq!(
                    segment_intersects_shape_sampled(from, to, shape),
                    want.is_some()
                );
                entered += usize::from(want.is_some());
            }
        }
        assert!(entered > 500, "{entered} legs entered a shape");
    }

    #[test]
    fn minimal_clip_and_allowance_hold_for_circles_and_concave_polygons() {
        let circle = Shape::Circle {
            center: Point2d::new(5.0, 2.0),
            radius_m: 1.0,
        };
        let notch = Shape::Polygon {
            vertices: vec![
                Point2d::new(4.0, 0.0),
                Point2d::new(7.0, 0.0),
                Point2d::new(7.0, 3.0),
                Point2d::new(5.5, 1.5),
                Point2d::new(4.0, 3.0),
            ],
        };
        let (from, to) = (Point2d::new(0.0, 5.0), Point2d::new(10.0, 5.0));
        for (shape, centroid_y) in [(&circle, 2.0), (&notch, 1.5)] {
            let clip = crossing_vias(from, to, shape, 0.0);
            assert_eq!(clip.len(), 1);
            assert_eq!(
                crate::visibility_graph::point_shape_distance(clip[0], shape),
                0.0,
                "the minimal clip touches the shape: {clip:?}"
            );
            let shallow = crossing_vias(from, to, shape, 0.5)[0];
            let deep = crossing_vias(from, to, shape, 3.0)[0];
            assert!(shallow.y_m < clip[0].y_m && deep.y_m < shallow.y_m);
            assert!(deep.y_m >= centroid_y - 1e-9, "never past the centroid");
        }
    }

    // a positive allowance drives the via deeper toward the interior; monotonic.
    #[test]
    fn allowance_deepens_toward_interior() {
        let s = rect(4.0, 1.0, 6.0, 3.0);
        let from = Point2d::new(0.0, 5.0);
        let to = Point2d::new(10.0, 5.0);
        let shallow = crossing_vias(from, to, &s, 0.5)[0];
        let deep = crossing_vias(from, to, &s, 2.0)[0];
        assert!(
            deep.y_m < shallow.y_m,
            "more allowance => deeper (smaller y) via"
        );
        assert!(
            deep.y_m >= 2.0,
            "clamped at the centroid (y=2), never past it"
        );
    }
}
