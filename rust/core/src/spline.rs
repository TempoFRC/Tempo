// spline: cubic Hermite spline fitting for smooth paths.
//
// the pathfinder produces a Vec<Point2d>: waypoints connected by straight
// lines with sharp corners at every intermediate node. Physical robots can't
// drive paths like that, a 90° turn would require infinite angular
// acceleration.
//
// this module joins cubic polynomials with matching tangent directions.
// Authored waypoints stay on the curve; automatic routing corners can be
// rounded. Adjacent segment derivatives can differ in magnitude, and
// trajectory generation normalizes them when computing velocity direction.
//
// each segment depends only on its two endpoints and tangents, so a
// waypoint edit is local and evaluation is one polynomial per segment.
//
// curvature can differ across joins. Trajectory generation enforces
// centripetal and tangential acceleration limits on the fitted curves.
//
// the math, for reference: a Hermite segment between points P0 and P1
// with tangents T0 and T1 is
//     p(u) = h00(u)·P0 + h10(u)·T0 + h01(u)·P1 + h11(u)·T1
// for u ∈ [0, 1], where the h functions are the Hermite basis polynomials:
//     h00(u) =  2u³ - 3u² + 1
//     h10(u) =   u³ - 2u² + u
//     h01(u) = -2u³ + 3u²
//     h11(u) =   u³ -  u²
//
// the basis is set up so h00(0)=1, h00(1)=0, h01(0)=0, h01(1)=1 (the curve
// hits P0 at u=0 and P1 at u=1), and h10/h11 govern the outgoing/incoming
// tangents.

use crate::field::Point2d;

// public types

/// a single segment of a spline between two waypoints.
///
/// each segment is a cubic polynomial parameterized by u ∈ [0, 1]. Evaluating
/// the segment at u=0 gives `p0`; at u=1 gives `p1`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SplineSegment {
    /// start waypoint (hit at u=0).
    pub p0: Point2d,
    /// end waypoint (hit at u=1).
    pub p1: Point2d,
    /// tangent vector at p0 (outgoing direction and magnitude).
    pub t0: Vector2d,
    /// tangent vector at p1 (incoming direction and magnitude).
    pub t1: Vector2d,
}

/// how a single spline segment is shaped, chosen per segment by the editor's
/// per-segment curve types.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum SegmentMode {
    /// Catmull-Rom smooth curve through the waypoints (the default).
    #[default]
    Smooth,
    /// a straight line between the two waypoints (chord-aligned tangents).
    Straight,
}

/// a vector in 2D. Distinct from Point2d because a vector has direction-and-
/// magnitude meaning, whereas Point2d is a position. Keeping them separate
/// lets the type system catch a point added to a point.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Vector2d {
    pub dx_m: f64,
    pub dy_m: f64,
}

impl Vector2d {
    pub fn new(dx_m: f64, dy_m: f64) -> Self {
        Self { dx_m, dy_m }
    }

    pub fn magnitude(self) -> f64 {
        (self.dx_m * self.dx_m + self.dy_m * self.dy_m).sqrt()
    }

    pub fn scale(self, factor: f64) -> Self {
        Self {
            dx_m: self.dx_m * factor,
            dy_m: self.dy_m * factor,
        }
    }
}

/// How many samples the trajectory builder takes of each segment of a
/// spline, the last sample of one segment being the first of the next.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Sampling {
    /// the same count on every segment, at least two
    Uniform(usize),
    /// each segment by its own length and turn ([`Sampling::count`]): the
    /// planner's grid, on which a route fitted through many short segments
    /// is sampled about as densely as one fitted through a few long ones
    Spaced,
}

impl From<usize> for Sampling {
    fn from(per_segment: usize) -> Self {
        Sampling::Uniform(per_segment)
    }
}

impl Sampling {
    /// the most samples a spaced segment takes
    pub(crate) const SPACED_MOST: usize = 50;
    /// the samples a short, gently turning segment takes where they are halved
    /// ([`half_intervals`])
    const SPACED_HALF: usize = Self::SPACED_MOST / 2;
    /// the fewest samples a spaced segment takes
    const SPACED_FEWEST: usize = 4;
    /// the length a spaced segment on its chord gives each sample (m)
    const SPACED_STEP_M: f64 = 0.01;
    /// the segments past which a spaced spline's segments take fewer than
    /// the most: as many as the sampling grids kept ready
    /// ([`with_sampling_basis`])
    const SPACED_PAST_SEGMENTS: usize = BASIS_SEGMENTS;

    /// The samples taken of segment `index` of `spline`.
    ///
    /// A spaced grid gives every segment [`Self::SPACED_MOST`], with two
    /// exceptions. A short, gentle segment takes [`Self::SPACED_HALF`]
    /// ([`half_intervals`]) on a route planned with the curve search
    /// ([`Spline::halving_short`]): the search adds points to a leg, whose
    /// short pieces would otherwise make its grid several times a plain
    /// leg's. The other is a
    /// spline of more than [`Self::SPACED_PAST_SEGMENTS`] segments, which a
    /// fit makes by halving a route's chords until each piece clears. There
    /// a segment that lies on its chord ([`lies_on_its_chord`]) takes one
    /// sample per [`Self::SPACED_STEP_M`] of the chord, no fewer than
    /// [`Self::SPACED_FEWEST`]: its samples and the chords between them
    /// lie on the segment at any count, so the count takes nothing from
    /// what its certificate proved. A segment that bends keeps the count
    /// its certificate split it by. So does a straight segment that meets
    /// a corner, a knot where the path's direction changes at once or a
    /// tangent vanishes: a leg facing its travel turns there standing, and
    /// the profile holds the samples either side of the turn to its time,
    /// so the stretch it crawls is one sample spacing wide. The count
    /// reads sums, products and square roots alone, so every target agrees
    /// on it.
    pub(crate) fn count_in(self, spline: &Spline, index: usize) -> usize {
        let per_segment = match self {
            Sampling::Uniform(per_segment) => return per_segment.max(2),
            Sampling::Spaced => Self::SPACED_MOST,
        };
        let segments = spline.segments();
        let segment = &segments[index];
        if spline.halves_short && half_intervals(segment).is_some() {
            return Self::SPACED_HALF;
        }
        if segments.len() <= Self::SPACED_PAST_SEGMENTS || !lies_on_its_chord(segment) {
            return per_segment;
        }
        let corner = |before: &SplineSegment, after: &SplineSegment| {
            let (a, b) = (before.t1, after.t0);
            let product = a.magnitude() * b.magnitude();
            product <= 1e-18
                || (a.dx_m * b.dy_m - a.dy_m * b.dx_m).abs() > 1e-6 * product
                || a.dx_m * b.dx_m + a.dy_m * b.dy_m < 0.0
        };
        if (index > 0 && corner(&segments[index - 1], segment))
            || (index + 1 < segments.len() && corner(segment, &segments[index + 1]))
        {
            return per_segment;
        }
        let chord = Vector2d::new(
            segment.p1.x_m - segment.p0.x_m,
            segment.p1.y_m - segment.p0.y_m,
        )
        .magnitude();
        let wanted = (chord / Self::SPACED_STEP_M).ceil();
        if wanted >= per_segment as f64 {
            per_segment
        } else {
            (wanted as usize).max(Self::SPACED_FEWEST)
        }
    }

    /// the sample index of every knot of `spline`, first to last
    pub(crate) fn knot_indices(self, spline: &Spline) -> Vec<usize> {
        let mut indices = Vec::with_capacity(spline.segment_count() + 1);
        let mut at = 0;
        indices.push(at);
        for index in 0..spline.segment_count() {
            at += self.count_in(spline, index);
            indices.push(at);
        }
        indices
    }

    /// a word naming this sampling in a key
    pub(crate) fn word(self) -> u64 {
        match self {
            Sampling::Uniform(per_segment) => per_segment as u64,
            Sampling::Spaced => u64::MAX,
        }
    }
}

/// Half the samples a spaced grid takes of a segment, for one no longer than
/// [`HALVED_SEGMENT_M`] that turns less than a quarter turn between its ends:
/// its samples then stand no further apart than a 3 m segment's do. `None`
/// for any other. The length is its control polygon's, which the curve's
/// never exceeds.
pub(crate) fn half_intervals(segment: &SplineSegment) -> Option<usize> {
    let (t0, t1) = (segment.t0, segment.t1);
    let across = Vector2d::new(
        segment.p1.x_m - segment.p0.x_m - (t0.dx_m + t1.dx_m) / 3.0,
        segment.p1.y_m - segment.p0.y_m - (t0.dy_m + t1.dy_m) / 3.0,
    );
    let polygon = (t0.magnitude() + t1.magnitude()) / 3.0 + across.magnitude();
    let onward = |a: Vector2d, b: Vector2d| a.dx_m * b.dx_m + a.dy_m * b.dy_m > 0.0;
    (polygon <= HALVED_SEGMENT_M && onward(t0, t1) && onward(t0, across) && onward(across, t1))
        .then_some(Sampling::SPACED_HALF)
}

/// The length up to which a segment may take half the
/// samples ([`half_intervals`]) (m).
const HALVED_SEGMENT_M: f64 = 1.5;

/// Whether `segment` runs along its chord from end to end without turning
/// back: both tangents point along the chord and neither is longer than
/// three chords, so its Bezier control points lie on the chord in order.
fn lies_on_its_chord(segment: &SplineSegment) -> bool {
    let chord = Vector2d::new(
        segment.p1.x_m - segment.p0.x_m,
        segment.p1.y_m - segment.p0.y_m,
    );
    let length = chord.magnitude();
    length > 1e-9
        && [segment.t0, segment.t1].iter().all(|t| {
            (t.dx_m * chord.dy_m - t.dy_m * chord.dx_m).abs() <= 1e-12 * t.magnitude() * length
                && t.dx_m * chord.dx_m + t.dy_m * chord.dy_m >= 0.0
                && t.magnitude() <= 3.0 * length
        })
}

/// a complete spline path: a sequence of segments that together cover the
/// input waypoints. `segments[i]` connects `waypoints[i]` to `waypoints[i+1]`.
///
/// Smooth joins share tangent directions. Rounded corner spans may use
/// different derivative magnitudes on either side of a join; trajectory
/// generation normalizes those derivatives when computing velocity.
#[derive(Debug, Clone)]
pub struct Spline {
    segments: Vec<SplineSegment>,
    /// Clearance-certified profile replacements: first span, span count, curve.
    /// Each keeps the actual boundary velocities and cannot increase duration.
    pub(crate) turn_merges: Vec<(usize, usize, SplineSegment)>,
    /// Whether a spaced grid gives this spline's short, gentle segments half
    /// its samples ([`half_intervals`]).
    halves_short: bool,
}

// Construction

impl Spline {
    pub(crate) fn single(segment: SplineSegment) -> Self {
        Self {
            segments: vec![segment],
            turn_merges: Vec::new(),
            halves_short: false,
        }
    }

    pub(crate) fn from_segments(segments: Vec<SplineSegment>) -> Self {
        Self {
            segments,
            turn_merges: Vec::new(),
            halves_short: false,
        }
    }

    /// This spline, its short, gentle segments given half the samples on a
    /// spaced grid where `halves` says so ([`half_intervals`]). Their
    /// clearance certificates must have split them by as many.
    pub(crate) fn halving_short(mut self, halves: bool) -> Self {
        self.halves_short = halves;
        self
    }

    /// whether a spaced grid gives its short, gentle segments half the samples
    pub(crate) fn halves_short(&self) -> bool {
        self.halves_short
    }

    pub(crate) fn held_bytes(&self) -> usize {
        self.segments.capacity() * std::mem::size_of::<SplineSegment>()
            + self.turn_merges.capacity() * std::mem::size_of::<(usize, usize, SplineSegment)>()
    }

    /// Build a Hermite spline through the given waypoints, using "Catmull-Rom"
    /// tangent estimation: each interior waypoint's tangent is parallel to
    /// the line between its neighbors, with magnitude scaled by distance.
    ///
    /// endpoint tangents point toward the adjacent waypoint (so the curve
    /// enters and exits the path smoothly, not with a zero tangent that
    /// produces a cusp).
    ///
    /// returns `None` if fewer than 2 waypoints are provided (can't make a
    /// spline out of 0 or 1 points).
    pub fn fit_catmull_rom(waypoints: &[Point2d]) -> Option<Self> {
        Self::fit_with_tangents(waypoints, &[], &[])
    }

    /// Build a spline picking a [`SegmentMode`] per segment (length
    /// `waypoints.len() - 1`; missing entries default to `Smooth`).
    ///
    /// `Smooth` segments use the Catmull-Rom tangents (same as
    /// [`fit_catmull_rom`](Self::fit_catmull_rom)); `Straight` segments set both
    /// endpoint tangents to the chord, so the cubic Hermite collapses to an exact
    /// straight line. Because each [`SplineSegment`] carries its own `t0`/`t1`,
    /// a straight segment can sit next to a smooth one (a corner, C⁰ but not
    /// C¹), exactly like a PathPlanner mixed path.
    pub fn fit_with_modes(waypoints: &[Point2d], modes: &[SegmentMode]) -> Option<Self> {
        Self::fit_with_tangents(waypoints, &[], modes)
    }

    /// the most general builder, backing the editor's curve types and its
    /// draggable Bézier-style control handles.
    ///
    /// `tangent_overrides[i] = Some(v)` replaces waypoint `i`'s Catmull-Rom
    /// tangent with `v` (a manual control handle, cubic Hermite ≅ cubic Bézier,
    /// so the handle vector is the tangent); `None` (or a missing/short slice)
    /// keeps the auto tangent. `modes[i] == Straight` then forces segment `i` to a
    /// chord line, overriding the endpoint tangents for that segment only.
    pub fn fit_with_tangents(
        waypoints: &[Point2d],
        tangent_overrides: &[Option<Vector2d>],
        modes: &[SegmentMode],
    ) -> Option<Self> {
        if waypoints.len() < 2 {
            return None;
        }
        let n = waypoints.len();
        let mut tangents = catmull_tangents(waypoints);
        for (t, ov) in tangents.iter_mut().zip(tangent_overrides.iter()) {
            if let Some(v) = ov {
                *t = *v;
            }
        }
        let mut segments = Vec::with_capacity(n - 1);
        for i in 0..n - 1 {
            let (mut t0, mut t1) = (tangents[i], tangents[i + 1]);
            if matches!(modes.get(i), Some(SegmentMode::Straight)) {
                let chord = Vector2d::new(
                    waypoints[i + 1].x_m - waypoints[i].x_m,
                    waypoints[i + 1].y_m - waypoints[i].y_m,
                );
                t0 = chord;
                t1 = chord;
            }
            segments.push(SplineSegment {
                p0: waypoints[i],
                p1: waypoints[i + 1],
                t0,
                t1,
            });
        }
        Some(Spline {
            segments,
            turn_merges: Vec::new(),
            halves_short: false,
        })
    }

    /// [`Self::fit_rounded_corners_each`] with one fraction, at most a
    /// quarter, for every corner.
    #[cfg(test)]
    pub(crate) fn fit_rounded_corners(
        waypoints: &[Point2d],
        tangent_overrides: &[Option<Vector2d>],
        modes: &[SegmentMode],
        anchors: &[usize],
        fraction: f64,
    ) -> Option<(Self, Vec<usize>)> {
        if !(0.0 < fraction && fraction <= 0.25) {
            return None;
        }
        Self::fit_rounded_corners_each(
            waypoints,
            tangent_overrides,
            modes,
            anchors,
            |_| 0.0,
            |_| fraction,
        )
        .map(|(spline, anchors, _)| (spline, anchors))
    }

    /// the least radius of curvature of the rounded corner
    /// [`Self::fit_rounded_corners_each`] makes at interior waypoint `i` with
    /// `fraction` of its shorter chord, before any shrinking for a shared
    /// chord, or `None` for a waypoint it would not round. A quadratic Bezier
    /// with legs of length `c` meeting at turn `theta` is tightest at its
    /// middle, with radius `c cos^2(theta/2) / sin(theta/2)`.
    pub(crate) fn rounded_corner_radius(
        waypoints: &[Point2d],
        i: usize,
        fraction: f64,
    ) -> Option<f64> {
        let (before, point, after) = (
            *waypoints.get(i.checked_sub(1)?)?,
            *waypoints.get(i)?,
            *waypoints.get(i + 1)?,
        );
        let incoming = Vector2d::new(point.x_m - before.x_m, point.y_m - before.y_m);
        let outgoing = Vector2d::new(after.x_m - point.x_m, after.y_m - point.y_m);
        let (a, b) = (incoming.magnitude(), outgoing.magnitude());
        if a <= 1e-6 || b <= 1e-6 {
            return None;
        }
        let (u, v) = (incoming.scale(1.0 / a), outgoing.scale(1.0 / b));
        let cos = (u.dx_m * v.dx_m + u.dy_m * v.dy_m).clamp(-1.0, 1.0);
        let half_sin = ((1.0 - cos) * 0.5).sqrt();
        (half_sin > 0.0).then(|| fraction * a.min(b) * (1.0 + cos) * 0.5 / half_sin)
    }

    /// round automatic routing corners inside their adjacent chord triangle.
    /// authored anchors and endpoints of straight segments remain spline knots.
    /// The corner at waypoint `i` cuts `fraction(i)` of its shorter chord,
    /// below one half, so two corners sharing a chord leave a straight span
    /// between them; a fraction outside that range leaves the waypoint a
    /// knot. Two corners whose straight span between them is too short to
    /// trace forward with their handles shrink together until it is.
    ///
    /// `free_curvature(i)` is the curvature (1/m) below which the velocity
    /// profile keeps the speed the robot can reach at waypoint `i`; a handle
    /// beside the corner at `i` and an automatic authored end is lengthened
    /// only where the join exceeds it by [`FREE_CURVATURE_MARGIN`], and only
    /// to bring the join down to it.
    ///
    /// Returns the spline, for each entry of `anchors` its knot index in the
    /// new spline, and for each knot the waypoint it came from: both ends
    /// of a rounded corner come from that corner.
    pub(crate) fn fit_rounded_corners_each(
        waypoints: &[Point2d],
        tangent_overrides: &[Option<Vector2d>],
        modes: &[SegmentMode],
        anchors: &[usize],
        free_curvature: impl Fn(usize) -> f64,
        fraction: impl Fn(usize) -> f64,
    ) -> Option<(Self, Vec<usize>, Vec<usize>)> {
        if waypoints.len() < 3 {
            return None;
        }
        let mut protected = vec![false; waypoints.len()];
        for &anchor in anchors {
            *protected.get_mut(anchor)? = true;
        }
        // each rounded corner's incoming and outgoing directions and its cut
        let mut corners: Vec<Option<(Vector2d, Vector2d, f64)>> = vec![None; waypoints.len()];
        for (i, corner) in corners.iter_mut().enumerate() {
            let before = modes.get(i.wrapping_sub(1)).copied().unwrap_or_default();
            let after = modes.get(i).copied().unwrap_or_default();
            if i == 0
                || i + 1 == waypoints.len()
                || protected[i]
                || before != SegmentMode::Smooth
                || after != SegmentMode::Smooth
            {
                continue;
            }
            let point = waypoints[i];
            let incoming = Vector2d::new(
                point.x_m - waypoints[i - 1].x_m,
                point.y_m - waypoints[i - 1].y_m,
            );
            let outgoing = Vector2d::new(
                waypoints[i + 1].x_m - point.x_m,
                waypoints[i + 1].y_m - point.y_m,
            );
            let (a, b) = (incoming.magnitude(), outgoing.magnitude());
            if a > 1e-6 && b > 1e-6 {
                let u = incoming.scale(1.0 / a);
                let v = outgoing.scale(1.0 / b);
                let cross = u.dx_m * v.dy_m - u.dy_m * v.dx_m;
                let fraction = fraction(i);
                if cross.abs() > 1e-6 && 0.0 < fraction && fraction < 0.5 {
                    *corner = Some((u, v, fraction * a.min(b)));
                }
            }
        }
        // the straight span two corners leave of the chord they share is a
        // Hermite segment with their handles, twice each cut, at its ends.
        // Handles within twice the span keep it traced forward with a
        // parameter speed of at least half the span's mean, well inside the
        // three times the span at which it can stop (Fritsch and Carlson,
        // SIAM J. Numer. Anal. 17(2), 1980); where a handle would pass
        // that, both cuts shrink by the factor that brings it to exactly that
        let mut scales = vec![1.0f64; waypoints.len()];
        for i in 1..waypoints.len().saturating_sub(2) {
            let (Some((_, _, first)), Some((_, _, second))) = (corners[i], corners[i + 1]) else {
                continue;
            };
            let chord = crate::geometry::distance(waypoints[i], waypoints[i + 1]);
            let longer = first.max(second);
            if longer > chord - first - second {
                let scale = chord / (longer + first + second);
                scales[i] = scales[i].min(scale);
                scales[i + 1] = scales[i + 1].min(scale);
            }
        }
        let mut points = Vec::with_capacity(waypoints.len() * 2);
        let mut tangents = Vec::with_capacity(points.capacity());
        let mut rounded_modes = Vec::with_capacity(points.capacity());
        let mut indices = vec![0; waypoints.len()];
        let mut sources = Vec::with_capacity(points.capacity());
        let mut rounded = false;
        for (i, &point) in waypoints.iter().enumerate() {
            if let Some((u, v, cut)) = corners[i] {
                let cut = if scales[i] < 1.0 {
                    cut * scales[i]
                } else {
                    cut
                };
                points.push(Point2d::new(
                    point.x_m - cut * u.dx_m,
                    point.y_m - cut * u.dy_m,
                ));
                points.push(Point2d::new(
                    point.x_m + cut * v.dx_m,
                    point.y_m + cut * v.dy_m,
                ));
                // these derivatives reproduce the quadratic Bezier
                // from the entry through the corner to the exit.
                tangents.extend([Some(u.scale(2.0 * cut)), Some(v.scale(2.0 * cut))]);
                rounded_modes.extend([SegmentMode::Smooth; 2]);
                sources.extend([i, i]);
                rounded = true;
                continue;
            }
            indices[i] = points.len();
            points.push(point);
            sources.push(i);
            tangents.push(tangent_overrides.get(i).copied().flatten());
            if i > 0 {
                rounded_modes.push(modes.get(i - 1).copied().unwrap_or_default());
            }
        }
        if !rounded {
            return None;
        }
        for (i, tangent) in tangents
            .iter_mut()
            .enumerate()
            .take(points.len() - 1)
            .skip(1)
        {
            if tangent.is_some() {
                continue;
            }
            *tangent = Some(bounded_auto_tangent(&points, i));
        }
        let mut spline = Self::fit_with_tangents(&points, &tangents, &rounded_modes)?;
        // A corner's short handle belongs to its quadratic parameterization.
        // On a longer span with a fixed turning handle at the other end, inheriting
        // that length can make the join tighter than the corner. Lengthen only
        // the span's handle until its curvature matches the corner's, bounded
        // by the span's chord. Its direction and the corner curve stay fixed;
        // the velocity profile normalizes the two parameter speeds at the join.
        for i in 0..spline.segments.len() {
            if sources[i] == sources[i + 1] {
                continue;
            }
            let starts_rounded = i > 0 && sources[i - 1] == sources[i];
            let ends_rounded = i + 2 < sources.len() && sources[i + 1] == sources[i + 2];
            let (neighbor, at_start) = match (starts_rounded, ends_rounded) {
                (true, false) => (i - 1, true),
                (false, true) => (i + 1, false),
                // Two rounded corners leave a straight span between them.
                _ => continue,
            };
            let other = sources[if at_start { i + 1 } else { i }];
            let segment = spline.segments[i];
            let tangent = if at_start { segment.t0 } else { segment.t1 };
            let turn =
                |second: Vector2d| (tangent.dx_m * second.dy_m - tangent.dy_m * second.dx_m).abs();
            let span_turn = turn(hermite_second_derivative(
                &segment,
                if at_start { 0.0 } else { 1.0 },
            ));
            let corner_turn = turn(hermite_second_derivative(
                &spline.segments[neighbor],
                if at_start { 1.0 } else { 0.0 },
            ));
            // A fixed handle at the far end sizes the span to the corner's
            // curvature. An automatic handle at an authored waypoint or a
            // route end sizes it only where the join slows the robot below
            // the speed it can reach there, and only down to the curvature
            // it takes at that speed; below that a longer handle only
            // lengthens the span. Handles at automatic graph knots remain
            // coupled to local clearance repair. Where a single turn can
            // replace the corner and the span, that turn is offered to
            // profiling in place of the inflection (`offer_rounded_turns`).
            let target_turn = if tangent_overrides.get(other).copied().flatten().is_some() {
                corner_turn
            } else {
                let authored_end = protected[other] || other == 0 || other + 1 == waypoints.len();
                let corner = spline.segments[neighbor];
                let single = if at_start {
                    single_turn(&corner, &segment)
                } else {
                    single_turn(&reversed(&corner), &reversed(&segment))
                };
                // Cross products against this tangent are curvatures times
                // the cube of its length.
                let free_turn = free_curvature(sources[neighbor]) * tangent.magnitude().powi(3);
                if !authored_end
                    || single.is_some()
                    || !(free_turn > 0.0 && span_turn > FREE_CURVATURE_MARGIN * free_turn)
                {
                    continue;
                }
                corner_turn.max(free_turn)
            };
            if span_turn > target_turn && corner_turn > 0.0 {
                let length = tangent.magnitude();
                let chord = crate::geometry::distance(segment.p0, segment.p1);
                if length < chord {
                    // The chord is parallel to this tangent, so scaling it by
                    // r divides endpoint curvature by r^2. Both sides start
                    // with the same tangent, leaving a ratio of cross products.
                    let scale = (span_turn / target_turn).sqrt().min(chord / length);
                    let mut candidate = segment;
                    if at_start {
                        candidate.t0 = tangent.scale(scale);
                    } else {
                        candidate.t1 = tangent.scale(scale);
                    }
                    // The short span's join curvature is a lower bound on its
                    // maximum. The entire longer span must stay below it.
                    if segment_curvature_within(&candidate, span_turn / length.powi(3)) {
                        spline.segments[i] = candidate;
                    }
                }
            }
        }
        Some((
            spline,
            anchors.iter().map(|&i| indices[i]).collect(),
            sources,
        ))
    }

    /// Offer a single turn in place of an automatic inflection. Clearance and
    /// curvature certify the geometry; profiling decides whether it saves time.
    pub(crate) fn offer_rounded_turns(
        &mut self,
        anchors: &[usize],
        sources: &[usize],
        mut clear: impl FnMut(&SplineSegment) -> bool,
    ) {
        let cross = |a: Vector2d, b: Vector2d| a.dx_m * b.dy_m - a.dy_m * b.dx_m;
        for knot in (1..self.segment_count()).rev() {
            if anchors.contains(&knot)
                || self
                    .turn_merges
                    .iter()
                    .any(|(first, _, _)| first.abs_diff(knot - 1) < 2)
            {
                continue;
            }
            let forward = sources[knot - 1] == sources[knot] && anchors.contains(&(knot + 1));
            let backward = sources[knot] == sources[knot + 1] && anchors.contains(&(knot - 1));
            let (corner, span) = if forward {
                (self.segments[knot - 1], self.segments[knot])
            } else if backward {
                (
                    reversed(&self.segments[knot]),
                    reversed(&self.segments[knot - 1]),
                )
            } else {
                continue;
            };
            let Some(candidate) = single_turn(&corner, &span) else {
                continue;
            };
            let candidate = if forward {
                candidate
            } else {
                reversed(&candidate)
            };
            if !clear(&candidate) {
                continue;
            }
            self.turn_merges.push((knot - 1, 2, candidate));
        }
        if !self.turn_merges.is_empty() && self.turn_merges.iter().all(|&(first, _, _)| first > 0) {
            let mut departure = self.segments[0];
            let chord = Vector2d::new(
                departure.p1.x_m - departure.p0.x_m,
                departure.p1.y_m - departure.p0.y_m,
            );
            // A stationary start knot gives the following straight a zero
            // initial derivative. Its denser samples near rest can time the
            // acceleration into a low speed cap more accurately. Both spacings
            // follow the same chord; the profile keeps only the quicker one.
            if chord.magnitude() > 1e-9
                && [departure.t0, departure.t1].iter().all(|t| {
                    cross(*t, chord).abs() <= 1e-12 * t.magnitude() * chord.magnitude()
                        && t.dx_m * chord.dx_m + t.dy_m * chord.dy_m >= 0.0
                        && t.magnitude() <= 3.0 * chord.magnitude()
                })
            {
                departure.t0 = Vector2d::new(0.0, 0.0);
                if clear(&departure) {
                    self.turn_merges.push((0, 1, departure));
                }
            }
        }
    }

    /// bound automatic handles at checked graph knots, then shorten them at
    /// segments that fail clearance or reverse between forward-directed ends.
    pub(crate) fn fit_with_local_tangent_repair(
        points: &[Point2d],
        overrides: &[Option<Vector2d>],
        modes: &[SegmentMode],
        mut clear: impl FnMut(usize, &SplineSegment) -> bool,
    ) -> Option<Self> {
        if points.len() < 3 {
            return None;
        }
        let tangents: Vec<_> = (0..points.len())
            .map(|i| {
                overrides.get(i).copied().flatten().or_else(|| {
                    (i > 0 && i + 1 < points.len()).then(|| bounded_auto_tangent(points, i))
                })
            })
            .collect();
        let adjustable: Vec<_> = (0..points.len())
            .map(|i| {
                i > 0
                    && i + 1 < points.len()
                    && overrides.get(i).copied().flatten().is_none()
                    && modes.get(i - 1).copied().unwrap_or_default() == SegmentMode::Smooth
                    && modes.get(i).copied().unwrap_or_default() == SegmentMode::Smooth
            })
            .collect();
        let mut spline = Self::fit_with_tangents(points, &tangents, modes)?;
        let valid = spline.repair_shared_tangents(&adjustable, |i, segment| {
            let automatic = overrides.get(i).copied().flatten().is_none()
                && overrides.get(i + 1).copied().flatten().is_none();
            clear(i, segment) && (!automatic || !segment_reverses_between_tangents(segment))
        });
        valid.then_some(spline)
    }

    /// split a terminal span into a curve and a monotone chord. The shared
    /// interior handle and all other spans remain fixed. The caller certifies
    /// the chord against the checked graph's endpoint approach.
    pub(crate) fn with_endpoint_chord(&self, at_start: bool, fraction: f64) -> Option<Self> {
        if !(0.0 < fraction && fraction < 1.0) {
            return None;
        }
        let i = if at_start {
            0
        } else {
            self.segment_count().checked_sub(1)?
        };
        let segment = *self.segments.get(i)?;
        let chord = Vector2d::new(
            segment.p1.x_m - segment.p0.x_m,
            segment.p1.y_m - segment.p0.y_m,
        )
        .scale(fraction);
        if !chord.magnitude().is_finite() || chord.magnitude() <= 1e-9 {
            return None;
        }
        let shared = chord.scale(2.0);
        let point = if at_start {
            Point2d::new(segment.p0.x_m + chord.dx_m, segment.p0.y_m + chord.dy_m)
        } else {
            Point2d::new(segment.p1.x_m - chord.dx_m, segment.p1.y_m - chord.dy_m)
        };
        let (first, last) = if at_start {
            (
                SplineSegment {
                    p0: segment.p0,
                    p1: point,
                    t0: chord,
                    t1: shared,
                },
                SplineSegment {
                    p0: point,
                    t0: shared,
                    ..segment
                },
            )
        } else {
            (
                SplineSegment {
                    p1: point,
                    t1: shared,
                    ..segment
                },
                SplineSegment {
                    p0: point,
                    p1: segment.p1,
                    t0: shared,
                    t1: chord,
                },
            )
        };
        let mut segments = Vec::with_capacity(self.segments.len() + 1);
        segments.extend_from_slice(&self.segments[..i]);
        segments.push(first);
        segments.push(last);
        segments.extend_from_slice(&self.segments[i + 1..]);
        Some(Self {
            segments,
            turn_merges: Vec::new(),
            halves_short: false,
        })
    }

    /// replace the handle interior knot `knot` shares between the span
    /// ending there and the span leaving it. False for a knot at either end.
    pub(crate) fn set_shared_tangent(&mut self, knot: usize, tangent: Vector2d) -> bool {
        if knot == 0 || knot >= self.segments.len() {
            return false;
        }
        self.turn_merges.clear();
        self.segments[knot - 1].t1 = tangent;
        self.segments[knot].t0 = tangent;
        true
    }

    /// Shorten selected shared handles until every segment passes its check.
    /// Knots and unselected handles remain fixed, including rounded corners.
    pub(crate) fn repair_shared_tangents(
        &mut self,
        adjustable: &[bool],
        mut clear: impl FnMut(usize, &SplineSegment) -> bool,
    ) -> bool {
        self.turn_merges.clear();
        let mut reduce = vec![false; self.segment_count() + 1];
        for round in 0..=6 {
            reduce.fill(false);
            let mut valid = true;
            for (i, segment) in self.segments.iter().enumerate() {
                if !clear(i, segment) {
                    valid = false;
                    reduce[i] = true;
                    reduce[i + 1] = true;
                }
            }
            if valid {
                return true;
            }
            if round == 6 {
                break;
            }
            let mut changed = false;
            for (i, &reduce) in reduce.iter().enumerate().take(self.segment_count()).skip(1) {
                if reduce && adjustable.get(i).copied().unwrap_or(false) {
                    let tangent = self.segments[i].t0;
                    if tangent == self.segments[i - 1].t1 && tangent.magnitude() > 1e-9 {
                        self.segments[i].t0 = tangent.scale(0.5);
                        self.segments[i - 1].t1 = self.segments[i].t0;
                        changed = true;
                    }
                }
            }
            if !changed {
                break;
            }
        }
        false
    }

    /// number of segments (= number of waypoints - 1).
    pub fn segment_count(&self) -> usize {
        self.segments.len()
    }

    /// all segments, borrowed.
    pub fn segments(&self) -> &[SplineSegment] {
        &self.segments
    }

    /// evaluate the spline at a "global parameter" in [0, segment_count].
    ///
    /// the integer part picks which segment; the fractional part is the
    /// local u ∈ [0, 1] within that segment. s=0 gives the first waypoint,
    /// s=segment_count gives the last, and s=0.5 lands halfway through the
    /// first segment.
    ///
    /// Evaluating past the end clamps to the final waypoint; evaluating
    /// below zero clamps to the first. A NaN parameter yields NaN
    /// coordinates, here and in the derivative accessors.
    pub fn evaluate(&self, s: f64) -> Point2d {
        if self.segments.is_empty() {
            // Defensive: fit_catmull_rom rejects empty input.
            return Point2d::new(0.0, 0.0);
        }
        let (segment_idx, u) = self.locate(s);
        hermite_interpolate(&self.segments[segment_idx], u)
    }

    /// evaluate the spline's tangent vector (velocity direction/magnitude)
    /// at the given global parameter.
    pub fn tangent_at(&self, s: f64) -> Vector2d {
        if self.segments.is_empty() {
            return Vector2d::new(0.0, 0.0);
        }
        let (segment_idx, u) = self.locate(s);
        hermite_tangent(&self.segments[segment_idx], u)
    }

    /// second derivative w.r.t. the spline parameter at `s`, with the same
    /// clamp/indexing convention as [`Self::tangent_at`]. At interior segment
    /// joints (integer `s`) Catmull-Rom is C¹ but not C², so this is the
    /// RIGHT-sided value (the segment `s` opens), matching `evaluate` /
    /// `tangent_at` indexing; the final `s = segment_count()` clamps to the
    /// last segment's left-sided value.
    pub fn second_derivative_at(&self, s: f64) -> Vector2d {
        if self.segments.is_empty() {
            return Vector2d::new(0.0, 0.0);
        }
        let (segment_idx, u) = self.locate(s);
        hermite_second_derivative(&self.segments[segment_idx], u)
    }

    /// position, tangent and second derivative at `s` from one segment
    /// lookup. Term for term the values of [`evaluate`](Self::evaluate),
    /// [`tangent_at`](Self::tangent_at) and
    /// [`second_derivative_at`](Self::second_derivative_at).
    pub(crate) fn evaluate_with_derivatives(&self, s: f64) -> (Point2d, Vector2d, Vector2d) {
        if self.segments.is_empty() {
            return (
                Point2d::new(0.0, 0.0),
                Vector2d::new(0.0, 0.0),
                Vector2d::new(0.0, 0.0),
            );
        }
        let (segment_idx, u) = self.locate(s);
        let segment = &self.segments[segment_idx];
        (
            hermite_interpolate(segment, u),
            hermite_tangent(segment, u),
            hermite_second_derivative(segment, u),
        )
    }

    /// [`Self::evaluate_with_derivatives`] at `s`, a parameter its caller
    /// made as segment `segment` plus a fraction under one: where `s` lies
    /// in that segment, its floor is `segment` without taking it, and
    /// [`Self::locate`] would give the same segment and local parameter.
    pub(crate) fn evaluate_with_derivatives_in(
        &self,
        segment: usize,
        s: f64,
    ) -> (Point2d, Vector2d, Vector2d) {
        if segment < self.segments.len() && s >= segment as f64 && s < (segment + 1) as f64 {
            let segment_ref = &self.segments[segment];
            let u = s - segment as f64;
            return (
                hermite_interpolate(segment_ref, u),
                hermite_tangent(segment_ref, u),
                hermite_second_derivative(segment_ref, u),
            );
        }
        self.evaluate_with_derivatives(s)
    }

    /// segment index and local parameter for a global parameter: `s` clamps
    /// to `[0, segment_count]`, its integer part picks the segment, and the
    /// end of the spline lands on the last segment at u = 1. Requires at
    /// least one segment.
    fn locate(&self, s: f64) -> (usize, f64) {
        let max_s = self.segments.len() as f64;
        let s = s.clamp(0.0, max_s);
        let mut segment_idx = s.floor() as usize;
        let mut u = s - segment_idx as f64;
        if segment_idx >= self.segments.len() {
            segment_idx = self.segments.len() - 1;
            u = 1.0;
        }
        (segment_idx, u)
    }

    /// Approximate total arc length by summing segment-by-segment sampled
    /// chord lengths. More samples = more accurate but slower.
    ///
    /// default `samples_per_segment = 20` gives sub-millimeter accuracy for
    /// typical FRC path segments (a few meters long) and is still fast:
    /// 20 evaluations per segment is cheap.
    pub fn arc_length(&self, samples_per_segment: usize) -> f64 {
        let n = samples_per_segment.max(2);
        let mut total = 0.0;
        for seg in &self.segments {
            let mut prev = hermite_interpolate(seg, 0.0);
            for i in 1..=n {
                let u = (i as f64) / (n as f64);
                let p = hermite_interpolate(seg, u);
                let dx = p.x_m - prev.x_m;
                let dy = p.y_m - prev.y_m;
                total += (dx * dx + dy * dy).sqrt();
                prev = p;
            }
        }
        total
    }
}

/// Catmull-Rom tangent at each waypoint: interior points use half the chord
/// between neighbors; endpoints point toward the adjacent waypoint (so the curve
/// enters/exits smoothly rather than with a zero-tangent cusp). Caller may
/// override individual entries (see [`Spline::fit_with_tangents`]).
fn catmull_tangents(waypoints: &[Point2d]) -> Vec<Vector2d> {
    let n = waypoints.len();
    let mut tangents = Vec::with_capacity(n);
    for i in 0..n {
        let t = if i == 0 {
            Vector2d::new(
                waypoints[1].x_m - waypoints[0].x_m,
                waypoints[1].y_m - waypoints[0].y_m,
            )
        } else if i == n - 1 {
            Vector2d::new(
                waypoints[n - 1].x_m - waypoints[n - 2].x_m,
                waypoints[n - 1].y_m - waypoints[n - 2].y_m,
            )
        } else {
            Vector2d::new(
                (waypoints[i + 1].x_m - waypoints[i - 1].x_m) * 0.5,
                (waypoints[i + 1].y_m - waypoints[i - 1].y_m) * 0.5,
            )
        };
        tangents.push(t);
    }
    tangents
}

pub(crate) fn bounded_auto_tangent(points: &[Point2d], i: usize) -> Vector2d {
    let tangent = Vector2d::new(
        (points[i + 1].x_m - points[i - 1].x_m) * 0.5,
        (points[i + 1].y_m - points[i - 1].y_m) * 0.5,
    );
    let length = tangent.magnitude();
    let limit = crate::geometry::distance(points[i - 1], points[i])
        .min(crate::geometry::distance(points[i], points[i + 1]));
    // a shared automatic Bezier handle fits within one third of either chord.
    if length > limit {
        tangent.scale(limit / length)
    } else {
        tangent
    }
}

/// How far a join's curvature must exceed the curvature the robot takes at
/// the speed it can reach before a span's automatic-end handle is lengthened
/// for it (`fit_rounded_corners_each`): the square of the corner-growth
/// speed margin, 1.2.
const FREE_CURVATURE_MARGIN: f64 = 1.44;

/// The same curve traced from its other end.
fn reversed(segment: &SplineSegment) -> SplineSegment {
    SplineSegment {
        p0: segment.p1,
        p1: segment.p0,
        t0: segment.t1.scale(-1.0),
        t1: segment.t0.scale(-1.0),
    }
}

/// The single cubic that replaces a rounded corner and the span after it
/// where the two turn opposite ways at their shared knot, keeping both outer
/// ends, the direction of the corner's entry tangent and the span's far-end
/// tangent, or `None` where no such curve turns one way and stays within the
/// span's curvature at that knot. Clearance is the caller's to certify.
fn single_turn(corner: &SplineSegment, span: &SplineSegment) -> Option<SplineSegment> {
    let cross = |a: Vector2d, b: Vector2d| a.dx_m * b.dy_m - a.dy_m * b.dx_m;
    let corner_turn = cross(corner.t1, hermite_second_derivative(corner, 1.0));
    let span_turn = cross(span.t0, hermite_second_derivative(span, 0.0));
    if !corner_turn.is_finite() || !span_turn.is_finite() || corner_turn * span_turn >= 0.0 {
        return None;
    }
    // Matching the remote endpoint's second-derivative cross product
    // preserves its curvature while the near handle changes length.
    let rhs = Vector2d::new(
        span.t0.dx_m + 3.0 * (span.p0.x_m - corner.p0.x_m),
        span.t0.dy_m + 3.0 * (span.p0.y_m - corner.p0.y_m),
    );
    let scale = cross(span.t1, rhs) / cross(span.t1, corner.t0);
    let candidate = SplineSegment {
        p0: corner.p0,
        p1: span.p1,
        t0: corner.t0.scale(scale),
        t1: span.t1,
    };
    let chord = crate::geometry::distance(candidate.p0, candidate.p1);
    if !scale.is_finite() || scale <= 0.0 || candidate.t0.magnitude() > 2.0 * chord {
        return None;
    }
    // The Bernstein coefficients of cross(v, v') bound the sign of
    // curvature on the entire cubic, so an accepted join turns one way.
    let middle = Vector2d::new(
        3.0 * (candidate.p1.x_m - candidate.p0.x_m) - candidate.t0.dx_m - candidate.t1.dx_m,
        3.0 * (candidate.p1.y_m - candidate.p0.y_m) - candidate.t0.dy_m - candidate.t1.dy_m,
    );
    if [
        cross(candidate.t0, middle),
        cross(candidate.t0, candidate.t1),
        cross(middle, candidate.t1),
    ]
    .iter()
    .any(|&n| !n.is_finite() || n * corner_turn <= 0.0)
    {
        return None;
    }
    let ceiling = span_turn.abs() / span.t0.magnitude().powi(3);
    if !segment_curvature_within(&candidate, ceiling) {
        return None;
    }
    Some(candidate)
}

/// Bound absolute curvature throughout a cubic using Bernstein coefficients.
/// For its quadratic velocity v, N = cross(v, v') is quadratic and W = v.v
/// is quartic. Their coefficient hulls bound kappa^2 = N^2 / W^3 on each
/// interval. Subdivision tightens those bounds; exhausting 32 interval
/// checks or encountering a stationary or nonfinite interval rejects it.
pub(crate) fn segment_curvature_within(segment: &SplineSegment, ceiling: f64) -> bool {
    fn split<const N: usize>(mut coefficients: [f64; N]) -> ([f64; N], [f64; N]) {
        let (mut left, mut right) = ([0.0; N], [0.0; N]);
        left[0] = coefficients[0];
        right[N - 1] = coefficients[N - 1];
        for count in (1..N).rev() {
            for i in 0..count {
                coefficients[i] = coefficients[i] * 0.5 + coefficients[i + 1] * 0.5;
            }
            left[N - count] = coefficients[0];
            right[count - 1] = coefficients[count - 1];
        }
        (left, right)
    }
    fn within(n: [f64; 3], w: [f64; 5], ceiling_sq: f64, remaining: &mut u8) -> bool {
        if *remaining == 0 {
            return false;
        }
        *remaining -= 1;
        let numerator = n.into_iter().map(f64::abs).fold(0.0, f64::max);
        let denominator = w.into_iter().fold(f64::INFINITY, f64::min);
        let bound = ceiling_sq * denominator.powi(3) * (1.0 - 64.0 * f64::EPSILON);
        let numerator_sq = numerator * numerator;
        if denominator > 0.0
            && bound > 0.0
            && bound.is_finite()
            && (numerator == 0.0 || numerator_sq > 0.0)
            && numerator_sq <= bound
        {
            return true;
        }
        if w[0] <= 0.0
            || w[4] <= 0.0
            || n[0] * n[0] > ceiling_sq * w[0].powi(3)
            || n[2] * n[2] > ceiling_sq * w[4].powi(3)
        {
            return false;
        }
        let (nl, nr) = split(n);
        let (wl, wr) = split(w);
        within(nl, wl, ceiling_sq, remaining) && within(nr, wr, ceiling_sq, remaining)
    }
    let [a, c] = [segment.t0, segment.t1];
    let b = Vector2d::new(
        3.0 * (segment.p1.x_m - segment.p0.x_m) - a.dx_m - c.dx_m,
        3.0 * (segment.p1.y_m - segment.p0.y_m) - a.dy_m - c.dy_m,
    );
    let cross = |x: Vector2d, y: Vector2d| x.dx_m * y.dy_m - x.dy_m * y.dx_m;
    let dot = |x: Vector2d, y: Vector2d| x.dx_m * y.dx_m + x.dy_m * y.dy_m;
    let n = [2.0 * cross(a, b), cross(a, c), 2.0 * cross(b, c)];
    let w = [
        dot(a, a),
        dot(a, b),
        (dot(a, c) + 2.0 * dot(b, b)) / 3.0,
        dot(b, c),
        dot(c, c),
    ];
    let ceiling_sq = ceiling * ceiling;
    ceiling > 0.0
        && ceiling_sq > 0.0
        && ceiling_sq.is_finite()
        && n.iter().chain(w.iter()).all(|value| value.is_finite())
        && within(n, w, ceiling_sq, &mut 32)
}

pub(crate) fn segment_reverses_between_tangents(segment: &SplineSegment) -> bool {
    let reverses = |delta: f64, first: f64, last: f64| {
        if delta == 0.0 || delta * first < 0.0 || delta * last < 0.0 {
            return false;
        }
        // check the minimum of each forward-directed coordinate derivative.
        // Opposing endpoint derivatives retain their required turning point.
        let sign = delta.signum();
        let (delta, first, last) = (delta * sign, first * sign, last * sign);
        let a = 3.0 * (first + last - 2.0 * delta);
        let b = 6.0 * delta - 4.0 * first - 2.0 * last;
        if a <= 0.0 {
            return false;
        }
        let t = -b / (2.0 * a);
        t > 0.0 && t < 1.0 && (a * t + b) * t + first < -1e-12
    };
    reverses(
        segment.p1.x_m - segment.p0.x_m,
        segment.t0.dx_m,
        segment.t1.dx_m,
    ) || reverses(
        segment.p1.y_m - segment.p0.y_m,
        segment.t0.dy_m,
        segment.t1.dy_m,
    )
}

// Hermite basis math

/// Whether `segment` crosses itself: a loop, as a curve whose end tangent
/// is far longer than its chord or turned against it can make. A curve that
/// bends one way and back, dips before it rises, or reverses along a line
/// to come back to its end does not cross itself and is no loop.
pub(crate) fn segment_loops(segment: &SplineSegment) -> bool {
    const STEPS: usize = 96;
    let points: Vec<Point2d> = (0..=STEPS)
        .map(|i| hermite_interpolate(segment, i as f64 / STEPS as f64))
        .collect();
    let cross = |o: Point2d, a: Point2d, b: Point2d| {
        (a.x_m - o.x_m) * (b.y_m - o.y_m) - (a.y_m - o.y_m) * (b.x_m - o.x_m)
    };
    // proper crossings of two polyline pieces that share no end
    for i in 0..STEPS {
        for j in i + 2..STEPS {
            let (a, b, c, d) = (points[i], points[i + 1], points[j], points[j + 1]);
            let d1 = cross(c, d, a);
            let d2 = cross(c, d, b);
            let d3 = cross(a, b, c);
            let d4 = cross(a, b, d);
            if d1 * d2 < 0.0 && d3 * d4 < 0.0 {
                return true;
            }
        }
    }
    false
}

/// Whether `segment` hooks: it heads forward along its chord, backward and
/// forward again (or the reverse), slows to a near stop inside (its
/// derivative under a tenth of the chord), or turns tighter than
/// `min_radius_m` inside. A waypoint bias whose tangent is long against a
/// short chord bends into such a hook, which a loop test does not see where
/// the curve never crosses itself. Leaving or arriving against the chord
/// alone, as a bias turned past a right angle from it does, is no hook.
pub(crate) fn segment_hooks(segment: &SplineSegment, min_radius_m: f64) -> bool {
    const STEPS: usize = 64;
    let chord = Vector2d::new(
        segment.p1.x_m - segment.p0.x_m,
        segment.p1.y_m - segment.p0.y_m,
    );
    let length = chord.magnitude();
    if length.is_nan() || length <= 1e-9 {
        return false;
    }
    // the Bezier controls; their derivative is a quadratic, its own a line
    let c0 = segment.p0;
    let c1 = Point2d::new(
        segment.p0.x_m + segment.t0.dx_m / 3.0,
        segment.p0.y_m + segment.t0.dy_m / 3.0,
    );
    let c2 = Point2d::new(
        segment.p1.x_m - segment.t1.dx_m / 3.0,
        segment.p1.y_m - segment.t1.dy_m / 3.0,
    );
    let c3 = segment.p1;
    let d = |a: Point2d, b: Point2d| Vector2d::new(b.x_m - a.x_m, b.y_m - a.y_m);
    let (q0, q1, q2) = (d(c0, c1), d(c1, c2), d(c2, c3));
    let mut forward = None;
    let mut turns = 0;
    (0..=STEPS).any(|i| {
        let u = i as f64 / STEPS as f64;
        let w = 1.0 - u;
        let v = Vector2d::new(
            3.0 * (w * w * q0.dx_m + 2.0 * w * u * q1.dx_m + u * u * q2.dx_m),
            3.0 * (w * w * q0.dy_m + 2.0 * w * u * q1.dy_m + u * u * q2.dy_m),
        );
        let a = Vector2d::new(
            6.0 * (w * (q1.dx_m - q0.dx_m) + u * (q2.dx_m - q1.dx_m)),
            6.0 * (w * (q1.dy_m - q0.dy_m) + u * (q2.dy_m - q1.dy_m)),
        );
        let speed = v.magnitude();
        let along = v.dx_m * chord.dx_m + v.dy_m * chord.dy_m;
        let turn = (v.dx_m * a.dy_m - v.dy_m * a.dx_m).abs();
        let interior = (0.1..=0.9).contains(&u);
        if along.abs() > 1e-9 * length * speed.max(1.0) {
            if forward.is_some_and(|forward| forward != (along > 0.0)) {
                turns += 1;
            }
            forward = Some(along > 0.0);
        }
        turns >= 2
            || (interior && speed < 0.1 * length)
            || (interior && turn > 0.0 && speed * speed * speed / turn < min_radius_m)
    })
}

/// `segment`'s point at local parameter `u` in `[0, 1]`.
pub(crate) fn segment_point(segment: &SplineSegment, u: f64) -> Point2d {
    hermite_interpolate(segment, u)
}

/// evaluate a Hermite segment at local parameter u ∈ [0, 1].
///
///   p(u) = h00·P0 + h10·T0 + h01·P1 + h11·T1
///
/// where h** are the Hermite basis functions. See the module doc comment
/// for their definitions.
#[inline]
fn hermite_interpolate(seg: &SplineSegment, u: f64) -> Point2d {
    let u2 = u * u;
    let u3 = u2 * u;
    let h00 = 2.0 * u3 - 3.0 * u2 + 1.0;
    let h10 = u3 - 2.0 * u2 + u;
    let h01 = -2.0 * u3 + 3.0 * u2;
    let h11 = u3 - u2;

    Point2d::new(
        h00 * seg.p0.x_m + h10 * seg.t0.dx_m + h01 * seg.p1.x_m + h11 * seg.t1.dx_m,
        h00 * seg.p0.y_m + h10 * seg.t0.dy_m + h01 * seg.p1.y_m + h11 * seg.t1.dy_m,
    )
}

/// evaluate the second derivative (w.r.t. u) of a Hermite segment.
///
///   p''(u) = h00''·P0 + h10''·T0 + h01''·P1 + h11''·T1
///
/// where the second derivatives of the basis functions are:
///   h00''(u) =  12u - 6
///   h10''(u) =  6u - 4
///   h01''(u) = -12u + 6
///   h11''(u) =  6u - 2
#[inline]
fn hermite_second_derivative(seg: &SplineSegment, u: f64) -> Vector2d {
    let dd_h00 = 12.0 * u - 6.0;
    let dd_h10 = 6.0 * u - 4.0;
    let dd_h01 = -12.0 * u + 6.0;
    let dd_h11 = 6.0 * u - 2.0;

    Vector2d::new(
        dd_h00 * seg.p0.x_m + dd_h10 * seg.t0.dx_m + dd_h01 * seg.p1.x_m + dd_h11 * seg.t1.dx_m,
        dd_h00 * seg.p0.y_m + dd_h10 * seg.t0.dy_m + dd_h01 * seg.p1.y_m + dd_h11 * seg.t1.dy_m,
    )
}

/// evaluate the tangent (derivative w.r.t. u) of a Hermite segment.
///
///   p'(u) = h00'·P0 + h10'·T0 + h01'·P1 + h11'·T1
///
/// where the derivatives of the basis functions are:
///   h00'(u) =  6u² - 6u
///   h10'(u) = 3u² - 4u + 1
///   h01'(u) = -6u² + 6u
///   h11'(u) = 3u² - 2u
#[inline]
fn hermite_tangent(seg: &SplineSegment, u: f64) -> Vector2d {
    let u2 = u * u;
    let d_h00 = 6.0 * u2 - 6.0 * u;
    let d_h10 = 3.0 * u2 - 4.0 * u + 1.0;
    let d_h01 = -6.0 * u2 + 6.0 * u;
    let d_h11 = 3.0 * u2 - 2.0 * u;

    Vector2d::new(
        d_h00 * seg.p0.x_m + d_h10 * seg.t0.dx_m + d_h01 * seg.p1.x_m + d_h11 * seg.t1.dx_m,
        d_h00 * seg.p0.y_m + d_h10 * seg.t0.dy_m + d_h01 * seg.p1.y_m + d_h11 * seg.t1.dy_m,
    )
}

/// Hermite coefficients at the rounded global sampling parameter.
#[derive(Clone, Copy)]
pub(crate) struct SamplingBasis {
    position: [f64; 4],
    tangent: [f64; 4],
    second: [f64; 4],
}

impl SamplingBasis {
    const fn new(u: f64) -> Self {
        let u2 = u * u;
        let u3 = u2 * u;
        Self {
            position: [
                2.0 * u3 - 3.0 * u2 + 1.0,
                u3 - 2.0 * u2 + u,
                -2.0 * u3 + 3.0 * u2,
                u3 - u2,
            ],
            tangent: [
                6.0 * u2 - 6.0 * u,
                3.0 * u2 - 4.0 * u + 1.0,
                -6.0 * u2 + 6.0 * u,
                3.0 * u2 - 2.0 * u,
            ],
            second: [
                12.0 * u - 6.0,
                6.0 * u - 4.0,
                -12.0 * u + 6.0,
                6.0 * u - 2.0,
            ],
        }
    }

    pub(crate) fn evaluate(&self, seg: &SplineSegment) -> (Point2d, Vector2d, Vector2d) {
        let apply = |h: [f64; 4]| {
            (
                h[0] * seg.p0.x_m + h[1] * seg.t0.dx_m + h[2] * seg.p1.x_m + h[3] * seg.t1.dx_m,
                h[0] * seg.p0.y_m + h[1] * seg.t0.dy_m + h[2] * seg.p1.y_m + h[3] * seg.t1.dy_m,
            )
        };
        let (x, y) = apply(self.position);
        let (dx, dy) = apply(self.tangent);
        let (ddx, ddy) = apply(self.second);
        (
            Point2d::new(x, y),
            Vector2d::new(dx, dy),
            Vector2d::new(ddx, ddy),
        )
    }
}

const BASIS_SEGMENTS: usize = 16;
const BASIS_SAMPLES: usize = crate::replanner::PROFILE_SAMPLES_PER_SEGMENT;

static SAMPLING_BASES: [[SamplingBasis; BASIS_SAMPLES]; BASIS_SEGMENTS] = {
    let empty = SamplingBasis {
        position: [0.0; 4],
        tangent: [0.0; 4],
        second: [0.0; 4],
    };
    let mut grids = [[empty; BASIS_SAMPLES]; BASIS_SEGMENTS];
    let mut segment = 0;
    while segment < BASIS_SEGMENTS {
        let mut i = 0;
        while i < BASIS_SAMPLES {
            let global = segment as f64 + i as f64 / BASIS_SAMPLES as f64;
            grids[segment][i] = SamplingBasis::new(global - segment as f64);
            i += 1;
        }
        segment += 1;
    }
    grids
};

/// The planner's first sixteen sampling grids occupy 75 KiB of read-only data.
/// Other segment indices and spacings use the indexed evaluator.
pub(crate) fn with_sampling_basis<R>(
    segment: usize,
    count: usize,
    read: impl FnOnce(Option<SegmentBasis>) -> R,
) -> R {
    let stride = match count {
        BASIS_SAMPLES => Some(1),
        _ if 2 * count == BASIS_SAMPLES => Some(2),
        _ => None,
    };
    read(stride.and_then(|stride| {
        let grid = SAMPLING_BASES.get(segment)?;
        Some(SegmentBasis { grid, stride })
    }))
}

/// One segment's sampling basis, every sample or every other one: `i / 25`
/// and `2 i / 50` are the same number, so both grids read one table.
#[derive(Clone, Copy)]
pub(crate) struct SegmentBasis {
    grid: &'static [SamplingBasis; BASIS_SAMPLES],
    stride: usize,
}

impl SegmentBasis {
    pub(crate) fn at(&self, i: usize) -> &'static SamplingBasis {
        &self.grid[i * self.stride]
    }
}

// Tests

#[cfg(test)]
mod tests {
    use super::*;
    use approx::assert_relative_eq;

    #[test]
    fn rounded_turn_merge_offers_only_a_certified_automatic_inflection() {
        let points = [
            Point2d::new(2.304, 0.729),
            Point2d::new(5.8087166478694945, 0.6955833521305052),
            Point2d::new(9.574, 1.749),
            Point2d::new(7.918, 7.061),
        ];
        for reverse in [false, true] {
            for reflect in [false, true] {
                let mut points = points.to_vec();
                if reflect {
                    for p in &mut points {
                        p.y_m = -p.y_m;
                    }
                }
                if reverse {
                    points.reverse();
                }
                let authored = if reverse { [0, 1] } else { [2, 3] };
                let (original, anchors, sources) = Spline::fit_rounded_corners_each(
                    &points,
                    &[],
                    &[],
                    &authored,
                    |_| 0.0,
                    |_| 0.25,
                )
                .unwrap();
                let mut refused = original.clone();
                let mut checks = 0;
                refused.offer_rounded_turns(&anchors, &sources, |_| {
                    checks += 1;
                    false
                });
                assert!(checks > 0);
                assert!(refused.turn_merges.is_empty());
                assert_eq!(refused.segments(), original.segments());
                let mut offered = original.clone();
                offered.offer_rounded_turns(&anchors, &sources, |_| true);
                assert_eq!(offered.segments(), original.segments());
                assert_eq!(offered.turn_merges.iter().filter(|c| c.1 == 2).count(), 1);
                let (first, _, segment) = offered.turn_merges[0];
                assert_eq!(segment.p0, original.segments()[first].p0);
                assert_eq!(segment.p1, original.segments()[first + 1].p1);
                for (&index, &knot) in authored.iter().zip(anchors.iter()) {
                    assert_eq!(offered.evaluate(knot as f64), points[index]);
                }
                let sign = if reverse ^ reflect { -1.0 } else { 1.0 };
                for step in 0..=1000 {
                    let u = step as f64 / 1000.0;
                    let v = hermite_tangent(&segment, u);
                    let a = hermite_second_derivative(&segment, u);
                    assert!(sign * (v.dx_m * a.dy_m - v.dy_m * a.dx_m) > 0.0);
                }
            }
        }
    }

    #[test]
    fn endpoint_chord_keeps_shared_handles_and_nonterminal_spans() {
        let points = [
            Point2d::new(1.0, 1.0),
            Point2d::new(3.0, 2.0),
            Point2d::new(4.0, 5.0),
            Point2d::new(6.0, 6.0),
        ];
        let spline = Spline::fit_catmull_rom(&points).unwrap();
        for at_start in [false, true] {
            for fraction in [0.25, 0.5, 0.75] {
                let split = spline.with_endpoint_chord(at_start, fraction).unwrap();
                assert_eq!(split.segment_count(), spline.segment_count() + 1);
                assert_eq!(split.evaluate(0.0), points[0]);
                assert_eq!(split.evaluate(split.segment_count() as f64), points[3]);
                for (i, &point) in points.iter().enumerate() {
                    let knot = i + usize::from((at_start && i > 0) || (!at_start && i == 3));
                    assert_eq!(split.evaluate(knot as f64), point);
                }
                for pair in split.segments.windows(2) {
                    assert_eq!(pair[0].t1, pair[1].t0);
                    assert!(pair[0].t1.magnitude() > 0.0);
                }
                let (original, offset) = if at_start { (1..3, 1) } else { (0..2, 0) };
                for i in original {
                    assert_eq!(split.segments[i + offset], spline.segments[i]);
                }
                let tail = &split.segments[if at_start { 0 } else { 3 }];
                let original = &spline.segments[if at_start { 0 } else { 2 }];
                let mut previous = 0.0;
                for i in 0..=100 {
                    let point = hermite_interpolate(tail, i as f64 / 100.0);
                    assert!(
                        crate::geometry::distance_point_to_segment(point, original.p0, original.p1)
                            < 1e-12
                    );
                    let along = crate::geometry::distance(point, tail.p0);
                    assert!(along >= previous);
                    assert!(along <= crate::geometry::distance(tail.p0, tail.p1) + 1e-12);
                    previous = along;
                }
            }
            for fraction in [0.0, 1.0, -0.1, f64::NAN, f64::INFINITY] {
                assert!(spline.with_endpoint_chord(at_start, fraction).is_none());
            }
            assert!(Spline {
                segments: Vec::new(),
                turn_merges: Vec::new(),
                halves_short: false,
            }
            .with_endpoint_chord(at_start, 0.25)
            .is_none());
            let stationary = Spline::fit_catmull_rom(&[points[0], points[0]]).unwrap();
            assert!(stationary.with_endpoint_chord(at_start, 0.25).is_none());
        }
    }

    #[test]
    fn local_tangent_repair_retains_knots_and_only_damps_adjacent_handles() {
        let points: Vec<_> = (0..6).map(|i| Point2d::new(i as f64, 0.0)).collect();
        let spline = Spline::fit_with_local_tangent_repair(&points, &[], &[], |i, segment| {
            i != 1 || segment.t0.magnitude() <= 0.3
        })
        .unwrap();
        assert_eq!(spline.segment_count(), points.len() - 1);
        for (i, &point) in points.iter().enumerate() {
            assert_eq!(spline.evaluate(i as f64), point);
        }
        for pair in spline.segments().windows(2) {
            assert_eq!(pair[0].t1, pair[1].t0);
            assert!(pair[0].t1.magnitude() > 0.0);
        }
        for i in 1..points.len() - 1 {
            assert_eq!(
                spline.segments()[i].t0,
                Vector2d::new(if i == 1 || i == 2 { 0.25 } else { 1.0 }, 0.0)
            );
        }
        assert_eq!(spline.segments()[0].t0, Vector2d::new(1.0, 0.0));
        assert_eq!(
            spline.segments().last().unwrap().t1,
            Vector2d::new(1.0, 0.0)
        );
    }

    #[test]
    fn shared_tangent_repair_keeps_clear_rounded_corners_identical() {
        let points = [
            Point2d::new(6.031, 2.868),
            Point2d::new(5.844, 0.716),
            Point2d::new(1.625, 0.825),
            Point2d::new(2.514, 6.909),
            Point2d::new(4.015, 7.518),
        ];
        let (mut spline, anchors) =
            Spline::fit_rounded_corners(&points, &[], &[], &[2, 3, 4], 0.25).unwrap();
        let original = spline.segments.clone();
        let knot = anchors[0];
        let mut adjustable = vec![false; spline.segment_count() + 1];
        adjustable[knot] = true;
        assert!(spline.repair_shared_tangents(&adjustable, |i, segment| {
            i + 1 != knot || segment.t1.magnitude() <= 0.15
        }));
        for (i, (&before, &after)) in original.iter().zip(&spline.segments).enumerate() {
            assert_eq!(before.p0, after.p0);
            assert_eq!(before.p1, after.p1);
            if i != knot - 1 && i != knot {
                assert_eq!(before, after);
            }
        }
        assert_eq!(spline.segments[knot - 1].t0, original[knot - 1].t0);
        assert_eq!(spline.segments[knot].t1, original[knot].t1);
        assert_eq!(spline.segments[knot - 1].t1, spline.segments[knot].t0);
        assert!(spline.segments[knot].t0.magnitude() > 0.0);
        for (&original_knot, &mapped) in [2, 3, 4].iter().zip(&anchors) {
            assert_eq!(spline.evaluate(mapped as f64), points[original_knot]);
        }
    }

    #[test]
    fn local_tangent_repair_keeps_explicit_handles_straight_segments_and_clearance() {
        let points: Vec<_> = (0..4).map(|i| Point2d::new(i as f64, 0.0)).collect();
        let overrides = [None, Some(Vector2d::new(7.0, 3.0)), None, None];
        let spline =
            Spline::fit_with_local_tangent_repair(&points, &overrides, &[], |_, _| true).unwrap();
        assert_eq!(spline.segments()[0].t1, overrides[1].unwrap());
        assert_eq!(spline.segments()[1].t0, overrides[1].unwrap());
        assert!(
            Spline::fit_with_local_tangent_repair(&points, &overrides, &[], |_, _| false).is_none()
        );

        let modes = [
            SegmentMode::Smooth,
            SegmentMode::Straight,
            SegmentMode::Smooth,
        ];
        let spline =
            Spline::fit_with_local_tangent_repair(&points, &[], &modes, |_, _| true).unwrap();
        assert_eq!(spline.segments()[1].t0, Vector2d::new(1.0, 0.0));
        assert_eq!(spline.segments()[1].t1, Vector2d::new(1.0, 0.0));
        assert!(
            Spline::fit_with_local_tangent_repair(&points, &[], &modes, |i, s| {
                i != 2 || s.t0.magnitude() < 0.3
            })
            .is_none()
        );
        assert!(
            Spline::fit_with_local_tangent_repair(&points[..2], &[], &[], |_, _| true).is_none()
        );
    }

    #[test]
    fn reversal_check_matches_forward_coordinate_derivatives() {
        for delta in [-10.0, -1.0, -0.01, 0.01, 1.0, 10.0] {
            for first in [0.0, 1.0, 2.5, 3.0, 5.0, 10.0] {
                for last in [0.0, 1.0, 2.5, 3.0, 5.0, 10.0] {
                    for swap_axes in [false, true] {
                        let pair = |v| if swap_axes { (0.0, v) } else { (v, 0.0) };
                        let (x, y) = pair(delta);
                        let (dx0, dy0) = pair(first * delta);
                        let (dx1, dy1) = pair(last * delta);
                        let segment = SplineSegment {
                            p0: Point2d::new(0.0, 0.0),
                            p1: Point2d::new(x, y),
                            t0: Vector2d::new(dx0, dy0),
                            t1: Vector2d::new(dx1, dy1),
                        };
                        let minimum = (0..=1000)
                            .map(|i| {
                                let t = hermite_tangent(&segment, i as f64 / 1000.0);
                                (if swap_axes { t.dy_m } else { t.dx_m }) / delta
                            })
                            .fold(f64::INFINITY, f64::min);
                        if minimum.abs() > 1e-6 {
                            assert_eq!(segment_reverses_between_tangents(&segment), minimum < 0.0);
                        }
                    }
                }
            }
        }
        let turn = SplineSegment {
            p0: Point2d::new(0.0, 0.0),
            p1: Point2d::new(1.0, 0.0),
            t0: Vector2d::new(-1.0, 1.0),
            t1: Vector2d::new(1.0, -1.0),
        };
        assert!(!segment_reverses_between_tangents(&turn));
    }

    #[test]
    fn rounded_corners_stay_inside_the_turn_without_backtracking() {
        let points = [
            Point2d::new(0.0, 0.0),
            Point2d::new(1.0, 0.0),
            Point2d::new(10.0, 8.0),
            Point2d::new(11.0, 8.0),
        ];
        let (spline, anchors) = Spline::fit_rounded_corners(&points, &[], &[], &[3], 0.25).unwrap();
        assert_eq!(anchors, [5]);
        assert_eq!(spline.segment_count(), 5);
        assert!(spline.arc_length(1000) < 2.0 + 145.0_f64.sqrt());
        let mut previous = points[0];
        for i in 0..=10000 {
            let point = spline.evaluate(5.0 * i as f64 / 10000.0);
            assert!(point.x_m >= previous.x_m - 1e-12);
            assert!(point.y_m >= previous.y_m - 1e-12);
            assert!(point.y_m >= -1e-12 && point.y_m <= 8.0 + 1e-12);
            assert!(spline.tangent_at(5.0 * i as f64 / 10000.0).magnitude() > 0.0);
            previous = point;
        }
        for pair in spline.segments().windows(2) {
            assert_eq!(pair[0].p1, pair[1].p0);
            assert_eq!(pair[0].t1, pair[1].t0);
        }
    }

    #[test]
    fn rounded_span_handle_bounds_the_join_curvature_in_both_directions() {
        let curvature = |segment: &SplineSegment, u: f64| {
            let tangent = hermite_tangent(segment, u);
            let second = hermite_second_derivative(segment, u);
            (tangent.dx_m * second.dy_m - tangent.dy_m * second.dx_m).abs()
                / tangent.magnitude().powi(3)
        };
        for reverse in [false, true] {
            for angle in [0.0_f64, 0.7, 2.1] {
                for scale in [0.01, 1.0, 100.0] {
                    let (sin, cos) = angle.sin_cos();
                    let vector = |x, y| {
                        Vector2d::new(scale * (cos * x - sin * y), scale * (sin * x + cos * y))
                    };
                    let point = |x, y| {
                        let v = vector(x, y);
                        Point2d::new(v.dx_m, v.dy_m)
                    };
                    let mut points = [point(0.0, 0.0), point(2.0, 0.0), point(6.0, 3.0)];
                    let authored = vector(1.0, 3.0).scale(if reverse { -1.0 } else { 1.0 });
                    let mut tangents = [None, None, Some(authored)];
                    if reverse {
                        points.reverse();
                        tangents.reverse();
                    }
                    let (spline, _) =
                        Spline::fit_rounded_corners(&points, &tangents, &[], &[], 0.25).unwrap();
                    let (span, corner, u) = if reverse {
                        (&spline.segments()[0], &spline.segments()[1], 1.0)
                    } else {
                        (&spline.segments()[2], &spline.segments()[1], 0.0)
                    };
                    let before = hermite_tangent(corner, 1.0 - u);
                    let after = hermite_tangent(span, u);
                    assert!(after.magnitude() > before.magnitude() * 2.0);
                    assert!(after.magnitude() <= crate::geometry::distance(span.p0, span.p1));
                    assert_relative_eq!(
                        after.dx_m / after.magnitude(),
                        before.dx_m / before.magnitude(),
                        epsilon = 1e-12
                    );
                    assert_relative_eq!(
                        after.dy_m / after.magnitude(),
                        before.dy_m / before.magnitude(),
                        epsilon = 1e-12
                    );
                    assert_relative_eq!(
                        curvature(span, u),
                        curvature(corner, 1.0 - u),
                        max_relative = 1e-11
                    );
                    assert_eq!(if reverse { span.t0 } else { span.t1 }, authored);
                    assert_eq!(spline.evaluate(0.0), points[0]);
                    assert_eq!(spline.evaluate(3.0), points[2]);
                }
            }
        }
    }

    #[test]
    fn rounded_span_handle_keeps_the_interior_curvature_peak() {
        let curvature = |segment: &SplineSegment, u: f64| {
            let tangent = hermite_tangent(segment, u);
            let second = hermite_second_derivative(segment, u);
            (tangent.dx_m * second.dy_m - tangent.dy_m * second.dx_m).abs()
                / tangent.magnitude().powi(3)
        };
        let peak = |segment: &SplineSegment| {
            (0..=20000)
                .map(|i| curvature(segment, i as f64 / 20000.0))
                .fold(0.0, f64::max)
        };
        for reverse in [false, true] {
            for angle in [0.0_f64, 0.7, 2.1] {
                for scale in [1.0, 0.01, 100.0] {
                    let (sin, cos) = angle.sin_cos();
                    let vector = |x, y| {
                        Vector2d::new(scale * (cos * x - sin * y), scale * (sin * x + cos * y))
                    };
                    let point = |x, y| {
                        let v = vector(x, y);
                        Point2d::new(v.dx_m, v.dy_m)
                    };
                    let mut points = [
                        point(-1.159111, -0.310583),
                        point(0.0, 0.0),
                        point(1.3, 0.0),
                    ];
                    let fixed = vector(0.045369, -1.299208).scale(if reverse { -1.0 } else { 1.0 });
                    let mut tangents = [None, None, Some(fixed)];
                    if reverse {
                        points.reverse();
                        tangents.reverse();
                    }
                    let (spline, _) =
                        Spline::fit_rounded_corners(&points, &tangents, &[], &[], 0.25).unwrap();
                    let (span, corner, u) = if reverse {
                        (spline.segments()[0], spline.segments()[1], 1.0)
                    } else {
                        (spline.segments()[2], spline.segments()[1], 0.0)
                    };
                    let tangent = hermite_tangent(&corner, 1.0 - u);
                    let mut short = span;
                    let mut long = span;
                    let grown = tangent
                        .scale(crate::geometry::distance(span.p0, span.p1) / tangent.magnitude());
                    if reverse {
                        short.t1 = tangent;
                        long.t1 = grown;
                    } else {
                        short.t0 = tangent;
                        long.t0 = grown;
                    }
                    let short_peak = peak(&short);
                    let long_peak = peak(&long);
                    assert_relative_eq!(short_peak * scale, 7.217822, epsilon = 1e-6);
                    assert_relative_eq!(long_peak * scale, 7.342036, epsilon = 1e-6);
                    assert!(curvature(&long, u) < curvature(&short, u));
                    assert!(long_peak > short_peak * 1.01);
                    assert!(
                        peak(&span) <= short_peak * (1.0 + 1e-12),
                        "handle growth must not raise the span's peak: {} > {short_peak}",
                        peak(&span)
                    );
                    assert_eq!(if reverse { span.t0 } else { span.t1 }, fixed);
                }
            }
        }
    }

    #[test]
    fn curvature_certificate_bounds_interior_extrema_and_rejects_singular_inputs() {
        let mut accepted = 0;
        for start in [0.2, 0.6, 1.0] {
            for x in [-1.0, 0.045, 0.5, 2.0] {
                for y in [-2.0, -0.3, 0.3, 2.0] {
                    let segment = SplineSegment {
                        p0: Point2d::new(0.0, 0.0),
                        p1: Point2d::new(1.0, 0.0),
                        t0: Vector2d::new(start, 0.0),
                        t1: Vector2d::new(x, y),
                    };
                    let peak = (0..=4096)
                        .map(|i| {
                            let u = i as f64 / 4096.0;
                            let d = hermite_tangent(&segment, u);
                            let dd = hermite_second_derivative(&segment, u);
                            (d.dx_m * dd.dy_m - d.dy_m * dd.dx_m).abs() / d.magnitude().powi(3)
                        })
                        .fold(0.0, f64::max);
                    assert!(!segment_curvature_within(&segment, peak * 0.99));
                    accepted += usize::from(segment_curvature_within(&segment, peak * 1.5));
                }
            }
        }
        assert!(accepted > 0);
        let mut segment = SplineSegment {
            p0: Point2d::new(0.0, 0.0),
            p1: Point2d::new(1.0, 0.0),
            t0: Vector2d::new(3.0, 0.0),
            t1: Vector2d::new(3.0, 0.0),
        };
        assert_eq!(hermite_tangent(&segment, 0.5).magnitude(), 0.0);
        assert!(!segment_curvature_within(&segment, 1.0));
        for value in [f64::NAN, f64::INFINITY, 1e200, 1e-200] {
            segment.t0 = Vector2d::new(value, value);
            assert!(!segment_curvature_within(&segment, value));
        }
    }

    #[test]
    fn corner_rounding_is_rotation_and_scale_invariant() {
        let points = [
            Point2d::new(0.0, 0.0),
            Point2d::new(1.0, 0.0),
            Point2d::new(1.0, 3.0),
        ];
        let (reference, _) = Spline::fit_rounded_corners(&points, &[], &[], &[2], 0.25).unwrap();
        for angle in [0.3_f64, 1.7, 3.0, 4.6] {
            for scale in [0.01, 1.0, 100.0] {
                let (s, c) = angle.sin_cos();
                let transform = |p: Point2d| {
                    Point2d::new(
                        5.0 + scale * (c * p.x_m - s * p.y_m),
                        3.0 + scale * (s * p.x_m + c * p.y_m),
                    )
                };
                let rotated: Vec<_> = points.iter().map(|&p| transform(p)).collect();
                let (spline, _) =
                    Spline::fit_rounded_corners(&rotated, &[], &[], &[2], 0.25).unwrap();
                for i in 0..=100 {
                    let t = 3.0 * i as f64 / 100.0;
                    let expected = transform(reference.evaluate(t));
                    let actual = spline.evaluate(t);
                    assert_relative_eq!(actual.x_m, expected.x_m, epsilon = 1e-10);
                    assert_relative_eq!(actual.y_m, expected.y_m, epsilon = 1e-10);
                }
            }
        }
    }

    #[test]
    fn rounded_authored_tangent_fits_both_adjacent_chords() {
        for next_y in [3.0, 10.0, 100.0] {
            let points = [
                Point2d::new(0.0, 0.0),
                Point2d::new(2.0, 0.0),
                Point2d::new(2.0, 1.0),
                Point2d::new(3.0, 1.5),
                Point2d::new(3.0, next_y),
            ];
            for reverse in [false, true] {
                let mut points = points;
                let anchors = if reverse {
                    points.reverse();
                    vec![0, 1, 4]
                } else {
                    vec![0, 3, 4]
                };
                let (spline, mapped) =
                    Spline::fit_rounded_corners(&points, &[], &[], &anchors, 0.25).unwrap();
                let index = mapped[1];
                let before = spline.segments()[index - 1];
                let after = spline.segments()[index];
                let chord = |a: Point2d, b: Point2d| Vector2d::new(b.x_m - a.x_m, b.y_m - a.y_m);
                let limit = chord(before.p0, before.p1)
                    .magnitude()
                    .min(chord(after.p0, after.p1).magnitude());
                assert!(before.t1.magnitude() <= limit + 1e-12);
                assert_eq!(before.t1, after.t0);
                let auto = chord(before.p0, after.p1).scale(0.5);
                assert_relative_eq!(
                    before.t1.dx_m * auto.dy_m,
                    before.t1.dy_m * auto.dx_m,
                    epsilon = 1e-12
                );
                assert!(before.t1.dx_m * auto.dx_m + before.t1.dy_m * auto.dy_m > 0.0);
                for (&old, &new) in anchors.iter().zip(&mapped) {
                    assert_eq!(spline.evaluate(new as f64), points[old]);
                }
                let mut previous = points[0];
                for i in 0..=1000 {
                    let s = spline.segment_count() as f64 * i as f64 / 1000.0;
                    let point = spline.evaluate(s);
                    let sign = if reverse { -1.0 } else { 1.0 };
                    assert!(sign * (point.y_m - previous.y_m) >= -1e-12);
                    assert!(spline.tangent_at(s).magnitude() > 0.0);
                    previous = point;
                }
            }
        }
    }

    #[test]
    fn rounded_handle_limit_is_rotation_and_scale_invariant() {
        let points = [
            Point2d::new(0.0, 0.0),
            Point2d::new(2.0, 0.0),
            Point2d::new(2.0, 1.0),
            Point2d::new(3.0, 1.5),
            Point2d::new(3.0, 20.0),
        ];
        for fraction in [0.25, 0.125, 0.0625, 0.03125] {
            let (reference, anchors) =
                Spline::fit_rounded_corners(&points, &[], &[], &[3, 4], fraction).unwrap();
            for angle in [0.3_f64, 1.7, 3.0, 4.6] {
                for scale in [0.01, 1.0, 100.0] {
                    let (s, c) = angle.sin_cos();
                    let transform = |p: Point2d| {
                        Point2d::new(
                            5.0 + scale * (c * p.x_m - s * p.y_m),
                            3.0 + scale * (s * p.x_m + c * p.y_m),
                        )
                    };
                    let rotated = points.map(transform);
                    let (actual, mapped) =
                        Spline::fit_rounded_corners(&rotated, &[], &[], &[3, 4], fraction).unwrap();
                    assert_eq!(mapped, anchors);
                    for i in 0..=100 {
                        let t = reference.segment_count() as f64 * i as f64 / 100.0;
                        let expected = transform(reference.evaluate(t));
                        let point = actual.evaluate(t);
                        assert_relative_eq!(point.x_m, expected.x_m, epsilon = 1e-10);
                        assert_relative_eq!(point.y_m, expected.y_m, epsilon = 1e-10);
                    }
                }
            }
        }
    }

    #[test]
    fn rounded_handle_limit_preserves_explicit_and_balanced_tangents() {
        let points = [
            Point2d::new(0.0, 0.0),
            Point2d::new(1.0, 0.0),
            Point2d::new(1.0, 1.0),
            Point2d::new(1.0, 1.75),
        ];
        let (balanced, mapped) =
            Spline::fit_rounded_corners(&points, &[], &[], &[2, 3], 0.25).unwrap();
        let before = balanced.segments()[mapped[0] - 1];
        assert_eq!(before.t1, Vector2d::new(0.0, 0.75));
        for tangent in [Vector2d::new(7.0, 3.0), Vector2d::new(0.0, 0.0)] {
            let (spline, mapped) = Spline::fit_rounded_corners(
                &points,
                &[None, None, Some(tangent)],
                &[],
                &[2, 3],
                0.25,
            )
            .unwrap();
            assert_eq!(spline.segments()[mapped[0] - 1].t1, tangent);
            assert_eq!(spline.segments()[mapped[0]].t0, tangent);
        }
    }

    #[test]
    fn corner_rounding_preserves_an_aligned_anchor_handle() {
        let points = [
            Point2d::new(0.0, 0.0),
            Point2d::new(2.0, 0.0),
            Point2d::new(2.0, 2.0),
            Point2d::new(4.0, 2.0),
        ];
        let tangent = Vector2d::new(2.0, 0.0);
        let (spline, anchors) = Spline::fit_rounded_corners(
            &points,
            &[None, None, Some(tangent), None],
            &[
                SegmentMode::Smooth,
                SegmentMode::Smooth,
                SegmentMode::Straight,
            ],
            &[2, 3],
            0.25,
        )
        .unwrap();
        assert_eq!(anchors, [3, 4]);
        assert_eq!(spline.segments()[2].t1, tangent);
        assert_eq!(spline.segments()[3].t0, tangent);
        assert_eq!(spline.evaluate(anchors[0] as f64), points[2]);
    }

    #[test]
    fn corner_rounding_preserves_authored_anchors_and_straight_segments() {
        let points = [
            Point2d::new(0.0, 0.0),
            Point2d::new(1.0, 0.0),
            Point2d::new(1.0, 1.0),
            Point2d::new(3.0, 1.0),
            Point2d::new(3.0, 3.0),
            Point2d::new(5.0, 3.0),
        ];
        let mut modes = [SegmentMode::Smooth; 5];
        modes[1] = SegmentMode::Straight;
        let (spline, anchors) =
            Spline::fit_rounded_corners(&points, &[], &modes, &[2, 4, 5], 0.25).unwrap();
        for (&old, &new) in [2, 4, 5].iter().zip(&anchors) {
            assert_eq!(spline.evaluate(new as f64), points[old]);
        }
        let straight = spline
            .segments()
            .iter()
            .find(|s| s.p0 == points[1])
            .unwrap();
        assert_eq!(straight.p1, points[2]);
        assert_eq!(straight.t0, Vector2d::new(0.0, 1.0));
        assert_eq!(straight.t1, straight.t0);
    }

    #[test]
    fn corner_rounding_skips_authored_collinear_and_degenerate_routes() {
        let zero = Point2d::new(0.0, 0.0);
        let one = Point2d::new(1.0, 1.0);
        let two = Point2d::new(2.0, 2.0);
        for points in [
            vec![],
            vec![zero],
            vec![zero, one],
            vec![zero, zero, one],
            vec![zero, one, two],
            vec![zero, one, zero],
        ] {
            assert!(Spline::fit_rounded_corners(&points, &[], &[], &[], 0.25).is_none());
        }
        let corner = [zero, one, Point2d::new(2.0, 0.0)];
        assert!(Spline::fit_rounded_corners(&corner, &[], &[], &[1, 2], 0.25).is_none());
        assert!(
            Spline::fit_rounded_corners(&corner, &[], &[SegmentMode::Straight; 2], &[], 0.25)
                .is_none()
        );
        assert!(Spline::fit_rounded_corners(&corner, &[], &[], &[3], 0.25).is_none());
        for fraction in [0.0, -1.0, 0.26, f64::NAN, f64::INFINITY] {
            assert!(Spline::fit_rounded_corners(&corner, &[], &[], &[], fraction).is_none());
        }
    }

    #[test]
    fn fewer_than_two_waypoints_returns_none() {
        assert!(Spline::fit_catmull_rom(&[]).is_none());
        assert!(Spline::fit_catmull_rom(&[Point2d::new(0.0, 0.0)]).is_none());
    }

    #[test]
    fn two_waypoints_gives_one_segment() {
        let wps = [Point2d::new(0.0, 0.0), Point2d::new(1.0, 1.0)];
        let spline = Spline::fit_catmull_rom(&wps).unwrap();
        assert_eq!(spline.segment_count(), 1);
    }

    #[test]
    fn three_waypoints_gives_two_segments() {
        let wps = [
            Point2d::new(0.0, 0.0),
            Point2d::new(1.0, 1.0),
            Point2d::new(2.0, 0.0),
        ];
        let spline = Spline::fit_catmull_rom(&wps).unwrap();
        assert_eq!(spline.segment_count(), 2);
    }

    #[test]
    fn spline_passes_through_waypoints_exactly() {
        // the core guarantee of a Hermite spline: the curve hits every
        // waypoint on the nose. Any drift here means the math is wrong.
        let wps = [
            Point2d::new(0.0, 0.0),
            Point2d::new(1.0, 2.0),
            Point2d::new(3.0, 1.0),
            Point2d::new(4.0, 3.0),
        ];
        let spline = Spline::fit_catmull_rom(&wps).unwrap();

        // s = 0, 1, 2, 3 must land on wps[0], wps[1], wps[2], wps[3]
        // respectively.
        for (i, expected) in wps.iter().enumerate() {
            let actual = spline.evaluate(i as f64);
            assert_relative_eq!(actual.x_m, expected.x_m, epsilon = 1e-9);
            assert_relative_eq!(actual.y_m, expected.y_m, epsilon = 1e-9);
        }
    }

    #[test]
    fn spline_evaluation_clamps_out_of_range() {
        let wps = [Point2d::new(0.0, 0.0), Point2d::new(1.0, 1.0)];
        let spline = Spline::fit_catmull_rom(&wps).unwrap();

        // past the end should return the last waypoint
        let end = spline.evaluate(100.0);
        assert_relative_eq!(end.x_m, 1.0);
        assert_relative_eq!(end.y_m, 1.0);

        // below zero should return the first waypoint
        let start = spline.evaluate(-5.0);
        assert_relative_eq!(start.x_m, 0.0);
        assert_relative_eq!(start.y_m, 0.0);
    }

    #[test]
    fn collinear_waypoints_give_a_straight_spline() {
        // three collinear waypoints. The spline between them should trace
        // the straight line, no wiggle from Catmull-Rom's tangent choice.
        let wps = [
            Point2d::new(0.0, 0.0),
            Point2d::new(1.0, 0.0),
            Point2d::new(2.0, 0.0),
        ];
        let spline = Spline::fit_catmull_rom(&wps).unwrap();

        // sample 10 points across the full spline; each should have y ≈ 0
        // and monotonically increasing x.
        for i in 0..=10 {
            let s = 2.0 * (i as f64) / 10.0;
            let p = spline.evaluate(s);
            assert_relative_eq!(p.y_m, 0.0, epsilon = 1e-9);
        }
    }

    #[test]
    fn tangent_continuity_across_segments() {
        // at the boundary between two segments, the tangent computed from
        // the end of segment i must equal the tangent at the start of
        // segment i+1. This is the C¹ guarantee; if this breaks, the
        // robot's velocity would jump discontinuously at waypoints.
        let wps = [
            Point2d::new(0.0, 0.0),
            Point2d::new(1.0, 2.0),
            Point2d::new(3.0, 1.0),
            Point2d::new(5.0, 4.0),
        ];
        let spline = Spline::fit_catmull_rom(&wps).unwrap();

        // s = 1.0 is exactly the end of segment 0 and the start of segment 1.
        // Approached from below and from above, tangent magnitudes and
        // directions must agree.
        let t_from_below = spline.tangent_at(1.0 - 1e-9);
        let t_from_above = spline.tangent_at(1.0 + 1e-9);
        assert_relative_eq!(t_from_below.dx_m, t_from_above.dx_m, epsilon = 1e-6);
        assert_relative_eq!(t_from_below.dy_m, t_from_above.dy_m, epsilon = 1e-6);
    }

    #[test]
    fn arc_length_of_straight_line_is_chord_length() {
        let wps = [Point2d::new(0.0, 0.0), Point2d::new(3.0, 4.0)];
        let spline = Spline::fit_catmull_rom(&wps).unwrap();
        let length = spline.arc_length(50);
        // Expected: sqrt(9 + 16) = 5
        assert_relative_eq!(length, 5.0, epsilon = 1e-6);
    }

    #[test]
    fn arc_length_of_curved_path_exceeds_chord() {
        // three waypoints in an L: the spline curves smoothly through the
        // middle waypoint, so the arc length should exceed the straight-
        // line chord from start to end.
        let wps = [
            Point2d::new(0.0, 0.0),
            Point2d::new(1.0, 1.0),
            Point2d::new(2.0, 0.0),
        ];
        let spline = Spline::fit_catmull_rom(&wps).unwrap();
        let arc = spline.arc_length(100);

        // Chord from first to last is sqrt(4 + 0) = 2
        // the actual arc detours through (1, 1) so must be longer than 2.
        assert!(arc > 2.0);
        // the two chord legs are each sqrt(2) ≈ 1.414, so the arc falls
        // between 2 and ~3.
        assert!(arc < 3.5);
    }

    #[test]
    fn vector_magnitude_and_scale() {
        let v = Vector2d::new(3.0, 4.0);
        assert_relative_eq!(v.magnitude(), 5.0);

        let scaled = v.scale(2.0);
        assert_relative_eq!(scaled.dx_m, 6.0);
        assert_relative_eq!(scaled.dy_m, 8.0);
    }

    #[test]
    fn hermite_basis_hits_p0_at_u0_and_p1_at_u1() {
        // at u=0: h00=1, h01=h10=h11=0 -> curve = P0
        // at u=1: h01=1, h00=h10=h11=0 -> curve = P1
        // this is what makes the spline hit waypoints exactly; if it's
        // broken, everything downstream is broken.
        let seg = SplineSegment {
            p0: Point2d::new(1.0, 2.0),
            p1: Point2d::new(3.0, 4.0),
            t0: Vector2d::new(5.0, 6.0), // arbitrary tangents
            t1: Vector2d::new(7.0, 8.0),
        };

        let at_zero = hermite_interpolate(&seg, 0.0);
        assert_relative_eq!(at_zero.x_m, 1.0);
        assert_relative_eq!(at_zero.y_m, 2.0);

        let at_one = hermite_interpolate(&seg, 1.0);
        assert_relative_eq!(at_one.x_m, 3.0);
        assert_relative_eq!(at_one.y_m, 4.0);
    }

    #[test]
    fn hermite_tangent_at_endpoints_equals_input_tangents() {
        // at u=0 the tangent should be T0; at u=1 it should be T1.
        // (This falls out of the basis function derivatives at the endpoints.)
        let seg = SplineSegment {
            p0: Point2d::new(0.0, 0.0),
            p1: Point2d::new(1.0, 1.0),
            t0: Vector2d::new(2.0, -1.0),
            t1: Vector2d::new(-3.0, 4.0),
        };

        let t_start = hermite_tangent(&seg, 0.0);
        assert_relative_eq!(t_start.dx_m, 2.0);
        assert_relative_eq!(t_start.dy_m, -1.0);

        let t_end = hermite_tangent(&seg, 1.0);
        assert_relative_eq!(t_end.dx_m, -3.0);
        assert_relative_eq!(t_end.dy_m, 4.0);
    }

    #[test]
    fn hermite_second_derivative_at_endpoints_matches_the_basis() {
        let seg = SplineSegment {
            p0: Point2d::new(1.0, 2.0),
            p1: Point2d::new(3.0, 4.0),
            t0: Vector2d::new(5.0, 6.0),
            t1: Vector2d::new(7.0, 8.0),
        };
        // p''(0) = 6(P1 - P0) - 4 T0 - 2 T1 and p''(1) = 6(P0 - P1) + 2 T0 + 4 T1.
        let at_start = hermite_second_derivative(&seg, 0.0);
        assert_relative_eq!(at_start.dx_m, 6.0 * 2.0 - 4.0 * 5.0 - 2.0 * 7.0);
        assert_relative_eq!(at_start.dy_m, 6.0 * 2.0 - 4.0 * 6.0 - 2.0 * 8.0);
        let at_end = hermite_second_derivative(&seg, 1.0);
        assert_relative_eq!(at_end.dx_m, -6.0 * 2.0 + 2.0 * 5.0 + 4.0 * 7.0);
        assert_relative_eq!(at_end.dy_m, -6.0 * 2.0 + 2.0 * 6.0 + 4.0 * 8.0);

        let spline = Spline::fit_catmull_rom(&[
            Point2d::new(0.0, 0.0),
            Point2d::new(1.0, 2.0),
            Point2d::new(3.0, 1.0),
        ])
        .unwrap();
        let end = spline.second_derivative_at(2.0);
        let inside = spline.second_derivative_at(2.0 - 1e-9);
        assert_relative_eq!(end.dx_m, inside.dx_m, epsilon = 1e-6);
        assert_relative_eq!(end.dy_m, inside.dy_m, epsilon = 1e-6);
        let (p, t, a) = spline.evaluate_with_derivatives(1.3);
        assert_eq!(p, spline.evaluate(1.3));
        assert_eq!(t.dx_m.to_bits(), spline.tangent_at(1.3).dx_m.to_bits());
        assert_eq!(
            a.dy_m.to_bits(),
            spline.second_derivative_at(1.3).dy_m.to_bits()
        );
    }

    #[test]
    fn nan_parameter_yields_nan_and_infinite_parameters_clamp() {
        let spline =
            Spline::fit_catmull_rom(&[Point2d::new(0.0, 0.0), Point2d::new(2.0, 1.0)]).unwrap();
        assert!(spline.evaluate(f64::NAN).x_m.is_nan());
        assert!(spline.tangent_at(f64::NAN).dx_m.is_nan());
        assert!(spline.second_derivative_at(f64::NAN).dx_m.is_nan());
        assert_eq!(spline.evaluate(f64::INFINITY), Point2d::new(2.0, 1.0));
        assert_eq!(spline.evaluate(f64::NEG_INFINITY), Point2d::new(0.0, 0.0));
    }

    #[test]
    fn straight_segment_mode_is_an_exact_line() {
        // a waypoint that pulls a smooth curve off the chord; with the segment
        // marked Straight the midpoint must sit exactly on the chord.
        let wps = [
            Point2d::new(0.0, 0.0),
            Point2d::new(2.0, 1.5),
            Point2d::new(4.0, 0.0),
        ];
        let modes = [SegmentMode::Straight, SegmentMode::Smooth];
        let spline = Spline::fit_with_modes(&wps, &modes).unwrap();
        let seg0 = spline.segments()[0];
        let mid = hermite_interpolate(&seg0, 0.5);
        // straight from (0,0)->(2,1.5): midpoint is exactly (1.0, 0.75)
        assert_relative_eq!(mid.x_m, 1.0, epsilon = 1e-9);
        assert_relative_eq!(mid.y_m, 0.75, epsilon = 1e-9);

        // the smooth segment (1) should not be a straight line through its chord.
        let seg1 = spline.segments()[1];
        let smid = hermite_interpolate(&seg1, 0.5);
        let chord_mid_y = (seg1.p0.y_m + seg1.p1.y_m) / 2.0;
        assert!(
            (smid.y_m - chord_mid_y).abs() > 1e-3,
            "smooth segment should bow off its chord"
        );
    }

    #[test]
    fn tangent_override_changes_the_curve() {
        let wps = [
            Point2d::new(0.0, 0.0),
            Point2d::new(2.0, 0.0),
            Point2d::new(4.0, 0.0),
        ];
        // straight line by default; override the middle tangent to point +Y so the
        // curve bows upward there.
        let overrides = [None, Some(Vector2d::new(0.0, 3.0)), None];
        let spline = Spline::fit_with_tangents(&wps, &overrides, &[]).unwrap();
        // sample near the middle waypoint (end of segment 0): should be off the x-axis
        let mid = hermite_interpolate(&spline.segments()[0], 0.5);
        assert!(
            mid.y_m.abs() > 0.05,
            "manual tangent should bow the curve off-axis, got y={}",
            mid.y_m
        );
        // and an empty override reproduces the straight default
        let plain = Spline::fit_with_tangents(&wps, &[], &[]).unwrap();
        assert_relative_eq!(
            hermite_interpolate(&plain.segments()[0], 0.5).y_m,
            0.0,
            epsilon = 1e-9
        );
    }

    #[test]
    fn all_smooth_modes_match_catmull_rom() {
        let wps = [
            Point2d::new(0.0, 0.0),
            Point2d::new(3.0, 2.0),
            Point2d::new(6.0, -1.0),
        ];
        let a = Spline::fit_catmull_rom(&wps).unwrap();
        let b = Spline::fit_with_modes(&wps, &[SegmentMode::Smooth, SegmentMode::Smooth]).unwrap();
        for (sa, sb) in a.segments().iter().zip(b.segments()) {
            assert_eq!(sa, sb);
        }
    }
}

#[cfg(test)]
mod sampling_basis_identity_tests {
    use super::*;

    #[test]
    fn cached_basis_preserves_global_parameter_rounding() {
        let segment = SplineSegment {
            p0: Point2d::new(-2.13, 0.91),
            p1: Point2d::new(3.71, -1.53),
            t0: Vector2d::new(1.19, -0.37),
            t1: Vector2d::new(-0.83, 2.41),
        };
        let grids = (0..BASIS_SEGMENTS).flat_map(|k| [(k, BASIS_SAMPLES), (k, BASIS_SAMPLES / 2)]);
        for (index, count) in grids {
            with_sampling_basis(index, count, |basis| {
                let basis = basis.unwrap();
                for i in 0..count {
                    let global = index as f64 + i as f64 / count as f64;
                    let u = global - index as f64;
                    let (p, d, dd) = basis.at(i).evaluate(&segment);
                    let expected = (
                        hermite_interpolate(&segment, u),
                        hermite_tangent(&segment, u),
                        hermite_second_derivative(&segment, u),
                    );
                    assert_eq!(
                        [p.x_m, p.y_m, d.dx_m, d.dy_m, dd.dx_m, dd.dy_m].map(f64::to_bits),
                        [
                            expected.0.x_m,
                            expected.0.y_m,
                            expected.1.dx_m,
                            expected.1.dy_m,
                            expected.2.dx_m,
                            expected.2.dy_m
                        ]
                        .map(f64::to_bits)
                    );
                }
            });
        }
        for count in [2, 3, 7, 49, 51, 97, 128, 512] {
            with_sampling_basis(0, count, |basis| assert!(basis.is_none()));
        }
        with_sampling_basis(BASIS_SEGMENTS, BASIS_SAMPLES, |basis| {
            assert!(basis.is_none())
        });
    }

    #[test]
    fn only_a_short_gentle_segment_takes_half_the_samples() {
        let bend = |length: f64, turn: f64| {
            let (sin, cos) = turn.sin_cos();
            let segment = SplineSegment {
                p0: Point2d::new(0.0, 0.0),
                p1: Point2d::new(length * (turn / 2.0).cos(), length * (turn / 2.0).sin()),
                t0: Vector2d::new(length, 0.0),
                t1: Vector2d::new(length * cos, length * sin),
            };
            let half = half_intervals(&segment);
            let spline = Spline::single(segment);
            assert_eq!(Sampling::Spaced.knot_indices(&spline), [0, 50]);
            let spline = spline.halving_short(true);
            let count = half.unwrap_or(50);
            assert_eq!(Sampling::Spaced.knot_indices(&spline), [0, count]);
            assert_eq!(Sampling::Uniform(9).knot_indices(&spline), [0, 9]);
            count
        };
        assert_eq!(bend(1.0, 0.8), 25);
        assert_eq!(bend(1.0, -0.8), 25);
        assert_eq!(bend(2.0, 0.8), 50);
        assert_eq!(bend(1.0, 1.7), 50);
        assert_eq!(bend(0.0, 0.0), 50);
    }

    #[test]
    fn only_a_curve_that_crosses_itself_loops() {
        let p0 = Point2d::new(0.0, 0.0);
        let p1 = Point2d::new(2.5, 0.5);
        let segment = |t0: Vector2d, t1: Vector2d| SplineSegment { p0, p1, t0, t1 };
        // arriving from below dips under the start before it rises: the
        // bend a bias asks for, which crossed a per-axis monotonicity test
        let dip = segment(Vector2d::new(2.5, 0.5), Vector2d::new(0.0, 3.0));
        assert!(segment_reverses_between_tangents(&dip));
        assert!(!segment_loops(&dip));
        // a long tangent along the chord, and one reversed along a line
        assert!(!segment_loops(&segment(
            Vector2d::new(2.5, 0.5),
            Vector2d::new(7.5, 1.5)
        )));
        let line = SplineSegment {
            p0,
            p1: Point2d::new(4.0, 0.0),
            t0: Vector2d::new(4.0, 0.0),
            t1: Vector2d::new(-6.0, 0.0),
        };
        assert!(!segment_loops(&line));
        // tangents far longer than the chord, each turned across it, tie a
        // loop: control points (2, 2) and (-1, 2) over a 1 m chord
        let tie = SplineSegment {
            p0,
            p1: Point2d::new(1.0, 0.0),
            t0: Vector2d::new(6.0, 6.0),
            t1: Vector2d::new(6.0, -6.0),
        };
        assert!(segment_loops(&tie));
    }

    #[test]
    fn a_curve_that_runs_back_along_its_chord_or_nearly_stops_hooks() {
        let p0 = Point2d::new(0.0, 0.0);
        let p1 = Point2d::new(1.0, 0.0);
        let segment = |t0: Vector2d, t1: Vector2d| SplineSegment { p0, p1, t0, t1 };
        // forward to 0.73 m, back to 0.33 m and on to 1 m, never crossing
        // itself, slowing to 0.012 on the way
        let s_curve = segment(Vector2d::new(5.92, -1.60), Vector2d::new(5.61, -3.91));
        assert!(!segment_loops(&s_curve));
        assert!(segment_hooks(&s_curve, 0.1));
        // an exact cusp
        let cusp = segment(Vector2d::new(3.0, 3.0), Vector2d::new(3.0, -3.0));
        assert!(!segment_loops(&cusp));
        assert!(segment_hooks(&cusp, 0.1));
        // a dip before a rise, leaving against the chord, and arriving
        // against it are bends a bias asks for
        let dip = SplineSegment {
            p0,
            p1: Point2d::new(2.5, 0.5),
            t0: Vector2d::new(2.5, 0.5),
            t1: Vector2d::new(0.0, 3.0),
        };
        assert!(!segment_hooks(&dip, 0.225));
        let leave_back = SplineSegment {
            p0,
            p1: Point2d::new(2.5, -0.5),
            t0: Vector2d::new(0.0, 3.0),
            t1: Vector2d::new(2.5, -0.5),
        };
        assert!(!segment_hooks(&leave_back, 0.225));
    }
}
