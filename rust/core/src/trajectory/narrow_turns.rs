//! Heading holds derived from the effective footprint's rotational clearance.

use super::*;
use crate::field::{convex_hull, KeepIn, Obstacle};
use crate::replanner::ReplannerConfig;
use crate::rotation::angular_profile::required_span;
use crate::visibility_graph::{point_shape_distance, shape_within_reach_of_segment};

#[cfg(test)]
thread_local! {
    static CLEARANCE_CHECKS: std::cell::Cell<usize> = const { std::cell::Cell::new(0) };
    /// the chords [`Clearance::fits`] measured a hull for
    static CHORDS_MEASURED: std::cell::Cell<usize> = const { std::cell::Cell::new(0) };
}

/// A certified plan needed an exception to its requested narrow heading hold.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum NarrowTurnWarning {
    /// Required headings cannot all be reached while holding in every narrow span.
    HoldRelaxed,
    /// Turning on the original centerline would overhang the field boundary.
    BoundaryClearance,
    /// A turn after a Rotation Key fits only if the leg slows to a stop at its end.
    LockSlowed,
}

pub(crate) struct NarrowSchedule {
    pub constrained: bool,
    pub certified: bool,
}

impl NarrowTurnWarning {
    /// Plain diagnostic shared by the native runtime and editor preview.
    pub fn message(self, leg: usize) -> String {
        let reason = match self {
            Self::HoldRelaxed => "turning in a narrow spot was needed to reach the required heading; the swept footprint is clear",
            Self::BoundaryClearance => "moved inward from the field edge to finish the turn safely",
            Self::LockSlowed => {
                "the turn after a Rotation Key could not fit at the speed the leg carries on; the leg slows to a stop at its end"
            }
        };
        format!("Leg {leg}: {reason}.")
    }
}

fn within(shape: &Shape, a: Point2d, b: Point2d, radius: f64) -> bool {
    point_shape_distance(a, shape) < radius
        || point_shape_distance(b, shape) < radius
        || segment_crosses_shape(a, b, shape)
        || shape_within_reach_of_segment(shape, a, b, radius)
}

fn outside_point(region: &KeepIn, p: Point2d, radius: f64) -> bool {
    match region {
        KeepIn::Rect { min, max } => {
            p.x_m - radius < min.x_m
                || p.x_m + radius > max.x_m
                || p.y_m - radius < min.y_m
                || p.y_m + radius > max.y_m
        }
        KeepIn::Circle { center, radius_m } => {
            crate::geometry::distance(p, *center) + radius > *radius_m
        }
    }
}

fn outside(region: &KeepIn, a: Point2d, b: Point2d, radius: f64) -> bool {
    outside_point(region, a, radius) || outside_point(region, b, radius)
}

struct PhysicalChord<'a> {
    a: Point2d,
    b: Point2d,
    obstacles: Vec<&'a ObstacleBounds<'a>>,
    keep_in: Vec<&'a KeepIn>,
}

struct ObstacleBounds<'a> {
    obstacle: &'a Obstacle,
    min: Point2d,
    max: Point2d,
    /// whether every number of the shape is plain ([`plain`]), so
    /// [`Clearance::fits`] may read it apart from an outline without
    /// measuring the clearance between them
    plain: bool,
}

/// How far apart (m) an outline and a shape stand along one direction
/// before [`Clearance::fits`] takes their clearance as above its nanometre
/// limit without measuring it: far more than a clearance of plain numbers
/// ([`plain`]) rounds by, or than [`crate::geometry::segments_intersect`]
/// reads as touching.
const APART_M: f64 = 1e-6;

/// Whether `v` is a number the measured clearance treats as the geometry
/// reads: zero, or of a magnitude from 1e-100 to half of
/// [`crate::geometry::EXACT_DOMAIN_M`]. Sums and differences of such
/// numbers stay inside the domain and above the magnitude below which
/// [`crate::geometry::segments_intersect`] reads two segments as meeting
/// whatever their places.
fn plain(v: f64) -> bool {
    v == 0.0 || (v.abs() >= 1e-100 && v.abs() <= 0.5 * crate::geometry::EXACT_DOMAIN_M)
}

fn plain_point(p: Point2d) -> bool {
    plain(p.x_m) && plain(p.y_m)
}

/// The least and greatest of `shape` along the unit direction `(nx, ny)`.
fn extent_along(shape: &Shape, nx: f64, ny: f64) -> (f64, f64) {
    let along = |p: Point2d| nx * p.x_m + ny * p.y_m;
    let span = |points: &[Point2d]| {
        points
            .iter()
            .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), &p| {
                (lo.min(along(p)), hi.max(along(p)))
            })
    };
    match shape {
        Shape::Rectangle { min, max } => span(&[
            *min,
            Point2d::new(max.x_m, min.y_m),
            *max,
            Point2d::new(min.x_m, max.y_m),
        ]),
        Shape::Polygon { vertices } => span(vertices),
        Shape::Circle { center, radius_m } => {
            (along(*center) - radius_m, along(*center) + radius_m)
        }
    }
}

/// A unit direction square to the side from `a` to `b`, and the least and
/// greatest of `outline` along it; none for a side with no length.
fn side_extent(a: Point2d, b: Point2d, outline: &[Point2d]) -> Option<(f64, f64, f64, f64)> {
    let (dx, dy) = (b.x_m - a.x_m, b.y_m - a.y_m);
    let length = (dx * dx + dy * dy).sqrt();
    if length.is_nan() || length <= 1e-9 {
        return None;
    }
    let (nx, ny) = (dy / length, -dx / length);
    let (lo, hi) = outline
        .iter()
        .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), p| {
            let at = nx * p.x_m + ny * p.y_m;
            (lo.min(at), hi.max(at))
        });
    Some((nx, ny, lo, hi))
}

impl<'a> ObstacleBounds<'a> {
    fn of(obstacle: &'a Obstacle) -> Self {
        let (min, max) = crate::field::shape_aabb(&obstacle.shape);
        let plain = match &obstacle.shape {
            Shape::Rectangle { min, max } => plain_point(*min) && plain_point(*max),
            Shape::Polygon { vertices } => vertices.iter().all(|&v| plain_point(v)),
            Shape::Circle { center, radius_m } => {
                plain_point(*center) && plain(*radius_m) && *radius_m >= 0.0
            }
        };
        ObstacleBounds {
            obstacle,
            min,
            max,
            plain,
        }
    }

    fn within(&self, a: Point2d, b: Point2d, radius: f64) -> bool {
        if a.x_m.min(b.x_m) > self.max.x_m + radius
            || a.x_m.max(b.x_m) < self.min.x_m - radius
            || a.y_m.min(b.y_m) > self.max.y_m + radius
            || a.y_m.max(b.y_m) < self.min.y_m - radius
        {
            return false;
        }
        within(&self.obstacle.shape, a, b, radius)
    }
}

struct Clearance<'a> {
    outline: Vec<Point2d>,
    radius: f64,
    turn_radius: f64,
    obstacles: Vec<ObstacleBounds<'a>>,
    keep_in: Vec<KeepIn>,
}

impl<'a> Clearance<'a> {
    fn new(config: &'a ReplannerConfig, cross_mask: u64, ends: [Point2d; 2]) -> Option<Self> {
        #[cfg(test)]
        CLEARANCE_CHECKS.with(|count| count.set(count.get() + 1));
        let outline = config.robot_footprint.as_ref()?.effective_vertices();
        let radius = outline
            .iter()
            .map(|p| p.x_m.hypot_p(p.y_m))
            .fold(0.0, f64::max);
        let half_width = outline
            .iter()
            .zip(outline.iter().cycle().skip(1))
            .map(|(&a, &b)| {
                crate::geometry::distance_point_to_segment(Point2d::new(0.0, 0.0), a, b)
            })
            .fold(f64::INFINITY, f64::min);
        if !radius.is_finite() || radius <= half_width + 1e-9 {
            return None;
        }
        let (mut obstacles, _) =
            config
                .pack
                .planning_sets(config.alliance, config.avoid_zone_mask, cross_mask);
        for terrain in &config.pack.terrain {
            if ends
                .iter()
                .any(|&p| point_in_shape(p, &terrain.obstacle.shape))
            {
                obstacles.retain(|o| !std::ptr::eq(*o, &terrain.obstacle));
            }
        }
        obstacles.extend(config.custom_obstacles.iter().filter(|o| {
            o.alliance == config.alliance || o.alliance == crate::field::Alliance::Neutral
        }));
        let mut keep_in = config.keep_in.clone();
        if config.pack.length_m > 0.0 && config.pack.width_m > 0.0 {
            let (min, max) = config.pack.coordinate_bounds();
            keep_in.push(KeepIn::Rect { min, max });
        }
        Some(Self {
            outline,
            radius,
            turn_radius: radius + config.obstacle_margin_m,
            obstacles: obstacles.into_iter().map(ObstacleBounds::of).collect(),
            keep_in,
        })
    }

    /// A clearance that finds nothing narrow, for a leg whose Rotation Locks
    /// need holds but whose robot turns as a circle.
    fn open() -> Self {
        Self {
            outline: Vec::new(),
            radius: 0.0,
            turn_radius: 0.0,
            obstacles: Vec::new(),
            keep_in: Vec::new(),
        }
    }

    fn narrow(&self, a: Point2d, b: Point2d) -> bool {
        // A free turn keeps the preferred gap beyond the farthest corner.
        // Held orientations still use the physical outline's certificate.
        self.disk_blocked(a, b, self.turn_radius + 1e-9)
    }

    fn disk_blocked(&self, a: Point2d, b: Point2d, radius: f64) -> bool {
        self.keep_in
            .iter()
            .any(|region| outside(region, a, b, radius))
            || self.obstacles.iter().any(|o| o.within(a, b, radius))
    }

    fn boundary_disks(&self, point: Point2d) -> (bool, bool) {
        let preferred = self
            .keep_in
            .iter()
            .any(|region| outside_point(region, point, self.turn_radius + 1e-9));
        let physical = preferred
            && (self.turn_radius == self.radius
                || self
                    .keep_in
                    .iter()
                    .any(|region| outside_point(region, point, self.radius + 1e-9)));
        (preferred, physical)
    }

    fn physical_chords(&self, samples: &[TrajectorySample]) -> Vec<PhysicalChord<'_>> {
        samples
            .windows(2)
            .filter_map(|pair| {
                let (a, b) = (pair[0].position, pair[1].position);
                let obstacles: Vec<_> = self
                    .obstacles
                    .iter()
                    .filter(|o| o.within(a, b, self.radius))
                    .collect();
                let keep_in: Vec<_> = self
                    .keep_in
                    .iter()
                    .filter(|region| outside(region, a, b, self.radius + 1e-9))
                    .collect();
                if obstacles.is_empty() && keep_in.is_empty() {
                    None
                } else {
                    Some(PhysicalChord {
                        a,
                        b,
                        obstacles,
                        keep_in,
                    })
                }
            })
            .collect()
    }

    /// Whether the outline held at `angle` and carried along every chord
    /// stays a nanometre clear of the chord's obstacles and inside its
    /// keep-in regions: the hull of the outline placed at both ends of the
    /// chord, measured against each ([`Self::fits_measured`]).
    ///
    /// Most pairs are settled without the hull. The points the hull is taken
    /// of stand apart from a shape by [`APART_M`] along x, y, a side of the
    /// outline or the chord's normal, so the hull does, and its measured
    /// clearance is no less than that gap but for rounding; and every such
    /// point stands [`APART_M`] inside a keep-in rectangle, so every corner
    /// of the hull, one of those points, does. That holds for plain numbers
    /// ([`plain`]); a chord, an outline or a shape with any other is
    /// measured.
    fn fits(&self, chords: &[PhysicalChord<'_>], angle: f64) -> bool {
        if chords.is_empty() {
            return true;
        }
        let (sin, cos) = angle.sin_cos_p();
        let rotated: Vec<_> = self
            .outline
            .iter()
            .map(|p| Point2d::new(p.x_m * cos - p.y_m * sin, p.x_m * sin + p.y_m * cos))
            .collect();
        let plain_outline = rotated.iter().all(|&v| plain_point(v));
        let span = |of: fn(&Point2d) -> f64| {
            rotated
                .iter()
                .map(of)
                .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), v| {
                    (lo.min(v), hi.max(v))
                })
        };
        let (x, y) = (span(|v| v.x_m), span(|v| v.y_m));
        let sides: Vec<_> = (0..rotated.len())
            .filter_map(|i| side_extent(rotated[i], rotated[(i + 1) % rotated.len()], &rotated))
            .collect();
        for chord in chords {
            let (a, b) = (chord.a, chord.b);
            let settles = plain_outline && plain_point(a) && plain_point(b);
            // the outline carried from a to b, along x and along y
            let low = Point2d::new(a.x_m.min(b.x_m) + x.0, a.y_m.min(b.y_m) + y.0);
            let high = Point2d::new(a.x_m.max(b.x_m) + x.1, a.y_m.max(b.y_m) + y.1);
            let normal = side_extent(a, b, &rotated);
            let apart = |o: &ObstacleBounds<'_>| {
                if !settles || !o.plain {
                    return false;
                }
                if low.x_m > o.max.x_m + APART_M
                    || high.x_m < o.min.x_m - APART_M
                    || low.y_m > o.max.y_m + APART_M
                    || high.y_m < o.min.y_m - APART_M
                {
                    return true;
                }
                sides.iter().chain(&normal).any(|&(nx, ny, lo, hi)| {
                    let (at_a, at_b) = (nx * a.x_m + ny * a.y_m, nx * b.x_m + ny * b.y_m);
                    let (least, most) = extent_along(&o.obstacle.shape, nx, ny);
                    least > hi + at_a.max(at_b) + APART_M || most < lo + at_a.min(at_b) - APART_M
                })
            };
            let inside = |region: &KeepIn| match region {
                KeepIn::Rect { min, max } => {
                    settles
                        && low.x_m - min.x_m > APART_M
                        && max.x_m - high.x_m > APART_M
                        && low.y_m - min.y_m > APART_M
                        && max.y_m - high.y_m > APART_M
                }
                KeepIn::Circle { .. } => false,
            };
            if chord.obstacles.iter().all(|o| apart(o)) && chord.keep_in.iter().all(|r| inside(r)) {
                continue;
            }
            if !self.fits_measured(chord, &rotated, &apart, &inside) {
                return false;
            }
        }
        true
    }

    /// [`Self::fits`] for one chord, by the hull of `rotated` placed at
    /// both its ends, against the obstacles not read `apart` and the
    /// keep-in regions not read `inside`.
    fn fits_measured(
        &self,
        chord: &PhysicalChord<'_>,
        rotated: &[Point2d],
        apart: &impl Fn(&ObstacleBounds<'_>) -> bool,
        inside: &impl Fn(&KeepIn) -> bool,
    ) -> bool {
        #[cfg(test)]
        CHORDS_MEASURED.with(|count| count.set(count.get() + 1));
        let placed = |p: Point2d| {
            rotated
                .iter()
                .map(move |v| Point2d::new(p.x_m + v.x_m, p.y_m + v.y_m))
        };
        let hull = convex_hull(placed(chord.a).chain(placed(chord.b)).collect::<Vec<_>>());
        !(chord.obstacles.iter().any(|o| {
            !apart(o) && crate::geometry::outline_shape_clearance(&hull, &o.obstacle.shape) < 1e-9
        }) || chord.keep_in.iter().any(|region| {
            !inside(region)
                && match region {
                    KeepIn::Rect { min, max } => {
                        crate::geometry::outline_box_clearance(&hull, *min, *max) < 1e-9
                    }
                    KeepIn::Circle { center, radius_m } => hull
                        .iter()
                        .any(|p| crate::geometry::distance(*p, *center) > *radius_m - 1e-9),
                }
        }))
    }
}

/// The time on `samples` at which a plan reaches `fraction` of its path
/// distance. The end of the plan, fraction 1, is its whole `duration`, which
/// includes any wait after its last sample.
fn fraction_time(samples: &[TrajectorySample], duration: f64, fraction: f64) -> f64 {
    if fraction >= 1.0 {
        duration
    } else {
        distance_fraction_time(samples, fraction)
    }
}

/// One Rotation Lock span on a plan's samples ([`Trajectory::lock_bounds`]).
struct LockBound {
    entry: usize,
    exit: usize,
    /// The fraction the hold starts at, when it starts inside the leg.
    from: Option<f64>,
    /// The fraction the hold ends at, when it ends inside the leg.
    to: Option<f64>,
    /// The span holds no sample of its own.
    narrow: bool,
}

#[derive(Clone)]
struct Stage {
    entry: usize,
    exit: usize,
    angles: Vec<f64>,
    spatial: bool,
    fractions: Vec<f64>,
}

impl Stage {
    fn times(&self, samples: &[TrajectorySample], duration: f64) -> (f64, f64) {
        let mut entry = if self.spatial {
            samples[self.entry].time_s
        } else {
            f64::INFINITY
        };
        let mut exit = if self.spatial {
            samples[self.exit].time_s
        } else {
            0.0
        };
        for &fraction in &self.fractions {
            let time = fraction_time(samples, duration, fraction);
            entry = entry.min(time);
            exit = exit.max(time);
        }
        (entry, exit)
    }
}

/// A distance fraction's bracket is unchanged while only the clock is retimed.
enum FractionClock {
    Duration,
    Sample(usize),
    Blend(usize, usize, f64),
}

impl FractionClock {
    fn new(samples: &[TrajectorySample], fraction: f64) -> Self {
        let last = samples.len() - 1;
        if fraction >= 1.0 {
            return Self::Duration;
        }
        let start = samples[0].arc_length_m;
        let length = samples[last].arc_length_m - start;
        if length.is_nan() || length <= 1e-9 {
            return Self::Blend(0, last, fraction.max(0.0));
        }
        if fraction <= 0.0 {
            return Self::Sample(0);
        }
        let goal = start + fraction * length;
        let (mut lo, mut hi) = (0, last);
        while lo < hi {
            let mid = (lo + hi) / 2;
            if samples[mid].arc_length_m < goal {
                lo = mid + 1;
            } else {
                hi = mid;
            }
        }
        if lo == 0 {
            return Self::Sample(0);
        }
        let before = samples[lo - 1].arc_length_m;
        let span = samples[lo].arc_length_m - before;
        if span <= 1e-12 {
            Self::Sample(lo)
        } else {
            Self::Blend(lo - 1, lo, (goal - before) / span)
        }
    }

    /// The time the plan reaches the fraction. `waits[i]` is how long the
    /// robot stands at sample `i` before it drives on, a time `samples`
    /// counts into the step after that sample: a fraction inside the step is
    /// reached after the wait, in its share of the drive that follows.
    fn time(&self, samples: &[TrajectorySample], duration: f64, waits: &[f64]) -> f64 {
        match *self {
            Self::Duration => duration,
            Self::Sample(i) => samples[i].time_s,
            Self::Blend(a, b, fraction) => {
                let wait = waits.get(a).copied().unwrap_or(0.0);
                if wait > 0.0 {
                    let departs = samples[a].time_s + wait;
                    departs + fraction * (samples[b].time_s - departs)
                } else {
                    samples[a].time_s + fraction * (samples[b].time_s - samples[a].time_s)
                }
            }
        }
    }
}

struct StageClock<'a> {
    stage: &'a Stage,
    fractions: Vec<FractionClock>,
}

impl StageClock<'_> {
    fn times(&self, samples: &[TrajectorySample], duration: f64, waits: &[f64]) -> (f64, f64) {
        let mut entry = if self.stage.spatial {
            samples[self.stage.entry].time_s
        } else {
            f64::INFINITY
        };
        let mut exit = if self.stage.spatial {
            samples[self.stage.exit].time_s
        } else {
            0.0
        };
        for fraction in &self.fractions {
            let time = fraction.time(samples, duration, waits);
            entry = entry.min(time);
            exit = exit.max(time);
        }
        (entry, exit)
    }
}

impl FractionClock {
    /// The first sample at or past the fraction.
    fn sample(&self, last: usize) -> usize {
        match *self {
            Self::Duration => last,
            Self::Sample(i) | Self::Blend(_, i, _) => i,
        }
    }
}

impl StageClock<'_> {
    /// The first sample at or past everything the stage holds: its window's
    /// exit and each of its deadlines. A turn after the stage starts there.
    fn last_sample(&self, last: usize) -> usize {
        self.fractions
            .iter()
            .map(|fraction| fraction.sample(last))
            .chain(self.stage.spatial.then_some(self.stage.exit))
            .max()
            .unwrap_or(self.stage.exit)
    }

    /// The first sample at or past the earliest thing the stage holds: its
    /// window's entry or its first deadline. A turn before the stage ends
    /// by there.
    fn first_sample(&self, last: usize) -> usize {
        self.fractions
            .iter()
            .map(|fraction| fraction.sample(last))
            .chain(self.stage.spatial.then_some(self.stage.entry))
            .min()
            .unwrap_or(self.stage.entry)
    }

    /// Whether the stage is the plan's end alone: its time is the plan's
    /// duration, which includes any wait at the last sample.
    fn is_the_end(&self) -> bool {
        !self.stage.spatial
            && !self.fractions.is_empty()
            && self
                .fractions
                .iter()
                .all(|fraction| matches!(fraction, FractionClock::Duration))
    }
}

#[derive(Clone)]
struct Schedule {
    angles: Vec<f64>,
    lower_bound: f64,
}

impl Trajectory {
    fn fraction_time(&self, fraction: f64) -> f64 {
        self.time_at_distance_fraction(fraction)
    }

    #[cfg(test)]
    pub(crate) fn narrow_clearance_checks() -> usize {
        CLEARANCE_CHECKS.with(std::cell::Cell::get)
    }

    /// The exception carried by this plan, independent of cache or warm-up reuse.
    pub fn narrow_turn_warning(&self) -> Option<NarrowTurnWarning> {
        self.narrow_turn_warning
    }

    fn narrow_rotation(&self, clearance: &Clearance<'_>, profile: &AngularProfile) -> f64 {
        self.samples
            .windows(2)
            .filter(|pair| clearance.narrow(pair[0].position, pair[1].position))
            .map(|pair| wrap_pi(profile.at(pair[1].time_s).0 - profile.at(pair[0].time_s).0).abs())
            .sum()
    }

    /// Use open intervals first, retaining only schedules whose actual swept
    /// footprint clears and whose final timebase meets every authored deadline.
    pub(crate) fn relax_narrow_headings(
        &self,
        config: &ReplannerConfig,
        cross_mask: u64,
        mut certified: impl FnMut(&Self) -> bool,
    ) -> Option<Self> {
        let heading = &config.heading;
        let first = self.samples.first()?;
        let last = self.samples.last()?;
        let clearance = Clearance::new(config, cross_mask, [first.position, last.position])?;
        if heading.face_travel || heading.initial_angular_velocity_rad_s.abs() > 1e-9 {
            return None;
        }
        let cap = heading
            .keyframes
            .iter()
            .filter_map(|key| key.max_turn_rate_rad_s)
            .filter(|cap| cap.is_finite() && *cap > 0.0)
            .fold(heading.max_angular_velocity_rad_s, f64::min);
        let mut boundary_times = vec![0.0, self.duration_s];
        let mut previous_narrow = None;
        for pair in self.samples.windows(2) {
            let narrow = clearance.narrow(pair[0].position, pair[1].position);
            if previous_narrow != Some(narrow) {
                boundary_times.push(pair[0].time_s);
            }
            previous_narrow = Some(narrow);
        }
        let mut schedules = vec![(Vec::new(), 0.0)];
        let mut previous = 0.0;
        let mut angle = heading.start_heading_rad;
        for key in &heading.keyframes {
            let deadline = self.fraction_time(key.at_fraction);
            let duration = required_span(
                wrap_pi(key.angle_rad - angle),
                0.0,
                cap,
                heading.max_angular_acceleration_rad_s2,
            );
            if !deadline.is_finite()
                || deadline < previous
                || deadline > self.duration_s
                || !duration.is_finite()
                || duration <= 0.0 && wrap_pi(key.angle_rad - angle).abs() > 1e-9
                || previous + duration > deadline + 1e-9
            {
                return None;
            }
            let latest = (deadline - duration).max(previous);
            let mut starts = vec![latest, previous];
            for &boundary in &boundary_times {
                starts.push(boundary.clamp(previous, latest));
                starts.push((boundary - duration).clamp(previous, latest));
            }
            starts.sort_by(|a, b| {
                if clearance.narrow(first.position, first.position) {
                    a.total_cmp(b)
                } else {
                    b.total_cmp(a)
                }
            });
            starts.dedup_by(|a, b| (*a - *b).abs() < 1e-9);
            let mut next = Vec::new();
            for (turns, _) in schedules {
                for &start in &starts {
                    let mut turns = turns.clone();
                    turns.push((start, duration, key.angle_rad));
                    let profile = AngularProfile::scheduled(heading, &turns, self.duration_s, cap);
                    let cost = self.narrow_rotation(&clearance, &profile);
                    next.push((turns, cost));
                }
            }
            next.sort_by(|a, b| (a.1 * 1e9).round().total_cmp(&(b.1 * 1e9).round()));
            next.truncate(64);
            schedules = next;
            previous = deadline;
            angle = key.angle_rad;
        }
        for (turns, cost) in schedules {
            let profile = AngularProfile::scheduled(heading, &turns, self.duration_s, cap);
            if profile.required_scale() > 1.0 + 1e-8 {
                continue;
            }
            let mut candidate = self.clone();
            candidate.forget_reads();
            for sample in &mut candidate.samples {
                sample.target_heading_rad = profile.at(sample.time_s).0;
            }
            candidate.angular_profile = Some(profile);
            if candidate.meets_heading_deadlines(heading) && certified(&candidate) {
                candidate.narrow_turn_warning =
                    (cost > 1e-8).then_some(NarrowTurnWarning::HoldRelaxed);
                return Some(candidate);
            }
        }
        None
    }

    pub(crate) fn warn_narrow_rotation(&mut self, config: &ReplannerConfig, cross_mask: u64) {
        let (Some(first), Some(last)) = (self.samples.first(), self.samples.last()) else {
            return;
        };
        if let Some(clearance) = Clearance::new(config, cross_mask, [first.position, last.position])
        {
            let turning = self.samples.windows(2).any(|pair| {
                clearance.narrow(pair[0].position, pair[1].position)
                    && wrap_pi(pair[1].target_heading_rad - pair[0].target_heading_rad).abs() > 1e-9
            });
            if turning {
                self.narrow_turn_warning = Some(NarrowTurnWarning::HoldRelaxed);
            }
        }
    }

    /// Positive fractions are fractions of path distance, placed on the
    /// final timebase after retiming. A fraction-zero heading is due when
    /// stationary start alignment finishes, before the first translational
    /// sample.
    pub(crate) fn meets_heading_deadlines(&self, heading: &HeadingSpec) -> bool {
        heading.winning_keyframes().all(|key| {
            if !key.at_fraction.is_finite() || !(0.0..=1.0).contains(&key.at_fraction) {
                return false;
            }
            let time = if key.at_fraction <= 1e-9 {
                let Some(first) = self.samples.get(self.spline_prefix_samples) else {
                    return false;
                };
                first.time_s
            } else {
                self.fraction_time(key.at_fraction)
            };
            if !time.is_finite() || !(0.0..=self.duration_s).contains(&time) {
                return false;
            }
            let actual = self.sample(time).target_heading_rad;
            actual.is_finite()
                && key.angle_rad.is_finite()
                && wrap_pi(actual - key.angle_rad).abs() < 1e-8
        })
    }

    fn retime_narrow_schedule(
        &self,
        spatial: &[SpatialSample],
        constraints: TrajectoryConstraints,
        base_speeds: &[f64],
        stages: &[Stage],
        required: &[f64],
    ) -> Option<(Self, Vec<f64>)> {
        let mut speeds = base_speeds.to_vec();
        let mut waits = vec![0.0; speeds.len()];
        let rebuilt = std::cell::Cell::new(false);
        // Feasibility reads only the clock. Velocities are installed once the
        // accepted clock is complete, using the same spatial units and speeds.
        fn set_clock(
            result: &mut Trajectory,
            steps: impl Iterator<Item = Option<f64>>,
            waits: &[f64],
        ) {
            let mut time = 0.0;
            for (i, step) in steps.enumerate() {
                result.samples[i].time_s = time;
                time += waits[i];
                if let Some(step) = step {
                    time += step;
                }
            }
            result.samples.last_mut().unwrap().time_s = time;
            result.duration_s = time + waits[waits.len() - 1];
        }
        let travel_time = |i: usize, speeds: &[f64]| {
            let average = (speeds[i] + speeds[i + 1]) * 0.5;
            (average > 0.0)
                .then(|| (spatial[i + 1].arc_length_m - spatial[i].arc_length_m) / average)
        };
        let rebuild = |result: &mut Self, speeds: &[f64], waits: &[f64]| {
            rebuilt.set(true);
            set_clock(
                result,
                (0..speeds.len() - 1).map(|i| travel_time(i, speeds)),
                waits,
            );
        };
        let clocks: Vec<_> = stages
            .iter()
            .map(|stage| StageClock {
                stage,
                fractions: stage
                    .fractions
                    .iter()
                    .map(|&fraction| FractionClock::new(&self.samples, fraction))
                    .collect(),
            })
            .collect();
        let available = |plan: &Self, pair: &[StageClock<'_>], waits: &[f64]| {
            pair[1].times(&plan.samples, plan.duration_s, waits).0
                - pair[0].times(&plan.samples, plan.duration_s, waits).1
        };
        let mut candidate = self.clone();
        candidate.forget_reads();
        for _ in 0..32 {
            let missing = clocks
                .windows(2)
                .zip(required)
                .find(|(pair, duration)| available(&candidate, pair, &waits) + 1e-10 < **duration);
            let Some((pair, &duration)) = missing else {
                if rebuilt.get() {
                    for ((sample, point), speed) in
                        candidate.samples.iter_mut().zip(spatial).zip(&speeds)
                    {
                        sample.velocity = point.unit.scale(*speed);
                    }
                }
                return Some((candidate, waits));
            };
            let last = speeds.len() - 1;
            let (a, b) = (pair[0].last_sample(last), pair[1].first_sample(last));
            // A wait at a sample passes after the robot reaches it, so it
            // falls before the next stage only when that stage starts past
            // the sample, or is the plan's end, which a wait there extends.
            let ends = pair[1].is_the_end();
            if a > b || (a == b && !ends) {
                return None;
            }
            // A stopped boundary can absorb time without lowering the speed
            // reachable at passage entry. Otherwise brake at the latest sample
            // from which full acceleration can still recover the entry speed.
            let stopped_by = if ends { b } else { b - 1 };
            let mut stop = (a..=stopped_by)
                .find(|&i| speeds[i] <= 1e-12)
                .unwrap_or_else(|| {
                    let budget = constraints.max_acceleration_mps2;
                    (a..b)
                        .rev()
                        .find(|&i| {
                            2.0 * budget * (spatial[b].arc_length_m - spatial[i].arc_length_m)
                                >= speeds[b] * speeds[b]
                        })
                        .unwrap_or(a)
                });
            if speeds[stop] > 1e-12 {
                let stopped_at = |at: usize| {
                    let mut ceilings = speeds.clone();
                    ceilings[at] = 0.0;
                    profile_pass(spatial, constraints, ceilings, None, None, None)
                };
                let keeps_entry = |stopped: &[f64]| (stopped[0] - base_speeds[0]).abs() <= 1e-9;
                let keeps_exit = |stopped: &[f64]| {
                    (stopped[stopped.len() - 1] - base_speeds[base_speeds.len() - 1]).abs() <= 1e-9
                };
                // two stops a sample apart leave the step between them no
                // speed to be driven at
                let drives_on = |stopped: &[f64]| {
                    !stopped
                        .windows(2)
                        .any(|pair| pair[0] <= 1e-12 && pair[1] <= 1e-12)
                };
                let usable = |stopped: &[f64]| {
                    keeps_entry(stopped) && keeps_exit(stopped) && drives_on(stopped)
                };
                let mut stopped = stopped_at(stop);
                if !usable(&stopped) {
                    // The leg cannot stop there and keep the speeds it is
                    // entered and left at. A later stop is easier to brake
                    // for from the entry and an earlier one leaves more room
                    // to regain the exit speed, so the stops that keep both
                    // are one run of samples: it starts at the first the
                    // entry speed reaches and ends before the first that
                    // loses the exit speed. The leg stops at the first of
                    // the run that stands apart from its other stops, and
                    // has no plan from these speeds where the run is empty.
                    let mut reached = a;
                    if !keeps_entry(&stopped_at(a)) {
                        let mut short = a;
                        reached = stopped_by + 1;
                        while reached - short > 1 {
                            let middle = short + (reached - short) / 2;
                            if keeps_entry(&stopped_at(middle)) {
                                reached = middle;
                            } else {
                                short = middle;
                            }
                        }
                    }
                    let mut later = None;
                    for at in reached..=stopped_by {
                        let trial = stopped_at(at);
                        if !keeps_exit(&trial) {
                            break;
                        }
                        if keeps_entry(&trial) && drives_on(&trial) {
                            later = Some((at, trial));
                            break;
                        }
                    }
                    (stop, stopped) = later?;
                }
                rebuild(&mut candidate, &stopped, &waits);
                if available(&candidate, pair, &waits) >= duration {
                    let mut lo = 0.0;
                    let mut hi = speeds[stop];
                    let mut best = stopped;
                    let mut scratch = Vec::with_capacity(speeds.len());
                    for _ in 0..24 {
                        let cap = (lo + hi) * 0.5;
                        scratch.clone_from(&speeds);
                        scratch[stop] = cap;
                        let trial = profile_pass(spatial, constraints, scratch, None, None, None);
                        rebuild(&mut candidate, &trial, &waits);
                        if available(&candidate, pair, &waits) >= duration {
                            lo = cap;
                            scratch = std::mem::replace(&mut best, trial);
                        } else {
                            hi = cap;
                            scratch = trial;
                        }
                    }
                    speeds = best;
                    rebuild(&mut candidate, &speeds, &waits);
                    continue;
                }
                speeds = stopped;
            }
            // Waiting changes no speed, so each interval retains its travel time.
            let steps: Vec<_> = (0..speeds.len() - 1)
                .map(|i| travel_time(i, &speeds))
                .collect();
            let rebuild_wait = |candidate: &mut Self, waits: &[f64]| {
                rebuilt.set(true);
                set_clock(candidate, steps.iter().copied(), waits);
            };
            let old = waits[stop];
            let mut lo = 0.0;
            let mut hi = duration.max(1.0);
            let mut feasible = false;
            for _ in 0..20 {
                waits[stop] = old + hi;
                rebuild_wait(&mut candidate, &waits);
                if available(&candidate, pair, &waits) >= duration {
                    feasible = true;
                    break;
                }
                hi *= 2.0;
            }
            if !feasible {
                return None;
            }
            for _ in 0..40 {
                let mid = (lo + hi) * 0.5;
                waits[stop] = old + mid;
                rebuild_wait(&mut candidate, &waits);
                if available(&candidate, pair, &waits) >= duration {
                    hi = mid;
                } else {
                    lo = mid;
                }
            }
            waits[stop] = old + hi;
            rebuild_wait(&mut candidate, &waits);
        }
        None
    }

    /// Give each wait of a retimed plan its own sample. `inserted` names the
    /// samples that are not the spline grid's ([`Self::with_deadline_samples`]),
    /// in order; the plan keeps where each of the grid's samples went.
    fn expand_narrow_waits(&mut self, inserted: &[usize]) {
        self.forget_reads();
        let original = std::mem::take(&mut self.samples);
        let mut indices = Vec::with_capacity(original.len());
        for (i, sample) in original.iter().enumerate() {
            if inserted.binary_search(&i).is_err() {
                indices.push(self.samples.len());
            }
            self.samples.push(*sample);
            if sample.velocity.magnitude() > 1e-12 {
                continue;
            }
            let departure = if let Some(next) = original.get(i + 1) {
                let average = (sample.velocity.magnitude() + next.velocity.magnitude()) * 0.5;
                if average <= 0.0 {
                    continue;
                }
                next.time_s - (next.arc_length_m - sample.arc_length_m) / average
            } else {
                self.duration_s
            };
            if departure > sample.time_s + 1e-9 {
                let mut end = *sample;
                end.time_s = departure;
                end.target_heading_rad = self.angular_profile.as_ref().unwrap().at(departure).0;
                self.samples.push(end);
            }
        }
        if self.samples.len() != indices.len() {
            self.spline_sample_indices = indices;
        }
        for i in 0..self.samples.len() {
            self.samples[i].acceleration = compute_acceleration_at(&self.samples, i);
        }
    }

    /// Constrain a translational profile to fixed headings through every chord
    /// whose rotational disk is obstructed.
    pub(crate) fn constrain_narrow_headings<F: Fn(&Self) -> bool>(
        &mut self,
        config: &ReplannerConfig,
        spline: &Spline,
        cross_mask: u64,
        crossing_windows: &[(usize, usize, Option<f64>)],
        certify: F,
        original_profile: impl FnOnce() -> Option<Self>,
    ) -> Option<NarrowSchedule> {
        self.forget_reads();
        let last = self.samples.len().checked_sub(1)?;
        let lock_windows = self.lock_windows(&config.heading.rotation_locks);
        let clearance = match Clearance::new(
            config,
            cross_mask,
            [self.samples[0].position, self.samples[last].position],
        ) {
            Some(clearance) => clearance,
            None if !lock_windows.is_empty() => Clearance::open(),
            None => {
                return Some(NarrowSchedule {
                    constrained: false,
                    certified: false,
                })
            }
        };
        let mut held = crossing_windows.to_vec();
        held.extend(lock_windows);
        let crossing_windows = held.as_slice();
        // Without the narrow-spot switch only the Rotation Locks hold; the
        // caller certifies the scheduled profile's actual swept footprint.
        if !config.heading.no_narrow_turns {
            let constrained = self.schedule_narrow_windows(
                config,
                spline,
                &Clearance::open(),
                crossing_windows.to_vec(),
                None::<&F>,
                true,
            )?;
            return Some(NarrowSchedule {
                constrained,
                certified: false,
            });
        }
        let mut rotation_clear = config.pack.length_m > 0.0 && config.pack.width_m > 0.0;
        let mut windows = Vec::new();
        let mut physical = Vec::new();
        let append = |windows: &mut Vec<(usize, usize, Option<f64>)>, i| {
            if let Some(window) = windows.last_mut().filter(|w| w.1 == i) {
                window.1 = i + 1;
            } else {
                windows.push((i, i + 1, None));
            }
        };
        let mut boundary = clearance.boundary_disks(self.samples[0].position);
        for (i, pair) in self.samples.windows(2).enumerate() {
            let (a, b) = (pair[0].position, pair[1].position);
            let next = clearance.boundary_disks(b);
            let preferred = boundary.0
                || next.0
                || clearance
                    .obstacles
                    .iter()
                    .any(|o| o.within(a, b, clearance.turn_radius + 1e-9));
            if preferred {
                append(&mut windows, i);
                let blocked = config.obstacle_margin_m == 0.0
                    || boundary.1
                    || next.1
                    || clearance
                        .obstacles
                        .iter()
                        .any(|o| o.within(a, b, clearance.radius + 1e-9));
                rotation_clear &= !blocked;
                if blocked && config.obstacle_margin_m > 0.0 {
                    append(&mut physical, i);
                }
            }
            boundary = next;
        }
        let preferred = if config.obstacle_margin_m > 0.0 && windows != physical {
            Some(std::mem::replace(&mut windows, physical))
        } else {
            None
        };
        let fully_narrow = preferred
            .as_ref()
            .is_some_and(|windows| windows.len() == 1 && windows[0].0 == 0 && windows[0].1 == last);
        let original_duration = self.duration_s;
        // A direct path with a clear circumdisk needs no physical hold.
        // A margin schedule on this timebase has the same certificate.
        let margin_attempted =
            if rotation_clear && spline.segment_count() == 1 && crossing_windows.is_empty() {
                if let Some(preferred) = &preferred {
                    if self.schedule_narrow_windows(
                        config,
                        spline,
                        &clearance,
                        preferred.clone(),
                        Some(&certify),
                        true,
                    ) == Some(true)
                    {
                        return Some(NarrowSchedule {
                            constrained: true,
                            certified: true,
                        });
                    }
                    true
                } else {
                    false
                }
            } else {
                false
            };
        windows.extend_from_slice(crossing_windows);
        let constrained = self.schedule_narrow_windows(
            config,
            spline,
            &clearance,
            windows,
            None::<&F>,
            rotation_clear,
        )?;
        let Some(mut preferred) = preferred else {
            return Some(NarrowSchedule {
                constrained,
                certified: rotation_clear,
            });
        };
        if !constrained {
            *self = original_profile()?;
        }
        // Margin holds cannot change which physical route is admitted or add
        // time to its certified profile.
        if !self.meets_heading_deadlines(&config.heading)
            || config.heading.acceleration_is_bounded() && !self.has_bounded_heading()
            || !rotation_clear && !certify(self)
        {
            return None;
        }
        if self.samples.len() != last + 1 {
            preferred.clear();
            for (i, pair) in self.samples.windows(2).enumerate() {
                if clearance.narrow(pair[0].position, pair[1].position) {
                    append(&mut preferred, i);
                }
            }
            if !crossing_windows.is_empty() && self.spline_sample_indices.len() != last + 1 {
                self.warn_narrow_rotation(config, cross_mask);
                return Some(NarrowSchedule {
                    constrained: true,
                    certified: true,
                });
            }
            preferred.extend(crossing_windows.iter().map(|&(entry, exit, angle)| {
                (
                    self.spline_sample_indices[entry],
                    self.spline_sample_indices[exit],
                    angle,
                )
            }));
        } else {
            preferred.extend_from_slice(crossing_windows);
        }
        let turning = preferred.iter().any(|&(entry, exit, _)| {
            self.samples[entry..=exit].windows(2).any(|pair| {
                wrap_pi(pair[1].target_heading_rad - pair[0].target_heading_rad).abs() > 1e-9
            })
        });
        let scheduled = if !margin_attempted
            || !fully_narrow
                && (self.duration_s != original_duration || self.samples.len() != last + 1)
        {
            self.schedule_narrow_windows(
                config,
                spline,
                &clearance,
                preferred,
                Some(&certify),
                rotation_clear,
            )
        } else {
            None
        };
        if scheduled != Some(true) && turning {
            self.narrow_turn_warning = Some(NarrowTurnWarning::HoldRelaxed);
        }
        Some(NarrowSchedule {
            constrained: true,
            certified: true,
        })
    }

    /// The sample windows a leg's Rotation Locks hold, each with a free but
    /// constant heading: the samples from the first at or past the Lock to
    /// the last at or before the Key. The scheduler extends each window to
    /// the exact times the plan reaches the Lock and the Key
    /// ([`Self::lock_bounds`]).
    fn lock_windows(
        &self,
        spans: &[crate::rotation_locks::LockSpan],
    ) -> Vec<(usize, usize, Option<f64>)> {
        self.lock_bounds(spans)
            .into_iter()
            .map(|bound| (bound.entry, bound.exit, None))
            .collect()
    }

    /// Each Rotation Lock span's sample window and the fractions of path
    /// distance its hold starts and ends at, where those lie inside the leg.
    /// A span shorter than the sample spacing has no sample inside it; its
    /// window is one sample and its hold is timed by the fractions alone.
    fn lock_bounds(&self, spans: &[crate::rotation_locks::LockSpan]) -> Vec<LockBound> {
        let Some(last) = self.samples.len().checked_sub(1) else {
            return Vec::new();
        };
        let total = self.samples[last].arc_length_m;
        spans
            .iter()
            .map(|span| {
                let starts_at = !(span.entered_locked || span.from <= 0.0);
                let entry = if starts_at {
                    let at = span.from * total;
                    self.samples
                        .partition_point(|sample| sample.arc_length_m < at)
                        .min(last)
                } else {
                    0
                };
                let ends_at = span.to < 1.0;
                let exit = if ends_at {
                    let at = span.to * total;
                    self.samples
                        .partition_point(|sample| sample.arc_length_m <= at)
                        .saturating_sub(1)
                } else {
                    last
                };
                let narrow = exit < entry;
                LockBound {
                    entry: if narrow { exit } else { entry },
                    exit,
                    from: starts_at.then_some(span.from),
                    to: ends_at.then_some(span.to),
                    narrow,
                }
            })
            .collect()
    }

    /// Whether a chord outside every Rotation Lock span of `config` is too
    /// narrow for the footprint to turn in: a plan through it would need a
    /// hold the Locks did not ask for.
    pub(crate) fn narrow_outside_locks(&self, config: &ReplannerConfig, cross_mask: u64) -> bool {
        let (Some(first), Some(last)) = (self.samples.first(), self.samples.last()) else {
            return false;
        };
        let total = last.arc_length_m;
        let Some(clearance) = Clearance::new(config, cross_mask, [first.position, last.position])
        else {
            return false;
        };
        if total <= 0.0 {
            return false;
        }
        let spans = &config.heading.rotation_locks;
        self.samples.windows(2).any(|pair| {
            let (a, b) = (pair[0].arc_length_m / total, pair[1].arc_length_m / total);
            let locked = spans
                .iter()
                .any(|span| b >= span.from && a <= span.to || span.entered_locked && a <= span.to);
            !locked && clearance.narrow(pair[0].position, pair[1].position)
        })
    }

    /// Schedule the leg's turns around `windows` on the spline's sample
    /// grid. A schedule the plan may be retimed for that has none there is
    /// tried again on a grid with a sample at every heading deadline and
    /// Lock end ([`Self::with_deadline_samples`]): a stop falls on a sample,
    /// and two deadlines inside one step of the grid have none between them.
    fn schedule_narrow_windows<F: Fn(&Self) -> bool>(
        &mut self,
        config: &ReplannerConfig,
        spline: &Spline,
        clearance: &Clearance<'_>,
        windows: Vec<(usize, usize, Option<f64>)>,
        certify: Option<&F>,
        rotation_clear: bool,
    ) -> Option<bool> {
        let spatial = certify
            .is_none()
            .then(|| sample_spline(spline, crate::replanner::PROFILE_SAMPLING));
        let scheduled = self.schedule_narrow_windows_on(
            config,
            spatial.as_deref(),
            clearance,
            windows.clone(),
            certify,
            rotation_clear,
            &[],
        );
        if scheduled.is_some() {
            return scheduled;
        }
        let (mut finer, spatial, inserted) =
            self.with_deadline_samples(&config.heading, &spatial?)?;
        // a window's samples keep their place among the inserted ones
        let moved = |index: usize| {
            inserted
                .iter()
                .fold(index, |at, &sample| at + usize::from(sample <= at))
        };
        // a Lock's window is the finer grid's own, which has a sample at
        // the Lock and one at the Key
        let locks = self.lock_windows(&config.heading.rotation_locks);
        let finer_locks = finer.lock_windows(&config.heading.rotation_locks);
        let windows = windows
            .into_iter()
            .map(
                |window| match locks.iter().position(|lock| *lock == window) {
                    Some(lock) => finer_locks[lock],
                    None => (moved(window.0), moved(window.1), window.2),
                },
            )
            .collect();
        let scheduled = finer.schedule_narrow_windows_on(
            config,
            Some(&spatial),
            clearance,
            windows,
            certify,
            rotation_clear,
            &inserted,
        )?;
        if scheduled {
            *self = finer;
        }
        Some(scheduled)
    }

    /// The plan on a finer grid, with that grid's spatial samples and the
    /// indices of the samples added: in every step of `spatial` that holds a
    /// heading deadline or a Lock's end, a sample at each of them and one
    /// midway between each two neighbours, and in the step on either side of
    /// a deadline that sits on a sample, one midway, so that a stop at a
    /// deadline stands a sample apart from the next. An added sample lies on the
    /// chord of its step at the speed a constant acceleration over the step
    /// passes it at, which leaves every other sample its time. `None` where
    /// the plan is not on `spatial`'s grid or no step holds a deadline.
    fn with_deadline_samples(
        &self,
        heading: &HeadingSpec,
        spatial: &[SpatialSample],
    ) -> Option<(Self, Vec<SpatialSample>, Vec<usize>)> {
        if spatial.len() != self.samples.len()
            || !self.spline_sample_indices.is_empty()
            || self.spline_prefix_samples != 0
        {
            return None;
        }
        let last = self.samples.len().checked_sub(1)?;
        let length = self.samples[last].arc_length_m - self.samples[0].arc_length_m;
        if length.is_nan() || length <= 1e-9 {
            return None;
        }
        let mut deadlines: Vec<f64> = heading
            .keyframes
            .iter()
            .map(|key| key.at_fraction)
            .chain(
                heading
                    .rotation_locks
                    .iter()
                    .flat_map(|span| [span.from, span.to]),
            )
            .filter(|fraction| *fraction > 0.0 && *fraction < 1.0)
            .collect();
        deadlines.sort_by(f64::total_cmp);
        deadlines.dedup();
        // by step, the arc lengths of the deadlines inside it; a step beside
        // a deadline that sits on a sample gains its midpoint alone
        let mut gains: std::collections::BTreeMap<usize, Vec<f64>> = Default::default();
        for fraction in deadlines {
            let (before, on) = match FractionClock::new(&self.samples, fraction) {
                FractionClock::Blend(before, _, share) if share <= 1e-9 => (before, Some(before)),
                FractionClock::Blend(_, after, share) if share >= 1.0 - 1e-9 => {
                    (after, Some(after))
                }
                FractionClock::Blend(before, _, _) => (before, None),
                FractionClock::Sample(at) => (at, Some(at)),
                FractionClock::Duration => continue,
            };
            match on {
                None => gains
                    .entry(before)
                    .or_default()
                    .push(self.samples[0].arc_length_m + fraction * length),
                Some(at) => {
                    for step in [at.checked_sub(1), (at < last).then_some(at)]
                        .into_iter()
                        .flatten()
                    {
                        gains.entry(step).or_default();
                    }
                }
            }
        }
        if gains.is_empty() {
            return None;
        }
        let mut finer = self.clone();
        finer.forget_reads();
        finer.samples.clear();
        let mut grid = Vec::with_capacity(spatial.len());
        let mut inserted = Vec::new();
        let mut gains = gains.into_iter().peekable();
        for step in 0..=last {
            let (from, here) = (self.samples[step], spatial[step]);
            finer.samples.push(from);
            grid.push(here);
            let Some((_, arcs)) = gains.next_if(|(at, _)| *at == step) else {
                continue;
            };
            let (to, there) = (self.samples[step + 1], spatial[step + 1]);
            let span = to.arc_length_m - from.arc_length_m;
            let mut points = Vec::with_capacity(arcs.len() * 2 + 1);
            let mut previous = from.arc_length_m;
            for arc in arcs.into_iter().chain(std::iter::once(to.arc_length_m)) {
                points.push((previous + arc) * 0.5);
                if arc < to.arc_length_m {
                    points.push(arc);
                }
                previous = arc;
            }
            let (entry, exit) = (from.velocity.magnitude(), to.velocity.magnitude());
            for arc in points {
                let share = (arc - from.arc_length_m) / span;
                let blend = |a: f64, b: f64| a + share * (b - a);
                let towards = Vector2d::new(
                    blend(here.unit.dx_m, there.unit.dx_m),
                    blend(here.unit.dy_m, there.unit.dy_m),
                );
                let unit = if towards.magnitude() > 1e-9 {
                    towards.scale(1.0 / towards.magnitude())
                } else {
                    here.unit
                };
                let speed = blend(entry * entry, exit * exit).max(0.0).sqrt();
                let behind = finer.samples[finer.samples.len() - 1];
                let average = (behind.velocity.magnitude() + speed) * 0.5;
                let position = Point2d::new(
                    blend(from.position.x_m, to.position.x_m),
                    blend(from.position.y_m, to.position.y_m),
                );
                inserted.push(finer.samples.len());
                finer.samples.push(TrajectorySample {
                    time_s: if average > 0.0 {
                        behind.time_s + (arc - behind.arc_length_m) / average
                    } else {
                        behind.time_s
                    },
                    arc_length_m: arc,
                    position,
                    velocity: unit.scale(speed),
                    acceleration: from.acceleration,
                    target_heading_rad: from.target_heading_rad,
                });
                grid.push(SpatialSample {
                    position,
                    tangent: unit.scale(blend(here.length, there.length)),
                    curvature: blend(here.curvature, there.curvature),
                    arc_length_m: arc,
                    unit,
                    length: blend(here.length, there.length),
                });
            }
        }
        Some((finer, grid, inserted))
    }

    #[allow(clippy::too_many_arguments)]
    fn schedule_narrow_windows_on<F: Fn(&Self) -> bool>(
        &mut self,
        config: &ReplannerConfig,
        spatial: Option<&[SpatialSample]>,
        clearance: &Clearance<'_>,
        mut windows: Vec<(usize, usize, Option<f64>)>,
        certify: Option<&F>,
        rotation_clear: bool,
        inserted: &[usize],
    ) -> Option<bool> {
        self.forget_reads();
        let allow_retime = certify.is_none();
        let heading = &config.heading;
        let last = self.samples.len().checked_sub(1)?;
        windows.sort_by_key(|w| w.0);
        let mut merged: Vec<(usize, usize, Option<f64>)> = Vec::new();
        for (entry, exit, required) in windows {
            if let Some(prev) = merged.last_mut().filter(|w| w.1 >= entry) {
                if let (Some(a), Some(b)) = (prev.2, required) {
                    if wrap_pi(a - b).abs() > 1e-9 {
                        return None;
                    }
                }
                prev.1 = prev.1.max(exit);
                prev.2 = prev.2.or(required);
            } else {
                merged.push((entry, exit, required));
            }
        }
        if merged.is_empty() {
            return Some(false);
        }
        // Each hold brakes the turn to zero. The summed angular reach of
        // the open intervals bounds every schedule on this timebase.
        if !allow_retime && !heading.face_travel && heading.initial_angular_velocity_rad_s == 0.0 {
            let cap = heading
                .keyframes
                .iter()
                .filter_map(|key| key.max_turn_rate_rad_s)
                .filter(|cap| cap.is_finite() && *cap > 0.0)
                .fold(heading.max_angular_velocity_rad_s, f64::min);
            let alpha = heading.max_angular_acceleration_rad_s2;
            let reach = |time: f64| {
                if time <= 0.0 {
                    return 0.0;
                }
                (cap * time / 1.5).min(alpha * time * time / 6.0)
            };
            let mut previous: f64 = 0.0;
            let mut angle = heading.start_heading_rad;
            for key in &heading.keyframes {
                let end = self.fraction_time(key.at_fraction);
                let mut cursor = previous;
                let mut available = 0.0;
                for &(entry, exit, _) in &merged {
                    let entry = self.samples[entry].time_s.min(end).max(previous);
                    let exit = self.samples[exit].time_s.min(end).max(previous);
                    available += reach(entry - cursor);
                    cursor = cursor.max(exit);
                }
                available += reach(end - cursor);
                if wrap_pi(key.angle_rad - angle).abs() > available + 1e-9 {
                    return None;
                }
                previous = end;
                angle = key.angle_rad;
            }
        }
        let nominal = {
            let mut t = self.clone();
            bake_headings(&mut t.samples, heading, &mut TravelHeadings::default());
            t.samples
        };
        let mut goals: Vec<(usize, f64, f64)> = heading
            .keyframes
            .iter()
            .map(|key| {
                let time = self.fraction_time(key.at_fraction);
                let i = self.samples.partition_point(|s| s.time_s < time).min(last);
                (i, key.angle_rad, key.at_fraction)
            })
            .collect();
        let final_angle = if heading.face_travel {
            nominal[last].target_heading_rad
        } else {
            heading
                .keyframes
                .last()
                .map_or(heading.start_heading_rad, |k| k.angle_rad)
        };
        goals.push((last, final_angle, 1.0));
        let cap = heading
            .keyframes
            .iter()
            .filter_map(|k| k.max_turn_rate_rad_s)
            .filter(|c| c.is_finite() && *c > 0.0)
            .fold(heading.max_angular_velocity_rad_s, f64::min);
        let mut stages = vec![Stage {
            entry: 0,
            exit: 0,
            angles: vec![heading.start_heading_rad],
            spatial: true,
            fractions: Vec::new(),
        }];
        let lock_bounds = self.lock_bounds(&heading.rotation_locks);
        for &(entry, exit, mut required) in &merged {
            // A Lock holds from exactly where it is to exactly where its Key
            // is, which the window's samples only bracket.
            let mut fractions = Vec::new();
            let mut spatial = true;
            for bound in lock_bounds
                .iter()
                .filter(|bound| bound.entry >= entry && bound.exit <= exit)
            {
                fractions.extend(bound.from);
                fractions.extend(bound.to);
                spatial &= !(bound.narrow && entry == exit);
            }
            let locked = !fractions.is_empty();
            let (window_start, window_end) = Stage {
                entry,
                exit,
                angles: Vec::new(),
                spatial,
                fractions: fractions.clone(),
            }
            .times(&self.samples, self.duration_s);
            if entry == 0 {
                if required.is_some_and(|r| wrap_pi(r - heading.start_heading_rad).abs() > 1e-9) {
                    return None;
                }
                required = Some(heading.start_heading_rad);
                if heading.initial_angular_velocity_rad_s.abs() > 1e-9 {
                    return None;
                }
            }
            for &(_, angle, fraction) in &goals {
                let time = self.fraction_time(fraction);
                if time >= window_start && time <= window_end {
                    fractions.push(fraction);
                    if required.is_some_and(|r| wrap_pi(r - angle).abs() > 1e-9) {
                        return None;
                    }
                    required = Some(angle);
                }
            }
            // A heading due between a Lock's first sample and the sample
            // before it is due before the Lock all the same.
            let before = goals
                .iter()
                .rev()
                .find(|(i, _, fraction)| {
                    *i < entry || (locked && self.fraction_time(*fraction) < window_start)
                })
                .map_or(heading.start_heading_rad, |(_, a, _)| *a);
            let after = goals
                .iter()
                .find(|(i, _, _)| *i > exit)
                .map_or(final_angle, |(_, a, _)| *a);
            let direction = (self.samples[exit].position.y_m - self.samples[entry].position.y_m)
                .atan2_p(self.samples[exit].position.x_m - self.samples[entry].position.x_m);
            let physical_chords = if rotation_clear {
                Vec::new()
            } else {
                clearance.physical_chords(&self.samples[entry..=exit])
            };
            let mut angles = required.map_or_else(
                || {
                    vec![
                        before,
                        after,
                        nominal[entry].target_heading_rad,
                        nominal[exit].target_heading_rad,
                        direction,
                        direction + std::f64::consts::PI,
                        direction + std::f64::consts::FRAC_PI_2,
                        direction - std::f64::consts::FRAC_PI_2,
                    ]
                },
                |angle| vec![angle],
            );
            if required.is_none() && !heading.face_travel {
                let previous = merged
                    .iter()
                    .filter(|w| w.1 < entry)
                    .map(|w| w.1)
                    .max()
                    .unwrap_or(0);
                let next = merged
                    .iter()
                    .filter(|w| w.0 > exit)
                    .map(|w| w.0)
                    .min()
                    .unwrap_or(last);
                let delta = wrap_pi(after - before);
                let reach = |time: f64| {
                    (cap * time / 1.5)
                        .min(heading.max_angular_acceleration_rad_s2 * time * time / 6.0)
                        .min(delta.abs())
                };
                // These angles use all the free time on either side without
                // slowing that side. The other side can then finish its turn
                // while translation accelerates toward the passage.
                angles.push(
                    before
                        + delta.signum()
                            * reach(self.samples[entry].time_s - self.samples[previous].time_s),
                );
                angles.push(
                    after
                        - delta.signum()
                            * reach(self.samples[next].time_s - self.samples[exit].time_s),
                );
            }
            for a in &mut angles {
                *a = wrap_pi(*a);
            }
            angles.sort_by(f64::total_cmp);
            angles.dedup_by(|a, b| wrap_pi(*a - *b).abs() < 1e-9);
            // A clear physical disk certifies every held angle on that chord.
            // Nearby obstacles and keep-in bounds are independent of the angle.
            angles.retain(|&angle| {
                let turn = wrap_pi(after - before);
                let partial = wrap_pi(angle - before);
                let on_authored_turn = required.is_some()
                    || heading.face_travel
                    || (partial.abs() <= turn.abs() + 1e-9 && partial * turn >= -1e-9);
                on_authored_turn && clearance.fits(&physical_chords, angle)
            });
            if angles.is_empty() {
                return None;
            }
            stages.push(Stage {
                entry,
                exit,
                angles,
                spatial,
                fractions,
            });
        }
        for (i, angle, fraction) in goals {
            if !stages
                .iter()
                .skip(1)
                .any(|s| s.fractions.contains(&fraction))
            {
                stages.push(Stage {
                    entry: i,
                    exit: i,
                    angles: vec![angle],
                    spatial: false,
                    fractions: vec![fraction],
                });
            }
        }
        stages.sort_by(|a, b| {
            a.times(&self.samples, self.duration_s)
                .0
                .total_cmp(&b.times(&self.samples, self.duration_s).0)
        });
        let turn_time = |a: f64, b: f64, first: bool| {
            let initial = if first {
                heading.initial_angular_velocity_rad_s
            } else {
                0.0
            };
            required_span(
                wrap_pi(b - a),
                initial,
                cap.max(initial.abs()),
                heading.max_angular_acceleration_rad_s2,
            )
        };
        let mut schedules = vec![Schedule {
            angles: vec![heading.start_heading_rad],
            lower_bound: 0.0,
        }];
        for (index, pair) in stages.windows(2).enumerate() {
            let available = pair[1].times(&self.samples, self.duration_s).0
                - pair[0].times(&self.samples, self.duration_s).1;
            let feasible = |required: f64| {
                required.is_finite()
                    && !(available <= 0.0 && required > 0.0)
                    && (allow_retime || required <= available + 1e-10)
            };
            if schedules.len() == 1 && pair[1].angles.len() == 1 {
                let schedule = &mut schedules[0];
                let angle = pair[1].angles[0];
                let required = turn_time(*schedule.angles.last()?, angle, index == 0);
                if !feasible(required) {
                    return None;
                }
                schedule.angles.push(angle);
                schedule.lower_bound += (required - available).max(0.0);
                continue;
            }
            let mut next = Vec::new();
            for schedule in schedules {
                for &angle in &pair[1].angles {
                    let required = turn_time(*schedule.angles.last()?, angle, index == 0);
                    if !feasible(required) {
                        continue;
                    }
                    let mut candidate = schedule.clone();
                    candidate.angles.push(angle);
                    candidate.lower_bound += (required - available).max(0.0);
                    next.push(candidate);
                }
            }
            next.sort_by(|a, b| a.lower_bound.total_cmp(&b.lower_bound));
            // Keep both sides of a turn and alternative passage orientations
            // without allowing a long route's combinations to grow exponentially.
            next.truncate(64);
            if next.is_empty() {
                return None;
            }
            schedules = next;
        }
        if spatial.is_some_and(|spatial| spatial.len() != self.samples.len()) {
            return None;
        }
        let base_speeds: Vec<_> = if allow_retime {
            self.samples
                .iter()
                .map(|s| s.velocity.magnitude())
                .collect()
        } else {
            Vec::new()
        };
        let original_duration = self.duration_s;
        let mut best: Option<Self> = None;
        for schedule in schedules {
            if best
                .as_ref()
                .is_some_and(|b| b.duration_s <= original_duration + schedule.lower_bound + 1e-10)
            {
                continue;
            }
            // Equal consecutive headings share one hold. Retiming can move a
            // fractional deadline into a spatial hold; their union must keep
            // the full spatial exit before the next turn begins.
            let mut joined: Vec<Stage> = Vec::new();
            let mut angles: Vec<f64> = Vec::new();
            for (stage, &angle) in stages.iter().zip(&schedule.angles) {
                if angles
                    .last()
                    .is_some_and(|&last| wrap_pi(last - angle).abs() < 1e-9)
                    && !(angles.len() == 1 && heading.initial_angular_velocity_rad_s.abs() > 1e-9)
                {
                    let previous = joined.last_mut()?;
                    if stage.spatial {
                        if previous.spatial {
                            previous.entry = previous.entry.min(stage.entry);
                            previous.exit = previous.exit.max(stage.exit);
                        } else {
                            previous.entry = stage.entry;
                            previous.exit = stage.exit;
                            previous.spatial = true;
                        }
                    }
                    previous.fractions.extend_from_slice(&stage.fractions);
                } else {
                    joined.push(stage.clone());
                    angles.push(angle);
                }
            }
            let stages = &joined;
            let required: Vec<_> = angles
                .windows(2)
                .enumerate()
                .map(|(i, angles)| turn_time(angles[0], angles[1], i == 0))
                .collect();
            if !allow_retime
                && stages.windows(2).zip(&required).any(|(pair, duration)| {
                    pair[1].times(&self.samples, self.duration_s).0
                        - pair[0].times(&self.samples, self.duration_s).1
                        + 1e-10
                        < *duration
                })
            {
                continue;
            }
            let candidate = if let Some(spatial) = spatial {
                self.retime_narrow_schedule(
                    spatial,
                    config.constraints,
                    &base_speeds,
                    stages,
                    &required,
                )
            } else {
                Some((self.clone(), Vec::new()))
            };
            let Some((mut candidate, waits)) = candidate else {
                continue;
            };
            // A retimed plan counts each wait into the step after the sample
            // the robot waits at, until the waits are expanded below.
            let waited = waits.iter().any(|&wait| wait > 0.0);
            let times = |stage: &Stage, plan: &Self| {
                if !waited {
                    return stage.times(&plan.samples, plan.duration_s);
                }
                StageClock {
                    stage,
                    fractions: stage
                        .fractions
                        .iter()
                        .map(|&fraction| FractionClock::new(&plan.samples, fraction))
                        .collect(),
                }
                .times(&plan.samples, plan.duration_s, &waits)
            };
            let mut turns = Vec::new();
            for (i, (pair, &duration)) in stages.windows(2).zip(&required).enumerate() {
                let (a, b) = (times(&pair[0], &candidate).1, times(&pair[1], &candidate).0);
                if b - a + 1e-9 < duration {
                    return None;
                }
                if duration > 0.0 {
                    let start = if i == 0 && heading.initial_angular_velocity_rad_s.abs() > 1e-9 {
                        a
                    } else {
                        (b - duration).max(a)
                    };
                    turns.push((start, duration, angles[i + 1]));
                }
            }
            let profile = AngularProfile::scheduled(heading, &turns, candidate.duration_s, cap);
            if profile.required_scale() > 1.0 + 1e-8 {
                continue;
            }
            for sample in &mut candidate.samples {
                sample.target_heading_rad = profile.at(sample.time_s).0;
            }
            candidate.angular_profile = Some(profile);
            candidate.expand_narrow_waits(inserted);
            candidate.forget_reads();
            if best
                .as_ref()
                .map_or(true, |b| candidate.duration_s < b.duration_s)
            {
                best = Some(candidate);
            }
            if best
                .as_ref()
                .is_some_and(|b| b.duration_s <= original_duration + 1e-10)
            {
                break;
            }
        }
        let best = best?;
        if !rotation_clear && certify.is_some_and(|check| !check(&best)) {
            return None;
        }
        *self = best;
        Some(true)
    }
}

#[cfg(test)]
mod retime_tests {
    use super::*;

    #[test]
    fn narrow_retiming_preserves_spatial_and_fractional_stage_bits() {
        // odd seeds give stages 1 and 2 a fraction (1/3, 2/3) as well as a
        // sample; a fraction is a share of path distance, so those stages sit
        // where the plan's arc reaches it, near but not at samples last / 3
        // and 2 * last / 3. A zero digest is a stage pairing no retiming fits.
        const EXPECTED: [u64; 64] = [
            0xf451_479f_260c_1eef,
            0x25a1_8de3_587e_8626,
            0x63df_ddff_4b48_1ede,
            0x6303_3bd0_229d_9d67,
            0xcc2a_37bd_71d3_1920,
            0x232b_9609_305c_98dc,
            0xd59b_9147_da18_5fe5,
            0x49c0_ff64_4728_a40e,
            0x5f49_9579_f486_2618,
            0x6428_2e27_ab91_7c29,
            0x1911_4433_888f_fd5c,
            0x625c_a742_cf79_233c,
            0x1b7b_f3b0_36e0_fe2d,
            0x2678_c1c2_4bfa_c0db,
            0x79e2_b11f_37e6_7028,
            0xbf58_11f8_1700_9e0f,
            0xfde4_dbe1_a866_9aff,
            0xa3b9_72f7_f61f_29b1,
            0xbb50_b3a4_0e5d_dfdd,
            0x0dd7_adac_bb29_2f38,
            0x8ae4_4f22_4f41_efc7,
            0x8556_4e72_697a_d05f,
            0xfdc2_c870_a1dc_aba0,
            0x7874_c955_eb18_189c,
            0x3322_90ca_8134_cdc3,
            0xd8f8_3110_b769_9492,
            0xfc27_d296_d709_3cfe,
            0x33ed_896c_da80_9518,
            0xb55b_8807_1f99_e8f8,
            0x972d_eaa5_3278_94b9,
            0x61c9_24a0_5ba2_b80c,
            0x0fd2_b8b5_66ab_721f,
            0x6f5d_2841_a2cd_5bb0,
            0x2eaa_9ca0_de5f_8677,
            0xce70_6a6a_7b59_b127,
            0xaca6_40ee_7c4a_707b,
            0x6fb3_5f00_67de_e5fb,
            0x69d9_3297_c80b_0d26,
            0x92d8_90be_825d_9e9a,
            0x1eac_65f9_ea74_9ac8,
            0xf41f_3d0f_2c21_77f8,
            0x084d_2df5_0fb3_7d5b,
            0x7790_2cc2_6621_1d7b,
            0x9c79_69a5_3418_acf8,
            0x722d_2990_8723_4883,
            0xaf10_7ece_b34a_9bc6,
            0x13d2_a05e_e669_072c,
            0x7a30_8458_9079_3b6a,
            0xff7c_958b_90c1_331a,
            0x50dc_f596_ce5e_0dd8,
            0x9ead_33db_9aa2_0529,
            0xa7c7_dd04_2a30_5a3b,
            0xda37_253c_ef5c_d33a,
            0xfde9_b6ba_38f4_0d48,
            0x5601_718d_84cc_708e,
            0x08a5_e3da_47b9_5e74,
            0x76c3_48b4_eefa_a161,
            0xc81b_f02e_cc77_85c4,
            0x4038_7f73_6c3c_1e45,
            0xaed8_5365_cc55_7d60,
            0xeafa_4f14_65b1_d8a7,
            0x528f_04ce_677b_24aa,
            0xf173_2bdb_bb19_c1a0,
            0xa6e9_dbc0_e37b_7686,
        ];
        for (seed, expected) in EXPECTED.into_iter().enumerate() {
            let spline = Spline::fit_catmull_rom(&[
                Point2d::new(0.0, 0.0),
                Point2d::new(1.0 + (seed % 3) as f64, 0.5),
                Point2d::new(4.0, 1.0 + (seed % 5) as f64 * 0.25),
                Point2d::new(6.0, 0.0),
            ])
            .unwrap();
            let constraints = TrajectoryConstraints {
                max_velocity_mps: 1.0 + (seed % 4) as f64,
                max_acceleration_mps2: [0.25, 1.0, 4.0, 8.0][seed % 4],
                max_centripetal_mps2: 3.0,
                start_velocity_mps: if seed % 3 == 0 { 0.2 } else { 0.0 },
                end_velocity_mps: if seed % 5 == 0 { 0.2 } else { 0.0 },
                max_steer_rate_radps: 0.0,
                mecanum: None,
                drive: None,
            };
            let plan = Trajectory::build(&spline, constraints, 16, &HeadingSpec::hold(0.0));
            let spatial = sample_spline(&spline, 16);
            assert_eq!(spatial.len(), plan.samples.len());
            let speeds: Vec<_> = plan
                .samples
                .iter()
                .map(|s| s.velocity.magnitude())
                .collect();
            let last = speeds.len() - 1;
            let stages: Vec<_> = [0, last / 3, 2 * last / 3, last]
                .into_iter()
                .enumerate()
                .map(|(i, at)| Stage {
                    entry: at,
                    exit: at,
                    angles: vec![0.0],
                    spatial: i == 0 || i == 3 || seed % 2 == 0,
                    fractions: if i > 0 && i < 3 && seed % 2 != 0 {
                        vec![i as f64 / 3.0]
                    } else {
                        Vec::new()
                    },
                })
                .collect();
            let required = [
                plan.duration_s * (seed % 4) as f64 / 6.0,
                plan.duration_s * ((seed / 4) % 4) as f64 / 4.0,
                plan.duration_s * ((seed / 16) % 4) as f64 / 6.0,
            ];
            let timed = plan
                .retime_narrow_schedule(&spatial, constraints, &speeds, &stages, &required)
                .map(|(timed, _)| timed);
            assert_eq!(
                timed.as_ref().map_or(0, Trajectory::bits_digest),
                expected,
                "case {seed}"
            );
            if let Some(timed) = timed {
                assert!(timed.samples.windows(2).all(|w| w[0].time_s <= w[1].time_s));
                assert_eq!(timed.samples[0].velocity, plan.samples[0].velocity);
                assert_eq!(timed.samples[last].velocity, plan.samples[last].velocity);
            }
        }
    }
}

#[cfg(test)]
mod clock_identity_tests {
    use super::*;

    #[test]
    fn fraction_brackets_keep_retimed_and_stationary_bits() {
        let spline =
            Spline::fit_catmull_rom(&[Point2d::new(0.0, 0.0), Point2d::new(5.0, 1.0)]).unwrap();
        let mut samples = Trajectory::build(
            &spline,
            TrajectoryConstraints::defaults(),
            50,
            &HeadingSpec::hold(0.0),
        )
        .samples;
        for stationary in [false, true] {
            if stationary {
                for sample in &mut samples {
                    sample.arc_length_m = 0.0;
                }
            }
            for fraction in [-0.1, 0.0, 0.1, 0.3, 0.6, 0.8, 1.0, 1.1, f64::NAN] {
                let clock = FractionClock::new(&samples, fraction);
                for factor in [1.0, 1.2, 0.8] {
                    for sample in &mut samples {
                        sample.time_s *= factor;
                    }
                    let duration = samples.last().unwrap().time_s + 0.1;
                    assert_eq!(
                        clock.time(&samples, duration, &[]).to_bits(),
                        fraction_time(&samples, duration, fraction).to_bits()
                    );
                }
            }
        }
    }
}

#[cfg(test)]
mod fits_tests {
    use super::*;
    use crate::field::Alliance;

    struct Random(u64);

    impl Random {
        fn unit(&mut self) -> f64 {
            self.0 ^= self.0 << 13;
            self.0 ^= self.0 >> 7;
            self.0 ^= self.0 << 17;
            (self.0 >> 11) as f64 / (1_u64 << 53) as f64
        }

        fn within(&mut self, low: f64, high: f64) -> f64 {
            low + (high - low) * self.unit()
        }

        fn pick(&mut self, count: usize) -> usize {
            ((self.unit() * count as f64) as usize).min(count - 1)
        }
    }

    fn moved(shape: &Shape, dx: f64, dy: f64) -> Shape {
        let at = |p: &Point2d| Point2d::new(p.x_m + dx, p.y_m + dy);
        match shape {
            Shape::Rectangle { min, max } => Shape::Rectangle {
                min: at(min),
                max: at(max),
            },
            Shape::Polygon { vertices } => Shape::Polygon {
                vertices: vertices.iter().map(at).collect(),
            },
            Shape::Circle { center, radius_m } => Shape::Circle {
                center: at(center),
                radius_m: *radius_m,
            },
        }
    }

    /// The hull of `outline` turned to `angle` and placed at both ends of
    /// the chord, as [`Clearance::fits`] measures against.
    fn swept(outline: &[Point2d], angle: f64, a: Point2d, b: Point2d) -> Vec<Point2d> {
        let (sin, cos) = angle.sin_cos_p();
        let placed = |p: Point2d| {
            outline.iter().map(move |v| {
                Point2d::new(
                    p.x_m + (v.x_m * cos - v.y_m * sin),
                    p.y_m + (v.x_m * sin + v.y_m * cos),
                )
            })
        };
        convex_hull(placed(a).chain(placed(b)).collect::<Vec<_>>())
    }

    /// [`Clearance::fits`] with every clearance measured.
    fn measured(clearance: &Clearance<'_>, chords: &[PhysicalChord<'_>], angle: f64) -> bool {
        chords.iter().all(|chord| {
            let hull = swept(&clearance.outline, angle, chord.a, chord.b);
            !(chord
                .obstacles
                .iter()
                .any(|o| crate::geometry::outline_shape_clearance(&hull, &o.obstacle.shape) < 1e-9)
                || chord.keep_in.iter().any(|region| match region {
                    KeepIn::Rect { min, max } => {
                        crate::geometry::outline_box_clearance(&hull, *min, *max) < 1e-9
                    }
                    KeepIn::Circle { center, radius_m } => hull
                        .iter()
                        .any(|p| crate::geometry::distance(*p, *center) > *radius_m - 1e-9),
                }))
        })
    }

    /// A held outline carried along a chord fits where its measured
    /// clearances say it does, whichever of them [`Clearance::fits`] reads
    /// without measuring: seeded outlines, headings and chords against
    /// rectangles, polygons and circles standing from overlapping through
    /// a nanometre and a micrometre apart to well clear, inside keep-in
    /// rectangles and circles as near, and with numbers outside those the
    /// shortcuts take.
    #[test]
    fn an_outline_fits_where_its_measured_clearances_say() {
        let mut random = Random(0x6669_7473_5f74_6573);
        let near = [-0.05, -1e-7, 0.0, 5e-10, 2e-9, 3e-7, 9.9e-7];
        let clear = [1.1e-6, 2e-6, 5e-6, 1e-3, 0.05, 0.4];
        let (mut fit, mut blocked) = (0, 0);
        CHORDS_MEASURED.with(|count| count.set(0));
        for case in 0..30_000 {
            // every other case stands clear of everything by a little or a lot
            let gaps: Vec<f64> = if case % 2 == 0 {
                clear.to_vec()
            } else {
                near.iter().chain(&clear).copied().collect()
            };
            let (hx, hy) = (random.within(0.2, 0.5), random.within(0.2, 0.5));
            let reach = if case % 3 == 0 {
                random.within(0.0, 0.3)
            } else {
                0.0
            };
            let mut outline = vec![
                Point2d::new(-hx, -hy),
                Point2d::new(hx + reach, -hy),
                Point2d::new(hx + reach, hy),
                Point2d::new(-hx, hy),
            ];
            if case % 11 == 0 {
                // an outline that is not convex
                outline.insert(2, Point2d::new(0.5 * hx, 0.0));
            }
            let angle = match case % 5 {
                0 => std::f64::consts::FRAC_PI_2 * random.pick(4) as f64,
                _ => random.within(-3.2, 3.2),
            };
            let mut a = Point2d::new(random.within(1.0, 15.0), random.within(1.0, 7.0));
            let step = if case % 9 == 0 {
                0.0
            } else {
                random.within(0.0, 0.12)
            };
            let way = random.within(-3.2, 3.2);
            let mut b = Point2d::new(a.x_m + step * way.cos_p(), a.y_m + step * way.sin_p());
            match case % 997 {
                // numbers the shortcuts leave to the measured clearance
                1 => a.x_m = 1e-150,
                2 => b.y_m = 2e6,
                3 => a.y_m = f64::NAN,
                _ => {}
            }
            let hull = swept(&outline, angle, a, b);
            let radius = outline
                .iter()
                .map(|p| p.x_m.hypot_p(p.y_m))
                .fold(0.0, f64::max);
            let mut obstacles = Vec::new();
            for _ in 0..1 + random.pick(3) {
                let bearing = random.within(-3.2, 3.2);
                let off = random.within(0.3, 1.5);
                let center =
                    Point2d::new(a.x_m + off * bearing.cos_p(), a.y_m + off * bearing.sin_p());
                let size = random.within(0.05, 0.6);
                let mut shape = match random.pick(3) {
                    0 => Shape::Rectangle {
                        min: Point2d::new(center.x_m - size, center.y_m - 0.5 * size),
                        max: Point2d::new(center.x_m + size, center.y_m + 0.5 * size),
                    },
                    1 => {
                        let turn = random.within(0.0, 1.0);
                        Shape::Polygon {
                            vertices: (0..6)
                                .map(|k| {
                                    let at = turn + std::f64::consts::TAU * f64::from(k) / 6.0;
                                    Point2d::new(
                                        center.x_m + size * at.cos_p(),
                                        center.y_m + size * at.sin_p(),
                                    )
                                })
                                .collect(),
                        }
                    }
                    _ => Shape::Circle {
                        center,
                        radius_m: size,
                    },
                };
                // moved along the bearing until it stands about the gap away
                let gap = gaps[random.pick(gaps.len())];
                for _ in 0..3 {
                    let now = crate::geometry::outline_shape_clearance(&hull, &shape);
                    if !now.is_finite() {
                        break;
                    }
                    let by = gap - now;
                    shape = moved(&shape, by * bearing.cos_p(), by * bearing.sin_p());
                }
                if case % 991 == 5 {
                    if let Shape::Polygon { vertices } = &mut shape {
                        vertices[0].x_m += 1e-150;
                        vertices[1].y_m = 1e-120;
                    }
                }
                obstacles.push(Obstacle {
                    id: String::new(),
                    shape,
                    alliance: Alliance::Neutral,
                    note: None,
                });
            }
            let (low, high) = hull.iter().fold(
                (
                    Point2d::new(f64::INFINITY, f64::INFINITY),
                    Point2d::new(f64::NEG_INFINITY, f64::NEG_INFINITY),
                ),
                |(low, high), p| {
                    (
                        Point2d::new(low.x_m.min(p.x_m), low.y_m.min(p.y_m)),
                        Point2d::new(high.x_m.max(p.x_m), high.y_m.max(p.y_m)),
                    )
                },
            );
            let mut wall = || gaps[random.pick(gaps.len())].max(-1e-3);
            let mut keep_in = vec![KeepIn::Rect {
                min: Point2d::new(low.x_m - wall(), low.y_m - wall()),
                max: Point2d::new(high.x_m + wall(), high.y_m + wall()),
            }];
            if case % 4 == 0 {
                let farthest = hull
                    .iter()
                    .map(|p| crate::geometry::distance(*p, a))
                    .fold(0.0, f64::max);
                keep_in.push(KeepIn::Circle {
                    center: a,
                    radius_m: farthest + wall(),
                });
            }
            let clearance = Clearance {
                outline,
                radius,
                turn_radius: radius,
                obstacles: obstacles.iter().map(ObstacleBounds::of).collect(),
                keep_in,
            };
            let chords = [PhysicalChord {
                a,
                b,
                obstacles: clearance.obstacles.iter().collect(),
                keep_in: clearance.keep_in.iter().collect(),
            }];
            let fits = clearance.fits(&chords, angle);
            assert_eq!(
                fits,
                measured(&clearance, &chords, angle),
                "case {case}: {:?} at {angle} from {a:?} to {b:?} against {obstacles:?} in {:?}",
                clearance.outline,
                clearance.keep_in
            );
            if fits {
                fit += 1;
            } else {
                blocked += 1;
            }
        }
        assert!(
            fit > 2_000 && blocked > 2_000,
            "{fit} fit, {blocked} blocked"
        );
        let measured = CHORDS_MEASURED.with(std::cell::Cell::get);
        assert!(
            (15_000..28_000).contains(&measured),
            "{measured} of 30000 chords measured"
        );
    }
}
