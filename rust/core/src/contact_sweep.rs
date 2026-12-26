//! Whether a trajectory, as it will be driven, carries the robot's body into
//! an obstacle, terrain it does not cross or a field wall where its heading
//! turns where no certificate swept the outline.
//!
//! A leg facing its travel with no heading profile takes the travel tangent
//! at every sample, and the graph and the spline certificates sweep its
//! outline turned to each edge and along each curve. Its heading leaves the
//! tangent in two places: a start at rest snaps from its own heading to the
//! tangent between the first two samples, and a corner between two segments
//! turns the heading at one point. The check reads those intervals
//! ([`TANGENT_STEP_RAD`]) on the poses the follower is handed, heading
//! included, read as [`Trajectory::sample`] reads them, and is continuous in
//! time over each:
//!
//! - Between two samples where the heading holds and the center moves along
//!   the chord, the test is exact. Against a wall every vertex's clearance
//!   moves linearly, so the least stands at an end. Against a convex part
//!   of an obstacle the overlap of the two projections on each separating
//!   axis moves linearly at either side, so the times the body overlaps a
//!   part by more than [`CONTACT_NOISE_M`] on every axis form one interval,
//!   found by intersecting one per axis. A disk, or an outline against a
//!   circle, enters exactly where the chord comes nearer than the radius.
//! - Anywhere else no point of the body moves farther than the center's
//!   travel plus the body's reach times the heading's sweep, and a clearance
//!   changes by no more than the farthest any point moves. An interval whose
//!   ends clear by more than that motion allows clears; any other is halved
//!   until it does or a pose found inside ends the check.
//!
//! Each interval is first read by the box the body sweeps over it: the
//! chord's box plus the box of each hull corner's arc about the center. Only
//! an obstacle or wall that box comes near is measured, and most turns stand
//! clear of everything. An outline whose box stands apart from an
//! obstacle's box reads the gap between the boxes, and against a shape's
//! convex parts the widest gap a separating axis shows bounds the outline's
//! clearance from below next; only an interval no bound settles measures the
//! outline in full.
//!
//! Where the body meets an obstacle or wall at the trajectory's start, its
//! end or an authored via, the contact is the route's own and the planner's
//! rules for a parked end govern it: where one end of an interval is in the
//! run of samples in contact around that point, no deeper than the point
//! stands, and the other is in such a run or clear, the interval is read
//! against the run's depth instead of against contact, and a held heading
//! carried along its chord is left out.

use crate::field::{Obstacle, Point2d, Shape};
use crate::geometry::{distance_point_to_segment, outline_shape_clearance};
use crate::portable_math::PortableMath;
use crate::replanner::ReplannerConfig;
use crate::trajectory::{Trajectory, TrajectoryState};

/// The deepest a pose may stand inside an obstacle or wall and still count
/// as clear: 1 um. A route planned to graze a corner or slide along a face
/// at exactly the body's reach measures zero give or take rounding in the
/// last bits of field coordinates of a few metres (about 1e-15 m), and the
/// planner's own outline skin is 0.1 um; 1 um sits above both and two orders
/// of magnitude below the 0.1 mm no follower resolves.
pub(crate) const CONTACT_NOISE_M: f64 = 1e-6;

/// How many times one interval may be halved: from a 20 ms profile step at
/// 6 m/s, 2^-30 of it is about 0.1 nm of travel.
const MAX_DEPTH: u32 = 30;

/// The poses one check may measure in its halvings before it reads the
/// trajectory as entering: a turning body that holds within a micrometre of
/// contact over a long stretch would otherwise halve until every interval
/// is as short as its motion allows.
const MAX_HALVINGS: usize = 1 << 15;

/// Where a trajectory first enters something it must stay out of.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Entry {
    /// trajectory time of the pose found inside (s)
    pub time_s: f64,
    /// that pose's signed clearance, below `-CONTACT_NOISE_M` (m); minus
    /// infinity where the check ran out of halvings
    pub clearance_m: f64,
    /// the obstacle's index in the checked set, or `obstacles + wall` for
    /// the walls in the order low x, high x, low y, high y
    pub index: usize,
}

/// A convex part of an obstacle: its corners and its sides' unit normals.
struct Part {
    corners: Vec<Point2d>,
    normals: Vec<(f64, f64)>,
}

impl Part {
    fn of(corners: Vec<Point2d>) -> Self {
        let normals = normals(&corners);
        Part { corners, normals }
    }
}

/// What the body is checked against: an obstacle's shape, or one of the
/// field's four walls, as the side of the field it bounds.
enum Item<'a> {
    /// the shape, its bounding box, and its convex parts once read
    /// ([`Item::parts`])
    Shape(
        &'a Shape,
        (Point2d, Point2d),
        std::cell::OnceCell<std::rc::Rc<Vec<Part>>>,
    ),
    /// the wall's axis (0 for x, 1 for y), its coordinate, and +1 where the
    /// field lies above it or -1 below
    Wall(usize, f64, f64),
}

struct Body {
    /// the outline in the robot frame, or empty for a disk
    outline: Vec<Point2d>,
    /// the outline's convex hull, which bounds its depth into a convex part
    hull: Vec<Point2d>,
    /// the unit normals of the hull's sides in the robot frame
    normals: Vec<(f64, f64)>,
    /// the distance of each corner of the hull from the robot's center
    radii: Vec<f64>,
    /// the outline's circumradius, or the disk's radius
    reach: f64,
    /// the last heading placed and its sine and cosine: a held heading
    /// places every pose at the same turn
    turn: std::cell::Cell<(u64, f64, f64)>,
}

/// A placed hull and its sides' unit normals.
type PlacedHull = (Vec<Point2d>, Vec<(f64, f64)>);

/// The body placed at one pose: its center, the sine and cosine of its
/// heading and its outline, turned once for every obstacle read against
/// it, and its hull and the hull's side normals once one is asked for
/// ([`Placed::hull`]).
struct Placed {
    center: Point2d,
    turn: (f64, f64),
    outline: Vec<Point2d>,
    hull: std::cell::OnceCell<PlacedHull>,
}

impl Placed {
    /// The hull of `body`, placed as this pose places it, and its sides'
    /// unit normals.
    fn hull(&self, body: &Body) -> (&[Point2d], &[(f64, f64)]) {
        let (hull, normals) = self.hull.get_or_init(|| {
            let (s, c) = self.turn;
            let center = self.center;
            (
                body.hull
                    .iter()
                    .map(|v| {
                        Point2d::new(
                            center.x_m + c * v.x_m - s * v.y_m,
                            center.y_m + s * v.x_m + c * v.y_m,
                        )
                    })
                    .collect(),
                body.normals
                    .iter()
                    .map(|&(x, y)| (c * x - s * y, s * x + c * y))
                    .collect(),
            )
        });
        (hull, normals)
    }
}

impl Body {
    fn of(config: &ReplannerConfig) -> Self {
        match config.robot_footprint.as_ref() {
            Some(footprint) => {
                let outline = footprint.effective_vertices();
                let hull = crate::field::convex_hull(outline.clone());
                Body {
                    normals: normals(&hull),
                    radii: hull.iter().map(|v| v.x_m.hypot_p(v.y_m)).collect(),
                    hull,
                    outline,
                    reach: footprint.circumradius_m(),
                    turn: std::cell::Cell::new((0, 0.0, 1.0)),
                }
            }
            None => Body {
                outline: Vec::new(),
                hull: Vec::new(),
                normals: Vec::new(),
                radii: Vec::new(),
                reach: config.robot_radius_m.max(0.0),
                turn: std::cell::Cell::new((0, 0.0, 1.0)),
            },
        }
    }

    /// [`Body::of`], kept per thread for the last body asked for: every
    /// check of one robot's plans reads the same body.
    fn kept(config: &ReplannerConfig) -> std::rc::Rc<Body> {
        thread_local! {
            static KEPT: std::cell::RefCell<Option<(Vec<u64>, std::rc::Rc<Body>)>> =
                const { std::cell::RefCell::new(None) };
        }
        let mut key = vec![config.robot_radius_m.to_bits()];
        crate::pathfinding::push_footprint(&mut key, config.robot_footprint.as_ref());
        KEPT.with(|kept| {
            let mut kept = kept.borrow_mut();
            match kept.as_ref() {
                Some((bits, body)) if *bits == key => std::rc::Rc::clone(body),
                _ => {
                    let body = std::rc::Rc::new(Body::of(config));
                    *kept = Some((key, std::rc::Rc::clone(&body)));
                    body
                }
            }
        })
    }

    fn place(&self, state: &TrajectoryState) -> Placed {
        let center = state.position;
        if self.outline.is_empty() {
            return Placed {
                center,
                turn: (0.0, 1.0),
                outline: Vec::new(),
                hull: std::cell::OnceCell::new(),
            };
        }
        let heading = state.target_heading_rad;
        let (s, c) = match self.turn.get() {
            (bits, s, c) if bits == heading.to_bits() => (s, c),
            _ => {
                let (s, c) = heading.sin_cos_p();
                self.turn.set((heading.to_bits(), s, c));
                (s, c)
            }
        };
        let turn = |v: &Point2d| {
            Point2d::new(
                center.x_m + c * v.x_m - s * v.y_m,
                center.y_m + s * v.x_m + c * v.y_m,
            )
        };
        Placed {
            center,
            turn: (s, c),
            outline: self.outline.iter().map(turn).collect(),
            hull: std::cell::OnceCell::new(),
        }
    }
}

impl Body {
    /// The box the body stays inside while its center moves along the chord
    /// from `a` to `b` and its heading turns the short way from one's to the
    /// other's, as [`Trajectory::sample`] moves it between two samples: the
    /// chord's box plus the box of each hull corner's arc about the center.
    /// A convex body lies inside the box of its corners at every instant.
    fn swept_box(&self, a: (Point2d, f64), b: (Point2d, f64)) -> (Point2d, Point2d) {
        self.swept_box_from(a.0, b.0, self.turned_box(a.1, b.1))
    }

    /// [`Self::swept_box`] of the chord from `a` to `b`, given what
    /// [`Self::turned_box`] gives for its headings.
    fn swept_box_from(
        &self,
        a: Point2d,
        b: Point2d,
        (lo, hi): (Point2d, Point2d),
    ) -> (Point2d, Point2d) {
        let (clo, chi) = (
            Point2d::new(a.x_m.min(b.x_m), a.y_m.min(b.y_m)),
            Point2d::new(a.x_m.max(b.x_m), a.y_m.max(b.y_m)),
        );
        if self.hull.is_empty() {
            let r = self.reach;
            return (
                Point2d::new(clo.x_m - r, clo.y_m - r),
                Point2d::new(chi.x_m + r, chi.y_m + r),
            );
        }
        (
            Point2d::new(clo.x_m + lo.x_m, clo.y_m + lo.y_m),
            Point2d::new(chi.x_m + hi.x_m, chi.y_m + hi.y_m),
        )
    }

    /// The box about the center that each hull corner's arc keeps to while
    /// the heading turns the short way from `from` to `to`; nothing for a
    /// body with no hull, which [`Self::swept_box_from`] reads by its reach.
    fn turned_box(&self, from: f64, to: f64) -> (Point2d, Point2d) {
        if self.hull.is_empty() {
            return (Point2d::new(0.0, 0.0), Point2d::new(0.0, 0.0));
        }
        let turn = crate::field::wrap_pi(to - from);
        let whole = turn.abs() >= std::f64::consts::PI - 1e-9;
        let (sa, ca) = from.sin_cos_p();
        let (sb, cb) = if turn == 0.0 {
            (sa, ca)
        } else {
            to.sin_cos_p()
        };
        // whether the arc from `p` turned by `turn` passes the direction `u`:
        // short of half a turn, `u` lies within it exactly when it stands on
        // the turn's side of `p` and `q` stands on the turn's side of `u`
        let passes = |p: Point2d, q: Point2d, u: (f64, f64)| {
            whole
                || (turn != 0.0
                    && (p.x_m * u.1 - p.y_m * u.0) * turn >= 0.0
                    && (u.0 * q.y_m - u.1 * q.x_m) * turn >= 0.0)
        };
        let (mut lo, mut hi) = (Point2d::new(0.0, 0.0), Point2d::new(0.0, 0.0));
        for (k, (v, &r)) in self.hull.iter().zip(&self.radii).enumerate() {
            let p = Point2d::new(ca * v.x_m - sa * v.y_m, sa * v.x_m + ca * v.y_m);
            let q = Point2d::new(cb * v.x_m - sb * v.y_m, sb * v.x_m + cb * v.y_m);
            let right = if passes(p, q, (1.0, 0.0)) {
                r
            } else {
                p.x_m.max(q.x_m)
            };
            let left = if passes(p, q, (-1.0, 0.0)) {
                -r
            } else {
                p.x_m.min(q.x_m)
            };
            let up = if passes(p, q, (0.0, 1.0)) {
                r
            } else {
                p.y_m.max(q.y_m)
            };
            let down = if passes(p, q, (0.0, -1.0)) {
                -r
            } else {
                p.y_m.min(q.y_m)
            };
            if k == 0 {
                (lo, hi) = (Point2d::new(left, down), Point2d::new(right, up));
            } else {
                lo = Point2d::new(lo.x_m.min(left), lo.y_m.min(down));
                hi = Point2d::new(hi.x_m.max(right), hi.y_m.max(up));
            }
        }
        (lo, hi)
    }
}

impl Item<'_> {
    /// The shape's convex parts ([`convex_parts`]), read the first time they
    /// are asked for; none for a wall.
    fn parts(&self) -> &[Part] {
        match self {
            Item::Shape(shape, _, parts) => parts.get_or_init(|| kept_parts(shape)),
            Item::Wall(..) => &[],
        }
    }

    /// A lower bound on the body's clearance from this item at any heading,
    /// read from its center: the center's distance less the reach. It moves
    /// by no more than the center does.
    fn disk(&self, at: Point2d, reach: f64) -> f64 {
        match self {
            Item::Shape(shape, (min, max), _) => {
                // the box's distance is no more than the shape's, and the
                // same for a rectangle; only a box within reach needs the
                // shape's own
                let dx = (min.x_m - at.x_m).max(at.x_m - max.x_m).max(0.0);
                let dy = (min.y_m - at.y_m).max(at.y_m - max.y_m).max(0.0);
                if dx > reach || dy > reach || matches!(shape, Shape::Rectangle { .. }) {
                    return (dx * dx + dy * dy).sqrt() - reach;
                }
                crate::visibility_graph::point_shape_distance(at, shape) - reach
            }
            Item::Wall(axis, at_m, side) => (coordinate(at, *axis) - at_m) * side - reach,
        }
    }

    /// The body's signed clearance: for a disk the same as
    /// [`Self::disk`], for an outline its gap while apart and, overlapping,
    /// minus its depth: the shortest move that parts the outline's hull from
    /// the deepest convex part it overlaps. An outline whose box stands apart
    /// from the shape's box reads the gap between the boxes, which is no more
    /// than its own.
    fn clearance(&self, body: &Body, placed: &Placed) -> f64 {
        if body.outline.is_empty() {
            return self.disk(placed.center, body.reach);
        }
        match self {
            Item::Shape(shape, aabb, _) => {
                let apart = box_gap(&placed.outline, aabb);
                if apart > 0.0 {
                    return apart;
                }
                let gap = outline_shape_clearance(&placed.outline, shape);
                if gap >= 0.0 {
                    return gap;
                }
                let parts = self.parts();
                if parts.is_empty() {
                    return gap;
                }
                // the outline's own measure reads a hair below zero where
                // only edges cross, however far they cross
                let depth = parts
                    .iter()
                    .map(|part| {
                        let (hull, normals) = placed.hull(body);
                        convex_depth(hull, normals, part)
                    })
                    .fold(0.0, f64::max);
                -depth.max(-gap)
            }
            Item::Wall(axis, at_m, side) => placed
                .outline
                .iter()
                .map(|v| (coordinate(*v, *axis) - at_m) * side)
                .fold(f64::INFINITY, f64::min),
        }
    }

    /// A lower bound on [`Self::clearance`] cheaper to read: a wall's or a
    /// circle's clearance itself, and against a shape's convex parts the
    /// widest gap any separating axis shows between the outline's hull and
    /// the nearest part, or the disk's bound where an axis shows none.
    fn bound(&self, body: &Body, placed: &Placed) -> f64 {
        match self {
            Item::Shape(_, aabb, _)
                if !body.outline.is_empty() && box_gap(&placed.outline, aabb) > 0.0 =>
            {
                box_gap(&placed.outline, aabb).max(self.disk(placed.center, body.reach))
            }
            Item::Shape(..) if !body.outline.is_empty() && !self.parts().is_empty() => {
                let gap = self
                    .parts()
                    .iter()
                    .map(|part| {
                        let (hull, normals) = placed.hull(body);
                        convex_gap(hull, normals, part)
                    })
                    .fold(f64::INFINITY, f64::min);
                let disk = self.disk(placed.center, body.reach);
                if gap > 0.0 {
                    gap.max(disk)
                } else {
                    disk
                }
            }
            _ => self.clearance(body, placed),
        }
    }

    /// Whether the disk of `reach` about a center somewhere in the box from
    /// `lo` to `hi` can come near this item at all.
    fn near_box(&self, lo: Point2d, hi: Point2d, reach: f64) -> bool {
        match self {
            Item::Shape(_, (min, max), _) => {
                !(hi.x_m + reach < min.x_m
                    || lo.x_m - reach > max.x_m
                    || hi.y_m + reach < min.y_m
                    || lo.y_m - reach > max.y_m)
            }
            Item::Wall(axis, at_m, side) => {
                let nearest = if *side > 0.0 {
                    coordinate(lo, *axis)
                } else {
                    coordinate(hi, *axis)
                };
                (nearest - at_m) * side < reach
            }
        }
    }

    /// Where, if anywhere, the body enters this item while its center moves
    /// along the chord from `a` to `b` at a steady rate and its heading holds
    /// (the exact test of the module's header): the fraction of the chord
    /// and the clearance there. `None` where it stays out.
    fn enters_on_chord(
        &self,
        body: &Body,
        a: &Placed,
        b: Point2d,
        (ca, cb): (f64, f64),
    ) -> Option<(f64, f64)> {
        let pa = a.center;
        let shift = Point2d::new(b.x_m - pa.x_m, b.y_m - pa.y_m);
        match self {
            // every vertex moves linearly: the least stands at an end
            Item::Wall(..) => None.filter(|_| ca.min(cb) < -CONTACT_NOISE_M),
            Item::Shape(shape, _, _) => {
                if body.outline.is_empty() {
                    let gap = chord_shape_distance(pa, b, shape) - body.reach;
                    return (gap < -CONTACT_NOISE_M)
                        .then(|| nearest_fraction(pa, b, shape))
                        .map(|f| (f, gap));
                }
                if let Shape::Circle { center, radius_m } = shape {
                    // the circle's center, moving against the outline held
                    // where it stands at `a`
                    let to = Point2d::new(center.x_m - shift.x_m, center.y_m - shift.y_m);
                    let gap = chord_polygon_distance(*center, to, a.hull(body).0) - radius_m;
                    return (gap < -CONTACT_NOISE_M).then_some((0.5, gap));
                }
                self.parts().iter().find_map(|part| {
                    let (hull, normals) = a.hull(body);
                    chord_overlap(hull, normals, part, shift)
                })
            }
        }
    }
}

/// The gap between the box of `points` and the box `aabb`, no more than
/// the distance between the hull of `points` and anything inside `aabb`;
/// zero or less where the boxes overlap.
fn box_gap(points: &[Point2d], (min, max): &(Point2d, Point2d)) -> f64 {
    let (mut lo, mut hi) = (points[0], points[0]);
    for p in &points[1..] {
        lo = Point2d::new(lo.x_m.min(p.x_m), lo.y_m.min(p.y_m));
        hi = Point2d::new(hi.x_m.max(p.x_m), hi.y_m.max(p.y_m));
    }
    (min.x_m - hi.x_m)
        .max(lo.x_m - max.x_m)
        .max(min.y_m - hi.y_m)
        .max(lo.y_m - max.y_m)
}

fn coordinate(p: Point2d, axis: usize) -> f64 {
    if axis == 0 {
        p.x_m
    } else {
        p.y_m
    }
}

/// `shape`'s convex parts: a rectangle's corners, a convex polygon, the
/// pieces of one that is not ([`crate::geometry::convex_pieces`]); none for
/// a circle, whose outline clearance already reads its depth.
fn convex_parts(shape: &Shape) -> Vec<Part> {
    match shape {
        Shape::Rectangle { min, max } => vec![Part::of(vec![
            *min,
            Point2d::new(max.x_m, min.y_m),
            *max,
            Point2d::new(min.x_m, max.y_m),
        ])],
        Shape::Polygon { vertices } => crate::geometry::convex_pieces(shape)
            .unwrap_or_else(|| vec![vertices.clone()])
            .into_iter()
            .map(Part::of)
            .collect(),
        Shape::Circle { .. } => Vec::new(),
    }
}

/// How many polygons' convex parts each thread keeps ([`kept_parts`]).
const KEPT_PARTS: usize = 256;

thread_local! {
    /// the convex parts of the polygons checked, by their corners' bits: a
    /// polygon's pieces are cut once for every plan checked against it
    static PARTS: std::cell::RefCell<std::collections::HashMap<Vec<u64>, std::rc::Rc<Vec<Part>>>> =
        std::cell::RefCell::default();
}

/// [`convex_parts`], kept per thread for a polygon by its corners' bits.
fn kept_parts(shape: &Shape) -> std::rc::Rc<Vec<Part>> {
    let Shape::Polygon { vertices } = shape else {
        return std::rc::Rc::new(convex_parts(shape));
    };
    let key: Vec<u64> = vertices
        .iter()
        .flat_map(|v| [v.x_m.to_bits(), v.y_m.to_bits()])
        .collect();
    if let Some(parts) = PARTS.with(|kept| kept.borrow().get(&key).cloned()) {
        return parts;
    }
    let parts = std::rc::Rc::new(convex_parts(shape));
    PARTS.with(|kept| {
        let mut kept = kept.borrow_mut();
        if kept.len() >= KEPT_PARTS {
            kept.clear();
        }
        kept.insert(key, std::rc::Rc::clone(&parts));
    });
    parts
}

/// The unit normals of every side of `polygon`.
fn normals(polygon: &[Point2d]) -> Vec<(f64, f64)> {
    let n = polygon.len();
    (0..n)
        .filter_map(|i| {
            let (p, q) = (polygon[i], polygon[(i + 1) % n]);
            let (x, y) = (p.y_m - q.y_m, q.x_m - p.x_m);
            let length = (x * x + y * y).sqrt();
            (length > 0.0).then(|| (x / length, y / length))
        })
        .collect()
}

fn project(points: &[Point2d], (x, y): (f64, f64)) -> (f64, f64) {
    points
        .iter()
        .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), p| {
            let at = x * p.x_m + y * p.y_m;
            (lo.min(at), hi.max(at))
        })
}

/// How deep convex `a`, its sides' normals `normals`, overlaps the convex
/// `part`, by separating axes: the least overlap of their projections on any
/// side normal of either, zero where an axis parts them.
fn convex_depth(a: &[Point2d], normals: &[(f64, f64)], part: &Part) -> f64 {
    let mut depth = f64::INFINITY;
    for &axis in normals.iter().chain(&part.normals) {
        let (alo, ahi) = project(a, axis);
        let (blo, bhi) = project(&part.corners, axis);
        depth = depth.min((ahi - blo).min(bhi - alo));
        if depth <= 0.0 {
            return 0.0;
        }
    }
    if depth.is_finite() {
        depth
    } else {
        0.0
    }
}

/// The widest gap between the projections of convex `a` and the convex
/// `part` on any side normal of either: no more than the distance between
/// them where it is positive, and minus their overlap where no axis parts
/// them.
fn convex_gap(a: &[Point2d], normals: &[(f64, f64)], part: &Part) -> f64 {
    let mut gap = f64::NEG_INFINITY;
    for &axis in normals.iter().chain(&part.normals) {
        let (alo, ahi) = project(a, axis);
        let (blo, bhi) = project(&part.corners, axis);
        gap = gap.max((blo - ahi).max(alo - bhi));
    }
    gap
}

/// Where convex `a`, translated by up to `shift`, overlaps the convex `part`
/// by more than [`CONTACT_NOISE_M`] on every separating axis: the middle of
/// that stretch as a fraction of the shift, and minus the overlap there.
/// On each axis both sides of the overlap move linearly with the shift, so
/// each axis allows one interval of fractions and they intersect in one.
fn chord_overlap(
    a: &[Point2d],
    normals: &[(f64, f64)],
    part: &Part,
    shift: Point2d,
) -> Option<(f64, f64)> {
    let (mut from, mut to) = (0.0_f64, 1.0_f64);
    let mut axes = Vec::with_capacity(normals.len() + part.normals.len());
    for &axis in normals.iter().chain(&part.normals) {
        let (alo, ahi) = project(a, axis);
        let (blo, bhi) = project(&part.corners, axis);
        let d = shift.x_m * axis.0 + shift.y_m * axis.1;
        // ahi + t d - blo > noise and bhi - alo - t d > noise
        for (offset, rate) in [(ahi - blo, d), (bhi - alo, -d)] {
            let need = CONTACT_NOISE_M - offset;
            if rate == 0.0 {
                if need >= 0.0 {
                    return None;
                }
            } else if rate > 0.0 {
                from = from.max(need / rate);
            } else {
                to = to.min(need / rate);
            }
        }
        if from >= to {
            return None;
        }
        axes.push((alo, ahi, blo, bhi, d));
    }
    let t = 0.5 * (from + to);
    let depth = axes
        .iter()
        .map(|&(alo, ahi, blo, bhi, d)| (ahi + t * d - blo).min(bhi - alo - t * d))
        .fold(f64::INFINITY, f64::min);
    Some((t, -depth))
}

/// The least distance from the chord `a -> b` to `shape`, zero where it
/// meets it.
fn chord_shape_distance(a: Point2d, b: Point2d, shape: &Shape) -> f64 {
    match shape {
        Shape::Circle { center, radius_m } => {
            (distance_point_to_segment(*center, a, b) - radius_m).max(0.0)
        }
        Shape::Rectangle { min, max } => chord_polygon_distance(
            a,
            b,
            &[
                *min,
                Point2d::new(max.x_m, min.y_m),
                *max,
                Point2d::new(min.x_m, max.y_m),
            ],
        ),
        Shape::Polygon { vertices } => chord_polygon_distance(a, b, vertices),
    }
}

/// The least distance from the chord `a -> b` to the polygon `ring`: zero
/// where an end lies inside or the chord crosses a side, else the least of
/// its ends' distances to the sides and the corners' distances to it.
fn chord_polygon_distance(a: Point2d, b: Point2d, ring: &[Point2d]) -> f64 {
    let n = ring.len();
    if n < 3 {
        return f64::INFINITY;
    }
    if crate::geometry::point_in_polygon(a, ring) || crate::geometry::point_in_polygon(b, ring) {
        return 0.0;
    }
    let mut least = f64::INFINITY;
    for i in 0..n {
        let (p, q) = (ring[i], ring[(i + 1) % n]);
        if crate::geometry::segments_intersect(a, b, p, q) {
            return 0.0;
        }
        least = least
            .min(distance_point_to_segment(a, p, q))
            .min(distance_point_to_segment(b, p, q))
            .min(distance_point_to_segment(p, a, b));
    }
    least
}

/// The fraction along the chord `a -> b` nearest `shape`'s middle, where a
/// disk entering it is reported.
fn nearest_fraction(a: Point2d, b: Point2d, shape: &Shape) -> f64 {
    let (min, max) = crate::field::shape_aabb(shape);
    let middle = Point2d::new(0.5 * (min.x_m + max.x_m), 0.5 * (min.y_m + max.y_m));
    let (dx, dy) = (b.x_m - a.x_m, b.y_m - a.y_m);
    let length = dx * dx + dy * dy;
    if length <= 0.0 {
        return 0.0;
    }
    (((middle.x_m - a.x_m) * dx + (middle.y_m - a.y_m) * dy) / length).clamp(0.0, 1.0)
}

/// A pose of the trajectory: its time and state.
type Pose = (f64, TrajectoryState);

/// A trajectory whose heading carries no profile, read as
/// [`Trajectory::sample`] reads it: the center along each chord between two
/// samples at a steady rate and the heading turning the short way, at each
/// sample's own heading or at `headings` where a check reads the same path
/// with its headings moved ([`turned_where_clear`]).
struct Path<'a> {
    samples: &'a [crate::trajectory::TrajectorySample],
    headings: Option<&'a [f64]>,
    duration: f64,
}

impl<'a> Path<'a> {
    fn of(trajectory: &'a Trajectory, headings: Option<&'a [f64]>) -> Self {
        Path {
            samples: trajectory.artifact_samples(),
            headings,
            duration: trajectory.duration_s(),
        }
    }

    fn heading(&self, i: usize) -> f64 {
        self.headings
            .map_or(self.samples[i].target_heading_rad, |headings| headings[i])
    }

    /// The pose at sample `i`.
    fn pose(&self, i: usize) -> Pose {
        let s = &self.samples[i];
        let mut state = crate::trajectory::to_state(s);
        state.target_heading_rad = self.heading(i);
        (s.time_s.clamp(0.0, self.duration), state)
    }

    /// The state at time `t`, as [`Trajectory::sample`] gives it.
    fn at(&self, t: f64) -> TrajectoryState {
        let samples = self.samples;
        let last = samples.len() - 1;
        if self.duration <= 0.0 || t.is_nan() || t <= samples[0].time_s {
            return self.pose(0).1;
        }
        if t >= self.duration {
            return self.pose(last).1;
        }
        let i = samples
            .partition_point(|s| s.time_s.total_cmp(&t).is_lt())
            .clamp(1, last);
        let (lo, hi) = (self.pose(i - 1).1, self.pose(i).1);
        let span = samples[i].time_s - samples[i - 1].time_s;
        let alpha = if span > 1e-12 {
            (t - samples[i - 1].time_s) / span
        } else {
            0.0
        };
        let lerp = |a: f64, b: f64| a + alpha * (b - a);
        TrajectoryState {
            position: Point2d::new(
                lerp(lo.position.x_m, hi.position.x_m),
                lerp(lo.position.y_m, hi.position.y_m),
            ),
            velocity: crate::spline::Vector2d::new(
                lerp(lo.velocity.dx_m, hi.velocity.dx_m),
                lerp(lo.velocity.dy_m, hi.velocity.dy_m),
            ),
            acceleration: crate::spline::Vector2d::new(
                lerp(lo.acceleration.dx_m, hi.acceleration.dx_m),
                lerp(lo.acceleration.dy_m, hi.acceleration.dy_m),
            ),
            arc_length_m: lerp(lo.arc_length_m, hi.arc_length_m),
            target_heading_rad: crate::field::wrap_pi(
                lo.target_heading_rad
                    + alpha * crate::field::wrap_pi(hi.target_heading_rad - lo.target_heading_rad),
            ),
        }
    }
}

/// How far an interval's ends let the body move between them: the center's
/// travel, which the path's arc bounds, and that plus the reach times the
/// heading's sweep, the farthest any point of the body moves; and whether
/// the heading holds, where the center moves along the chord at a steady
/// rate and [`Item::enters_on_chord`] answers exactly.
fn motion(body: &Body, a: &Pose, b: &Pose) -> (f64, f64, bool) {
    let chord = crate::geometry::distance(a.1.position, b.1.position);
    let travel = chord.max((b.1.arc_length_m - a.1.arc_length_m).abs());
    if body.outline.is_empty() {
        return (travel, travel, true);
    }
    let sweep = crate::field::wrap_pi(b.1.target_heading_rad - a.1.target_heading_rad).abs();
    (travel, travel + body.reach * sweep, sweep == 0.0)
}

/// One end of an interval: its pose, the body placed there, and a lower
/// bound on its clearance from the item being read.
struct End<'p> {
    pose: &'p Pose,
    placed: &'p Placed,
    clearance: f64,
}

/// Whether `item` stays no deeper than `floor` between `a` and `b`, halving
/// the interval where its ends do not settle it: `-CONTACT_NOISE_M` for an
/// interval that must stay clear, a run's floor for one the route's own
/// contact holds. `span` is the box the body sweeps over the interval
/// ([`Body::swept_box`]) where the caller has it. `Err` carries the time and
/// clearance of the first pose found deeper.
#[allow(clippy::too_many_arguments)]
fn item_clear(
    path: &Path<'_>,
    body: &Body,
    item: &Item<'_>,
    (a, b): (&End<'_>, &End<'_>),
    floor: f64,
    span: Option<(Point2d, Point2d)>,
    depth: u32,
    budget: &mut usize,
) -> Result<(), (f64, f64)> {
    let (pa, pb) = (a.pose.1.position, b.pose.1.position);
    let (lo, hi) = span.unwrap_or_else(|| {
        body.swept_box(
            (pa, a.pose.1.target_heading_rad),
            (pb, b.pose.1.target_heading_rad),
        )
    });
    if !item.near_box(lo, hi, floor) {
        return Ok(());
    }
    let (travel, moved, chord) = motion(body, a.pose, b.pose);
    // the disk first: it moves with the center alone
    if item.disk(pa, body.reach).max(item.disk(pb, body.reach)) - travel >= floor
        || a.clearance.max(b.clearance) - moved >= floor
        || moved <= CONTACT_NOISE_M
    {
        return Ok(());
    }
    // a run's own contact carried along a chord at a held heading is the
    // route's: only a turn carries the body past where it was authored
    if chord && floor < -CONTACT_NOISE_M {
        return Ok(());
    }
    if chord {
        return match item.enters_on_chord(body, a.placed, pb, (a.clearance, b.clearance)) {
            Some((fraction, clearance)) => {
                Err((a.pose.0 + fraction * (b.pose.0 - a.pose.0), clearance))
            }
            None => Ok(()),
        };
    }
    if depth >= MAX_DEPTH || b.pose.0 <= a.pose.0 {
        // an interval that takes no time and still moves: a pose stepped
        // over at one instant, measured at both its ends already
        return Ok(());
    }
    if *budget == 0 {
        return Err((a.pose.0, f64::NEG_INFINITY));
    }
    *budget -= 1;
    let mid_t = 0.5 * (a.pose.0 + b.pose.0);
    let mid_pose = (mid_t, path.at(mid_t));
    let mid_placed = body.place(&mid_pose.1);
    // a bound that reads clear vouches for the midpoint as its clearance
    // would, and only one that does not is measured in full
    let clearance = Some(item.bound(body, &mid_placed))
        .filter(|&bound| bound >= 0.0)
        .unwrap_or_else(|| item.clearance(body, &mid_placed));
    if clearance < floor {
        return Err((mid_t, clearance));
    }
    let mid = End {
        pose: &mid_pose,
        placed: &mid_placed,
        clearance,
    };
    item_clear(path, body, item, (a, &mid), floor, None, depth + 1, budget)?;
    item_clear(path, body, item, (&mid, b), floor, None, depth + 1, budget)
}

/// The turn between two samples, in radians, past which a heading facing its
/// travel is read as turning where no certificate swept it: 0.1 rad, which
/// swings a corner 0.62 m from the center 6 cm in one interval. The graph and
/// the spline certificates sweep the outline turned to each edge and along
/// each curve, and between two samples on a curve the trajectory's pose
/// strays from the curve's by the chord's sag and the heading's departure
/// from the tangent, both second order in the interval. A corner between two
/// segments turns the heading at one point, which no segment's certificate
/// sweeps, and a start at rest snaps from its own heading to the tangent in
/// the first interval. On the leg plan time corpus (2026-11-02) 0.1 rad flags
/// about one interval in 300, and every contact a check of every interval
/// found turned more than 0.2 rad in its interval, most of them 0.6 to
/// 1.5 rad, or followed such a turn.
///
/// A smaller corner still swings the body by up to its reach times the turn:
/// 0.098 rad beside a ledge takes a diamond's point 0.4 mm in. So an
/// interval under the step is read too where its turn exceeds both its
/// neighbours' by more than [`CONTACT_NOISE_M`] over the reach. Along a
/// curve the turn changes by second order from one interval to the next,
/// and a corner stands out by its whole angle. On the ten-leg auto corpus
/// (2026-11-04) this reads 5,163 of 781,050 intervals.
pub(crate) const TANGENT_STEP_RAD: f64 = 0.1;

/// Whether [`first_entry`] reads `trajectory`: a body with a footprint whose
/// heading faces its travel with no heading profile, at no rate or
/// acceleration limit, so that it takes the travel tangent at every sample
/// but where it starts and where a corner turns it. A heading with a profile
/// lags the travel and is planned on the circumscribed disk, and every other
/// heading is certified pose by pose where it turns beside contact
/// ([`crate::replanner::Replanner::turning_poses_clear`]); a disk, or an
/// outline that never turns, is swept exactly by the graph and the spline
/// certificates.
fn reads(config: &ReplannerConfig, trajectory: &Trajectory) -> bool {
    config.robot_footprint.is_some()
        && config.heading.face_travel
        && !trajectory.has_bounded_heading()
}

/// The sample intervals where `trajectory`'s heading turns where the
/// certificates did not sweep it ([`TANGENT_STEP_RAD`]): the first, where a
/// start at rest snaps to the travel tangent, every one whose heading turns
/// by more than a curve does, and every one whose turn exceeds both its
/// neighbours' by enough to swing a point at `reach` farther than
/// [`CONTACT_NOISE_M`].
fn untangent_turns(path: &Path<'_>, reach: f64) -> Vec<usize> {
    thread_local! {
        /// each interval's turn, kept between checks on this thread
        static TURNS: std::cell::RefCell<Vec<f64>> = const { std::cell::RefCell::new(Vec::new()) };
    }
    TURNS.with(|kept| {
        let mut turns = kept.borrow_mut();
        turns.clear();
        let mut fill = |headings: &mut dyn Iterator<Item = f64>| {
            if let Some(mut was) = headings.next() {
                for heading in headings {
                    turns.push(crate::field::wrap_pi(heading - was).abs());
                    was = heading;
                }
            }
        };
        match path.headings {
            Some(headings) => fill(&mut headings.iter().copied()),
            None => fill(&mut path.samples.iter().map(|s| s.target_heading_rad)),
        }
        let turns = &turns[..];
        let count = turns.len();
        // the tests for interval `i`, at either end, where it lacks a
        // neighbour on one side
        let read = |i: usize| {
            let turn = turns[i];
            if i == 0 {
                return turn != 0.0;
            }
            if turn > TANGENT_STEP_RAD {
                return true;
            }
            // the turn a neighbour makes, or the other neighbour's at the
            // last interval
            let before = turns[i - 1];
            let after = turns.get(i + 1).copied().unwrap_or(before);
            reach * (turn - before.max(after)) > CONTACT_NOISE_M
        };
        let mut out = Vec::new();
        let ends = count.min(1);
        out.extend((0..ends).filter(|&i| read(i)));
        // between the ends every interval has a neighbour on either side,
        // read without a branch per test. The turns are finite, so a
        // comparison picks what `f64::max` would.
        let larger = |a: f64, b: f64| if a > b { a } else { b };
        for (k, w) in turns.windows(3).enumerate() {
            let [t0, t1, t2] = [w[0], w[1], w[2]];
            if (t1 > TANGENT_STEP_RAD) | (reach * (t1 - larger(t0, t2)) > CONTACT_NOISE_M) {
                out.push(k + 1);
            }
        }
        let tail = count.saturating_sub(1).max(ends);
        out.extend((tail..count).filter(|&i| read(i)));
        out
    })
}

/// The first pose at which `trajectory`, planned under `config` with the
/// terrain of `cross_mask` crossed, carries the body more than
/// [`CONTACT_NOISE_M`] into an obstacle, a terrain element it does not cross
/// or a field wall where its heading turns off the travel tangent; `None`
/// when it stays out of all of them there, and for a trajectory the check
/// does not read ([`reads`]).
///
/// The obstacles are those the plan routes around: the pack's for the
/// alliance and avoid mask, terrain not in `cross_mask` and holding neither
/// end nor an authored via, and the custom obstacles of the alliance.
/// Contact at the start, the end or an authored via is the route's own (the
/// module's header).
pub(crate) fn first_entry(
    config: &ReplannerConfig,
    trajectory: &Trajectory,
    cross_mask: u64,
) -> Option<Entry> {
    if !reads(config, trajectory) {
        return None;
    }
    // a plan served again from a cache carries the verdict a check of it
    // gave, under the same plan inputs ([`Trajectory::contact_kept`])
    let key = plan_key(config, cross_mask);
    let as_entry = |(time_s, clearance_m, index): (f64, f64, usize)| Entry {
        time_s,
        clearance_m,
        index,
    };
    let slot = trajectory.contact_kept().map(|kept| &kept.verdict);
    if let Some((kept, verdict)) = slot.and_then(|slot| slot.get()) {
        if *kept == key {
            let verdict = verdict.map(as_entry);
            debug_assert_eq!(verdict, unkept_entry(config, trajectory, cross_mask));
            return verdict;
        }
    }
    let entry = unkept_entry(config, trajectory, cross_mask);
    if let Some(slot) = slot {
        let _ = slot.set((key, entry.map(|e| (e.time_s, e.clearance_m, e.index))));
    }
    entry
}

/// [`first_entry`] without the verdict the trajectory carries.
fn unkept_entry(
    config: &ReplannerConfig,
    trajectory: &Trajectory,
    cross_mask: u64,
) -> Option<Entry> {
    let path = Path::of(trajectory, None);
    let body = Body::kept(config);
    let turns = untangent_turns(&path, body.reach);
    if turns.is_empty() {
        return None;
    }
    check(config, &body, &path, cross_mask, &turns)
}

/// What [`first_entry`] reads of a plan besides its trajectory, folded into
/// 128 bits: the pack, by its address, the text it was parsed from, its
/// bounds and the counts of its obstacles, avoid zones and terrain; the
/// alliance, the avoid and crossing masks, the body, the authored vias and
/// the custom obstacles.
fn plan_key(config: &ReplannerConfig, cross_mask: u64) -> u128 {
    let pack = &config.pack;
    let (lo, hi) = pack.coordinate_bounds();
    let mut words = vec![
        std::sync::Arc::as_ptr(pack) as usize as u64,
        pack.source_id(),
        pack.obstacles.len() as u64,
        pack.avoid_zones.len() as u64,
        pack.terrain.len() as u64,
        config.alliance as u64,
        config.avoid_zone_mask,
        cross_mask,
        config.robot_radius_m.to_bits(),
        u64::from(config.heading.face_travel),
    ];
    words.extend([lo.x_m, lo.y_m, hi.x_m, hi.y_m].map(f64::to_bits));
    crate::pathfinding::push_footprint(&mut words, config.robot_footprint.as_ref());
    words.push(config.via_points.len() as u64);
    for via in &config.via_points {
        words.extend([via.x_m.to_bits(), via.y_m.to_bits()]);
    }
    words.push(config.custom_obstacles.len() as u64);
    for obstacle in &config.custom_obstacles {
        words.push(obstacle.alliance as u64);
        crate::pathfinding::push_shape(&mut words, &obstacle.shape);
    }
    let (low, high) = fold_words(0x452821e638d01377, 0xbe5466cf34e90c6c, &words);
    (u128::from(high) << 64) | u128::from(low)
}

/// [`first_entry`] for `original` with its headings moved to `headings`
/// ([`turned_where_clear`]): over the intervals [`first_entry`] reads and
/// every interval with a moved heading at either end, where the heading no
/// longer faces the travel tangent the certificates swept the outline along.
fn moved_entry(
    config: &ReplannerConfig,
    original: &Trajectory,
    headings: &[f64],
    cross_mask: u64,
) -> Option<Entry> {
    let path = Path::of(original, Some(headings));
    let was = original.artifact_samples();
    let moved = |i: usize| headings[i] != was[i].target_heading_rad;
    let body = Body::kept(config);
    let mut turns = untangent_turns(&path, body.reach);
    turns.extend((0..was.len().saturating_sub(1)).filter(|&i| moved(i) || moved(i + 1)));
    turns.sort_unstable();
    turns.dedup();
    check(config, &body, &path, cross_mask, &turns)
}

/// The obstacles a trajectory from `start` to `end` is checked against: those
/// its poses are ([`crate::replanner::Replanner::pose_obstacles`]), less
/// terrain under an authored via as well as under either end, which the
/// route drives onto there.
fn checked_obstacles(
    config: &ReplannerConfig,
    cross_mask: u64,
    start: Point2d,
    end: Point2d,
) -> Vec<&Obstacle> {
    let mut hard = crate::replanner::Replanner::pose_obstacles(config, cross_mask, start, end);
    for terrain in &config.pack.terrain {
        if config
            .via_points
            .iter()
            .any(|&via| crate::geometry::point_in_shape(via, &terrain.obstacle.shape))
        {
            hard.retain(|obstacle| !std::ptr::eq(*obstacle, &terrain.obstacle));
        }
    }
    hard
}

/// [`first_entry`] over the sample intervals `turns`, in order, for `body`
/// ([`Body::kept`]).
fn check(
    config: &ReplannerConfig,
    body: &Body,
    path: &Path<'_>,
    cross_mask: u64,
    turns: &[usize],
) -> Option<Entry> {
    let samples = path.samples;
    let n = samples.len();
    // the box the body keeps to over each interval, the turned hull's box
    // read once for a run of intervals between the same two headings, as a
    // held heading gives
    let mut last: Option<((u64, u64), (Point2d, Point2d))> = None;
    let spans: Vec<(Point2d, Point2d)> = turns
        .iter()
        .map(|&i| {
            let (from, to) = (path.heading(i), path.heading(i + 1));
            let bits = (from.to_bits(), to.to_bits());
            let turned = match last {
                Some((kept, turned)) if kept == bits => turned,
                _ => {
                    let turned = body.turned_box(from, to);
                    last = Some((bits, turned));
                    turned
                }
            };
            body.swept_box_from(samples[i].position, samples[i + 1].position, turned)
        })
        .collect();
    let (lo, hi) = config.pack.coordinate_bounds();
    // a box within a micrometre of something leaves the body at most that
    // deep in it
    let reach = -CONTACT_NOISE_M;
    let walls = [
        Item::Wall(0, lo.x_m, 1.0),
        Item::Wall(0, hi.x_m, -1.0),
        Item::Wall(1, lo.y_m, 1.0),
        Item::Wall(1, hi.y_m, -1.0),
    ];
    // the box of every interval's box, where every one is finite: what
    // comes near none of it comes near no interval
    let finite = |p: &Point2d| p.x_m.is_finite() && p.y_m.is_finite();
    let all = spans
        .iter()
        .all(|(a, b)| finite(a) && finite(b))
        .then(|| {
            spans
                .iter()
                .fold(None, |all: Option<(Point2d, Point2d)>, (a, b)| {
                    Some(all.map_or((*a, *b), |(lo, hi)| {
                        (
                            Point2d::new(lo.x_m.min(a.x_m), lo.y_m.min(a.y_m)),
                            Point2d::new(hi.x_m.max(b.x_m), hi.y_m.max(b.y_m)),
                        )
                    }))
                })
        })
        .flatten();
    let near_any = |item: &Item<'_>| {
        all.map_or(true, |(lo, hi)| item.near_box(lo, hi, reach))
            && spans.iter().any(|(a, b)| item.near_box(*a, *b, reach))
    };
    let near_shape = |shape: &Shape| {
        let aabb = crate::field::shape_aabb(shape);
        near_any(&Item::Shape(shape, aabb, std::cell::OnceCell::new()))
    };
    // every obstacle the plan could be checked against, read by its box
    // before the checked set is drawn up: most turns stand clear of all
    let pack = &config.pack;
    if !walls.iter().any(near_any)
        && !pack
            .obstacles
            .iter()
            .chain(pack.avoid_zones.iter().map(|zone| &zone.obstacle))
            .chain(pack.terrain.iter().map(|terrain| &terrain.obstacle))
            .chain(&config.custom_obstacles)
            .any(|obstacle| near_shape(&obstacle.shape))
    {
        return None;
    }
    let hard = checked_obstacles(
        config,
        cross_mask,
        samples[0].position,
        samples[n - 1].position,
    );
    // by its index in the checked set, then the walls', each obstacle and
    // wall a turn's interval comes near
    let mut items: Vec<(usize, Item<'_>)> = hard
        .iter()
        .enumerate()
        .filter(|(_, o)| near_shape(&o.shape))
        .map(|(k, o)| {
            let aabb = crate::field::shape_aabb(&o.shape);
            (k, Item::Shape(&o.shape, aabb, std::cell::OnceCell::new()))
        })
        .collect();
    items.extend(
        walls
            .into_iter()
            .enumerate()
            .filter(|(_, wall)| near_any(wall))
            .map(|(w, wall)| (hard.len() + w, wall)),
    );
    if items.is_empty() {
        return None;
    }
    // a plan handed back again to the bit, as a junction's negotiation and
    // the auto after it plan the same legs, reads the verdict it got
    let key = path
        .headings
        .is_none()
        .then(|| verdict_key(config, path, body, hard.len(), &items));
    if let Some(verdict) = key.and_then(|key| KEPT_VERDICTS.with(|kept| kept.borrow().get(key))) {
        return verdict;
    }
    let verdict = check_items(config, path, body, &items, turns, &spans);
    if let Some(key) = key {
        KEPT_VERDICTS.with(|kept| kept.borrow_mut().keep(key, verdict));
    }
    verdict
}

/// How many verdicts of [`check`] each thread keeps.
const KEPT_VERDICT_COUNT: usize = 4096;

/// The verdicts a thread keeps, by [`verdict_key`], and their keys oldest
/// first.
#[derive(Default)]
struct KeptVerdicts {
    by_key: crate::pathfinding::WordMap<u128, Option<Entry>>,
    order: std::collections::VecDeque<u128>,
}

impl KeptVerdicts {
    fn get(&self, key: u128) -> Option<Option<Entry>> {
        self.by_key.get(&key).copied()
    }

    fn keep(&mut self, key: u128, verdict: Option<Entry>) {
        if self.by_key.insert(key, verdict).is_none() {
            self.order.push_back(key);
        }
        while self.order.len() > KEPT_VERDICT_COUNT {
            if let Some(oldest) = self.order.pop_front() {
                self.by_key.remove(&oldest);
            }
        }
    }
}

thread_local! {
    static KEPT_VERDICTS: std::cell::RefCell<KeptVerdicts> = std::cell::RefCell::default();
}

/// Every bit [`check_items`] reads, folded into 128 bits: the body, the
/// authored vias, the obstacles and walls a turn comes near with their
/// indices, and every sample's time, center, arc length and heading.
fn verdict_key(
    config: &ReplannerConfig,
    path: &Path<'_>,
    body: &Body,
    checked: usize,
    items: &[(usize, Item<'_>)],
) -> u128 {
    let mut words = vec![
        body.reach.to_bits(),
        checked as u64,
        path.duration.to_bits(),
    ];
    crate::pathfinding::push_footprint(&mut words, config.robot_footprint.as_ref());
    words.push(config.via_points.len() as u64);
    for via in &config.via_points {
        words.extend([via.x_m.to_bits(), via.y_m.to_bits()]);
    }
    for (index, item) in items {
        words.push(*index as u64);
        match item {
            Item::Shape(shape, ..) => crate::pathfinding::push_shape(&mut words, shape),
            Item::Wall(axis, at, side) => {
                words.extend([*axis as u64, at.to_bits(), side.to_bits()])
            }
        }
    }
    let (mut low, mut high) = fold_words(0x243f_6a88_85a3_08d3, 0x1319_8a2e_0370_7344, &words);
    for (i, s) in path.samples.iter().enumerate() {
        (low, high) = fold_words(
            low,
            high,
            &[
                s.time_s.to_bits(),
                s.position.x_m.to_bits(),
                s.position.y_m.to_bits(),
                s.arc_length_m.to_bits(),
                path.heading(i).to_bits(),
            ],
        );
    }
    (u128::from(high) << 64) | u128::from(low)
}

/// Two independent folds of `words` into 64 bits each, continued from `low`
/// and `high`.
fn fold_words(mut low: u64, mut high: u64, words: &[u64]) -> (u64, u64) {
    for &word in words {
        low = (low ^ word)
            .wrapping_mul(0x9e37_79b9_7f4a_7c15)
            .rotate_left(29);
        high = (high.rotate_left(17) ^ word).wrapping_mul(0xbf58_476d_1ce4_e5b9);
    }
    (low, high)
}

/// [`check`] against `items`, the obstacles and walls a turn's interval
/// comes near, over the intervals `turns` whose swept boxes are `spans`.
fn check_items(
    config: &ReplannerConfig,
    path: &Path<'_>,
    body: &Body,
    items: &[(usize, Item<'_>)],
    turns: &[usize],
    spans: &[(Point2d, Point2d)],
) -> Option<Entry> {
    let samples = path.samples;
    let n = samples.len();
    let reach = -CONTACT_NOISE_M;
    let pose = |i: usize| path.pose(i);
    // the samples where the route stands at an authored point: its start,
    // its end, and the sample at each via it passes through, where a via
    // within a millimetre of something checked can stand in contact
    let mut authored = vec![0, n - 1];
    for via in &config.via_points {
        if !items
            .iter()
            .any(|(_, item)| item.disk(*via, body.reach) < 1e-3)
        {
            continue;
        }
        let nearest = (0..n).min_by(|&i, &j| {
            crate::geometry::distance_squared(samples[i].position, *via).total_cmp(
                &crate::geometry::distance_squared(samples[j].position, *via),
            )
        });
        // a via the plan does not pass through, one a head plan stops
        // short of, is no point the route stands at
        authored.extend(
            nearest.filter(|&i| crate::geometry::distance(samples[i].position, *via) <= 1e-3),
        );
    }
    // the body placed at each sample read, once for every item read against
    // it, and each one's clearance from the item being read
    type Read<T> = crate::pathfinding::WordMap<usize, T>;
    let mut placements: Read<Placed> = Read::default();
    let mut exact: Read<f64> = Read::default();
    let mut budget = MAX_HALVINGS;
    for &(index, ref item) in items {
        exact.clear();
        let clearance = |i: usize, exact: &mut Read<f64>, placements: &mut Read<Placed>| {
            if let Some(&c) = exact.get(&i) {
                return c;
            }
            let placed = placements
                .entry(i)
                .or_insert_with(|| body.place(&pose(i).1));
            let c = item.clearance(body, placed);
            exact.insert(i, c);
            c
        };
        // the route's own contact: the run of samples in contact around each
        // authored point that stands in contact, no deeper than that point
        // stands, by the samples it is known to span, whether either side
        // has been walked to its end and the deepest clearance it admits,
        // drawn up the first time a sample in contact asks. A sample deeper
        // than its authored point ends the run: the route stands where it
        // was authored, and a turn that carries it farther in is no part of
        // that.
        type Run = (usize, usize, bool, bool, f64);
        let mut runs: Option<Vec<Run>> = None;
        // the deepest clearance a run that holds sample `i`, in contact,
        // admits, walking each run toward it no farther than it needs; None
        // where no run holds it
        let mut exempt = |i: usize, exact: &mut Read<f64>, placements: &mut Read<Placed>| {
            let runs = runs.get_or_insert_with(|| {
                authored
                    .iter()
                    .filter_map(|&at| {
                        if item.disk(samples[at].position, body.reach) >= -CONTACT_NOISE_M {
                            return None;
                        }
                        let depth = clearance(at, exact, placements);
                        (depth < -CONTACT_NOISE_M).then_some((
                            at,
                            at,
                            at == 0,
                            at == n - 1,
                            depth - CONTACT_NOISE_M,
                        ))
                    })
                    .collect()
            });
            let mut held: Option<f64> = None;
            for (lo, hi, lo_done, hi_done, floor) in runs.iter_mut() {
                let within = |c: f64| c < -CONTACT_NOISE_M && c >= *floor;
                while i < *lo && !*lo_done {
                    if within(clearance(*lo - 1, exact, placements)) {
                        *lo -= 1;
                        *lo_done = *lo == 0;
                    } else {
                        *lo_done = true;
                    }
                }
                while i > *hi && !*hi_done {
                    if within(clearance(*hi + 1, exact, placements)) {
                        *hi += 1;
                        *hi_done = *hi == n - 1;
                    } else {
                        *hi_done = true;
                    }
                }
                if (*lo..=*hi).contains(&i) {
                    held = Some(held.map_or(*floor, |deepest| deepest.min(*floor)));
                }
            }
            held
        };
        for (&i, (slo, shi)) in turns.iter().zip(spans) {
            if !item.near_box(*slo, *shi, reach) {
                continue;
            }
            // the disk of the reach first, as [`item_clear`] reads it: where
            // it clears the item at the end it clears more by than the
            // center travels, it clears at both ends, so neither end stands
            // in contact and the interval stays out, with no outline placed
            let (pa, pb) = (samples[i].position, samples[i + 1].position);
            let travel = crate::geometry::distance(pa, pb)
                .max((samples[i + 1].arc_length_m - samples[i].arc_length_m).abs());
            if item.disk(pa, body.reach).max(item.disk(pb, body.reach)) - travel >= -CONTACT_NOISE_M
            {
                continue;
            }
            let (ca, cb) = (
                clearance(i, &mut exact, &mut placements),
                clearance(i + 1, &mut exact, &mut placements),
            );
            // only a sample in contact can be in a run. An interval with an
            // end in one and the other in one or clear is the route's own as
            // deep as its runs admit, and a turn inside it is read against
            // that depth
            let own_a = (ca < -CONTACT_NOISE_M)
                .then(|| exempt(i, &mut exact, &mut placements))
                .flatten();
            let own_b = (cb < -CONTACT_NOISE_M)
                .then(|| exempt(i + 1, &mut exact, &mut placements))
                .flatten();
            let floor = match (own_a, own_b) {
                (Some(fa), Some(fb)) => fa.min(fb),
                (Some(f), None) if cb >= -CONTACT_NOISE_M => f,
                (None, Some(f)) if ca >= -CONTACT_NOISE_M => f,
                _ => -CONTACT_NOISE_M,
            };
            // a held heading carried within the route's own contact is
            // the route's ([`item_clear`])
            if floor < -CONTACT_NOISE_M
                && crate::field::wrap_pi(path.heading(i + 1) - path.heading(i)) == 0.0
            {
                continue;
            }
            let (a, b) = (pose(i), pose(i + 1));
            for (at, c, own) in [(i, ca, own_a.is_some()), (i + 1, cb, own_b.is_some())] {
                if c < -CONTACT_NOISE_M && !own {
                    return Some(Entry {
                        time_s: pose(at).0,
                        clearance_m: c,
                        index,
                    });
                }
            }
            let (Some(pa), Some(pb)) = (placements.get(&i), placements.get(&(i + 1))) else {
                continue;
            };
            let ends = (
                &End {
                    pose: &a,
                    placed: pa,
                    clearance: ca,
                },
                &End {
                    pose: &b,
                    placed: pb,
                    clearance: cb,
                },
            );
            if let Err((time_s, clearance_m)) = item_clear(
                path,
                body,
                item,
                ends,
                floor,
                Some((*slo, *shi)),
                0,
                &mut budget,
            ) {
                return Some(Entry {
                    time_s,
                    clearance_m,
                    index,
                });
            }
        }
    }
    None
}

/// How many turns [`turned_where_clear`] moves before it gives up.
const MAX_MOVED_TURNS: usize = 8;

/// `trajectory`, whose heading turns at no limit, with each turn that
/// carries the body into something moved to where the disk of the body's
/// reach clears every obstacle and wall at two samples in a row, where no
/// heading the turn passes through can reach anything: put off, the heading
/// held from the turn until that disk next clears, or brought forward, the
/// heading turned where it last cleared and held to the turn. A turn the
/// trajectory starts with is only put off, and one into the last heading a
/// leg names at its end only brought forward; a leg facing its travel may
/// end on the heading it held. Where no such move keeps the body out, the
/// turn is spread over the samples after it ([`ramped_turn`]), then every
/// turn is held where the disk is not clear ([`held_through_blocked`]), as a
/// gradual turn needs, and then a leg facing its travel holds its start
/// heading to its end ([`held_throughout`]). `entry` is where
/// [`first_entry`] found the trajectory entering something. `None` where the
/// trajectory carries a bounded heading or no move keeps the body out.
pub(crate) fn turned_where_clear(
    config: &ReplannerConfig,
    trajectory: &Trajectory,
    cross_mask: u64,
    entry: Entry,
) -> Option<Trajectory> {
    let carried = trajectory.contact_kept().map(|kept| &kept.turned);
    let plan = plan_key(config, cross_mask);
    if let Some((key, turned)) = carried.and_then(|slot| slot.get()) {
        if *key == plan {
            return turned.clone();
        }
    }
    let key = turn_key(config, trajectory, cross_mask);
    let mut kept = crate::pathfinding::lock_if_free(&KEPT_TURNS);
    let turned = match kept.as_ref().and_then(|kept| kept.get(key)) {
        Some(turned) => turned,
        None => {
            drop(kept.take());
            let turned = turned_where_clear_unkept(config, trajectory, cross_mask, entry);
            if let Some(mut kept) = crate::pathfinding::lock_if_free(&KEPT_TURNS) {
                kept.keep(key, &turned);
            }
            turned
        }
    };
    if let Some(slot) = carried {
        let _ = slot.set((plan, turned.clone()));
    }
    turned
}

/// How many results of [`turned_where_clear`] the process keeps, and how
/// many bytes of samples they may hold between them: a junction's
/// negotiation plans its legs before the auto starts, and the plans the auto
/// then makes hand back the same trajectories to the bit.
const KEPT_TURN_LIMITS: (usize, usize) = (64, 4 << 20);

/// The results of [`turned_where_clear`] kept, by [`turn_key`], oldest
/// first.
#[derive(Default)]
struct KeptTurns {
    results: std::collections::VecDeque<(u128, Option<Trajectory>)>,
    bytes: usize,
}

impl KeptTurns {
    fn get(&self, key: u128) -> Option<Option<Trajectory>> {
        self.results
            .iter()
            .find(|(k, _)| *k == key)
            .map(|(_, turned)| turned.clone())
    }

    fn keep(&mut self, key: u128, turned: &Option<Trajectory>) {
        let size = |turned: &Option<Trajectory>| {
            turned
                .as_ref()
                .map_or(0, |t| std::mem::size_of_val(t.artifact_samples()))
        };
        let (count, bytes) = KEPT_TURN_LIMITS;
        if size(turned) > bytes {
            return;
        }
        self.bytes += size(turned);
        self.results.push_back((key, turned.clone()));
        while self.results.len() > count || self.bytes > bytes {
            if let Some((_, oldest)) = self.results.pop_front() {
                self.bytes -= size(&oldest);
            }
        }
    }
}

static KEPT_TURNS: std::sync::Mutex<KeptTurns> = std::sync::Mutex::new(KeptTurns {
    results: std::collections::VecDeque::new(),
    bytes: 0,
});

/// Every bit [`turned_where_clear`] reads, folded into 128 bits: the
/// trajectory whole ([`Trajectory::push_bits`]), and of the plan the field's
/// bounds, the obstacles it is checked against, the body, the authored vias
/// and whether the leg faces its travel.
fn turn_key(config: &ReplannerConfig, trajectory: &Trajectory, cross_mask: u64) -> u128 {
    let mut words = Vec::new();
    let (lo, hi) = config.pack.coordinate_bounds();
    words.extend([lo.x_m, lo.y_m, hi.x_m, hi.y_m, config.robot_radius_m].map(f64::to_bits));
    words.push(u64::from(config.heading.face_travel));
    let samples = trajectory.artifact_samples();
    if let (Some(first), Some(last)) = (samples.first(), samples.last()) {
        let hard = checked_obstacles(config, cross_mask, first.position, last.position);
        crate::pathfinding::push_obstacles(&mut words, hard.into_iter());
    }
    crate::pathfinding::push_footprint(&mut words, config.robot_footprint.as_ref());
    words.push(config.via_points.len() as u64);
    for via in &config.via_points {
        words.extend([via.x_m.to_bits(), via.y_m.to_bits()]);
    }
    trajectory.push_bits(&mut words);
    let (low, high) = fold_words(0x243f_6a88_85a3_08d3, 0x1319_8a2e_0370_7344, &words);
    (u128::from(high) << 64) | u128::from(low)
}

/// [`turned_where_clear`] without the kept results.
fn turned_where_clear_unkept(
    config: &ReplannerConfig,
    trajectory: &Trajectory,
    cross_mask: u64,
    entry: Entry,
) -> Option<Trajectory> {
    let body = Body::kept(config);
    if body.outline.is_empty() || trajectory.has_bounded_heading() {
        return None;
    }
    let clear = ReachClear::of(config, &body, trajectory, cross_mask)?;
    let keeps_out =
        |headings: &Vec<f64>| moved_entry(config, trajectory, headings, cross_mask).is_none();
    let headings = moved_turns(config, trajectory, cross_mask, &clear, entry)
        .or_else(|| ramped_turn(config, trajectory, cross_mask, &clear, entry))
        .or_else(|| held_through_blocked(config, trajectory, &clear).filter(keeps_out))
        .or_else(|| held_throughout(config, trajectory).filter(keeps_out))?;
    let mut turned = trajectory.clone();
    turned.rewrite_headings(|i, _| headings[i])?;
    Some(turned)
}

/// How many samples past it [`ramped_turn`] spreads a turn over, besides up
/// to where the disk of the reach next clears within the last of them.
const RAMP_SAMPLES: [usize; 2] = [25, 50];

/// The headings of `trajectory` with the turn into the pose `entry` found
/// inside spread evenly over the samples from it to where the disk of the
/// reach next clears, or over [`RAMP_SAMPLES`] samples, the short way round,
/// or over the first of those the long way round: a start parked beside a
/// wall swings its corners away from it while it leaves. On the leg plan
/// time corpus (2026-11-02) every spread that kept the body out was one of
/// these. The first that keeps the body out, or `None`.
fn ramped_turn(
    config: &ReplannerConfig,
    trajectory: &Trajectory,
    cross_mask: u64,
    clear: &ReachClear<'_>,
    entry: Entry,
) -> Option<Vec<f64>> {
    let samples = trajectory.artifact_samples();
    let n = samples.len();
    let headings: Vec<f64> = samples.iter().map(|s| s.target_heading_rad).collect();
    let at = samples
        .partition_point(|s| s.time_s < entry.time_s)
        .min(n - 1);
    // the interval ending at the first sample at or past the entry holds it
    let turn = (1..=at.max(1))
        .rev()
        .find(|&k| headings[k] != headings[k - 1])?;
    let longest = RAMP_SAMPLES[RAMP_SAMPLES.len() - 1];
    let next = (turn..(turn + longest).min(n)).find(|&i| clear.free(i));
    let mut spreads: Vec<(usize, bool)> = next.map(|end| (end, false)).into_iter().collect();
    spreads.extend(RAMP_SAMPLES.iter().map(|&k| ((turn + k).min(n - 1), false)));
    spreads.push(((turn + RAMP_SAMPLES[0]).min(n - 1), true));
    let from = headings[turn - 1];
    let mut tried = Vec::with_capacity(spreads.len());
    for (end, long) in spreads {
        if end <= turn || tried.contains(&(end, long)) {
            continue;
        }
        tried.push((end, long));
        let short = crate::field::wrap_pi(headings[end] - from);
        let total = if long {
            short - std::f64::consts::TAU.copysign(short)
        } else {
            short
        };
        let steps = (end - turn + 1) as f64;
        if (total / steps).abs() >= std::f64::consts::PI - 1e-9 {
            continue;
        }
        let mut ramped = headings.clone();
        for (k, heading) in ramped[turn..=end].iter_mut().enumerate() {
            *heading = crate::field::wrap_pi(from + total * (k + 1) as f64 / steps);
        }
        ramped[end] = headings[end];
        if moved_entry(config, trajectory, &ramped, cross_mask).is_none() {
            return Some(ramped);
        }
    }
    None
}

/// The headings of `trajectory`, facing its travel, held at the one it
/// starts at to its end: a start parked beside a wall leaves along the
/// planned path without turning anywhere.
fn held_throughout(config: &ReplannerConfig, trajectory: &Trajectory) -> Option<Vec<f64>> {
    if !config.heading.face_travel {
        return None;
    }
    let samples = trajectory.artifact_samples();
    let start = samples.first()?.target_heading_rad;
    Some(vec![start; samples.len()])
}

/// Whether the disk of the body's reach about each of a trajectory's samples
/// clears every obstacle and wall it is checked against, read for a sample
/// the first time it is asked for.
struct ReachClear<'a> {
    samples: &'a [crate::trajectory::TrajectorySample],
    /// the obstacles checked and their boxes
    hard: Vec<(&'a Shape, (Point2d, Point2d))>,
    field: (Point2d, Point2d),
    reach: f64,
    known: std::cell::RefCell<Vec<Option<bool>>>,
}

impl<'a> ReachClear<'a> {
    fn of(
        config: &'a ReplannerConfig,
        body: &Body,
        trajectory: &'a Trajectory,
        cross_mask: u64,
    ) -> Option<Self> {
        let samples = trajectory.artifact_samples();
        let (first, last) = (samples.first()?, samples.last()?);
        let hard = checked_obstacles(config, cross_mask, first.position, last.position)
            .into_iter()
            .map(|o| (&o.shape, crate::field::shape_aabb(&o.shape)))
            .collect();
        Some(ReachClear {
            samples,
            hard,
            field: config.pack.coordinate_bounds(),
            reach: body.reach,
            known: std::cell::RefCell::new(vec![None; samples.len()]),
        })
    }

    fn at(&self, i: usize) -> bool {
        if let Some(clear) = self.known.borrow()[i] {
            return clear;
        }
        let p = self.samples[i].position;
        let (lo, hi) = self.field;
        let r = self.reach;
        let clear = p.x_m - lo.x_m >= r
            && hi.x_m - p.x_m >= r
            && p.y_m - lo.y_m >= r
            && hi.y_m - p.y_m >= r
            && self.hard.iter().all(|(shape, (min, max))| {
                // the box's distance is no more than the shape's
                let dx = (min.x_m - p.x_m).max(p.x_m - max.x_m).max(0.0);
                let dy = (min.y_m - p.y_m).max(p.y_m - max.y_m).max(0.0);
                dx >= r || dy >= r || crate::visibility_graph::point_shape_distance(p, shape) >= r
            });
        self.known.borrow_mut()[i] = Some(clear);
        clear
    }

    /// Whether the disk clears at sample `i` and the one before it, where no
    /// heading a turn between them passes through reaches anything.
    fn free(&self, i: usize) -> bool {
        i > 0 && i < self.samples.len() && self.at(i) && self.at(i - 1)
    }
}

/// [`turned_where_clear`] by moving the turns the check finds, one at a
/// time: the headings that keep the body out.
fn moved_turns(
    config: &ReplannerConfig,
    trajectory: &Trajectory,
    cross_mask: u64,
    clear: &ReachClear<'_>,
    mut entry: Entry,
) -> Option<Vec<f64>> {
    let samples = trajectory.artifact_samples();
    let n = samples.len();
    let times: Vec<f64> = samples.iter().map(|s| s.time_s).collect();
    let free = |i: usize| clear.free(i);
    let mut headings: Vec<f64> = samples.iter().map(|s| s.target_heading_rad).collect();
    for _ in 0..MAX_MOVED_TURNS {
        // the turn into the pose found inside: the last change of heading
        // at or before it, within the stretch where the disk is not clear
        let at = times.partition_point(|&t| t < entry.time_s).min(n - 1);
        let mut turn = None;
        let mut k = (at + 1).min(n - 1);
        while k > 0 {
            if headings[k] != headings[k - 1] {
                turn = Some(k);
                break;
            }
            if free(k) && k < at {
                break;
            }
            k -= 1;
        }
        let turn = turn?;
        let mut moves = Vec::with_capacity(2);
        // put off to where the disk next clears
        let next = (turn..n).find(|&i| free(i));
        let names_its_end = !config.heading.face_travel;
        if let Some(next) = next.or((!names_its_end).then_some(n)) {
            let mut moved = headings.clone();
            let before = headings[turn - 1];
            let until = if next < n { next - 1 } else { n - 1 };
            for heading in &mut moved[turn..=until] {
                *heading = before;
            }
            moves.push(moved);
        }
        // brought forward to where the disk last cleared
        if let Some(previous) = (1..turn).rev().find(|&i| free(i)) {
            let mut moved = headings.clone();
            let after = headings[turn];
            for heading in &mut moved[previous..turn] {
                *heading = after;
            }
            moves.push(moved);
        }
        let mut best: Option<(Vec<f64>, Option<Entry>)> = None;
        for moved in moves {
            let found = moved_entry(config, trajectory, &moved, cross_mask);
            if found.is_none() {
                return Some(moved);
            }
            let later = found.map_or(f64::INFINITY, |e| e.time_s);
            if later > entry.time_s
                && best
                    .as_ref()
                    .map_or(true, |(_, e)| later > e.map_or(f64::INFINITY, |e| e.time_s))
            {
                best = Some((moved, found));
            }
        }
        let (moved, found) = best?;
        headings = moved;
        entry = found?;
    }
    None
}

/// [`turned_where_clear`] by holding the heading through every stretch
/// where the disk is not clear and turning only between two clear samples:
/// a gradual turn that sweeps a corner into what the start stands beside
/// waits until the disk clears. The leg's last heading is reached where the
/// disk last clears, unless the leg faces its travel, whose heading holds to
/// its end.
fn held_through_blocked(
    config: &ReplannerConfig,
    trajectory: &Trajectory,
    clear: &ReachClear<'_>,
) -> Option<Vec<f64>> {
    let samples = trajectory.artifact_samples();
    let n = samples.len();
    let free = |i: usize| clear.free(i);
    let last_free = (1..n).rev().find(|&i| free(i))?;
    let closing = if config.heading.face_travel {
        n
    } else {
        last_free
    };
    let end = samples[n - 1].target_heading_rad;
    let mut held = samples[0].target_heading_rad;
    Some(
        samples
            .iter()
            .enumerate()
            .map(|(i, sample)| {
                held = if i >= closing {
                    end
                } else if i == 0 || free(i) {
                    sample.target_heading_rad
                } else {
                    held
                };
                held
            })
            .collect(),
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::rotation::{HeadingSpec, RotationKeyframe};
    use crate::spline::Spline;
    use std::sync::Arc;

    /// an 8 m by 6 m field with one box from (3, 2) to (5, 4)
    fn boxed() -> Arc<crate::field::GamePack> {
        Arc::new(
            crate::field::parse_game_pack(
                "[meta]\nname=\"box\"\nyear=2026\nversion=1\n\
                 [field]\nlengthM=8\nwidthM=6\norigin=\"alwaysBlue\"\nsymmetry=\"none\"\n\
                 [[obstacles]]\nid=\"box\"\nshape=\"rectangle\"\nminM=[3,2]\nmaxM=[5,4]\n",
            )
            .unwrap(),
        )
    }

    /// a disk of radius 0.3 m driving to `end` on the boxed field
    fn disk(end: Point2d) -> ReplannerConfig {
        ReplannerConfig {
            pack: boxed(),
            alliance: crate::field::Alliance::Blue,
            robot_radius_m: 0.3,
            obstacle_margin_m: 0.0,
            robot_footprint: None,
            constraints: crate::trajectory::TrajectoryConstraints {
                max_velocity_mps: 4.0,
                max_acceleration_mps2: 3.0,
                max_centripetal_mps2: 3.0,
                start_velocity_mps: 0.0,
                end_velocity_mps: 0.0,
                max_steer_rate_radps: 0.0,
                mecanum: None,
                drive: None,
            },
            gains: crate::follower::FollowerGains::defaults(),
            heading: HeadingSpec::hold(0.0),
            end_position: end,
            settings: crate::replanner::ReplanSettings::default(),
            avoid_zone_mask: 0,
            custom_obstacles: vec![],
            keep_in: vec![],
            cross_order: Vec::new(),
            terrain_cross_speed_mps: vec![],
            follower_kind: crate::follower::FollowerKind::Trajectory,
            track_m: 0.0,
            curve_mode: crate::spline::SegmentMode::Smooth,
            via_points: vec![],
            via_speed_caps: Vec::new(),
            leg_curve_modes: Vec::new(),
            boundary_tangents: [None; 2],
            biased_boundaries: [false; 2],
            curve: None,
            follower_latency_s: 0.0,
        }
    }

    /// a 0.6 m square driving to `end` on the boxed field
    fn square(end: Point2d) -> ReplannerConfig {
        let footprint = crate::field::RobotFootprint::new(
            vec![
                Point2d::new(-0.3, -0.3),
                Point2d::new(0.3, -0.3),
                Point2d::new(0.3, 0.3),
                Point2d::new(-0.3, 0.3),
            ],
            crate::field::RobotExtension::none(),
        )
        .unwrap();
        ReplannerConfig {
            robot_radius_m: footprint.circumradius_m(),
            robot_footprint: Some(footprint),
            ..disk(end)
        }
    }

    /// the trajectory through `points` at `per_segment` samples a segment
    fn through(points: &[Point2d], per_segment: usize, heading: &HeadingSpec) -> Trajectory {
        let config = square(*points.last().unwrap());
        Trajectory::build(
            &Spline::fit_catmull_rom(points).unwrap(),
            config.constraints,
            per_segment,
            heading,
        )
    }

    /// the check over every sample interval, the motion between two samples
    /// at whatever headings they hold
    fn everywhere(config: &ReplannerConfig, trajectory: &Trajectory) -> Option<Entry> {
        let every: Vec<usize> = (0..trajectory.artifact_samples().len() - 1).collect();
        check(
            config,
            &Body::kept(config),
            &Path::of(trajectory, None),
            0,
            &every,
        )
    }

    #[test]
    fn a_body_sliding_along_a_face_at_contact_stays_out() {
        let points = [Point2d::new(1.0, 4.3), Point2d::new(7.0, 4.3)];
        let trajectory = through(&points, 40, &HeadingSpec::hold(0.0));
        assert_eq!(everywhere(&square(points[1]), &trajectory), None);
        let points = [Point2d::new(1.0, 4.2995), Point2d::new(7.0, 4.2995)];
        let trajectory = through(&points, 40, &HeadingSpec::hold(0.0));
        let entry = everywhere(&square(points[1]), &trajectory).expect("half a millimetre in");
        assert!((entry.clearance_m + 0.0005).abs() < 1e-9, "{entry:?}");
    }

    #[test]
    fn a_corner_cut_between_two_samples_is_found() {
        // a held square whose sampled poses all clear the box, while the
        // chord from the middle sample to the end cuts the corner its
        // outline sweeps, 0.35 mm deep at the most
        let c = 9.6 - 0.0007;
        let points = [Point2d::new(3.0, c - 3.0), Point2d::new(6.6, c - 6.6)];
        let trajectory = through(&points, 2, &HeadingSpec::hold(0.0));
        let config = square(points[1]);
        let body = Body::of(&config);
        let item = Item::Shape(
            &config.pack.obstacles[0].shape,
            crate::field::shape_aabb(&config.pack.obstacles[0].shape),
            std::cell::OnceCell::new(),
        );
        for sample in trajectory.artifact_samples() {
            let state = trajectory.sample(sample.time_s);
            assert!(item.clearance(&body, &body.place(&state)) > 0.0);
        }
        let entry = everywhere(&config, &trajectory).expect("the corner is cut");
        assert!(entry.clearance_m < -0.0003, "{entry:?}");
        // a disk whose chord passes the corner 0.4 mm inside its radius
        let c = 9.0 + 0.2996 * std::f64::consts::SQRT_2;
        let points = [Point2d::new(3.0, c - 3.0), Point2d::new(6.6, c - 6.6)];
        let trajectory = through(&points, 2, &HeadingSpec::hold(0.0));
        let entry = everywhere(&disk(points[1]), &trajectory).expect("the disk grazes");
        assert!((entry.clearance_m + 0.0004).abs() < 1e-6, "{entry:?}");
    }

    #[test]
    fn a_turn_that_swings_a_corner_into_a_wall_enters_it() {
        // 5 cm clear of the low wall at heading 0; at 45 degrees the
        // square's corner reaches 7.4 cm past it
        let mut heading = HeadingSpec::hold(0.0);
        for (at_fraction, angle_rad) in [(0.5, std::f64::consts::FRAC_PI_4), (1.0, 0.0)] {
            heading.keyframes.push(RotationKeyframe {
                at_fraction,
                angle_rad,
                max_turn_rate_rad_s: None,
                max_turn_acceleration_rad_s2: None,
            });
        }
        let points = [Point2d::new(0.5, 0.35), Point2d::new(2.5, 0.35)];
        let trajectory = through(&points, 40, &heading);
        let entry = everywhere(&square(points[1]), &trajectory).expect("the corner swings in");
        assert_eq!(entry.index, 1 + 2, "the low y wall, after the box");
        let trajectory = through(&points, 40, &HeadingSpec::hold(0.0));
        assert_eq!(everywhere(&square(points[1]), &trajectory), None);
    }

    #[test]
    fn contact_at_the_start_is_the_routes_own_until_it_parts() {
        // parked 2 mm into the box's top face, leaving straight up
        let points = [Point2d::new(4.0, 4.298), Point2d::new(4.0, 5.5)];
        let trajectory = through(&points, 40, &HeadingSpec::hold(0.0));
        assert_eq!(everywhere(&square(points[1]), &trajectory), None);
        // leaving, then coming back into the box's right face
        let points = [
            Point2d::new(4.0, 4.298),
            Point2d::new(6.0, 5.0),
            Point2d::new(5.2, 3.0),
            Point2d::new(6.5, 1.0),
        ];
        let trajectory = through(&points, 40, &HeadingSpec::hold(0.0));
        let entry = everywhere(&square(points[3]), &trajectory).expect("it comes back in");
        assert!(entry.time_s > 0.5, "{entry:?}");
        // the same contact at an authored via passed through is its own too
        let points = [
            Point2d::new(4.0, 5.5),
            Point2d::new(4.0, 4.298),
            Point2d::new(7.0, 5.5),
        ];
        let trajectory = through(&points, 40, &HeadingSpec::hold(0.0));
        let mut config = square(points[2]);
        assert!(everywhere(&config, &trajectory).is_some());
        config.via_points = vec![points[1]];
        assert_eq!(everywhere(&config, &trajectory), None);
        // pressing back into the face it starts in after parting from it,
        // by 5 mm or by 2 cm, is no longer the route's own contact
        for apart in [0.005, 0.02] {
            let points = [
                Point2d::new(3.5, 4.298),
                Point2d::new(4.0, 4.3 + apart),
                Point2d::new(4.5, 4.299),
                Point2d::new(5.5, 5.0),
            ];
            let trajectory = through(&points, 40, &HeadingSpec::hold(0.0));
            let entry = everywhere(&square(points[3]), &trajectory);
            assert!(entry.is_some(), "{apart}");
        }
    }

    #[test]
    fn only_turns_off_the_travel_tangent_are_read() {
        // half a millimetre into the box's top face at a held heading: the
        // graph and spline certificates sweep a held outline, so the check
        // leaves it alone
        let points = [Point2d::new(1.0, 4.2995), Point2d::new(7.0, 4.2995)];
        let trajectory = through(&points, 40, &HeadingSpec::hold(0.0));
        let config = square(points[1]);
        assert!(everywhere(&config, &trajectory).is_some());
        assert_eq!(first_entry(&config, &trajectory, 0), None);
        // facing its travel along a curve clear of everything, the heading
        // turns by less than the tangent step between every two samples, and
        // by more than both its neighbours only where the turn peaks before
        // the stop
        let points = [
            Point2d::new(1.0, 5.0),
            Point2d::new(2.0, 5.3),
            Point2d::new(3.0, 5.0),
        ];
        let heading = HeadingSpec::face_travel(0.0);
        let trajectory = through(&points, 40, &heading);
        let mut config = square(points[2]);
        config.heading = heading;
        let samples = trajectory.artifact_samples().len();
        assert_eq!(
            untangent_turns(&Path::of(&trajectory, None), Body::of(&config).reach),
            vec![0, samples - 3]
        );
        assert_eq!(first_entry(&config, &trajectory, 0), None);
    }

    /// a square facing its travel, parked 5 cm clear of the low wall at
    /// heading 0 and leaving at 45 degrees, its heading snapping to the
    /// travel tangent between the first two samples
    fn snapping_start() -> (ReplannerConfig, Trajectory) {
        let points = [
            Point2d::new(1.0, 0.35),
            Point2d::new(2.0, 1.35),
            Point2d::new(3.0, 2.35),
        ];
        let heading = HeadingSpec::face_travel(0.0);
        let mut trajectory = through(&points, 40, &heading);
        trajectory.rewrite_headings(|i, heading| if i == 0 { 0.0 } else { heading });
        let mut config = square(points[2]);
        config.heading = heading;
        (config, trajectory)
    }

    #[test]
    fn a_start_that_snaps_to_the_tangent_beside_a_wall_enters_it() {
        // turned to 45 degrees where it stands, the square's corner would
        // reach 7.4 cm past the wall; at the next sample, 2.5 cm up, it is
        // 4.9 cm past
        let (config, trajectory) = snapping_start();
        assert_eq!(
            untangent_turns(&Path::of(&trajectory, None), Body::of(&config).reach),
            vec![0]
        );
        let entry = first_entry(&config, &trajectory, 0).expect("the corner swings in");
        assert_eq!(entry.index, 1 + 2, "the low y wall, after the box");
        assert!(entry.clearance_m < -0.045, "{entry:?}");
        // the same plan checked again reads the verdict it got
        assert_eq!(first_entry(&config, &trajectory, 0), Some(entry));
    }

    #[test]
    fn a_start_in_a_wall_exempts_no_turn_deeper_than_it_stands() {
        // parked flush with the low wall, a micrometre and a half into it
        // and a millimetre into it: the corner the snap swings in reaches
        // centimetres past the wall, deeper than the start stands
        for depth in [0.0, 1.5e-6, 1e-3] {
            let points = [
                Point2d::new(1.0, 0.3 - depth),
                Point2d::new(2.0, 1.3 - depth),
                Point2d::new(3.0, 2.3 - depth),
            ];
            let heading = HeadingSpec::face_travel(0.0);
            let mut trajectory = through(&points, 40, &heading);
            trajectory.rewrite_headings(|i, heading| if i == 0 { 0.0 } else { heading });
            let mut config = square(points[2]);
            config.heading = heading;
            let entry = first_entry(&config, &trajectory, 0);
            assert!(
                entry.is_some_and(|entry| entry.clearance_m < -0.01),
                "{depth}: {entry:?}"
            );
        }
        // leaving a start a millimetre in without turning stays its own
        let points = [Point2d::new(4.0, 0.299), Point2d::new(4.0, 1.5)];
        let trajectory = through(&points, 40, &HeadingSpec::hold(0.0));
        assert_eq!(everywhere(&square(points[1]), &trajectory), None);
    }

    #[test]
    fn a_turn_between_samples_of_a_start_in_a_wall_is_read_against_its_depth() {
        // a millimetre into the low wall, leaving straight up: the square
        // turned a quarter turn stands as it stood, but halfway through the
        // snap its corner reaches 12 cm past the wall
        let points = [
            Point2d::new(2.0, 0.299),
            Point2d::new(2.0, 1.0),
            Point2d::new(2.0, 2.0),
        ];
        let heading = HeadingSpec::face_travel(0.0);
        let mut trajectory = through(&points, 40, &heading);
        trajectory.rewrite_headings(|i, heading| if i == 0 { 0.0 } else { heading });
        let mut config = square(points[2]);
        config.heading = heading;
        let entry = first_entry(&config, &trajectory, 0);
        assert!(
            entry.is_some_and(|entry| entry.clearance_m < -0.01),
            "{entry:?}"
        );
        // held at the start heading until the disk of the reach clears the
        // wall, the snap keeps no deeper than the start stands
        let turned =
            turned_where_clear(&config, &trajectory, 0, entry.unwrap()).expect("a clear stretch");
        assert_eq!(first_entry(&config, &turned, 0), None);
    }

    /// a diamond 0.6 m wide and 0.8 m long, its long axis across its
    /// heading, facing its travel along two straight legs that dip 0.049 rad
    /// to a corner 0.3996 m above a ledge on the low wall, its lowest point
    /// 0.08 mm clear of the ledge on either leg and 0.4 mm into it
    /// at the heading halfway through the corner
    fn ledge_corner() -> (ReplannerConfig, Trajectory) {
        let pack = Arc::new(
            crate::field::parse_game_pack(
                "[meta]\nname=\"ledge\"\nyear=2026\nversion=1\n\
                 [field]\nlengthM=8\nwidthM=6\norigin=\"alwaysBlue\"\nsymmetry=\"none\"\n\
                 [[obstacles]]\nid=\"ledge\"\nshape=\"rectangle\"\nminM=[0,0]\nmaxM=[8,1]\n",
            )
            .unwrap(),
        );
        let (a, d, y) = (0.049f64, 0.1, 1.3996);
        let points = [
            Point2d::new(2.0 - d * a.cos(), y + d * a.sin()),
            Point2d::new(2.0, y),
            Point2d::new(2.0 + d * a.cos(), y + d * a.sin()),
        ];
        let heading = HeadingSpec::face_travel(-a);
        let mut config = square(points[2]);
        let footprint = crate::field::RobotFootprint::new(
            vec![
                Point2d::new(0.0, -0.4),
                Point2d::new(0.3, 0.0),
                Point2d::new(0.0, 0.4),
                Point2d::new(-0.3, 0.0),
            ],
            crate::field::RobotExtension::none(),
        )
        .unwrap();
        config.pack = pack;
        config.robot_radius_m = footprint.circumradius_m();
        config.robot_footprint = Some(footprint);
        config.heading = heading.clone();
        config.via_points = vec![points[1]];
        let spline =
            Spline::fit_with_modes(&points, &[crate::spline::SegmentMode::Straight; 2]).unwrap();
        let trajectory = Trajectory::build(&spline, config.constraints, 40, &heading);
        (config, trajectory)
    }

    #[test]
    fn a_corner_under_the_tangent_step_beside_a_ledge_enters_it() {
        let (config, trajectory) = ledge_corner();
        let entry = first_entry(&config, &trajectory, 0);
        assert!(
            entry.is_some_and(|entry| entry.clearance_m < -1e-4),
            "{entry:?}"
        );
    }

    #[test]
    fn a_kept_plan_carries_its_verdict_to_every_copy_until_it_changes() {
        let (config, trajectory) = snapping_start();
        trajectory.share_contact_kept();
        let entry = first_entry(&config, &trajectory, 0);
        assert!(entry.is_some());
        let copy = trajectory.clone();
        let carried = copy.contact_kept().and_then(|kept| kept.verdict.get());
        assert!(carried.is_some_and(|(_, verdict)| verdict.is_some()));
        assert_eq!(first_entry(&config, &copy, 0), entry);
        // a copy whose headings change drops the verdict and is checked anew
        let mut held = copy.clone();
        held.rewrite_headings(|_, _| 0.0);
        assert!(held.contact_kept().is_none());
        assert_eq!(first_entry(&config, &held, 0), None);
    }

    #[test]
    fn a_snap_beside_a_wall_moves_to_where_the_reach_is_clear() {
        // held at the start heading until the disk of the reach clears the
        // wall, the snap keeps out of it
        let (config, trajectory) = snapping_start();
        let entry = first_entry(&config, &trajectory, 0).expect("the corner swings in");
        let turned = turned_where_clear(&config, &trajectory, 0, entry).expect("a clear stretch");
        assert_eq!(everywhere(&config, &turned), None);
        assert_eq!(turned.sample(0.0).target_heading_rad, 0.0);
        let end = |t: &Trajectory| t.sample(t.duration_s()).target_heading_rad;
        assert_eq!(end(&turned), end(&trajectory));
        // asked again for the same trajectory, the kept result is the same
        let again = turned_where_clear(&config, &trajectory, 0, entry).expect("kept");
        let bits = |t: &Trajectory| {
            let mut words = Vec::new();
            t.push_bits(&mut words);
            words
        };
        assert_eq!(bits(&again), bits(&turned));
    }
}
