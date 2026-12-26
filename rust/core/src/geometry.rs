// geometry: segment intersection, line-of-sight, distance, and corner inflation.
//
// The pathfinder, trajectory generator, and follower share these primitives.
// `segments_intersect` runs once per candidate edge per obstacle edge. A plan's
// corner rows are cached (PlanGraphCache); its two endpoint rows are not, so
// the predicates allocate nothing and call no trig.
// Coordinates are f64 values in the field frame, in meters.

use crate::field::{Point2d, Shape};

// section 1: Segment intersection.

/// how near a segment an end of another stands to touch it (m): within this
/// of its line, measured square to the line, and of its box
pub(crate) const TOUCH_M: f64 = 1e-9;

/// the largest coordinate magnitude (m) at which [`segments_intersect`]
/// decides sides exactly: a cross product of coordinates this large is
/// below 1e13 and its square below 1e26, so none of the products, their
/// squares or an exact expansion's terms overflows. A field is under 20 m
/// across. A segment with a coordinate beyond it, or one that is not
/// finite, is read as meeting any segment its box is not apart from.
pub(crate) const EXACT_DOMAIN_M: f64 = 1e6;

/// the least magnitude a cross product must have for its rounded value to
/// carry its sign by [`SIDE_BOUND`]: well above the subnormal range, where
/// a product's rounding error is absolute rather than relative, and far
/// below any cross product of coordinates a nanometre apart
const SIDE_FLOOR: f64 = 1e-280;

/// the least magnitude of a nonzero factor of [`exact_side_slow`]'s
/// expansion: two such factors multiply to more than 2^-968, where a
/// product's rounding error is still a double of its own, so the expansion
/// stays exact
const FACTOR_FLOOR: f64 = 1e-144;

/// whether `p` lies inside [`EXACT_DOMAIN_M`] on both axes; false for a
/// coordinate that is not finite
#[inline]
pub(crate) fn in_exact_domain(p: Point2d) -> bool {
    p.x_m.abs() <= EXACT_DOMAIN_M && p.y_m.abs() <= EXACT_DOMAIN_M
}

/// returns true if segments AB and CD meet, other than at a shared end.
///
/// They meet where each one's ends lie strictly on opposite sides of the
/// other's line (a proper crossing), or where an end of one touches the
/// other: stands within [`TOUCH_M`] of its line and of its box ([`Line`]),
/// which takes in an end resting on the other's interior and segments
/// running along one line. Segments sharing an end (each coordinate within
/// 1e-9 m) do not meet, which is what the visibility graph needs: a
/// candidate edge that ends at an obstacle corner is not rejected for
/// touching the obstacle there. Boundary policy beyond that is the callers'.
///
/// The sides of a proper crossing are the exact signs of the cross
/// products ([`exact_side`]). Segments whose boxes, each grown by
/// [`TOUCH_M`], are apart cannot meet either way, and are answered from the
/// boxes, at any coordinates. Past the boxes the answer is exact for
/// coordinates within [`EXACT_DOMAIN_M`]; a segment outside it, or a
/// side the expansion cannot settle without underflow, reads as meeting,
/// the answer that never admits a crossing. No allocation, no trig.
pub fn segments_intersect(a: Point2d, b: Point2d, c: Point2d, d: Point2d) -> bool {
    let pt_eq = |p: Point2d, q: Point2d| -> bool {
        (p.x_m - q.x_m).abs() < 1e-9 && (p.y_m - q.y_m).abs() < 1e-9
    };
    if pt_eq(a, c) || pt_eq(a, d) || pt_eq(b, c) || pt_eq(b, d) {
        return false;
    }
    if boxes_apart(a, b, c, d) {
        return false;
    }
    let (ab, cd) = (Line::new(a, b), Line::new(c, d));
    if !(ab.exact && cd.exact) {
        return true;
    }
    let areas = [ab.area(c), ab.area(d), cd.area(a), cd.area(b)];
    let triangles = [(a, b, c), (a, b, d), (c, d, a), (c, d, b)];
    let side = |k: usize| exact_side(areas[k], triangles[k]);
    let opposite = |i: usize, j: usize| match (side(i), side(j)) {
        (Some(x), Some(y)) => Some(x * y < 0),
        _ => None,
    };
    match opposite(0, 1) {
        None => return true,
        Some(true) => match opposite(2, 3) {
            None | Some(true) => return true,
            Some(false) => {}
        },
        Some(false) => {}
    }
    ab.touches(c, areas[0])
        || ab.touches(d, areas[1])
        || cd.touches(a, areas[2])
        || cd.touches(b, areas[3])
}

/// whether the boxes of segments AB and CD, each grown by [`TOUCH_M`], are
/// apart: then the segments neither cross nor touch. False where a
/// coordinate is NaN, whose place no box bounds (`f64::min` and `f64::max`
/// pass over a NaN, so the comparisons alone would read the other end's box).
#[inline]
pub(crate) fn boxes_apart(a: Point2d, b: Point2d, c: Point2d, d: Point2d) -> bool {
    let known = |p: Point2d| !p.x_m.is_nan() && !p.y_m.is_nan();
    if !(known(a) && known(b) && known(c) && known(d)) {
        return false;
    }
    a.x_m.max(b.x_m) + TOUCH_M < c.x_m.min(d.x_m)
        || c.x_m.max(d.x_m) + TOUCH_M < a.x_m.min(b.x_m)
        || a.y_m.max(b.y_m) + TOUCH_M < c.y_m.min(d.y_m)
        || c.y_m.max(d.y_m) + TOUCH_M < a.y_m.min(b.y_m)
}

/// The least and greatest coordinates of `vertices`, NaN where one is, and
/// for no vertices.
#[inline]
pub(crate) fn vertices_box(vertices: &[Point2d]) -> (Point2d, Point2d) {
    let Some((&first, rest)) = vertices.split_first() else {
        let unknown = Point2d::new(f64::NAN, f64::NAN);
        return (unknown, unknown);
    };
    let (mut min, mut max) = (first, first);
    let mut unknown = first.x_m.is_nan() || first.y_m.is_nan();
    for v in rest {
        unknown |= v.x_m.is_nan() || v.y_m.is_nan();
        min = Point2d::new(lower(min.x_m, v.x_m), lower(min.y_m, v.y_m));
        max = Point2d::new(upper(max.x_m, v.x_m), upper(max.y_m, v.y_m));
    }
    if unknown {
        min.x_m = f64::NAN;
    }
    (min, max)
}

/// A directed segment from `s` to `e` and the places of points against it.
///
/// A point's cross product against the segment ([`Line::area`]) is the
/// segment's length times the point's distance from its line, so the point
/// stands within [`TOUCH_M`] of the line exactly when the product's square
/// is at most `reach2`, `TOUCH_M^2` times the length's square: a distance,
/// the same for a long side as for a short one. Every test of one segment
/// against another or against a run of edges reads a point's place from
/// these same expressions, so each skips only what the full test answers
/// `false` for.
#[derive(Clone, Copy)]
pub(crate) struct Line {
    s: Point2d,
    e: Point2d,
    dx: f64,
    dy: f64,
    reach2: f64,
    /// both ends within [`EXACT_DOMAIN_M`]
    exact: bool,
}

impl Line {
    #[inline]
    pub(crate) fn new(s: Point2d, e: Point2d) -> Self {
        let (dx, dy) = (e.x_m - s.x_m, e.y_m - s.y_m);
        Line {
            s,
            e,
            dx,
            dy,
            reach2: TOUCH_M * TOUCH_M * (dx * dx + dy * dy),
            exact: in_exact_domain(s) && in_exact_domain(e),
        }
    }

    /// the cross product `(e - s) x (r - e)`, rounded
    #[inline]
    pub(crate) fn area(&self, r: Point2d) -> f64 {
        self.dy * (r.x_m - self.e.x_m) - self.dx * (r.y_m - self.e.y_m)
    }

    /// whether `r`, whose cross product is `area`, touches the segment:
    /// stands within [`TOUCH_M`] of its line and of its box
    #[inline]
    fn touches(&self, r: Point2d, area: f64) -> bool {
        area * area <= self.reach2 && near_box(r, self.s, self.e)
    }

    /// `r`'s side of the line, -1 or 1 as [`exact_side`] gives them, where
    /// it stands farther than [`TOUCH_M`] from the line and its cross
    /// product is farther from zero than its rounding; 0 otherwise, and 0
    /// for a line or point outside [`EXACT_DOMAIN_M`]. Two corners of an
    /// edge on one such side put the edge's own corners off the segment
    /// and leave it uncrossed.
    #[inline]
    pub(crate) fn clear_side(&self, r: Point2d) -> i8 {
        if !self.exact || !in_exact_domain(r) {
            return 0;
        }
        let (u, v) = (
            self.dy * (r.x_m - self.e.x_m),
            self.dx * (r.y_m - self.e.y_m),
        );
        let area = u - v;
        if area * area > self.reach2
            && area.abs() > SIDE_BOUND * (u.abs() + v.abs())
            && area.abs() > SIDE_FLOOR
        {
            sign_of(area)
        } else {
            0
        }
    }

    /// whether every point of the box from `min` to `max` stands on one
    /// side of the line by [`Line::clear_side`]. Each cross product rounds
    /// monotonically in the point's coordinates, so the products at the
    /// box's extremes bound it, as computed, for every point inside; so do
    /// they the sum of its two products' magnitudes. False for a line or box
    /// outside [`EXACT_DOMAIN_M`].
    #[inline]
    pub(crate) fn box_on_one_side(&self, min: Point2d, max: Point2d) -> bool {
        if !self.exact || !in_exact_domain(min) || !in_exact_domain(max) {
            return false;
        }
        let (x0, x1) = (
            self.dy * (min.x_m - self.e.x_m),
            self.dy * (max.x_m - self.e.x_m),
        );
        let (y0, y1) = (
            self.dx * (min.y_m - self.e.y_m),
            self.dx * (max.y_m - self.e.y_m),
        );
        let least = x0.min(x1) - y0.max(y1);
        let most = x0.max(x1) - y0.min(y1);
        let bound =
            (SIDE_BOUND * (x0.abs().max(x1.abs()) + y0.abs().max(y1.abs()))).max(SIDE_FLOOR);
        (least > 0.0 && least * least > self.reach2 && least > bound)
            || (most < 0.0 && most * most > self.reach2 && -most > bound)
    }
}

/// whether `q` lies in the box of `a` and `b` grown by [`TOUCH_M`]
#[inline]
pub(crate) fn near_box(q: Point2d, a: Point2d, b: Point2d) -> bool {
    q.x_m >= a.x_m.min(b.x_m) - TOUCH_M
        && q.x_m <= a.x_m.max(b.x_m) + TOUCH_M
        && q.y_m >= a.y_m.min(b.y_m) - TOUCH_M
        && q.y_m <= a.y_m.max(b.y_m) + TOUCH_M
}

/// the rounding bound on a cross product of two rounded products, relative
/// to the sum of their magnitudes: (3 + 16 eps) eps (Shewchuk, orient2d's
/// ccwerrboundA). A product farther from zero carries its exact sign.
const SIDE_BOUND: f64 = (3.0 + 16.0 * f64::EPSILON) * f64::EPSILON;

/// the cross product `(q - p) x (r - q)`, rounded
#[cfg(test)]
fn signed_area(p: Point2d, q: Point2d, r: Point2d) -> f64 {
    (q.y_m - p.y_m) * (r.x_m - q.x_m) - (q.x_m - p.x_m) * (r.y_m - q.y_m)
}

/// the exact sign of the cross product of (p, q, r), -1 where it is
/// positive (clockwise), 1 where negative and 0 for collinear points, from
/// its rounded value `area`, for points within [`EXACT_DOMAIN_M`]: a value
/// farther from zero than its rounding bound ([`SIDE_BOUND`]) and than
/// [`SIDE_FLOOR`] carries the exact sign, and a nearer one is summed
/// exactly from the coordinates' differences and products as error-free
/// expansions. `None` where a factor of the expansion is so small that a
/// product would underflow ([`FACTOR_FLOOR`]).
fn exact_side(area: f64, (p, q, r): (Point2d, Point2d, Point2d)) -> Option<i8> {
    let sum = ((q.y_m - p.y_m) * (r.x_m - q.x_m)).abs() + ((q.x_m - p.x_m) * (r.y_m - q.y_m)).abs();
    if area.abs() > SIDE_BOUND * sum && area.abs() > SIDE_FLOOR {
        return Some(sign_of(area));
    }
    exact_side_slow(p, q, r)
}

/// [`exact_side`] where the rounded product cannot settle it; out of line
/// so the common case stays small
#[inline(never)]
fn exact_side_slow(p: Point2d, q: Point2d, r: Point2d) -> Option<i8> {
    // each difference as a rounded value and its exact error
    let difference = |x: f64, y: f64| {
        let d = x - y;
        let back = d - x;
        (d, (x - (d - back)) + (-y - back))
    };
    let (ay, by) = (difference(q.y_m, p.y_m), difference(r.x_m, q.x_m));
    let (cx, dy) = (difference(q.x_m, p.x_m), difference(r.y_m, q.y_m));
    if [ay, by, cx, dy]
        .iter()
        .flat_map(|&(rounded, error)| [rounded, error])
        .any(|f| f != 0.0 && f.abs() < FACTOR_FLOOR)
    {
        return None;
    }
    let mut terms = [0.0f64; 16];
    let mut k = 0;
    for ((u, v), sign) in [((ay, by), 1.0), ((cx, dy), -1.0)] {
        for x in [u.0, u.1] {
            for y in [v.0, v.1] {
                let (product, error) = crate::portable_math::two_product(x, y);
                terms[k] = sign * product;
                terms[k + 1] = sign * error;
                k += 2;
            }
        }
    }
    // the terms' exact sum as an expansion of nonoverlapping parts, least
    // first (Shewchuk's grow-expansion); its last part carries the sign
    let mut parts = [0.0f64; 16];
    let mut len = 0;
    for &term in &terms {
        let mut carry = term;
        let mut kept = 0;
        for i in 0..len {
            let s = carry + parts[i];
            let back = s - carry;
            let error = (carry - (s - back)) + (parts[i] - back);
            if error != 0.0 {
                parts[kept] = error;
                kept += 1;
            }
            carry = s;
        }
        if carry != 0.0 {
            parts[kept] = carry;
            kept += 1;
        }
        len = kept;
    }
    Some(if len == 0 { 0 } else { sign_of(parts[len - 1]) })
}

/// the sign of twice the signed area of the closed ring `ring` (the
/// shoelace sum of `a.x b.y - b.x a.y` over its sides): 1 counter-clockwise,
/// -1 clockwise, 0 for no area. The rounded sum carries its sign where it
/// lies farther from zero than its rounding, `(2n + 2)` units of `f64::EPSILON`
/// times the sum of the products' magnitudes; a nearer one is summed exactly
/// as an expansion of the products and their rounding errors. `None` where
/// the exact sum cannot be trusted: a coordinate outside [`EXACT_DOMAIN_M`]
/// or not finite, or a nonzero one below [`FACTOR_FLOOR`].
pub(crate) fn ring_area_sign(ring: &[Point2d]) -> Option<i8> {
    let n = ring.len();
    let side = |i: usize| (ring[i], ring[(i + 1) % n]);
    let (mut sum, mut magnitude) = (0.0f64, 0.0f64);
    for i in 0..n {
        let (a, b) = side(i);
        let (u, v) = (a.x_m * b.y_m, b.x_m * a.y_m);
        sum += u - v;
        magnitude += u.abs() + v.abs();
    }
    let bound = (2 * n + 2) as f64 * f64::EPSILON * magnitude;
    if sum.is_finite() && sum.abs() > bound && sum.abs() > SIDE_FLOOR {
        return Some(if sum > 0.0 { 1 } else { -1 });
    }
    let trusted = |v: f64| v == 0.0 || (v.abs() >= FACTOR_FLOOR && v.abs() <= EXACT_DOMAIN_M);
    if !ring.iter().all(|p| trusted(p.x_m) && trusted(p.y_m)) {
        return None;
    }
    // the products and their errors summed into an expansion of
    // nonoverlapping parts, least first (Shewchuk's grow-expansion)
    let mut parts: Vec<f64> = Vec::with_capacity(4 * n);
    let mut grow = |term: f64| {
        let mut carry = term;
        let mut kept = 0;
        for i in 0..parts.len() {
            let s = carry + parts[i];
            let back = s - carry;
            let error = (carry - (s - back)) + (parts[i] - back);
            if error != 0.0 {
                parts[kept] = error;
                kept += 1;
            }
            carry = s;
        }
        parts.truncate(kept);
        if carry != 0.0 {
            parts.push(carry);
        }
    };
    for i in 0..n {
        let (a, b) = side(i);
        let (p, e) = crate::portable_math::two_product(a.x_m, b.y_m);
        let (q, f) = crate::portable_math::two_product(b.x_m, a.y_m);
        for term in [p, e, -q, -f] {
            grow(term);
        }
    }
    Some(match parts.last() {
        Some(&top) if top > 0.0 => 1,
        Some(&top) if top < 0.0 => -1,
        _ => 0,
    })
}

/// a cross product's side: -1 for a positive value (clockwise), 1 for a
/// negative one, 0 for zero or NaN
#[inline]
fn sign_of(value: f64) -> i8 {
    if value > 0.0 {
        -1
    } else if value < 0.0 {
        1
    } else {
        0
    }
}

// section 2: Line-of-sight against obstacles.
//
// does a straight line from A to B cross any obstacle? Every candidate edge
// of the visibility graph and every smoothing shortcut is checked this way.
// An endpoint resting on an obstacle's boundary is not a crossing, which is
// what lets the graph use obstacle corners as nodes.

/// the lesser of a running least `acc`, never NaN, and `v`: `f64::min`'s
/// answer but for a tie of signed zeros, which keeps `acc`, and in a compare
/// and a select, where `f64::min`'s NaN rule takes more on the roboRIO's
/// Cortex-A9 and on x86. Every caller reads the result in comparisons, or
/// adds a nonzero term first, which no sign of zero moves.
#[inline(always)]
pub(crate) fn lower(acc: f64, v: f64) -> f64 {
    if v < acc {
        v
    } else {
        acc
    }
}

/// [`lower`] for a running greatest
#[inline(always)]
pub(crate) fn upper(acc: f64, v: f64) -> f64 {
    if v > acc {
        v
    } else {
        acc
    }
}

/// returns true if the segment from `start` to `end` crosses any obstacle
/// shape. An endpoint touching a shape's boundary is not a crossing.
pub fn segment_crosses_shape(start: Point2d, end: Point2d, shape: &Shape) -> bool {
    match shape {
        Shape::Rectangle { min, max } => segment_crosses_rect(start, end, *min, *max),
        Shape::Polygon { vertices } => segment_crosses_polygon(start, end, vertices),
        Shape::Circle { center, radius_m } => {
            segment_crosses_circle(start, end, *center, *radius_m)
        }
    }
}

/// True if `p` is inside (or on the boundary of) the shape.
pub fn point_in_shape(p: Point2d, shape: &Shape) -> bool {
    match shape {
        Shape::Rectangle { min, max } => point_in_rect(p, *min, *max),
        Shape::Polygon { vertices } => match polygon_index(vertices) {
            Some(index) => index.contains(p),
            None => point_in_polygon(p, vertices),
        },
        Shape::Circle { center, radius_m } => distance(p, *center) <= *radius_m,
    }
}

/// how near a shape's boundary a point counts as on it (m): the slack
/// [`segments_intersect`] and the polygon boundary test carry.
const ON_BOUNDARY_M: f64 = 1e-9;

/// whether `p` lies inside the shape and more than [`ON_BOUNDARY_M`] from
/// its boundary.
pub(crate) fn point_strictly_inside(p: Point2d, shape: &Shape) -> bool {
    match shape {
        Shape::Rectangle { min, max } => {
            (p.x_m - min.x_m)
                .min(max.x_m - p.x_m)
                .min(p.y_m - min.y_m)
                .min(max.y_m - p.y_m)
                > ON_BOUNDARY_M
        }
        Shape::Polygon { vertices } => match polygon_index(vertices) {
            Some(index) => index.contains(p) && !index.on_boundary(p),
            None => point_in_polygon(p, vertices) && !point_on_polygon_boundary(p, vertices),
        },
        Shape::Circle { center, radius_m } => distance(p, *center) < radius_m - ON_BOUNDARY_M,
    }
}

/// whether `p` stands on the shape's boundary, within [`ON_BOUNDARY_M`].
pub(crate) fn point_on_boundary(p: Point2d, shape: &Shape) -> bool {
    let near = match shape {
        Shape::Rectangle { min, max } => {
            let dx = (min.x_m - p.x_m).max(p.x_m - max.x_m);
            let dy = (min.y_m - p.y_m).max(p.y_m - max.y_m);
            dx.max(dy).abs() <= ON_BOUNDARY_M
                || (dx > 0.0 && dy > 0.0 && (dx * dx + dy * dy).sqrt() <= ON_BOUNDARY_M)
        }
        Shape::Polygon { vertices } => point_on_polygon_boundary(p, vertices),
        Shape::Circle { center, radius_m } => {
            (distance(p, *center) - radius_m).abs() <= ON_BOUNDARY_M
        }
    };
    near && !point_strictly_inside(p, shape)
}

/// whether the segment from `start` to `end` passes through the shape's
/// interior: some point of it stands strictly inside
/// ([`point_strictly_inside`]). Touching the boundary or running along a
/// face is not entering. The segment is cut where it meets the boundary,
/// and each piece between two cuts lies wholly inside or wholly outside, so
/// its midpoint decides it.
pub(crate) fn segment_enters_shape(start: Point2d, end: Point2d, shape: &Shape) -> bool {
    let rectangle;
    let ring: &[Point2d] = match shape {
        Shape::Circle { center, radius_m } => {
            return distance_point_to_segment(*center, start, end) < radius_m - ON_BOUNDARY_M;
        }
        Shape::Rectangle { min, max } => {
            rectangle = [
                Point2d::new(min.x_m, min.y_m),
                Point2d::new(max.x_m, min.y_m),
                Point2d::new(max.x_m, max.y_m),
                Point2d::new(min.x_m, max.y_m),
            ];
            &rectangle
        }
        Shape::Polygon { vertices } => vertices,
    };
    let (dx, dy) = (end.x_m - start.x_m, end.y_m - start.y_m);
    let length_sq = dx * dx + dy * dy;
    if length_sq == 0.0 {
        return point_strictly_inside(start, shape);
    }
    let length = length_sq.sqrt();
    let mut cuts = vec![0.0, 1.0];
    let n = ring.len();
    for i in 0..n {
        let (c, d) = (ring[i], ring[(i + 1) % n]);
        let (ex, ey) = (d.x_m - c.x_m, d.y_m - c.y_m);
        let (cx, cy) = (c.x_m - start.x_m, c.y_m - start.y_m);
        let denom = dx * ey - dy * ex;
        let side = (cx * dy - cy * dx) / length;
        let edge = (ex * ex + ey * ey).sqrt();
        if denom.abs() > 1e-12 * length * edge {
            // the lines meet: where along each
            let t = (cx * ey - cy * ex) / denom;
            let u = (cx * dy - cy * dx) / denom;
            let slack = ON_BOUNDARY_M / edge.max(ON_BOUNDARY_M);
            if (-slack..=1.0 + slack).contains(&u) && (0.0..=1.0).contains(&t) {
                cuts.push(t);
            }
        } else if side.abs() <= ON_BOUNDARY_M {
            // along the same line: where the face's ends fall on the segment
            for q in [c, d] {
                let t = ((q.x_m - start.x_m) * dx + (q.y_m - start.y_m) * dy) / length_sq;
                if (0.0..=1.0).contains(&t) {
                    cuts.push(t);
                }
            }
        }
    }
    cuts.sort_by(f64::total_cmp);
    cuts.windows(2).any(|w| {
        let t = 0.5 * (w[0] + w[1]);
        w[1] - w[0] > 1e-12
            && point_strictly_inside(Point2d::new(start.x_m + dx * t, start.y_m + dy * t), shape)
    })
}

/// [`segment_crosses_shape`], save that where either end stands on the
/// shape's boundary ([`point_on_boundary`]) only passing through its
/// interior counts ([`segment_enters_shape`]): a start or goal standing on
/// a face leaves along it or away from it.
pub(crate) fn segment_crosses_shape_leaving_boundary(
    start: Point2d,
    end: Point2d,
    shape: &Shape,
) -> bool {
    // a segment that passes through the interior crosses the shape as
    // well, so only a crossing is looked at again
    if let Shape::Polygon { vertices } = shape {
        if let Some(index) = polygon_index(vertices) {
            // on a polygon, a point near its boundary is on it
            // ([`point_on_boundary`]): one strictly inside is near no edge
            if !index.crosses(start, end) {
                return false;
            }
            return if index.on_boundary(start) || index.on_boundary(end) {
                segment_enters_shape(start, end, shape)
            } else {
                true
            };
        }
    }
    if !segment_crosses_shape(start, end, shape) {
        return false;
    }
    if point_on_boundary(start, shape) || point_on_boundary(end, shape) {
        segment_enters_shape(start, end, shape)
    } else {
        true
    }
}

/// rectangle crossing: decompose into four edge segments; test each.
fn segment_crosses_rect(start: Point2d, end: Point2d, min: Point2d, max: Point2d) -> bool {
    // the rectangle's edges and inside lie in the box of `min` and `max`, so
    // a chord whose box is apart from it meets neither ([`boxes_apart`])
    if boxes_apart(start, end, min, max) {
        return false;
    }
    // most chords a graph build tests pass well clear of most rectangles.
    // With every corner on one side of the chord's line by
    // [`Line::clear_side`], each edge's corners are apart from the chord
    // and on one side of it, and an edge test below could only find a chord
    // end touching the edge, within its box grown by [`TOUCH_M`]. An
    // ordered rectangle's edges lie in its closed box, so with neither end
    // in that box grown (which also rules out the containment test at the
    // end) the answer is `false` without the edge tests.
    if min.x_m <= max.x_m
        && min.y_m <= max.y_m
        && !near_box(start, min, max)
        && !near_box(end, min, max)
    {
        let line = Line::new(start, end);
        let side = line.clear_side(min);
        if side != 0
            && line.clear_side(Point2d::new(max.x_m, min.y_m)) == side
            && line.clear_side(max) == side
            && line.clear_side(Point2d::new(min.x_m, max.y_m)) == side
        {
            return false;
        }
    }
    let corners = [
        Point2d::new(min.x_m, min.y_m),
        Point2d::new(max.x_m, min.y_m),
        Point2d::new(max.x_m, max.y_m),
        Point2d::new(min.x_m, max.y_m),
    ];
    // the edges facing the start first: a chord from outside enters through
    // one of them. Each edge test stands alone, so the order changes only
    // how soon a crossing is found.
    let facing = [
        start.y_m < min.y_m,
        start.x_m > max.x_m,
        start.y_m > max.y_m,
        start.x_m < min.x_m,
    ];
    for first in [true, false] {
        for i in 0..4 {
            if facing[i] != first {
                continue;
            }
            let a = corners[i];
            let b = corners[(i + 1) % 4];
            if segments_intersect(start, end, a, b) {
                return true;
            }
        }
    }
    // both endpoints inside the rectangle: a chord through the interior is
    // blocked. When both endpoints and their midpoint sit on the boundary the
    // chord lies along one face (a line meets a convex outline's boundary in
    // two points unless it contains a face), which is hugging, not crossing:
    // the answer `segment_crosses_polygon` gives the same square.
    if point_in_rect(start, min, max) && point_in_rect(end, min, max) {
        let interior =
            |p: Point2d| p.x_m > min.x_m && p.x_m < max.x_m && p.y_m > min.y_m && p.y_m < max.y_m;
        let mid = Point2d::new((start.x_m + end.x_m) * 0.5, (start.y_m + end.y_m) * 0.5);
        return interior(start) || interior(end) || interior(mid);
    }
    false
}

/// polygon crossing: test against every edge. O(n) per polygon.
///
/// Each vertex's side of the segment's line is taken once
/// ([`Line::clear_side`]). An edge whose two corners lie on one such side
/// is crossed by the segment only where an end of the segment touches it,
/// within its box grown by [`TOUCH_M`] ([`near_box`]): without one the edge
/// is passed over with the answer `false` the full test gives.
fn segment_crosses_polygon(start: Point2d, end: Point2d, vertices: &[Point2d]) -> bool {
    if let Some(index) = polygon_index(vertices) {
        return index.crosses(start, end);
    }
    let n = vertices.len();
    // every edge and the inside lie in the vertices' box, so a chord whose
    // box is apart from it meets neither ([`boxes_apart`])
    let (min, max) = vertices_box(vertices);
    if boxes_apart(start, end, min, max) {
        return false;
    }
    let line = Line::new(start, end);
    let side = |v: Point2d| line.clear_side(v);
    let first = vertices.first().map_or(0, |&v| side(v));
    let mut side_a = first;
    for i in 0..n {
        let a = vertices[i];
        let b = vertices[(i + 1) % n];
        let side_b = if i + 1 == n { first } else { side(b) };
        let apart =
            side_a == side_b && side_a != 0 && !near_box(start, a, b) && !near_box(end, a, b);
        side_a = side_b;
        if !apart && segments_intersect(start, end, a, b) {
            return true;
        }
    }
    // both endpoints inside the polygon = blocked (same rationale as rect).
    if point_in_polygon(start, vertices) && point_in_polygon(end, vertices) {
        return true;
    }
    // a segment joining two vertices of the same polygon (e.g. a quad's
    // diagonal) slips through both checks above: it shares an endpoint with
    // every edge it meets (the shared-endpoint early-return in
    // `segments_intersect`), and the ray-casting containment test treats
    // boundary points asymmetrically, so the endpoints themselves may not
    // register as inside. Test the midpoint too, for a chord through the
    // interior it is strictly inside. (The rect path applies the same
    // midpoint rule with exact boundary arithmetic.)
    let mid = Point2d::new((start.x_m + end.x_m) * 0.5, (start.y_m + end.y_m) * 0.5);
    if point_in_polygon(mid, vertices) && !point_on_polygon_boundary(mid, vertices) {
        return true;
    }
    false
}

/// how far outside an edge's box a point stands before the boundary test
/// passes the edge over (m): an edge whose box `p` stands a micrometer
/// outside of is farther than the 1e-9 m test by a margin no rounding of the
/// distance closes
const OFF_BOX_M: f64 = 1e-6;

/// True when `p` lies (within float noise) on one of the polygon's edges.
/// the ray-casting containment test classifies boundary points asymmetrically
/// (left/bottom faces "inside", right/top "outside"), so an edge-hugging
/// segment, two adjacent corners joined along a face, legal since the
/// shared-endpoint rule, would otherwise be blocked on ~half the faces at
/// zero inflation, making route availability orientation-dependent. A
/// midpoint on the boundary is hugging, not crossing.
fn point_on_polygon_boundary(p: Point2d, vertices: &[Point2d]) -> bool {
    if let Some(index) = polygon_index(vertices) {
        return index.on_boundary(p);
    }
    let n = vertices.len();
    for i in 0..n {
        let a = vertices[i];
        let b = vertices[(i + 1) % n];
        if p.x_m < a.x_m.min(b.x_m) - OFF_BOX_M
            || p.x_m > a.x_m.max(b.x_m) + OFF_BOX_M
            || p.y_m < a.y_m.min(b.y_m) - OFF_BOX_M
            || p.y_m > a.y_m.max(b.y_m) + OFF_BOX_M
        {
            continue;
        }
        if distance_point_to_segment(p, a, b) < 1e-9 {
            return true;
        }
    }
    false
}

// section 2b: An edge index for dense polygons.
//
// A traced outline of 200 points costs every crossing, containment and
// boundary test against it 200 edges. The tests of a point or segment against
// a shape ([`segment_crosses_shape`], [`point_in_shape`],
// [`point_strictly_inside`], [`point_on_boundary`]) read a dense polygon
// through its index, which each thread keeps for the polygons it tests most
// recently; a swept body's hull, made anew for each test, is read edge by
// edge. [`PolygonIndex`] keeps a tree of boxes over runs
// of a polygon's edges and passes over every run whose box settles the
// test's answer for all of its edges, by the same arithmetic the edge-by-edge
// test does; the edges it does test, it tests with that test's own
// expressions. Each indexed test answers as its edge-by-edge form does, bit
// for bit.

/// Polygons of at least this many vertices are tested through an index of
/// their edges ([`PolygonIndex`]).
const INDEXED_VERTICES: usize = 16;

/// edges in a leaf of a [`PolygonIndex`]
const INDEX_LEAF_EDGES: usize = 4;

/// the indexes a thread keeps, most recently used first
const INDEXES_KEPT: usize = 8;

/// a run of a polygon's edges and the box of their corners
#[derive(Clone, Copy)]
struct IndexNode {
    /// the run's first edge and one past its last; edge `e` runs from vertex
    /// `e` to the next
    edges: (u32, u32),
    min: Point2d,
    max: Point2d,
    /// the two halves of the run, or none for a leaf
    halves: Option<(u32, u32)>,
}

/// A polygon's edges in a tree of runs, each with the box of its edges'
/// corners, for [`segment_crosses_polygon`], [`point_in_polygon`] and
/// [`point_on_polygon_boundary`] of a shape's polygon of
/// [`INDEXED_VERTICES`] or more, all of whose coordinates are finite.
pub(crate) struct PolygonIndex {
    vertices: Vec<Point2d>,
    nodes: Vec<IndexNode>,
}

thread_local! {
    /// the polygon indexes this thread made, by where the polygon's vertices
    /// were, most recently used first
    static INDEXES: std::cell::RefCell<Vec<(usize, std::rc::Rc<PolygonIndex>)>> =
        const { std::cell::RefCell::new(Vec::new()) };
}

/// `vertices`' index, kept by this thread, or `None` for a polygon not
/// indexed. An index kept for the same address serves only a polygon whose
/// vertices it holds to the bit.
#[inline(always)]
pub(crate) fn polygon_index(vertices: &[Point2d]) -> Option<std::rc::Rc<PolygonIndex>> {
    if vertices.len() < INDEXED_VERTICES {
        return None;
    }
    kept_polygon_index(vertices)
}

/// [`polygon_index`] of a polygon dense enough to index
#[inline(never)]
fn kept_polygon_index(vertices: &[Point2d]) -> Option<std::rc::Rc<PolygonIndex>> {
    let at = vertices.as_ptr() as usize;
    INDEXES.with(|kept| {
        let mut kept = kept.borrow_mut();
        if let Some(found) = kept.iter().position(|(address, index)| {
            *address == at && index.vertices.len() == vertices.len() && {
                // every bit compared, without stopping at the first difference,
                // so the comparison runs as vector instructions
                let differs = index
                    .vertices
                    .iter()
                    .zip(vertices)
                    .fold(0, |differs, (a, b)| {
                        differs
                            | (a.x_m.to_bits() ^ b.x_m.to_bits())
                            | (a.y_m.to_bits() ^ b.y_m.to_bits())
                    });
                differs == 0
            }
        }) {
            let entry = kept.remove(found);
            let index = std::rc::Rc::clone(&entry.1);
            kept.insert(0, entry);
            return Some(index);
        }
        let index = std::rc::Rc::new(PolygonIndex::new(vertices)?);
        kept.retain(|(address, _)| *address != at);
        kept.insert(0, (at, std::rc::Rc::clone(&index)));
        kept.truncate(INDEXES_KEPT);
        Some(index)
    })
}

impl PolygonIndex {
    /// the index of `vertices`, or `None` for a coordinate that is not
    /// finite
    fn new(vertices: &[Point2d]) -> Option<Self> {
        if vertices
            .iter()
            .any(|p| !p.x_m.is_finite() || !p.y_m.is_finite())
        {
            return None;
        }
        let mut index = PolygonIndex {
            vertices: vertices.to_vec(),
            nodes: Vec::with_capacity(2 * vertices.len() / INDEX_LEAF_EDGES + 1),
        };
        index.add_run(0, vertices.len());
        Some(index)
    }

    /// add the node of edges `lo..hi` and its halves, and return its place
    fn add_run(&mut self, lo: usize, hi: usize) -> u32 {
        let n = self.vertices.len();
        let mut min = Point2d::new(f64::INFINITY, f64::INFINITY);
        let mut max = Point2d::new(f64::NEG_INFINITY, f64::NEG_INFINITY);
        for e in lo..hi {
            for p in [self.vertices[e], self.vertices[(e + 1) % n]] {
                min = Point2d::new(min.x_m.min(p.x_m), min.y_m.min(p.y_m));
                max = Point2d::new(max.x_m.max(p.x_m), max.y_m.max(p.y_m));
            }
        }
        let at = self.nodes.len();
        self.nodes.push(IndexNode {
            edges: (lo as u32, hi as u32),
            min,
            max,
            halves: None,
        });
        if hi - lo > INDEX_LEAF_EDGES {
            let mid = lo + (hi - lo) / 2;
            let left = self.add_run(lo, mid);
            let right = self.add_run(mid, hi);
            self.nodes[at].halves = Some((left, right));
        }
        at as u32
    }

    /// edge `e`'s corners
    #[inline]
    fn edge(&self, e: usize) -> (Point2d, Point2d) {
        let n = self.vertices.len();
        (self.vertices[e], self.vertices[(e + 1) % n])
    }

    /// Visit the leaves whose runs `keep` cannot pass over; `visit` ends the
    /// walk by returning true, and so does the walk.
    #[inline]
    fn walk(
        &self,
        keep: impl Fn(&IndexNode) -> bool,
        mut visit: impl FnMut(std::ops::Range<usize>) -> bool,
    ) -> bool {
        let mut stack = [0u32; 64];
        let mut depth = 1;
        while depth > 0 {
            depth -= 1;
            let node = &self.nodes[stack[depth] as usize];
            if !keep(node) {
                continue;
            }
            match node.halves {
                Some((left, right)) => {
                    stack[depth] = right;
                    stack[depth + 1] = left;
                    depth += 2;
                }
                None => {
                    if visit(node.edges.0 as usize..node.edges.1 as usize) {
                        return true;
                    }
                }
            }
        }
        false
    }

    /// [`segment_crosses_polygon`] of these vertices. A run is passed over
    /// when its box is apart from the segment's ([`boxes_apart`]), or when
    /// neither end of the segment lies in its box grown by [`TOUCH_M`], so
    /// in no edge's, and every corner in the box stands on one side of the
    /// segment's line ([`Line::box_on_one_side`]), each edge's two corners
    /// alike: the edge-by-edge test passes over each such edge too.
    pub(crate) fn crosses(&self, start: Point2d, end: Point2d) -> bool {
        let line = Line::new(start, end);
        let side = |v: Point2d| line.clear_side(v);
        let keep = |node: &IndexNode| {
            !boxes_apart(start, end, node.min, node.max)
                && !(!near_box(start, node.min, node.max)
                    && !near_box(end, node.min, node.max)
                    && line.box_on_one_side(node.min, node.max))
        };
        let crossed = self.walk(keep, |edges| {
            edges.into_iter().any(|e| {
                let (a, b) = self.edge(e);
                let (side_a, side_b) = (side(a), side(b));
                let apart = side_a == side_b
                    && side_a != 0
                    && !near_box(start, a, b)
                    && !near_box(end, a, b);
                !apart && segments_intersect(start, end, a, b)
            })
        });
        if crossed {
            return true;
        }
        if self.contains(start) && self.contains(end) {
            return true;
        }
        let mid = Point2d::new((start.x_m + end.x_m) * 0.5, (start.y_m + end.y_m) * 0.5);
        self.contains(mid) && !self.on_boundary(mid)
    }

    /// [`point_in_polygon`] of these vertices: the ray from `p` crosses
    /// only edges with a corner above it and one at or below, so a run whose
    /// box lies wholly above `p` or wholly at or below it is passed over.
    pub(crate) fn contains(&self, p: Point2d) -> bool {
        let mut inside = false;
        self.walk(
            |node| !(p.y_m < node.min.y_m || p.y_m >= node.max.y_m),
            |edges| {
                for e in edges {
                    let (vj, vi) = self.edge(e);
                    if (vi.y_m > p.y_m) != (vj.y_m > p.y_m) {
                        let x_cross =
                            vj.x_m + (p.y_m - vj.y_m) * (vi.x_m - vj.x_m) / (vi.y_m - vj.y_m);
                        if p.x_m < x_cross {
                            inside = !inside;
                        }
                    }
                }
                false
            },
        );
        inside
    }

    /// [`point_on_polygon_boundary`] of these vertices: a run whose box,
    /// grown by [`OFF_BOX_M`] as each edge's is, holds no `p` is passed over.
    pub(crate) fn on_boundary(&self, p: Point2d) -> bool {
        self.walk(
            |node| {
                !(p.x_m < node.min.x_m - OFF_BOX_M
                    || p.x_m > node.max.x_m + OFF_BOX_M
                    || p.y_m < node.min.y_m - OFF_BOX_M
                    || p.y_m > node.max.y_m + OFF_BOX_M)
            },
            |edges| {
                edges.into_iter().any(|e| {
                    let (a, b) = self.edge(e);
                    !(p.x_m < a.x_m.min(b.x_m) - OFF_BOX_M
                        || p.x_m > a.x_m.max(b.x_m) + OFF_BOX_M
                        || p.y_m < a.y_m.min(b.y_m) - OFF_BOX_M
                        || p.y_m > a.y_m.max(b.y_m) + OFF_BOX_M)
                        && distance_point_to_segment(p, a, b) < 1e-9
                })
            },
        )
    }
}

/// circle crossing: the closest point on the segment to the circle's center
/// must be farther than `radius_m` away. Works for all segment orientations.
fn segment_crosses_circle(start: Point2d, end: Point2d, center: Point2d, radius_m: f64) -> bool {
    let dist = distance_point_to_segment(center, start, end);
    // strict inequality: a segment tangent to the circle isn't "crossing" it.
    // Tiny epsilon to absorb float noise.
    dist < radius_m - 1e-9
}

#[inline]
fn point_in_rect(p: Point2d, min: Point2d, max: Point2d) -> bool {
    p.x_m >= min.x_m && p.x_m <= max.x_m && p.y_m >= min.y_m && p.y_m <= max.y_m
}

/// Ray-casting point-in-polygon. The single implementation for the crate;
/// `field::point_in_shape` delegates here.
pub(crate) fn point_in_polygon(p: Point2d, vertices: &[Point2d]) -> bool {
    let n = vertices.len();
    // a polygon needs at least 3 vertices; fewer has no interior. Guard before
    // `n - 1` (a usize underflow that would panic / index out of bounds on an
    // empty slice), matches the sibling guard in field.rs.
    if n < 3 {
        return false;
    }
    let mut inside = false;
    let mut j = n - 1;
    for i in 0..n {
        let vi = vertices[i];
        let vj = vertices[j];
        if (vi.y_m > p.y_m) != (vj.y_m > p.y_m) {
            let x_cross = vj.x_m + (p.y_m - vj.y_m) * (vi.x_m - vj.x_m) / (vi.y_m - vj.y_m);
            if p.x_m < x_cross {
                inside = !inside;
            }
        }
        j = i;
    }
    inside
}

// section 3: Distance primitives.
//
// the Dijkstra weight function is straight-line distance between two
// points. Circle-crossing needs perpendicular distance from a point to a
// segment.

/// Euclidean distance between two points. `sqrt` dominates the cost, so
/// callers that only compare distances use `distance_squared` instead.
#[inline]
pub fn distance(a: Point2d, b: Point2d) -> f64 {
    distance_squared(a, b).sqrt()
}

/// Squared Euclidean distance. Faster than `distance` because no sqrt.
/// use when comparing distances, the comparison result is the same.
#[inline]
pub fn distance_squared(a: Point2d, b: Point2d) -> f64 {
    let dx = a.x_m - b.x_m;
    let dy = a.y_m - b.y_m;
    dx * dx + dy * dy
}

/// Shortest distance from a point to a line segment.
///
/// Parametrize the segment as `start + t * (end - start)` for t in [0, 1].
/// project the point onto that line, clamp t to [0, 1], and return distance
/// from the point to the clamped projection.
///
/// used by circle-crossing and by the follower's tracking-error computation.
pub fn distance_point_to_segment(p: Point2d, start: Point2d, end: Point2d) -> f64 {
    distance_squared_to_segment(p, start, end).sqrt()
}

/// [`distance_point_to_segment`] squared. The square root is monotone, so the
/// root of the least of these over some segments is the least distance to
/// them, to the last bit.
#[inline]
pub(crate) fn distance_squared_to_segment(p: Point2d, start: Point2d, end: Point2d) -> f64 {
    let dx = end.x_m - start.x_m;
    let dy = end.y_m - start.y_m;
    let len_sq = dx * dx + dy * dy;

    // degenerate segment (start == end): just point-to-point distance.
    if len_sq < 1e-18 {
        return distance_squared(p, start);
    }

    // project (p - start) onto (end - start), normalized by the segment's
    // squared length. Clamped to [0, 1] to stay on the segment.
    let t = ((p.x_m - start.x_m) * dx + (p.y_m - start.y_m) * dy) / len_sq;
    let t = t.clamp(0.0, 1.0);

    let projected = Point2d::new(start.x_m + t * dx, start.y_m + t * dy);
    distance_squared(p, projected)
}

/// The signed gap between a closed outline (a polygon of either winding,
/// such as a robot's footprint placed on the field) and `shape`: the least
/// distance between their boundaries while they are apart, and minus the
/// depth of the deepest vertex of either inside the other while they
/// overlap (a hair below zero where only their edges cross).
pub fn outline_shape_clearance(outline: &[Point2d], shape: &Shape) -> f64 {
    match shape {
        Shape::Rectangle { min, max } => polygon_clearance(
            outline,
            &[
                *min,
                Point2d::new(max.x_m, min.y_m),
                *max,
                Point2d::new(min.x_m, max.y_m),
            ],
        ),
        Shape::Polygon { vertices } => polygon_clearance(outline, vertices),
        Shape::Circle { center, radius_m } => {
            let edge = boundary_distance(*center, outline);
            if point_in_polygon(*center, outline) {
                -(edge + radius_m)
            } else {
                edge - radius_m
            }
        }
    }
}

/// The signed gap between a closed outline and the inside of the box from
/// `min` to `max`: the least distance from a vertex to the box's walls, and
/// minus the farthest a vertex lies outside them.
pub fn outline_box_clearance(outline: &[Point2d], min: Point2d, max: Point2d) -> f64 {
    outline
        .iter()
        .map(|v| {
            (v.x_m - min.x_m)
                .min(max.x_m - v.x_m)
                .min(v.y_m - min.y_m)
                .min(max.y_m - v.y_m)
        })
        .fold(f64::INFINITY, f64::min)
}

/// Whether a closed outline (a polygon of either winding) and `shape`
/// overlap: [`outline_shape_clearance`] below zero, answered without
/// measuring any distance and stopping at the first evidence. Edges that
/// only touch at a shared point do not count.
pub fn outline_touches(outline: &[Point2d], shape: &Shape) -> bool {
    outline_touches_within(outline, shape, crate::field::shape_aabb(shape))
}

/// [`outline_touches`] with `shape`'s bounds (`crate::field::shape_aabb`)
/// given, for a caller that tests one shape against many outlines.
pub(crate) fn outline_touches_within(
    outline: &[Point2d],
    shape: &Shape,
    bounds: (Point2d, Point2d),
) -> bool {
    if outline_beyond(outline, bounds) {
        return false;
    }
    if let Shape::Circle { .. } = shape {
        return outline_shape_clearance(outline, shape) < 0.0;
    }
    if outline.iter().any(|&v| point_strictly_inside(v, shape)) {
        return true;
    }
    fn edges(p: &[Point2d]) -> impl Iterator<Item = (Point2d, Point2d)> + '_ {
        let n = p.len();
        (0..n).map(move |i| (p[i], p[(i + 1) % n]))
    }
    let rectangle;
    let corners: &[Point2d] = match shape {
        Shape::Rectangle { min, max } => {
            rectangle = [
                *min,
                Point2d::new(max.x_m, min.y_m),
                *max,
                Point2d::new(min.x_m, max.y_m),
            ];
            &rectangle
        }
        Shape::Polygon { vertices } => vertices,
        Shape::Circle { .. } => &[],
    };
    corners.iter().any(|&c| point_in_polygon(c, outline))
        || edges(outline).any(|(s, e)| edges(corners).any(|(t, f)| segments_intersect(s, e, t, f)))
}

/// Whether every vertex of `outline` lies beyond one side of the bounds
/// `(low, high)`.
fn outline_beyond(outline: &[Point2d], (low, high): (Point2d, Point2d)) -> bool {
    outline.iter().all(|v| v.x_m < low.x_m)
        || outline.iter().all(|v| v.x_m > high.x_m)
        || outline.iter().all(|v| v.y_m < low.y_m)
        || outline.iter().all(|v| v.y_m > high.y_m)
}

/// Whether `outline` touches `shape` ([`outline_touches_within`]) or comes
/// within `limit` of it ([`outline_shape_clearance`] below `limit`), the
/// answer those two give, for a caller that tests one shape against many
/// outlines. Once the touch test has passed every vertex and edge of an
/// outline inside the shape's bounds, the clearance is measured only from
/// the vertices and edges whose bounds come within `limit` of the other
/// polygon's: one farther off is more than `limit` away from every point of
/// it, whatever the rounding of a distance.
pub(crate) fn outline_nears_within(
    outline: &[Point2d],
    shape: &Shape,
    bounds: (Point2d, Point2d),
    limit: f64,
) -> bool {
    if outline_touches_within(outline, shape, bounds) {
        return true;
    }
    if limit.is_nan() || limit <= 0.0 {
        return false;
    }
    match shape {
        Shape::Circle { .. } => outline_shape_clearance(outline, shape) < limit,
        _ if outline_beyond(outline, bounds) => outline_shape_clearance(outline, shape) < limit,
        Shape::Rectangle { min, max } => {
            let corners = [
                *min,
                Point2d::new(max.x_m, min.y_m),
                *max,
                Point2d::new(min.x_m, max.y_m),
            ];
            polygon_nears(outline, &corners, bounds, limit)
        }
        Shape::Polygon { vertices } => polygon_nears(outline, vertices, bounds, limit),
    }
}

/// [`polygon_clearance`]`(a, b) < limit` for polygons the touch test
/// ([`outline_touches_within`]) found clear of each other edge for edge
/// and with no vertex of `b` inside `a`: then the clearance is below zero
/// only where a vertex of `a` lies in `b`, and otherwise it is the least
/// distance from a vertex of either to an edge of the other. `b_bounds`
/// are `b`'s bounds.
fn polygon_nears(a: &[Point2d], b: &[Point2d], b_bounds: (Point2d, Point2d), limit: f64) -> bool {
    // a point more than a nanometre outside a polygon's bounds is outside
    // the polygon, and a vertex or edge more than `reach` outside a box
    // stands more than `limit` from everything in it: a distance's
    // rounding is far below a nanometre at field scale
    const ROUNDING_M: f64 = 1e-9;
    let reach = limit + ROUNDING_M;
    let a_bounds = a.iter().fold(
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
    let within = |p: Point2d, (low, high): (Point2d, Point2d), by: f64| {
        p.x_m >= low.x_m - by
            && p.x_m <= high.x_m + by
            && p.y_m >= low.y_m - by
            && p.y_m <= high.y_m + by
    };
    let edge_within = |s: Point2d, e: Point2d| {
        s.x_m.max(e.x_m) >= a_bounds.0.x_m - reach
            && s.x_m.min(e.x_m) <= a_bounds.1.x_m + reach
            && s.y_m.max(e.y_m) >= a_bounds.0.y_m - reach
            && s.y_m.min(e.y_m) <= a_bounds.1.y_m + reach
    };
    fn edges(p: &[Point2d]) -> impl Iterator<Item = (Point2d, Point2d)> + '_ {
        let n = p.len();
        (0..n).map(move |i| (p[i], p[(i + 1) % n]))
    }
    a.iter()
        .any(|&v| within(v, b_bounds, ROUNDING_M) && point_in_polygon(v, b))
        || edges(b).any(|(t, f)| {
            edge_within(t, f)
                && a.iter()
                    .any(|&v| distance_point_to_segment(v, t, f) < limit)
        })
        || b.iter().any(|&v| {
            within(v, a_bounds, reach)
                && edges(a).any(|(s, e)| distance_point_to_segment(v, s, e) < limit)
        })
}

/// the least distance from `p` to the boundary of the closed polygon `vertices`
fn boundary_distance(p: Point2d, vertices: &[Point2d]) -> f64 {
    let n = vertices.len();
    (0..n)
        .map(|i| distance_squared_to_segment(p, vertices[i], vertices[(i + 1) % n]))
        .fold(f64::INFINITY, f64::min)
        .sqrt()
}

/// [`outline_shape_clearance`] between two closed polygons
fn polygon_clearance(a: &[Point2d], b: &[Point2d]) -> f64 {
    let mut depth = 0.0f64;
    let mut overlap = false;
    for (inner, outer) in [(a, b), (b, a)] {
        for &v in inner {
            if point_in_polygon(v, outer) {
                overlap = true;
                depth = depth.max(boundary_distance(v, outer));
            }
        }
    }
    fn edges(p: &[Point2d]) -> impl Iterator<Item = (Point2d, Point2d)> + '_ {
        let n = p.len();
        (0..n).map(move |i| (p[i], p[(i + 1) % n]))
    }
    if !overlap {
        overlap = edges(a).any(|(s, e)| edges(b).any(|(t, f)| segments_intersect(s, e, t, f)));
    }
    if overlap {
        return -depth.max(1e-9);
    }
    let gap = |points: &[Point2d], polygon: &[Point2d]| {
        points
            .iter()
            .map(|&v| boundary_distance(v, polygon))
            .fold(f64::INFINITY, f64::min)
    };
    gap(a, b).min(gap(b, a))
}

// section 4: Corner inflation for robot bumpers.
//
// the pathfinder treats the robot as a point, so it must plan around
// obstacles inflated by the robot's bumper radius. Given an obstacle corner
// and the two edges meeting there, the inflated corner position is the corner
// pushed outward along its bisector by `radius`.
//
// called at graph construction time, a few times per corner (its nodes, then
// again when a plan's second try checks them for arc nodes), off the hot path.

/// push a corner outward along the bisector of its two adjacent edges.
///
/// `corner` is the vertex; `prev` and `next` are the neighboring vertices
/// (polygon edges `prev -> corner -> next`). Returns the inflated position.
///
/// for a convex corner, this pushes "away from the interior." For a concave
/// corner, the bisector still works mathematically but the inflated point
/// may end up inside the polygon; the line-of-sight check then rejects that
/// node.
///
/// collinear edges fall back to a perpendicular offset to the right of the
/// incoming edge, which is outward on a counter-clockwise polygon.
pub fn inflate_corner(prev: Point2d, corner: Point2d, next: Point2d, radius_m: f64) -> Point2d {
    // unit vectors from corner along each adjacent edge
    let (ax, ay) = unit_vector(corner, prev);
    let (bx, by) = unit_vector(corner, next);

    // Bisector direction = sum of the unit vectors, normalized.
    // Points into the "wedge" between the edges.
    let bx_sum = ax + bx;
    let by_sum = ay + by;
    let bisector_len = (bx_sum * bx_sum + by_sum * by_sum).sqrt();

    if bisector_len < 1e-9 {
        // Edges are nearly opposite (angle near pi): take a perpendicular of
        // the incoming edge instead.
        return Point2d::new(corner.x_m - ay * radius_m, corner.y_m + ax * radius_m);
    }

    // the bisector of the unit vectors from the corner to its neighbors
    // points into the obstacle interior (for a CCW polygon). Inverting it
    // gives the outward direction, away from the obstacle, toward the
    // path-planning side.
    let bx_unit = -bx_sum / bisector_len;
    let by_unit = -by_sum / bisector_len;

    // Account for acute corners: a sharp corner needs to move farther out
    // along the bisector to maintain `radius_m` clearance from both edges.
    // the correction factor is 1 / sin(half-angle).
    //
    // the bisector length before normalization was |a + b| = 2 * cos(half_angle),
    // so sin(half_angle) = sqrt(1 - (bisector_len/2)^2).
    //
    // near-degenerate corners make the factor blow up, so the correction is
    // clamped to 2x radius.
    let cos_half = bisector_len / 2.0;
    let sin_half = (1.0 - cos_half * cos_half).max(0.0).sqrt();
    let correction = if sin_half > 0.5 { 1.0 / sin_half } else { 2.0 };

    Point2d::new(
        corner.x_m + bx_unit * radius_m * correction,
        corner.y_m + by_unit * radius_m * correction,
    )
}

/// the nodes that hold a robot of `radius_m` off one corner of a polygon
/// whose interior is on the left of `prev -> corner -> next`.
///
/// every corner takes the [`inflate_corner`] node, `radius_m` off both edge
/// lines. Below 60 degrees its clamp stops that node at twice the radius:
/// still that far off the corner, but only `2 * radius_m * sin(half-angle)`
/// off the edge lines, so no path rounding the corner close in can use it.
/// A sharper convex corner therefore also takes two bevel nodes,
/// [`corner_arc_nodes`] in two pieces, each on one edge's offset line. A
/// corner of 60 degrees up to rounding keeps its one node.
pub(crate) fn corner_nodes(
    prev: Point2d,
    corner: Point2d,
    next: Point2d,
    radius_m: f64,
    out: &mut Vec<Point2d>,
) {
    out.push(inflate_corner(prev, corner, next, radius_m));
    if corner_turn(prev, corner, next) > 0.0 && half_angle_sine(prev, corner, next) < 0.5 - 1e-12 {
        corner_arc_nodes(prev, corner, next, radius_m, 2, out);
    }
}

/// `pieces` nodes around the exterior arc of a convex corner (interior on
/// the left of `prev -> corner -> next`): the vertices of the polygon that
/// circumscribes the circle of `radius_m` about the corner, from the `prev`
/// edge's offset line to the `next` edge's. The chord between consecutive
/// nodes is tangent to that circle, as the chords of a circle obstacle's
/// padded ring are, so a path through them keeps the radius off the corner.
///
/// `pieces` is 1, 2, 4 or 8, so every direction comes from halving the arc:
/// the sum of two unit directions, normalized. Only arithmetic and square
/// roots place a node, and those round alike on every target, so a native
/// plan and the wasm preview put these nodes on the same bits (a sine or an
/// arctangent can differ in the last place between their libraries).
pub(crate) fn corner_arc_nodes(
    prev: Point2d,
    corner: Point2d,
    next: Point2d,
    radius_m: f64,
    pieces: usize,
    out: &mut Vec<Point2d>,
) {
    debug_assert!(matches!(pieces, 1 | 2 | 4 | 8));
    let (ax, ay) = unit_vector(corner, prev);
    let (bx, by) = unit_vector(corner, next);
    // the exterior arc turns from the `prev` edge's outward normal,
    // counter-clockwise to the `next` edge's.
    let first = (-ay, ax);
    let last = (by, -bx);
    // its middle is the miter direction. Summing the two normals finds it
    // well at a blunt corner; at a sharp one they nearly cancel, and the
    // edge directions, which nearly cancel at a blunt one, find it instead.
    let mid = if first.0 * last.0 + first.1 * last.1 >= 0.0 {
        halve(first, last)
    } else {
        halve((-ax, -ay), (-bx, -by))
    };
    // directions at every multiple of arc / (2 * pieces), `first` to `last`.
    let mut dirs = [(0.0, 0.0); 17];
    dirs[0] = first;
    dirs[pieces] = mid;
    dirs[2 * pieces] = last;
    let mut span = pieces;
    while span > 1 {
        let half = span / 2;
        let mut i = half;
        while i < 2 * pieces {
            dirs[i] = halve(dirs[i - half], dirs[i + half]);
            i += span;
        }
        span = half;
    }
    // a node at the middle of each piece, out by the secant of half of it.
    let cos_half_piece = dirs[0].0 * dirs[1].0 + dirs[0].1 * dirs[1].1;
    let reach = radius_m / cos_half_piece;
    for j in 0..pieces {
        let (dx, dy) = dirs[2 * j + 1];
        out.push(Point2d::new(
            corner.x_m + reach * dx,
            corner.y_m + reach * dy,
        ));
    }
}

/// the unit direction halfway between two unit directions less than a half
/// turn apart.
#[inline]
fn halve(a: (f64, f64), b: (f64, f64)) -> (f64, f64) {
    let (x, y) = (a.0 + b.0, a.1 + b.1);
    let len = (x * x + y * y).sqrt();
    (x / len, y / len)
}

/// how many [`corner_arc_nodes`] pieces keep a convex corner's arc nodes
/// at most 30 degrees apart, a circle ring's spacing: the fewest of 2, 4
/// and 8, read off the cosine of the arc so no transcendental decides it.
pub(crate) fn corner_arc_pieces(prev: Point2d, corner: Point2d, next: Point2d) -> usize {
    let (ax, ay) = unit_vector(corner, prev);
    let (bx, by) = unit_vector(corner, next);
    // the outward normals' dot product, the cosine of the exterior arc.
    let cos_arc = -(ax * bx + ay * by);
    if cos_arc >= 0.5 - 1e-12 {
        2
    } else if cos_arc >= -0.5 - 1e-12 {
        4
    } else {
        8
    }
}

/// the sine of half the angle at `corner`, as [`inflate_corner`] computes it.
fn half_angle_sine(prev: Point2d, corner: Point2d, next: Point2d) -> f64 {
    let (ax, ay) = unit_vector(corner, prev);
    let (bx, by) = unit_vector(corner, next);
    let bx_sum = ax + bx;
    let by_sum = ay + by;
    let bisector_len = (bx_sum * bx_sum + by_sum * by_sum).sqrt();
    let cos_half = bisector_len / 2.0;
    (1.0 - cos_half * cos_half).max(0.0).sqrt()
}

/// twice the signed area of the triangle `prev -> corner -> next`: positive
/// where the path turns left (a convex corner of a counter-clockwise
/// polygon), negative where it turns right (a reflex one), zero when straight.
pub(crate) fn corner_turn(prev: Point2d, corner: Point2d, next: Point2d) -> f64 {
    (corner.x_m - prev.x_m) * (next.y_m - corner.y_m)
        - (corner.y_m - prev.y_m) * (next.x_m - corner.x_m)
}

/// the convex pieces of a polygon that is not convex, each counter-clockwise
/// and together covering it; `None` for a rectangle, a circle, a convex
/// polygon, or a ring the split cannot take apart (it crosses itself). A
/// reflex corner is cut along its incoming side, carried on into the
/// polygon to the first side it meets, and each half is split again until
/// none has a reflex corner: a U comes apart into its two arms and its bar,
/// as three rectangles authored side by side. Arithmetic alone places the
/// cut points, so native and wasm32 builds cut on the same bits.
pub(crate) fn convex_pieces(shape: &Shape) -> Option<Vec<Vec<Point2d>>> {
    let Shape::Polygon { vertices } = shape else {
        return None;
    };
    let ring = clean_ring(vertices.clone())?;
    reflex_corner(&ring)?;
    let mut pieces = Vec::new();
    let mut pending = vec![ring];
    // each cut leaves one reflex corner fewer, so a simple polygon of n
    // corners is done within n cuts
    let mut cuts = vertices.len() + 1;
    while let Some(ring) = pending.pop() {
        let Some(i) = reflex_corner(&ring) else {
            pieces.push(ring);
            continue;
        };
        if cuts == 0 {
            return None;
        }
        cuts -= 1;
        let (first, second) = split_at_reflex(&ring, i)?;
        // a cut that lands on an earlier cut's end leaves one side without
        // area; it covers nothing and is dropped
        pending.extend(clean_ring(second));
        pending.extend(clean_ring(first));
    }
    Some(pieces)
}

/// how far past the obstacle a merged piece may stand (m): the outline of
/// the convex hull [`merge_pieces`] puts in place of pieces keeps within
/// this of the pieces' sides
pub(crate) const PIECE_MERGE_M: f64 = 0.5e-3;

/// `pieces` of a split ([`convex_pieces`]), each run of neighbours that
/// share a cut replaced by its convex hull wherever that hull's outline
/// runs within [`PIECE_MERGE_M`] of the pieces' sides along its whole
/// length and every corner of the pieces it covers lies within that of
/// the outline: the slivers a traced outline's jitter cuts off come back
/// together, and no merged piece spans a notch of free space. Each pair of
/// neighbours is tried once, in the order the split made them. Each piece
/// comes with whether it is a merged one.
pub(crate) fn merge_pieces(pieces: Vec<Vec<Point2d>>) -> Vec<(Vec<Point2d>, bool)> {
    let n = pieces.len();
    if n < 2 {
        return pieces.into_iter().map(|piece| (piece, false)).collect();
    }
    // neighbours share a stretch of a cut: a side of one lies along a side
    // of the other (a cut's corner may be straight in one of them and gone)
    let sides = |ring: &[Point2d]| {
        (0..ring.len())
            .map(|i| (ring[i], ring[(i + 1) % ring.len()]))
            .collect::<Vec<_>>()
    };
    let shares_cut = |a: &[Point2d], b: &[Point2d]| {
        let (sa, sb) = (sides(a), sides(b));
        sa.iter().any(|&(p, q)| {
            sb.iter().any(|&(u, v)| {
                let length = distance(u, v);
                if length == 0.0 {
                    return false;
                }
                // p and q on the side's line, the two sides overlapping
                // along it
                let (dx, dy) = ((v.x_m - u.x_m) / length, (v.y_m - u.y_m) / length);
                let off = |r: Point2d| (r.x_m - u.x_m) * dy - (r.y_m - u.y_m) * dx;
                let along = |r: Point2d| (r.x_m - u.x_m) * dx + (r.y_m - u.y_m) * dy;
                let (lo, hi) = (along(p).min(along(q)), along(p).max(along(q)));
                off(p).abs() <= ON_BOUNDARY_M
                    && off(q).abs() <= ON_BOUNDARY_M
                    && lo.max(0.0) < hi.min(length) - ON_BOUNDARY_M
            })
        })
    };
    let all_sides: Vec<(Point2d, Point2d)> = pieces.iter().flat_map(|piece| sides(piece)).collect();
    // each side's bounding box: a side whose box stands farther than the
    // slack from a hull side's box has no stretch within the slack of it
    let side_boxes: Vec<(Point2d, Point2d)> = all_sides
        .iter()
        .map(|&(p, q)| {
            (
                Point2d::new(p.x_m.min(q.x_m), p.y_m.min(q.y_m)),
                Point2d::new(p.x_m.max(q.x_m), p.y_m.max(q.y_m)),
            )
        })
        .collect();
    let mut pairs = Vec::new();
    for i in 0..n {
        for j in i + 1..n {
            if shares_cut(&pieces[i], &pieces[j]) {
                pairs.push((i, j));
            }
        }
    }
    // union-find over the pieces, each root holding its group's hull
    let mut parent: Vec<usize> = (0..n).collect();
    let mut hulls: Vec<Vec<Point2d>> = pieces.clone();
    let mut members: Vec<Vec<usize>> = (0..n).map(|i| vec![i]).collect();
    fn root(parent: &mut [usize], mut k: usize) -> usize {
        while parent[k] != k {
            parent[k] = parent[parent[k]];
            k = parent[k];
        }
        k
    }
    for (i, j) in pairs {
        let (ri, rj) = (root(&mut parent, i), root(&mut parent, j));
        if ri == rj {
            continue;
        }
        let group: Vec<usize> = members[ri].iter().chain(&members[rj]).copied().collect();
        let mut points: Vec<Point2d> = group
            .iter()
            .flat_map(|&m| pieces[m].iter().copied())
            .collect();
        let mut hull = crate::field::convex_hull(std::mem::take(&mut points));
        let Some(ring) = clean_ring(std::mem::take(&mut hull)) else {
            continue;
        };
        // the pieces' corners all lie on the outline; the deepest of them
        // below the hull's sides is how far the hull stands past them
        let past = group
            .iter()
            .flat_map(|&m| pieces[m].iter())
            .map(|&p| {
                (0..ring.len())
                    .map(|e| distance_point_to_segment(p, ring[e], ring[(e + 1) % ring.len()]))
                    .fold(f64::INFINITY, f64::min)
            })
            .fold(0.0, f64::max);
        if past > PIECE_MERGE_M {
            continue;
        }
        // every stretch of the hull's sides runs along some piece's side.
        // A hull can have every corner of its pieces on its outline and
        // still bridge a notch of free space: two slivers along an L's
        // arms do, the hull's third side spanning the notch between them
        let covered = (0..ring.len()).all(|e| {
            let (u, v) = (ring[e], ring[(e + 1) % ring.len()]);
            let length = distance(u, v);
            let (dx, dy) = ((v.x_m - u.x_m) / length, (v.y_m - u.y_m) / length);
            let along = |r: Point2d| (r.x_m - u.x_m) * dx + (r.y_m - u.y_m) * dy;
            let off = |r: Point2d| (r.x_m - u.x_m) * dy - (r.y_m - u.y_m) * dx;
            // the stretch of each side over the hull's side where it keeps
            // within the slack of it: its offset changes linearly along it,
            // so that stretch is one interval
            let (lo_box, hi_box) = (
                Point2d::new(
                    u.x_m.min(v.x_m) - PIECE_MERGE_M,
                    u.y_m.min(v.y_m) - PIECE_MERGE_M,
                ),
                Point2d::new(
                    u.x_m.max(v.x_m) + PIECE_MERGE_M,
                    u.y_m.max(v.y_m) + PIECE_MERGE_M,
                ),
            );
            let mut spans: Vec<(f64, f64)> = all_sides
                .iter()
                .zip(&side_boxes)
                .filter(|(_, (lo, hi))| {
                    lo.x_m <= hi_box.x_m
                        && hi.x_m >= lo_box.x_m
                        && lo.y_m <= hi_box.y_m
                        && hi.y_m >= lo_box.y_m
                })
                .filter_map(|(&(p, q), _)| {
                    let (p, q) = if along(p) <= along(q) { (p, q) } else { (q, p) };
                    let (ap, aq) = (along(p), along(q));
                    let (mut lo, mut hi) = (ap.max(0.0), aq.min(length));
                    if hi - lo <= 0.0 {
                        return None;
                    }
                    let (op, oq) = (off(p), off(q));
                    if op == oq {
                        return (op.abs() <= PIECE_MERGE_M).then_some((lo, hi));
                    }
                    // where the offset reaches the slack either way
                    let reach = |o: f64| ap + (o - op) * (aq - ap) / (oq - op);
                    let (t0, t1) = (reach(PIECE_MERGE_M), reach(-PIECE_MERGE_M));
                    lo = lo.max(t0.min(t1));
                    hi = hi.min(t0.max(t1));
                    (hi > lo).then_some((lo, hi))
                })
                .collect();
            spans.sort_by(|a, b| a.0.total_cmp(&b.0));
            let mut reach = 0.0f64;
            for (lo, hi) in spans {
                if lo > reach + ON_BOUNDARY_M {
                    return false;
                }
                reach = reach.max(hi);
            }
            reach >= length - ON_BOUNDARY_M
        });
        if !covered {
            continue;
        }
        parent[rj] = ri;
        members[ri] = group;
        hulls[ri] = ring;
    }
    (0..n)
        .filter(|&k| root(&mut parent, k) == k)
        .map(|k| (std::mem::take(&mut hulls[k]), members[k].len() > 1))
        .collect()
}

/// how far from straight a corner may turn, relative to its sides' lengths,
/// and still count as straight
const STRAIGHT_TURN: f64 = 1e-12;

/// the turn at `corner` within which it counts as straight: an angle of
/// [`STRAIGHT_TURN`], and past that the rounding of the turn itself, which
/// its sides' lengths bound and a very short side cannot shrink
fn straight_slack(prev: Point2d, corner: Point2d, next: Point2d) -> f64 {
    let (before, after) = (distance(prev, corner), distance(corner, next));
    STRAIGHT_TURN * before * after + 1e-13 * (before + after)
}

/// `ring` counter-clockwise, without repeated points or straight corners;
/// `None` when fewer than three corners enclose area.
fn clean_ring(mut ring: Vec<Point2d>) -> Option<Vec<Point2d>> {
    ring.dedup();
    while ring.len() > 1 && ring.first() == ring.last() {
        ring.pop();
    }
    let area2: f64 = (0..ring.len())
        .map(|i| {
            let (a, b) = (ring[i], ring[(i + 1) % ring.len()]);
            a.x_m * b.y_m - b.x_m * a.y_m
        })
        .sum();
    if ring.len() < 3 || area2 == 0.0 {
        return None;
    }
    if area2 < 0.0 {
        ring.reverse();
    }
    let mut i = 0;
    while ring.len() >= 3 && i < ring.len() {
        let n = ring.len();
        let (prev, corner, next) = (ring[(i + n - 1) % n], ring[i], ring[(i + 1) % n]);
        if corner_turn(prev, corner, next).abs() <= straight_slack(prev, corner, next) {
            ring.remove(i);
            i = i.saturating_sub(1);
        } else {
            i += 1;
        }
    }
    (ring.len() >= 3).then_some(ring)
}

/// the first reflex corner of a counter-clockwise `ring`
fn reflex_corner(ring: &[Point2d]) -> Option<usize> {
    let n = ring.len();
    (0..n).find(|&i| {
        let (prev, corner, next) = (ring[(i + n - 1) % n], ring[i], ring[(i + 1) % n]);
        corner_turn(prev, corner, next) < -straight_slack(prev, corner, next)
    })
}

/// `ring` cut in two along the ray that carries its side into the reflex
/// corner `i` on into the polygon, to the nearest side it meets: the corners
/// from `i` round to that side and the cut point, then the cut point and the
/// corners on round to `i`. `None` when the ray meets no side.
fn split_at_reflex(ring: &[Point2d], i: usize) -> Option<(Vec<Point2d>, Vec<Point2d>)> {
    let n = ring.len();
    let corner = ring[i];
    let prev = ring[(i + n - 1) % n];
    let (dx, dy) = (corner.x_m - prev.x_m, corner.y_m - prev.y_m);
    let cross = |ax: f64, ay: f64, bx: f64, by: f64| ax * by - ay * bx;
    // the nearest side the ray meets, by its index, the ray's reach along it
    // and where on the side it lands
    let mut best: Option<(usize, f64, f64)> = None;
    for j in 0..n {
        if j == i || (j + 1) % n == i {
            continue;
        }
        let (p, q) = (ring[j], ring[(j + 1) % n]);
        let (ex, ey) = (q.x_m - p.x_m, q.y_m - p.y_m);
        let denom = cross(dx, dy, ex, ey);
        if denom == 0.0 {
            continue;
        }
        let (wx, wy) = (p.x_m - corner.x_m, p.y_m - corner.y_m);
        let s = cross(wx, wy, ex, ey) / denom;
        let u = cross(wx, wy, dx, dy) / denom;
        // a ray through a corner lands on both sides that meet there, and
        // rounding may put it a hair past either end of each; within
        // STRAIGHT_TURN of a side's length it lands on that corner
        if s > 0.0
            && (-STRAIGHT_TURN..=1.0 + STRAIGHT_TURN).contains(&u)
            && best.map_or(true, |(_, reach, _)| s < reach)
        {
            best = Some((j, s, u));
        }
    }
    let (j, s, u) = best?;
    // a landing within a nanometre of the side's end is that corner: a cut
    // point beside a corner would leave a side too short to turn by
    let (p, q) = (ring[j], ring[(j + 1) % n]);
    let landing = Point2d::new(corner.x_m + s * dx, corner.y_m + s * dy);
    let hit = if u <= 0.0 || distance(landing, p) <= ON_BOUNDARY_M {
        p
    } else if u >= 1.0 || distance(landing, q) <= ON_BOUNDARY_M {
        q
    } else {
        landing
    };
    let mut first = Vec::with_capacity(n);
    let mut k = i;
    loop {
        first.push(ring[k]);
        if k == j {
            break;
        }
        k = (k + 1) % n;
    }
    first.push(hit);
    let mut second = vec![hit];
    let mut k = (j + 1) % n;
    loop {
        second.push(ring[k]);
        if k == i {
            break;
        }
        k = (k + 1) % n;
    }
    Some((first, second))
}

/// unit vector from `from` to `to`. Returns (0, 0) for zero-length input
/// rather than NaN; callers must guard against the degenerate case if it
/// matters.
#[inline]
fn unit_vector(from: Point2d, to: Point2d) -> (f64, f64) {
    let dx = to.x_m - from.x_m;
    let dy = to.y_m - from.y_m;
    let len = (dx * dx + dy * dy).sqrt();
    if len < 1e-12 {
        (0.0, 0.0)
    } else {
        (dx / len, dy / len)
    }
}

// section 5: Tests.

#[cfg(test)]
pub(crate) mod tests {
    use super::*;

    /// the exact side of a cross product is the sign of the integer cross
    /// product of coordinates on a 2^-20 grid, for points spread wide and
    /// for points within a few grid steps of a line, where the rounded
    /// product is too near zero to carry its sign
    #[test]
    fn an_exact_side_is_the_integer_cross_products_sign() {
        let mut state = 0x5eed_51de_u64;
        let mut next = move || {
            state = state
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            state >> 11
        };
        let scale = (1u64 << 20) as f64;
        let mut near = 0;
        for case in 0..200_000 {
            let mut coord = || (next() % (1 << 28)) as i64 - (1 << 27);
            let (px, py, qx, qy) = (coord(), coord(), coord(), coord());
            let (rx, ry) = if case % 2 == 0 {
                (coord(), coord())
            } else {
                // r on the line through p and q, then nudged a step or two
                let t = (next() % 9) as i64 - 4;
                let nudge = |v: u64| (v % 5) as i64 - 2;
                (
                    px + t * (qx - px) / 4 + nudge(next()),
                    py + t * (qy - py) / 4 + nudge(next()),
                )
            };
            let point = |x: i64, y: i64| Point2d::new(x as f64 / scale, y as f64 / scale);
            let (p, q, r) = (point(px, py), point(qx, qy), point(rx, ry));
            let exact =
                (qy - py) as i128 * (rx - qx) as i128 - (qx - px) as i128 * (ry - qy) as i128;
            let want = match exact.signum() {
                1 => -1,
                -1 => 1,
                _ => 0,
            };
            let area = signed_area(p, q, r);
            if area.abs() < 1e-9 {
                near += 1;
            }
            assert_eq!(exact_side(area, (p, q, r)), Some(want), "case {case}");
        }
        assert!(near > 1_000, "{near} cases near a line");
    }

    /// a polygon's box holds its corners, and tells nothing of a polygon
    /// with a corner that is nowhere or of none
    #[test]
    fn a_box_holds_its_vertices_or_is_unknown() {
        let at = |x: f64, y: f64| Point2d::new(x, y);
        let ring = [at(1.0, 5.0), at(-2.0, 3.0), at(4.0, -1.0)];
        assert_eq!(vertices_box(&ring), (at(-2.0, -1.0), at(4.0, 5.0)));
        let far = (at(100.0, 100.0), at(101.0, 101.0));
        assert!(boxes_apart(far.0, far.1, at(-2.0, -1.0), at(4.0, 5.0)));
        for hole in 0..3 {
            for nowhere in [at(f64::NAN, 0.0), at(0.0, f64::NAN)] {
                let mut ring = ring;
                ring[hole] = nowhere;
                let (min, max) = vertices_box(&ring);
                assert!(!boxes_apart(far.0, far.1, min, max));
            }
        }
        let (min, max) = vertices_box(&[]);
        assert!(!boxes_apart(far.0, far.1, min, max));
    }

    fn polygon(points: &[(f64, f64)]) -> Shape {
        Shape::Polygon {
            vertices: points.iter().map(|&(x, y)| Point2d::new(x, y)).collect(),
        }
    }

    fn ring_area(ring: &[Point2d]) -> f64 {
        let n = ring.len();
        (0..n)
            .map(|i| {
                let (a, b) = (ring[i], ring[(i + 1) % n]);
                a.x_m * b.y_m - b.x_m * a.y_m
            })
            .sum::<f64>()
            / 2.0
    }

    /// every piece is convex and counter-clockwise, the pieces' areas add
    /// up to the polygon's, and a grid of points inside the polygon falls
    /// in some piece while points outside fall in none.
    fn assert_pieces_cover(shape: &Shape, pieces: &[Vec<Point2d>]) {
        let Shape::Polygon { vertices } = shape else {
            unreachable!()
        };
        for piece in pieces {
            assert!(ring_area(piece) > 0.0, "{piece:?}");
            assert!(reflex_corner(piece).is_none(), "{piece:?}");
        }
        let total: f64 = pieces.iter().map(|p| ring_area(p)).sum();
        assert!((total - ring_area(vertices).abs()).abs() < 1e-9, "{total}");
        let (lo, hi) = vertices.iter().fold(
            (
                Point2d::new(f64::MAX, f64::MAX),
                Point2d::new(f64::MIN, f64::MIN),
            ),
            |(lo, hi), p| {
                (
                    Point2d::new(lo.x_m.min(p.x_m), lo.y_m.min(p.y_m)),
                    Point2d::new(hi.x_m.max(p.x_m), hi.y_m.max(p.y_m)),
                )
            },
        );
        for i in 0..=40 {
            for j in 0..=40 {
                let p = Point2d::new(
                    lo.x_m + (hi.x_m - lo.x_m) * (i as f64 + 0.37) / 41.0,
                    lo.y_m + (hi.y_m - lo.y_m) * (j as f64 + 0.61) / 41.0,
                );
                let inside = point_in_polygon(p, vertices);
                let in_piece = pieces.iter().any(|piece| point_in_polygon(p, piece));
                assert_eq!(inside, in_piece, "{p:?}");
            }
        }
    }

    /// a segment from a point on a face enters the shape only by passing
    /// through its interior: leaving straight away, along the face or past
    /// its corner is not a crossing, whether the shape is a rectangle or
    /// the same square as a polygon, and on a slanted face too.
    #[test]
    fn an_end_on_a_face_leaves_along_it_or_away_but_not_through() {
        let square = Shape::Rectangle {
            min: Point2d::new(4.0, 3.0),
            max: Point2d::new(6.0, 5.0),
        };
        let as_polygon = polygon(&[(4.0, 3.0), (6.0, 3.0), (6.0, 5.0), (4.0, 5.0)]);
        let on = Point2d::new(5.0, 5.0);
        for shape in [&square, &as_polygon] {
            assert!(point_on_boundary(on, shape));
            assert!(!point_strictly_inside(on, shape));
            for (to, enters) in [
                ((5.0, 7.0), false),
                ((6.5, 5.0), false),
                ((1.0, 5.0), false),
                ((7.0, 6.0), false),
                ((1.0, 4.0), true),
                ((5.0, 3.0), true),
                ((5.0, 1.0), true),
            ] {
                let to = Point2d::new(to.0, to.1);
                assert_eq!(segment_enters_shape(on, to, shape), enters, "{to:?}");
                assert_eq!(
                    segment_crosses_shape_leaving_boundary(to, on, shape),
                    enters
                );
            }
            // off the boundary the plain crossing test stands
            let (a, b) = (Point2d::new(3.0, 5.0), Point2d::new(7.0, 5.0));
            assert_eq!(
                segment_crosses_shape_leaving_boundary(a, b, shape),
                segment_crosses_shape(a, b, shape)
            );
        }
        // a slanted face: the end sits on it to the last bit or near it
        let diamond = polygon(&[(5.0, 3.0), (7.0, 5.0), (5.0, 7.0), (3.0, 5.0)]);
        let on = Point2d::new(6.0, 4.0);
        assert!(point_on_boundary(on, &diamond));
        assert!(!segment_enters_shape(on, Point2d::new(8.0, 2.0), &diamond));
        assert!(!segment_enters_shape(on, Point2d::new(7.0, 5.0), &diamond));
        assert!(segment_enters_shape(on, Point2d::new(5.0, 5.0), &diamond));
    }

    /// the L traced with 128 points, each off its side by up to 0.1 mm
    /// either way, and a U traced with 128 and 200 points, 0.05 and 0.1 mm
    /// off, five tracings of each. Split, their jitter cuts them into
    /// dozens of slivers; merged, the L comes back to a few pieces, and
    /// every merged piece's outline runs within `PIECE_MERGE_M` of the
    /// slivers it covers, all of them together covering the shape. A hull
    /// can have every corner of the slivers it covers on its outline and
    /// still span a notch: two slivers along the U's left arm and its bar
    /// do, their hull's third side standing 0.3 m past them.
    #[test]
    fn a_traced_outlines_slivers_merge_back_within_the_merge_slack() {
        let u = [
            (3.0, 2.0),
            (5.2, 2.0),
            (5.2, 4.5),
            (4.7, 4.5),
            (4.7, 2.5),
            (3.5, 2.5),
            (3.5, 4.5),
            (3.0, 4.5),
        ];
        let mut rings = vec![("L".to_string(), traced_l(1e-4))];
        for points in [128, 200] {
            for jitter in [5e-5, 1e-4] {
                for tracing in 0..5 {
                    rings.push((
                        format!("U, {points} points, {jitter} m, tracing {tracing}"),
                        traced_from(&u, points, jitter, tracing),
                    ));
                }
            }
        }
        for (label, ring) in rings {
            let shape = Shape::Polygon {
                vertices: ring.clone(),
            };
            let pieces = convex_pieces(&shape).expect("not convex");
            assert!(pieces.len() > 30, "{label}: {} pieces", pieces.len());
            let merged: Vec<Vec<Point2d>> = merge_pieces(pieces.clone())
                .into_iter()
                .map(|(piece, _)| piece)
                .collect();
            if label == "L" {
                assert!(merged.len() <= 8, "{} merged pieces", merged.len());
            } else {
                assert!(
                    merged.len() < pieces.len() / 2,
                    "{label}: {} merged pieces",
                    merged.len()
                );
            }
            let near = |p: Point2d| {
                pieces
                    .iter()
                    .map(|piece| {
                        let inside = point_in_polygon(p, piece);
                        if inside {
                            0.0
                        } else {
                            (0..piece.len())
                                .map(|i| {
                                    distance_point_to_segment(
                                        p,
                                        piece[i],
                                        piece[(i + 1) % piece.len()],
                                    )
                                })
                                .fold(f64::INFINITY, f64::min)
                        }
                    })
                    .fold(f64::INFINITY, f64::min)
            };
            for hull in &merged {
                for i in 0..hull.len() {
                    let (a, b) = (hull[i], hull[(i + 1) % hull.len()]);
                    for k in 0..=200 {
                        let t = k as f64 / 200.0;
                        let p =
                            Point2d::new(a.x_m + (b.x_m - a.x_m) * t, a.y_m + (b.y_m - a.y_m) * t);
                        assert!(
                            near(p) <= PIECE_MERGE_M + 1e-9,
                            "{label}: {p:?} stands {} m off",
                            near(p)
                        );
                    }
                }
            }
            let area: f64 = merged.iter().map(|piece| ring_area(piece)).sum();
            let traced = ring_area(&clean_ring(ring).expect("a ring"));
            assert!(
                area >= traced - 1e-9 && area <= traced * 1.01,
                "{label}: {area} against {traced}"
            );
        }
    }

    /// an L from (4, 2.3) to (7, 5) with arms 0.5 m thick, traced ([`traced`])
    pub(crate) fn traced_l(jitter: f64) -> Vec<Point2d> {
        traced(
            &[
                (4.0, 2.3),
                (7.0, 2.3),
                (7.0, 2.8),
                (4.5, 2.8),
                (4.5, 5.0),
                (4.0, 5.0),
            ],
            128,
            jitter,
        )
    }

    /// the polygon of `corners` traced with `points` points spread along its
    /// sides, each but the corners moved off its side by up to `jitter`
    /// either way, from a fixed seed
    pub(crate) fn traced(corners: &[(f64, f64)], points: usize, jitter: f64) -> Vec<Point2d> {
        traced_from(corners, points, jitter, 0)
    }

    /// [`traced`] from the seed `tracing` steps past its fixed one, one
    /// tracing of many
    pub(crate) fn traced_from(
        corners: &[(f64, f64)],
        points: usize,
        jitter: f64,
        tracing: u64,
    ) -> Vec<Point2d> {
        let n = corners.len();
        let perimeter: f64 = (0..n)
            .map(|i| {
                let (a, b) = (corners[i], corners[(i + 1) % n]);
                (b.0 - a.0).hypot(b.1 - a.1)
            })
            .sum();
        let mut seed = 0x7a5e_d1e7_u64 + tracing;
        let mut next = || {
            seed = seed
                .wrapping_mul(6_364_136_223_846_793_005)
                .wrapping_add(1_442_695_040_888_963_407);
            (seed >> 11) as f64 / (1u64 << 53) as f64
        };
        let mut ring = Vec::new();
        for i in 0..n {
            let (a, b) = (corners[i], corners[(i + 1) % n]);
            let length = (b.0 - a.0).hypot(b.1 - a.1);
            let steps = ((points as f64 * length / perimeter).round() as usize).max(1);
            let (nx, ny) = ((b.1 - a.1) / length, -(b.0 - a.0) / length);
            for j in 0..steps {
                let t = j as f64 / steps as f64;
                let off = if j == 0 {
                    0.0
                } else {
                    (2.0 * next() - 1.0) * jitter
                };
                ring.push(Point2d::new(
                    a.0 + (b.0 - a.0) * t + nx * off,
                    a.1 + (b.1 - a.1) * t + ny * off,
                ));
            }
        }
        ring
    }

    /// 20,000 star polygons of 5 to 16 points, one at a random angle in
    /// each equal sector round a center and at a random radius:
    /// every one that is not convex comes apart, and its pieces' areas sum
    /// to its own. A cut landing on an earlier cut's end leaves a side
    /// without area, which is dropped.
    #[test]
    fn random_star_polygons_come_apart_into_pieces_that_cover_them() {
        let mut seed = 0x005e_ed0f_57a2_u64;
        let mut next = || {
            seed = seed
                .wrapping_mul(6_364_136_223_846_793_005)
                .wrapping_add(1_442_695_040_888_963_407);
            (seed >> 11) as f64 / (1u64 << 53) as f64
        };
        let (mut concave, mut split) = (0, 0);
        for _ in 0..20_000 {
            let n = 5 + (next() * 12.0) as usize;
            // one point in each of n equal sectors, so no two points stand
            // half a turn apart round the center and the ring is simple
            let angles: Vec<f64> = (0..n)
                .map(|i| (i as f64 + 0.9 * next()) * std::f64::consts::TAU / n as f64)
                .collect();
            let points: Vec<(f64, f64)> = angles
                .iter()
                .map(|&a| {
                    let r = 0.3 + next() * 1.7;
                    (5.0 + r * a.cos(), 4.0 + r * a.sin())
                })
                .collect();
            let shape = polygon(&points);
            let Shape::Polygon { vertices } = &shape else {
                unreachable!()
            };
            let Some(ring) = clean_ring(vertices.clone()) else {
                continue;
            };
            if reflex_corner(&ring).is_none() {
                continue;
            }
            concave += 1;
            let Some(pieces) = convex_pieces(&shape) else {
                continue;
            };
            split += 1;
            let total: f64 = pieces.iter().map(|piece| ring_area(piece)).sum();
            assert!(
                (total - ring_area(&ring)).abs() <= 1e-9 * ring_area(&ring),
                "{points:?}"
            );
        }
        assert_eq!(
            split,
            concave,
            "{} of {concave} did not split",
            concave - split
        );
    }

    #[test]
    fn a_u_comes_apart_into_its_arms_and_its_bar() {
        let u = polygon(&[
            (3.0, 2.0),
            (6.0, 2.0),
            (6.0, 4.0),
            (5.1, 4.0),
            (5.1, 3.0),
            (3.9, 3.0),
            (3.9, 4.0),
            (3.0, 4.0),
        ]);
        let pieces = convex_pieces(&u).expect("a U is not convex");
        assert_eq!(pieces.len(), 3, "{pieces:?}");
        for piece in &pieces {
            assert_eq!(piece.len(), 4, "a rectangle: {piece:?}");
        }
        assert_pieces_cover(&u, &pieces);
    }

    #[test]
    fn convex_shapes_have_no_pieces() {
        let square = polygon(&[(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)]);
        assert!(convex_pieces(&square).is_none());
        let clockwise = polygon(&[(0.0, 0.0), (0.0, 1.0), (1.0, 1.0), (1.0, 0.0)]);
        assert!(convex_pieces(&clockwise).is_none());
        let rect = Shape::Rectangle {
            min: Point2d::new(0.0, 0.0),
            max: Point2d::new(1.0, 1.0),
        };
        assert!(convex_pieces(&rect).is_none());
    }

    #[test]
    fn concave_polygons_either_way_round_come_apart_into_convex_pieces() {
        let shapes = [
            // an L, clockwise
            polygon(&[
                (0.0, 0.0),
                (0.0, 3.0),
                (1.0, 3.0),
                (1.0, 1.0),
                (3.0, 1.0),
                (3.0, 0.0),
            ]),
            // a chevron
            polygon(&[(0.0, 0.0), (2.0, 1.0), (4.0, 0.0), (2.0, 3.0)]),
            // a star of five points
            polygon(&[
                (0.0, 3.0),
                (0.9, 1.2),
                (2.9, 0.9),
                (1.4, -0.5),
                (1.8, -2.4),
                (0.0, -1.5),
                (-1.8, -2.4),
                (-1.4, -0.5),
                (-2.9, 0.9),
                (-0.9, 1.2),
            ]),
            // an E with a repeated point and a straight corner
            polygon(&[
                (0.0, 0.0),
                (3.0, 0.0),
                (3.0, 1.0),
                (1.0, 1.0),
                (1.0, 2.0),
                (1.0, 2.0),
                (2.0, 2.0),
                (2.0, 3.0),
                (1.0, 3.0),
                (1.0, 4.0),
                (3.0, 4.0),
                (3.0, 5.0),
                (1.5, 5.0),
                (0.0, 5.0),
            ]),
        ];
        for shape in &shapes {
            let pieces = convex_pieces(shape).expect("not convex");
            assert!(pieces.len() >= 2);
            assert_pieces_cover(shape, &pieces);
        }
    }
    use approx::assert_relative_eq;

    // segments_intersect

    #[test]
    fn segments_cross_in_an_x() {
        let a = Point2d::new(0.0, 0.0);
        let b = Point2d::new(2.0, 2.0);
        let c = Point2d::new(0.0, 2.0);
        let d = Point2d::new(2.0, 0.0);
        assert!(segments_intersect(a, b, c, d));
    }

    #[test]
    fn parallel_segments_dont_intersect() {
        let a = Point2d::new(0.0, 0.0);
        let b = Point2d::new(2.0, 0.0);
        let c = Point2d::new(0.0, 1.0);
        let d = Point2d::new(2.0, 1.0);
        assert!(!segments_intersect(a, b, c, d));
    }

    #[test]
    fn segments_touching_at_endpoint_not_considered_crossing() {
        // the visibility graph builds paths by joining obstacle corners, and
        // those corners are shared between adjacent obstacle edges. Rejecting
        // edges that merely touch an endpoint makes a path along an
        // obstacle's boundary unplannable.
        let a = Point2d::new(0.0, 0.0);
        let b = Point2d::new(1.0, 1.0);
        let c = Point2d::new(1.0, 1.0); // same as b
        let d = Point2d::new(2.0, 2.0);
        assert!(!segments_intersect(a, b, c, d));
    }

    #[test]
    fn disjoint_segments_dont_intersect() {
        let a = Point2d::new(0.0, 0.0);
        let b = Point2d::new(1.0, 0.0);
        let c = Point2d::new(2.0, 0.0);
        let d = Point2d::new(3.0, 0.0);
        assert!(!segments_intersect(a, b, c, d));
    }

    #[test]
    fn t_intersection_counts_as_crossing() {
        // One segment's endpoint lies on the interior of the other
        let a = Point2d::new(0.0, 0.0);
        let b = Point2d::new(2.0, 0.0);
        let c = Point2d::new(1.0, 0.0); // midpoint of AB
        let d = Point2d::new(1.0, 1.0);
        assert!(segments_intersect(a, b, c, d));
    }

    #[test]
    fn overlapping_collinear_segments_count_as_crossing() {
        let a = Point2d::new(0.0, 0.0);
        let b = Point2d::new(2.0, 0.0);
        let c = Point2d::new(1.0, 0.0);
        let d = Point2d::new(3.0, 0.0);
        assert!(segments_intersect(a, b, c, d));
    }

    /// an end touches a segment within a nanometre of it, measured as a
    /// distance: the same on a millimetre side as on a ten-metre one, and
    /// only within its box grown by that much
    #[test]
    fn an_end_touches_a_segment_within_a_nanometre_of_any_length() {
        for length in [1e-3, 0.1, 1.0, 10.0] {
            let (a, b) = (Point2d::new(2.0, 3.0), Point2d::new(2.0 + length, 3.0));
            let mid = 2.0 + length / 2.0;
            for (off, touches) in [
                (0.0, true),
                (0.9e-9, true),
                (-0.9e-9, true),
                (1.2e-9, false),
            ] {
                let c = Point2d::new(mid, 3.0 + off);
                let d = Point2d::new(mid, 3.0 + off.signum() * 0.5 + off);
                let d = if off == 0.0 {
                    Point2d::new(mid, 3.5)
                } else {
                    d
                };
                assert_eq!(
                    segments_intersect(a, b, c, d),
                    touches,
                    "a {length} m side, an end {off:e} m off it"
                );
                assert_eq!(segments_intersect(c, d, a, b), touches);
            }
            // past the side's end, along its line
            let beyond = |gap: f64| {
                segments_intersect(
                    a,
                    b,
                    Point2d::new(2.0 + length + gap, 3.0),
                    Point2d::new(2.0 + length + gap + 1.0, 3.0),
                )
            };
            assert!(!beyond(1.2e-9));
            assert!(!beyond(0.5));
        }
    }

    /// segments whose boxes, grown by a nanometre, are apart never meet,
    /// whatever their ends' places against each other's lines: a segment
    /// a metre beyond another, its ends within a nanometre of the other's
    /// line, and seeded segments along nearly one line
    #[test]
    fn segments_whose_boxes_are_apart_never_meet() {
        let (a, b) = (Point2d::new(0.0, 0.0), Point2d::new(1.0, 0.0));
        assert!(!segments_intersect(
            a,
            b,
            Point2d::new(2.0, 0.75e-9),
            Point2d::new(3.0, 1.7e-9)
        ));
        let mut state = 0x51de_5eedu64;
        let mut next = move || {
            state = state
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            (state >> 11) as f64 / (1u64 << 53) as f64
        };
        let mut apart = 0;
        for _ in 0..20_000 {
            let (ux, uy) = (next() - 0.5, next() - 0.5);
            let base = Point2d::new(next() * 16.0, next() * 8.0);
            let at = |t: f64, off: f64| {
                Point2d::new(base.x_m + ux * t - uy * off, base.y_m + uy * t + ux * off)
            };
            let off = |n: f64| (n - 0.5) * 4e-9;
            let (t0, t1, t2, t3) = (next() * 4.0, next() * 4.0, next() * 4.0, next() * 4.0);
            let (a, b) = (at(t0, off(next())), at(t1, off(next())));
            let (c, d) = (at(t2, off(next())), at(t3, off(next())));
            if boxes_apart(a, b, c, d) {
                apart += 1;
                assert!(!segments_intersect(a, b, c, d), "{a:?} {b:?} {c:?} {d:?}");
            }
        }
        assert!(apart > 1_000, "{apart} pairs apart");
    }

    /// past the exact domain, for coordinates that are not finite and where
    /// an expansion would underflow, segments whose boxes meet read as
    /// meeting, never as apart, and segments whose boxes are apart still
    /// read apart: a proper crossing near 1e200 m, whose cross products
    /// overflow, parallel segments 7e199 m apart, whose squared products
    /// overflow to an equal infinity, a NaN end, whose place no box bounds,
    /// and a cross product of coordinates near 1e-200, which underflows
    #[test]
    fn segments_outside_the_exact_domain_read_as_meeting() {
        let p = Point2d::new;
        let l = 1e200;
        assert!(segments_intersect(
            p(0.0, 2.0 * l),
            p(3.0 * l, l),
            p(l, 0.0),
            p(2.0 * l, 3.0 * l)
        ));
        assert!(segments_intersect(
            p(0.0, 0.0),
            p(l, l),
            p(0.0, l),
            p(l, 2.0 * l)
        ));
        assert!(!segments_intersect(
            p(0.0, 0.0),
            p(l, 0.0),
            p(0.0, 2.0 * l),
            p(l, 3.0 * l)
        ));
        assert!(segments_intersect(
            p(0.0, 0.0),
            p(2.0, 2.0),
            p(f64::NAN, 2.0),
            p(2.0, 0.0)
        ));
        // a NaN end, whose place no box bounds, is not boxed apart either
        assert!(segments_intersect(
            p(f64::NAN, 0.0),
            p(2.0, 2.0),
            p(0.0, 1.0),
            p(1.5, 1.0)
        ));
        assert!(segment_crosses_rect(
            p(f64::NAN, 0.0),
            p(2.0, 2.0),
            p(0.0, 1.0),
            p(1.5, 1.2)
        ));
        let line = Line::new(p(0.0, 0.0), p(l, l));
        assert_eq!(line.clear_side(p(0.0, l)), 0);
        assert!(!line.box_on_one_side(p(0.0, l), p(1.0, 2.0 * l)));
        for tiny in [1e-200, 5e-324] {
            let (a, b, c) = (p(0.0, 0.0), p(tiny, 0.0), p(0.0, tiny));
            assert_eq!(exact_side(signed_area(a, b, c), (a, b, c)), None);
            assert_eq!(Line::new(a, b).clear_side(c), 0);
        }
        // at the domain's edge the answers are still exact
        assert!(segments_intersect(
            p(-1e6, -1e6),
            p(1e6, 1e6),
            p(-1e6, 1e6),
            p(1e6, -1e6)
        ));
        assert!(!segments_intersect(
            p(-1e6, 0.0),
            p(1e6, 0.0),
            p(-1e6, 1e-3),
            p(1e6, 1e-3)
        ));
    }

    /// a ring's area sign is the exact shoelace sum's: on rings of a few
    /// vertices on a 2^-20 grid, against the integer sum, and on slivers
    /// whose rounded sum has the wrong sign
    #[test]
    fn a_rings_area_sign_is_the_exact_sums() {
        let mut state = 0x0a2e_a51du64;
        let mut next = move || {
            state = state
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            state >> 11
        };
        let scale = (1u64 << 20) as f64;
        for case in 0..50_000 {
            let n = 3 + (next() % 4) as usize;
            let base = ((next() % (1 << 26)) as i64, (next() % (1 << 26)) as i64);
            let spread = if case % 2 == 0 { 1 << 24 } else { 4 };
            let points: Vec<(i64, i64)> = (0..n)
                .map(|_| {
                    (
                        base.0 + (next() % spread) as i64,
                        base.1 + (next() % spread) as i64,
                    )
                })
                .collect();
            let exact: i128 = (0..n)
                .map(|i| {
                    let (a, b) = (points[i], points[(i + 1) % n]);
                    a.0 as i128 * b.1 as i128 - b.0 as i128 * a.1 as i128
                })
                .sum();
            let ring: Vec<Point2d> = points
                .iter()
                .map(|&(x, y)| Point2d::new(x as f64 / scale, y as f64 / scale))
                .collect();
            assert_eq!(
                ring_area_sign(&ring),
                Some(exact.signum() as i8),
                "case {case}"
            );
        }
        let sliver = [
            Point2d::new(10.8, 11.4),
            Point2d::new(10.800001, 11.4),
            Point2d::new(10.800001, 11.400000005),
            Point2d::new(10.8, 11.400000005),
        ];
        assert_eq!(ring_area_sign(&sliver), Some(1));
        let mut reversed = sliver;
        reversed.reverse();
        assert_eq!(ring_area_sign(&reversed), Some(-1));
        assert_eq!(ring_area_sign(&[Point2d::new(f64::NAN, 0.0); 3]), None);
    }

    /// a rectangle's chord test answers as its four edges and the
    /// containment test do without the box and side tests that pass most
    /// rectangles over, for chords near and along its faces and corners
    #[test]
    fn a_rectangle_answers_as_its_four_edges() {
        let (min, max) = (Point2d::new(1.0, 2.0), Point2d::new(3.5, 2.75));
        let corners = [
            min,
            Point2d::new(max.x_m, min.y_m),
            max,
            Point2d::new(min.x_m, max.y_m),
        ];
        let full = |s: Point2d, e: Point2d| {
            if (0..4).any(|i| segments_intersect(s, e, corners[i], corners[(i + 1) % 4])) {
                return true;
            }
            if point_in_rect(s, min, max) && point_in_rect(e, min, max) {
                let interior = |p: Point2d| {
                    p.x_m > min.x_m && p.x_m < max.x_m && p.y_m > min.y_m && p.y_m < max.y_m
                };
                let mid = Point2d::new((s.x_m + e.x_m) * 0.5, (s.y_m + e.y_m) * 0.5);
                return interior(s) || interior(e) || interior(mid);
            }
            false
        };
        let mut state = 0xface_0ff5u64;
        let mut next = move || {
            state = state
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            (state >> 11) as f64 / (1u64 << 53) as f64
        };
        let mut crossed = 0;
        for case in 0..40_000 {
            let point = |next: &mut dyn FnMut() -> f64| {
                let k = (next() * 4.0) as usize % 4;
                let (p, q) = (corners[k], corners[(k + 1) % 4]);
                let t = [0.0, 1.0, next(), -next(), 1.0 + next()][(next() * 5.0) as usize % 5];
                let off = [0.0, 5e-10, -5e-10, 2e-9, -2e-9, (next() - 0.5) * 2.0]
                    [(next() * 6.0) as usize % 6];
                let (dx, dy) = (q.x_m - p.x_m, q.y_m - p.y_m);
                let length = (dx * dx + dy * dy).sqrt();
                Point2d::new(
                    p.x_m + t * dx - dy / length * off,
                    p.y_m + t * dy + dx / length * off,
                )
            };
            let (s, e) = (point(&mut next), point(&mut next));
            let crosses = segment_crosses_rect(s, e, min, max);
            assert_eq!(crosses, full(s, e), "case {case}: {s:?} -> {e:?}");
            crossed += usize::from(crosses);
        }
        assert!(crossed > 4_000 && crossed < 36_000, "{crossed} crossed");
    }

    /// an outline touches a shape exactly where its signed clearance is
    /// below zero: apart, overlapping by a corner, holding the shape
    /// inside, and crossing it edge to edge with no corner inside
    #[test]
    fn outline_touches_where_its_clearance_is_below_zero() {
        let square = |cx: f64, cy: f64, half: f64| {
            vec![
                Point2d::new(cx - half, cy - half),
                Point2d::new(cx + half, cy - half),
                Point2d::new(cx + half, cy + half),
                Point2d::new(cx - half, cy + half),
            ]
        };
        let shapes = [
            Shape::Rectangle {
                min: Point2d::new(0.0, 0.0),
                max: Point2d::new(1.0, 1.0),
            },
            Shape::Polygon {
                vertices: vec![
                    Point2d::new(0.0, 0.0),
                    Point2d::new(1.0, 0.0),
                    Point2d::new(0.5, 1.0),
                ],
            },
            Shape::Circle {
                center: Point2d::new(0.5, 0.5),
                radius_m: 0.4,
            },
        ];
        let outlines = [
            square(3.0, 3.0, 0.5),
            square(1.3, 1.3, 0.5),
            square(0.5, 0.5, 2.0),
            vec![
                Point2d::new(-0.5, 0.45),
                Point2d::new(1.5, 0.45),
                Point2d::new(1.5, 0.55),
                Point2d::new(-0.5, 0.55),
            ],
        ];
        for shape in &shapes {
            for outline in &outlines {
                assert_eq!(
                    outline_touches(outline, shape),
                    outline_shape_clearance(outline, shape) < 0.0,
                    "{outline:?} against {shape:?}"
                );
            }
        }
    }

    /// whether an outline touches a shape or comes within a limit of it is
    /// the answer of the touch test and the full clearance, though only the
    /// vertices and edges near the outline are measured: seeded convex
    /// outlines against rectangles, circles and 40-sided polygons, apart by
    /// about the limit, overlapping, holding the shape and held inside it
    #[test]
    fn outline_nears_where_its_clearance_is_below_the_limit() {
        use crate::portable_math::PortableMath;
        let mut state = 0x9e37_79b9_7f4a_7c15u64;
        let mut uniform = |lo: f64, hi: f64| {
            state = state
                .wrapping_mul(6_364_136_223_846_793_005)
                .wrapping_add(1_442_695_040_888_963_407);
            lo + (hi - lo) * ((state >> 11) as f64 / (1u64 << 53) as f64)
        };
        let mut near = 0;
        for case in 0..4000 {
            let sides = 3 + case % 10;
            let center = Point2d::new(uniform(-1.2, 1.2), uniform(-1.2, 1.2));
            let size = if case % 7 == 0 { 2.0 } else { 0.4 };
            let points: Vec<Point2d> = (0..sides)
                .map(|k| {
                    let angle =
                        std::f64::consts::TAU * (k as f64 + uniform(0.0, 0.8)) / sides as f64;
                    let r = size * uniform(0.5, 1.0);
                    Point2d::new(
                        center.x_m + r * angle.cos_p(),
                        center.y_m + r * angle.sin_p(),
                    )
                })
                .collect();
            let outline = crate::field::convex_hull(points);
            let shape = match case % 3 {
                0 => Shape::Rectangle {
                    min: Point2d::new(-uniform(0.05, 0.6), -uniform(0.05, 0.6)),
                    max: Point2d::new(uniform(0.05, 0.6), uniform(0.05, 0.6)),
                },
                1 => Shape::Circle {
                    center: Point2d::new(0.0, 0.0),
                    radius_m: uniform(0.05, 0.6),
                },
                _ => Shape::Polygon {
                    vertices: (0..40)
                        .map(|k| {
                            let angle = std::f64::consts::TAU * k as f64 / 40.0;
                            let r = uniform(0.2, 0.6);
                            Point2d::new(r * angle.cos_p(), r * angle.sin_p())
                        })
                        .collect(),
                },
            };
            let limit = match case % 4 {
                0 => 0.0,
                1 => uniform(1e-6, 1e-3),
                _ => uniform(1e-3, 0.3),
            };
            let bounds = crate::field::shape_aabb(&shape);
            let full = outline_touches_within(&outline, &shape, bounds)
                || (limit > 0.0 && outline_shape_clearance(&outline, &shape) < limit);
            assert_eq!(
                outline_nears_within(&outline, &shape, bounds, limit),
                full,
                "case {case}: {outline:?} against {shape:?} within {limit}"
            );
            near += usize::from(full);
        }
        assert!((1000..3000).contains(&near), "{near} of 4000 near");
    }

    // segment_crosses_shape (rectangle)

    #[test]
    fn segment_missing_rect_is_clear() {
        let shape = Shape::Rectangle {
            min: Point2d::new(2.0, 2.0),
            max: Point2d::new(3.0, 3.0),
        };
        // Goes under the rect
        assert!(!segment_crosses_shape(
            Point2d::new(0.0, 0.0),
            Point2d::new(5.0, 0.0),
            &shape
        ));
    }

    #[test]
    fn segment_passing_through_rect_is_blocked() {
        let shape = Shape::Rectangle {
            min: Point2d::new(2.0, 2.0),
            max: Point2d::new(3.0, 3.0),
        };
        assert!(segment_crosses_shape(
            Point2d::new(0.0, 2.5),
            Point2d::new(5.0, 2.5),
            &shape
        ));
    }

    #[test]
    fn segment_fully_inside_rect_is_blocked() {
        let shape = Shape::Rectangle {
            min: Point2d::new(0.0, 0.0),
            max: Point2d::new(5.0, 5.0),
        };
        assert!(segment_crosses_shape(
            Point2d::new(1.0, 1.0),
            Point2d::new(2.0, 2.0),
            &shape
        ));
    }

    #[test]
    fn segment_touching_rect_corner_not_blocked() {
        // this is the visibility-graph use case: edge ends exactly at a
        // rectangle corner. Must not block.
        let shape = Shape::Rectangle {
            min: Point2d::new(2.0, 2.0),
            max: Point2d::new(3.0, 3.0),
        };
        assert!(!segment_crosses_shape(
            Point2d::new(0.0, 0.0),
            Point2d::new(2.0, 2.0),
            &shape
        ));
    }

    // segment_crosses_shape (circle)

    #[test]
    fn segment_missing_circle_is_clear() {
        let shape = Shape::Circle {
            center: Point2d::new(5.0, 5.0),
            radius_m: 1.0,
        };
        assert!(!segment_crosses_shape(
            Point2d::new(0.0, 0.0),
            Point2d::new(0.0, 10.0),
            &shape
        ));
    }

    #[test]
    fn segment_piercing_circle_is_blocked() {
        let shape = Shape::Circle {
            center: Point2d::new(5.0, 5.0),
            radius_m: 1.0,
        };
        assert!(segment_crosses_shape(
            Point2d::new(0.0, 5.0),
            Point2d::new(10.0, 5.0),
            &shape
        ));
    }

    #[test]
    fn segment_tangent_to_circle_not_blocked() {
        // a line tangent to the circle touches at exactly one point, which
        // counts as clear, matching the rectangle-corner rule.
        let shape = Shape::Circle {
            center: Point2d::new(5.0, 5.0),
            radius_m: 1.0,
        };
        // Horizontal line at y=4 (exactly radius away)
        assert!(!segment_crosses_shape(
            Point2d::new(0.0, 4.0),
            Point2d::new(10.0, 4.0),
            &shape
        ));
    }

    #[test]
    fn a_chord_along_a_rectangle_face_hugs_it_like_the_same_polygon() {
        let rect = Shape::Rectangle {
            min: Point2d::new(4.0, 4.0),
            max: Point2d::new(6.0, 6.0),
        };
        let corners = [
            Point2d::new(4.0, 4.0),
            Point2d::new(6.0, 4.0),
            Point2d::new(6.0, 6.0),
            Point2d::new(4.0, 6.0),
        ];
        let square = Shape::Polygon {
            vertices: corners.to_vec(),
        };
        for i in 0..4 {
            let (a, b) = (corners[i], corners[(i + 1) % 4]);
            assert!(!segment_crosses_shape(a, b, &rect), "rectangle face {i}");
            assert!(!segment_crosses_shape(a, b, &square), "polygon face {i}");
        }
        // through the interior: corner to corner, corner to an interior
        // point, and face to face.
        assert!(segment_crosses_shape(corners[0], corners[2], &rect));
        assert!(segment_crosses_shape(
            corners[0],
            Point2d::new(5.0, 5.0),
            &rect
        ));
        assert!(segment_crosses_shape(
            Point2d::new(4.0, 4.5),
            Point2d::new(6.0, 5.5),
            &rect
        ));
    }

    #[test]
    fn seeded_predicates_hold_their_invariants() {
        use std::f64::consts::{PI, TAU};
        struct Lcg(u64);
        impl Lcg {
            fn next(&mut self) -> f64 {
                self.0 = self.0.wrapping_mul(6364136223846793005).wrapping_add(1);
                (self.0 >> 11) as f64 / (1u64 << 53) as f64
            }
            fn point(&mut self) -> Point2d {
                Point2d::new(self.next() * 10.0, self.next() * 10.0)
            }
        }
        let mut rng = Lcg(0x9e37_79b9_7f4a_7c15);
        for _ in 0..3000 {
            let (a, b, c, d) = (rng.point(), rng.point(), rng.point(), rng.point());
            let crossing = segments_intersect(a, b, c, d);
            assert_eq!(crossing, segments_intersect(b, a, c, d));
            assert_eq!(crossing, segments_intersect(a, b, d, c));
            assert_eq!(crossing, segments_intersect(c, d, a, b));
            let p = rng.point();
            let to_segment = distance_point_to_segment(p, a, b);
            assert!(to_segment >= 0.0);
            assert!(to_segment <= distance(p, a).min(distance(p, b)) + 1e-12);
        }
        // a corner of 60 degrees or more inflates to a node one radius off
        // both edge lines, on the far side of the corner from the wedge.
        let line_distance = |p: Point2d, a: Point2d, b: Point2d| {
            ((b.x_m - a.x_m) * (p.y_m - a.y_m) - (b.y_m - a.y_m) * (p.x_m - a.x_m)).abs()
                / distance(a, b)
        };
        for _ in 0..3000 {
            let corner = rng.point();
            let toward_prev = rng.next() * TAU;
            let opening = PI / 3.0 + rng.next() * (2.0 * PI / 3.0 - 0.01);
            let toward_next = toward_prev + opening;
            let (prev_len, next_len) = (0.5 + rng.next() * 3.0, 0.5 + rng.next() * 3.0);
            let prev = Point2d::new(
                corner.x_m + toward_prev.cos() * prev_len,
                corner.y_m + toward_prev.sin() * prev_len,
            );
            let next = Point2d::new(
                corner.x_m + toward_next.cos() * next_len,
                corner.y_m + toward_next.sin() * next_len,
            );
            let radius = 0.05 + rng.next() * 0.5;
            let node = inflate_corner(prev, corner, next, radius);
            for edge in [prev, next] {
                assert!(
                    (line_distance(node, corner, edge) - radius).abs() < 1e-9,
                    "opening {opening} rad, radius {radius}: node {node:?} sits {} off an edge",
                    line_distance(node, corner, edge)
                );
            }
            let bisector = toward_prev + opening / 2.0;
            let inward = (bisector.cos(), bisector.sin());
            assert!((node.x_m - corner.x_m) * inward.0 + (node.y_m - corner.y_m) * inward.1 < 0.0);
        }
        // ray casting agrees with the half-plane test on a convex ring, away
        // from the boundary.
        for _ in 0..3000 {
            let center = rng.point();
            let r = 0.5 + rng.next() * 3.0;
            let turn = rng.next() * TAU;
            let ring: Vec<Point2d> = (0..8)
                .map(|i| {
                    let a = turn + TAU * i as f64 / 8.0;
                    Point2d::new(center.x_m + r * a.cos(), center.y_m + r * a.sin())
                })
                .collect();
            let p = rng.point();
            let sides: Vec<f64> = (0..8)
                .map(|i| {
                    let (a, b) = (ring[i], ring[(i + 1) % 8]);
                    (b.x_m - a.x_m) * (p.y_m - a.y_m) - (b.y_m - a.y_m) * (p.x_m - a.x_m)
                })
                .collect();
            if sides.iter().any(|s| s.abs() < 1e-9 * r) {
                continue;
            }
            assert_eq!(point_in_polygon(p, &ring), sides.iter().all(|&s| s > 0.0));
        }
    }

    // segment_crosses_shape (polygon)

    #[test]
    fn segment_clear_of_polygon() {
        let shape = Shape::Polygon {
            vertices: vec![
                Point2d::new(2.0, 2.0),
                Point2d::new(4.0, 2.0),
                Point2d::new(3.0, 4.0),
            ],
        };
        assert!(!segment_crosses_shape(
            Point2d::new(0.0, 0.0),
            Point2d::new(5.0, 0.0),
            &shape
        ));
    }

    #[test]
    fn segment_piercing_polygon_is_blocked() {
        let shape = Shape::Polygon {
            vertices: vec![
                Point2d::new(2.0, 2.0),
                Point2d::new(4.0, 2.0),
                Point2d::new(3.0, 4.0),
            ],
        };
        assert!(segment_crosses_shape(
            Point2d::new(0.0, 3.0),
            Point2d::new(6.0, 3.0),
            &shape
        ));
    }

    #[test]
    fn polygon_diagonal_between_vertices_is_blocked() {
        // a segment joining two vertices of the same polygon shares an
        // endpoint with every edge it meets (segments_intersect's
        // shared-endpoint early-return), and the boundary-asymmetric
        // point-in-polygon test can miss both endpoints, so without the
        // midpoint check a quad obstacle's diagonal reads as clear at zero
        // inflation.
        let square = Shape::Polygon {
            vertices: vec![
                Point2d::new(0.0, 0.0),
                Point2d::new(1.0, 0.0),
                Point2d::new(1.0, 1.0),
                Point2d::new(0.0, 1.0),
            ],
        };
        assert!(segment_crosses_shape(
            Point2d::new(0.0, 0.0),
            Point2d::new(1.0, 1.0),
            &square
        ));
        // the other diagonal too.
        assert!(segment_crosses_shape(
            Point2d::new(1.0, 0.0),
            Point2d::new(0.0, 1.0),
            &square
        ));
        // edge-hugging segments, two adjacent corners joined along a face,
        // must stay clear on every face: a bare midpoint test blocks the
        // left/bottom faces through the ray-cast boundary asymmetry, making
        // zero-inflation routing orientation-dependent.
        for (a, b) in [
            (Point2d::new(0.0, 0.0), Point2d::new(1.0, 0.0)), // bottom
            (Point2d::new(1.0, 0.0), Point2d::new(1.0, 1.0)), // right
            (Point2d::new(1.0, 1.0), Point2d::new(0.0, 1.0)), // top
            (Point2d::new(0.0, 1.0), Point2d::new(0.0, 0.0)), // left
        ] {
            assert!(
                !segment_crosses_shape(a, b, &square),
                "edge-hugging segment {a:?} -> {b:?} must not be blocked"
            );
        }
        // a segment between two vertices that stays outside (concave notch)
        // must remain clear: L-shape, chord across the notch corner region.
        let ell = Shape::Polygon {
            vertices: vec![
                Point2d::new(0.0, 0.0),
                Point2d::new(2.0, 0.0),
                Point2d::new(2.0, 1.0),
                Point2d::new(1.0, 1.0),
                Point2d::new(1.0, 2.0),
                Point2d::new(0.0, 2.0),
            ],
        };
        assert!(!segment_crosses_shape(
            Point2d::new(2.0, 1.5),
            Point2d::new(1.5, 2.0),
            &ell
        ));
    }

    #[test]
    fn point_in_degenerate_polygon_is_false_not_a_panic() {
        // Fewer than 3 vertices has no interior; must not underflow `n - 1`.
        for verts in [vec![], vec![Point2d::new(1.0, 1.0)]] {
            let shape = Shape::Polygon { vertices: verts };
            assert!(!point_in_shape(Point2d::new(1.0, 1.0), &shape));
        }
    }

    // distance primitives

    #[test]
    fn distance_basic() {
        let a = Point2d::new(0.0, 0.0);
        let b = Point2d::new(3.0, 4.0);
        assert_relative_eq!(distance(a, b), 5.0);
    }

    #[test]
    fn distance_squared_skips_sqrt() {
        let a = Point2d::new(0.0, 0.0);
        let b = Point2d::new(3.0, 4.0);
        assert_relative_eq!(distance_squared(a, b), 25.0);
    }

    #[test]
    fn point_to_segment_perpendicular() {
        // segment along x-axis from (0,0) to (4,0); point at (2, 3).
        // Perpendicular distance = 3.
        let dist = distance_point_to_segment(
            Point2d::new(2.0, 3.0),
            Point2d::new(0.0, 0.0),
            Point2d::new(4.0, 0.0),
        );
        assert_relative_eq!(dist, 3.0);
    }

    #[test]
    fn point_to_segment_beyond_end_clamps() {
        // Point (6, 0) projects beyond the segment's end; distance should
        // be from the end, not from the infinite line.
        let dist = distance_point_to_segment(
            Point2d::new(6.0, 0.0),
            Point2d::new(0.0, 0.0),
            Point2d::new(4.0, 0.0),
        );
        assert_relative_eq!(dist, 2.0);
    }

    #[test]
    fn point_to_segment_at_endpoint() {
        let dist = distance_point_to_segment(
            Point2d::new(0.0, 0.0),
            Point2d::new(0.0, 0.0),
            Point2d::new(4.0, 0.0),
        );
        assert_relative_eq!(dist, 0.0);
    }

    #[test]
    fn point_to_degenerate_segment_is_point_distance() {
        // start == end
        let dist = distance_point_to_segment(
            Point2d::new(3.0, 4.0),
            Point2d::new(0.0, 0.0),
            Point2d::new(0.0, 0.0),
        );
        assert_relative_eq!(dist, 5.0);
    }

    // corner inflation

    #[test]
    fn inflate_right_angle_corner() {
        // A 90 degree corner at origin, polygon going prev=(0,1) -> corner=(0,0) -> next=(1,0).
        //
        // in a CCW polygon the obstacle interior is to the left of each directed
        // edge. Going downward (prev->corner) puts the interior to the east (+x).
        // Going rightward (corner->next) puts the interior to the north (+y).
        // so the interior is northeast, and the outward direction is southwest.
        //
        // the function computes unit-vectors from the corner to each neighbor:
        //   a = (0,+1), b = (+1,0) -> bisector_sum = (+1,+1)/sqrt(2) (points northeast)
        // Inverting gives southwest = (-1,-1)/sqrt(2).
        //
        // Correction factor at 90 degrees = 1/sin(45 degrees) = sqrt(2), so the final offset is
        //   (-1/sqrt(2)) * 1.0 * sqrt(2) = -1.0 in each axis -> inflated = (-1, -1).
        let inflated = inflate_corner(
            Point2d::new(0.0, 1.0),
            Point2d::new(0.0, 0.0),
            Point2d::new(1.0, 0.0),
            1.0,
        );
        assert_relative_eq!(inflated.x_m, -1.0, epsilon = 1e-9);
        assert_relative_eq!(inflated.y_m, -1.0, epsilon = 1e-9);
    }

    #[test]
    fn inflate_preserves_direction_outward() {
        // same CCW-polygon corner as above, smaller radius.
        // Inflation must move the point into the negative quadrant (southwest),
        // away from the obstacle interior (northeast).
        let inflated = inflate_corner(
            Point2d::new(0.0, 1.0),
            Point2d::new(0.0, 0.0),
            Point2d::new(1.0, 0.0),
            0.5,
        );
        assert!(
            inflated.x_m < 0.0,
            "x should be negative (southwest), got {}",
            inflated.x_m
        );
        assert!(
            inflated.y_m < 0.0,
            "y should be negative (southwest), got {}",
            inflated.y_m
        );
    }

    #[test]
    fn inflate_flat_angle_uses_perpendicular_fallback() {
        // 180 degree corner (edges exactly opposite). Inflation should move the
        // point perpendicular to the line.
        let inflated = inflate_corner(
            Point2d::new(-1.0, 0.0),
            Point2d::new(0.0, 0.0),
            Point2d::new(1.0, 0.0),
            0.5,
        );
        // should be offset in Y direction only, magnitude 0.5
        assert!(inflated.x_m.abs() < 1e-9);
        assert_relative_eq!(inflated.y_m.abs(), 0.5, epsilon = 1e-9);
    }

    #[test]
    fn an_acute_convex_corner_adds_two_bevel_nodes_a_radius_off_its_edges() {
        // the tip of a wedge wound counter-clockwise: (3, w) -> tip -> (3, -w).
        let r = 0.45;
        let tip = Point2d::new(0.0, 0.0);
        let line_distance = |p: Point2d, a: Point2d, b: Point2d| {
            ((b.x_m - a.x_m) * (p.y_m - a.y_m) - (b.y_m - a.y_m) * (p.x_m - a.x_m)).abs()
                / distance(a, b)
        };
        for degrees in [5.0f64, 10.0, 20.0, 40.0, 59.0, 60.0, 61.0, 90.0] {
            let w = 3.0 * (degrees.to_radians() / 2.0).tan();
            let (prev, next) = (Point2d::new(3.0, w), Point2d::new(3.0, -w));
            let mut nodes = Vec::new();
            corner_nodes(prev, tip, next, r, &mut nodes);
            assert_eq!(nodes[0], inflate_corner(prev, tip, next, r), "{degrees}");
            if degrees >= 60.0 {
                assert_eq!(nodes.len(), 1, "{degrees}");
                continue;
            }
            // each bevel on one edge's offset line, outside the wedge, and the
            // chord between them tangent to the radius about the tip.
            assert_eq!(nodes.len(), 3, "{degrees}");
            let bevels = [nodes[1], nodes[2]];
            assert_relative_eq!(line_distance(bevels[0], tip, prev), r, epsilon = 1e-9);
            assert_relative_eq!(line_distance(bevels[1], tip, next), r, epsilon = 1e-9);
            for node in &bevels {
                assert!(node.x_m < 0.0 && distance(*node, tip) > r);
            }
            assert_relative_eq!(
                distance_point_to_segment(tip, bevels[0], bevels[1]),
                r,
                epsilon = 1e-9
            );
        }
    }

    /// arc nodes circumscribe the radius about the corner: the first on the
    /// `prev` edge's offset line, the last on the `next` edge's, every chord
    /// between neighbors tangent to the circle, and the pieces even, at the
    /// angles a sine and cosine would put them.
    #[test]
    fn arc_nodes_circumscribe_the_radius_from_one_offset_line_to_the_other() {
        let r = 0.622;
        let corner = Point2d::new(2.0, 1.0);
        let line_distance = |p: Point2d, a: Point2d, b: Point2d| {
            ((b.x_m - a.x_m) * (p.y_m - a.y_m) - (b.y_m - a.y_m) * (p.x_m - a.x_m)).abs()
                / distance(a, b)
        };
        for interior in [3.0f64, 30.0, 59.0, 61.0, 90.0, 119.0, 121.0, 150.0, 177.0] {
            // interior on the left of prev -> corner -> next, turned off the axes.
            let spin = 0.3f64;
            let half = interior.to_radians() / 2.0;
            let at = |angle: f64| {
                Point2d::new(
                    corner.x_m + 2.0 * angle.cos(),
                    corner.y_m + 2.0 * angle.sin(),
                )
            };
            let (prev, next) = (at(spin + half), at(spin - half));
            let exterior = std::f64::consts::PI - interior.to_radians();
            let pieces = corner_arc_pieces(prev, corner, next);
            assert!(exterior / pieces as f64 <= 30f64.to_radians() + 1e-12);
            assert!(pieces == 2 || exterior / pieces as f64 > 15f64.to_radians());
            for pieces in [1, 2, 4, 8] {
                let mut nodes = Vec::new();
                corner_arc_nodes(prev, corner, next, r, pieces, &mut nodes);
                assert_eq!(nodes.len(), pieces);
                assert_relative_eq!(line_distance(nodes[0], corner, prev), r, epsilon = 1e-9);
                assert_relative_eq!(
                    line_distance(nodes[pieces - 1], corner, next),
                    r,
                    epsilon = 1e-9
                );
                for pair in nodes.windows(2) {
                    assert_relative_eq!(
                        distance_point_to_segment(corner, pair[0], pair[1]),
                        r,
                        epsilon = 1e-9
                    );
                }
                // the same nodes a sine and cosine place, to rounding.
                let step = exterior / pieces as f64;
                let first = spin + std::f64::consts::FRAC_PI_2 + half;
                for (j, node) in nodes.iter().enumerate() {
                    let angle = first + (j as f64 + 0.5) * step;
                    let reach = r / (step / 2.0).cos();
                    assert_relative_eq!(node.x_m, corner.x_m + reach * angle.cos(), epsilon = 1e-9);
                    assert_relative_eq!(node.y_m, corner.y_m + reach * angle.sin(), epsilon = 1e-9);
                }
            }
        }
    }

    /// the polygon crossing and boundary tests pass over edges by their
    /// sides and boxes; each answers as testing every edge does, on grid
    /// polygons (exact collinear runs), on jittered ones, and for segments
    /// that share corners, run along faces or their lines, sit 1e-10 m off
    /// them, or carry a NaN.
    #[test]
    fn polygon_crossing_and_boundary_answer_as_every_edge_tested() {
        fn crosses_every_edge(start: Point2d, end: Point2d, vertices: &[Point2d]) -> bool {
            let n = vertices.len();
            if (0..n).any(|i| segments_intersect(start, end, vertices[i], vertices[(i + 1) % n])) {
                return true;
            }
            if point_in_polygon(start, vertices) && point_in_polygon(end, vertices) {
                return true;
            }
            let mid = Point2d::new((start.x_m + end.x_m) * 0.5, (start.y_m + end.y_m) * 0.5);
            point_in_polygon(mid, vertices) && !on_boundary_every_edge(mid, vertices)
        }
        fn on_boundary_every_edge(p: Point2d, vertices: &[Point2d]) -> bool {
            let n = vertices.len();
            (0..n).any(|i| distance_point_to_segment(p, vertices[i], vertices[(i + 1) % n]) < 1e-9)
        }
        struct Lcg(u64);
        impl Lcg {
            fn next(&mut self) -> f64 {
                self.0 = self.0.wrapping_mul(6364136223846793005).wrapping_add(1);
                (self.0 >> 11) as f64 / (1u64 << 53) as f64
            }
            fn below(&mut self, n: usize) -> usize {
                (self.next() * n as f64) as usize % n
            }
        }
        let mut rng = Lcg(0x5851_f42d_4c95_7f2d);
        let (mut cases, mut crossings, mut on_faces) = (0, 0, 0);
        for round in 0..1500 {
            let grid = round % 2 == 0;
            let n = 3 + rng.below(30);
            let center = Point2d::new(2.0 + rng.next() * 6.0, 2.0 + rng.next() * 6.0);
            let mut vertices: Vec<Point2d> = (0..n)
                .map(|k| {
                    let angle = std::f64::consts::TAU * (k as f64 + 0.8 * rng.next()) / n as f64;
                    let radius = 0.5 + rng.next() * 2.5;
                    let p = Point2d::new(
                        center.x_m + radius * angle.cos(),
                        center.y_m + radius * angle.sin(),
                    );
                    if grid {
                        Point2d::new((p.x_m * 4.0).round() / 4.0, (p.y_m * 4.0).round() / 4.0)
                    } else {
                        p
                    }
                })
                .collect();
            vertices.dedup();
            if vertices.len() < 3 {
                continue;
            }
            let m = vertices.len();
            let pick = |rng: &mut Lcg| -> Point2d {
                let k = rng.below(m);
                let (a, b) = (vertices[k], vertices[(k + 1) % m]);
                let t = [0.0, 0.25, 0.5, 1.0, -0.5, 1.5, rng.next()][rng.below(7)];
                let on_line =
                    Point2d::new(a.x_m + t * (b.x_m - a.x_m), a.y_m + t * (b.y_m - a.y_m));
                match rng.below(8) {
                    0 => a,
                    1 | 2 => on_line,
                    3 => Point2d::new(on_line.x_m, on_line.y_m + 1e-10),
                    4 => Point2d::new(on_line.x_m + 1e-12, on_line.y_m - 1e-12),
                    5 => Point2d::new(f64::NAN, on_line.y_m),
                    _ => Point2d::new(rng.next() * 10.0, rng.next() * 10.0),
                }
            };
            for _ in 0..40 {
                let (start, end) = (pick(&mut rng), pick(&mut rng));
                let expected = crosses_every_edge(start, end, &vertices);
                assert_eq!(
                    segment_crosses_polygon(start, end, &vertices),
                    expected,
                    "{start:?} -> {end:?} over {vertices:?}"
                );
                crossings += usize::from(expected);
                let on_face = on_boundary_every_edge(start, &vertices);
                assert_eq!(
                    point_on_polygon_boundary(start, &vertices),
                    on_face,
                    "{start:?} on {vertices:?}"
                );
                on_faces += usize::from(on_face);
                cases += 1;
            }
        }
        assert!(cases > 50_000 && crossings > cases / 5 && on_faces > cases / 10);
    }

    /// a dense polygon's crossing, containment and boundary tests go through
    /// its edge index ([`PolygonIndex`]); each answers as the edge-by-edge
    /// test does, on traced and gridded outlines of 16 to 300 corners, for
    /// segments of every length down to none that start and end on corners,
    /// faces and their lines, 1e-10 m off them, or anywhere
    #[test]
    fn an_indexed_polygon_answers_as_every_edge_tested() {
        fn contains_every_edge(p: Point2d, v: &[Point2d]) -> bool {
            let n = v.len();
            let mut inside = false;
            let mut j = n - 1;
            for i in 0..n {
                let (vi, vj) = (v[i], v[j]);
                if (vi.y_m > p.y_m) != (vj.y_m > p.y_m) {
                    let x_cross = vj.x_m + (p.y_m - vj.y_m) * (vi.x_m - vj.x_m) / (vi.y_m - vj.y_m);
                    if p.x_m < x_cross {
                        inside = !inside;
                    }
                }
                j = i;
            }
            inside
        }
        fn on_boundary_every_edge(p: Point2d, v: &[Point2d]) -> bool {
            let n = v.len();
            (0..n).any(|i| distance_point_to_segment(p, v[i], v[(i + 1) % n]) < 1e-9)
        }
        fn crosses_every_edge(start: Point2d, end: Point2d, v: &[Point2d]) -> bool {
            let n = v.len();
            if (0..n).any(|i| segments_intersect(start, end, v[i], v[(i + 1) % n])) {
                return true;
            }
            if contains_every_edge(start, v) && contains_every_edge(end, v) {
                return true;
            }
            let mid = Point2d::new((start.x_m + end.x_m) * 0.5, (start.y_m + end.y_m) * 0.5);
            contains_every_edge(mid, v) && !on_boundary_every_edge(mid, v)
        }
        struct Lcg(u64);
        impl Lcg {
            fn next(&mut self) -> f64 {
                self.0 = self.0.wrapping_mul(6364136223846793005).wrapping_add(1);
                (self.0 >> 11) as f64 / (1u64 << 53) as f64
            }
            fn below(&mut self, n: usize) -> usize {
                (self.next() * n as f64) as usize % n
            }
        }
        let mut rng = Lcg(0x1d3a_7c55_9e01_b2f3);
        let (mut cases, mut crossings, mut inside, mut on_faces) = (0, 0, 0, 0);
        for round in 0..300 {
            let n = 16 + rng.below(285);
            let center = Point2d::new(3.0 + rng.next() * 6.0, 3.0 + rng.next() * 6.0);
            // a U traced with jitter or, turned, along straight sides; a
            // star; or a gridded ring
            let vertices: Vec<Point2d> = match round % 4 {
                0 | 3 => {
                    let corners = [
                        (0.0, 0.0),
                        (2.2, 0.0),
                        (2.2, 2.5),
                        (1.7, 2.5),
                        (1.7, 0.5),
                        (0.5, 0.5),
                        (0.5, 2.5),
                        (0.0, 2.5),
                    ];
                    let per = n / corners.len() + 1;
                    (0..corners.len())
                        .flat_map(|i| {
                            let (a, b) = (corners[i], corners[(i + 1) % corners.len()]);
                            (0..per)
                                .map(|j| {
                                    let t = j as f64 / per as f64;
                                    let off = if j == 0 || round % 4 == 3 {
                                        0.0
                                    } else {
                                        (rng.next() - 0.5) * 2e-4
                                    };
                                    let x = a.0 + (b.0 - a.0) * t + off;
                                    let y = a.1 + (b.1 - a.1) * t - off;
                                    let (c, s) = if round % 4 == 3 {
                                        (0.8, 0.6)
                                    } else {
                                        (1.0, 0.0)
                                    };
                                    Point2d::new(
                                        center.x_m + c * x - s * y,
                                        center.y_m + s * x + c * y,
                                    )
                                })
                                .collect::<Vec<_>>()
                        })
                        .collect()
                }
                1 => (0..n)
                    .map(|k| {
                        let angle =
                            std::f64::consts::TAU * (k as f64 + 0.5 * rng.next()) / n as f64;
                        let radius = if k % 2 == 0 { 2.5 } else { 0.6 + rng.next() };
                        Point2d::new(
                            center.x_m + radius * angle.cos(),
                            center.y_m + radius * angle.sin(),
                        )
                    })
                    .collect(),
                _ => {
                    let mut ring: Vec<Point2d> = (0..n)
                        .map(|k| {
                            let angle = std::f64::consts::TAU * k as f64 / n as f64;
                            let radius = 1.0 + 1.5 * rng.next();
                            Point2d::new(
                                ((center.x_m + radius * angle.cos()) * 8.0).round() / 8.0,
                                ((center.y_m + radius * angle.sin()) * 8.0).round() / 8.0,
                            )
                        })
                        .collect();
                    ring.dedup();
                    ring
                }
            };
            if vertices.len() < INDEXED_VERTICES {
                continue;
            }
            assert!(polygon_index(&vertices).is_some());
            let m = vertices.len();
            let pick = |rng: &mut Lcg| -> Point2d {
                let k = rng.below(m);
                let (a, b) = (vertices[k], vertices[(k + 1) % m]);
                let t = [0.0, 0.25, 0.5, 1.0, -0.5, 1.5, -3.0, rng.next()][rng.below(8)];
                let on_line =
                    Point2d::new(a.x_m + t * (b.x_m - a.x_m), a.y_m + t * (b.y_m - a.y_m));
                match rng.below(9) {
                    0 => a,
                    1 | 2 => on_line,
                    3 => Point2d::new(on_line.x_m, on_line.y_m + 1e-10),
                    4 => Point2d::new(on_line.x_m + 1e-12, on_line.y_m - 1e-12),
                    5 => Point2d::new(f64::NAN, on_line.y_m),
                    6 => Point2d::new(a.x_m + rng.next() * 0.3, a.y_m - rng.next() * 0.3),
                    _ => Point2d::new(rng.next() * 15.0, rng.next() * 15.0),
                }
            };
            // a point within rounding of a face, and a segment from it nearly
            // along the face: the crossing test reads such a point as touching
            // the face, and the face's corners stand on one side of the segment
            let along = |rng: &mut Lcg| -> (Point2d, Point2d) {
                let k = rng.below(m);
                let (a, b) = (vertices[k], vertices[(k + 1) % m]);
                let (dx, dy) = (b.x_m - a.x_m, b.y_m - a.y_m);
                let length = (dx * dx + dy * dy).sqrt();
                let (ux, uy) = (dx / length, dy / length);
                let t = rng.next();
                let off = [0.0, 1e-11, -1e-11, 3e-10, -3e-10, 2e-9][rng.below(6)];
                let start = Point2d::new(a.x_m + t * dx - uy * off, a.y_m + t * dy + ux * off);
                let tilt = [1e-9, -1e-8, 1e-7, -1e-6, 1e-5, -1e-4][rng.below(6)];
                let reach = [0.05, 0.3, 1.0, -0.3, -1.0, -3.0][rng.below(6)];
                let end = Point2d::new(
                    start.x_m + reach * (ux - tilt * uy),
                    start.y_m + reach * (uy + tilt * ux),
                );
                (start, end)
            };
            for _ in 0..60 {
                let (start, end) = match rng.below(6) {
                    0 => along(&mut rng),
                    1 => {
                        let start = pick(&mut rng);
                        (start, start)
                    }
                    _ => (pick(&mut rng), pick(&mut rng)),
                };
                let expected = crosses_every_edge(start, end, &vertices);
                assert_eq!(
                    segment_crosses_polygon(start, end, &vertices),
                    expected,
                    "{start:?} -> {end:?} over {vertices:?}"
                );
                let shape = Shape::Polygon {
                    vertices: vertices.clone(),
                };
                let leaving = expected
                    && (!(on_boundary_every_edge(start, &vertices)
                        || on_boundary_every_edge(end, &vertices))
                        || segment_enters_shape(start, end, &shape));
                assert_eq!(
                    segment_crosses_shape_leaving_boundary(start, end, &shape),
                    leaving,
                    "{start:?} -> {end:?} leaving {vertices:?}"
                );
                let contained = contains_every_edge(start, &vertices);
                assert_eq!(point_in_shape(start, &shape), contained);
                assert_eq!(
                    point_strictly_inside(start, &shape),
                    contained && !on_boundary_every_edge(start, &vertices)
                );
                let on_face = on_boundary_every_edge(start, &vertices);
                assert_eq!(point_on_polygon_boundary(start, &vertices), on_face);
                crossings += usize::from(expected);
                inside += usize::from(contained);
                on_faces += usize::from(on_face);
                cases += 1;
            }
        }
        assert!(
            cases > 10_000 && crossings > cases / 5 && inside > cases / 20 && on_faces > cases / 10,
            "{cases} cases, {crossings} crossings, {inside} inside, {on_faces} on faces"
        );
    }
}
