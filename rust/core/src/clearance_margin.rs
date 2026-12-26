//! Preferred space beyond the physical collision envelope.

use crate::field::{Point2d, RobotFootprint, Shape};
use crate::portable_math::PortableMath;
use crate::replanner::ReplannerConfig;
use crate::visibility_graph::{SweepCtx, SweepHeading};

/// Five centimeters of tracking error plus approximately five centimeters
/// of field placement tolerance. Physical collision checks remain active at zero margin.
pub const DEFAULT_MARGIN_M: f64 = 0.10;

fn extents(config: &ReplannerConfig) -> ([f64; 2], [f64; 2]) {
    if config.robot_footprint.is_none() {
        return ([-config.robot_radius_m; 2], [config.robot_radius_m; 2]);
    }
    let sweep = SweepHeading::for_leg(config.follower_kind, &config.heading);
    if let SweepHeading::Hold(angle) = sweep {
        let (s, c) = angle.sin_cos_p();
        let (mut lo, mut hi) = ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]);
        for p in config
            .robot_footprint
            .as_ref()
            .unwrap()
            .effective_vertices()
        {
            for (axis, v) in [p.x_m * c - p.y_m * s, p.x_m * s + p.y_m * c]
                .into_iter()
                .enumerate()
            {
                lo[axis] = lo[axis].min(v);
                hi[axis] = hi[axis].max(v);
            }
        }
        return (lo, hi);
    }
    let ctx = SweepCtx::new(
        config.robot_radius_m,
        config.robot_footprint.as_ref(),
        &sweep,
        &[],
    );
    if config.robot_footprint.is_none() || matches!(sweep, SweepHeading::Travel) {
        return ([-ctx.reach_m(); 2], [ctx.reach_m(); 2]);
    }
    let (lo, hi) = ctx.body_bounds();
    ([lo.x_m, lo.y_m], [hi.x_m, hi.y_m])
}

struct Opening {
    axis: usize,
    low: [f64; 2],
    high: [f64; 2],
}

struct Layout {
    openings: std::sync::OnceLock<Vec<Opening>>,
    rects: Vec<([f64; 2], [f64; 2])>,
    bounds: ([f64; 2], [f64; 2]),
    hard_bounds: Vec<(Point2d, Point2d)>,
}

impl Layout {
    fn openings(&self) -> &[Opening] {
        self.openings.get_or_init(|| {
            let mut openings = Vec::new();
            let mut add = |axis: usize, near: f64, far: f64, a: f64, b: f64| {
                if near >= far || a >= b {
                    return;
                }
                let (mut low, mut high) = ([0.0; 2], [0.0; 2]);
                low[axis] = near;
                high[axis] = far;
                low[1 - axis] = a;
                high[1 - axis] = b;
                openings.push(Opening { axis, low, high });
            };
            for (i, (a, b)) in self.rects.iter().enumerate() {
                for axis in 0..2 {
                    let other = 1 - axis;
                    add(axis, self.bounds.0[axis], a[axis], a[other], b[other]);
                    add(axis, b[axis], self.bounds.1[axis], a[other], b[other]);
                    for (c, d) in &self.rects[i + 1..] {
                        add(
                            axis,
                            b[axis],
                            c[axis],
                            a[other].max(c[other]),
                            b[other].min(d[other]),
                        );
                        add(
                            axis,
                            d[axis],
                            a[axis],
                            a[other].max(c[other]),
                            b[other].min(d[other]),
                        );
                    }
                }
            }
            openings
        })
    }
}

struct KeptLayout {
    alliance: crate::field::Alliance,
    avoid: u64,
    cross: u64,
    custom: Vec<crate::field::Obstacle>,
    layout: std::sync::Arc<Layout>,
}

struct LayoutCache {
    pack: Option<std::sync::Arc<crate::field::GamePack>>,
    layouts: Vec<KeptLayout>,
}

thread_local! {
    // Four recent layouts share one pack per thread. The pack reference prevents
    // in-place geometry mutation and limits retained baked graphs to one pack.
    static LAYOUT: std::cell::RefCell<LayoutCache> = const { std::cell::RefCell::new(LayoutCache {
        pack: None,
        layouts: Vec::new(),
    }) };
}

fn layout(config: &ReplannerConfig, cross_mask: u64) -> std::sync::Arc<Layout> {
    use std::sync::Arc;
    LAYOUT.with(|slot| {
        {
            let mut slot = slot.borrow_mut();
            if let Some(kept) = slot.layouts.iter().find(|kept| {
                kept.avoid == config.avoid_zone_mask
                    && kept.cross == cross_mask
                    && kept.custom == config.custom_obstacles
                    && (kept.alliance == config.alliance || kept.custom.is_empty())
            }) {
                // Physical pack structures apply to both alliances. Custom
                // obstacles retain their alliance filter; equivalent packs
                // reuse geometry only after full value equality.
                if slot
                    .pack
                    .as_ref()
                    .is_some_and(|pack| Arc::ptr_eq(pack, &config.pack) || *pack == config.pack)
                {
                    let layout = Arc::clone(&kept.layout);
                    slot.pack = Some(Arc::clone(&config.pack));
                    return layout;
                }
            }
        }
        let (mut hard, _) =
            config
                .pack
                .planning_sets(config.alliance, config.avoid_zone_mask, cross_mask);
        hard.extend(config.custom_obstacles.iter().filter(|o| {
            o.alliance == config.alliance || o.alliance == crate::field::Alliance::Neutral
        }));
        let rects: Vec<_> = hard
            .iter()
            .filter_map(|o| match o.shape {
                Shape::Rectangle { min, max } => Some(([min.x_m, min.y_m], [max.x_m, max.y_m])),
                _ => None,
            })
            .collect();
        let (lo, hi) = config.pack.coordinate_bounds();
        let bounds = ([lo.x_m, lo.y_m], [hi.x_m, hi.y_m]);
        let result = Layout {
            openings: std::sync::OnceLock::new(),
            rects,
            bounds,
            hard_bounds: hard
                .iter()
                .map(|o| crate::field::shape_aabb(&o.shape))
                .collect(),
        };
        let layout = Arc::new(result);
        // At most 64 KiB of bounds, rectangles and possible openings per entry.
        // Larger layouts remain query-local, including their lazy openings.
        let rectangles = layout.rects.len();
        let max_openings = rectangles
            .saturating_mul(rectangles.saturating_add(1))
            .saturating_mul(2);
        let bytes = layout
            .hard_bounds
            .capacity()
            .saturating_mul(std::mem::size_of::<(Point2d, Point2d)>())
            .saturating_add(
                layout
                    .rects
                    .capacity()
                    .saturating_mul(std::mem::size_of::<([f64; 2], [f64; 2])>()),
            )
            .saturating_add(
                max_openings
                    .saturating_mul(std::mem::size_of::<Opening>())
                    .saturating_mul(2),
            );
        let custom_bytes = config
            .custom_obstacles
            .iter()
            .fold(0usize, |bytes, obstacle| {
                let vertices = match &obstacle.shape {
                    Shape::Polygon { vertices } => vertices
                        .len()
                        .saturating_mul(std::mem::size_of::<Point2d>()),
                    _ => 0,
                };
                bytes
                    .saturating_add(std::mem::size_of::<crate::field::Obstacle>())
                    .saturating_add(obstacle.id.len())
                    .saturating_add(obstacle.note.as_ref().map_or(0, String::len))
                    .saturating_add(vertices)
            });
        if bytes.saturating_add(custom_bytes) > 64 * 1024 {
            return layout;
        }
        let mut slot = slot.borrow_mut();
        if !slot
            .pack
            .as_ref()
            .is_some_and(|pack| Arc::ptr_eq(pack, &config.pack) || *pack == config.pack)
        {
            slot.layouts.clear();
        }
        slot.pack = Some(Arc::clone(&config.pack));
        if slot.layouts.len() == 4 {
            slot.layouts.remove(0);
        }
        slot.layouts.push(KeptLayout {
            alliance: config.alliance,
            avoid: config.avoid_zone_mask,
            cross: cross_mask,
            custom: config.custom_obstacles.clone(),
            layout: Arc::clone(&layout),
        });
        layout
    })
}

/// Sweeping a straight segment against expanded boxes proves the preferred gap. A held outline
/// uses its oriented extents; changing headings use the full circular envelope.
pub(crate) fn direct_has_margin(config: &ReplannerConfig, from: Point2d, cross_mask: u64) -> bool {
    if !config.via_points.is_empty()
        || !config.keep_in.is_empty()
        || config.boundary_tangents.iter().any(Option::is_some)
    {
        return false;
    }
    let (mut offset_low, mut offset_high);
    if let (Some(body), SweepHeading::Hold(angle)) = (
        config.robot_footprint.as_ref(),
        SweepHeading::for_leg(config.follower_kind, &config.heading),
    ) {
        offset_low = [f64::INFINITY; 2];
        offset_high = [f64::NEG_INFINITY; 2];
        let (s, c) = angle.sin_cos_p();
        for p in body.effective_vertices() {
            for (axis, value) in [p.x_m * c - p.y_m * s, p.x_m * s + p.y_m * c]
                .into_iter()
                .enumerate()
            {
                offset_low[axis] = offset_low[axis].min(value);
                offset_high[axis] = offset_high[axis].max(value);
            }
        }
    } else {
        let radius = config
            .robot_footprint
            .as_ref()
            .map_or(config.robot_radius_m, RobotFootprint::circumradius_m)
            .max(config.robot_radius_m);
        offset_low = [-radius; 2];
        offset_high = [radius; 2];
    }
    let margin = config.obstacle_margin_m;
    let to = config.end_position;
    let low = Point2d::new(
        from.x_m.min(to.x_m) + offset_low[0] - margin,
        from.y_m.min(to.y_m) + offset_low[1] - margin,
    );
    let high = Point2d::new(
        from.x_m.max(to.x_m) + offset_high[0] + margin,
        from.y_m.max(to.y_m) + offset_high[1] + margin,
    );
    let (a, b) = config.pack.coordinate_bounds();
    if low.x_m < a.x_m || low.y_m < a.y_m || high.x_m > b.x_m || high.y_m > b.y_m {
        return false;
    }
    let segment = crate::visibility_graph::SegmentSlab::new(from, to);
    layout(config, cross_mask).hard_bounds.iter().all(|(a, b)| {
        !segment.meets(
            Point2d::new(
                a.x_m - offset_high[0] - margin,
                a.y_m - offset_high[1] - margin,
            ),
            Point2d::new(
                b.x_m - offset_low[0] + margin,
                b.y_m - offset_low[1] + margin,
            ),
        )
    })
}

/// A quick shape adjustment or a candidate whose complete profile is compared.
#[derive(Clone, Copy, PartialEq)]
pub(crate) enum Pass {
    Physical,
    Quick,
    Compared,
}

#[derive(Clone, Copy, PartialEq)]
pub(crate) enum Shift {
    Unchanged,
    Adjusted,
    Costly,
    Uncertified,
}

/// Move automatic corners within their physical corridor. Local chord growth is
/// limited to 2%; a quarter-corner speed estimate admits quick candidates up to
/// 3% slower. Added passage knots and reduced rounding fractions require a
/// complete profile comparison.
pub(crate) fn shift_waypoints(
    config: &ReplannerConfig,
    cross_mask: u64,
    points: &mut Vec<Point2d>,
    anchors: &mut [usize],
    modes: &mut Vec<crate::spline::SegmentMode>,
    estimate_only: bool,
) -> Shift {
    use crate::geometry::{distance, point_in_shape};
    use crate::visibility_graph::{line_of_sight_with_ctx, shape_within_reach_of_segment};
    if points.len() < 2 {
        return Shift::Unchanged;
    }
    let layout = layout(config, cross_mask);
    let (body_low, body_high) = extents(config);
    let span = [body_high[0] - body_low[0], body_high[1] - body_low[1]];
    if points.len() == 2
        && !layout.openings().iter().any(|opening| {
            let axis = opening.axis;
            let other = 1 - axis;
            let spare = opening.high[axis] - opening.low[axis] - span[axis];
            let (a, b) = (
                [points[0].x_m, points[0].y_m],
                [points[1].x_m, points[1].y_m],
            );
            spare >= 0.0
                && spare < 2.0 * config.obstacle_margin_m
                && a[other].min(b[other]) < opening.low[other]
                && a[other].max(b[other]) > opening.high[other]
                && a[axis].min(b[axis]) < opening.high[axis]
                && a[axis].max(b[axis]) > opening.low[axis]
        })
    {
        return Shift::Unchanged;
    }
    if config.heading.face_travel
        && points.len() > 2
        && !points[1..points.len() - 1].iter().any(|p| {
            layout.openings().iter().any(|opening| {
                let axis = opening.axis;
                let other = 1 - axis;
                let spare = opening.high[axis] - opening.low[axis] - span[axis];
                let at = [p.x_m, p.y_m];
                spare >= 0.0
                    && spare < 2.0 * config.obstacle_margin_m
                    && at[axis] >= opening.low[axis]
                    && at[axis] <= opening.high[axis]
                    && at[other] >= opening.low[other] - config.robot_radius_m
                    && at[other] <= opening.high[other] + config.robot_radius_m
            })
        })
    {
        return Shift::Unchanged;
    }
    let (mut hard, _) =
        config
            .pack
            .planning_sets(config.alliance, config.avoid_zone_mask, cross_mask);
    for terrain in &config.pack.terrain {
        if [points[0], points[points.len() - 1]]
            .iter()
            .any(|&p| point_in_shape(p, &terrain.obstacle.shape))
        {
            hard.retain(|o| !std::ptr::eq(*o, &terrain.obstacle));
        }
    }
    hard.extend(config.custom_obstacles.iter().filter(|o| {
        o.alliance == config.alliance || o.alliance == crate::field::Alliance::Neutral
    }));
    let sweep = SweepHeading::for_leg(config.follower_kind, &config.heading);
    let ctx = SweepCtx::new(
        config.robot_radius_m,
        config.robot_footprint.as_ref(),
        &sweep,
        &hard,
    );
    let reach = ctx.reach_m();
    let (low, high) = config.pack.coordinate_bounds();
    let bounds = crate::field::KeepIn::Rect {
        min: low,
        max: high,
    };
    // Changing a rotating leg's shape also changes where its heading turns.
    // An authored endpoint that overlaps the swept body retains its physical
    // plan so that the contact allowance cannot move to a different heading.
    if matches!(sweep, SweepHeading::Rotating { .. })
        && std::iter::once(&0).chain(anchors.iter()).any(|&i| {
            !ctx.allows_center(&bounds, points[i], config.robot_radius_m)
                || !ctx.clears_node(points[i], &hard, reach)
        })
    {
        return Shift::Unchanged;
    }
    // A direct chord has no automatic corner to move. Place its entry and exit
    // on the available centerline before the swept body reaches either face.
    let graph_points = points.clone();
    let mut inserted = Vec::new();
    let mut segment = 0;
    while points.len() == 2 && segment + 1 < points.len() {
        let (a, b) = (points[segment], points[segment + 1]);
        let start = [a.x_m, a.y_m];
        let delta = [b.x_m - a.x_m, b.y_m - a.y_m];
        let mut pair = None;
        for opening in layout.openings() {
            let axis = opening.axis;
            let other = 1 - axis;
            let spare = opening.high[axis] - opening.low[axis] - span[axis];
            if spare < 0.0 || spare >= 2.0 * config.obstacle_margin_m || delta[other].abs() < 1e-9 {
                continue;
            }
            let mut along = [
                (opening.low[other] - reach - start[other]) / delta[other],
                (opening.high[other] + reach - start[other]) / delta[other],
            ];
            along.sort_by(f64::total_cmp);
            if along[0] <= 1e-6 || along[1] >= 1.0 - 1e-6 {
                continue;
            }
            let center =
                (opening.low[axis] + opening.high[axis] - body_low[axis] - body_high[axis]) * 0.5;
            let mut shifted = false;
            let candidates = along.map(|t| {
                let mut at = [start[0] + t * delta[0], start[1] + t * delta[1]];
                if at[axis] + body_low[axis] < opening.low[axis] - 1e-7
                    || at[axis] + body_high[axis] > opening.high[axis] + 1e-7
                {
                    return None;
                }
                shifted |= (at[axis] - center).abs() > 1e-5;
                at[axis] = center;
                Some(Point2d::new(at[0], at[1]))
            });
            let [Some(first), Some(last)] = candidates else {
                continue;
            };
            if !shifted
                || distance(a, first) + distance(first, last) + distance(last, b)
                    > distance(a, b) * 1.02
                || [first, last].iter().any(|&p| {
                    !ctx.allows_center(&bounds, p, config.robot_radius_m)
                        || config
                            .keep_in
                            .iter()
                            .any(|region| !ctx.allows_center(region, p, config.robot_radius_m))
                })
                || !line_of_sight_with_ctx(a, first, &hard, &ctx)
                || !line_of_sight_with_ctx(first, last, &hard, &ctx)
                || !line_of_sight_with_ctx(last, b, &hard, &ctx)
            {
                continue;
            }
            pair = Some([first, last]);
            break;
        }
        if let Some(pair) = pair {
            if estimate_only {
                return Shift::Costly;
            }
            let mode = modes[segment];
            points.splice(segment + 1..segment + 1, pair);
            modes.splice(segment + 1..segment + 1, [mode; 2]);
            for anchor in anchors.iter_mut().filter(|anchor| **anchor > segment) {
                *anchor += 2;
            }
            inserted.extend([segment + 1, segment + 2]);
            segment += 2;
        }
        segment += 1;
    }
    let original = points.to_vec();
    for i in 1..points.len() - 1 {
        if anchors.contains(&i) || inserted.contains(&i) {
            continue;
        }
        let (a, p, b) = (original[i - 1], original[i], original[i + 1]);
        let (before, after) = (distance(a, p), distance(p, b));
        if before < 1e-6 || after < 1e-6 {
            continue;
        }
        if !hard.iter().any(|o| {
            shape_within_reach_of_segment(&o.shape, a, p, reach + config.obstacle_margin_m)
                || shape_within_reach_of_segment(&o.shape, p, b, reach + config.obstacle_margin_m)
        }) {
            continue;
        }
        let (dx, dy) = (
            (p.x_m - a.x_m) / before + (p.x_m - b.x_m) / after,
            (p.y_m - a.y_m) / before + (p.y_m - b.y_m) / after,
        );
        let norm = (dx * dx + dy * dy).sqrt();
        if norm < 1e-6 {
            continue;
        }
        let cosine = (1.0 - norm * norm * 0.25).max(0.01).sqrt();
        // Travel-facing curves retain their turning envelope and its corner
        // locations; their narrow passages still use the available centerline.
        let shift = if config.heading.face_travel {
            0.0
        } else {
            (config.obstacle_margin_m / cosine).min(before.min(after) * 0.25)
        };
        let mut moved = [p.x_m + shift * dx / norm, p.y_m + shift * dy / norm];
        for opening in layout.openings() {
            let axis = opening.axis;
            let other = 1 - axis;
            let at = [p.x_m, p.y_m];
            let spare = opening.high[axis] - opening.low[axis] - span[axis];
            if spare >= 0.0
                && spare < 2.0 * config.obstacle_margin_m
                && at[axis] >= opening.low[axis]
                && at[axis] <= opening.high[axis]
                && at[other] >= opening.low[other] - reach
                && at[other] <= opening.high[other] + reach
            {
                moved[axis] =
                    (opening.low[axis] + opening.high[axis] - body_low[axis] - body_high[axis])
                        * 0.5;
            }
        }
        for fraction in [1.0, 0.5, 0.25] {
            let candidate = Point2d::new(
                p.x_m + fraction * (moved[0] - p.x_m),
                p.y_m + fraction * (moved[1] - p.y_m),
            );
            let (a, b) = (points[i - 1], points[i + 1]);
            if distance(a, candidate) + distance(candidate, b)
                > (distance(a, p) + distance(p, b)) * 1.02
                || !ctx.allows_center(&bounds, candidate, config.robot_radius_m)
                || config
                    .keep_in
                    .iter()
                    .any(|region| !ctx.allows_center(region, candidate, config.robot_radius_m))
                || !line_of_sight_with_ctx(a, candidate, &hard, &ctx)
                || !line_of_sight_with_ctx(candidate, b, &hard, &ctx)
            {
                continue;
            }
            points[i] = candidate;
            break;
        }
    }
    if points == &original && inserted.is_empty() {
        return Shift::Unchanged;
    }
    let estimate = |points: &[Point2d]| {
        let limits = &config.constraints;
        let mut speeds = vec![limits.max_velocity_mps; points.len()];
        let lengths: Vec<_> = points.windows(2).map(|p| distance(p[0], p[1])).collect();
        speeds[0] = limits.start_velocity_mps;
        let last = speeds.len() - 1;
        speeds[last] = limits.end_velocity_mps;
        for (i, speed) in speeds.iter_mut().enumerate().take(last).skip(1) {
            if let Some(radius) = crate::spline::Spline::rounded_corner_radius(points, i, 0.25) {
                *speed = speed.min((limits.max_centripetal_mps2 * radius).sqrt());
                if limits.max_steer_rate_radps > 0.0 {
                    *speed = speed.min(limits.max_steer_rate_radps * radius);
                }
            }
        }
        for i in 1..speeds.len() {
            speeds[i] = speeds[i].min(
                (speeds[i - 1] * speeds[i - 1]
                    + 2.0 * limits.max_acceleration_mps2 * lengths[i - 1])
                    .sqrt(),
            );
        }
        for i in (0..last).rev() {
            speeds[i] = speeds[i].min(
                (speeds[i + 1] * speeds[i + 1] + 2.0 * limits.max_acceleration_mps2 * lengths[i])
                    .sqrt(),
            );
        }
        lengths
            .iter()
            .enumerate()
            .map(|(i, length)| 2.0 * length / (speeds[i] + speeds[i + 1]).max(1e-9))
            .sum::<f64>()
    };
    if estimate_only
        && config.via_points.is_empty()
        && config.boundary_tangents.iter().all(Option::is_none)
    {
        let growth = estimate(points) / estimate(&original);
        // A docked footprint can require a straight arrival or escape chord.
        // Its repaired corner has a smaller quick time allowance.
        let docked = growth > 1.015
            && config.robot_footprint.is_some()
            && std::iter::once(&0).chain(anchors.iter()).any(|&i| {
                !ctx.allows_center(&bounds, points[i], config.robot_radius_m)
                    || !ctx.clears_node(points[i], &hard, reach)
            });
        if growth > 1.03 || docked {
            points.copy_from_slice(&original);
            return Shift::Unchanged;
        }
        // A small radius increase can disable the fitter's larger rounding
        // fraction. Its resulting speed change needs a complete comparison.
        let before = crate::replanner::initial_corner_fractions(&original, config.constraints);
        let after = crate::replanner::initial_corner_fractions(points, config.constraints);
        if before.iter().zip(after).any(|(a, b)| *a > b) {
            points.copy_from_slice(&original);
            return Shift::Costly;
        }
    }
    if points == &original && inserted.is_empty() {
        Shift::Unchanged
    } else if !crate::replanner::shifted_chords_clear(config, &graph_points, points, &ctx, &hard) {
        if estimate_only {
            // Quick candidates add no knots. Restoring the graph corners
            // permits the physical fit without repeating the rejected shift.
            *points = graph_points;
            Shift::Unchanged
        } else {
            Shift::Uncertified
        }
    } else {
        Shift::Adjusted
    }
}

/// A sampled preference score, separate from the continuous collision proof.
/// Endpoint-contact shapes are excluded; rectangle support planes give a lower
/// bound on positive separation. Scores stop at the requested clearance.
pub(crate) fn trajectory_gap(
    config: &ReplannerConfig,
    cross_mask: u64,
    trajectory: &crate::trajectory::Trajectory,
    stop_below: f64,
) -> f64 {
    let samples = trajectory.artifact_samples();
    let Some(first) = samples.first() else {
        return 0.0;
    };
    let last = samples.last().unwrap();
    let outline = config
        .robot_footprint
        .as_ref()
        .map(RobotFootprint::effective_vertices);
    let radius = config.robot_radius_m;
    let (low, high) = config.pack.coordinate_bounds();
    let (mut hard, _) =
        config
            .pack
            .planning_sets(config.alliance, config.avoid_zone_mask, cross_mask);
    hard.extend(config.custom_obstacles.iter().filter(|o| {
        o.alliance == config.alliance || o.alliance == crate::field::Alliance::Neutral
    }));
    let boxes: Vec<_> = hard
        .iter()
        .map(|o| crate::field::shape_aabb(&o.shape))
        .collect();
    let place = |sample: &crate::trajectory::TrajectorySample, placed: &mut Vec<Point2d>| {
        placed.clear();
        if let Some(outline) = &outline {
            let (s, c) = sample.target_heading_rad.sin_cos_p();
            placed.extend(outline.iter().map(|p| {
                Point2d::new(
                    sample.position.x_m + c * p.x_m - s * p.y_m,
                    sample.position.y_m + s * p.x_m + c * p.y_m,
                )
            }));
        }
    };
    let gaps = |sample: &crate::trajectory::TrajectorySample, placed: &[Point2d]| {
        let (lo, hi) = if outline.is_some() {
            placed.iter().fold(
                ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]),
                |(mut lo, mut hi), p| {
                    lo[0] = lo[0].min(p.x_m);
                    lo[1] = lo[1].min(p.y_m);
                    hi[0] = hi[0].max(p.x_m);
                    hi[1] = hi[1].max(p.y_m);
                    (lo, hi)
                },
            )
        } else {
            (
                [sample.position.x_m - radius, sample.position.y_m - radius],
                [sample.position.x_m + radius, sample.position.y_m + radius],
            )
        };
        (
            lo,
            hi,
            [
                lo[0] - low.x_m,
                high.x_m - hi[0],
                lo[1] - low.y_m,
                high.y_m - hi[1],
            ],
        )
    };
    let shape_gap =
        |sample: &crate::trajectory::TrajectorySample, placed: &[Point2d], shape: &Shape| {
            if outline.is_some() {
                if let Shape::Rectangle { min, max } = shape {
                    let mut gap = f64::NEG_INFINITY;
                    for axis in [(1.0, 0.0), (0.0, 1.0)]
                        .into_iter()
                        .chain((0..placed.len()).map(|i| {
                            let (a, b) = (placed[i], placed[(i + 1) % placed.len()]);
                            let (dx, dy) = (b.x_m - a.x_m, b.y_m - a.y_m);
                            let norm = (dx * dx + dy * dy).sqrt();
                            (-dy / norm, dx / norm)
                        }))
                    {
                        let (nx, ny) = axis;
                        let (body_lo, body_hi) = placed
                            .iter()
                            .map(|p| nx * p.x_m + ny * p.y_m)
                            .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), p| {
                                (lo.min(p), hi.max(p))
                            });
                        let a = nx * min.x_m + ny * min.y_m;
                        let b = nx * min.x_m + ny * max.y_m;
                        let c = nx * max.x_m + ny * min.y_m;
                        let d = nx * max.x_m + ny * max.y_m;
                        gap = gap
                            .max(body_lo - a.max(b).max(c).max(d))
                            .max(a.min(b).min(c).min(d) - body_hi);
                    }
                    gap
                } else {
                    crate::geometry::outline_shape_clearance(placed, shape)
                }
            } else {
                crate::visibility_graph::point_shape_distance(sample.position, shape) - radius
            }
        };
    let mut placed = Vec::new();
    let mut excluded = vec![false; hard.len()];
    let mut excluded_walls = [false; 4];
    for sample in [first, last] {
        place(sample, &mut placed);
        let (lo, hi, walls) = gaps(sample, &placed);
        for (i, gap) in walls.into_iter().enumerate() {
            excluded_walls[i] |= gap < 1e-7;
        }
        for (i, (obstacle, (a, b))) in hard.iter().zip(&boxes).enumerate() {
            if lo[0] > b.x_m + 1e-7
                || a.x_m > hi[0] + 1e-7
                || lo[1] > b.y_m + 1e-7
                || a.y_m > hi[1] + 1e-7
            {
                continue;
            }
            excluded[i] |= shape_gap(sample, &placed, &obstacle.shape) < 1e-7;
        }
    }
    let mut least = config.obstacle_margin_m;
    for sample in samples.iter().step_by(5) {
        place(sample, &mut placed);
        let (lo, hi, walls) = gaps(sample, &placed);
        for (i, gap) in walls.into_iter().enumerate() {
            if !excluded_walls[i] {
                least = least.min(gap);
            }
        }
        for (i, (obstacle, (a, b))) in hard.iter().zip(&boxes).enumerate() {
            if excluded[i]
                || lo[0] - b.x_m > least
                || a.x_m - hi[0] > least
                || lo[1] - b.y_m > least
                || a.y_m - hi[1] > least
            {
                continue;
            }
            least = least.min(shape_gap(sample, &placed, &obstacle.shape));
        }
        if least < stop_below {
            return least;
        }
    }
    least
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::field::{parse_game_pack, Alliance, RobotExtension};
    use crate::follower::{FollowerGains, FollowerKind};
    use crate::replanner::{ReplanSettings, Replanner};
    use crate::rotation::HeadingSpec;
    use crate::spline::SegmentMode;
    use crate::trajectory::TrajectoryConstraints;
    use std::sync::Arc;

    fn config(width: f64) -> ReplannerConfig {
        let pack = parse_game_pack(&format!(
            r#"
[meta]
name = "Clearance corridor"
year = 2026
version = 1
[field]
lengthM = 10.0
widthM = 4.0
origin = "alwaysBlue"
[[obstacles]]
id = "barrier"
shape = "rectangle"
minM = [4.5, {width}]
maxM = [5.5, {}]
alliance = "neutral"
"#,
            4.0 - width
        ))
        .unwrap();
        ReplannerConfig {
            pack: Arc::new(pack),
            alliance: Alliance::Blue,
            robot_radius_m: 0.48,
            obstacle_margin_m: DEFAULT_MARGIN_M,
            robot_footprint: None,
            constraints: TrajectoryConstraints {
                max_velocity_mps: 4.0,
                max_acceleration_mps2: 3.0,
                max_centripetal_mps2: 5.0,
                max_steer_rate_radps: 0.0,
                start_velocity_mps: 0.0,
                end_velocity_mps: 0.0,
                mecanum: None,
                drive: None,
            },
            gains: FollowerGains::defaults(),
            heading: HeadingSpec::hold(0.0),
            end_position: Point2d::new(8.0, 2.0),
            settings: ReplanSettings::default(),
            avoid_zone_mask: 0,
            custom_obstacles: vec![],
            keep_in: vec![],
            cross_order: vec![],
            terrain_cross_speed_mps: vec![],
            follower_kind: FollowerKind::Trajectory,
            track_m: 0.6,
            curve_mode: SegmentMode::Smooth,
            via_points: vec![],
            via_speed_caps: vec![],
            leg_curve_modes: vec![],
            boundary_tangents: [None; 2],
            biased_boundaries: [false; 2],
            curve: None,
            follower_latency_s: 0.0,
        }
    }

    #[test]
    fn equivalent_pack_layouts_release_the_previous_pack() {
        let mut config = config(1.2);
        let old_pack = Arc::downgrade(&config.pack);
        let first = super::layout(&config, 0);
        let second = super::layout(&config, 1);
        config.pack = Arc::new((*config.pack).clone());
        assert!(Arc::ptr_eq(&first, &super::layout(&config, 0)));
        assert!(old_pack.upgrade().is_none());
        assert!(Arc::ptr_eq(&second, &super::layout(&config, 1)));
    }

    fn least_gap(config: &ReplannerConfig, trajectory: &crate::trajectory::Trajectory) -> f64 {
        let (lo, hi) = config.pack.coordinate_bounds();
        (0..=4000)
            .map(|i| {
                let p = trajectory
                    .sample(trajectory.duration_s() * i as f64 / 4000.0)
                    .position;
                config
                    .pack
                    .obstacles
                    .iter()
                    .map(|o| crate::visibility_graph::point_shape_distance(p, &o.shape))
                    .chain([
                        p.x_m - lo.x_m,
                        hi.x_m - p.x_m,
                        p.y_m - lo.y_m,
                        hi.y_m - p.y_m,
                    ])
                    .fold(f64::INFINITY, f64::min)
                    - config.robot_radius_m
            })
            .fold(f64::INFINITY, f64::min)
    }

    #[test]
    fn targeted_approach_margin_cannot_turn_terrain_into_free_space() {
        let mut config = config(1.0);
        config.pack = Arc::new(
            parse_game_pack(
                r#"
[meta]
name = "Targeted approach"
year = 2026
version = 1
[field]
lengthM = 20.0
widthM = 10.0
origin = "alwaysBlue"
[[obstacles]]
id = "corner"
shape = "rectangle"
minM = [4.601, 4.703]
maxM = [5.155, 6.616]
[[terrain]]
id = "crossing"
shape = "rectangle"
minM = [6.0, 3.0]
maxM = [7.0, 7.0]
"#,
            )
            .unwrap(),
        );
        config.robot_radius_m = 0.4;
        config.end_position = Point2d::new(13.187, 8.339);
        config.cross_order = vec![crate::traversal::Crossing {
            terrain_index: 0,
            allowance_m: 0.0,
            anchor: true,
            target: Some(crate::traversal::CrossingTarget::new(
                Point2d::new(6.5, 4.477),
                Some(0.0),
            )),
        }];
        let start = Point2d::new(3.472, 8.152);
        let mut gaps = Vec::new();
        for margin in [0.0, DEFAULT_MARGIN_M] {
            config.obstacle_margin_m = margin;
            let trajectory = Replanner::plan_route(&config, start).expect("crossing is reachable");
            let mut gap = least_gap(&config, &trajectory);
            for i in 0..=10000 {
                let p = trajectory
                    .sample(trajectory.duration_s() * i as f64 / 10000.0)
                    .position;
                // The required crossing is on its straight line; the upper
                // approach must clear the terrain before entering that line.
                if p.y_m > 7.0 {
                    gap = gap.min(
                        crate::visibility_graph::point_shape_distance(
                            p,
                            &config.pack.terrain[0].obstacle.shape,
                        ) - config.robot_radius_m,
                    );
                }
            }
            gaps.push(gap);
            assert!(gap >= -1e-9, "margin={margin}: approach gap={gap} m");
        }
        println!("targeted approach clearance: {gaps:?} m");
    }

    #[test]
    fn shifted_chords_certify_their_interiors_and_corners() {
        let config = config(1.0);
        let (hard, _) = config.pack.planning_sets(config.alliance, 0, 0);
        let ctx = SweepCtx::new(config.robot_radius_m, None, &SweepHeading::Hold(0.0), &hard);
        let original = [
            Point2d::new(2.0, 0.5),
            Point2d::new(3.0, 0.5),
            Point2d::new(8.0, 0.5),
        ];
        for corner in [Point2d::new(5.0, 1.0), Point2d::new(7.0, 3.5)] {
            assert!(!crate::replanner::shifted_chords_clear(
                &config,
                &original,
                &[original[0], corner, original[2]],
                &ctx,
                &hard,
            ));
        }
        assert!(crate::replanner::shifted_chords_clear(
            &config,
            &original,
            &[original[0], Point2d::new(4.0, 0.5), original[2]],
            &ctx,
            &hard,
        ));
    }

    #[test]
    fn moving_a_crossing_chord_to_another_interval_needs_a_new_certificate() {
        let config = config(1.0);
        let (hard, _) = config.pack.planning_sets(config.alliance, 0, 0);
        let ctx = SweepCtx::new(config.robot_radius_m, None, &SweepHeading::Hold(0.0), &hard);
        let a = Point2d::new(3.0, 2.0);
        let b = Point2d::new(7.0, 2.0);
        let from = Point2d::new(2.0, 0.5);
        let to = Point2d::new(8.0, 0.5);
        // A straight authorized crossing can have a different terrain mask.
        // Its proof belongs to that interval, not every equal pair of points.
        let original = [from, from, a, b, to];
        assert!(!crate::replanner::shifted_chords_clear(
            &config,
            &original,
            &[from, a, b, b, to],
            &ctx,
            &hard,
        ));
    }

    #[test]
    fn seeded_soft_gaps_preserve_contact_free_physical_routes() {
        use crate::field::{KeepIn, Obstacle};
        let mut seed = 0x92ca_41ee_70f3_a215_u64;
        let mut random = |low: f64, high: f64| {
            seed = seed
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            low + (high - low) * (seed >> 11) as f64 / ((1_u64 << 53) as f64)
        };
        let mut base = config(1.0);
        let pack = Arc::make_mut(&mut base.pack);
        pack.length_m = 20.0;
        pack.width_m = 10.0;
        let terrain = parse_game_pack(
            r#"
[meta]
name = "Random crossing"
year = 2026
version = 1
[field]
lengthM = 20.0
widthM = 10.0
origin = "alwaysBlue"
[[terrain]]
id = "crossing"
shape = "rectangle"
minM = [6.0, 3.0]
maxM = [7.0, 7.0]
"#,
        )
        .unwrap();
        let gap = |config: &ReplannerConfig,
                   trajectory: &crate::trajectory::Trajectory,
                   crossing_y: Option<f64>| {
            let outline = config
                .robot_footprint
                .as_ref()
                .map(RobotFootprint::effective_vertices);
            let mut placed = outline.clone().unwrap_or_default();
            let steps = (trajectory.duration_s() / 0.005).ceil() as usize;
            (0..=steps)
                .map(|i| {
                    let state =
                        trajectory.sample(trajectory.duration_s() * i as f64 / steps as f64);
                    let p = state.position;
                    if let Some(outline) = &outline {
                        let (sin, cos) = state.target_heading_rad.sin_cos_p();
                        for (local, world) in outline.iter().zip(&mut placed) {
                            *world = Point2d::new(
                                p.x_m + cos * local.x_m - sin * local.y_m,
                                p.y_m + sin * local.x_m + cos * local.y_m,
                            );
                        }
                    }
                    let shape_gap = |shape: &Shape| {
                        if outline.is_some() {
                            crate::geometry::outline_shape_clearance(&placed, shape)
                        } else {
                            crate::visibility_graph::point_shape_distance(p, shape)
                                - config.robot_radius_m
                        }
                    };
                    let box_gap = |min: Point2d, max: Point2d| {
                        if outline.is_some() {
                            crate::geometry::outline_box_clearance(&placed, min, max)
                        } else {
                            (p.x_m - min.x_m)
                                .min(max.x_m - p.x_m)
                                .min(p.y_m - min.y_m)
                                .min(max.y_m - p.y_m)
                                - config.robot_radius_m
                        }
                    };
                    let (lo, hi) = config.pack.coordinate_bounds();
                    let mut least = box_gap(lo, hi);
                    for keep_in in &config.keep_in {
                        if let KeepIn::Rect { min, max } = keep_in {
                            least = least.min(box_gap(*min, *max));
                        }
                    }
                    for obstacle in config.pack.obstacles.iter().chain(&config.custom_obstacles) {
                        least = least.min(shape_gap(&obstacle.shape));
                    }
                    // Targeted traversal authorizes only its fixed straight line.
                    // Every approach and departure still treats the terrain as solid.
                    if !crossing_y.is_some_and(|y| (p.y_m - y).abs() < 1e-7) {
                        for terrain in &config.pack.terrain {
                            least = least.min(shape_gap(&terrain.obstacle.shape));
                        }
                    }
                    least
                })
                .fold(f64::INFINITY, f64::min)
        };
        let mut planned = 0;
        let mut clear = [0; 4];
        let mut verified = 0;
        let mut changed = 0;
        for case in 0..1024 {
            let mut config = base.clone();
            let radius = random(0.2, 0.55);
            config.robot_radius_m = radius;
            let start = Point2d::new(random(1.0, 3.5), random(1.0, 9.0));
            config.end_position = Point2d::new(random(10.0, 18.0), random(1.0, 9.0));
            let x = random(4.0, 5.2);
            let y = random(2.0, 7.0);
            let width = random(0.2, 0.7);
            let height = random(0.2, 1.5);
            let shape = match case % 3 {
                0 => Shape::Rectangle {
                    min: Point2d::new(x, y),
                    max: Point2d::new(x + width, y + height),
                },
                1 => Shape::Circle {
                    center: Point2d::new(x, y),
                    radius_m: width,
                },
                _ => Shape::Polygon {
                    vertices: vec![
                        Point2d::new(x, y),
                        Point2d::new(x + width, y),
                        Point2d::new(x + width * 0.6, y + height),
                        Point2d::new(x, y + height * 0.8),
                    ],
                },
            };
            let obstacle = Obstacle {
                id: "random".into(),
                alliance: Alliance::Neutral,
                shape,
                note: None,
            };
            let pack = Arc::make_mut(&mut config.pack);
            pack.obstacles.clear();
            if case % 5 == 0 {
                config.custom_obstacles.push(obstacle);
            } else {
                pack.obstacles.push(obstacle);
            }
            let crossing_y = if case % 2 == 0 {
                pack.terrain = terrain.terrain.clone();
                let y = random(4.0, 6.0);
                let mut target =
                    crate::traversal::CrossingTarget::new(Point2d::new(6.5, y), Some(0.0));
                target.travel_heading_rad = Some(0.0);
                config.cross_order.push(crate::traversal::Crossing {
                    terrain_index: 0,
                    allowance_m: 0.0,
                    anchor: true,
                    target: Some(target),
                });
                Some(y)
            } else {
                None
            };
            let body = (case / 2) % 4;
            if body != 0 {
                config.robot_footprint = RobotFootprint::new(
                    vec![
                        Point2d::new(-radius, -radius * 0.7),
                        Point2d::new(radius, -radius * 0.7),
                        Point2d::new(radius, radius * 0.7),
                        Point2d::new(-radius, radius * 0.7),
                    ],
                    RobotExtension {
                        front_m: random(0.0, 0.15),
                        ..RobotExtension::none()
                    },
                );
                if body == 2 {
                    config
                        .heading
                        .keyframes
                        .push(crate::rotation::RotationKeyframe {
                            at_fraction: 1.0,
                            angle_rad: random(-1.5, 1.5),
                            max_turn_rate_rad_s: None,
                            max_turn_acceleration_rad_s2: None,
                        });
                } else if body == 3 {
                    config.heading = HeadingSpec::face_travel(0.0);
                }
            }
            if case % 7 == 0 {
                config.keep_in.push(KeepIn::Rect {
                    min: Point2d::new(0.1, 0.1),
                    max: Point2d::new(19.9, 9.9),
                });
            }
            config.obstacle_margin_m = 0.0;
            let Some(physical) = Replanner::plan_route(&config, start) else {
                continue;
            };
            planned += 1;
            let physical_gap = gap(&config, &physical, crossing_y);
            let contact_free = physical_gap >= -1e-9;
            if contact_free {
                clear[body] += 1;
            }
            for margin in [DEFAULT_MARGIN_M, 0.25] {
                config.obstacle_margin_m = margin;
                let preferred = Replanner::plan_route(&config, start).unwrap_or_else(|| {
                    panic!("case {case}, margin {margin}: lost a physical route")
                });
                if contact_free {
                    let preferred_gap = gap(&config, &preferred, crossing_y);
                    assert!(preferred_gap >= -1e-9,
                        "case {case}, body {body}, margin {margin}: physical {physical_gap}, preferred {preferred_gap}");
                    verified += 1;
                    changed += usize::from(
                        physical.duration_s().to_bits() != preferred.duration_s().to_bits(),
                    );
                }
            }
        }
        println!("1024 seeded routes: {planned} planned, clear by body {clear:?}, {verified} margin checks, {changed} changed trajectories");
        assert!(clear.iter().all(|count| *count >= 100));
        assert!(changed >= 30);
    }

    #[test]
    fn passage_layout_reuses_equal_packs_and_rejects_changed_geometry() {
        let first = config(1.0);
        let mut second = config(1.0);
        second.alliance = Alliance::Red;
        let original = layout(&first, 0);
        assert!(Arc::ptr_eq(&original, &layout(&second, 0)));
        Arc::make_mut(&mut second.pack).width_m = 5.0;
        assert!(!Arc::ptr_eq(&original, &layout(&second, 0)));
        second.custom_obstacles = first.pack.obstacles.clone();
        second.custom_obstacles[0].alliance = Alliance::Blue;
        let red = layout(&second, 0);
        second.alliance = Alliance::Blue;
        assert!(!Arc::ptr_eq(&red, &layout(&second, 0)));
    }

    #[test]
    fn a_held_extension_keeps_a_straight_route_with_the_full_gap() {
        let mut config = config(1.5);
        config.pack = Arc::new(
            parse_game_pack(
                &std::fs::read_to_string(
                    std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
                        .join("../../assets/fields/rebuilt-2026.toml"),
                )
                .unwrap(),
            )
            .unwrap(),
        );
        config.robot_footprint = Some(RobotFootprint {
            vertices: vec![
                Point2d::new(-0.44, -0.44),
                Point2d::new(0.44, -0.44),
                Point2d::new(0.44, 0.44),
                Point2d::new(-0.44, 0.44),
            ],
            extension: RobotExtension {
                front_m: 0.35,
                ..RobotExtension::none()
            },
        });
        let from = Point2d::new(2.0, 7.5);
        config.end_position = Point2d::new(2.0, 1.0);
        assert!(direct_has_margin(&config, from, 0));
        let trajectory = Replanner::plan_route_cached(&config, from, None).unwrap();
        for i in 0..=1000 {
            let sample = trajectory.sample(trajectory.duration_s() * i as f64 / 1000.0);
            assert!((sample.position.x_m - 2.0).abs() < 1e-9);
        }
    }

    #[test]
    fn diagonal_sweep_proves_clearance_without_its_enclosing_box() {
        let mut config = config(1.5);
        config.robot_radius_m = 0.1;
        let start = Point2d::new(1.0, 0.5);
        config.end_position = Point2d::new(7.0, 3.5);
        assert!(!direct_has_margin(&config, start, 0));
        config.end_position = Point2d::new(9.0, 1.8);
        assert!(direct_has_margin(&config, start, 0));
        config.obstacle_margin_m = 0.6;
        assert!(!direct_has_margin(&config, start, 0));
    }

    #[test]
    fn rotating_endpoint_contact_retains_the_physical_shape() {
        let mut config = config(1.5);
        config.robot_footprint = RobotFootprint::new(
            vec![
                Point2d::new(-0.4, -0.4),
                Point2d::new(0.4, -0.4),
                Point2d::new(0.4, 0.4),
                Point2d::new(-0.4, 0.4),
            ],
            RobotExtension::none(),
        );
        config
            .heading
            .keyframes
            .push(crate::rotation::RotationKeyframe {
                at_fraction: 1.0,
                angle_rad: std::f64::consts::FRAC_PI_2,
                max_turn_rate_rad_s: None,
                max_turn_acceleration_rad_s2: None,
            });
        let start = Point2d::new(3.99, 2.0);
        let physical = {
            let mut physical = config.clone();
            physical.obstacle_margin_m = 0.0;
            Replanner::plan_route_cached(&physical, start, None).unwrap()
        };
        for margin in [0.05, 0.10, 0.25] {
            config.obstacle_margin_m = margin;
            let preferred = Replanner::plan_route_cached(&config, start, None).unwrap();
            assert_eq!(
                preferred.duration_s().to_bits(),
                physical.duration_s().to_bits()
            );
            for i in 0..=100 {
                let t = physical.duration_s() * i as f64 / 100.0;
                assert_eq!(preferred.sample(t).position, physical.sample(t).position);
            }
        }
    }

    #[test]
    fn an_expensive_clearance_gain_keeps_the_physical_plan() {
        let mut config = config(1.5);
        let cache = crate::pathfinding::PlanGraphCache::deferring();
        let start = Point2d::new(2.0, 2.0);
        let preferred = Replanner::plan_route_cached(&config, start, Some(&cache)).unwrap();
        config.obstacle_margin_m = 0.0;
        let physical = Replanner::plan_route_cached(&config, start, Some(&cache)).unwrap();
        assert!(least_gap(&config, &preferred) >= least_gap(&config, &physical) - 1e-6);
        assert!(preferred.duration_s() <= physical.duration_s() * 1.025);
        config.obstacle_margin_m = DEFAULT_MARGIN_M;
        let again = Replanner::plan_route_cached(&config, start, Some(&cache)).unwrap();
        assert_eq!(
            preferred.duration_s().to_bits(),
            again.duration_s().to_bits()
        );
    }

    #[test]
    fn narrow_opening_stays_reachable_centered_without_a_speed_cap() {
        let config = config(1.0);
        let trajectory =
            Replanner::plan_route_cached(&config, Point2d::new(2.0, 2.0), None).unwrap();
        assert!(least_gap(&config, &trajectory) >= -1e-6);
        let mut inside = 0;
        let mut peak: f64 = 0.0;
        for i in 0..=4000 {
            let state = trajectory.sample(trajectory.duration_s() * i as f64 / 4000.0);
            if (4.5..=5.5).contains(&state.position.x_m) {
                inside += 1;
                let center = if state.position.y_m < 2.0 { 0.5 } else { 3.5 };
                let half_gap = 0.5 * (1.0 - 2.0 * config.robot_radius_m);
                assert!((state.position.y_m - center).abs() <= half_gap * 0.5 + 1e-4);
                if (4.95..=5.05).contains(&state.position.x_m) {
                    assert!((state.position.y_m - center).abs() < 1e-6);
                }
                peak = peak.max(state.velocity.magnitude());
            }
        }
        assert!(inside > 10);
        assert!(peak > 1.5, "passage peak {peak}");
    }

    #[test]
    fn held_outline_passes_a_gap_its_circumcircle_cannot_fit() {
        let mut config = config(0.9);
        config.robot_footprint = Some(RobotFootprint {
            vertices: vec![
                Point2d::new(-0.4, -0.4),
                Point2d::new(0.4, -0.4),
                Point2d::new(0.4, 0.4),
                Point2d::new(-0.4, 0.4),
            ],
            extension: RobotExtension::none(),
        });
        let trajectory =
            Replanner::plan_route_cached(&config, Point2d::new(2.0, 2.0), None).unwrap();
        let mut inside = 0;
        let mut peak: f64 = 0.0;
        for i in 0..=4000 {
            let state = trajectory.sample(trajectory.duration_s() * i as f64 / 4000.0);
            if (4.5..=5.5).contains(&state.position.x_m) {
                inside += 1;
                let center = if state.position.y_m < 2.0 { 0.45 } else { 3.55 };
                assert!((state.position.y_m - center).abs() <= 0.0051);
                peak = peak.max(state.velocity.magnitude());
            }
        }
        assert!(inside > 10);
        assert!(peak > 1.5, "passage peak {peak}");
    }

    #[test]
    fn a_straight_off_center_passage_centers_the_body_with_little_time_cost() {
        for extension in [false, true] {
            let mut config = config(if extension { 0.95 } else { 1.0 });
            if extension {
                config.robot_footprint = RobotFootprint::new(
                    vec![
                        Point2d::new(-0.4, -0.4),
                        Point2d::new(0.4, -0.4),
                        Point2d::new(0.4, 0.4),
                        Point2d::new(-0.4, 0.4),
                    ],
                    RobotExtension {
                        front_m: 0.1,
                        ..RobotExtension::none()
                    },
                );
                config.heading = HeadingSpec::hold(std::f64::consts::FRAC_PI_2);
            }
            let y = if extension { 0.401 } else { 0.481 };
            let expected = if extension { 0.425 } else { 0.5 };
            let start = Point2d::new(2.0, y);
            config.end_position = Point2d::new(8.0, y);
            let cache = crate::pathfinding::PlanGraphCache::deferring();
            let centered = Replanner::plan_route_cached(&config, start, Some(&cache)).unwrap();
            config.obstacle_margin_m = 0.0;
            let physical = Replanner::plan_route_cached(&config, start, Some(&cache)).unwrap();
            assert!((physical.sample(physical.duration_s() * 0.5).position.y_m - y).abs() < 1e-9);
            config.obstacle_margin_m = DEFAULT_MARGIN_M;
            let again = Replanner::plan_route_cached(&config, start, Some(&cache)).unwrap();
            assert_eq!(
                centered.duration_s().to_bits(),
                again.duration_s().to_bits()
            );
            assert!(centered.duration_s() <= physical.duration_s() * 1.025);
            let mut count = 0;
            for i in 0..=1000 {
                let sample = centered.sample(centered.duration_s() * i as f64 / 1000.0);
                if (4.5..=5.5).contains(&sample.position.x_m) {
                    assert!(
                        (sample.position.y_m - expected).abs() < 0.005,
                        "extension {extension}: {:?}",
                        sample.position
                    );
                    count += 1;
                }
            }
            assert!(count > 10);
        }
    }

    #[test]
    fn physical_collision_and_invalid_margins_are_refused() {
        let mut config = config(0.9);
        for margin in [DEFAULT_MARGIN_M, 0.0, -0.1, f64::NAN, f64::INFINITY] {
            config.obstacle_margin_m = margin;
            assert!(Replanner::plan_route_cached(&config, Point2d::new(2.0, 2.0), None).is_none());
        }
    }

    #[test]
    fn docked_endpoint_keeps_a_small_gap_step_within_the_drive_budget() {
        let mut config = config(1.5);
        config.pack = Arc::new(
            parse_game_pack(
                &std::fs::read_to_string(
                    std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
                        .join("../../assets/fields/rebuilt-2026.toml"),
                )
                .unwrap(),
            )
            .unwrap(),
        );
        config.robot_footprint = RobotFootprint::new(
            vec![
                Point2d::new(-0.44, -0.44),
                Point2d::new(0.44, -0.44),
                Point2d::new(0.44, 0.44),
                Point2d::new(-0.44, 0.44),
            ],
            RobotExtension::none(),
        );
        config.robot_radius_m = 0.44 * std::f64::consts::SQRT_2;
        config.heading = HeadingSpec::hold(2.126591446572341);
        config.constraints.max_velocity_mps = 4.5;
        config.constraints.max_acceleration_mps2 = 6.0;
        config.constraints.max_centripetal_mps2 = 8.0;
        config.end_position = Point2d::new(15.163212651945097, 7.530486794793266);
        let start = Point2d::new(8.317781696594267, 2.9426551198690323);
        let preferred = Replanner::plan_route_cached(&config, start, None).unwrap();
        config.obstacle_margin_m = 0.0;
        let physical = Replanner::plan_route_cached(&config, start, None).unwrap();
        assert!(preferred.duration_s() <= physical.duration_s() * 1.025);
    }

    #[test]
    fn preferred_gap_cannot_turn_a_clear_tower_approach_into_physical_contact() {
        let mut config = config(1.5);
        config.pack = Arc::new(
            parse_game_pack(
                &std::fs::read_to_string(
                    std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
                        .join("../../assets/fields/rebuilt-2026.toml"),
                )
                .unwrap(),
            )
            .unwrap(),
        );
        config.robot_footprint = RobotFootprint::new(
            vec![
                Point2d::new(-0.44, -0.44),
                Point2d::new(0.44, -0.44),
                Point2d::new(0.44, 0.44),
                Point2d::new(-0.44, 0.44),
            ],
            RobotExtension::none(),
        );
        config.robot_radius_m = 0.44 * std::f64::consts::SQRT_2;
        config.heading = HeadingSpec::hold(1.2691074937826454);
        config.end_position = Point2d::new(1.634342181793567, 3.2224947007924136);
        let trajectory = Replanner::plan_route_cached(
            &config,
            Point2d::new(1.7969364416330404, 4.6741744264354015),
            None,
        )
        .unwrap();
        let body = config
            .robot_footprint
            .as_ref()
            .unwrap()
            .effective_vertices();
        let (s, c) = config.heading.start_heading_rad.sin_cos_p();
        for i in 0..=4000 {
            let p = trajectory
                .sample(trajectory.duration_s() * i as f64 / 4000.0)
                .position;
            let placed: Vec<_> = body
                .iter()
                .map(|v| Point2d::new(p.x_m + c * v.x_m - s * v.y_m, p.y_m + s * v.x_m + c * v.y_m))
                .collect();
            for obstacle in &config.pack.obstacles {
                assert!(
                    crate::geometry::outline_shape_clearance(&placed, &obstacle.shape) >= -1e-7
                );
            }
        }
    }
}
