//! Whether a Setlist route after an auto's first must drive to its start
//! before it runs. The bindings decide it from the live pose as the route
//! starts; the core decides it from the authored end of the route before as
//! that route chooses whether to end moving into the next one
//! ([`crate::auto_runtime::AutoRuntime::flow_into`]). Both read the cases in
//! `tests/fixtures/sequencing/routeJoins.json`.

use crate::field::Pose2d;
use crate::portable_math::PortableMath;
use crate::spline::Vector2d;

/// a gap measured at the tolerance itself still meets
const SLACK: f64 = 1e-12;

/// How the route before the join ended moving into it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct JoinFlow {
    /// the field-frame velocity it left the robot with
    pub travel: Vector2d,
    /// its last leg's moving handover distance: the tracking error that
    /// starts a replan
    pub reach_m: f64,
}

/// The translation offset of `live` from `start` that the tolerance is
/// compared with. At rest it is the whole distance. After a route that
/// ended moving, the robot has passed through the start while it stands
/// within the moving handover distance of it, along its travel and across
/// it; the parts of the offset beyond that distance count. A travel at rest
/// or not finite compares as no flow.
pub fn translation_offset(live: Pose2d, start: Pose2d, flow: Option<JoinFlow>) -> f64 {
    let (dx, dy) = (live.x_m - start.x_m, live.y_m - start.y_m);
    let Some(flow) = flow else {
        return dx.hypot_p(dy);
    };
    let speed = flow.travel.dx_m.hypot_p(flow.travel.dy_m);
    if !(speed.is_finite() && speed > 0.0 && flow.reach_m.is_finite()) {
        return dx.hypot_p(dy);
    }
    let reach = flow.reach_m.max(0.0);
    let along = (dx * flow.travel.dx_m + dy * flow.travel.dy_m) / speed;
    let across = (dy * flow.travel.dx_m - dx * flow.travel.dy_m) / speed;
    (along.abs() - reach)
        .max(0.0)
        .hypot_p((across.abs() - reach).max(0.0))
}

/// Whether the heading of `live` misses `start`'s by more than
/// `heading_tolerance_rad`, wrapped.
pub fn heading_off(live: Pose2d, start: Pose2d, heading_tolerance_rad: f64) -> bool {
    let error = live.theta_rad - start.theta_rad;
    error.sin_p().atan2_p(error.cos_p()).abs() > heading_tolerance_rad + SLACK
}

/// True when `live` misses `start` by more than `translation_tolerance_m`
/// ([`translation_offset`]), or, with `compare_heading` on a holonomic
/// drive, by more than `heading_tolerance_rad` of heading. A differential
/// drive's connecting drive ends on arriving in position, so its heading is
/// not compared. Both poses are in the route's runtime frame. A pose with a
/// component that is not finite never needs one: there is nothing to plan
/// from.
pub fn needs_connector(
    live: Pose2d,
    start: Pose2d,
    compare_heading: bool,
    differential: bool,
    tolerances: (f64, f64),
    flow: Option<JoinFlow>,
) -> bool {
    let finite = |p: Pose2d| p.x_m.is_finite() && p.y_m.is_finite() && p.theta_rad.is_finite();
    if !finite(live) || !finite(start) {
        return false;
    }
    if translation_offset(live, start, flow) > tolerances.0 + SLACK {
        return true;
    }
    compare_heading && !differential && heading_off(live, start, tolerances.1)
}

/// Whether the join compares headings at all: whenever the next route's
/// first waypoint names a heading, unless the route before it ends on a
/// dynamic heading.
pub fn compares_heading(previous_end_static: bool, next_start_free: bool) -> bool {
    previous_end_static && !next_start_free
}
