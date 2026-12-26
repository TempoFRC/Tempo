//! How long each leg's plan takes, measured over the corpus of
//! `leg_start_latency.rs`: 120 three-leg autos per pack and clearance
//! model, half of them flipped to the red alliance, on the shipped pack, the
//! Field pack, four traced-U packs and twelve random packs, for a point
//! robot of radius 0.622 m and a 0.88 m square holding its heading, turning
//! through keyframes and facing its travel.
//!
//! Each route runs through `AutoRuntime` under `PlanningMode::Replay` with
//! ideal simulated physics. The runtime is built, its background bakes are
//! let finish, it is warmed, and every plan the auto then makes is timed on
//! the thread that makes it (`PlanGraphCache::time_plans`). After every
//! tick the probe waits until the worker pool has nothing outstanding, so
//! one plan runs at a time on an otherwise idle process and its wall time is
//! the plan's own, without the hand-off to and from the worker.
//!
//! Wall time is an observation, not a pass/fail threshold, so the test only
//! prints. Run it in release:
//!
//!     cargo test --release -p tempo-core --test leg_plan_time -- --ignored --nocapture
//!
//! Columns, times in milliseconds:
//!
//! - `plans`, `p50`, `p95`, `p99`, `max`: the plans the auto made after its
//!   first tick, one per leg after the first where the look-ahead plan is
//!   taken, more where a leg plans again from where it starts;
//! - `fails`, `fail max`: how many of those found no route, and the longest;
//! - `warm p50`, `warm max`: the first leg's plan, made by `warm`;
//! - `bg p50`, `bg max`: from `warm` until the work it left the worker pool
//!   is done, the first plan's bakes and the warm-up's retry bakes, which a
//!   robot runs while disabled;
//! - `new p50`, `new max`, `wup max`: `AutoRuntime::new`, and from `warm`
//!   until the first plan a worker makes for it has landed, on a runtime
//!   built as a robot builds it (`PlanningMode::Robot`, on a pack no
//!   runtime has baked): the cost a route's warm-up pays while the robot is
//!   disabled;
//! - `digest`: every command of the cell's routes, the plans' count and
//!   every bit of each route's trajectories, warm-up's included, for
//!   comparing two builds.
//!
//! The last rows pool every cell, and the shipped pack's cells. `TEMPO_LEG_ROUTES`,
//! `TEMPO_LEG_PACK` and `TEMPO_LEG_MODE` narrow the corpus as in
//! `leg_start_latency.rs`, `TEMPO_LEG_ONLY=<i>,<j>` to the routes of those
//! indices, `TEMPO_LEG_REPEAT=<n>` runs each route n times and reports the
//! last, for a profiler, `TEMPO_LEG_SHOW=1` writes each route's JSON to
//! stderr, `TEMPO_PLAN_NO_STARTUP=1` skips the robot-built
//! runtimes, and `TEMPO_PLAN_DUMP=<file>` writes one line per plan:
//! pack, mode, route, `warm` or `auto`, nanoseconds, 1 if it found a
//! route or 0 if not, and the plan's phase words in the order of
//! `tempo_core::pathfinding::plan_probe`: nanoseconds in the graph
//! searches, their retries, smoothing, the spline fit, the velocity profile
//! and the face-travel heading check, then the stage the search reached,
//! the barriers' refusals, the kept routes served, the largest graph's
//! nodes, the searches made, the keys the cache held no entry for and the
//! duration of the trajectory found, in microseconds, then the counters of
//! graph, certificate and math work, which read zero unless the probe is
//! built with `TEMPO_PLAN_COUNTERS=1` in the environment.
//!
//! `TEMPO_QUALITY_OUT=<file>` writes one line per route of the corpus and
//! per run of the ten-leg autos: the route, the simulated time at which the
//! auto completed, its plans, the plans that found no route, the
//! trajectories' summed duration in microseconds, the least clearance of the
//! body along every installed trajectory from what neither of its ends
//! touches and no parked leg end reaches, the trajectories that came more
//! than a micrometre into such an obstacle, the trajectories installed, the
//! plans' summed and longest wall time in nanoseconds, and the digests of
//! every command the route sent and of the distinct trajectories its plans
//! found, then the minimum signed clearance including authored contact and
//! the minimum rectangle and wall clearance relative to each installed leg's
//! endpoint penetration depth, the simulated time after which the robot no
//! longer moved, the replans, and the largest distance (m) and heading
//! difference (rad) between the simulated robot and the reference it drove
//! toward. `TEMPO_LEG_LAG=<s>` gives the simulated
//! drivetrain a first-order lag and the route that follower latency,
//! `TEMPO_LEG_PLANT=<share>` limits its acceleration to that share of the
//! route's, `TEMPO_LEG_NOISE=<m>` adds odometry noise a loop and
//! `TEMPO_LEG_SEED=<n>` seeds it. `TEMPO_LEG_PLANT_LIMITS=1` plans each route
//! at the acceleration that plant reaches, along and across the way, as a
//! calibrated robot would.
//! Two builds' files compare route by route. A loaded host now and
//! then makes a duplicate plan, which moves the plan count, the summed
//! duration and the cell's digest but neither command nor distinct-plan digest, so
//! those compare two builds bit for bit.
//!
//! `TEMPO_LEG_OMEGA=<rad/s>` gives the corpus routes and the ten-leg autos a
//! turn-rate cap and `TEMPO_LEG_ALPHA=<rad/s^2>` the angular acceleration
//! their commands obey (`outputAngularAccelerationRadS2`), 12.57 under a cap
//! when unset, as every binding writes one. With neither set the ten-leg
//! autos plan under the two a binding writes for the swerve of the guides
//! and the bench robots ([`BINDING_ANGULAR_LIMITS`]), and
//! `TEMPO_LEG_ALPHA=none` plans them with neither, which only a
//! hand-written route does. Each corpus row is followed by
//! the legs its routes skipped for want of a route, and `TEMPO_LEG_SHOW=1`
//! names them per route.
//!
//! `TEMPO_LEG_SIM_S=<s>` runs each route and auto for up to that many
//! simulated seconds, 40 and 60 by default, so that two builds' skipped legs
//! compare over the legs both reach.
//!
//! `TEMPO_LEG_SMOOTH=1` passes the corpus routes through their two junctions
//! at speed, between legs of 3.5 and 4.5 m/s top speed.
//! `TEMPO_LEG_CARRY_FRACTION=<f>` selects the through junctions' fraction in
//! `(0, 1]`, defaulting to 1. Stops keep their authored behavior. This compares
//! Composer carry defaults over the same routes and explicit stop choices.
//! `TEMPO_LEG_CACHE_ROUND=warm` measures each corpus route after one complete
//! run against the same pack and plan cache.

#![allow(clippy::disallowed_methods)]

use std::io::Write;
use std::sync::Arc;
use std::time::{Duration, Instant};

use serde_json::{json, Value};
use tempo_core::auto_runtime::{
    route_from_json, AutoPhase, AutoRuntime, AutoTick, AutoTickInputs, PlanningMode,
};
use tempo_core::field::{parse_game_pack, Alliance, GamePack, Point2d, Pose2d, Shape};
use tempo_core::geometry::{
    distance_point_to_segment, outline_box_clearance, outline_shape_clearance, point_in_shape,
};
use tempo_core::pathfinding::{plan_cache_for_pack, plan_probe, PlanRecord};
use tempo_core::sim_physics::{SimPhysics, SimPhysicsConfig};

/// Allocation accounting is compiled only into heap-probe binaries.
mod heap_probe {
    use std::alloc::{GlobalAlloc, Layout, System};
    use std::sync::atomic::{AtomicUsize, Ordering::Relaxed};

    pub const ON: bool = option_env!("TEMPO_HEAP_PROBE").is_some();
    static LIVE: AtomicUsize = AtomicUsize::new(0);
    static PEAK: AtomicUsize = AtomicUsize::new(0);
    pub struct Allocator;

    unsafe impl GlobalAlloc for Allocator {
        unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
            let ptr = System.alloc(layout);
            if ON && !ptr.is_null() {
                let live = LIVE.fetch_add(layout.size(), Relaxed) + layout.size();
                PEAK.fetch_max(live, Relaxed);
            }
            ptr
        }
        unsafe fn alloc_zeroed(&self, layout: Layout) -> *mut u8 {
            let ptr = System.alloc_zeroed(layout);
            if ON && !ptr.is_null() {
                let live = LIVE.fetch_add(layout.size(), Relaxed) + layout.size();
                PEAK.fetch_max(live, Relaxed);
            }
            ptr
        }
        unsafe fn dealloc(&self, ptr: *mut u8, layout: Layout) {
            if ON {
                LIVE.fetch_sub(layout.size(), Relaxed);
            }
            System.dealloc(ptr, layout);
        }
        unsafe fn realloc(&self, ptr: *mut u8, layout: Layout, size: usize) -> *mut u8 {
            let ptr = System.realloc(ptr, layout, size);
            if ON && !ptr.is_null() {
                let live = if size >= layout.size() {
                    LIVE.fetch_add(size - layout.size(), Relaxed) + size - layout.size()
                } else {
                    LIVE.fetch_sub(layout.size() - size, Relaxed) - (layout.size() - size)
                };
                PEAK.fetch_max(live, Relaxed);
            }
            ptr
        }
    }
    pub fn live() -> usize {
        LIVE.load(Relaxed)
    }
    pub fn reset_peak() {
        PEAK.store(live(), Relaxed);
    }
    pub fn peak() -> usize {
        PEAK.load(Relaxed)
    }
}

#[global_allocator]
static ALLOCATOR: heap_probe::Allocator = heap_probe::Allocator;

/// a fixed-seed generator in [0, 1)
struct Seeded(u64);

impl Seeded {
    fn next(&mut self) -> f64 {
        self.0 = self
            .0
            .wrapping_mul(6_364_136_223_846_793_005)
            .wrapping_add(1_442_695_040_888_963_407);
        (self.0 >> 11) as f64 / (1u64 << 53) as f64
    }

    fn between(&mut self, lo: f64, hi: f64) -> f64 {
        lo + (hi - lo) * self.next()
    }
}

/// a U of `corners` traced with `points` points, each but the corners moved
/// off its side by up to `jitter`
fn traced_u(points: usize, jitter: f64, tracing: u64) -> String {
    let corners: [(f64, f64); 8] = [
        (3.0, 2.0),
        (5.2, 2.0),
        (5.2, 4.5),
        (4.7, 4.5),
        (4.7, 2.5),
        (3.5, 2.5),
        (3.5, 4.5),
        (3.0, 4.5),
    ];
    let n = corners.len();
    let side = |i: usize| {
        let (a, b) = (corners[i], corners[(i + 1) % n]);
        (b.0 - a.0).hypot(b.1 - a.1)
    };
    let perimeter: f64 = (0..n).map(side).sum();
    let mut seeded = Seeded(0x7a5e_d1e7 + tracing);
    let mut ring = Vec::new();
    for i in 0..n {
        let (a, b) = (corners[i], corners[(i + 1) % n]);
        let length = side(i);
        let steps = ((points as f64 * length / perimeter).round() as usize).max(1);
        let (nx, ny) = ((b.1 - a.1) / length, -(b.0 - a.0) / length);
        for j in 0..steps {
            let t = j as f64 / steps as f64;
            let off = if j == 0 {
                0.0
            } else {
                (2.0 * seeded.next() - 1.0) * jitter
            };
            ring.push(format!(
                "[{:?}, {:?}]",
                a.0 + (b.0 - a.0) * t + nx * off,
                a.1 + (b.1 - a.1) * t + ny * off
            ));
        }
    }
    format!(
        "[meta]\nname = \"Traced\"\nyear = 2026\nversion = 1\n\n[field]\nlengthM = 12.0\n\
         widthM = 8.0\norigin = \"alwaysBlue\"\nsymmetry = \"none\"\n\n[[obstacles]]\n\
         id = \"traced\"\nshape = \"polygon\"\nverticesM = [{}]\n",
        ring.join(", ")
    )
}

/// five to nine rectangles, circles, convex polygons and Ls on the blue half
/// of a rotationally symmetric 16 x 8 m field
fn random_pack(seed: u64) -> String {
    let mut seeded = Seeded(seed);
    let mut out = String::from(
        "[meta]\nname = \"Random\"\nyear = 2026\nversion = 1\n\n[field]\nlengthM = 16.0\n\
         widthM = 8.0\norigin = \"alwaysBlue\"\nsymmetry = \"rotational\"\n",
    );
    let count = 5 + (seeded.next() * 5.0) as usize;
    for i in 0..count {
        let kind = seeded.next();
        let (cx, cy) = (seeded.between(1.5, 7.5), seeded.between(1.0, 7.0));
        let polygon = |points: Vec<(f64, f64)>| {
            points
                .iter()
                .map(|(x, y)| format!("[{x:?}, {y:?}]"))
                .collect::<Vec<_>>()
                .join(", ")
        };
        if kind < 0.4 {
            let (w, h) = (seeded.between(0.2, 1.4), seeded.between(0.2, 1.4));
            out += &format!(
                "\n[[obstacles]]\nid = \"r{i}\"\nshape = \"rectangle\"\nminM = [{:?}, {:?}]\n\
                 maxM = [{:?}, {:?}]\n",
                cx - w / 2.0,
                cy - h / 2.0,
                cx + w / 2.0,
                cy + h / 2.0
            );
        } else if kind < 0.6 {
            let r = seeded.between(0.15, 0.6);
            out += &format!(
                "\n[[obstacles]]\nid = \"c{i}\"\nshape = \"circle\"\ncenterM = [{cx:?}, {cy:?}]\n\
                 radiusM = {r:?}\n"
            );
        } else if kind < 0.85 {
            let n = 5 + (seeded.next() * 4.0) as usize;
            let (r, phase) = (
                seeded.between(0.3, 0.8),
                seeded.between(0.0, std::f64::consts::TAU),
            );
            let points = (0..n)
                .map(|k| {
                    let a = phase + k as f64 * std::f64::consts::TAU / n as f64;
                    (cx + r * a.cos(), cy + r * a.sin())
                })
                .collect();
            out += &format!(
                "\n[[obstacles]]\nid = \"p{i}\"\nshape = \"polygon\"\nverticesM = [{}]\n",
                polygon(points)
            );
        } else {
            let (s, t) = (seeded.between(0.6, 1.2), seeded.between(0.15, 0.35));
            let points = vec![
                (cx, cy),
                (cx + s, cy),
                (cx + s, cy + t),
                (cx + t, cy + t),
                (cx + t, cy + s),
                (cx, cy + s),
            ];
            out += &format!(
                "\n[[obstacles]]\nid = \"l{i}\"\nshape = \"polygon\"\nverticesM = [{}]\n",
                polygon(points)
            );
        }
    }
    out
}

#[derive(Clone, Copy, PartialEq, Debug)]
enum Mode {
    Point,
    Held,
    Rotating,
    Travel,
}

/// how far `p` stands from `shape`'s outline, zero inside it
fn shape_distance(p: Point2d, shape: &Shape) -> f64 {
    if point_in_shape(p, shape) {
        return 0.0;
    }
    match shape {
        Shape::Rectangle { min, max } => {
            let dx = (min.x_m - p.x_m).max(0.0).max(p.x_m - max.x_m);
            let dy = (min.y_m - p.y_m).max(0.0).max(p.y_m - max.y_m);
            dx.hypot(dy)
        }
        Shape::Circle { center, radius_m } => {
            ((p.x_m - center.x_m).hypot(p.y_m - center.y_m) - radius_m).max(0.0)
        }
        Shape::Polygon { vertices } => {
            let n = vertices.len();
            (0..n)
                .map(|i| distance_point_to_segment(p, vertices[i], vertices[(i + 1) % n]))
                .fold(f64::INFINITY, f64::min)
        }
    }
}

/// a point 0.3 m inside the field bounds whose nearest obstacle stands at
/// least `clear` off
fn pick_point(pack: &GamePack, seeded: &mut Seeded, clear: f64) -> Point2d {
    let (lo, hi) = pack.coordinate_bounds();
    loop {
        let p = Point2d::new(
            seeded.between(lo.x_m + 0.3, hi.x_m - 0.3),
            seeded.between(lo.y_m + 0.3, hi.y_m - 0.3),
        );
        let nearest = pack
            .obstacles
            .iter()
            .map(|o| shape_distance(p, &o.shape))
            .fold(f64::INFINITY, f64::min);
        if nearest > 0.0 && nearest >= clear {
            return p;
        }
    }
}

fn carry_fraction() -> f64 {
    let fraction = std::env::var("TEMPO_LEG_CARRY_FRACTION")
        .map(|value| value.parse::<f64>().expect("carry fraction is a number"))
        .unwrap_or(1.0);
    assert!(
        fraction > 0.0 && fraction <= 1.0,
        "carry fraction is in (0, 1]"
    );
    fraction
}

/// `TEMPO_LEG_FREE=1` makes the probe's holding legs name no heading, so
/// free legs before a leg with a waypoint heading turn toward it:
/// `Some(true)`. `TEMPO_LEG_FREE=fixed` gives each of them the next waypoint
/// heading instead, the same route with every heading fixed: `Some(false)`.
fn free_headings() -> Option<bool> {
    match std::env::var("TEMPO_LEG_FREE").as_deref() {
        Ok("1") => Some(true),
        Ok("fixed") => Some(false),
        _ => None,
    }
}

/// Give every holding leg before a leg with a waypoint heading that heading,
/// reached at its own end, the chain of start headings following.
fn fix_holding_legs(segments: &mut [Value]) {
    let mut next_end: Option<Value> = None;
    for segment in segments.iter_mut().rev() {
        let rotation = &mut segment["rotation"];
        let keyframes = rotation["keyframes"]
            .as_array()
            .cloned()
            .unwrap_or_default();
        if rotation["faceTravel"] == json!(true) {
            next_end = None;
        } else if keyframes.is_empty() {
            if let Some(end) = &next_end {
                rotation["keyframes"] = json!([[1.0, end.clone(), null]]);
            }
        } else {
            next_end = Some(keyframes[0][1].clone());
        }
    }
    for i in 1..segments.len() {
        let previous = segments[i - 1]["rotation"].clone();
        if previous["faceTravel"] == json!(true) {
            continue;
        }
        let end = previous["keyframes"]
            .as_array()
            .and_then(|k| k.last())
            .map_or_else(|| previous["startHeadingRad"].clone(), |k| k[1].clone());
        segments[i]["rotation"]["startHeadingRad"] = end;
    }
}

/// The route's turn-rate cap (rad/s) and the angular acceleration its
/// commands obey (rad/s^2), from `TEMPO_LEG_OMEGA` and `TEMPO_LEG_ALPHA`:
/// none and none by default, and 12.57 rad/s^2 under a cap with no
/// acceleration named, as a binding derives one from its drive model.
fn angular_limits() -> (f64, Value) {
    let number = |name: &str| std::env::var(name).ok().and_then(|v| v.parse::<f64>().ok());
    let omega = number("TEMPO_LEG_OMEGA").unwrap_or(0.0);
    let alpha = number("TEMPO_LEG_ALPHA").or((omega > 0.0).then_some(12.57));
    (omega, alpha.map_or(Value::Null, |a| json!(a)))
}

/// The turn-rate cap (rad/s) and the angular acceleration (rad/s^2) every
/// binding writes into a route's config (`maxAngularVelocityRadS`,
/// `outputAngularAccelerationRadS2`) for the swerve of the guides and the
/// bench robots: 0.3 m module offsets, a 0.71 m frame with 9 cm bumpers,
/// 55 kg, 60 A and the MK4i's default Colson grip (`configs.guidesSwerve` of
/// `tests/fixtures/api/defaultAngularLimits.json`). The ten-leg autos plan
/// under them unless the environment names others ([`auto_angular_limits`]).
const BINDING_ANGULAR_LIMITS: (f64, f64) = (10.774082542378444, 28.34237166123131);

/// [`angular_limits`] for a ten-leg auto: [`BINDING_ANGULAR_LIMITS`] where
/// the environment names neither a cap nor an acceleration.
fn auto_angular_limits() -> (f64, Value) {
    let named = |name: &str| std::env::var_os(name).is_some();
    if named("TEMPO_LEG_OMEGA") || named("TEMPO_LEG_ALPHA") {
        return angular_limits();
    }
    let (omega, alpha) = BINDING_ANGULAR_LIMITS;
    (omega, json!(alpha))
}

/// a three-leg route, every leg its own planning unit, with seven ends in
/// ten clear of every obstacle by the body's reach and the rest parked
/// within 5 cm of one
fn route_json(pack: &GamePack, mode: Mode, seed: u64, red: bool, smooth: bool) -> String {
    route_json_limited(pack, mode, seed, red, smooth, angular_limits())
}

/// [`route_json`] with the turn-rate cap and angular acceleration `limits`
/// of [`angular_limits`]
fn route_json_limited(
    pack: &GamePack,
    mode: Mode,
    seed: u64,
    red: bool,
    smooth: bool,
    limits: (f64, Value),
) -> String {
    let fraction = carry_fraction();
    let mut seeded = Seeded(seed);
    let clear = |seeded: &mut Seeded| if seeded.next() < 0.7 { 0.66 } else { 0.05 };
    let reach = clear(&mut seeded);
    let start = pick_point(pack, &mut seeded, reach);
    let held = seeded.between(-3.1, 3.1);
    let mut heading = held;
    let segments: Vec<Value> = (0..3)
        .map(|leg| {
            let reach = clear(&mut seeded);
            let target = pick_point(pack, &mut seeded, reach);
            let rotation = match mode {
                Mode::Point | Mode::Held => {
                    json!({"startHeadingRad": held, "faceTravel": false, "keyframes": []})
                }
                Mode::Travel => {
                    json!({"startHeadingRad": heading, "faceTravel": true, "keyframes": []})
                }
                Mode::Rotating => {
                    let end = seeded.between(-3.1, 3.1);
                    let rotation = json!({"startHeadingRad": heading, "faceTravel": false,
                        "keyframes": [[1.0, end, null]]});
                    heading = end;
                    rotation
                }
            };
            let mut segment = json!({
                "target": [target.x_m, target.y_m],
                "constraints": [4.5, 6.0, 8.0, 0.0, 0.0, 0.0],
                "rotation": rotation,
                "runBefore": [], "runDuring": [], "runAfter": [], "triggers": [],
                "hasUntil": false, "followBase": "TRAJECTORY", "followScalar": 0.0,
                "curveStyle": "SMOOTH"
            });
            if smooth && leg > 0 {
                // a smooth junction between legs of different top speeds,
                // which plan apart and hand over at the junction's speed
                segment["junction"] = json!({"type": "smooth", "fraction": fraction});
                segment["constraints"][0] = json!(if leg == 1 { 3.5 } else { 4.5 });
            }
            segment
        })
        .collect();
    let half = 0.44;
    let (omega, alpha) = limits;
    let footprint = if mode == Mode::Point {
        json!([])
    } else {
        json!([[-half, -half], [half, -half], [half, half], [-half, half]])
    };
    json!({
        "originAlliance": "BLUE",
        "startPose": [start.x_m, start.y_m, held],
        "config": {
            "robotRadiusM": if mode == Mode::Point { 0.622 } else { half * std::f64::consts::SQRT_2 },
            "gains": [3.0, 0.0, 0.1, 4.0, 0.0, 0.1],
            "replan": {"enabled": true, "trackingErrorThresholdM": 0.25, "minIntervalS": 0.1,
                "blendDurationS": 0.25, "asyncReplan": false},
            "translationTolM": 0.05,
            "rotationTolRad": 0.0523,
            "preplanAhead": 2,
            "maxAngularVelocityRadS": omega,
            "outputAngularAccelerationRadS2": alpha,
            "followerLatencyS": 0.0,
            "footprint": footprint,
            "footprintPlainCircle": mode == Mode::Point,
        },
        "avoidZoneMask": pack.default_avoid_mask().to_string(),
        "segments": segments,
        "runtimeAlliance": if red { "RED" } else { "BLUE" },
    })
    .to_string()
}

/// a ten-leg auto as a team authors one, from a point clear of every
/// obstacle by the body's reach: legs of 1 to 7 m, each to a point as clear
/// or, one in five, parked within 5 cm of an obstacle; four legs in ten
/// holding the heading, three facing along their travel and three turning
/// to a new heading; one junction in three passed through at speed, the
/// rest stops. Every leg starts where the one before ends. Its config
/// carries the angular limits a binding writes ([`auto_angular_limits`]).
fn auto_json(pack: &GamePack, seed: u64, red: bool) -> String {
    let fraction = carry_fraction();
    let mut seeded = Seeded(seed);
    let start = pick_point(pack, &mut seeded, 0.66);
    let first_heading = seeded.between(-3.1, 3.1);
    let mut heading = first_heading;
    let mut from = start;
    let segments: Vec<Value> = (0..10)
        .map(|leg| {
            let target = loop {
                let reach = if seeded.next() < 0.8 { 0.66 } else { 0.05 };
                let p = pick_point(pack, &mut seeded, reach);
                let length = (p.x_m - from.x_m).hypot(p.y_m - from.y_m);
                if (1.0..=7.0).contains(&length) {
                    break p;
                }
            };
            let kind = seeded.next();
            let rotation = if kind < 0.4 && free_headings() == Some(true) {
                json!({"startHeadingRad": heading, "faceTravel": false, "keyframes": [],
                    "freeHeading": true})
            } else if kind < 0.4 {
                json!({"startHeadingRad": heading, "faceTravel": false, "keyframes": []})
            } else if kind < 0.7 {
                let rotation =
                    json!({"startHeadingRad": heading, "faceTravel": true, "keyframes": []});
                heading = (target.y_m - from.y_m).atan2(target.x_m - from.x_m);
                rotation
            } else {
                let end = seeded.between(-3.1, 3.1);
                let rotation = json!({"startHeadingRad": heading, "faceTravel": false,
                    "keyframes": [[1.0, end, null]]});
                heading = end;
                rotation
            };
            from = target;
            let mut segment = json!({
                "target": [target.x_m, target.y_m],
                "constraints": [4.5, 6.0, 8.0, 0.0, 0.0, 0.0],
                "rotation": rotation,
                "runBefore": [], "runDuring": [], "runAfter": [], "triggers": [],
                "hasUntil": false, "followBase": "TRAJECTORY", "followScalar": 0.0,
                "curveStyle": "SMOOTH"
            });
            if leg > 0 && seeded.next() < 1.0 / 3.0 {
                segment["junction"] = json!({"type": "smooth", "fraction": fraction});
            }
            segment
        })
        .collect();
    let mut segments = segments;
    if free_headings() == Some(false) {
        fix_holding_legs(&mut segments);
    }
    let half = 0.44;
    let (omega, alpha) = auto_angular_limits();
    json!({
        "originAlliance": "BLUE",
        "startPose": [start.x_m, start.y_m, first_heading],
        "config": {
            "robotRadiusM": half * std::f64::consts::SQRT_2,
            "gains": [3.0, 0.0, 0.1, 4.0, 0.0, 0.1],
            "replan": {"enabled": true, "trackingErrorThresholdM": 0.25, "minIntervalS": 0.1,
                "blendDurationS": 0.25, "asyncReplan": false},
            "translationTolM": 0.05,
            "rotationTolRad": 0.0523,
            "preplanAhead": 2,
            "maxAngularVelocityRadS": omega,
            "outputAngularAccelerationRadS2": alpha,
            "followerLatencyS": 0.0,
            "footprint": [[-half, -half], [half, -half], [half, half], [-half, half]],
            "footprintPlainCircle": false,
        },
        "avoidZoneMask": pack.default_avoid_mask().to_string(),
        "segments": segments,
        "runtimeAlliance": if red { "RED" } else { "BLUE" },
    })
    .to_string()
}

/// The simulated seconds a route or auto may run before it is cut off:
/// `TEMPO_LEG_SIM_S` where set, else `default`. A slower build reaches fewer
/// legs within the default, so comparing two builds' skipped legs needs a
/// limit both finish within.
fn sim_limit_s(default: f64) -> f64 {
    std::env::var("TEMPO_LEG_SIM_S")
        .ok()
        .and_then(|value| value.parse().ok())
        .unwrap_or(default)
}

/// wait until every plan and bake a runtime handed to the worker pool has
/// finished
fn let_background_finish() {
    let deadline = Instant::now() + Duration::from_secs(600);
    while tempo_core::worker_pool::outstanding() + tempo_core::worker_pool::running() > 0
        && Instant::now() < deadline
    {
        std::thread::sleep(Duration::from_micros(50));
    }
}

/// each plan's wall time in nanoseconds and whether it found a route
fn times(records: &[PlanRecord]) -> Vec<(u64, bool)> {
    records.iter().map(|r| (r.ns, r.digest.is_some())).collect()
}

/// FNV-1a over 64-bit words
fn fold(digest: &mut u64, word: u64) {
    for byte in word.to_le_bytes() {
        *digest ^= u64::from(byte);
        *digest = digest.wrapping_mul(0x100_0000_01b3);
    }
}

/// one route's plans, each one's wall time in nanoseconds and whether it
/// found a route, and its commands
struct Run {
    /// the first leg's plan, made by `warm`
    warm_ns: Vec<(u64, bool)>,
    /// each plan's phases ([`plan_probe`]), the warm-up's first
    phases: Vec<plan_probe::Phases>,
    /// the plans made after the auto's first tick
    auto_ns: Vec<(u64, bool)>,
    /// the wall time from `warm` until the work it left the worker pool is
    /// done: the first plan's bakes and the warm-up's retry bakes
    background_ns: u64,
    digest: u64,
    /// every command of the route alone, and the distinct trajectories its
    /// plans found: the same for one build whatever duplicate plans the
    /// host's load made
    commands: u64,
    distinct: u64,
    /// the drive's quality, including clearance when measured
    quality: Quality,
    /// the legs the auto skipped for want of a route, by index
    skipped: Vec<u32>,
    completed: bool,
    final_pose: Pose2d,
    holds: (u32, f64),
}

/// how a route drove: when it finished on the auto clock, and the least
/// clearance of the body along every trajectory it installed
#[derive(Clone, Copy, Debug)]
struct Quality {
    /// the simulated time at which the auto completed, or the 40 s cap
    complete_s: f64,
    /// the simulated time after which the robot no longer moved
    settle_s: f64,
    /// the replans the route made
    replans: u32,
    /// the largest distance from the simulated robot to the reference it
    /// drove toward, and the largest heading difference
    tracking_m: f64,
    tracking_rad: f64,
    /// the least clearance of the body along any installed trajectory from
    /// an obstacle, terrain or wall that neither end of that trajectory
    /// touches
    min_clear_m: f64,
    /// Signed clearance including every authored contact approach.
    raw_min_clear_m: f64,
    /// Rectangle and wall clearance relative to the deeper endpoint penetration.
    endpoint_relative_clear_m: f64,
    /// installed trajectories whose body came more than a micrometre into
    /// such an obstacle
    touched: u32,
    /// trajectories installed
    trajectories: u32,
}

/// the body a route's JSON describes, its footprint or a circle of its
/// radius when it has none, and the ends of its legs
struct Body {
    outline: Option<Vec<Point2d>>,
    /// the radius of the circle, or the reach of the footprint
    reach_m: f64,
    /// the start and each leg's target
    ends: Vec<Point2d>,
}

impl Body {
    fn of(json: &str) -> Self {
        let value: Value = serde_json::from_str(json).expect("route json");
        let config = &value["config"];
        let point = |p: &Value| Point2d::new(p[0].as_f64().unwrap(), p[1].as_f64().unwrap());
        let footprint: Vec<Point2d> = config["footprint"]
            .as_array()
            .map(|points| points.iter().map(point).collect())
            .unwrap_or_default();
        let ends = std::iter::once(point(&value["startPose"]))
            .chain(
                value["segments"]
                    .as_array()
                    .unwrap()
                    .iter()
                    .map(|s| point(&s["target"])),
            )
            .collect();
        let reach_m = config["robotRadiusM"].as_f64().unwrap();
        Body {
            outline: (footprint.len() >= 3).then_some(footprint),
            reach_m,
            ends,
        }
    }

    /// the signed clearance of the body at `pose` from each obstacle, then
    /// each terrain, then the walls; a circle of the body's reach when
    /// `round`
    fn clearances(
        &self,
        pack: &GamePack,
        pose: tempo_core::field::Pose2d,
        round: bool,
    ) -> Vec<f64> {
        let (lo, hi) = pack.coordinate_bounds();
        let shapes = pack
            .obstacles
            .iter()
            .map(|o| &o.shape)
            .chain(pack.terrain.iter().map(|t| &t.obstacle.shape));
        match self.outline.as_ref().filter(|_| !round) {
            None => {
                let r = self.reach_m;
                let p = Point2d::new(pose.x_m, pose.y_m);
                let wall = (p.x_m - lo.x_m)
                    .min(hi.x_m - p.x_m)
                    .min(p.y_m - lo.y_m)
                    .min(hi.y_m - p.y_m);
                shapes
                    .map(|shape| {
                        if point_in_shape(p, shape) {
                            -r
                        } else {
                            shape_distance(p, shape) - r
                        }
                    })
                    .chain(std::iter::once(wall - r))
                    .collect()
            }
            Some(outline) => {
                let (s, c) = pose.theta_rad.sin_cos();
                let at: Vec<Point2d> = outline
                    .iter()
                    .map(|v| {
                        Point2d::new(
                            pose.x_m + v.x_m * c - v.y_m * s,
                            pose.y_m + v.x_m * s + v.y_m * c,
                        )
                    })
                    .collect();
                shapes
                    .map(|shape| outline_shape_clearance(&at, shape))
                    .chain(std::iter::once(outline_box_clearance(&at, lo, hi)))
                    .collect()
            }
        }
    }

    /// Separating-axis penetration for the shipped pack's rectangles, then
    /// field-wall clearance. Other shapes do not contribute a depth comparison.
    fn contact_clearances(
        &self,
        pack: &GamePack,
        pose: tempo_core::field::Pose2d,
    ) -> Vec<Option<f64>> {
        let (s, c) = pose.theta_rad.sin_cos();
        let outline: Vec<_> = self
            .outline
            .iter()
            .flatten()
            .map(|p| {
                Point2d::new(
                    pose.x_m + c * p.x_m - s * p.y_m,
                    pose.y_m + s * p.x_m + c * p.y_m,
                )
            })
            .collect();
        let mut axes = vec![(1.0, 0.0), (0.0, 1.0)];
        for i in 0..outline.len() {
            let a = outline[i];
            let b = outline[(i + 1) % outline.len()];
            let (x, y) = (a.y_m - b.y_m, b.x_m - a.x_m);
            let length = x.hypot(y);
            if length > 0.0 {
                axes.push((x / length, y / length));
            }
        }
        let rectangle = |min: Point2d, max: Point2d| {
            if outline.is_empty() {
                let p = Point2d::new(pose.x_m, pose.y_m);
                let inside =
                    p.x_m >= min.x_m && p.x_m <= max.x_m && p.y_m >= min.y_m && p.y_m <= max.y_m;
                return if inside {
                    -(p.x_m - min.x_m)
                        .min(max.x_m - p.x_m)
                        .min(p.y_m - min.y_m)
                        .min(max.y_m - p.y_m)
                        - self.reach_m
                } else {
                    (p.x_m - p.x_m.clamp(min.x_m, max.x_m))
                        .hypot(p.y_m - p.y_m.clamp(min.y_m, max.y_m))
                        - self.reach_m
                };
            }
            let corners = [
                min,
                Point2d::new(max.x_m, min.y_m),
                max,
                Point2d::new(min.x_m, max.y_m),
            ];
            let project = |points: &[Point2d], x: f64, y: f64| {
                points
                    .iter()
                    .map(|p| x * p.x_m + y * p.y_m)
                    .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), at| {
                        (lo.min(at), hi.max(at))
                    })
            };
            -axes
                .iter()
                .map(|&(x, y)| {
                    let a = project(&outline, x, y);
                    let b = project(&corners, x, y);
                    (a.1 - b.0).min(b.1 - a.0)
                })
                .fold(f64::INFINITY, f64::min)
        };
        let mut values: Vec<_> = pack
            .obstacles
            .iter()
            .chain(pack.terrain.iter().map(|t| &t.obstacle))
            .map(|obstacle| match obstacle.shape {
                Shape::Rectangle { min, max } => Some(rectangle(min, max)),
                _ => None,
            })
            .collect();
        let (lo, hi) = pack.coordinate_bounds();
        values.push(Some(if outline.is_empty() {
            (pose.x_m - lo.x_m)
                .min(hi.x_m - pose.x_m)
                .min(pose.y_m - lo.y_m)
                .min(hi.y_m - pose.y_m)
                - self.reach_m
        } else {
            outline_box_clearance(&outline, lo, hi)
        }));
        values
    }
}

/// A turn-rate cap slows a travel-facing route only where its heading
/// needs the time: route 1 of the shipped pack's travel-facing corpus,
/// whose three legs start up to 2.6 rad off their travel, completes within
/// 1.4 times its time with no angular limit: 6.90 s against 5.78 s.
#[test]
fn a_capped_travel_facing_route_drives_near_its_uncapped_time() {
    let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    let toml = std::fs::read_to_string(root.join("assets/fields/rebuilt-2026.toml")).unwrap();
    let pack = parse_game_pack(&toml).expect("pack parses");
    let (i, red) = (1u64, true);
    let seed = 0x1e65_7a27 ^ (i << 8) ^ (Mode::Travel as u64) ^ (("shipped".len() as u64) << 40);
    let drive = |limits: (f64, Value)| {
        let json = route_json_limited(&pack, Mode::Travel, seed, red, false, limits);
        let run = run_route(&toml, &json, red);
        assert!(run.skipped.is_empty(), "skipped {:?}", run.skipped);
        run.quality.complete_s
    };
    let free = drive((0.0, Value::Null));
    let capped = drive((9.42, json!(12.57)));
    assert!(
        capped <= 1.4 * free,
        "{capped} s capped against {free} s with no angular limit"
    );
}

/// The limits the ten-leg autos plan under are the ones the bindings'
/// shared fixture pins for the guides' swerve.
#[test]
fn the_ten_leg_autos_plan_under_the_limits_a_binding_writes() {
    let fixture: Value = serde_json::from_str(
        &std::fs::read_to_string(
            std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
                .join("../../tests/fixtures/api/defaultAngularLimits.json"),
        )
        .expect("fixture"),
    )
    .expect("fixture parses");
    let guides = fixture["configs"]
        .as_array()
        .expect("configs")
        .iter()
        .find(|config| config["name"] == "guidesSwerve")
        .expect("the guides' swerve");
    let (omega, alpha) = BINDING_ANGULAR_LIMITS;
    assert_eq!(guides["expected"], json!([omega, alpha]));
}

#[test]
fn a_smooth_join_keeps_the_depth_of_its_parked_waypoint() {
    replay_parked_smooth_join(false);
}

#[test]
fn a_mirrored_smooth_join_keeps_the_depth_of_its_parked_waypoint() {
    replay_parked_smooth_join(true);
}

fn replay_parked_smooth_join(red: bool) {
    let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    let toml =
        std::fs::read_to_string(root.join("tests/fixtures/planning/fields/rebuilt2026Field.toml"))
            .unwrap();
    let pack = Arc::new(parse_game_pack(&toml).expect("pack parses"));
    let seed = 0x10_1e65 ^ (8u64 << 8) ^ (("field".len() as u64) << 40);
    let json = auto_json(&pack, seed, red);
    let route: Value = serde_json::from_str(&json).unwrap();
    let via = &route["segments"][8]["target"];
    assert!((via[0].as_f64().unwrap() - 12.767087842823532).abs() < 1e-9);
    assert!((via[1].as_f64().unwrap() - 5.967132083578326).abs() < 1e-9);
    assert_eq!(route["segments"][9]["junction"]["type"], "smooth");

    let destination = &route["segments"][9]["target"];
    let goal = Pose2d::new(
        destination[0].as_f64().unwrap(),
        destination[1].as_f64().unwrap(),
        0.0,
    );
    let goal = if red { pack.mirror_pose(goal) } else { goal };
    let first = replay_with_clearance(Arc::clone(&pack), &json, red, true);
    let again = replay_with_clearance(pack, &json, red, true);
    for run in [&first, &again] {
        assert!(run.completed);
        assert!(run.skipped.is_empty(), "skipped {:?}", run.skipped);
        assert!(
            (run.final_pose.x_m - goal.x_m).hypot(run.final_pose.y_m - goal.y_m) < 0.05,
            "final pose {:?}, destination {goal:?}",
            run.final_pose,
        );
        assert_eq!(run.holds, (0, 0.0));
        let q = run.quality;
        assert!(q.complete_s < 40.0 && q.trajectories >= 9, "{q:?}");
        assert_eq!(q.touched, 0);
        assert!(
            q.endpoint_relative_clear_m.is_finite() && q.endpoint_relative_clear_m >= -0.0011,
            "the body pressed past an authored contact: {q:?}"
        );
    }
    assert_eq!(first.commands, again.commands);
    assert_eq!(first.distinct, again.distinct);
}

/// A ten-leg auto planned again over the same pack is served by the plans
/// its first run kept, while the plan records hold all of them
/// (`plan_reuse.rs`). Under the limits a binding writes, the legs facing
/// their travel plan for the disk of their reach, and auto 7 of the Field
/// pack keeps 200 plans; with each disk's plan kept a second time under its
/// leg's own key they came to 12.2 MiB against the 10 MiB the records hold,
/// and the second run found the first plans gone and made its 22 plans again
/// in 11.0 ms on x86 where it now takes 0.4 ms (2026-11-18). The second run
/// asks no route, fits no spline and profiles nothing. Auto 35 also retains
/// its finished legs when its intermediate candidates exceed the plan budget.
#[test]
fn a_ten_leg_auto_planned_again_is_served_by_the_plans_it_kept() {
    let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    let toml =
        std::fs::read_to_string(root.join("tests/fixtures/planning/fields/rebuilt2026Field.toml"))
            .unwrap();
    for index in [7, 35] {
        let pack = Arc::new(parse_game_pack(&toml).expect("pack parses"));
        let json = auto_json(
            &pack,
            0x10_1e65 ^ (index << 8) ^ (("field".len() as u64) << 40),
            true,
        );
        let made = |run: &Run| {
            use plan_probe::{KEPT, MISSES, PROFILE_NS, SEARCHES, SPLINE_NS};
            run.phases
                .iter()
                .map(|plan| {
                    plan[KEPT] + plan[SEARCHES] + plan[MISSES] + plan[SPLINE_NS] + plan[PROFILE_NS]
                })
                .sum::<u64>()
        };
        let first = run_route_on(Arc::clone(&pack), &json, true);
        let again = run_route_on(pack, &json, true);
        assert!(made(&first) > 0, "the first run plans its legs");
        assert_eq!(first.phases.len(), again.phases.len());
        assert_eq!(first.digest, again.digest, "the two runs drive alike");
        assert_eq!(
            made(&again),
            0,
            "the second run made plans its first had kept"
        );
    }
}

/// A route with no junction passed at speed and no via point keeps its plans
/// as any other does. Auto 34 of the shipped pack's ten-leg autos is the one
/// of the 80 with neither; its second run made every plan again, 3.6 ms on
/// x86 and 163 ms on the roboRIO where a run served from the records takes
/// 0.03 and about 2 ms (2026-11-19). The same route under another
/// acceleration limit is another set of plans, and none of the first run's
/// is served for it.
#[test]
fn a_route_with_no_junction_and_no_via_point_is_served_again() {
    let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    let toml = std::fs::read_to_string(root.join("assets/fields/rebuilt-2026.toml")).unwrap();
    let pack = Arc::new(parse_game_pack(&toml).expect("pack parses"));
    let json = auto_json(
        &pack,
        0x10_1e65 ^ (34 << 8) ^ (("shipped".len() as u64) << 40),
        false,
    );
    let route: Value = serde_json::from_str(&json).unwrap();
    assert!(route["segments"]
        .as_array()
        .unwrap()
        .iter()
        .all(|segment| segment.get("junction").is_none()));
    let made = |run: &Run| {
        use plan_probe::{PROFILE_NS, SEARCHES, SPLINE_NS};
        run.phases
            .iter()
            .map(|plan| plan[SEARCHES] + plan[SPLINE_NS] + plan[PROFILE_NS])
            .sum::<u64>()
    };
    let first = run_route_on(Arc::clone(&pack), &json, false);
    let again = run_route_on(Arc::clone(&pack), &json, false);
    assert!(made(&first) > 0, "the first run plans its legs");
    assert_eq!(first.phases.len(), again.phases.len());
    assert_eq!(first.digest, again.digest, "the two runs drive alike");
    assert_eq!(made(&again), 0, "the second run made plans its first kept");
    let mut slower = route;
    for segment in slower["segments"].as_array_mut().unwrap() {
        segment["constraints"][1] = json!(5.0);
    }
    let slower = run_route_on(pack, &slower.to_string(), false);
    assert!(made(&slower) > 0, "another limit's plans are made");
    assert_ne!(slower.distinct, first.distinct);
}

/// A robot that flows into a leg whose plan made ahead it does not start
/// as made drives on along its motion within a loop or two. Auto 6 of the
/// shipped pack's ten-leg autos reaches its second leg at 2.5 m/s, 4.5 mm
/// and 2e-5 rad from a plan with no heading slack, and coasts while a worker
/// plans the leg from the coast. A start handle as long as the robot's
/// speed, 2.4 m where the junction negotiated 4.9 m, bends that start until
/// the plan leaves 0.6 m/s slower than the robot moves, and a robot offered
/// only such plans refuses them until it has all but stopped: 19 loops
/// (0.38 s) at this leg. The route waits on no plan inside a tick
/// (`planWaitS` 0) and every plan lands by the next tick, so a leg start
/// that asks for a plan holds one loop, unless its worker is done by the
/// tick's one look at it. Every leg drives, including a later contact start
/// within the numerical reuse bound.
#[test]
fn a_robot_flowing_into_a_refused_plan_made_ahead_drives_on_at_speed() {
    let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    let toml = std::fs::read_to_string(root.join("assets/fields/rebuilt-2026.toml")).unwrap();
    let pack = Arc::new(parse_game_pack(&toml).expect("pack parses"));
    let json = auto_json(
        &pack,
        0x10_1e65 ^ (6 << 8) ^ (("shipped".len() as u64) << 40),
        false,
    );
    let mut route: Value = serde_json::from_str(&json).unwrap();
    route["config"]["planWaitS"] = json!(0.0);
    let run = run_auto(
        pack,
        &route.to_string(),
        false,
        PlanningMode::Robot,
        true,
        true,
    );
    assert!(run.complete, "the auto ends");
    assert_eq!(run.skipped, 0, "every leg drives");
    assert!(
        run.holds_by_cause[0].0 > 0,
        "no leg start refused its plan made ahead: the auto no longer covers the case"
    );
    assert!(
        run.holds.1 < 0.2,
        "{} leg starts held {:.2} s",
        run.holds.0,
        run.holds.1
    );
}

#[test]
fn rectangle_contact_depth_measures_the_shortest_separating_move() {
    let pack = parse_game_pack(
        "[meta]\nname=\"depth\"\nyear=2026\nversion=1\n\
         [field]\nlengthM=8\nwidthM=6\norigin=\"alwaysBlue\"\nsymmetry=\"none\"\n\
         [[obstacles]]\nid=\"box\"\nshape=\"rectangle\"\nminM=[1,1]\nmaxM=[3,3]\n",
    )
    .unwrap();
    let body = Body {
        outline: Some(vec![
            Point2d::new(-0.2, -0.2),
            Point2d::new(0.2, -0.2),
            Point2d::new(0.2, 0.2),
            Point2d::new(-0.2, 0.2),
        ]),
        reach_m: 0.2 * std::f64::consts::SQRT_2,
        ends: Vec::new(),
    };
    for angle in [0.0_f64, 0.3, 0.8, -1.0] {
        let extent = 0.2 * (angle.sin().abs() + angle.cos().abs());
        for offset in [-0.1, 0.0, 0.1, 0.2, 0.3] {
            let pose = tempo_core::field::Pose2d::new(3.0 + offset, 2.0, angle);
            let depth = body.contact_clearances(&pack, pose)[0].unwrap();
            assert!((depth - (offset - extent)).abs() < 1e-12);
        }
    }
    let inside = tempo_core::field::Pose2d::new(1.9, 2.0, 0.0);
    assert!((body.contact_clearances(&pack, inside)[0].unwrap() + 1.1).abs() < 1e-12);
}

/// the least clearance along the trajectory the runtime drives from `now`
/// on, sampled every 5 ms of trajectory time, from what neither of its ends
/// touches; near a leg's end whose reach touches an obstacle or wall, that
/// one is not counted, since a leg parked against it approaches it
fn trajectory_clearance(
    runtime: &AutoRuntime,
    pack: &GamePack,
    body: &Body,
    now: f64,
    measured: tempo_core::field::Pose2d,
) -> (f64, f64, f64) {
    let mut poses = Vec::new();
    let mut still = 0;
    for k in 0..6000 {
        let Some(state) = runtime.current_target_state(now + k as f64 * 0.005) else {
            break;
        };
        let pose = tempo_core::field::Pose2d {
            x_m: state.position.x_m,
            y_m: state.position.y_m,
            theta_rad: state.target_heading_rad,
        };
        if poses.last() == Some(&pose) {
            still += 1;
            if still > 40 {
                break;
            }
        } else {
            still = 0;
        }
        poses.push(pose);
    }
    let (Some(first), Some(last)) = (poses.first(), poses.last()) else {
        return (f64::INFINITY, f64::INFINITY, f64::INFINITY);
    };
    // A merged trajectory can park at an interior authored waypoint. Its
    // contact is an endpoint of the authored leg, with the same allowance
    // as the complete trajectory's start and end.
    let vias: Vec<_> =
        body.ends
            .iter()
            .filter_map(|end| {
                let nearest = poses.iter().min_by(|a, b| {
                    let distance = |p: &Pose2d| (p.x_m - end.x_m).hypot(p.y_m - end.y_m);
                    distance(a).total_cmp(&distance(b))
                })?;
                // At 6 m/s a 5 ms grid has a sample within 15 mm of a via.
                ((nearest.x_m - end.x_m).hypot(nearest.y_m - end.y_m) <= 0.0151)
                    .then_some(Pose2d::new(end.x_m, end.y_m, nearest.theta_rad))
            })
            .collect();
    let via_depths: Vec<_> = vias
        .iter()
        .map(|p| body.contact_clearances(pack, *p))
        .collect();
    let (a, b) = (
        body.clearances(pack, *first, false),
        body.clearances(pack, *last, false),
    );
    let initial = body.contact_clearances(pack, *first);
    let final_depths = body.contact_clearances(pack, *last);
    let endpoint_floors: Vec<_> = initial
        .iter()
        .zip(&final_depths)
        .enumerate()
        .map(|(j, (a, b))| {
            a.zip(*b).map(|(a, b)| {
                via_depths
                    .iter()
                    .filter_map(|depths| depths[j])
                    .fold(a.min(b).min(0.0), f64::min)
            })
        })
        .collect();
    let endpoint_terrain: Vec<_> = pack
        .terrain
        .iter()
        .map(|terrain| {
            point_in_shape(
                Point2d::new(measured.x_m, measured.y_m),
                &terrain.obstacle.shape,
            ) || point_in_shape(Point2d::new(last.x_m, last.y_m), &terrain.obstacle.shape)
                || vias
                    .iter()
                    .any(|p| point_in_shape(Point2d::new(p.x_m, p.y_m), &terrain.obstacle.shape))
        })
        .collect();
    let kept: Vec<bool> = a
        .iter()
        .zip(&b)
        .map(|(a, b)| *a >= 0.0 && *b >= 0.0)
        .collect();
    let via_clearances: Vec<_> = vias
        .iter()
        .map(|p| body.clearances(pack, *p, false))
        .collect();
    let contacts: Vec<(Point2d, Vec<bool>)> = body
        .ends
        .iter()
        .map(|&end| {
            let pose = tempo_core::field::Pose2d {
                x_m: end.x_m,
                y_m: end.y_m,
                theta_rad: 0.0,
            };
            let touched = body
                .clearances(pack, pose, true)
                .iter()
                .map(|c| *c < 0.0)
                .collect();
            (end, touched)
        })
        .collect();
    let near = 2.0 * body.reach_m + 0.1;
    let mut least = f64::INFINITY;
    let mut raw_least = f64::INFINITY;
    let mut endpoint_relative = f64::INFINITY;
    let mut closest = None;
    let mut endpoint_closest = None;
    for pose in &poses {
        for (j, depth) in body.contact_clearances(pack, *pose).into_iter().enumerate() {
            let terrain = j.checked_sub(pack.obstacles.len());
            if !terrain.is_some_and(|i| endpoint_terrain.get(i) == Some(&true)) {
                if let Some((depth, floor)) = depth.zip(endpoint_floors[j]) {
                    let relative = depth - floor;
                    if relative < endpoint_relative {
                        endpoint_relative = relative;
                        endpoint_closest = Some((j, pose, depth, floor));
                    }
                }
            }
        }
        for (j, c) in body.clearances(pack, *pose, false).into_iter().enumerate() {
            raw_least = raw_least.min(c);
            let parked = contacts.iter().any(|(end, touched)| {
                touched[j] && (end.x_m - pose.x_m).hypot(end.y_m - pose.y_m) <= near
            });
            if kept[j]
                && via_clearances.iter().all(|clearances| clearances[j] >= 0.0)
                && !parked
                && c < least
            {
                least = c;
                closest = Some((j, pose));
            }
        }
    }
    if least < -1e-6 && std::env::var_os("TEMPO_QUALITY_DETAIL").is_some() {
        eprintln!(
            "clearance: leg {} gap {least} closest {closest:?} first {first:?} last {last:?}",
            runtime.current_segment_index()
        );
    }
    if endpoint_relative < -0.0011 && std::env::var_os("TEMPO_QUALITY_DETAIL").is_some() {
        eprintln!(
            "endpoint clearance: leg {} relative {endpoint_relative} closest {endpoint_closest:?} measured {measured:?} first {first:?} last {last:?}",
            runtime.current_segment_index()
        );
    }
    (least, raw_least, endpoint_relative)
}

fn run_route(toml: &str, json: &str, red: bool) -> Run {
    run_route_on(
        Arc::new(parse_game_pack(toml).expect("pack parses")),
        json,
        red,
    )
}

fn arrived_by_tolerance(runtime: &AutoRuntime, pose: Pose2d, tolerances: &[(f64, f64)]) -> bool {
    let Some(target) = runtime.current_segment_target() else {
        return false;
    };
    let Some(&(translation, rotation)) = tolerances.get(runtime.current_segment_index()) else {
        return false;
    };
    (pose.x_m - target.x_m).hypot(pose.y_m - target.y_m) <= translation
        && runtime
            .current_target_heading_rad()
            .map_or(true, |heading| {
                tempo_core::field::wrap_pi(pose.theta_rad - heading).abs() <= rotation
            })
}

/// [`run_route`] on `pack`, whose plan cache keeps what runs before it on
/// the same pack baked and planned
fn run_route_on(pack: Arc<GamePack>, json: &str, red: bool) -> Run {
    replay_with_clearance(pack, json, red, std::env::var("TEMPO_QUALITY_OUT").is_ok())
}

fn replay_with_clearance(pack: Arc<GamePack>, json: &str, red: bool, measure: bool) -> Run {
    let cache = plan_cache_for_pack(&pack);
    let mut body = Body::of(json);
    if red {
        for end in &mut body.ends {
            let flipped = pack.mirror_pose(tempo_core::field::Pose2d {
                x_m: end.x_m,
                y_m: end.y_m,
                theta_rad: 0.0,
            });
            *end = Point2d::new(flipped.x_m, flipped.y_m);
        }
    }
    let geometry = Arc::clone(&pack);
    let mut quality = Quality {
        complete_s: 0.0,
        settle_s: 0.0,
        replans: 0,
        tracking_m: 0.0,
        tracking_rad: 0.0,
        min_clear_m: f64::INFINITY,
        raw_min_clear_m: f64::INFINITY,
        endpoint_relative_clear_m: f64::INFINITY,
        touched: 0,
        trajectories: 0,
    };
    let mut installed = (0, 0);
    let (mut config, start_pose, mut segments) = route_from_json(json).expect("route parses");
    config.planning_mode = PlanningMode::Replay;
    let route_acceleration = segments
        .first()
        .map_or(0.0, |segment| segment.constraints.max_acceleration_mps2);
    if let Some(reached) = plant_limits(route_acceleration) {
        // the route plans at what the simulated drivetrain reaches, along
        // and across the way, as a calibrated robot's limits read
        for segment in &mut segments {
            let limits = &mut segment.constraints;
            limits.max_acceleration_mps2 = limits.max_acceleration_mps2.min(reached);
            limits.max_centripetal_mps2 = limits.max_centripetal_mps2.min(reached);
        }
    }
    if let Some(lag) = realism_lag() {
        config.follower_latency_s = lag;
    }
    let tolerances: Vec<_> = segments
        .iter()
        .map(|segment| {
            (
                segment
                    .translation_tolerance_m
                    .unwrap_or(config.default_translation_tolerance_m),
                segment
                    .rotation_tolerance_rad
                    .unwrap_or(config.default_rotation_tolerance_rad),
            )
        })
        .collect();
    let alliance = if red { Alliance::Red } else { Alliance::Blue };
    let mut runtime = AutoRuntime::new(pack, config, start_pose, segments, alliance);
    let_background_finish();
    cache.time_plans(true);
    runtime.warm();
    let warm = cache.take_plan_records();
    let warm_ns = times(&warm);
    let mut phases: Vec<plan_probe::Phases> = warm.iter().map(|r| r.phases).collect();
    let waiting = Instant::now();
    let_background_finish();
    let background_ns = waiting.elapsed().as_nanos() as u64;
    let start = runtime.runtime_start_pose();
    let mut sim = SimPhysics::new(start, realism(route_acceleration));
    let mut digest = 0xcbf2_9ce4_8422_2325u64;
    let mut commands = digest;
    let mut auto_ns = Vec::new();
    let mut plans: Vec<u64> = warm.iter().filter_map(|r| r.digest).collect();
    // each plan's time, phases and digest, from one record
    let take = |auto_ns: &mut Vec<(u64, bool)>,
                phases: &mut Vec<plan_probe::Phases>,
                plans: &mut Vec<u64>| {
        let records = cache.take_plan_records();
        auto_ns.extend(times(&records));
        phases.extend(records.iter().map(|r| r.phases));
        plans.extend(records.iter().filter_map(|r| r.digest));
    };
    let mut reported = start;
    let mut sim_true = start;
    let mut t = 0.0;
    while t <= sim_limit_s(40.0) && !runtime.is_complete() {
        let command = loop {
            match runtime.tick(reported, t, AutoTickInputs::default()) {
                AutoTick::Command(command) => break command,
                AutoTick::NeedsFreshInputs => continue,
            }
        };
        match runtime.phase() {
            AutoPhase::PreBlocking | AutoPhase::PostBlocking => runtime.notify_blocking_done(t),
            AutoPhase::Driving if arrived_by_tolerance(&runtime, reported, &tolerances) => {
                runtime.notify_segment_arrived_by_tolerance(t);
            }
            _ => {}
        }
        runtime.drain_fired();
        let_background_finish();
        take(&mut auto_ns, &mut phases, &mut plans);
        if measure && runtime.phase() == AutoPhase::Driving {
            if let Some(state) = runtime.current_target_state(t) {
                quality.tracking_m = quality.tracking_m.max(
                    (state.position.x_m - sim_true.x_m).hypot(state.position.y_m - sim_true.y_m),
                );
                quality.tracking_rad = quality.tracking_rad.max(
                    tempo_core::field::wrap_pi(state.target_heading_rad - sim_true.theta_rad).abs(),
                );
            }
        }
        if measure && runtime.phase() == AutoPhase::Driving && runtime.path_key() != installed {
            installed = runtime.path_key();
            let (least, raw_least, endpoint_relative) =
                trajectory_clearance(&runtime, &geometry, &body, t, reported);
            quality.trajectories += 1;
            quality.touched += u32::from(least < -1e-6);
            quality.min_clear_m = quality.min_clear_m.min(least);
            quality.raw_min_clear_m = quality.raw_min_clear_m.min(raw_least);
            quality.endpoint_relative_clear_m =
                quality.endpoint_relative_clear_m.min(endpoint_relative);
        }
        for word in [
            command.vx_mps.to_bits(),
            command.vy_mps.to_bits(),
            command.omega_rad_ps.to_bits(),
            runtime.current_segment_index() as u64,
        ] {
            fold(&mut digest, word);
            fold(&mut commands, word);
        }
        let was = sim_true;
        let step = sim.step(command);
        sim_true = step.true_pose;
        if (sim_true.x_m - was.x_m).hypot(sim_true.y_m - was.y_m) > 0.05 * step.dt_s {
            quality.settle_s = step.t_s;
        }
        reported = step.reported_pose;
        t = step.t_s;
    }
    let_background_finish();
    take(&mut auto_ns, &mut phases, &mut plans);
    quality.complete_s = t;
    quality.replans = runtime.replan_stats().0;
    fold(&mut digest, runtime.skipped_segments().len() as u64);
    fold(&mut commands, runtime.skipped_segments().len() as u64);
    fold(&mut digest, auto_ns.len() as u64);
    // a worker can finish the plans of one tick in either order
    plans.sort_unstable();
    for &plan in &plans {
        fold(&mut digest, plan);
    }
    plans.dedup();
    let mut distinct = 0xcbf2_9ce4_8422_2325u64;
    for plan in plans {
        fold(&mut distinct, plan);
    }
    Run {
        warm_ns,
        phases,
        auto_ns,
        background_ns,
        digest,
        commands,
        distinct,
        quality,
        skipped: runtime.skipped_segments().to_vec(),
        completed: runtime.is_complete(),
        final_pose: sim_true,
        holds: runtime.plan_holds(),
    }
}

/// With `TEMPO_LEG_PLANT_LIMITS=1` and a `TEMPO_LEG_PLANT` share, the
/// acceleration the simulated drivetrain reaches (m/s^2), which the route
/// then plans at: the limits a calibration of that drivetrain would measure.
fn plant_limits(acceleration_mps2: f64) -> Option<f64> {
    let plant: f64 = std::env::var("TEMPO_LEG_PLANT")
        .ok()
        .and_then(|v| v.parse().ok())
        .filter(|plant: &f64| *plant > 0.0)?;
    std::env::var_os("TEMPO_LEG_PLANT_LIMITS").map(|_| plant * acceleration_mps2)
}

/// The simulated drivetrain's lag (s) from `TEMPO_LEG_LAG`, which the
/// route's follower latency is also set to.
fn realism_lag() -> Option<f64> {
    std::env::var("TEMPO_LEG_LAG")
        .ok()
        .and_then(|v| v.parse().ok())
        .filter(|lag: &f64| *lag > 0.0)
}

/// The simulated drivetrain: ideal, or with `TEMPO_LEG_LAG`, an acceleration
/// limit of `TEMPO_LEG_PLANT` times the route's `acceleration_mps2`, and
/// `TEMPO_LEG_NOISE` metres of odometry noise a loop (a tenth of it in
/// radians), seeded by `TEMPO_LEG_SEED`.
fn realism(acceleration_mps2: f64) -> SimPhysicsConfig {
    let number = |name: &str| {
        std::env::var(name)
            .ok()
            .and_then(|v| v.parse::<f64>().ok())
            .unwrap_or(0.0)
    };
    let plant = number("TEMPO_LEG_PLANT");
    let noise = number("TEMPO_LEG_NOISE");
    SimPhysicsConfig {
        tick_s: 0.02,
        motor_lag_tau_s: realism_lag().unwrap_or(0.0),
        accel_limit_mps2: if plant > 0.0 {
            plant * acceleration_mps2
        } else {
            0.0
        },
        odom_sigma_xy_m: noise,
        odom_sigma_theta_rad: 0.1 * noise,
        loop_jitter_sigma_s: 0.0,
        seed: number("TEMPO_LEG_SEED") as u64 + 42,
    }
}

/// one line of `TEMPO_QUALITY_OUT`: the route, when it completed, its
/// plans, the plans that found no route, the trajectories' summed duration,
/// the least clearance, the trajectories that touched, the trajectories,
/// the plans' summed and longest wall time in nanoseconds, and the digests
/// of the route's commands and its distinct trajectories, then the minimum
/// signed clearance including authored contact and clearance relative to
/// each installed leg's endpoint contact depth, then the time the robot
/// stopped moving, the replans, and the largest distance and heading
/// difference from the reference
fn write_quality(out: &mut impl Write, route: &str, run: &Run) {
    let plans: Vec<&(u64, bool)> = run.warm_ns.iter().chain(&run.auto_ns).collect();
    let drive_us: u64 = run.phases.iter().map(|p| p[plan_probe::DRIVE_US]).sum();
    let q = run.quality;
    writeln!(
        out,
        "{route} {:.3} {} {} {} {:.9} {} {} {} {} {:016x} {:016x} {:.9} {:.9} {:.3} {} {:.6} {:.6}",
        q.complete_s,
        plans.len(),
        plans.iter().filter(|p| !p.1).count(),
        drive_us,
        q.min_clear_m,
        q.touched,
        q.trajectories,
        plans.iter().map(|p| p.0).sum::<u64>(),
        plans.iter().map(|p| p.0).max().unwrap_or(0),
        run.commands,
        run.distinct,
        q.raw_min_clear_m,
        q.endpoint_relative_clear_m,
        q.settle_s,
        q.replans,
        q.tracking_m,
        q.tracking_rad,
    )
    .expect("quality line");
}

/// the wall time of `AutoRuntime::new`, and from `warm` until its first plan
/// has landed, on a runtime built as a robot's warm-up builds it, on a pack
/// no runtime has baked
fn robot_startup(toml: &str, json: &str, red: bool) -> (u64, u64) {
    let pack = Arc::new(parse_game_pack(toml).expect("pack parses"));
    let (mut config, start_pose, segments) = route_from_json(json).expect("route parses");
    config.planning_mode = PlanningMode::Robot;
    let alliance = if red { Alliance::Red } else { Alliance::Blue };
    let building = Instant::now();
    let mut runtime = AutoRuntime::new(pack, config, start_pose, segments, alliance);
    let new_ns = building.elapsed().as_nanos() as u64;
    let warming = Instant::now();
    runtime.warm();
    while !runtime.warm_landed() {
        std::thread::sleep(Duration::from_micros(20));
    }
    let warm_ns = warming.elapsed().as_nanos() as u64;
    drop(runtime);
    let_background_finish();
    (new_ns, warm_ns)
}

/// the value at fraction `p` of `sorted`, in milliseconds
fn percentile_ms(sorted: &[u64], p: f64) -> f64 {
    if sorted.is_empty() {
        return f64::NAN;
    }
    sorted[((sorted.len() - 1) as f64 * p).round() as usize] as f64 / 1e6
}

/// one row of the table: `auto` and `warm` plan times, robot-built `new`
/// and `warm` times, and the digest
fn print_row(
    name: &str,
    mode: &str,
    auto: &[(u64, bool)],
    warm: &[(u64, bool)],
    background: &[u64],
    startup: &mut [(u64, u64)],
    digest: Option<u64>,
) {
    let mut background = background.to_vec();
    background.sort_unstable();
    let sorted = |plans: &[(u64, bool)], failed: bool| {
        let mut times: Vec<u64> = plans
            .iter()
            .filter(|(_, routed)| !failed || !routed)
            .map(|(ns, _)| *ns)
            .collect();
        times.sort_unstable();
        times
    };
    let (failed, auto, warm) = (sorted(auto, true), sorted(auto, false), sorted(warm, false));
    let mut news: Vec<u64> = startup.iter().map(|s| s.0).collect();
    let mut warmups: Vec<u64> = startup.iter().map(|s| s.1).collect();
    news.sort_unstable();
    warmups.sort_unstable();
    println!(
        "{:<8} {:<9} {:>6} {:>8.3} {:>8.3} {:>8.3} {:>9.3} | {:>5} {:>9.3} | {:>8.3} {:>9.3} | {:>7.2} {:>7.2} | {:>8.3} {:>8.3} {:>9.3} | {}",
        name,
        mode,
        auto.len(),
        percentile_ms(&auto, 0.5),
        percentile_ms(&auto, 0.95),
        percentile_ms(&auto, 0.99),
        percentile_ms(&auto, 1.0),
        failed.len(),
        percentile_ms(&failed, 1.0),
        percentile_ms(&warm, 0.5),
        percentile_ms(&warm, 1.0),
        percentile_ms(&background, 0.5),
        percentile_ms(&background, 1.0),
        percentile_ms(&news, 0.5),
        percentile_ms(&news, 1.0),
        percentile_ms(&warmups, 1.0),
        digest.map_or_else(|| "-".to_string(), |d| format!("{d:016x}")),
    );
}

#[test]
#[ignore]
fn leg_plan_times_over_the_corpus() {
    let var = |name: &str| std::env::var(name).ok();
    let routes: usize = var("TEMPO_LEG_ROUTES")
        .and_then(|v| v.parse().ok())
        .unwrap_or(120);
    let startup = var("TEMPO_PLAN_NO_STARTUP").is_none();
    let only: Option<Vec<usize>> =
        var("TEMPO_LEG_ONLY").map(|v| v.split(',').filter_map(|i| i.parse().ok()).collect());
    let show = var("TEMPO_LEG_SHOW").is_some();
    let smooth = var("TEMPO_LEG_SMOOTH").is_some();
    let repeat: usize = var("TEMPO_LEG_REPEAT")
        .and_then(|v| v.parse().ok())
        .unwrap_or(1);
    let mut dump = var("TEMPO_PLAN_DUMP")
        .map(|path| std::io::BufWriter::new(std::fs::File::create(path).expect("dump file")));
    let mut quality = var("TEMPO_QUALITY_OUT")
        .map(|path| std::io::BufWriter::new(std::fs::File::create(path).expect("quality file")));
    let root = std::env::var("TEMPO_LEG_ROOT").map_or_else(
        |_| std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../.."),
        std::path::PathBuf::from,
    );
    let read = |path: &str| std::fs::read_to_string(root.join(path)).expect("pack");
    let packs: Vec<(&str, Vec<String>)> = vec![
        ("shipped", vec![read("assets/fields/rebuilt-2026.toml")]),
        (
            "field",
            vec![read("tests/fixtures/planning/fields/rebuilt2026Field.toml")],
        ),
        (
            "tracedU",
            vec![
                traced_u(128, 1e-4, 0),
                traced_u(200, 5e-5, 1),
                traced_u(128, 5e-5, 2),
                traced_u(200, 1e-4, 0),
            ],
        ),
        (
            "random",
            (0..12).map(|i| random_pack(0x5eed_0000 + i)).collect(),
        ),
    ];
    println!(
        "{:<8} {:<9} {:>6} {:>8} {:>8} {:>8} {:>9} | {:>5} {:>9} | {:>8} {:>9} | {:>7} {:>7} | {:>8} {:>8} {:>9} | digest",
        "pack",
        "mode",
        "plans",
        "p50",
        "p95",
        "p99",
        "max",
        "fails",
        "fail max",
        "warm p50",
        "warm max",
        "bg p50",
        "bg max",
        "new p50",
        "new max",
        "wup max"
    );
    let (mut all_auto, mut all_warm, mut all_startup) = (Vec::new(), Vec::new(), Vec::new());
    let (mut shipped_auto, mut shipped_warm, mut shipped_startup) =
        (Vec::new(), Vec::new(), Vec::new());
    let (mut shipped_background, mut all_background) = (Vec::new(), Vec::new());
    for (name, tomls) in &packs {
        if var("TEMPO_LEG_PACK").is_some_and(|p| p != *name) {
            continue;
        }
        for mode in [Mode::Point, Mode::Held, Mode::Rotating, Mode::Travel] {
            let mode_name = format!("{mode:?}").to_lowercase();
            if var("TEMPO_LEG_MODE").is_some_and(|m| m != mode_name) {
                continue;
            }
            let (mut auto, mut warm, mut starts) = (Vec::new(), Vec::new(), Vec::new());
            let mut background = Vec::new();
            let mut digest = 0xcbf2_9ce4_8422_2325u64;
            let (mut legs, mut skipped) = (0usize, 0usize);
            for i in (0..routes).filter(|i| only.as_ref().is_none_or(|only| only.contains(i))) {
                let toml = &tomls[i % tomls.len()];
                let pack = parse_game_pack(toml).expect("pack parses");
                let red = i % 2 == 1;
                let seed =
                    0x1e65_7a27 ^ ((i as u64) << 8) ^ (mode as u64) ^ ((name.len() as u64) << 40);
                let json = route_json(&pack, mode, seed, red, smooth);
                if show {
                    eprintln!("{name} {mode_name} {i} {json}");
                }
                if startup {
                    starts.push(robot_startup(toml, &json, red));
                }
                let measure = || {
                    if var("TEMPO_LEG_CACHE_ROUND").as_deref() == Some("warm") {
                        let shared = Arc::new(parse_game_pack(toml).expect("pack parses"));
                        run_route_on(Arc::clone(&shared), &json, red);
                        run_route_on(shared, &json, red)
                    } else {
                        run_route(toml, &json, red)
                    }
                };
                let mut run = measure();
                for _ in 1..repeat {
                    run = measure();
                }
                if let Some(out) = dump.as_mut() {
                    let kinds = std::iter::repeat("warm")
                        .take(run.warm_ns.len())
                        .chain(std::iter::repeat("auto").take(run.auto_ns.len()));
                    let times = run.warm_ns.iter().chain(&run.auto_ns);
                    for ((kind, (ns, routed)), phases) in kinds.zip(times).zip(&run.phases) {
                        let routed = u8::from(*routed);
                        let phases: Vec<String> = phases.iter().map(u64::to_string).collect();
                        writeln!(
                            out,
                            "{name} {mode_name} {i} {kind} {ns} {routed} {}",
                            phases.join(" ")
                        )
                        .expect("dump");
                    }
                }
                if let Some(out) = quality.as_mut() {
                    write_quality(out, &format!("{name} {mode_name} {i}"), &run);
                }
                if show && !run.skipped.is_empty() {
                    eprintln!("{name} {mode_name} {i} skipped {:?}", run.skipped);
                }
                legs += 3;
                skipped += run.skipped.len();
                warm.extend(run.warm_ns);
                auto.extend(run.auto_ns);
                background.push(run.background_ns);
                fold(&mut digest, run.digest);
            }
            print_row(
                name,
                &mode_name,
                &auto,
                &warm,
                &background,
                &mut starts,
                Some(digest),
            );
            println!("{name:<8} {mode_name:<9} skipped {skipped} of {legs} legs");
            if *name == "shipped" {
                shipped_auto.extend_from_slice(&auto);
                shipped_warm.extend_from_slice(&warm);
                shipped_background.extend_from_slice(&background);
                shipped_startup.extend_from_slice(&starts);
            }
            all_auto.extend(auto);
            all_warm.extend(warm);
            all_background.extend(background);
            all_startup.extend(starts);
        }
    }
    print_row(
        "shipped",
        "all",
        &shipped_auto,
        &shipped_warm,
        &shipped_background,
        &mut shipped_startup,
        None,
    );
    print_row(
        "corpus",
        "all",
        &all_auto,
        &all_warm,
        &all_background,
        &mut all_startup,
        None,
    );
}

/// A sampling profiler for the probe's own threads, for devices without a
/// `perf` tool: the kernel's per-thread clock interrupts each thread every
/// `TEMPO_SAMPLE_NS` nanoseconds (100 us) and records its user instruction
/// pointer and frame-pointer call chain into a ring buffer, which the probe
/// drains into the file `TEMPO_SAMPLE_OUT` names, one sample a line, after
/// the executable's mappings. Threads started after it inherit it, so it
/// starts before any runtime; a build with frame pointers gives whole call
/// chains.
#[cfg(target_os = "linux")]
mod sampler {
    use std::ffi::{c_int, c_long, c_void};
    use std::io::Write;

    /// `struct perf_event_attr`, as of its fifth size (112 bytes)
    #[repr(C)]
    #[derive(Default)]
    struct Attr {
        kind: u32,
        size: u32,
        config: u64,
        sample_period: u64,
        sample_type: u64,
        read_format: u64,
        flags: u64,
        wakeup_events: u32,
        bp_type: u32,
        config1: u64,
        config2: u64,
        branch_sample_type: u64,
        sample_regs_user: u64,
        sample_stack_user: u32,
        clockid: i32,
        sample_regs_intr: u64,
        aux_watermark: u32,
        sample_max_stack: u16,
        reserved: u16,
    }

    #[cfg(target_pointer_width = "64")]
    type Offset = i64;
    #[cfg(target_pointer_width = "32")]
    type Offset = i32;

    extern "C" {
        fn syscall(number: c_long, ...) -> c_long;
        fn mmap(
            addr: *mut c_void,
            len: usize,
            prot: c_int,
            flags: c_int,
            fd: c_int,
            off: Offset,
        ) -> *mut c_void;
        fn sysconf(name: c_int) -> c_long;
    }

    /// whether samples carry the registers and stack to walk frames here
    const ARM_FRAMES: bool = cfg!(target_arch = "arm");

    #[cfg(target_arch = "x86_64")]
    const PERF_EVENT_OPEN: c_long = 298;
    #[cfg(target_arch = "aarch64")]
    const PERF_EVENT_OPEN: c_long = 241;
    #[cfg(target_arch = "arm")]
    const PERF_EVENT_OPEN: c_long = 364;

    /// one CPU's ring buffer: the kernel maps no buffer of an inherited
    /// event that follows its task across CPUs, so there is an event per CPU
    struct Ring {
        base: *mut u8,
        size: usize,
    }

    /// the rings are the process's own mappings, read by one thread at a
    /// time behind the sampler's lock
    unsafe impl Send for Ring {}

    pub struct Sampler {
        rings: Vec<Ring>,
        page: usize,
        out: std::io::BufWriter<std::fs::File>,
        lost: u64,
    }

    impl Sampler {
        /// `None` without `TEMPO_SAMPLE_OUT`, or where the kernel refuses
        pub fn start() -> Option<Self> {
            let path = std::env::var("TEMPO_SAMPLE_OUT").ok()?;
            let period: u64 = std::env::var("TEMPO_SAMPLE_NS")
                .ok()
                .and_then(|v| v.parse().ok())
                .unwrap_or(100_000);
            let attr = Attr {
                kind: 1,   // PERF_TYPE_SOFTWARE
                size: 112, // PERF_ATTR_SIZE_VER5
                config: 0, // PERF_COUNT_SW_CPU_CLOCK
                sample_period: period,
                // IP, TID and CALLCHAIN, and on 32-bit ARM, whose kernel
                // walks only APCS frames, the user registers and stack
                // (REGS_USER, STACK_USER) to walk them here
                sample_type: 1 | 2 | 32 | if ARM_FRAMES { (1 << 12) | (1 << 13) } else { 0 },
                // inherit, exclude_kernel, exclude_hv, exclude_callchain_kernel
                flags: (1 << 1) | (1 << 5) | (1 << 6) | (1 << 21),
                // r11, sp, lr and pc
                sample_regs_user: if ARM_FRAMES {
                    (1 << 11) | (1 << 13) | (1 << 14) | (1 << 15)
                } else {
                    0
                },
                sample_stack_user: if ARM_FRAMES { 16384 } else { 0 },
                ..Attr::default()
            };
            let page = unsafe { sysconf(30) } as usize; // _SC_PAGESIZE
            let cpus = unsafe { sysconf(84) }.max(1) as usize; // _SC_NPROCESSORS_ONLN
            let size = page * ((512 << 10) / page).max(1);
            let mut rings = Vec::new();
            for cpu in 0..cpus {
                let fd = unsafe {
                    syscall(
                        PERF_EVENT_OPEN,
                        &attr as *const Attr,
                        0 as c_long,
                        cpu as c_long,
                        -1 as c_long,
                        0 as c_long,
                    )
                };
                if fd < 0 {
                    eprintln!("sampler: perf_event_open refused on cpu {cpu}");
                    return None;
                }
                let base = unsafe { mmap(std::ptr::null_mut(), page + size, 3, 1, fd as c_int, 0) };
                if base as isize == -1 {
                    eprintln!("sampler: mmap refused on cpu {cpu}");
                    return None;
                }
                rings.push(Ring {
                    base: base as *mut u8,
                    size,
                });
            }
            let mut out = std::io::BufWriter::new(std::fs::File::create(path).ok()?);
            for line in std::fs::read_to_string("/proc/self/maps").ok()?.lines() {
                if line.contains("r-xp") {
                    writeln!(out, "# {line}").ok()?;
                }
            }
            Some(Sampler {
                rings,
                page,
                out,
                lost: 0,
            })
        }

        /// move the samples the kernel has written since the last drain
        /// into the file
        pub fn drain(&mut self) {
            use std::sync::atomic::{fence, Ordering};
            for ring in &self.rings {
                let head_at = unsafe { ring.base.add(1024) as *const u64 };
                let tail_at = unsafe { ring.base.add(1032) as *mut u64 };
                let head = unsafe { std::ptr::read_volatile(head_at) };
                fence(Ordering::Acquire);
                let mut tail = unsafe { std::ptr::read_volatile(tail_at) };
                let data = unsafe { ring.base.add(self.page) };
                let byte = |at: u64| unsafe { *data.add((at % ring.size as u64) as usize) };
                let word =
                    |at: u64| (0..8).fold(0u64, |w, k| w | u64::from(byte(at + k)) << (8 * k));
                while tail < head {
                    let header = word(tail);
                    let (kind, size) = (header as u32, header >> 48);
                    if size == 0 {
                        break;
                    }
                    if kind == 9 {
                        let ip = word(tail + 8);
                        let tid = (word(tail + 16) >> 32) as u32;
                        let nr = word(tail + 24);
                        let mut chain: Vec<String> = (0..nr.min(256))
                            .map(|k| format!("{:x}", word(tail + 32 + 8 * k)))
                            .collect();
                        if ARM_FRAMES {
                            // the frame records r11 points to: the caller's
                            // r11, then the return address, inside the
                            // sampled stack
                            let at = tail + 32 + 8 * nr;
                            let regs = if word(at) != 0 { 4 } else { 0 };
                            let (fp, sp) = (word(at + 8), word(at + 16));
                            let stack = at + 8 + 8 * regs;
                            let size = word(stack);
                            let dyn_size = if size == 0 { 0 } else { word(stack + 8 + size) };
                            let read = |address: u64| {
                                let offset = address.wrapping_sub(sp);
                                (offset + 4 <= dyn_size.min(size))
                                    .then(|| word(stack + 8 + offset) & 0xffff_ffff)
                            };
                            chain.clear();
                            let mut frame = fp;
                            while chain.len() < 64 {
                                let (Some(caller), Some(ret)) = (read(frame), read(frame + 4))
                                else {
                                    break;
                                };
                                chain.push(format!("{ret:x}"));
                                if caller <= frame {
                                    break;
                                }
                                frame = caller;
                            }
                        }
                        let _ = writeln!(self.out, "{tid} {ip:x} {}", chain.join(" "));
                    } else if kind == 2 {
                        self.lost += word(tail + 16);
                    }
                    tail += size;
                }
                fence(Ordering::Release);
                unsafe { std::ptr::write_volatile(tail_at, head) };
            }
        }
    }

    /// a sampler, the flag that stops its drains and the thread draining it
    pub type Draining = (
        std::sync::Arc<std::sync::Mutex<Sampler>>,
        std::sync::Arc<std::sync::atomic::AtomicBool>,
        std::thread::JoinHandle<()>,
    );

    /// the sampler, drained every 10 ms by a thread of its own until the
    /// returned flag is set, so a ring never fills between drains
    pub fn start_draining() -> Option<Draining> {
        let sampler = std::sync::Arc::new(std::sync::Mutex::new(Sampler::start()?));
        let stop = std::sync::Arc::new(std::sync::atomic::AtomicBool::new(false));
        let (s, f) = (
            std::sync::Arc::clone(&sampler),
            std::sync::Arc::clone(&stop),
        );
        let thread = std::thread::spawn(move || {
            while !f.load(std::sync::atomic::Ordering::Relaxed) {
                std::thread::sleep(std::time::Duration::from_millis(10));
                s.lock().unwrap().drain();
            }
        });
        Some((sampler, stop, thread))
    }

    impl Drop for Sampler {
        fn drop(&mut self) {
            self.drain();
            let _ = writeln!(self.out, "# lost {}", self.lost);
        }
    }
}

/// The plan time of whole ten-leg autos ([`auto_json`]) on the shipped and
/// the Field pack: per auto, every plan's wall time summed, the warm-up's
/// first plan included, cold (the pack's first run, after the route's
/// warm-up bakes have landed) and warm (the same auto run again on the same
/// pack). Rows give the plans per auto, the totals' p50, p95 and max, each
/// plan's p50 and max, and a digest of every run as the corpus test makes
/// it. `TEMPO_AUTO_COUNT` sets the autos per pack (40), `TEMPO_LEG_PACK`
/// narrows to one pack, `TEMPO_AUTO_DUMP=<file>` writes one line per run:
/// pack, auto, `cold` or `warm`, the total in nanoseconds and the plans,
/// and `TEMPO_PLAN_DUMP=<file>` one line per plan as the corpus test writes
/// them, `cold` or `warm` in place of the mode.
#[test]
#[ignore]
fn ten_leg_auto_plan_totals() {
    let var = |name: &str| std::env::var(name).ok();
    let autos: u64 = var("TEMPO_AUTO_COUNT")
        .and_then(|v| v.parse().ok())
        .unwrap_or(40);
    let root = std::env::var("TEMPO_LEG_ROOT").map_or_else(
        |_| std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../.."),
        std::path::PathBuf::from,
    );
    let read = |path: &str| std::fs::read_to_string(root.join(path)).expect("pack");
    let mut dump = var("TEMPO_AUTO_DUMP")
        .map(|path| std::io::BufWriter::new(std::fs::File::create(path).expect("dump file")));
    let mut plan_dump = var("TEMPO_PLAN_DUMP")
        .map(|path| std::io::BufWriter::new(std::fs::File::create(path).expect("dump file")));
    let mut quality = var("TEMPO_QUALITY_OUT")
        .map(|path| std::io::BufWriter::new(std::fs::File::create(path).expect("quality file")));
    #[cfg(target_os = "linux")]
    let sampler = sampler::start_draining();
    println!(
        "{:<8} {:>5} {:>6} | {:>8} {:>8} {:>8} | {:>8} {:>8} {:>8} | {:>8} {:>8} | digest",
        "pack",
        "autos",
        "plans",
        "cold p50",
        "cold p95",
        "cold max",
        "warm p50",
        "warm p95",
        "warm max",
        "plan p50",
        "plan max"
    );
    for (name, path) in [
        ("shipped", "assets/fields/rebuilt-2026.toml"),
        (
            "field",
            "tests/fixtures/planning/fields/rebuilt2026Field.toml",
        ),
    ] {
        if var("TEMPO_LEG_PACK").is_some_and(|p| p != name) {
            continue;
        }
        let toml = read(path);
        let (mut cold, mut warm, mut plans, mut counts) =
            (Vec::new(), Vec::new(), Vec::new(), Vec::new());
        let mut digest = 0xcbf2_9ce4_8422_2325u64;
        for i in 0..autos {
            if var("TEMPO_AUTO_ONLY").is_some_and(|v| v.parse::<u64>().ok() != Some(i)) {
                continue;
            }
            let pack = Arc::new(parse_game_pack(&toml).expect("pack parses"));
            let red = i % 2 == 1;
            let json = auto_json(
                &pack,
                0x10_1e65 ^ (i << 8) ^ ((name.len() as u64) << 40),
                red,
            );
            if var("TEMPO_LEG_SHOW").is_some() {
                eprintln!("auto {i}: {json}");
            }
            for (kind, totals) in [("cold", &mut cold), ("warm", &mut warm)] {
                let run = run_route_on(Arc::clone(&pack), &json, red);
                let times: Vec<u64> = run
                    .warm_ns
                    .iter()
                    .chain(&run.auto_ns)
                    .map(|t| t.0)
                    .collect();
                let total: u64 = times.iter().sum();
                if var("TEMPO_LEG_SHOW").is_some() {
                    if !run.skipped.is_empty() {
                        eprintln!("{name} {kind} {i} skipped {:?}", run.skipped);
                    }
                    eprintln!(
                        "{name} {kind} {i} completed {} holds {} {:.9} pose {:016x} {:016x} {:016x}",
                        run.completed,
                        run.holds.0,
                        run.holds.1,
                        run.final_pose.x_m.to_bits(),
                        run.final_pose.y_m.to_bits(),
                        run.final_pose.theta_rad.to_bits(),
                    );
                }
                if kind == "cold" {
                    plans.extend_from_slice(&times);
                    counts.push(times.len() as u64);
                }
                totals.push(total);
                fold(&mut digest, run.digest);
                if let Some(out) = quality.as_mut() {
                    write_quality(out, &format!("{name} {kind} {i}"), &run);
                }

                if let Some(out) = dump.as_mut() {
                    writeln!(out, "{name} {i} {kind} {total} {}", times.len()).expect("dump");
                }
                if let Some(out) = plan_dump.as_mut() {
                    let plans = run.warm_ns.iter().chain(&run.auto_ns);
                    for (k, ((ns, routed), phases)) in plans.zip(&run.phases).enumerate() {
                        let phases: Vec<String> = phases.iter().map(u64::to_string).collect();
                        let when = if k < run.warm_ns.len() {
                            "warmup"
                        } else {
                            "auto"
                        };
                        writeln!(
                            out,
                            "{name} {kind} {i} {when} {ns} {} {}",
                            u8::from(*routed),
                            phases.join(" ")
                        )
                        .expect("dump");
                    }
                }
            }
        }
        for v in [&mut cold, &mut warm, &mut plans, &mut counts] {
            v.sort_unstable();
        }
        println!(
            "{:<8} {:>5} {:>6} | {:>8.3} {:>8.3} {:>8.3} | {:>8.3} {:>8.3} {:>8.3} | {:>8.3} {:>8.3} | {digest:016x}",
            name,
            autos,
            counts[counts.len() / 2],
            percentile_ms(&cold, 0.5),
            percentile_ms(&cold, 0.95),
            percentile_ms(&cold, 1.0),
            percentile_ms(&warm, 0.5),
            percentile_ms(&warm, 0.95),
            percentile_ms(&warm, 1.0),
            percentile_ms(&plans, 0.5),
            percentile_ms(&plans, 1.0),
        );
    }
    #[cfg(target_os = "linux")]
    if let Some((sampler, stop, thread)) = sampler {
        stop.store(true, std::sync::atomic::Ordering::Relaxed);
        let _ = thread.join();
        drop(sampler);
    }
}

/// One ten-leg auto run as a robot runs it, warmed while disabled: what the
/// warm-up planned and how long it took to land, and what the auto planned
/// once it started.
struct AutoRun {
    /// Plan records and clearance measurements for `TEMPO_QUALITY_OUT`.
    measurement: Run,
    /// Per-tick true pose, reference and command for `TEMPO_PATH_DUMP`.
    trace: Vec<[f64; 13]>,
    /// the plans the warm-up made, the first leg's and the later groups'
    warm_plans: usize,
    /// from `warm` until the first leg's plan has landed (ns)
    first_ns: u64,
    /// from `warm` until every plan it asked for has landed (ns)
    preplan_ns: u64,
    /// the warm-up's plans' wall times summed (ns)
    warm_ns: u64,
    /// each plan made after the auto's first tick, on any thread (ns)
    run_ns: Vec<u64>,
    /// the replans the auto installed
    replans: u32,
    /// the leg starts that held for a plan, and their time on the auto clock
    holds: (u32, f64),
    /// the same by cause (`AutoRuntime::plan_holds_by_cause`)
    holds_by_cause: [(u32, f64); 5],
    /// the auto clock when the route ended or the run was cut off (s)
    drive_s: f64,
    /// whether the route ended before the run was cut off
    complete: bool,
    /// how long a leg start had held when the run was cut off (s), which no
    /// count of holds includes; zero for a route that ended
    open_hold_s: f64,
    /// the legs skipped for want of a route
    skipped: usize,
    /// every command of the run, bit for bit
    digest: u64,
    /// from `AutoRuntime::new` until the work it left the worker pool is
    /// done (ns), zero for a run warmed at once
    configure_ns: u64,
    /// Construction, warm-up, and all queued background work through readiness (ns).
    disabled_ns: u64,
    /// each tick's wall time on the calling thread, until it has a command
    /// (ns)
    tick_ns: Vec<u64>,
    /// Live bytes after construction, after the run, and the run's peak, relative to entry.
    heap: [i64; 3],
}

/// Run the ten-leg auto `json` on `pack` in `mode`, warmed as a robot warms
/// it while disabled and started once the warm-up's plans have landed.
/// Without `preplan` the warm-up plans no later group ahead, as one with no
/// pre-planning warms, and the look-ahead plans them as the auto drives; a
/// caller gives each run a pack, and so a plan cache, of its own. A
/// robot run gives the planning workers what a 20 ms loop leaves them after
/// each tick, or with `drain` (and under `TEMPO_AUTO_DRAIN_PLANS`) until
/// their work is done, so each plan lands by the tick after the one that
/// asks for it on any machine.
fn run_auto(
    pack: Arc<GamePack>,
    json: &str,
    red: bool,
    mode: PlanningMode,
    preplan: bool,
    drain: bool,
) -> AutoRun {
    let cache = plan_cache_for_pack(&pack);
    let measure = std::env::var_os("TEMPO_QUALITY_OUT").is_some();
    let mut body = Body::of(json);
    if red {
        for end in &mut body.ends {
            let flipped = pack.mirror_pose(Pose2d::new(end.x_m, end.y_m, 0.0));
            *end = Point2d::new(flipped.x_m, flipped.y_m);
        }
    }
    let geometry = Arc::clone(&pack);
    let mut quality = Quality {
        complete_s: 0.0,
        settle_s: 0.0,
        replans: 0,
        tracking_m: 0.0,
        tracking_rad: 0.0,
        min_clear_m: f64::INFINITY,
        raw_min_clear_m: f64::INFINITY,
        endpoint_relative_clear_m: f64::INFINITY,
        touched: 0,
        trajectories: 0,
    };
    let mut installed = (0, 0);
    let (mut config, start_pose, segments) = route_from_json(json).expect("route parses");
    config.planning_mode = mode;
    if let Some(lag) = realism_lag() {
        config.follower_latency_s = lag;
    }
    let route_acceleration = segments
        .first()
        .map_or(0.0, |segment| segment.constraints.max_acceleration_mps2);
    let tolerances: Vec<_> = segments
        .iter()
        .map(|segment| {
            (
                segment
                    .translation_tolerance_m
                    .unwrap_or(config.default_translation_tolerance_m),
                segment
                    .rotation_tolerance_rad
                    .unwrap_or(config.default_rotation_tolerance_rad),
            )
        })
        .collect();
    let alliance = if red { Alliance::Red } else { Alliance::Blue };
    let initial_heap = heap_probe::live() as i64;
    heap_probe::reset_peak();
    let configuring = Instant::now();
    let mut runtime = AutoRuntime::new(pack, config, start_pose, segments, alliance);
    let configure_ns = if std::env::var("TEMPO_AUTO_WARM_AT_ONCE").is_ok() {
        0
    } else {
        let_background_finish();
        configuring.elapsed().as_nanos() as u64
    };
    let configured_heap = heap_probe::live() as i64 - initial_heap;
    cache.time_plans(true);
    let warming = Instant::now();
    let warm = |runtime: &mut AutoRuntime| {
        if preplan {
            runtime.warm()
        } else {
            runtime.warm_without_later_legs()
        }
    };
    while !warm(&mut runtime) && tempo_core::worker_pool::outstanding() > 0 {
        std::thread::sleep(Duration::from_micros(20));
    }
    let mut first_ns = None;
    loop {
        if first_ns.is_none() && runtime.warm_landed() {
            first_ns = Some(warming.elapsed().as_nanos() as u64);
        }
        let (landed, asked) = runtime.warm_progress();
        if landed == asked {
            break;
        }
        std::thread::sleep(Duration::from_micros(20));
    }
    let preplan_ns = warming.elapsed().as_nanos() as u64;
    let first_ns = first_ns.unwrap_or(preplan_ns);
    let warm_records = cache.take_plan_records();
    let warm_plans = warm_records.len();
    let warm_ns = warm_records.iter().map(|r| r.ns).sum();
    // the warm-up's bakes run while the robot waits disabled
    let_background_finish();
    let disabled_ns = configuring.elapsed().as_nanos() as u64;
    cache.take_plan_records();
    let start = runtime.runtime_start_pose();
    let mut sim = SimPhysics::new(start, realism(route_acceleration));
    let mut digest = 0xcbf2_9ce4_8422_2325u64;
    let mut reported = start;
    let mut sim_true = start;
    let trace_on = std::env::var_os("TEMPO_PATH_DUMP").is_some();
    let mut trace = Vec::new();
    let mut t = 0.0;
    let mut tick_ns = Vec::new();
    // Plan-bit probes can drain background work between ticks. Timing
    // probes retain the 20 ms deadline.
    let drain_plans = drain || std::env::var_os("TEMPO_AUTO_DRAIN_PLANS").is_some();
    while t <= sim_limit_s(60.0) && !runtime.is_complete() {
        let began = Instant::now();
        let command = loop {
            match runtime.tick(reported, t, AutoTickInputs::default()) {
                AutoTick::Command(command) => break command,
                AutoTick::NeedsFreshInputs => continue,
            }
        };
        tick_ns.push(began.elapsed().as_nanos() as u64);
        if trace_on {
            let reference = runtime.current_target_state(t);
            trace.push([
                t,
                runtime.current_segment_index() as f64,
                f64::from(u8::from(runtime.holding_for_plan())),
                sim_true.x_m,
                sim_true.y_m,
                sim_true.theta_rad,
                reference.map_or(f64::NAN, |s| s.position.x_m),
                reference.map_or(f64::NAN, |s| s.position.y_m),
                reference.map_or(f64::NAN, |s| s.target_heading_rad),
                command.vx_mps,
                command.vy_mps,
                command.omega_rad_ps,
                f64::from(u8::from(runtime.phase() == AutoPhase::Driving)),
            ]);
        }
        if measure && runtime.phase() == AutoPhase::Driving {
            if let Some(state) = runtime.current_target_state(t) {
                quality.tracking_m = quality.tracking_m.max(
                    (state.position.x_m - sim_true.x_m).hypot(state.position.y_m - sim_true.y_m),
                );
                quality.tracking_rad = quality.tracking_rad.max(
                    tempo_core::field::wrap_pi(state.target_heading_rad - sim_true.theta_rad).abs(),
                );
            }
            if runtime.path_key() != installed {
                installed = runtime.path_key();
                let (least, raw_least, endpoint_relative) =
                    trajectory_clearance(&runtime, &geometry, &body, t, reported);
                quality.trajectories += 1;
                quality.touched += u32::from(least < -1e-6);
                quality.min_clear_m = quality.min_clear_m.min(least);
                quality.raw_min_clear_m = quality.raw_min_clear_m.min(raw_least);
                quality.endpoint_relative_clear_m =
                    quality.endpoint_relative_clear_m.min(endpoint_relative);
            }
        }
        match runtime.phase() {
            AutoPhase::PreBlocking | AutoPhase::PostBlocking => runtime.notify_blocking_done(t),
            AutoPhase::Driving if arrived_by_tolerance(&runtime, reported, &tolerances) => {
                runtime.notify_segment_arrived_by_tolerance(t);
            }
            _ => {}
        }
        runtime.drain_fired();
        if mode == PlanningMode::Robot {
            let deadline = began + Duration::from_millis(20);
            while tempo_core::worker_pool::outstanding() > 0
                && (drain_plans || Instant::now() < deadline)
            {
                std::thread::sleep(Duration::from_micros(50));
            }
        }
        for word in [
            command.vx_mps.to_bits(),
            command.vy_mps.to_bits(),
            command.omega_rad_ps.to_bits(),
            runtime.current_segment_index() as u64,
        ] {
            fold(&mut digest, word);
        }
        let step = sim.step(command);
        if (step.true_pose.x_m - sim_true.x_m).hypot(step.true_pose.y_m - sim_true.y_m)
            > 0.05 * step.dt_s
        {
            quality.settle_s = step.t_s;
        }
        sim_true = step.true_pose;
        reported = step.reported_pose;
        t = step.t_s;
    }
    let_background_finish();
    let records = cache.take_plan_records();
    let run_ns = records.iter().map(|r| r.ns).collect();
    cache.time_plans(false);
    quality.complete_s = t;
    quality.replans = runtime.replan_stats().0;
    fold(&mut digest, runtime.skipped_segments().len() as u64);
    let mut plans: Vec<u64> = warm_records
        .iter()
        .chain(&records)
        .filter_map(|r| r.digest)
        .collect();
    plans.sort_unstable();
    plans.dedup();
    let mut distinct = 0xcbf2_9ce4_8422_2325u64;
    for plan in plans {
        fold(&mut distinct, plan);
    }
    AutoRun {
        trace,
        measurement: Run {
            warm_ns: times(&warm_records),
            phases: warm_records
                .iter()
                .chain(&records)
                .map(|r| r.phases)
                .collect(),
            auto_ns: times(&records),
            background_ns: 0,
            digest,
            commands: digest,
            distinct,
            quality,
            skipped: runtime.skipped_segments().to_vec(),
            completed: runtime.is_complete(),
            final_pose: sim_true,
            holds: runtime.plan_holds(),
        },
        warm_plans,
        first_ns,
        preplan_ns,
        warm_ns,
        run_ns,
        replans: runtime.replan_stats().0,
        holds: runtime.plan_holds(),
        holds_by_cause: runtime.plan_holds_by_cause(),
        drive_s: t,
        complete: runtime.is_complete(),
        open_hold_s: runtime.open_hold_s(t),
        skipped: runtime.skipped_segments().len(),
        digest,
        configure_ns,
        disabled_ns,
        tick_ns,
        heap: [
            configured_heap,
            heap_probe::live() as i64 - initial_heap,
            heap_probe::peak() as i64 - initial_heap,
        ],
    }
}

/// What ten-leg autos ([`auto_json`]) plan once they run, with the later
/// groups' plans made while disabled and without, in the replay and the
/// robot planning modes, on the shipped and the Field pack. Each auto is
/// warmed as a robot warms it while disabled and starts once the warm-up's
/// plans have landed; the simulated robot tracks every plan exactly.
///
/// Columns: `warm` the plans the warm-up made per auto (p50), `pre p50` and
/// `pre max` the time from `warm` until they had all landed (ms; on the
/// calling thread in replay, where the warm-up plans in place), `run` the
/// plans made after the auto's first tick, on any thread, in all, `none`
/// the autos that made none and `w/o skip` those that made some with no leg
/// skipped for want of a route, `run p50`, `run p95` and `run max` the
/// time those plans took per auto (ms), `replans` and `holds` in all, and
/// the digest of every command. In replay the digests with and without
/// the warmed plans are the same. `TEMPO_AUTO_COUNT` sets the autos per
/// pack (40), `TEMPO_LEG_PACK` narrows to one pack and `TEMPO_AUTO_MODE`
/// to `replay` or `robot`. `TEMPO_AUTO_DUMP=<file>` writes one line per
/// auto: the pack, the mode, whether the later groups were planned ahead,
/// the auto, its pre-plan time, its warm-up's plans' wall times summed, the
/// time from `AutoRuntime::new` until the work it left the worker pool was
/// done, and the 99th percentile and longest of its ticks on the calling
/// thread, in nanoseconds, then after the digest the time from `warm` until
/// the first leg's plan landed, the leg starts that held and their time on
/// the auto clock (ms), the legs skipped, the plans made after the first
/// tick, the auto clock at the route's end (ms), and the holds and their
/// time (ms) by cause in the order of `AutoRuntime::plan_holds_by_cause`,
/// whether the route ended before the run's time limit (1 or 0), and how
/// long a leg start had held at that limit (ms), which no hold count has.
/// The bench's planning-time tool reads those.
/// `TEMPO_AUTO_WARM_AT_ONCE=1` warms each auto as
/// soon as it is built, its background work still queued, as a robot warms
/// a route it builds while disabled; its configure time reads zero.
/// The dump also records live heap bytes after configure and at completion,
/// peak bytes above the allocation count before construction, total disabled
/// startup time through the final background-work drain, and the command digest. Build with `TEMPO_HEAP_PROBE=1` for allocation counts, separately
/// from timing runs. `TEMPO_BAKE_COUNTERS=1` at build time reports each route,
/// exact key, baked graph, its corner and edge counts, allocated bytes and
/// construction time, and every retry graph a plan queries, to stderr.
/// `TEMPO_AUTO_ONLY=<index>` and `TEMPO_AUTO_PREPLAN=on|off` select one run
/// for heap measurements in a fresh process, so retirement of the preceding
/// route cannot subtract from the measured live bytes.
/// `TEMPO_AUTO_DRAIN_PLANS=1` drains background work between ticks for
/// plan-bit comparisons; within-tick waits retain the robot loop budget.
/// `TEMPO_AUTO_PLAN_WAIT_S=<s>` sets each route's wait on a worker within a
/// tick (`config.planWaitS`); at 0 a tick looks once for a plan it asks for
/// and does not wait, as a roboRIO's loop has no time to, so nearly every
/// leg start that asks for a plan holds.
/// `TEMPO_PATH_DUMP=<file>` records each tick's pack, mode, preplan flag,
/// auto, clock, leg index, hold flag, true pose, reference pose, command
/// and driving flag. `TEMPO_QUALITY_OUT`, `TEMPO_LEG_LAG` and
/// `TEMPO_LEG_NOISE` use the corpus measurements and simulated drivetrain.
#[test]
#[ignore]
fn ten_leg_auto_runtime_planning() {
    let var = |name: &str| std::env::var(name).ok();
    let autos: u64 = var("TEMPO_AUTO_COUNT")
        .and_then(|v| v.parse().ok())
        .unwrap_or(40);
    let root = std::env::var("TEMPO_LEG_ROOT").map_or_else(
        |_| std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../.."),
        std::path::PathBuf::from,
    );
    let read = |path: &str| std::fs::read_to_string(root.join(path)).expect("pack");
    let mut auto_dump = var("TEMPO_AUTO_DUMP")
        .map(|path| std::io::BufWriter::new(std::fs::File::create(path).expect("dump file")));
    let mut quality = var("TEMPO_QUALITY_OUT")
        .map(|path| std::io::BufWriter::new(std::fs::File::create(path).expect("quality file")));
    let mut path_dump = var("TEMPO_PATH_DUMP")
        .map(|path| std::io::BufWriter::new(std::fs::File::create(path).expect("path file")));
    tempo_core::worker_pool::start();
    println!(
        "{:<8} {:<6} {:<7} {:>5} | {:>5} {:>8} {:>8} | {:>5} {:>5} {:>8} {:>8} {:>8} {:>8} | {:>7} {:>5} {:>8} | digest",
        "pack",
        "mode",
        "preplan",
        "autos",
        "warm",
        "pre p50",
        "pre max",
        "run",
        "none",
        "w/o skip",
        "run p50",
        "run p95",
        "run max",
        "replans",
        "holds",
        "hold s"
    );
    for (name, path) in [
        ("shipped", "assets/fields/rebuilt-2026.toml"),
        (
            "field",
            "tests/fixtures/planning/fields/rebuilt2026Field.toml",
        ),
    ] {
        if var("TEMPO_LEG_PACK").is_some_and(|p| p != name) {
            continue;
        }
        let toml = read(path);
        for (mode, mode_name) in [
            (PlanningMode::Replay, "replay"),
            (PlanningMode::Robot, "robot"),
        ] {
            if var("TEMPO_AUTO_MODE").is_some_and(|m| m != mode_name) {
                continue;
            }
            for preplan in [true, false] {
                if var("TEMPO_AUTO_PREPLAN")
                    .is_some_and(|value| value != if preplan { "on" } else { "off" })
                {
                    continue;
                }
                let (mut warm, mut pre, mut run_totals) = (Vec::new(), Vec::new(), Vec::new());
                let (mut run_plans, mut none, mut replans) = (0usize, 0u64, 0u32);
                let mut unskipped = 0u64;
                let (mut holds, mut hold_s) = (0u32, 0.0f64);
                let mut digest = 0xcbf2_9ce4_8422_2325u64;
                for i in (0..autos).filter(|i| {
                    var("TEMPO_AUTO_ONLY").is_none_or(|v| v.parse::<u64>().ok() == Some(*i))
                }) {
                    // a pack of its own per auto, so every auto starts on a
                    // cache no auto has planned over
                    let pack = Arc::new(parse_game_pack(&toml).expect("pack parses"));
                    let red = i % 2 == 1;
                    let json = auto_json(
                        &pack,
                        0x10_1e65 ^ (i << 8) ^ ((name.len() as u64) << 40),
                        red,
                    );
                    if var("TEMPO_LEG_SHOW").is_some() {
                        eprintln!("auto {name} {mode_name} {preplan} {i}: {json}");
                    }
                    if option_env!("TEMPO_BAKE_COUNTERS").is_some() {
                        eprintln!("BAKE_ROUTE {name} {mode_name} {preplan} {i}");
                    }
                    let json =
                        match var("TEMPO_AUTO_PLAN_WAIT_S").and_then(|v| v.parse::<f64>().ok()) {
                            Some(wait_s) => {
                                let mut route: Value = serde_json::from_str(&json).expect("route");
                                route["config"]["planWaitS"] = json!(wait_s);
                                route.to_string()
                            }
                            None => json,
                        };
                    let run = run_auto(pack, &json, red, mode, preplan, false);
                    if let Some(out) = path_dump.as_mut() {
                        for tick in &run.trace {
                            let values: Vec<_> = tick.iter().map(f64::to_string).collect();
                            writeln!(out, "{name} {mode_name} {preplan} {i} {}", values.join(" "))
                                .expect("path tick");
                        }
                    }
                    if var("TEMPO_LEG_SHOW").is_some() && !run.measurement.skipped.is_empty() {
                        eprintln!(
                            "auto {name} {mode_name} {preplan} {i} skipped {:?}",
                            run.measurement.skipped
                        );
                    }
                    if let Some(out) = quality.as_mut() {
                        write_quality(
                            out,
                            &format!("{name} {mode_name} {preplan} {i}"),
                            &run.measurement,
                        );
                    }
                    if let Some(out) = auto_dump.as_mut() {
                        let mut ticks = run.tick_ns.clone();
                        ticks.sort_unstable();
                        let at = |p: f64| ticks.get(((ticks.len() as f64 - 1.0) * p) as usize);
                        write!(
                            out,
                            "{name} {mode_name} {preplan} {i} {} {} {} {} {} {} {} {} {} {:016x} {}",
                            run.preplan_ns,
                            run.warm_ns,
                            run.configure_ns,
                            at(0.99).copied().unwrap_or(0),
                            at(1.0).copied().unwrap_or(0),
                            run.heap[0],
                            run.heap[1],
                            run.heap[2],
                            run.disabled_ns,
                            run.digest,
                            run.first_ns,
                        )
                        .expect("dump");
                        write!(
                            out,
                            " {} {} {} {} {}",
                            run.holds.0,
                            (run.holds.1 * 1e3).round() as u64,
                            run.skipped,
                            run.run_ns.len(),
                            (run.drive_s * 1e3).round() as u64,
                        )
                        .expect("dump");
                        for (count, held_s) in run.holds_by_cause {
                            write!(out, " {count} {}", (held_s * 1e3).round() as u64)
                                .expect("dump");
                        }
                        writeln!(
                            out,
                            " {} {}",
                            u8::from(run.complete),
                            (run.open_hold_s * 1e3).round() as u64
                        )
                        .expect("dump");
                    }
                    warm.push(run.warm_plans as u64);
                    pre.push(run.preplan_ns);
                    run_plans += run.run_ns.len();
                    none += u64::from(run.run_ns.is_empty());
                    unskipped += u64::from(!run.run_ns.is_empty() && run.skipped == 0);
                    run_totals.push(run.run_ns.iter().sum::<u64>());
                    replans += run.replans;
                    holds += run.holds.0;
                    hold_s += run.holds.1;
                    fold(&mut digest, run.digest);
                }
                for v in [&mut warm, &mut pre, &mut run_totals] {
                    v.sort_unstable();
                }
                println!(
                    "{:<8} {:<6} {:<7} {:>5} | {:>5} {:>8.3} {:>8.3} | {:>5} {:>5} {:>8} {:>8.3} {:>8.3} {:>8.3} | {:>7} {:>5} {:>8.3} | {digest:016x}",
                    name,
                    mode_name,
                    if preplan { "on" } else { "off" },
                    warm.len(),
                    warm[warm.len() / 2],
                    percentile_ms(&pre, 0.5),
                    percentile_ms(&pre, 1.0),
                    run_plans,
                    none,
                    unskipped,
                    percentile_ms(&run_totals, 0.5),
                    percentile_ms(&run_totals, 0.95),
                    percentile_ms(&run_totals, 1.0),
                    replans,
                    holds,
                    hold_s,
                );
            }
        }
    }
}

/// Four routes with identical inputs share a pack and stay alive while a
/// fifth copy drives. Bake counters show construction duplicates and which
/// shared graphs the selected auto queries.
#[test]
#[ignore]
fn ten_leg_auto_shared_bakes() {
    let root = std::env::var("TEMPO_LEG_ROOT").map_or_else(
        |_| std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../.."),
        std::path::PathBuf::from,
    );
    println!("pack shared bake copies");
    for (name, path) in [
        ("shipped", "assets/fields/rebuilt-2026.toml"),
        (
            "field",
            "tests/fixtures/planning/fields/rebuilt2026Field.toml",
        ),
    ] {
        let pack =
            Arc::new(parse_game_pack(&std::fs::read_to_string(root.join(path)).unwrap()).unwrap());
        let json = auto_json(&pack, 0x10_1e65 ^ ((name.len() as u64) << 40), false);
        let (mut config, start, segments) = route_from_json(&json).unwrap();
        config.planning_mode = PlanningMode::Robot;
        let mut routes = Vec::new();
        for copy in 0..4 {
            eprintln!("BAKE_ROUTE {name} shared false {copy}");
            routes.push(AutoRuntime::new(
                Arc::clone(&pack),
                config.clone(),
                start,
                segments.clone(),
                Alliance::Blue,
            ));
            let_background_finish();
        }
        eprintln!("BAKE_ROUTE {name} shared true 4");
        let run = run_auto(pack, &json, false, PlanningMode::Replay, true, false);
        println!("{name} shared {} {:016x}", routes.len() + 1, run.digest);
        drop(routes);
        let_background_finish();
    }
}

/// The tutorial seed and the two-leg noisy-handoff regression route,
/// with the shipped zones and each route's authored robot and limits.
#[test]
#[ignore]
fn named_clearance_routes() {
    let root = std::env::var("TEMPO_LEG_ROOT").map_or_else(
        |_| std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../.."),
        std::path::PathBuf::from,
    );
    let toml = std::fs::read_to_string(root.join("assets/fields/rebuilt-2026.toml")).unwrap();
    let pack = parse_game_pack(&toml).unwrap();
    let mut route: Value =
        serde_json::from_str(&route_json(&pack, Mode::Held, 1, false, false)).unwrap();
    route["startPose"] = json!([2.4, 2.2, 0.0]);
    let half = 32.5 * 0.0254 / 2.0;
    route["config"]["robotRadiusM"] = json!(half * std::f64::consts::SQRT_2);
    route["config"]["footprint"] =
        json!([[-half, -half], [half, -half], [half, half], [-half, half]]);
    route["segments"].as_array_mut().unwrap().truncate(1);
    route["segments"][0]["target"] = json!([13.7, 5.8]);
    route["segments"][0]["constraints"] = json!([4.5, 6.0, 8.1, 0.0, 0.0, 0.0]);
    route["segments"][0]["rotation"] =
        json!({"startHeadingRad":0.0,"faceTravel":false,"keyframes":[]});
    let mut out =
        std::fs::File::create(std::env::var("TEMPO_QUALITY_OUT").expect("quality output")).unwrap();
    write_quality(
        &mut out,
        "shipped lesson1 0",
        &run_route(&toml, &route.to_string(), false),
    );
    route["startPose"] = json!([2.638, 6.286, 0.0]);
    route["config"]["gains"] = json!([8.0, 0.0, 0.0, 6.0, 0.0, 0.0]);
    route["config"]["maxAngularVelocityRadS"] = json!(12.759319192572057);
    route["config"]["maxAngularAccelerationRadS2"] = json!(58.6597507573203);
    let mut first = route["segments"][0].clone();
    first["target"] = json!([6.673, 4.414]);
    first["constraints"] = json!([4.5, 3.0, 8.1, 0.0, 0.0, 0.0]);
    first["rotation"] = json!({"startHeadingRad":0.0,"faceTravel":false,
        "keyframes":[[1.0,-0.208,null]]});
    let mut second = first.clone();
    second["target"] = json!([2.638, 1.554]);
    second["rotation"] = json!({"startHeadingRad":-0.208,"faceTravel":false,
        "keyframes":[[1.0,-2.111,null]]});
    second["junction"] = json!({"type":"smooth","fraction":1.0});
    route["segments"] = json!([first, second]);
    write_quality(
        &mut out,
        "shipped owner 0",
        &run_route(&toml, &route.to_string(), false),
    );
    if let Ok(path) = std::env::var("TEMPO_QUALITY_ROUTE") {
        let route = std::fs::read_to_string(path).expect("named route JSON");
        write_quality(
            &mut out,
            "shipped external 0",
            &run_route(&toml, &route, false),
        );
    }
}
