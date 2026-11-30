//! How long the control loop spends in one auto tick, measured over a seeded
//! corpus of three-leg autos: 120 routes per pack and clearance model, half
//! of them flipped to the red alliance, on the shipped pack, the Field pack,
//! four traced-U packs and twelve random packs, for a point robot of radius
//! 0.622 m and a 0.88 m square holding its heading, turning through keyframes
//! and facing its travel. Each route runs through `AutoRuntime` with ideal
//! simulated physics, after `warm`, and every tick's wall time is recorded:
//! the tick that starts a leg, and every tick.
//!
//! Wall time is an observation, not a pass/fail threshold, so the test only
//! prints. Run it in release:
//!
//!     cargo test --release -p tempo-core --test leg_start_latency -- --ignored --nocapture
//!
//! Routes run under `PlanningMode::Robot`, where a leg start holds for a
//! plan a worker has not finished, or under `PlanningMode::Replay` with
//! `TEMPO_LEG_REPLAY=1`, where the tick waits for it.
//! `TEMPO_LEG_PACE=1` gives background work the time a 20 ms loop leaves it
//! between ticks; without it ticks run back to back, except that a held
//! tick is followed by the rest of a 20 ms loop as on a robot, so a hold
//! lasts the loops it would. `TEMPO_LEG_LOOP=1` starts a tick every 20 ms
//! of wall time whatever the workers are doing, as a robot's loop does, and
//! `period` reports the longest time between two tick starts: run under
//! `chrt -f 99 taskset -c 0` it shows whether the workers take the loop's
//! core from it. `TEMPO_LEG_SHOVE=1` shifts the pose estimate
//! 0.4 m across the travel 40 ticks into each leg, which makes a replan.
//! `TEMPO_LEG_COLD=1` skips the warm-up, so the first leg plans as the auto
//! starts. `TEMPO_LEG_ROUTES`, `TEMPO_LEG_PACK` and `TEMPO_LEG_MODE` narrow the
//! corpus. Each cell's digest folds every command of its routes, bit for
//! bit, for comparing two builds; under `PlanningMode::Robot` it also folds
//! the holds, whose length depends on the machine.
//!
//! `holds` counts the holds, `loops` and `p50` give the longest and median
//! hold in loops (the ticks that held), and `hold max` the longest in wall
//! time (ms), from the first held tick to the tick the plan landed on.
//! `coast` is the farthest the robot coasted through one hold (m), `clear`
//! the least clearance of its outline, while it coasted, from an obstacle,
//! terrain or wall it stood clear of as the hold began (m; negative in
//! contact), and `touch` the holds whose coast came into contact.
//! `TEMPO_LEG_LAG=<s>` gives the simulated drivetrain a first-order lag of
//! that many seconds and sets the route's follower latency to it.
//! `>2ms` and `>20ms` count the ticks over 2 ms and 20 ms, and `tick max`
//! is the longest: a tick's time is everything the loop spends in Tempo,
//! the tick, the host's signals after it and the drain of fired events.
//! `into` is the largest change of the field-frame
//! command per second into a held tick (m/s²; the corpus's legs accelerate
//! at 6), and `out of` the largest over the first five driving ticks after
//! a hold the robot coasted through; a robot at rest starts its plan as it
//! starts any leg. `TEMPO_LEG_SMOOTH=1` joins each leg to the one before
//! at a smooth junction between legs of different top speeds, so legs
//! start at speed. `new max` is the longest `AutoRuntime::new` on the
//! calling thread, which a host that builds a route at the auto's start
//! pays in that loop. The last line gives the planning workers the process
//! ran and the most jobs they ran at once.
//!
//! `total ms` sums the control thread's ticks. `cpu ms` is the CPU time every
//! thread of the process spent on the cell (building each runtime, its
//! background bakes and look-ahead workers, the ticks and the simulation),
//! less the time spent polling for background work to finish, and `cpu pre`
//! the part of it spent before each auto's first tick. They read `/proc` and
//! are 0 off Linux; the process total is counted in 10 ms clock ticks.

#![allow(clippy::disallowed_methods)]

use std::sync::atomic::{AtomicU64, Ordering};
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
use tempo_core::sim_physics::{SimPhysics, SimPhysicsConfig};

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

/// a three-leg route, every leg its own planning unit, with seven ends in
/// ten clear of every obstacle by the body's reach and the rest parked
/// within 5 cm of one
fn route_json(pack: &GamePack, mode: Mode, seed: u64, red: bool, smooth: bool) -> String {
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
                segment["junction"] = json!({"type": "smooth", "fraction": 1.0});
                segment["constraints"][0] = json!(if leg == 1 { 3.5 } else { 4.5 });
            }
            segment
        })
        .collect();
    let half = 0.44;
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
            "maxAngularVelocityRadS": 0.0,
            "followerLatencyS": 0.0,
            "footprint": footprint,
            "footprintPlainCircle": mode == Mode::Point,
        },
        "avoidZoneMask": "0",
        "segments": segments,
        "runtimeAlliance": if red { "RED" } else { "BLUE" },
    })
    .to_string()
}

/// CPU time every thread of the process has used, in nanoseconds, from the
/// utime and stime fields of `/proc/self/stat` (clock ticks of 10 ms, USER_HZ
/// 100)
fn process_cpu_ns() -> u64 {
    std::fs::read_to_string("/proc/self/stat")
        .ok()
        .and_then(|stat| {
            let after_name = stat.rsplit_once(')')?.1;
            let ticks: Option<Vec<u64>> = after_name
                .split_whitespace()
                .skip(11)
                .take(2)
                .map(|field| field.parse().ok())
                .collect();
            Some(ticks?.iter().sum::<u64>() * 10_000_000)
        })
        .unwrap_or(0)
}

/// CPU time the calling thread has used, in nanoseconds
fn thread_cpu_ns() -> u64 {
    std::fs::read_to_string("/proc/thread-self/schedstat")
        .ok()
        .and_then(|stat| stat.split_whitespace().next()?.parse().ok())
        .unwrap_or(0)
}

/// CPU time spent polling in `let_background_run`, in nanoseconds
static WAIT_CPU_NS: AtomicU64 = AtomicU64::new(0);

/// [`process_cpu_ns`] less the CPU time spent polling so far
fn cpu_less_waits_ns() -> u64 {
    process_cpu_ns().saturating_sub(WAIT_CPU_NS.load(Ordering::Relaxed))
}

/// wait up to `budget` for the planning workers to finish every job asked
/// of them so far
fn let_background_run(budget: Duration) {
    let deadline = Instant::now() + budget;
    let before = thread_cpu_ns();
    while tempo_core::worker_pool::outstanding() > 0 && Instant::now() < deadline {
        std::thread::sleep(Duration::from_micros(200));
    }
    WAIT_CPU_NS.fetch_add(thread_cpu_ns().saturating_sub(before), Ordering::Relaxed);
}

/// FNV-1a over 64-bit words
fn fold(digest: &mut u64, word: u64) {
    for byte in word.to_le_bytes() {
        *digest ^= u64::from(byte);
        *digest = digest.wrapping_mul(0x100_0000_01b3);
    }
}

struct Run {
    leg_starts_ns: Vec<u64>,
    ticks_ns: Vec<u64>,
    /// the wall time of each hold, from its first held tick to the tick its
    /// plan landed on
    holds_ns: Vec<u64>,
    /// the process CPU time spent before the auto's first tick: building
    /// the runtime, warming it and, paced, its background bakes
    before_start_cpu_ns: u64,
    /// the wall time `AutoRuntime::new` took on the calling thread
    build_ns: u64,
    /// the largest change of the field-frame command per second into a
    /// held tick, and over the first five driving ticks after a hold the
    /// robot coasted through
    hold_change: (f64, f64),
    /// each hold's length in loops: the ticks that held
    hold_loops: Vec<u32>,
    /// the farthest the robot coasted through one hold (m), and the least
    /// clearance of its outline from an obstacle or wall it stood clear of
    /// as the hold began (m; negative in contact)
    coast: (f64, f64),
    /// the holds whose coast touched an obstacle or wall the robot stood
    /// clear of as the hold began
    touches: usize,
    /// the longest time between the starts of two ticks under
    /// `TEMPO_LEG_LOOP=1` (ns)
    worst_period_ns: u64,
    digest: u64,
}

/// how a route runs: the runtime's planning mode, whether ticks are paced
/// to a 20 ms loop or start every 20 ms of wall time, whether each leg is
/// shoved into a replan, and the robot's outline in its own frame
#[derive(Clone, Copy)]
struct Drive<'a> {
    mode: PlanningMode,
    pace: bool,
    fixed_rate: bool,
    shove: bool,
    outline: &'a [Point2d],
    /// the drivetrain's first-order lag (s), which the route's follower
    /// latency is set to
    lag_s: f64,
}

/// `outline` placed at `pose`
fn placed(outline: &[Point2d], pose: Pose2d) -> Vec<Point2d> {
    let (sin_h, cos_h) = pose.theta_rad.sin_cos();
    outline
        .iter()
        .map(|v| {
            Point2d::new(
                pose.x_m + v.x_m * cos_h - v.y_m * sin_h,
                pose.y_m + v.x_m * sin_h + v.y_m * cos_h,
            )
        })
        .collect()
}

/// the least signed clearance of `outline` at `pose` from the obstacles and
/// walls `clear_of` keeps (an index into the pack's obstacles, or `None` for
/// the walls)
fn clearance(
    pack: &GamePack,
    outline: &[Point2d],
    pose: Pose2d,
    clear_of: &[Option<usize>],
) -> f64 {
    let at = placed(outline, pose);
    let (lo, hi) = pack.coordinate_bounds();
    clear_of
        .iter()
        .map(|which| match which {
            None => outline_box_clearance(&at, lo, hi),
            Some(i) => outline_shape_clearance(&at, &kept_clear(pack, *i).shape),
        })
        .fold(f64::INFINITY, f64::min)
}

/// the `i`th of what the corpus's legs keep clear of: the pack's obstacles,
/// then its terrain, which no leg crosses
fn kept_clear(pack: &GamePack, i: usize) -> &tempo_core::field::Obstacle {
    pack.obstacles
        .get(i)
        .unwrap_or_else(|| &pack.terrain[i - pack.obstacles.len()].obstacle)
}

/// the obstacles, terrain and walls `outline` at `pose` does not touch
fn clear_of(pack: &GamePack, outline: &[Point2d], pose: Pose2d) -> Vec<Option<usize>> {
    std::iter::once(None)
        .chain((0..pack.obstacles.len() + pack.terrain.len()).map(Some))
        .filter(|which| clearance(pack, outline, pose, &[*which]) >= 0.0)
        .collect()
}

fn run_route(toml: &str, json: &str, red: bool, drive: Drive) -> Run {
    let Drive {
        mode,
        pace,
        fixed_rate,
        shove,
        outline,
        lag_s,
    } = drive;
    let cpu_at_entry = cpu_less_waits_ns();
    let pack = Arc::new(parse_game_pack(toml).expect("pack parses"));
    let geometry = Arc::clone(&pack);
    let (mut config, start_pose, segments) = route_from_json(json).expect("route parses");
    config.planning_mode = mode;
    config.follower_latency_s = lag_s;
    let tolerance = config.default_translation_tolerance_m;
    let alliance = if red { Alliance::Red } else { Alliance::Blue };
    let building = Instant::now();
    let mut runtime = AutoRuntime::new(pack, config, start_pose, segments, alliance);
    let build_ns = building.elapsed().as_nanos() as u64;
    // a host calls the warm-up every disabled loop, and a robot runtime
    // warms once the worker negotiating its junctions has landed them
    let warming = Instant::now();
    let cold = std::env::var("TEMPO_LEG_COLD").is_ok();
    while !cold
        && !runtime.warm()
        && mode == PlanningMode::Robot
        && tempo_core::worker_pool::outstanding() > 0
        && warming.elapsed() < Duration::from_secs(60)
    {
        std::thread::sleep(Duration::from_micros(200));
    }
    if cold {
        // no warm-up ran: the first leg plans as the auto starts
    } else if pace {
        // a warmed auto waits disabled before it starts
        let_background_run(Duration::from_secs(60));
    } else {
        // the warm-up runs while the robot is disabled, so its first plan
        // has landed by the time the auto starts
        let waited = thread_cpu_ns();
        while !runtime.warm_landed() {
            std::thread::sleep(Duration::from_micros(200));
        }
        WAIT_CPU_NS.fetch_add(thread_cpu_ns().saturating_sub(waited), Ordering::Relaxed);
    }
    let start = runtime.runtime_start_pose();
    let mut sim = SimPhysics::new(
        start,
        SimPhysicsConfig {
            tick_s: 0.02,
            motor_lag_tau_s: lag_s,
            accel_limit_mps2: 0.0,
            odom_sigma_xy_m: 0.0,
            odom_sigma_theta_rad: 0.0,
            loop_jitter_sigma_s: 0.0,
            seed: 42,
        },
    );
    let mut run = Run {
        leg_starts_ns: Vec::new(),
        ticks_ns: Vec::new(),
        holds_ns: Vec::new(),
        before_start_cpu_ns: cpu_less_waits_ns().saturating_sub(cpu_at_entry),
        build_ns,
        hold_change: (0.0, 0.0),
        hold_loops: Vec::new(),
        coast: (0.0, f64::INFINITY),
        touches: 0,
        worst_period_ns: 0,
        digest: 0xcbf2_9ce4_8422_2325,
    };
    let mut held_since: Option<Instant> = None;
    // the hold under way: its loops, how far the robot has coasted, where it
    // stood last, what it stood clear of as the hold began and its least
    // clearance from those since
    type Held = (u32, f64, Pose2d, Vec<Option<usize>>, f64);
    let mut held: Option<Held> = None;
    let mut last_start: Option<Instant> = None;
    let mut last_field: Option<((f64, f64), bool)> = None;
    let mut coasted = false;
    // the driving ticks since a hold the robot coasted through, for five
    let mut after_coast: Option<u32> = None;
    let (mut reported, mut offset) = (start, (0.0, 0.0));
    let (mut driving_ticks, mut shoved) = (0usize, usize::MAX);
    let mut t = 0.0;
    while t <= 40.0 && !runtime.is_complete() {
        let (phase, leg) = (runtime.phase(), runtime.current_segment_index());
        let pose = Pose2d {
            x_m: reported.x_m + offset.0,
            y_m: reported.y_m + offset.1,
            theta_rad: reported.theta_rad,
        };
        let began = Instant::now();
        if let Some(previous) = last_start.replace(began) {
            run.worst_period_ns = run
                .worst_period_ns
                .max(began.duration_since(previous).as_nanos() as u64);
        }
        let command = loop {
            match runtime.tick(pose, t, AutoTickInputs::default()) {
                AutoTick::Command(command) => break command,
                AutoTick::NeedsFreshInputs => continue,
            }
        };
        match runtime.phase() {
            AutoPhase::PreBlocking | AutoPhase::PostBlocking => runtime.notify_blocking_done(t),
            AutoPhase::Driving => {
                if let Some(target) = runtime.current_segment_target() {
                    if (pose.x_m - target.x_m).hypot(pose.y_m - target.y_m) <= tolerance {
                        runtime.notify_segment_arrived_by_tolerance(t);
                    }
                }
            }
            _ => {}
        }
        runtime.drain_fired();
        let ns = began.elapsed().as_nanos() as u64;
        let now_leg = runtime.current_segment_index();
        run.ticks_ns.push(ns);
        if phase == AutoPhase::NotStarted
            || now_leg != leg
            || (phase != AutoPhase::Driving && runtime.phase() == AutoPhase::Driving)
        {
            run.leg_starts_ns.push(ns);
            driving_ticks = 0;
        }
        if runtime.phase() == AutoPhase::Driving {
            driving_ticks += 1;
        }
        for word in [
            command.vx_mps.to_bits(),
            command.vy_mps.to_bits(),
            command.omega_rad_ps.to_bits(),
            now_leg as u64,
        ] {
            fold(&mut run.digest, word);
        }
        if shove
            && runtime.phase() == AutoPhase::Driving
            && driving_ticks == 40
            && shoved != now_leg
        {
            shoved = now_leg;
            let across = reported.theta_rad + std::f64::consts::FRAC_PI_2;
            offset = (offset.0 + 0.4 * across.cos(), offset.1 + 0.4 * across.sin());
        }
        let holding = runtime.holding_for_plan();
        let (sin_h, cos_h) = pose.theta_rad.sin_cos();
        let field = (
            command.vx_mps * cos_h - command.vy_mps * sin_h,
            command.vx_mps * sin_h + command.vy_mps * cos_h,
        );
        if let Some((before, was_holding)) = last_field {
            let change = (field.0 - before.0).hypot(field.1 - before.1) / 0.02;
            if holding {
                run.hold_change.0 = run.hold_change.0.max(change);
                coasted |= field.0.hypot(field.1) > 0.0;
                after_coast = None;
            } else if was_holding && coasted {
                after_coast = Some(0);
            }
            if let Some(ticks) = after_coast.filter(|_| !holding) {
                run.hold_change.1 = run.hold_change.1.max(change);
                after_coast = (ticks + 1 < 5).then_some(ticks + 1);
            }
        }
        if !holding {
            coasted = false;
        }
        last_field = Some((field, holding));
        match (held_since, holding) {
            (None, true) => held_since = Some(began),
            (Some(since), false) => {
                run.holds_ns.push(since.elapsed().as_nanos() as u64);
                held_since = None;
            }
            _ => {}
        }
        held = match (held.take(), holding) {
            (None, true) => Some((
                1,
                0.0,
                pose,
                clear_of(&geometry, outline, pose),
                f64::INFINITY,
            )),
            (Some((loops, coasted, last, keeps, least)), true) => {
                let moved = (pose.x_m - last.x_m).hypot(pose.y_m - last.y_m);
                let least = if moved > 0.0 || pose.theta_rad != last.theta_rad {
                    least.min(clearance(&geometry, outline, pose, &keeps))
                } else {
                    least
                };
                Some((loops + 1, coasted + moved, pose, keeps, least))
            }
            (Some((loops, coasted, last, keeps, least)), false) => {
                // the hold's last held tick moved the robot to here
                let moved = (pose.x_m - last.x_m).hypot(pose.y_m - last.y_m);
                let least = if moved > 0.0 || pose.theta_rad != last.theta_rad {
                    least.min(clearance(&geometry, outline, pose, &keeps))
                } else {
                    least
                };
                run.coast.1 = run.coast.1.min(least);
                run.touches += usize::from(least < 0.0);
                run.hold_loops.push(loops);
                run.coast.0 = run.coast.0.max(coasted + moved);
                None
            }
            (None, false) => None,
        };
        if fixed_rate {
            let next = began + Duration::from_millis(20);
            let now = Instant::now();
            if next > now {
                std::thread::sleep(next - now);
            }
        } else if pace || holding {
            let_background_run(Duration::from_nanos(20_000_000u64.saturating_sub(ns)));
        }
        let step = sim.step(command);
        reported = step.reported_pose;
        t = step.t_s;
    }
    fold(&mut run.digest, runtime.skipped_segments().len() as u64);
    // a run with no hold folds what a build without holds folds
    if runtime.plan_holds().0 > 0 {
        fold(&mut run.digest, u64::from(runtime.plan_holds().0));
    }
    run
}

/// the value at fraction `p` of `sorted`, in milliseconds
fn percentile_ms(sorted: &[u64], p: f64) -> f64 {
    if sorted.is_empty() {
        return f64::NAN;
    }
    sorted[((sorted.len() - 1) as f64 * p).round() as usize] as f64 / 1e6
}

/// the robot's outline in its own frame for `mode`: a polygon around the
/// point robot's 0.622 m circle, as the core draws one, or the 0.88 m square
fn outline(mode: Mode) -> Vec<Point2d> {
    if mode != Mode::Point {
        let half = 0.44;
        return vec![
            Point2d::new(-half, -half),
            Point2d::new(half, -half),
            Point2d::new(half, half),
            Point2d::new(-half, half),
        ];
    }
    let reach = 0.622 / (std::f64::consts::PI / 16.0).cos();
    (0..16)
        .map(|i| {
            let angle = std::f64::consts::TAU * i as f64 / 16.0;
            Point2d::new(reach * angle.cos(), reach * angle.sin())
        })
        .collect()
}

#[test]
#[ignore]
fn leg_start_ticks_over_the_corpus() {
    let var = |name: &str| std::env::var(name).ok();
    let routes: usize = var("TEMPO_LEG_ROUTES")
        .and_then(|v| v.parse().ok())
        .unwrap_or(120);
    let planning = if var("TEMPO_LEG_REPLAY").is_some() {
        PlanningMode::Replay
    } else {
        PlanningMode::Robot
    };
    let (pace, fixed_rate) = (
        var("TEMPO_LEG_PACE").is_some(),
        var("TEMPO_LEG_LOOP").is_some(),
    );
    let shove = var("TEMPO_LEG_SHOVE").is_some();
    let lag_s: f64 = var("TEMPO_LEG_LAG")
        .and_then(|v| v.parse().ok())
        .unwrap_or(0.0);
    let smooth = var("TEMPO_LEG_SMOOTH").is_some();
    let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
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
        "{:<8} {:<9} {:>5} {:>8} {:>8} {:>8} | {:>8} {:>8} | {:>5} {:>5} | {:>9} {:>9} {:>9} | {:>5} {:>5} {:>5} {:>8} {:>8} | {:>6} {:>6} | {:>6} {:>6} {:>5} | {:>7}  digest",
        "pack",
        "mode",
        "legs",
        "max ms",
        "p99 ms",
        "p50 ms",
        "tick max",
        "tick p99",
        ">2ms",
        ">20ms",
        "total ms",
        "cpu ms",
        "cpu pre",
        "holds",
        "loops",
        "p50",
        "hold max",
        "new max",
        "into",
        "out of",
        "coast",
        "clear",
        "touch",
        "period"
    );
    for (name, tomls) in &packs {
        if var("TEMPO_LEG_PACK").is_some_and(|p| p != *name) {
            continue;
        }
        for mode in [Mode::Point, Mode::Held, Mode::Rotating, Mode::Travel] {
            let mode_name = format!("{mode:?}").to_lowercase();
            if var("TEMPO_LEG_MODE").is_some_and(|m| m != mode_name) {
                continue;
            }
            let (mut leg_starts, mut ticks, mut holds) = (Vec::new(), Vec::new(), Vec::new());
            let (mut before_start_cpu, mut build_max) = (0u64, 0u64);
            let mut hold_change = (0.0f64, 0.0f64);
            let mut hold_loops: Vec<u32> = Vec::new();
            let (mut coast, mut worst_period) = ((0.0f64, f64::INFINITY), 0u64);
            let mut touches = 0usize;
            let body = outline(mode);
            let drive = Drive {
                mode: planning,
                pace,
                fixed_rate,
                shove,
                outline: &body,
                lag_s,
            };
            let (mut over_2, mut over_20, mut total) = (0, 0, 0u64);
            let mut digest = 0xcbf2_9ce4_8422_2325u64;
            let (cpu_before, wait_before) = (process_cpu_ns(), WAIT_CPU_NS.load(Ordering::Relaxed));
            for i in 0..routes {
                let toml = &tomls[i % tomls.len()];
                let pack = parse_game_pack(toml).expect("pack parses");
                let red = i % 2 == 1;
                let seed =
                    0x1e65_7a27 ^ ((i as u64) << 8) ^ (mode as u64) ^ ((name.len() as u64) << 40);
                let run = run_route(
                    toml,
                    &route_json(&pack, mode, seed, red, smooth),
                    red,
                    drive,
                );
                before_start_cpu += run.before_start_cpu_ns;
                hold_change = (
                    hold_change.0.max(run.hold_change.0),
                    hold_change.1.max(run.hold_change.1),
                );
                build_max = build_max.max(run.build_ns);
                holds.extend(run.holds_ns);
                hold_loops.extend(run.hold_loops);
                coast = (coast.0.max(run.coast.0), coast.1.min(run.coast.1));
                touches += run.touches;
                worst_period = worst_period.max(run.worst_period_ns);
                over_2 += run.ticks_ns.iter().filter(|&&ns| ns > 2_000_000).count();
                over_20 += run.ticks_ns.iter().filter(|&&ns| ns > 20_000_000).count();
                total += run.ticks_ns.iter().sum::<u64>();
                leg_starts.extend(run.leg_starts_ns);
                ticks.extend(run.ticks_ns);
                fold(&mut digest, run.digest);
                let_background_run(Duration::from_secs(60));
            }
            let waited = WAIT_CPU_NS.load(Ordering::Relaxed) - wait_before;
            let cpu = (process_cpu_ns() - cpu_before).saturating_sub(waited);
            leg_starts.sort_unstable();
            ticks.sort_unstable();
            if !ticks.is_empty() {
                println!(
                    "TICKS {name} {mode_name} n={} mean_us={:.1} p50_us={:.1} p90_us={:.1}",
                    ticks.len(),
                    ticks.iter().sum::<u64>() as f64 / ticks.len() as f64 / 1e3,
                    percentile_ms(&ticks, 0.5) * 1e3,
                    percentile_ms(&ticks, 0.9) * 1e3,
                );
            }
            holds.sort_unstable();
            hold_loops.sort_unstable();
            let loops_at = |p: f64| {
                if hold_loops.is_empty() {
                    0
                } else {
                    hold_loops[((hold_loops.len() - 1) as f64 * p).round() as usize]
                }
            };
            println!(
                "{:<8} {:<9} {:>5} {:>8.3} {:>8.3} {:>8.3} | {:>8.3} {:>8.3} | {:>5} {:>5} | {:>9.1} {:>9.0} {:>9.0} | {:>5} {:>5} {:>5} {:>8.1} {:>8.3} | {:>6.2} {:>6.2} | {:>6.3} {:>6.3} {:>5} | {:>7.1}  {:016x}",
                name,
                mode_name,
                leg_starts.len(),
                percentile_ms(&leg_starts, 1.0),
                percentile_ms(&leg_starts, 0.99),
                percentile_ms(&leg_starts, 0.5),
                percentile_ms(&ticks, 1.0),
                percentile_ms(&ticks, 0.99),
                over_2,
                over_20,
                total as f64 / 1e6,
                cpu as f64 / 1e6,
                before_start_cpu as f64 / 1e6,
                holds.len(),
                loops_at(1.0),
                loops_at(0.5),
                if holds.is_empty() { 0.0 } else { percentile_ms(&holds, 1.0) },
                build_max as f64 / 1e6,
                hold_change.0,
                hold_change.1,
                coast.0,
                if coast.1.is_finite() { coast.1 } else { 0.0 },
                touches,
                worst_period as f64 / 1e6,
                digest
            );
        }
    }
    println!(
        "planning workers: {}, most running at once: {}",
        tempo_core::worker_pool::workers(),
        tempo_core::worker_pool::most_running()
    );
}
