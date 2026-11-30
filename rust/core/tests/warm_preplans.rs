//! A warmed auto's later legs are planned while the robot is disabled
//! (`AutoRuntime::warm`), and the look-ahead takes each of those plans only
//! where it is the plan the look-ahead would have made. Ten-leg autos on the
//! shipped pack, as `leg_plan_time.rs` makes them, run through `AutoRuntime`
//! with ideal simulated physics: in the replay planning mode every command
//! is the same to the bit with the warmed plans and without them, and with
//! them an auto the robot tracks makes no plan once it has started, in
//! either planning mode.

use std::alloc::{GlobalAlloc, Layout, System};
use std::sync::atomic::{AtomicIsize, Ordering};
use std::sync::Arc;
use std::time::{Duration, Instant};

use serde_json::{json, Value};
use tempo_core::auto_runtime::{
    route_from_json, AutoPhase, AutoRuntime, AutoTick, AutoTickInputs, PlanningMode,
};
use tempo_core::field::{parse_game_pack, Alliance, GamePack, Point2d};
use tempo_core::geometry::point_in_shape;
use tempo_core::pathfinding::plan_cache_for_pack;
use tempo_core::portable_math::PortableMath;
use tempo_core::sim_physics::{SimPhysics, SimPhysicsConfig};

/// the bytes every thread of this test binary holds allocated
static LIVE_BYTES: AtomicIsize = AtomicIsize::new(0);

/// the system allocator, counting what is held ([`LIVE_BYTES`])
struct Counting;

unsafe impl GlobalAlloc for Counting {
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        LIVE_BYTES.fetch_add(layout.size() as isize, Ordering::Relaxed);
        System.alloc(layout)
    }

    unsafe fn dealloc(&self, ptr: *mut u8, layout: Layout) {
        LIVE_BYTES.fetch_sub(layout.size() as isize, Ordering::Relaxed);
        System.dealloc(ptr, layout)
    }

    unsafe fn realloc(&self, ptr: *mut u8, layout: Layout, new_size: usize) -> *mut u8 {
        LIVE_BYTES.fetch_add(
            new_size as isize - layout.size() as isize,
            Ordering::Relaxed,
        );
        System.realloc(ptr, layout, new_size)
    }
}

#[global_allocator]
static ALLOCATOR: Counting = Counting;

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

/// a point 0.7 m inside the field bounds and outside every obstacle grown
/// by the robot's reach
fn pick_point(pack: &GamePack, seeded: &mut Seeded) -> Point2d {
    let (lo, hi) = pack.coordinate_bounds();
    loop {
        let p = Point2d::new(
            seeded.between(lo.x_m + 0.7, hi.x_m - 0.7),
            seeded.between(lo.y_m + 0.7, hi.y_m - 0.7),
        );
        let clear = (0..16).all(|k| {
            let angle = std::f64::consts::TAU * f64::from(k) / 16.0;
            let probe = Point2d::new(p.x_m + 0.7 * angle.cos_p(), p.y_m + 0.7 * angle.sin_p());
            pack.obstacles
                .iter()
                .chain(pack.terrain.iter().map(|t| &t.obstacle))
                .all(|o| !point_in_shape(probe, &o.shape) && !point_in_shape(p, &o.shape))
        });
        if clear {
            return p;
        }
    }
}

/// a ten-leg auto: legs of 1 to 7 m, holding, facing travel or turning to
/// a new heading, one junction in three passed through at speed
fn auto_json(pack: &GamePack, seed: u64, red: bool) -> String {
    let mut seeded = Seeded(seed);
    let start = pick_point(pack, &mut seeded);
    let first_heading = seeded.between(-3.1, 3.1);
    let mut heading = first_heading;
    let mut from = start;
    let segments: Vec<Value> = (0..10)
        .map(|leg| {
            let target = loop {
                let p = pick_point(pack, &mut seeded);
                if (1.0..=7.0).contains(&(p.x_m - from.x_m).hypot_p(p.y_m - from.y_m)) {
                    break p;
                }
            };
            let kind = seeded.next();
            let rotation = if kind < 0.4 {
                json!({"startHeadingRad": heading, "faceTravel": false, "keyframes": []})
            } else if kind < 0.7 {
                let rotation =
                    json!({"startHeadingRad": heading, "faceTravel": true, "keyframes": []});
                heading = (target.y_m - from.y_m).atan2_p(target.x_m - from.x_m);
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
                segment["junction"] = json!({"type": "smooth", "fraction": 1.0});
            }
            segment
        })
        .collect();
    let half = 0.44;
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
            "maxAngularVelocityRadS": 0.0,
            "followerLatencyS": 0.0,
            "footprint": [[-half, -half], [half, -half], [half, half], [-half, half]],
            "footprintPlainCircle": false,
        },
        "avoidZoneMask": "0",
        "segments": segments,
        "runtimeAlliance": if red { "RED" } else { "BLUE" },
    })
    .to_string()
}

/// every command of a run, bit for bit, and the plans made after its first
/// tick, on any thread
struct Run {
    commands: Vec<[u64; 3]>,
    plans_after_start: usize,
    legs: usize,
}

/// wait until the planning workers have finished every job asked of them
/// and no run of one, a lost duplicate included, is still making a plan
fn let_workers_finish() {
    let deadline = Instant::now() + Duration::from_secs(120);
    while tempo_core::worker_pool::outstanding() + tempo_core::worker_pool::running() > 0
        && Instant::now() < deadline
    {
        std::thread::sleep(Duration::from_micros(200));
    }
}

/// `json` warmed until the warm-up's plans have landed, then driven to its
/// end, on a pack and plan cache of its own; without `preplan` the warm-up
/// plans no later leg ahead, as one with no pre-planning warms
fn run(toml: &str, json: &str, red: bool, mode: PlanningMode, preplan: bool) -> Run {
    let pack = Arc::new(parse_game_pack(toml).expect("pack parses"));
    let cache = plan_cache_for_pack(&pack);
    let (mut config, start_pose, segments) = route_from_json(json).expect("route parses");
    config.planning_mode = mode;
    let tolerance = config.default_translation_tolerance_m;
    let legs = segments.len();
    let alliance = if red { Alliance::Red } else { Alliance::Blue };
    let mut runtime = AutoRuntime::new(pack, config, start_pose, segments, alliance);
    let deadline = Instant::now() + Duration::from_secs(120);
    let warm = |runtime: &mut AutoRuntime| {
        if preplan {
            runtime.warm()
        } else {
            runtime.warm_without_later_legs()
        }
    };
    while !warm(&mut runtime) {
        assert!(Instant::now() < deadline, "the warm-up runs");
        std::thread::sleep(Duration::from_millis(1));
    }
    loop {
        let (landed, asked) = runtime.warm_progress();
        assert!(asked >= 1, "the warm-up asks for plans");
        if landed == asked {
            break;
        }
        assert!(Instant::now() < deadline, "the warm-up's plans land");
        std::thread::sleep(Duration::from_millis(1));
    }
    let_workers_finish();
    cache.time_plans(true);
    let start = runtime.runtime_start_pose();
    let mut sim = SimPhysics::new(
        start,
        SimPhysicsConfig {
            tick_s: 0.02,
            motor_lag_tau_s: 0.0,
            accel_limit_mps2: 0.0,
            odom_sigma_xy_m: 0.0,
            odom_sigma_theta_rad: 0.0,
            loop_jitter_sigma_s: 0.0,
            seed: 42,
        },
    );
    let mut commands = Vec::new();
    let mut reported = start;
    let mut t = 0.0;
    while t <= 60.0 && !runtime.is_complete() {
        let command = loop {
            match runtime.tick(reported, t, AutoTickInputs::default()) {
                AutoTick::Command(command) => break command,
                AutoTick::NeedsFreshInputs => continue,
            }
        };
        match runtime.phase() {
            AutoPhase::PreBlocking | AutoPhase::PostBlocking => runtime.notify_blocking_done(t),
            AutoPhase::Driving => {
                if let Some(target) = runtime.current_segment_target() {
                    if (reported.x_m - target.x_m).hypot_p(reported.y_m - target.y_m) <= tolerance {
                        runtime.notify_segment_arrived_by_tolerance(t);
                    }
                }
            }
            _ => {}
        }
        runtime.drain_fired();
        if mode == PlanningMode::Robot {
            // the workers get what a 20 ms loop leaves them
            let_workers_finish();
        }
        commands.push([
            command.vx_mps.to_bits(),
            command.vy_mps.to_bits(),
            command.omega_rad_ps.to_bits(),
        ]);
        let step = sim.step(command);
        reported = step.reported_pose;
        t = step.t_s;
    }
    assert!(runtime.is_complete(), "the auto ends");
    assert!(runtime.skipped_segments().is_empty(), "every leg drives");
    assert_eq!(runtime.plan_holds().0, 0, "no leg start holds");
    let_workers_finish();
    let plans_after_start = cache.take_plan_records().len();
    Run {
        commands,
        plans_after_start,
        legs,
    }
}

#[test]
fn a_warmed_auto_drives_its_legs_as_authored_without_planning_them_again() {
    let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    let toml = std::fs::read_to_string(root.join("assets/fields/rebuilt-2026.toml")).expect("pack");
    let pack = parse_game_pack(&toml).expect("pack parses");
    for i in 0..4u64 {
        let red = i % 2 == 1;
        let json = auto_json(&pack, 0x5eed_0a17 ^ (i << 8), red);
        let warmed = run(&toml, &json, red, PlanningMode::Replay, true);
        let cold = run(&toml, &json, red, PlanningMode::Replay, false);
        assert_eq!(
            warmed.commands, cold.commands,
            "auto {i}: the same commands"
        );
        assert_eq!(
            warmed.plans_after_start, 0,
            "auto {i}: no plan once started"
        );
        assert!(
            cold.plans_after_start >= warmed.legs / 2,
            "auto {i}: the look-ahead plans the later legs without the warmed plans"
        );
        let robot = run(&toml, &json, red, PlanningMode::Robot, true);
        assert_eq!(
            robot.plans_after_start, 0,
            "auto {i}: no plan once a robot starts"
        );
    }
}

/// How much a ten-leg auto's warmed later-leg plans hold, on the shipped
/// pack: the bytes allocated after the warm-up's plans have landed, less the
/// bytes once they are released, per auto. An observation, not a threshold:
///
///     cargo test --release -p tempo-core --test warm_preplans -- --ignored --nocapture
#[test]
#[ignore]
fn warmed_plan_memory() {
    let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    let toml = std::fs::read_to_string(root.join("assets/fields/rebuilt-2026.toml")).expect("pack");
    let pack = Arc::new(parse_game_pack(&toml).expect("pack parses"));
    let mut held = Vec::new();
    for i in 0..20u64 {
        let red = i % 2 == 1;
        let json = auto_json(&pack, 0x5eed_0a17 ^ (i << 8), red);
        let (mut config, start_pose, segments) = route_from_json(&json).expect("route parses");
        config.planning_mode = PlanningMode::Robot;
        let alliance = if red { Alliance::Red } else { Alliance::Blue };
        let mut runtime =
            AutoRuntime::new(Arc::clone(&pack), config, start_pose, segments, alliance);
        let deadline = Instant::now() + Duration::from_secs(120);
        while !runtime.warm() {
            assert!(Instant::now() < deadline, "the warm-up runs");
            std::thread::sleep(Duration::from_millis(1));
        }
        let (landed, asked) = loop {
            let (landed, asked) = runtime.warm_progress();
            if landed == asked {
                break (landed, asked);
            }
            std::thread::sleep(Duration::from_millis(1));
        };
        let_workers_finish();
        // the plans retired off the thread drop on the reclaimer a moment later
        std::thread::sleep(Duration::from_millis(50));
        let before = LIVE_BYTES.load(Ordering::Relaxed);
        runtime.release_warm_preplans();
        std::thread::sleep(Duration::from_millis(50));
        let after = LIVE_BYTES.load(Ordering::Relaxed);
        held.push(((before - after) as f64 / 1024.0, asked - 1));
        assert_eq!(landed, asked);
    }
    held.sort_by(|a, b| a.0.total_cmp(&b.0));
    let per_plan: Vec<f64> = held.iter().map(|(kb, n)| kb / f64::from(*n)).collect();
    println!(
        "warmed later-leg plans per auto: p50 {:.1} KB, max {:.1} KB ({} plans at p50); per plan p50 {:.1} KB",
        held[held.len() / 2].0,
        held[held.len() - 1].0,
        held[held.len() / 2].1,
        {
            let mut p = per_plan.clone();
            p.sort_by(f64::total_cmp);
            p[p.len() / 2]
        }
    );
}
