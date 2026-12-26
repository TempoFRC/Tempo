//! Reads routes from a JSON file and writes how Tempo plans and drives each,
//! for comparison with an offline optimizer's times on the same routes.
//! `cargo run --release -p tempo-core --example gap_bench -- cases.json out.json`
#![allow(clippy::disallowed_methods)]

use std::sync::Arc;
use std::time::Instant;

use serde_json::{json, Value};
use tempo_core::auto_runtime::{
    route_from_json, AutoPhase, AutoRuntime, AutoTick, AutoTickInputs, PlanningMode,
};
use tempo_core::field::{parse_game_pack, Alliance, GamePack, Pose2d};
use tempo_core::follower::ChassisSpeeds;

#[path = "../tests/support/swerve_plant.rs"]
mod swerve_plant;
use swerve_plant::SwervePlant;

const LOOP_S: f64 = 0.02;
const LAGS_S: (f64, f64) = (0.045, 0.030);

fn num(v: &Value) -> f64 {
    v.as_f64().expect("a number")
}

fn pack(posts: &Value) -> Arc<GamePack> {
    let mut text = String::from(
        "[meta]\nname = \"Gap\"\nyear = 2026\nschemaVersion = 1\n[field]\nlengthM = 17.0\nwidthM = 9.0\norigin = \"alwaysBlue\"\n",
    );
    for (i, p) in posts.as_array().into_iter().flatten().enumerate() {
        text += &format!(
            "[[field.obstacles]]\nid = \"post{i}\"\ntype = \"rectangle\"\nminM = [{:.6}, {:.6}]\nmaxM = [{:.6}, {:.6}]\n",
            num(&p[0]), num(&p[1]), num(&p[2]), num(&p[3])
        );
    }
    text += "[mirroring.alliance]\nstrategy = \"centerRotate\"\nfieldCenterM = [8.5, 4.5]\n[mirroring.naming]\nallianceSwaps = []\n";
    Arc::new(parse_game_pack(&text).unwrap())
}

fn route(case: &Value, lags: (f64, f64)) -> Value {
    let targets = case["targets"].as_array().unwrap();
    let limits = &case["limits"];
    let turning = case["turning"].as_bool().unwrap();
    let segments: Vec<Value> = targets
        .iter()
        .enumerate()
        .map(|(i, t)| {
            let from = if i == 0 {
                &case["start"][2]
            } else {
                &targets[i - 1][2]
            };
            let mut leg = json!({
                "target": [t[0], t[1]],
                "constraints": [limits["v"], limits["a"], limits["ac"], 0.0, 0.0, 0.0],
                "rotation": {"startHeadingRad": if turning { from } else { &case["start"][2] },
                    "faceTravel": false,
                    "keyframes": if turning { json!([[1.0, t[2], null]]) } else { json!([]) }},
                "runBefore": [], "runDuring": [], "runAfter": [], "triggers": [],
                "hasUntil": false, "followBase": "TRAJECTORY", "followScalar": 0.0,
                "curveStyle": "SMOOTH"
            });
            if i > 0 {
                leg["junction"] = json!({"type": "smooth", "fraction": 1.0});
            }
            leg
        })
        .collect();
    let base: Value = serde_json::from_str(include_str!(
        "../../../tests/fixtures/sequencing/aim.route.json"
    ))
    .unwrap();
    let mut config = base["config"].clone();
    config["followerLatencyS"] = json!(lags.0);
    config["followerSteeringLatencyS"] = json!(lags.1);
    config["gains"] = json!([8.0, 0.0, 0.0, 6.0, 0.0, 0.0]);
    config["preplanAhead"] = json!(20);
    // the preferred gap past the robot's radius; Choreo keeps none
    config["obstacleMarginM"] =
        json!(std::env::var("GAP_M").map_or(0.0, |gap| gap.parse().unwrap()));
    config["maxAngularVelocityRadS"] = limits["omega"].clone();
    config["outputAngularAccelerationRadS2"] = limits["alpha"].clone();
    config["moduleSpeed"] = json!([limits["module_speed"], limits["module_radius"]]);
    config["commandCeilings"] = json!([
        limits["module_speed"],
        limits["grip"],
        limits["grip"],
        limits["omega"],
        limits["alpha"]
    ]);
    json!({
        "schema": "tempo.sequencing-route/v1", "originAlliance": "BLUE",
        "startPose": case["start"], "config": config, "segments": segments,
    })
}

fn build(pack: Arc<GamePack>, route: &str) -> AutoRuntime {
    let (mut config, start, segments) = route_from_json(route).expect("route parses");
    config.planning_mode = PlanningMode::Replay;
    AutoRuntime::new(pack, config, start, segments, Alliance::Blue)
}

fn command(rt: &mut AutoRuntime, pose: Pose2d, t: f64) -> ChassisSpeeds {
    loop {
        if let AutoTick::Command(c) = rt.tick(pose, t, AutoTickInputs::default()) {
            return c;
        }
    }
}

fn tolerance_events(rt: &mut AutoRuntime, pose: Pose2d, t: f64) {
    if rt.phase() == AutoPhase::Driving {
        if let Some(target) = rt.current_segment_target() {
            if (pose.x_m - target.x_m).hypot(pose.y_m - target.y_m) <= 0.05 {
                rt.notify_segment_arrived_by_tolerance(t);
            }
        }
    } else if matches!(rt.phase(), AutoPhase::PreBlocking | AutoPhase::PostBlocking) {
        rt.notify_blocking_done(t);
    }
}

/// Every leg's plan, sampled: `[t, x, y, vx, vy, ax, ay, heading, leg]`.
fn planned(rt: &mut AutoRuntime, legs: usize) -> (f64, Vec<[f64; 9]>) {
    let pose = rt.runtime_start_pose();
    for k in 0..20 {
        command(rt, pose, k as f64 * 1e-4);
    }
    let plans = rt.planned_trajectories();
    assert!(
        plans.len() == legs || plans.len() == 1,
        "{} plans",
        plans.len()
    );
    let (mut from, mut rows) = (0.0, Vec::new());
    for (leg, plan) in plans.iter().enumerate() {
        let span = plan.duration_s();
        let n = (span / 0.01).ceil() as usize;
        for k in 0..=n {
            let t = span * k as f64 / n as f64;
            let s = plan.sample(t);
            rows.push([
                from + t,
                s.position.x_m,
                s.position.y_m,
                s.velocity.dx_m,
                s.velocity.dy_m,
                s.acceleration.dx_m,
                s.acceleration.dy_m,
                plan.heading_at(t),
                leg as f64,
            ]);
        }
        from += span;
    }
    (from, rows)
}

fn drive(rt: &mut AutoRuntime, targets: &[Value], shove: &Value) -> Value {
    let mut pose = rt.runtime_start_pose();
    let mut plant = SwervePlant::new(pose, LAGS_S.0, LAGS_S.1);
    let mut closest = vec![f64::INFINITY; targets.len()];
    let mut hit = vec![0.0; targets.len()];
    let (mut t, mut from, mut cross) = (0.0, f64::INFINITY, 0.0f64);
    let mut rows = Vec::new();
    while t < 30.0 && !rt.is_complete() {
        let c = command(rt, pose, t);
        if let (AutoPhase::Driving, Some(s)) = (rt.phase(), rt.current_target_state(t)) {
            cross = cross.max((s.position.x_m - pose.x_m).hypot(s.position.y_m - pose.y_m));
        }
        tolerance_events(rt, pose, t);
        rows.push(json!([t, pose.x_m, pose.y_m, pose.theta_rad]));
        // the plant is stepped finely so a waypoint passed between loops counts
        for _ in 0..4 {
            pose = plant.step(c, LOOP_S / 4.0);
            if let Some(s) = shove.as_array() {
                // [start time, duration, vx, vy]
                from = num(&s[0]);
                if t >= from && t < from + num(&s[1]) {
                    pose.x_m += num(&s[2]) * LOOP_S / 4.0;
                    pose.y_m += num(&s[3]) * LOOP_S / 4.0;
                    plant.set_pose(pose);
                }
            }
            for (i, w) in targets.iter().enumerate() {
                if i <= rt.current_segment_index() + 1 {
                    let off = (pose.x_m - num(&w[0])).hypot(pose.y_m - num(&w[1]));
                    if off < closest[i] {
                        (closest[i], hit[i]) = (off, t);
                    }
                }
            }
        }
        t += LOOP_S;
    }
    json!({"time": t, "complete": rt.is_complete(), "miss": closest, "hit": hit, "shoved": if from.is_finite() { from } else { 1e9 }, "cross": cross,
           "replans": rt.replan_stats().0, "rows": rows})
}

/// The robot's radius (m), which its plans clear posts by.
const RADIUS_M: f64 = 0.46;

/// The least gap (m) between the robot at `(x, y)` and the posts.
fn gap(x: f64, y: f64, posts: &Value) -> f64 {
    posts
        .as_array()
        .into_iter()
        .flatten()
        .map(|p| {
            let dx = (num(&p[0]) - x).max(x - num(&p[2]));
            let dy = (num(&p[1]) - y).max(y - num(&p[3]));
            let out = if dx > 0.0 && dy > 0.0 {
                dx.hypot(dy)
            } else {
                dx.max(dy)
            };
            out - RADIUS_M
        })
        .fold(f64::INFINITY, f64::min)
}

fn measure(case: &Value, stock: bool, rows_too: bool) -> Value {
    let mut route = route(case, LAGS_S);
    route["config"]["fastestCurves"] = json!(!stock);
    let text = route.to_string();
    let targets = case["targets"].as_array().unwrap();
    let mut costs: Vec<f64> = (0..5)
        .map(|_| {
            let field = pack(&case["posts"]);
            let begin = Instant::now();
            let mut rt = build(field, &text);
            let start = rt.runtime_start_pose();
            command(&mut rt, start, 0.0);
            begin.elapsed().as_secs_f64() * 1e3
        })
        .collect();
    costs.sort_by(f64::total_cmp);
    let (time, rows) = planned(&mut build(pack(&case["posts"]), &text), targets.len());
    let clear = rows
        .iter()
        .map(|r| gap(r[1], r[2], &case["posts"]))
        .fold(f64::INFINITY, f64::min);
    let run = |shove: &Value| {
        let mut out = drive(&mut build(pack(&case["posts"]), &text), targets, shove);
        let driven = out["rows"].take();
        let least = driven
            .as_array()
            .unwrap()
            .iter()
            .map(|r| gap(num(&r[1]), num(&r[2]), &case["posts"]))
            .fold(f64::INFINITY, f64::min);
        out["clear"] = json!(least);
        (out, driven)
    };
    let (none, driven) = run(&Value::Null);
    // A shove is `[target, time before the robot passes it, duration, speed to
    // its left]`, so that two curves are shoved with the same time to recover.
    let shoves: Vec<Value> = case["shoves"]
        .as_array()
        .into_iter()
        .flatten()
        .map(|s| {
            let start = num(&none["hit"][num(&s[0]) as usize]) - num(&s[1]);
            let at = (start / LOOP_S).round() as usize;
            if start < 0.2 || at + 1 >= driven.as_array().unwrap().len() {
                return Value::Null;
            }
            let step = |i: usize| num(&driven[at + 1][i]) - num(&driven[at][i]);
            let (dx, dy) = (step(1), step(2));
            let share = num(&s[3]) / dx.hypot(dy);
            run(&json!([at as f64 * LOOP_S, s[2], -dy * share, dx * share])).0
        })
        .collect();
    json!({"time": time, "plan_ms": costs[2], "clear": clear, "none": none,
        "shoves": shoves,
        "rows": if rows_too { json!(rows) } else { Value::Null },
        "driven": if rows_too { driven } else { Value::Null }})
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let cases: Value = serde_json::from_str(&std::fs::read_to_string(&args[1]).unwrap()).unwrap();
    let cases = cases.as_array().unwrap();
    let rows = args.get(3).is_some_and(|arg| arg == "rows");
    let next = std::sync::atomic::AtomicUsize::new(0);
    let out = std::sync::Mutex::new(vec![Value::Null; cases.len()]);
    std::thread::scope(|scope| {
        for _ in 0..3 {
            scope.spawn(|| loop {
                let at = next.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
                let Some(case) = cases.get(at) else { break };
                let done = std::panic::catch_unwind(|| {
                    json!({"name": case["name"], "stock": measure(case, true, rows), "fast": measure(case, false, rows)})
                })
                .unwrap_or_else(|_| json!({"name": case["name"], "error": "panicked"}));
                out.lock().unwrap()[at] = done;
            });
        }
    });
    std::fs::write(
        &args[2],
        serde_json::to_string(&*out.lock().unwrap()).unwrap(),
    )
    .unwrap();
}
