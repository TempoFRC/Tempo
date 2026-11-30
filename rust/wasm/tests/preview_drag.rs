//! Routed previews over drags and edits: the editor moves one target of an
//! auto many times in a row, and every move plans the whole request again.
//!
//! `kept_work_previews_what_full_work_previews` makes random edit sequences
//! on the shipped pack and every test pack and checks, to the bit, that a
//! handle keeping its plans' work previews what a handle computing it in full
//! previews, with requests planned in bounded steps and some dropped part
//! way, and what a fresh handle previews. `TEMPO_DRAG_EDITS` and
//! `TEMPO_DRAG_SEEDS` lengthen it.
//!
//! `drag_latency` (ignored) times each move of a drag on the bench robot's
//! autos and ten-target autos and prints, per auto, the first plan, a repeat,
//! the median, 90th percentile and worst move, and a digest of every preview.
//! `TEMPO_DRAG_PACKS` names the packs (comma separated, repository paths),
//! `TEMPO_DRAG_ONLY` one auto, `TEMPO_DRAG_LOOPS` how many circles the drag
//! makes, and `TEMPO_DRAG_STILL` repeats the undragged request instead. With
//! `TEMPO_DRAG_DUMP=<path>` it writes every request it planned, in order and
//! with its pack, for a wasm-pack `nodejs` package to replay.

#![allow(clippy::disallowed_methods)]

use serde_json::{json, Value};
use std::time::Instant;
use wasm::{plan_preview_routed_with_waypoints_checked, PackHandle};

/// one target of an authored auto, in the blue frame
#[derive(Clone, Copy)]
pub struct Leg {
    pub x: f64,
    pub y: f64,
    /// fixed heading at the target, degrees
    pub heading_deg: Option<f64>,
    /// a point the robot faces at the target
    pub aim: Option<(f64, f64)>,
    /// `Arrival.through(f)` as `Some(f)`, `Arrival.STOP` as `Some(0)`, the
    /// Composer's default carry as `None`
    pub arrival: Option<f64>,
    pub straight: bool,
    /// a terrain id this leg crosses, with its allowance
    pub cross: Option<(&'static str, f64)>,
}

const fn leg(x: f64, y: f64) -> Leg {
    Leg {
        x,
        y,
        heading_deg: None,
        aim: None,
        arrival: None,
        straight: false,
        cross: None,
    }
}

impl Leg {
    const fn facing(mut self, deg: f64) -> Self {
        self.heading_deg = Some(deg);
        self
    }
    const fn aim(mut self, x: f64, y: f64) -> Self {
        self.aim = Some((x, y));
        self
    }
    const fn stop(mut self) -> Self {
        self.arrival = Some(0.0);
        self
    }
    const fn through(mut self, fraction: f64) -> Self {
        self.arrival = Some(fraction);
        self
    }
    const fn straight(mut self) -> Self {
        self.straight = true;
        self
    }
    const fn cross(mut self, id: &'static str, allowance_m: f64) -> Self {
        self.cross = Some((id, allowance_m));
        self
    }
}

/// an auto as the editor sends it: start pose, targets, the preset's
/// fractions of the robot limits, and optional angular limits
pub struct Auto {
    pub name: &'static str,
    pub start: (f64, f64, f64),
    pub legs: Vec<Leg>,
    /// `Speed` preset as fractions of max velocity, acceleration, centripetal
    pub preset: [f64; 3],
    pub angular: Option<(f64, f64)>,
    /// the target a drag moves, 0-based
    pub dragged: usize,
}

const FULL: [f64; 3] = [1.0, 1.0, 1.0];
const CAREFUL: [f64; 3] = [0.8, 0.5, 0.71];
const HALF: [f64; 3] = [0.5, 0.5, 0.5];
const HUB: (f64, f64) = (4.6265, 4.0346);
const ROBOT_HALF_M: f64 = 0.41275;

/// the robot the editor plans for by default: 4.5 m/s, 3 m/s^2, 8.1 m/s^2,
/// a 0.8255 m square
const LIMITS: [f64; 3] = [4.5, 3.0, 8.1];

impl Auto {
    /// the request `buildRoutedPlanRequest` makes for this auto, with target
    /// `dragged` moved by `(dx, dy)`
    pub fn request(&self, dx: f64, dy: f64) -> Value {
        let max_v = LIMITS[0] * self.preset[0];
        let count = self.legs.len();
        let mut keyframes = Vec::new();
        let targets: Vec<Value> = self
            .legs
            .iter()
            .enumerate()
            .map(|(i, leg)| {
                let (mut x, mut y) = (leg.x, leg.y);
                if i == self.dragged {
                    x += dx;
                    y += dy;
                }
                let mut target = json!({"x": x, "y": y});
                let cap = match leg.arrival {
                    Some(f) if f < 1.0 => Some(f.max(0.0) * max_v),
                    Some(_) => None,
                    None if i + 1 < count => Some(0.7 * max_v),
                    None => None,
                };
                if let Some(cap) = cap.filter(|_| i + 1 < count || leg.arrival == Some(0.0)) {
                    target["speed_cap_mps"] = json!(cap);
                }
                if leg.straight {
                    target["straight"] = json!(true);
                }
                if let Some((id, allowance)) = leg.cross {
                    target["cross"] = json!([{"id": id, "allowance_m": allowance}]);
                }
                if let Some(deg) = leg.heading_deg {
                    keyframes.push(json!({"seg": i + 1, "at": 1.0, "angle": deg.to_radians()}));
                }
                if let Some((ax, ay)) = leg.aim {
                    keyframes.push(json!({"seg": i + 1, "at": 1.0, "aim": [ax, ay]}));
                }
                target
            })
            .collect();
        let mut request = json!({
            "alliance": 0,
            "start": {"x": self.start.0, "y": self.start.1, "heading": self.start.2.to_radians()},
            "targets": targets,
            "constraints": {
                "max_velocity_mps": max_v,
                "max_acceleration_mps2": LIMITS[1] * self.preset[1],
                "max_centripetal_mps2": LIMITS[2] * self.preset[2],
                "start_velocity_mps": 0.0,
                "end_velocity_mps": 0.0
            },
            "drivetrain": 0,
            "track_m": 0.0,
            "samples": 240,
            "footprint": {"vertices": [
                [ROBOT_HALF_M, ROBOT_HALF_M], [-ROBOT_HALF_M, ROBOT_HALF_M],
                [-ROBOT_HALF_M, -ROBOT_HALF_M], [ROBOT_HALF_M, -ROBOT_HALF_M]
            ]}
        });
        if !keyframes.is_empty() {
            request["keyframes"] = json!(keyframes);
        }
        if let Some((velocity, acceleration)) = self.angular {
            request["max_angular_velocity_rad_s"] = json!(velocity);
            request["max_angular_acceleration_rad_s2"] = json!(acceleration);
        }
        request
    }
}

/// the bench robot's autos (`BenchAutos`) and ten-target autos, on the
/// shipped pack
// 3.14 m is a field coordinate, not an approximation of pi
#[allow(clippy::approx_constant)]
pub fn shipped_autos() -> Vec<Auto> {
    vec![
        Auto {
            name: "Spin Circuit",
            start: (2.4, 2.2, 0.0),
            legs: vec![
                leg(3.3, 2.6).facing(150.0).stop(),
                leg(3.2, 5.5).facing(-60.0).stop(),
                leg(2.2, 6.9).facing(120.0).stop(),
                leg(1.9, 4.9).facing(-150.0).stop(),
                leg(2.0, 3.0).facing(45.0).stop(),
                leg(3.0, 4.03).facing(180.0).stop(),
                leg(2.6, 1.6).facing(0.0).stop(),
            ],
            preset: CAREFUL,
            angular: None,
            dragged: 3,
        },
        Auto {
            name: "Corridor Spin",
            start: (2.6, 2.0, 0.0),
            legs: vec![
                leg(3.4, 0.68).facing(90.0).stop(),
                leg(6.0, 0.68).through(0.5),
                leg(6.8, 3.2).facing(-90.0).stop(),
                leg(6.4, 7.38).facing(0.0).stop(),
                leg(3.6, 7.38).through(0.5),
                leg(2.7, 5.2).facing(180.0).stop(),
            ],
            preset: CAREFUL,
            angular: None,
            dragged: 2,
        },
        Auto {
            name: "Midline Arc",
            start: (4.41, 7.44, 0.0),
            legs: vec![
                leg(6.04, 7.44).through(0.5),
                leg(7.59, 6.45).facing(80.0).through(0.5),
                leg(7.97, 4.53).facing(90.0).through(0.5),
                leg(6.6, 4.65).facing(-80.0).through(0.5),
                leg(6.12, 7.39).facing(0.0).through(0.5),
                leg(3.14, 7.2).through(0.5),
                leg(2.59, 5.08).facing(-30.0).stop(),
            ],
            preset: FULL,
            angular: None,
            dragged: 3,
        },
        Auto {
            name: "Full Sweep",
            start: (4.39, 7.38, 0.0),
            legs: vec![
                leg(8.33, 7.38).through(0.6),
                leg(8.33, 0.99).stop(),
                leg(5.9, 0.7).through(0.6),
                leg(3.2, 0.7).through(0.6),
                leg(2.6, 2.6).facing(30.0).stop(),
            ],
            preset: FULL,
            angular: None,
            dragged: 2,
        },
        Auto {
            name: "Aim Triangle",
            start: (3.58, 4.03, 0.0),
            legs: vec![
                leg(2.65, 4.55).aim(HUB.0, HUB.1).through(0.3),
                leg(2.65, 3.55).aim(HUB.0, HUB.1).through(0.3),
                leg(3.35, 4.03).aim(HUB.0, HUB.1).stop(),
            ],
            preset: HALF,
            angular: None,
            dragged: 1,
        },
        Auto {
            name: "Smooth Weave",
            start: (1.75, 4.03, 0.0),
            legs: vec![
                leg(2.6, 5.8).through(0.6),
                leg(3.4, 4.6).through(0.6),
                leg(3.3, 2.3).through(0.6),
                leg(2.2, 1.5).stop(),
            ],
            preset: CAREFUL,
            angular: None,
            dragged: 1,
        },
        Auto {
            name: "Bump Cross",
            start: (1.75, 4.03, 0.0),
            legs: vec![
                leg(3.3, 5.55).through(0.8),
                leg(5.6, 5.55).cross("bumpLeft", 2.0),
                leg(8.27, 4.03),
            ],
            preset: FULL,
            angular: None,
            dragged: 0,
        },
        Auto {
            name: "Ten Stops",
            start: (2.0, 1.2, 0.0),
            legs: vec![
                leg(3.4, 0.9).facing(90.0).stop(),
                leg(6.3, 1.4).facing(0.0).stop(),
                leg(7.6, 2.9).facing(-90.0).stop(),
                leg(6.2, 3.0).facing(180.0).stop(),
                leg(6.1, 5.1).facing(90.0).stop(),
                leg(7.8, 6.6).facing(0.0).stop(),
                leg(6.2, 7.4).facing(150.0).stop(),
                leg(3.4, 7.3).facing(180.0).stop(),
                leg(2.2, 6.0).facing(-90.0).stop(),
                leg(2.6, 2.4).facing(30.0).stop(),
            ],
            preset: CAREFUL,
            angular: None,
            dragged: 4,
        },
        Auto {
            name: "Ten Turns",
            start: (2.0, 1.2, 0.0),
            legs: vec![
                leg(3.4, 0.9).facing(20.0).through(0.5),
                leg(6.3, 1.4).facing(40.0).through(0.5),
                leg(7.6, 2.9).facing(60.0).through(0.5),
                leg(6.2, 3.0).facing(80.0).through(0.5),
                leg(6.1, 5.1).facing(100.0).through(0.5),
                leg(7.8, 6.6).facing(120.0).through(0.5),
                leg(6.2, 7.4).facing(140.0).through(0.5),
                leg(3.4, 7.3).facing(160.0).through(0.5),
                leg(2.2, 6.0).facing(180.0).through(0.5),
                leg(2.6, 2.4).facing(200.0).stop(),
            ],
            preset: FULL,
            angular: Some((6.0, 12.0)),
            dragged: 4,
        },
        Auto {
            name: "Ten Flow",
            start: (2.0, 1.2, 0.0),
            legs: vec![
                leg(3.4, 0.9),
                leg(6.3, 1.4),
                leg(7.6, 2.9).through(0.5),
                leg(6.2, 3.0).facing(90.0).stop(),
                leg(6.1, 5.1),
                leg(7.8, 6.6),
                leg(6.2, 7.4).facing(180.0).stop(),
                leg(3.4, 7.3).straight(),
                leg(2.2, 6.0),
                leg(2.6, 2.4).facing(0.0).stop(),
            ],
            preset: FULL,
            angular: None,
            dragged: 4,
        },
        Auto {
            name: "Ten Aims",
            start: (2.0, 1.2, 0.0),
            legs: vec![
                leg(3.4, 0.9).facing(90.0).stop(),
                leg(6.3, 1.4).aim(HUB.0, HUB.1).through(0.5),
                leg(7.6, 2.9).facing(0.0).stop(),
                leg(6.2, 3.0).aim(HUB.0, HUB.1).stop(),
                leg(6.1, 5.1).facing(90.0).stop(),
                leg(7.8, 6.6).facing(0.0).stop(),
                leg(6.2, 7.4).aim(HUB.0, HUB.1).through(0.5),
                leg(3.4, 7.3).facing(180.0).stop(),
                leg(2.2, 6.0).aim(HUB.0, HUB.1).stop(),
                leg(2.6, 2.4).facing(30.0).stop(),
            ],
            preset: CAREFUL,
            angular: Some((6.0, 12.0)),
            dragged: 4,
        },
    ]
}

fn repo_file(path: &str) -> String {
    let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    std::fs::read_to_string(root.join(path)).unwrap_or_else(|e| panic!("read {path}: {e}"))
}

/// the drag every auto gets: 24 moves around a circle of 12 cm radius
/// through the target's authored position, as a pointer drag reports them,
/// and for each further loop a circle 4 mm larger; no two moves put the
/// target in the same place
pub fn drag_offsets(loops: usize) -> Vec<(f64, f64)> {
    let still = std::env::var_os("TEMPO_DRAG_STILL").is_some();
    (0..loops)
        .flat_map(|round| {
            let radius = 0.12 + 0.004 * round as f64;
            (1..=24).map(move |step| {
                let angle = std::f64::consts::TAU * f64::from(step) / 25.0;
                (radius * (angle.cos() - 1.0), radius * angle.sin())
            })
        })
        .map(|offset| if still { (0.0, 0.0) } else { offset })
        .collect()
}

fn plan(handle: &PackHandle, request: &str) -> Option<Vec<f64>> {
    plan_preview_routed_with_waypoints_checked(handle, request)
        .ok()
        .map(|mut plan| {
            let mut out = plan.take_samples();
            out.extend(plan.take_waypoint_times());
            out
        })
}

/// FNV-1a over the bits of every plan, `None` folded in as a marker
fn digest(hash: &mut u64, plan: &Option<Vec<f64>>) {
    let mut fold = |word: u64| {
        for byte in word.to_le_bytes() {
            *hash ^= u64::from(byte);
            *hash = hash.wrapping_mul(0x100_0000_01b3);
        }
    };
    match plan {
        None => fold(u64::MAX),
        Some(values) => {
            fold(values.len() as u64);
            values.iter().for_each(|v| fold(v.to_bits()));
        }
    }
}

/// the packs a drag runs on: the shipped pack and the test packs
pub const PACKS: [&str; 5] = [
    "assets/fields/rebuilt-2026.toml",
    "tests/fixtures/planning/fields/rebuilt2026Field.toml",
    "tests/fixtures/planning/fields/rebuilt2026Sim.toml",
    "tests/fixtures/planning/fields/rebuilt2026Legacy.toml",
    "tests/fixtures/planning/fields/rebuilt2026Derived.toml",
];

#[test]
#[ignore]
fn drag_latency() {
    let packs: Vec<String> = match std::env::var("TEMPO_DRAG_PACKS") {
        Ok(list) => list.split(',').map(str::to_owned).collect(),
        Err(_) => vec![PACKS[0].to_owned()],
    };
    let mut dump = Vec::new();
    for pack_path in packs {
        let pack = repo_file(&pack_path);
        let radius = (ROBOT_HALF_M * ROBOT_HALF_M * 2.0).sqrt();
        let handle = PackHandle::new(&pack, radius).unwrap_or_else(|_| panic!("pack"));
        println!("{pack_path}");
        println!(
            "auto, first ms, repeat ms, drag median ms, drag p90 ms, drag max ms, failed, digest"
        );
        let only = std::env::var("TEMPO_DRAG_ONLY").ok();
        let loops: usize = std::env::var("TEMPO_DRAG_LOOPS")
            .ok()
            .and_then(|n| n.parse().ok())
            .unwrap_or(1);
        for auto in shipped_autos() {
            if only.as_deref().is_some_and(|name| name != auto.name) {
                continue;
            }
            let first_request = auto.request(0.0, 0.0).to_string();
            let started = Instant::now();
            let planned = plan(&handle, &first_request);
            let first = started.elapsed().as_secs_f64() * 1e3;
            let mut failed = usize::from(planned.is_none());
            let mut hash = 0xcbf2_9ce4_8422_2325u64;
            digest(&mut hash, &planned);
            let started = Instant::now();
            let planned = plan(&handle, &first_request);
            digest(&mut hash, &planned);
            let repeat = started.elapsed().as_secs_f64() * 1e3;
            dump.push(json!({"pack": pack_path, "auto": auto.name, "request": first_request}));
            dump.push(json!({"pack": pack_path, "auto": auto.name, "request": first_request}));
            let mut times = Vec::new();
            for (dx, dy) in drag_offsets(loops) {
                let request = auto.request(dx, dy).to_string();
                let started = Instant::now();
                let planned = plan(&handle, &request);
                failed += usize::from(planned.is_none());
                digest(&mut hash, &planned);
                times.push(started.elapsed().as_secs_f64() * 1e3);
                dump.push(json!({"pack": pack_path, "auto": auto.name, "request": request}));
            }
            let mut sorted = times.clone();
            sorted.sort_by(f64::total_cmp);
            println!(
                "{}, {:.3}, {:.3}, {:.3}, {:.3}, {:.3}, {failed}, {hash:016x}",
                auto.name,
                first,
                repeat,
                sorted[sorted.len() / 2],
                sorted[sorted.len() * 9 / 10],
                sorted[sorted.len() - 1]
            );
        }
    }
    if let Ok(path) = std::env::var("TEMPO_DRAG_DUMP") {
        let radius = (ROBOT_HALF_M * ROBOT_HALF_M * 2.0).sqrt();
        let out = json!({"robot_radius_m": radius, "plans": dump});
        std::fs::write(path, out.to_string()).expect("write the drag dump");
    }
}

/// A seeded xorshift generator: the same seed edits the same way on every
/// machine.
struct Rng(u64);

impl Rng {
    fn next(&mut self) -> u64 {
        let mut x = self.0;
        x ^= x << 13;
        x ^= x >> 7;
        x ^= x << 17;
        self.0 = x;
        x
    }

    /// a whole number below `n`
    fn below(&mut self, n: usize) -> usize {
        (self.next() % n.max(1) as u64) as usize
    }

    /// a number in `[lo, hi)`
    fn within(&mut self, lo: f64, hi: f64) -> f64 {
        lo + (hi - lo) * (self.next() >> 11) as f64 / (1u64 << 53) as f64
    }

    fn chance(&mut self, percent: usize) -> bool {
        self.below(100) < percent
    }
}

/// One edit the editor makes to a routed request, at random: most move a
/// target as a drag does, the rest change what a target, the start, the
/// limits, the rotation or the avoidance asks for, add or remove a target, or
/// change how many samples the preview returns.
fn edit(request: &mut Value, rng: &mut Rng, dragged: &mut usize) {
    let count = request["targets"].as_array().map_or(0, Vec::len);
    if count == 0 {
        return;
    }
    let target = rng.below(count);
    let kind = rng.below(100);
    match kind {
        // a drag: the same target again, mostly, a few millimetres to a few
        // centimetres at a time
        0..=54 => {
            if rng.chance(15) || *dragged >= count {
                *dragged = target;
            }
            let step = if rng.chance(20) { 0.001 } else { 0.03 };
            let at = &mut request["targets"][*dragged];
            for (axis, limit) in [("x", 16.0), ("y", 7.6)] {
                let value = at[axis].as_f64().unwrap_or(1.0) + rng.within(-step, step);
                at[axis] = json!(value.clamp(0.5, limit));
            }
        }
        55..=60 => {
            let at = &mut request["targets"][target];
            match rng.below(3) {
                0 => at["speed_cap_mps"] = json!(0.0),
                1 => at["speed_cap_mps"] = json!(rng.within(0.3, 3.0)),
                _ => {
                    if let Some(object) = at.as_object_mut() {
                        object.remove("speed_cap_mps");
                    }
                }
            }
        }
        61..=66 => {
            let keyframes = request["keyframes"].as_array().cloned().unwrap_or_default();
            let mut kept: Vec<Value> = keyframes
                .into_iter()
                .filter(|frame| frame["seg"].as_u64() != Some(target as u64 + 1))
                .collect();
            match rng.below(4) {
                0 => {}
                1 => kept.push(json!({"seg": target + 1, "at": 1.0, "aim": [4.6265, 4.0346]})),
                2 => kept.push(json!({"seg": target + 1, "at": 0.5,
                    "angle": rng.within(-3.1, 3.1), "turn_rate": rng.within(1.0, 6.0)})),
                _ => {
                    kept.push(json!({"seg": target + 1, "at": 1.0, "angle": rng.within(-3.1, 3.1)}))
                }
            }
            request["keyframes"] = json!(kept);
        }
        67..=69 => {
            let at = &mut request["targets"][target];
            let straight = at["straight"].as_bool().unwrap_or(false);
            at["straight"] = json!(!straight);
        }
        70..=72 => {
            let speed = request["constraints"]["max_velocity_mps"]
                .as_f64()
                .unwrap_or(3.0);
            request["constraints"]["max_velocity_mps"] =
                json!((speed * rng.within(0.8, 1.25)).clamp(0.5, 5.0));
        }
        73..=75 if count < 12 => {
            let previous = if target == 0 {
                (
                    request["start"]["x"].as_f64(),
                    request["start"]["y"].as_f64(),
                )
            } else {
                (
                    request["targets"][target - 1]["x"].as_f64(),
                    request["targets"][target - 1]["y"].as_f64(),
                )
            };
            let here = (
                request["targets"][target]["x"].as_f64(),
                request["targets"][target]["y"].as_f64(),
            );
            if let ((Some(ax), Some(ay)), (Some(bx), Some(by))) = (previous, here) {
                let point = json!({"x": 0.5 * (ax + bx) + rng.within(-0.3, 0.3),
                                   "y": 0.5 * (ay + by) + rng.within(-0.3, 0.3)});
                if let Some(targets) = request["targets"].as_array_mut() {
                    targets.insert(target, point);
                }
                renumber_keyframes(request, target, 1);
            }
        }
        76..=78 if count > 1 => {
            if let Some(targets) = request["targets"].as_array_mut() {
                targets.remove(target);
            }
            renumber_keyframes(request, target, -1);
        }
        79..=81 => {
            let at = &mut request["targets"][target];
            let breaks = at["break_before"].as_bool().unwrap_or(false);
            at["break_before"] = json!(!breaks);
        }
        82..=84 => {
            for axis in ["x", "y"] {
                let value =
                    request["start"][axis].as_f64().unwrap_or(1.0) + rng.within(-0.05, 0.05);
                request["start"][axis] = json!(value);
            }
        }
        85..=87 => {
            let at = &mut request["targets"][target];
            if at.get("constraints").is_some() {
                if let Some(object) = at.as_object_mut() {
                    object.remove("constraints");
                }
            } else {
                at["constraints"] = json!({"max_velocity_mps": rng.within(1.0, 3.0),
                    "max_acceleration_mps2": rng.within(1.0, 3.0),
                    "max_centripetal_mps2": rng.within(2.0, 8.0)});
            }
        }
        88..=90 => {
            if request.get("max_angular_velocity_rad_s").is_some() {
                if let Some(object) = request.as_object_mut() {
                    object.remove("max_angular_velocity_rad_s");
                    object.remove("max_angular_acceleration_rad_s2");
                }
            } else {
                request["max_angular_velocity_rad_s"] = json!(rng.within(3.0, 8.0));
                request["max_angular_acceleration_rad_s2"] = json!(rng.within(6.0, 20.0));
            }
        }
        91..=93 => {
            let at = &mut request["targets"][target];
            if at.get("extension").is_some() {
                if let Some(object) = at.as_object_mut() {
                    object.remove("extension");
                }
            } else {
                at["extension"] = json!({"front_m": rng.within(0.05, 0.3)});
            }
        }
        94..=96 => {
            if request.get("avoid_regions").is_some() {
                if let Some(object) = request.as_object_mut() {
                    object.remove("avoid_regions");
                }
            } else {
                request["avoid_regions"] = json!([{"kind": "circle",
                    "cx": rng.within(2.0, 14.0), "cy": rng.within(1.0, 7.0), "r": rng.within(0.1, 0.4)}]);
            }
        }
        _ => {
            request["samples"] = json!(120 + rng.below(240));
        }
    }
}

/// shift the targets keyframes name by `delta` from target `from` on, and
/// drop those of a removed target
fn renumber_keyframes(request: &mut Value, from: usize, delta: i64) {
    let Some(keyframes) = request["keyframes"].as_array().cloned() else {
        return;
    };
    let kept: Vec<Value> = keyframes
        .into_iter()
        .filter_map(|mut frame| {
            let seg = frame["seg"].as_u64()? as i64;
            if seg > from as i64 + 1 || (delta > 0 && seg == from as i64 + 1) {
                frame["seg"] = json!(seg + delta);
            } else if delta < 0 && seg == from as i64 + 1 {
                return None;
            }
            Some(frame)
        })
        .collect();
    request["keyframes"] = json!(kept);
}

/// a preview's samples and waypoint times as bits, or its error
fn bits(plan: Result<wasm::PreviewPlan, String>) -> Result<Vec<u64>, String> {
    plan.map(|mut plan| {
        let mut out: Vec<u64> = plan.take_samples().iter().map(|v| v.to_bits()).collect();
        out.push(u64::MAX);
        out.extend(plan.take_waypoint_times().iter().map(|v| v.to_bits()));
        out
    })
}

/// How a random edit sequence compares, request by request: the preview a
/// handle that keeps its plans' work makes, in bounded steps and with some
/// requests dropped part way as an obsolete drag move is, against the
/// preview a handle that keeps none makes of the same requests with the same
/// work dropped, to the bit, and against a fresh handle's.
struct Compared {
    requests: usize,
    finished: usize,
    dropped: usize,
    /// finished requests that found no route or were refused
    refused: usize,
    /// requests whose preview differs from a fresh handle's. A plan cache
    /// serves a heading within a graph key's tolerance the corners baked at
    /// the heading that entered the key, so a long-lived handle's preview can
    /// depend on the plans before it, as on a handle that keeps no work; the
    /// two handles compared here agree on each such preview to the bit.
    unlike_fresh: usize,
}

fn compare_edits(pack_path: &str, seed: u64, edits: usize) -> Compared {
    let pack = repo_file(pack_path);
    let radius = (ROBOT_HALF_M * ROBOT_HALF_M * 2.0).sqrt();
    let kept = PackHandle::new(&pack, radius).unwrap_or_else(|_| panic!("pack"));
    let reference = PackHandle::new_in_full(&pack, radius).expect("pack");
    let mut rng = Rng(seed.wrapping_mul(0x9e37_79b9_7f4a_7c15) | 1);
    let autos = shipped_autos();
    let mut request = autos[rng.below(autos.len())].request(0.0, 0.0);
    let mut dragged = 0;
    let mut compared = Compared {
        requests: 0,
        finished: 0,
        dropped: 0,
        refused: 0,
        unlike_fresh: 0,
    };
    for step in 0..edits {
        if step > 0 && rng.chance(3) {
            // another auto opened in the same editor
            request = autos[rng.below(autos.len())].request(0.0, 0.0);
        } else if step > 0 {
            edit(&mut request, &mut rng, &mut dragged);
        }
        let json = request.to_string();
        compared.requests += 1;
        let mut job = wasm::start_routed_preview(&kept, &json);
        let work = [1.0, 20.0, 400.0, 1e9][rng.below(4)];
        let drops = rng.chance(25);
        let mut finished = false;
        for _ in 0..if drops { 1 + rng.below(3) } else { 64 } {
            if job.step_checked(work) {
                finished = true;
                break;
            }
        }
        if !finished {
            // dropped part way: the reference makes the same plans
            compared.dropped += 1;
            let made = wasm::plan_preview_routed_prefix(&reference, &json, job.began());
            assert!(
                matches!(made, Ok(None)) || (job.facing_pending() && made.is_ok()),
                "{pack_path} seed {seed} edit {step}: the reference stops where the step did"
            );
            continue;
        }
        compared.finished += 1;
        let ours = bits(job.take_checked());
        compared.refused += usize::from(ours.is_err());
        let theirs = bits(wasm::plan_preview_routed_with_waypoints_checked(
            &reference, &json,
        ));
        assert!(
            ours == theirs,
            "{pack_path} seed {seed} edit {step}: the kept work's preview differs from the \
             preview made in full\nrequest {json}\nours {:?}\ntheirs {:?}",
            ours.as_ref().map(Vec::len),
            theirs.as_ref().map(Vec::len),
        );
        if step % 4 == 0 {
            let fresh = PackHandle::new_in_full(&pack, radius).expect("pack");
            let fresh = bits(wasm::plan_preview_routed_with_waypoints_checked(
                &fresh, &json,
            ));
            compared.unlike_fresh += usize::from(fresh != ours);
        }
    }
    compared
}

/// Random edit sequences on the shipped pack and every test pack: each
/// preview a handle that keeps its plans' fits, grids, profiles and plans
/// makes, stepped and dropped as the editor's worker does, is to the bit
/// the preview of a handle that computes them in full.
#[test]
fn kept_work_previews_what_full_work_previews() {
    let edits: usize = std::env::var("TEMPO_DRAG_EDITS")
        .ok()
        .and_then(|n| n.parse().ok())
        .unwrap_or(40);
    let seeds: u64 = std::env::var("TEMPO_DRAG_SEEDS")
        .ok()
        .and_then(|n| n.parse().ok())
        .unwrap_or(3);
    for (index, pack) in PACKS.iter().enumerate() {
        for seed in 0..seeds {
            let compared = compare_edits(pack, seed * PACKS.len() as u64 + index as u64, edits);
            println!(
                "{pack} seed {seed}: {} requests, {} finished ({} refused), {} dropped, {} unlike \
                 a fresh handle's",
                compared.requests,
                compared.finished,
                compared.refused,
                compared.dropped,
                compared.unlike_fresh
            );
        }
    }
}

/// A two-leg route on the shipped pack as the editor requests it for its
/// default robot (0.826 m square, 5.061 m/s, 8.819 m/s^2, 12.83 rad/s,
/// 30.6 rad/s^2): from (1.935, 4.73) over `bumpLeft` at (4.626, 5.559) to
/// (7.644, 3.059), then to (13.585, 4.875) facing 0.7127 rad, the second leg
/// with rotation targets `first` and `second` as `(fraction, heading)` and a
/// Lock from `lock` to `key`.
fn locked_leg_after_a_crossing(
    first: (f64, f64),
    second: (f64, f64),
    lock: f64,
    key: f64,
) -> Value {
    json!({
        "obstacle_margin_m": 0.1,
        "alliance": 0,
        "start": {"x": 1.935, "y": 4.73, "heading": 0.0},
        "targets": [
            {"x": 7.644, "y": 3.059, "free_heading": true,
             "cross": [{"id": "bumpLeft", "allowance_m": 0.0,
                        "target": {"xM": 4.626, "yM": 5.559}}]},
            {"x": 13.585, "y": 4.875,
             "rotation_locks": [{"at": lock, "kind": "lock"}, {"at": key, "kind": "key"}]}
        ],
        "constraints": {"max_velocity_mps": 5.061, "max_acceleration_mps2": 8.819,
                        "max_centripetal_mps2": 8.819,
                        "start_velocity_mps": 0.0, "end_velocity_mps": 0.0},
        "drivetrain": 0,
        "track_m": 0.0,
        "samples": 400,
        "max_angular_velocity_rad_s": 12.8279,
        "max_angular_acceleration_rad_s2": 30.6012,
        "keyframes": [
            {"seg": 2, "at": first.0, "angle": first.1},
            {"seg": 2, "at": second.0, "angle": second.1},
            {"seg": 2, "at": 1.0, "angle": 0.7127}
        ],
        "footprint": {"vertices": [[0.413, 0.413], [-0.413, 0.413],
                                   [-0.413, -0.413], [0.413, -0.413]]}
    })
}

/// The speed a preview's samples (`[t, x, y, heading, speed]` each) show at
/// `time`, read from the nearest sample.
fn speed_at(samples: &[f64], time: f64) -> f64 {
    samples
        .chunks(5)
        .min_by(|a, b| (a[0] - time).abs().total_cmp(&(b[0] - time).abs()))
        .map_or(f64::NAN, |sample| sample[4])
}

/// The junction after a crossing carries 4.23 m/s on the chord between its
/// waypoints, and the second leg reaches its first rotation target, 1.76 m
/// along it, 0.34 s after entering at that speed, where the turn to it takes
/// 0.56 s. With a Lock on the leg the preview plans it all the same: braking
/// from the junction's speed for the turn, or, with the target nearer than
/// the robot can brake in, from rest at the junction, as the runtime stops a
/// junction whose plans fail at its speed.
#[test]
fn a_locked_leg_previews_wherever_its_targets_and_lock_sit() {
    let pack = repo_file(PACKS[0]);
    let handle = PackHandle::new(&pack, 0.5840702012600884).unwrap_or_else(|_| panic!("pack"));
    let preview = |request: &Value| {
        plan_preview_routed_with_waypoints_checked(&handle, &request.to_string())
            .map(|mut plan| (plan.take_samples(), plan.take_waypoint_times()))
    };
    let reported = locked_leg_after_a_crossing((0.1695, -2.3603), (0.4669, 0.0), 0.5037, 0.8304);
    let (samples, times) = preview(&reported).expect("the reported route previews");
    assert_eq!(times.len(), 3);
    assert!(samples.iter().all(|value| value.is_finite()));

    // 0.5 m along the leg is nearer than the 1.01 m the robot brakes in
    // from 4.23 m/s
    let near = locked_leg_after_a_crossing((0.05, -2.3603), (0.4669, 0.0), 0.5037, 0.8304);
    let (samples, times) = preview(&near).expect("a target near the junction previews");
    // read at the sample nearest the waypoint, 14 ms apart
    assert!(speed_at(&samples, times[1]) < 0.2, "the junction is a stop");

    let mut previewed = 0;
    for first in [0.02, 0.05, 0.1, 0.1695, 0.3] {
        for angle in [0.0, 1.5, 3.0, -2.3603] {
            for gap in [0.02, 0.1, 0.2974, 0.5] {
                for lock_gap in [-0.1, 0.001, 0.0368, 0.2] {
                    let second: f64 = first + gap;
                    let lock: f64 = second + lock_gap;
                    if second > 0.9 || !(0.01..0.9).contains(&lock) {
                        continue;
                    }
                    for key in [lock + 0.02, 0.8304, 0.995] {
                        if key <= lock {
                            continue;
                        }
                        let request = locked_leg_after_a_crossing(
                            (first, -2.3603),
                            (second, angle),
                            lock,
                            key,
                        );
                        if let Err(error) = preview(&request) {
                            panic!(
                                "targets {first} and ({second}, {angle}), lock {lock} to {key}: \
                                 {error}"
                            );
                        }
                        previewed += 1;
                    }
                }
            }
        }
    }
    assert!(previewed > 600, "{previewed} placements previewed");
}

/// A 1 m square crosses the shipped pack's trench facing 90 degrees and has
/// no way through at 60, where it is 1.37 m across. A leg from (8, 4) to
/// (2.5, 6) that turns to 60 degrees a twentieth of the way along and holds
/// it under a Rotation Lock to 95% has no plan, and the preview says that
/// its headings are what has none, in the words of
/// `tests/fixtures/api/headingsBlockRoute.json`. With its target inside the
/// hub the leg has no path at any heading, and the preview says that.
#[test]
fn a_preview_names_the_headings_that_have_no_plan_on_a_clear_path() {
    let pack = repo_file(PACKS[0]);
    let handle = PackHandle::new(&pack, 0.5_f64.hypot(0.5)).unwrap_or_else(|_| panic!("pack"));
    let request = |target: [f64; 2], held_deg: f64| {
        json!({
            "obstacle_margin_m": 0.1,
            "alliance": 0,
            "start": {"x": 8.0, "y": 4.0, "heading": 90.0_f64.to_radians()},
            "targets": [{
                "x": target[0], "y": target[1],
                "rotation_locks": [{"at": 0.1, "kind": "lock"}, {"at": 0.95, "kind": "key"}]
            }],
            "constraints": {"max_velocity_mps": 4.0, "max_acceleration_mps2": 6.0,
                            "max_centripetal_mps2": 6.0,
                            "start_velocity_mps": 0.0, "end_velocity_mps": 0.0},
            "drivetrain": 0,
            "track_m": 0.0,
            "samples": 200,
            "max_angular_velocity_rad_s": 10.0,
            "max_angular_acceleration_rad_s2": 25.0,
            "keyframes": [{"seg": 1, "at": 0.05, "angle": held_deg.to_radians()}],
            "footprint": {"vertices": [[0.5, 0.5], [-0.5, 0.5], [-0.5, -0.5], [0.5, -0.5]]}
        })
    };
    let preview = |request: &Value| {
        plan_preview_routed_with_waypoints_checked(&handle, &request.to_string()).map(|_| ())
    };
    assert_eq!(preview(&request([2.5, 6.0], 90.0)), Ok(()));
    let fixture: Value =
        serde_json::from_str(&repo_file("tests/fixtures/api/headingsBlockRoute.json")).unwrap();
    let line = "leg 1 has a clear path but not with its rotation target and Rotation Lock. \
                Move or remove one of them.";
    assert!(fixture["cases"]
        .as_array()
        .unwrap()
        .iter()
        .any(|case| case["line"] == line));
    assert_eq!(
        preview(&request([2.5, 6.0], 60.0)),
        Err(fixture["lines"]["preview"]
            .as_str()
            .unwrap()
            .replace("{line}", line))
    );
    assert_eq!(
        preview(&request([4.6, 4.0], 60.0)),
        Err(
            "no route: legs 1-1 cannot be connected with this robot footprint; check target \
             positions and obstacle clearance"
                .to_owned()
        )
    );
}
