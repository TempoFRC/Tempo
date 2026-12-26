//! Legs that turn without heading holds, with an end within the footprint's
//! circumradius of an obstacle: every pose driven, at its own heading, stays
//! clear of every obstacle and no deeper than an end already stands in one.

use std::sync::Arc;
use tempo_core::field::{
    parse_game_pack, wrap_pi, Alliance, GamePack, Point2d, RobotExtension, RobotFootprint, Shape,
};
use tempo_core::follower::{FollowerGains, FollowerKind};
use tempo_core::portable_math::PortableMath;
use tempo_core::replanner::{ReplanSettings, Replanner, ReplannerConfig};
use tempo_core::rotation::{HeadingSpec, RotationKeyframe};
use tempo_core::spline::SegmentMode;
use tempo_core::trajectory::{Trajectory, TrajectoryConstraints};

/// The depth a pose may press past what an end allows, the planner's own
/// contact tolerance.
const TOLERANCE_M: f64 = 1e-3;

fn repo_file(path: &str) -> String {
    let full = format!("{}/../../{path}", env!("CARGO_MANIFEST_DIR"));
    std::fs::read_to_string(&full).unwrap_or_else(|e| panic!("{full}: {e}"))
}

fn shipped_pack() -> Arc<GamePack> {
    Arc::new(parse_game_pack(&repo_file("assets/fields/rebuilt-2026.toml")).unwrap())
}

fn square(half_x: f64, half_y: f64) -> RobotFootprint {
    RobotFootprint::new(
        vec![
            Point2d::new(-half_x, -half_y),
            Point2d::new(half_x, -half_y),
            Point2d::new(half_x, half_y),
            Point2d::new(-half_x, half_y),
        ],
        RobotExtension::none(),
    )
    .unwrap()
}

/// A leg from `start_heading` to `end_heading` at the end of the leg, turning
/// at up to 2 rad/s and 4 rad/s^2, with no holds.
fn config(
    pack: Arc<GamePack>,
    end: Point2d,
    start_heading: f64,
    end_heading: f64,
    footprint: RobotFootprint,
) -> ReplannerConfig {
    let mut heading = HeadingSpec::hold(start_heading)
        .with_max_angular_velocity(2.0)
        .with_max_angular_acceleration(4.0);
    heading.keyframes.push(RotationKeyframe {
        at_fraction: 1.0,
        angle_rad: end_heading,
        max_turn_rate_rad_s: None,
        max_turn_acceleration_rad_s2: None,
    });
    ReplannerConfig {
        obstacle_margin_m: 0.0,
        pack,
        alliance: Alliance::Blue,
        robot_radius_m: footprint.circumradius_m(),
        robot_footprint: Some(footprint),
        constraints: TrajectoryConstraints::defaults(),
        gains: FollowerGains::defaults(),
        heading,
        end_position: end,
        settings: ReplanSettings::default(),
        avoid_zone_mask: 0,
        custom_obstacles: Vec::new(),
        keep_in: Vec::new(),
        cross_order: Vec::new(),
        terrain_cross_speed_mps: Vec::new(),
        follower_kind: FollowerKind::Trajectory,
        track_m: 0.6,
        curve_mode: SegmentMode::Smooth,
        via_points: Vec::new(),
        via_speed_caps: Vec::new(),
        leg_curve_modes: Vec::new(),
        boundary_tangents: [None, None],
        biased_boundaries: [false; 2],
        curve: None,
        follower_latency_s: 0.0,
    }
}

fn shape_polygon(shape: &Shape) -> Vec<Point2d> {
    match shape {
        Shape::Rectangle { min, max } => vec![
            *min,
            Point2d::new(max.x_m, min.y_m),
            *max,
            Point2d::new(min.x_m, max.y_m),
        ],
        Shape::Polygon { vertices } => vertices.clone(),
        Shape::Circle { .. } => panic!("the shipped pack has no circles"),
    }
}

/// How deep two convex polygons overlap: the least move along a side's
/// normal that parts them, and minus the gap when they are apart.
fn depth(p: &[Point2d], q: &[Point2d]) -> f64 {
    let mut least = f64::INFINITY;
    for poly in [p, q] {
        for i in 0..poly.len() {
            let (a, b) = (poly[i], poly[(i + 1) % poly.len()]);
            let (nx, ny) = (b.y_m - a.y_m, a.x_m - b.x_m);
            let len = nx.hypot_p(ny);
            let span = |poly: &[Point2d]| {
                poly.iter()
                    .map(|v| (v.x_m * nx + v.y_m * ny) / len)
                    .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), x| {
                        (lo.min(x), hi.max(x))
                    })
            };
            let ((p0, p1), (q0, q1)) = (span(p), span(q));
            least = least.min((p1 - q0).min(q1 - p0));
        }
    }
    least
}

/// The furthest any of `count + 1` evenly timed poses of `plan` presses into
/// an obstacle or past a wall beyond what it allows, with where: an obstacle
/// or wall an end overlaps allows that end's depth, any other none. Terrain
/// under either end is crossable for the plan, as the planner treats it. The
/// last field tells whether an end overlaps anything.
fn worst_overlap(cfg: &ReplannerConfig, plan: &Trajectory, count: usize) -> (f64, String, bool) {
    let outline = cfg.robot_footprint.as_ref().unwrap().effective_vertices();
    let ends = [
        plan.sample(0.0).position,
        plan.sample(plan.duration_s()).position,
    ];
    let (mut hard, _) = cfg.pack.planning_sets(cfg.alliance, cfg.avoid_zone_mask, 0);
    for terrain in &cfg.pack.terrain {
        if ends
            .iter()
            .any(|&p| tempo_core::geometry::point_in_shape(p, &terrain.obstacle.shape))
        {
            hard.retain(|o| !std::ptr::eq(*o, &terrain.obstacle));
        }
    }
    let polygons: Vec<_> = hard.iter().map(|o| shape_polygon(&o.shape)).collect();
    let (min, max) = cfg.pack.coordinate_bounds();
    let depths = |t: f64| {
        let state = plan.sample(t);
        let (s, c) = state.target_heading_rad.sin_cos_p();
        let placed: Vec<_> = outline
            .iter()
            .map(|v| {
                Point2d::new(
                    state.position.x_m + v.x_m * c - v.y_m * s,
                    state.position.y_m + v.x_m * s + v.y_m * c,
                )
            })
            .collect();
        let past =
            |f: &dyn Fn(&Point2d) -> f64| placed.iter().map(f).fold(f64::NEG_INFINITY, f64::max);
        let mut all: Vec<f64> = polygons.iter().map(|q| depth(&placed, q)).collect();
        all.push(past(&|p| min.x_m - p.x_m));
        all.push(past(&|p| p.x_m - max.x_m));
        all.push(past(&|p| min.y_m - p.y_m));
        all.push(past(&|p| p.y_m - max.y_m));
        all
    };
    let label = |k: usize| match hard.get(k) {
        Some(o) => o.id.clone(),
        None => format!("wall {}", k - hard.len()),
    };
    let (first, last) = (depths(0.0), depths(plan.duration_s()));
    let allowed: Vec<f64> = first
        .iter()
        .zip(&last)
        .map(|(a, b)| a.max(*b).max(0.0))
        .collect();
    let parked = first.iter().chain(&last).any(|&d| d > 1e-9);
    let mut worst = (f64::NEG_INFINITY, String::new(), parked);
    for i in 0..=count {
        let t = plan.duration_s() * i as f64 / count as f64;
        for (k, d) in depths(t).into_iter().enumerate() {
            if d - allowed[k] > worst.0 {
                worst = (d - allowed[k], format!("{} at {t:.3} s", label(k)), parked);
            }
        }
    }
    worst
}

/// Whether a robot centered at `p` clears every hard obstacle and the field
/// edge by more than its circumradius, at any heading.
fn stands_clear(cfg: &ReplannerConfig, p: Point2d) -> bool {
    let radius = cfg.robot_footprint.as_ref().unwrap().circumradius_m() + 2e-3;
    let (hard, _) = cfg.pack.planning_sets(cfg.alliance, cfg.avoid_zone_mask, 0);
    let (min, max) = cfg.pack.coordinate_bounds();
    let disk: Vec<_> = (0..64)
        .map(|i| {
            let (s, c) = (i as f64 * std::f64::consts::TAU / 64.0).sin_cos_p();
            Point2d::new(p.x_m + radius * c, p.y_m + radius * s)
        })
        .collect();
    hard.iter()
        .all(|o| tempo_core::geometry::outline_shape_clearance(&disk, &o.shape) > 0.0)
        && p.x_m - min.x_m > radius
        && max.x_m - p.x_m > radius
        && p.y_m - min.y_m > radius
        && max.y_m - p.y_m > radius
}

/// Turning routes with an end beside an obstacle that drove up to 20.7 cm
/// into one mid-turn (`masterOverlapM`, 2026-10-15), without holds or with
/// them (`holds`). Each either plans with every pose clear, or finds no
/// route; `plans` names those a certified route exists for.
#[test]
fn turning_legs_beside_an_obstacle_keep_every_pose_clear() {
    let fixture: serde_json::Value = serde_json::from_str(&repo_file(
        "tests/fixtures/planning/unheldTurns/clipCases.json",
    ))
    .unwrap();
    let pack = Arc::new(parse_game_pack(&repo_file(fixture["pack"].as_str().unwrap())).unwrap());
    let cases = fixture["cases"].as_array().unwrap();
    assert!(cases.len() >= 10);
    for case in cases {
        let name = case["name"].as_str().unwrap();
        let triple = |key: &str| -> Vec<f64> {
            case[key]
                .as_array()
                .unwrap()
                .iter()
                .map(|v| v.as_f64().unwrap())
                .collect()
        };
        let (start, end, half) = (triple("start"), triple("end"), triple("halfExtents"));
        let mut cfg = config(
            pack.clone(),
            Point2d::new(end[0], end[1]),
            start[2],
            end[2],
            square(half[0], half[1]),
        );
        cfg.heading.no_narrow_turns = case["holds"].as_bool().unwrap();
        let plan = Replanner::plan_route(&cfg, Point2d::new(start[0], start[1]));
        if case["plans"].as_bool().unwrap() {
            assert!(plan.is_some(), "{name}: a certified route exists");
        }
        if let Some(plan) = plan {
            let (overlap, at, _) = worst_overlap(&cfg, &plan, 4000);
            assert!(
                overlap <= TOLERANCE_M,
                "{name}: the footprint presses {overlap:.4} m into {at}"
            );
        }
    }
}

fn open_pack() -> Arc<GamePack> {
    Arc::new(
        parse_game_pack(
            r#"
[meta]
name = "Open field"
year = 2026
version = 1
[field]
lengthM = 16
widthM = 8
origin = "alwaysBlue"
symmetry = "none"
"#,
        )
        .unwrap(),
    )
}

/// A 0.6 m square beside the x = 0 wall turning a quarter turn while it
/// drives along it: both ends clear the wall by 1 cm, and the turn swings a
/// corner 11 cm past it unless the turn is made away from the wall.
#[test]
fn a_turn_along_a_wall_stays_inside_the_field() {
    let cfg = config(
        open_pack(),
        Point2d::new(0.31, 6.0),
        0.0,
        std::f64::consts::FRAC_PI_2,
        square(0.3, 0.3),
    );
    if let Some(plan) = Replanner::plan_route(&cfg, Point2d::new(0.31, 5.0)) {
        let (overlap, at, _) = worst_overlap(&cfg, &plan, 4000);
        assert!(overlap <= TOLERANCE_M, "presses {overlap:.4} m into {at}");
    }
}

/// A leg that starts turning at 6 rad/s under a 2 rad/s cap brakes through
/// a whole turn in place, between two samples of the same heading, and then
/// holds that heading. Beside the wall that turn swings the corners past
/// it, and the leg is planned so it does not.
#[test]
fn a_braking_spin_beside_a_wall_stays_inside_the_field() {
    let mut cfg = config(
        open_pack(),
        Point2d::new(3.0, 4.0),
        0.0,
        0.0,
        square(0.3, 0.3),
    );
    cfg.heading.max_angular_velocity_rad_s = 2.0;
    cfg.heading.max_angular_acceleration_rad_s2 = 8.0 / std::f64::consts::PI;
    cfg.heading.initial_angular_velocity_rad_s = 6.0;
    if let Some(plan) = Replanner::plan_route(&cfg, Point2d::new(0.31, 4.0)) {
        let (overlap, at, _) = worst_overlap(&cfg, &plan, 20000);
        assert!(overlap <= TOLERANCE_M, "presses {overlap:.4} m into {at}");
    }
}

/// The braking spin beside the wall on a leg that faces its travel: the
/// leg is planned on the robot's circumscribed disk, and the plan is still
/// held to its footprint, so the whole turn in place 1 cm off the wall is
/// not driven.
#[test]
fn a_braking_spin_facing_travel_stays_inside_the_field() {
    let mut cfg = config(
        open_pack(),
        Point2d::new(3.0, 4.0),
        0.0,
        0.0,
        square(0.3, 0.3),
    );
    cfg.heading.keyframes.clear();
    cfg.heading.face_travel = true;
    cfg.heading.max_angular_velocity_rad_s = 2.0;
    cfg.heading.max_angular_acceleration_rad_s2 = 8.0 / std::f64::consts::PI;
    cfg.heading.initial_angular_velocity_rad_s = 6.0;
    if let Some(plan) = Replanner::plan_route(&cfg, Point2d::new(0.31, 4.0)) {
        let (overlap, at, _) = worst_overlap(&cfg, &plan, 20000);
        assert!(overlap <= TOLERANCE_M, "presses {overlap:.4} m into {at}");
    }
}

/// 1,500 seeded shipped-pack routes with random ends, headings and square
/// footprints, sorted by their ends: both clear of everything by more than
/// the circumradius, one within it, or one overlapping an obstacle or wall.
/// Prints, for each, the routes planned, turning, and overlapping.
#[test]
#[ignore]
fn seeded_turning_routes_by_end_clearance() {
    let pack = shipped_pack();
    let mut seed = 0x6c6f636b5f6b6579_u64;
    let mut random = || {
        seed ^= seed << 13;
        seed ^= seed >> 7;
        seed ^= seed << 17;
        (seed >> 11) as f64 / (1_u64 << 53) as f64
    };
    let holds = std::env::var_os("TEMPO_PROBE_HOLDS").is_some();
    let mut counts = [[0usize; 4]; 3];
    let mut unplanned = 0;
    for i in 0..1500 {
        let start = Point2d::new(1.5 + 6.0 * random(), 0.8 + 6.4 * random());
        let end = Point2d::new(1.5 + 6.0 * random(), 0.8 + 6.4 * random());
        let pi = std::f64::consts::PI;
        let end_heading = (2.0 * random() - 1.0) * pi;
        let start_heading = (2.0 * random() - 1.0) * pi;
        let half = (0.3 + 0.2 * random(), 0.3 + 0.2 * random());
        let footprint = square(half.0, half.1);
        let mut cfg = config(pack.clone(), end, start_heading, end_heading, footprint);
        cfg.heading.no_narrow_turns = holds;
        let Some(plan) = Replanner::plan_route(&cfg, start) else {
            println!("route {i}: no route");
            unplanned += 1;
            continue;
        };
        let turning = wrap_pi(end_heading - start_heading).abs() > 0.2;
        let (overlap, at, parked) = worst_overlap(&cfg, &plan, 4000);
        println!("route {i}: planned, overlap {}", overlap > TOLERANCE_M);
        let class = if stands_clear(&cfg, start) && stands_clear(&cfg, end) {
            0
        } else if parked {
            2
        } else {
            1
        };
        let bad = overlap > TOLERANCE_M;
        for (slot, hit) in [true, turning, bad, bad && turning].into_iter().enumerate() {
            counts[class][slot] += usize::from(hit);
        }
        if bad {
            println!(
                "route {i}: presses {overlap:.4} m into {at}, from {:?} at {start_heading:?} to {:?} at {end_heading:?}, half extents {half:?}",
                (start.x_m, start.y_m),
                (end.x_m, end.y_m)
            );
        }
    }
    println!("{unplanned} routes found no route");
    for (name, row) in ["clear", "within the circumradius", "overlapping"]
        .iter()
        .zip(counts)
    {
        println!(
            "ends {name}: {} planned, {} turning, {} overlapping, {} of them turning",
            row[0], row[1], row[2], row[3]
        );
    }
}

/// Six hundred seeded routes with one end pressed 2 mm into a face of the
/// blue hub, the tower or the left trench, the way a robot parks to score,
/// and the other end clear by more than the circumradius. Prints each
/// route's outcome and the routes planned, overlapping and with no route.
#[test]
#[ignore]
fn seeded_turning_routes_pressed_against_a_face() {
    let pack = shipped_pack();
    let mut seed = 0x7072657373_u64;
    let mut random = || {
        seed ^= seed << 13;
        seed ^= seed >> 7;
        seed ^= seed << 17;
        (seed >> 11) as f64 / (1_u64 << 53) as f64
    };
    // each face: its two corners and its outward normal
    let faces = [
        ((4.03, 3.436), (5.225, 3.436), (0.0, -1.0)),
        ((4.03, 4.633), (5.225, 4.633), (0.0, 1.0)),
        ((4.03, 3.436), (4.03, 4.633), (-1.0, 0.0)),
        ((5.225, 3.436), (5.225, 4.633), (1.0, 0.0)),
        ((1.125, 3.1), (1.125, 4.4), (1.0, 0.0)),
        ((4.03, 6.485), (5.225, 6.485), (0.0, -1.0)),
    ];
    let holds = std::env::var_os("TEMPO_PROBE_HOLDS").is_some();
    let (mut planned, mut overlapping, mut unplanned) = (0, 0, 0);
    for i in 0..600 {
        let (a, b, n) = faces[(random() * faces.len() as f64) as usize % faces.len()];
        let u = 0.1 + 0.8 * random();
        let foot = Point2d::new(a.0 + (b.0 - a.0) * u, a.1 + (b.1 - a.1) * u);
        let heading = (2.0 * random() - 1.0) * std::f64::consts::PI;
        let other_heading = (2.0 * random() - 1.0) * std::f64::consts::PI;
        let footprint = square(0.3 + 0.2 * random(), 0.3 + 0.2 * random());
        let other = Point2d::new(1.5 + 6.0 * random(), 0.8 + 6.4 * random());
        let parked_end = random() < 0.5;
        // the center that leaves the outline 2 mm into the face
        let (s, c) = heading.sin_cos_p();
        let reach = footprint
            .effective_vertices()
            .iter()
            .map(|v| -((v.x_m * c - v.y_m * s) * n.0 + (v.x_m * s + v.y_m * c) * n.1))
            .fold(f64::NEG_INFINITY, f64::max);
        let parked = Point2d::new(
            foot.x_m + n.0 * (reach - 0.002),
            foot.y_m + n.1 * (reach - 0.002),
        );
        let (start, end, start_heading, end_heading) = if parked_end {
            (other, parked, other_heading, heading)
        } else {
            (parked, other, heading, other_heading)
        };
        let mut cfg = config(pack.clone(), end, start_heading, end_heading, footprint);
        cfg.heading.no_narrow_turns = holds;
        if !stands_clear(&cfg, other) {
            continue;
        }
        let Some(plan) = Replanner::plan_route(&cfg, start) else {
            println!("route {i}: no route");
            unplanned += 1;
            continue;
        };
        planned += 1;
        let (overlap, at, _) = worst_overlap(&cfg, &plan, 4000);
        println!("route {i}: planned, overlap {}", overlap > TOLERANCE_M);
        if overlap > TOLERANCE_M {
            overlapping += 1;
            println!("route {i}: presses {overlap:.4} m into {at}");
        }
    }
    println!("pressed: {planned} planned, {overlapping} overlapping, {unplanned} with no route");
}

/// Plan time of each of the 1,500 seeded routes, as p50, p95 and max per
/// leg over every leg and over those with an end within the circumradius of
/// an obstacle or wall.
#[test]
#[ignore]
fn turning_leg_plan_time() {
    let pack = shipped_pack();
    let mut seed = 0x6c6f636b5f6b6579_u64;
    let mut random = || {
        seed ^= seed << 13;
        seed ^= seed >> 7;
        seed ^= seed << 17;
        (seed >> 11) as f64 / (1_u64 << 53) as f64
    };
    let (mut all, mut near) = (Vec::new(), Vec::new());
    for _ in 0..1500 {
        let start = Point2d::new(1.5 + 6.0 * random(), 0.8 + 6.4 * random());
        let end = Point2d::new(1.5 + 6.0 * random(), 0.8 + 6.4 * random());
        let pi = std::f64::consts::PI;
        let end_heading = (2.0 * random() - 1.0) * pi;
        let start_heading = (2.0 * random() - 1.0) * pi;
        let footprint = square(0.3 + 0.2 * random(), 0.3 + 0.2 * random());
        let cfg = config(pack.clone(), end, start_heading, end_heading, footprint);
        let began = std::time::Instant::now();
        let _ = Replanner::plan_route(&cfg, start);
        let took = began.elapsed().as_secs_f64() * 1e3;
        if std::env::var_os("TEMPO_PLAN_TIME_EACH").is_some() {
            println!("leg {}: {took:.3} ms", all.len());
        }
        all.push(took);
        if !stands_clear(&cfg, start) || !stands_clear(&cfg, end) {
            near.push(took);
        }
    }
    for (name, mut times) in [("every leg", all), ("an end beside something", near)] {
        times.sort_by(f64::total_cmp);
        let at = |p: f64| times[((times.len() - 1) as f64 * p) as usize];
        println!(
            "{name}: {} legs, p50 {:.3} ms, p95 {:.3} ms, max {:.3} ms",
            times.len(),
            at(0.5),
            at(0.95),
            at(1.0)
        );
    }
}
