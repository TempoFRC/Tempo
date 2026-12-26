// rust/core/tests/benchmarks.rs
//
// planner speed guardrail, run in CI.
//
// # Why chord-based trapezoid is a true lower bound
//
// a robot traveling from A to B through vias must traverse at least the
// straight-line (chord) distance through each leg, because any curved path is
// longer than the corresponding chord. The trapezoid kinematic model gives the
// minimum time to travel a given distance rest-to-rest under bounded velocity
// and acceleration; it assumes the robot can go in a straight line at full
// speed and stops only for kinematics, not geometry. Together:
//
//   lower_bound = trapezoid_time(sum_of_chord_lengths, vmax, amax)
//
// no planner can beat this bound: the actual path is longer (curves > chords),
// the profile must respect centripetal limits at bends, and spline fitting adds
// arc length. The ratio `planned / lower_bound` is therefore always >= 1.0 and
// measures overhead against an unreachable ideal.
//
// # What the thresholds encode
//
// each scenario's `max_ratio` pins the acceptable overhead. A straight path
// with no vias sits very close to 1.0 (the planner profile is nearly
// trapezoid-optimal on a chord-matching straight spline). Via scenarios have
// higher ratios because the actual spline arc is longer than the chord sum.
// Thresholds are pinned at measured × 1.05 (rounded up to 2 decimals), tight
// enough to catch a regression and loose enough not to fire on floating-point
// noise.
//
// # Updating thresholds when a planner change shifts ratios
//
// 1. Read the new measured values from the table this test prints on every
//    run (no edits needed):
//        cargo test -p tempo-core --test benchmarks -- --nocapture
// 2. Multiply each measured ratio by 1.05, round up to 2 decimals.
// 3. Update the `max_ratio` fields below with the new pinned values.
// 4. Record why the ratios shifted (e.g. "spline tension parameter increased ->
//    longer arc -> higher ratio").
//
// the procedure mirrors the conformance fixture update: every threshold change
// is an explicit edit.

use std::sync::Arc;

use tempo_core::field::{parse_game_pack, Alliance, Point2d};
use tempo_core::follower::{FollowerGains, FollowerKind};
use tempo_core::replanner::{ReplanSettings, Replanner, ReplannerConfig};
use tempo_core::spline::SegmentMode;
use tempo_core::trajectory::TrajectoryConstraints;

// empty 16×8 pack

const EMPTY_PACK: &str = r#"
[meta]
name = "BenchPack"
year = 2026
version = 1

[field]
lengthM = 16.0
widthM = 8.0
origin = "alwaysBlue"
symmetry = "none"
"#;

// Kinematic helpers

/// minimum time (seconds) to travel `dist` meters rest-to-rest under bounded
/// velocity `vmax` and acceleration `amax`.
///
/// this is the triangular (dist too short to reach vmax) / trapezoidal (reaches
/// vmax) kinematic model. It is a strict lower bound for any path: no real
/// trajectory can be faster given the same kinematic limits.
fn trapezoid_lower_bound(dist: f64, vmax: f64, amax: f64) -> f64 {
    if dist >= vmax * vmax / amax {
        // Trapezoidal: accelerate to vmax, cruise, decelerate.
        dist / vmax + vmax / amax
    } else {
        // Triangular: can't reach vmax; peak speed = sqrt(dist * amax).
        2.0 * (dist / amax).sqrt()
    }
}

/// Euclidean distance between two points.
fn dist(ax: f64, ay: f64, bx: f64, by: f64) -> f64 {
    ((bx - ax).powi(2) + (by - ay).powi(2)).sqrt()
}

// Scenario definition

struct Scenario {
    name: &'static str,
    /// start point (x, y).
    start: (f64, f64),
    /// Intermediate waypoints in order, before `end`.
    vias: &'static [(f64, f64)],
    /// end point (x, y).
    end: (f64, f64),
    /// Ratio ceiling: planned_duration / trapezoid_lower_bound must stay
    /// at or below this value. Pin at measured × 1.05, rounded up to 2
    /// decimal places.
    max_ratio: f64,
}

// config builder

fn bench_constraints() -> TrajectoryConstraints {
    TrajectoryConstraints {
        max_velocity_mps: 4.0,
        max_acceleration_mps2: 3.0,
        max_centripetal_mps2: 3.0,
        start_velocity_mps: 0.0,
        end_velocity_mps: 0.0,
        max_steer_rate_radps: 0.0,
        mecanum: None,
        drive: None,
    }
}

fn make_config(vias: Vec<Point2d>, end: Point2d) -> ReplannerConfig {
    ReplannerConfig {
        pack: Arc::new(parse_game_pack(EMPTY_PACK).unwrap()),
        alliance: Alliance::Blue,
        robot_radius_m: 0.3,
        obstacle_margin_m: 0.0,
        robot_footprint: None,
        constraints: bench_constraints(),
        gains: FollowerGains::defaults(),
        heading: tempo_core::rotation::HeadingSpec::hold(0.0),
        end_position: end,
        settings: ReplanSettings::default(),
        avoid_zone_mask: 0,
        custom_obstacles: vec![],
        keep_in: vec![],
        cross_order: Vec::new(),
        terrain_cross_speed_mps: vec![],
        follower_kind: FollowerKind::Trajectory,
        track_m: 0.0,
        curve_mode: SegmentMode::Smooth,
        via_points: vias,
        via_speed_caps: Vec::new(),
        leg_curve_modes: Vec::new(),
        boundary_tangents: [None; 2],
        biased_boundaries: [false; 2],
        curve: None,
        follower_latency_s: 0.0,
    }
}

// Guardrail test

#[test]
fn planner_speed_guardrail() {
    // constraints used in every scenario.
    let vmax = 4.0_f64;
    let amax = 3.0_f64;

    // Scenario table. Thresholds pinned at measured × 1.05, rounded up to 2
    // decimals. The raw ratios print on every run (--nocapture to see them);
    // repin them when a planner change shifts them.
    let scenarios: &[Scenario] = &[
        Scenario {
            name: "straight_12m",
            start: (1.0, 4.0),
            vias: &[],
            end: (13.0, 4.0),
            // measured 1.0001; pinned at measured × 1.05 rounded up to 2 decimals.
            // near-1.0 because a straight spline exactly matches the chord, so the
            // profile is nearly trapezoid-optimal.
            max_ratio: 1.06,
        },
        Scenario {
            name: "dogleg_via",
            start: (1.0, 4.0),
            vias: &[(8.0, 5.0)],
            end: (15.0, 4.0),
            // measured 1.0010; slight detour over two legs, spline arc barely
            // longer than chord sum on this gentle angle.
            max_ratio: 1.06,
        },
        Scenario {
            name: "right_angle_via",
            start: (2.0, 4.0),
            vias: &[(8.0, 4.0)],
            end: (8.0, 7.0),
            // measured 1.1935; 90-degree corner forces centripetal slow-down,
            // arc is longer than the two-leg chord sum.
            max_ratio: 1.26,
        },
        Scenario {
            name: "scurve_two_vias",
            start: (1.0, 4.0),
            vias: &[(5.0, 6.0), (9.0, 2.0)],
            end: (13.0, 4.0),
            // measured 1.2111; two direction reversals add spline arc overhead
            // and centripetal-limited slow-downs at each via.
            // Interpolated velocity must fit the combined acceleration budget.
            // Measured 6.3843 s / 4.9836 s; 5% headroom rounds up to 1.35.
            max_ratio: 1.35,
        },
        Scenario {
            name: "switchback_via",
            start: (2.0, 2.0),
            vias: &[(12.0, 2.0)],
            end: (2.0, 3.5),
            // measured 1.1928; near-180-degree turn through the via: the robot
            // must decelerate, corner, and re-accelerate.
            max_ratio: 1.26,
        },
    ];

    println!();
    println!(
        "{:<20} {:>12} {:>12} {:>12} {:>10}",
        "scenario", "chord_m", "lower_s", "planned_s", "ratio"
    );
    println!("{}", "-".repeat(70));

    let mut failures: Vec<String> = Vec::new();

    for s in scenarios {
        // Build via-point list
        let via_pts: Vec<Point2d> = s.vias.iter().map(|&(x, y)| Point2d::new(x, y)).collect();
        let end_pt = Point2d::new(s.end.0, s.end.1);
        let start_pt = Point2d::new(s.start.0, s.start.1);

        // total chord distance = sum of straight-line leg lengths through vias
        let mut chord_total = 0.0_f64;
        let mut prev = s.start;
        for &via in s.vias {
            chord_total += dist(prev.0, prev.1, via.0, via.1);
            prev = via;
        }
        chord_total += dist(prev.0, prev.1, s.end.0, s.end.1);

        let lower_s = trapezoid_lower_bound(chord_total, vmax, amax);

        // plan the route
        let config = make_config(via_pts, end_pt);
        let traj = Replanner::plan_route(&config, start_pt)
            .unwrap_or_else(|| panic!("plan_route returned None for scenario '{}'", s.name));
        let planned_s = traj.duration_s();

        let ratio = planned_s / lower_s;

        println!(
            "{:<20} {:>12.4} {:>12.4} {:>12.4} {:>10.4}",
            s.name, chord_total, lower_s, planned_s, ratio
        );

        if ratio > s.max_ratio {
            failures.push(format!(
                "  '{}': ratio {:.4} > threshold {:.4} (planned {:.4}s, lower_bound {:.4}s)",
                s.name, ratio, s.max_ratio, planned_s, lower_s
            ));
        }
    }

    println!("{}", "-".repeat(70));
    println!();

    if !failures.is_empty() {
        panic!(
            "Planner speed guardrail failed, planned duration exceeded threshold:\n{}\n\
             To update thresholds after a legitimate planner change:\n\
             1. Read the measured ratios from the table above (printed every run)\n\
             2. Pin each threshold at measured × 1.05, rounded UP to 2 decimals\n\
             3. Commit the diff with an explanation of why ratios shifted",
            failures.join("\n")
        );
    }
}
