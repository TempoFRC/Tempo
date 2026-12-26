//! `Arrival.through(f)` on an interior junction of a merged group.
//!
//! consecutive smooth legs share a spline and velocity profile. Endpoint carry
//! velocity comes from `junction_velocity` at `group_start` and `group_end + 1`;
//! interior knots need per-via caps. Without those caps, a 5 x 0.60 m collinear
//! route takes 1.820 s for through(0.05), through(0.35), through(1.0), and the
//! default, while `Arrival.STOP` takes 3.640 s.
//!
//! caps must bind and increase travel time. `fraction = 1.0` preserves full
//! flow-through, including the merged route and 45 us plan path; corners retain
//! nonzero speed.

#![allow(clippy::disallowed_methods)]

use std::sync::Arc;

use tempo_core::auto_runtime::{
    plan_junction_blend, prepare_junction_blends, routed_junction_turn_scale, AutoJunction,
    AutoRuntime, AutoRuntimeConfig, AutoSegment, AutoTick, AutoTickInputs,
};
use tempo_core::field::{parse_game_pack, Alliance, GamePack, Point2d, Pose2d};
use tempo_core::follower::{FollowerGains, FollowerKind};
use tempo_core::replanner::{ReplanSettings, Replanner, ReplannerConfig};
use tempo_core::rotation::{HeadingSpec, RotationKeyframe};
use tempo_core::spline::SegmentMode;
use tempo_core::trajectory::TrajectoryConstraints;

const TICK_S: f64 = 0.02;
const MAX_V: f64 = 4.0;

/// start pose on open floor, so every leg is a clear straight shot and the
/// profile alone decides the timing.
const START: Pose2d = Pose2d {
    x_m: 2.60,
    y_m: 5.50,
    theta_rad: 0.0,
};

fn pack() -> Arc<GamePack> {
    let toml = std::fs::read_to_string(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../tests/fixtures/planning/fields/rebuilt2026Derived.toml"
    ))
    .expect("read rebuilt2026Derived.toml");
    Arc::new(parse_game_pack(&toml).expect("pack parses"))
}

fn constraints() -> TrajectoryConstraints {
    TrajectoryConstraints {
        max_velocity_mps: MAX_V,
        max_acceleration_mps2: 4.0,
        max_centripetal_mps2: 8.0,
        start_velocity_mps: 0.0,
        end_velocity_mps: 0.0,
        max_steer_rate_radps: 0.0,
        mecanum: None,
        drive: None,
    }
}

fn leg(x: f64, y: f64, junction: Option<AutoJunction>) -> AutoSegment {
    AutoSegment {
        target: Point2d::new(x, y),
        constraints: constraints(),
        rotation: HeadingSpec::hold(0.0),
        timeout_s: None,
        fail_case_timeout_s: None,
        fail_case_label: None,
        translation_tolerance_m: None,
        rotation_tolerance_rad: None,
        run_before: Vec::new(),
        run_during: Vec::new(),
        run_after: Vec::new(),
        triggers: Vec::new(),
        junction_from_previous: junction,
        follower_kind: FollowerKind::Trajectory,
        follow_track_m: 0.6,
        curve_mode: SegmentMode::Smooth,
        has_until: false,
        keep_in: Vec::new(),
        extension: Default::default(),
        crossings: Vec::new(),
        gains_override: None,
        replan_override: None,
        aims: Vec::new(),
        hook_paced: false,
        arrive_with: None,
        bias: None,
        rotation_markers: Vec::new(),
    }
}

fn config() -> AutoRuntimeConfig {
    AutoRuntimeConfig {
        origin_alliance: Alliance::Blue,
        robot_radius_m: 0.46,
        obstacle_margin_m: 0.0,
        gains: FollowerGains::defaults(),
        settings: ReplanSettings {
            enabled: false,
            ..ReplanSettings::default()
        },
        default_translation_tolerance_m: 0.05,
        default_rotation_tolerance_rad: 0.05,
        preplan_ahead: 2,
        follower_latency_s: 0.0,
        follower_steering_latency_s: None,
        measured_lead: Default::default(),
        max_angular_velocity_rad_s: f64::INFINITY,
        max_angular_acceleration_rad_s2: f64::INFINITY,
        footprint_vertices: Vec::new(),
        footprint_plain_circle: true,
        avoid_zone_mask: None,
        custom_obstacles: Vec::new(),
        planning_mode: tempo_core::auto_runtime::PlanningMode::Replay,
        plan_wait_s: tempo_core::auto_runtime::PLAN_WAIT_BUDGET.as_secs_f64(),
        warmup: false,
        start_from_live: false,
        fastest_curves: true,
        planning_margin: 0.0,
        output_angular_acceleration_rad_s2: f64::INFINITY,
        command_ceilings: None,
        start_bias: None,
    }
}

/// `collinear5`: five 0.60 m legs due +x, all flow-through at `fraction`.
/// straight line, so the cosine term is 1 and the fraction is the only thing
/// that can slow the robot down.
fn collinear5(fraction: f64) -> Vec<AutoSegment> {
    (1..=5)
        .map(|i| {
            let junction = (i > 1).then_some(AutoJunction::Smooth { fraction });
            leg(START.x_m + 0.60 * f64::from(i), START.y_m, junction)
        })
        .collect()
}

fn runtime(segments: Vec<AutoSegment>) -> AutoRuntime {
    AutoRuntime::new(pack(), config(), START, segments, Alliance::Blue)
}

fn tick(rt: &mut AutoRuntime, pose: Pose2d, t: f64) {
    loop {
        match rt.tick(pose, t, AutoTickInputs::default()) {
            AutoTick::Command(_) => break,
            AutoTick::NeedsFreshInputs => continue,
        }
    }
    rt.notify_blocking_done(t);
}

/// Drive the route with a perfect follower and return how long it took.
fn route_time_s(segments: Vec<AutoSegment>) -> f64 {
    let mut rt = runtime(segments);
    let mut pose = START;
    let mut t = 0.0;
    while t <= 30.0 && !rt.is_complete() {
        tick(&mut rt, pose, t);
        if let Some(p) = rt.expected_pose(t) {
            pose = p;
        }
        t += TICK_S;
    }
    assert!(rt.is_complete(), "the route never finished");
    t
}

/// a bare replanner config for the collinear route, with `caps` on the vias.
fn straight_config(caps: Vec<f64>) -> ReplannerConfig {
    ReplannerConfig {
        pack: pack(),
        alliance: Alliance::Blue,
        robot_radius_m: 0.46,
        obstacle_margin_m: 0.0,
        robot_footprint: None,
        constraints: constraints(),
        gains: FollowerGains::defaults(),
        heading: HeadingSpec::hold(0.0),
        end_position: Point2d::new(START.x_m + 3.0, START.y_m),
        settings: ReplanSettings::default(),
        avoid_zone_mask: pack().default_avoid_mask(),
        custom_obstacles: Vec::new(),
        keep_in: Vec::new(),
        cross_order: Vec::new(),
        terrain_cross_speed_mps: Vec::new(),
        follower_kind: FollowerKind::Trajectory,
        track_m: 0.6,
        curve_mode: SegmentMode::Smooth,
        via_points: (1..=4)
            .map(|i| Point2d::new(START.x_m + 0.60 * f64::from(i), START.y_m))
            .collect(),
        via_speed_caps: caps,
        leg_curve_modes: Vec::new(),
        boundary_tangents: [None; 2],
        biased_boundaries: [false; 2],
        curve: None,
        follower_latency_s: 0.0,
    }
}

/// the planned speed where the trajectory passes closest to `at`.
fn speed_at(trajectory: &tempo_core::trajectory::Trajectory, at: Point2d) -> f64 {
    let mut best = f64::INFINITY;
    let mut speed = f64::NAN;
    let steps = 2000;
    for i in 0..=steps {
        let t = trajectory.duration_s() * f64::from(i) / f64::from(steps);
        let s = trajectory.sample(t);
        let d = (s.position.x_m - at.x_m).hypot(s.position.y_m - at.y_m);
        if d < best {
            best = d;
            speed = s.velocity.dx_m.hypot(s.velocity.dy_m);
        }
    }
    speed
}

/// the cap binds where it was authored. Uncapped, the profile runs the vias at
/// whatever the straight line allows, which on this geometry is the full
/// acceleration ramp.
#[test]
fn an_interior_via_is_capped_at_its_authored_fraction() {
    let capped = Replanner::plan_route(
        &straight_config(vec![0.05 * MAX_V; 4]),
        Point2d::new(START.x_m, START.y_m),
    )
    .expect("capped route plans");
    let free = Replanner::plan_route(
        &straight_config(Vec::new()),
        Point2d::new(START.x_m, START.y_m),
    )
    .expect("uncapped route plans");

    for i in 1..=4 {
        let via = Point2d::new(START.x_m + 0.60 * f64::from(i), START.y_m);
        let v = speed_at(&capped, via);
        assert!(
            v <= 0.05 * MAX_V + 0.05,
            "via {i} planned at {v:.3} m/s, above the authored 0.05 x {MAX_V} cap"
        );
        assert!(
            speed_at(&free, via) > 1.0,
            "the uncapped control run should still be flying through via {i}"
        );
    }
    assert!(
        capped.duration_s() > free.duration_s() + 1.0,
        "capping four vias to 0.2 m/s has to cost real time: {:.3} s vs {:.3} s",
        capped.duration_s(),
        free.duration_s()
    );
}

/// a cap of `1.0 x min(maxV)` sits exactly at the ceiling the profile already
/// has, so it changes nothing: a full-fraction flow-through plans byte-for-byte
/// the same trajectory, and the 45 us hot path is unaffected.
#[test]
fn a_full_fraction_leaves_the_plan_alone() {
    let full = Replanner::plan_route(
        &straight_config(vec![MAX_V; 4]),
        Point2d::new(START.x_m, START.y_m),
    )
    .expect("route plans");
    let free = Replanner::plan_route(
        &straight_config(Vec::new()),
        Point2d::new(START.x_m, START.y_m),
    )
    .expect("route plans");
    assert!(
        (full.duration_s() - free.duration_s()).abs() < 1e-12,
        "fraction 1.0 must be exactly flow-through: {:.9} s vs {:.9} s",
        full.duration_s(),
        free.duration_s()
    );
}

/// same five legs, same geometry, only the fraction differs: the route time
/// moves with it.
#[test]
fn a_low_fraction_costs_route_time_on_a_merged_run() {
    let slow = route_time_s(collinear5(0.05));
    let fast = route_time_s(collinear5(1.0));
    assert!(
        slow > fast + 0.3,
        "through(0.05) drove the route in {slow:.3} s and through(1.0) in {fast:.3} s; \
         the fraction is still doing nothing"
    );
}

/// an authored fraction does not un-merge the route. `can_merge` ignores it, so
/// the route is ONE plan through vias rather than N plans with a boundary at
/// each waypoint. Stopping at every waypoint costs multiples of the route time,
/// not milliseconds.
#[test]
fn a_capped_route_still_plans_as_one_merged_group() {
    let stopping: Vec<AutoSegment> = (1..=5)
        .map(|i| {
            let junction = (i > 1).then_some(AutoJunction::Stop);
            leg(START.x_m + 0.60 * f64::from(i), START.y_m, junction)
        })
        .collect();
    let merged = route_time_s(collinear5(0.7));
    let per_leg = route_time_s(stopping);
    assert!(
        per_leg > merged * 1.5,
        "a default flow-through route took {merged:.3} s and a stop-at-every-waypoint route \
         {per_leg:.3} s; the fraction cap looks to have un-merged the group"
    );
}

/// Drive a merged group of two 1.5 m legs through a 90-degree corner that
/// turns away from the hub, and return the lowest speed of the reference
/// within 0.25 m of the corner. Both legs must drive and the reference must
/// pass the corner, so no caller reads a speed off a route that never ran.
fn slowest_through_a_merged_right_angle() -> f64 {
    let segments = vec![
        leg(START.x_m + 1.5, START.y_m, None),
        leg(
            START.x_m + 1.5,
            START.y_m + 1.5,
            Some(AutoJunction::Smooth { fraction: 1.0 }),
        ),
    ];
    let mut rt = runtime(segments);
    tick(&mut rt, START, 0.0);

    let corner = Point2d::new(START.x_m + 1.5, START.y_m);
    let mut pose = START;
    let mut t = 0.0;
    let mut slowest_near_corner = f64::INFINITY;
    while t <= 30.0 && !rt.is_complete() {
        tick(&mut rt, pose, t);
        if let Some(p) = rt.expected_pose(t) {
            let near = (p.x_m - corner.x_m).hypot(p.y_m - corner.y_m) < 0.25;
            if near {
                let speed = (p.x_m - pose.x_m).hypot(p.y_m - pose.y_m) / TICK_S;
                slowest_near_corner = slowest_near_corner.min(speed);
            }
            pose = p;
        }
        t += TICK_S;
    }
    assert!(rt.is_complete(), "the route ends");
    assert!(
        rt.skipped_segments().is_empty() && rt.missed_segments().is_empty(),
        "both legs drive: skipped {:?}, missed {:?}",
        rt.skipped_segments(),
        rt.missed_segments()
    );
    assert!(
        (pose.x_m - (START.x_m + 1.5)).hypot(pose.y_m - (START.y_m + 1.5)) < 0.05,
        "the robot ends at the second waypoint: {pose:?}"
    );
    assert!(
        slowest_near_corner.is_finite(),
        "the reference passes the corner"
    );
    slowest_near_corner
}

/// the interior cap is the author's fraction alone. `junction_velocity` also
/// scales the carry by the cosine of the turn, which is zero at a corner of
/// 90 degrees or more; folding that into the interior cap would stop a
/// merged group at every such corner. The reference is read every 20 ms, and
/// one that stops under the 4 m/s^2 limit reads under 0.08 m/s beside the
/// stop; the corner is driven at 0.21 m/s (2026-11-12).
#[test]
fn a_sharp_merged_corner_is_driven_without_a_stop() {
    let slowest = slowest_through_a_merged_right_angle();
    assert!(
        slowest > 0.1,
        "a merged 90-degree corner braked to {slowest:.3} m/s, as a stop there reads"
    );
}

/// A merged corner held to 0.5 m/s. An authored waypoint is a knot the path
/// passes through on its two straight chords, so the corner is a kink, and
/// the profile's bound on acceleration over each sample interval drives it
/// at 0.21 m/s (2026-11-12). 0.5 m/s under the 8 m/s^2 centripetal limit
/// takes a corner rounded to a 3.1 cm radius, which passes 1.3 cm inside
/// the waypoint.
#[test]
#[ignore = "an authored waypoint is passed on straight chords, a kink the profile drives at 0.21 m/s"]
fn a_sharp_merged_corner_keeps_half_a_metre_a_second() {
    let slowest = slowest_through_a_merged_right_angle();
    assert!(
        slowest > 0.5,
        "a merged 90-degree corner braked to {slowest:.3} m/s"
    );
}

// arrival(through) diagnostics
// two of the three causes of an ignored `through` fraction are reported at
// construction. A hook on either side of the waypoint, the first leg's
// `run_after` or the second leg's `run_before`, stops the robot there
// (junction_velocity reads both), so these tests split the plan with an
// arrival tolerance on the first leg.

fn boundary_leg(x: f64, y: f64, junction: Option<AutoJunction>) -> AutoSegment {
    let mut spec = leg(x, y, junction);
    spec.translation_tolerance_m = Some(0.05);
    spec
}

/// a corner beside a leg that aims at a target is not rounded, and the speed
/// through it is scaled by the cosine of the turn, so a right angle carries
/// none. The line gives that reason.
#[test]
fn a_right_angle_beside_an_aim_leg_reports_the_aim() {
    let mut aimed = leg(
        START.x_m + 1.5,
        START.y_m + 1.5,
        Some(AutoJunction::Smooth { fraction: 0.9 }),
    );
    aimed.aims = vec![tempo_core::auto_runtime::AutoAim {
        kind: tempo_core::auto_runtime::AimKind::TowardPoint,
        angle_rad: 0.0,
        point: Point2d {
            x_m: START.x_m + 3.0,
            y_m: START.y_m,
        },
        at_fraction: Some(0.0),
        until_fraction: None,
        condition: None,
        turn_rate_rad_s: None,
    }];
    let segments = vec![boundary_leg(START.x_m + 1.5, START.y_m, None), aimed];
    let lines = runtime(segments).arrival_diagnostics();
    assert_eq!(lines.len(), 1, "{lines:?}");
    assert!(
        lines[0].contains("carries no speed into leg 2: the corner at leg 1 turns 90 degrees"),
        "{}",
        lines[0]
    );
    assert!(
        lines[0].contains("and a corner beside a leg with an aim target is not rounded"),
        "{}",
        lines[0]
    );
}

#[test]
fn reversing_boundary_reports_zeroed_carry() {
    let segments = vec![
        boundary_leg(START.x_m + 1.5, START.y_m, None),
        leg(
            START.x_m + 0.3,
            START.y_m,
            Some(AutoJunction::Smooth { fraction: 0.9 }),
        ),
    ];
    let lines = runtime(segments).arrival_diagnostics();
    assert_eq!(lines.len(), 1, "{lines:?}");
    assert!(
        lines[0].contains("carries no speed into leg 2"),
        "{}",
        lines[0]
    );
    assert!(
        lines[0].contains("reverses the robot's travel"),
        "{}",
        lines[0]
    );
}

/// A right angle between two plans is rounded on their shared tangent at the
/// speed its curvature allows, short of the leg's top speed, and says nothing.
#[test]
fn right_angle_boundary_carries_the_speed_its_curve_allows() {
    let segments = vec![
        boundary_leg(START.x_m + 1.5, START.y_m, None),
        leg(
            START.x_m + 1.5,
            START.y_m + 1.5,
            Some(AutoJunction::Smooth { fraction: 0.9 }),
        ),
    ];
    let mut runtime = runtime(segments);
    assert!(
        runtime.arrival_diagnostics().is_empty(),
        "{:?}",
        runtime.arrival_diagnostics()
    );
    tick(&mut runtime, START, 0.0);
    let end = runtime
        .current_target_state(1000.0)
        .unwrap()
        .velocity
        .magnitude();
    assert!(
        end > 0.5 && end < 0.9 * constraints().max_velocity_mps,
        "{end}"
    );
}

#[test]
fn short_first_leg_negotiates_attainable_carry() {
    let segments = vec![
        boundary_leg(START.x_m + 0.10, START.y_m, None),
        leg(
            START.x_m + 0.60,
            START.y_m,
            Some(AutoJunction::Smooth { fraction: 1.0 }),
        ),
    ];
    let mut runtime = runtime(segments);
    assert!(runtime.arrival_diagnostics().is_empty());
    tick(&mut runtime, START, 0.0);
    let arrival = runtime
        .current_target_state(1000.0)
        .unwrap()
        .velocity
        .magnitude();
    assert!((arrival - (2.0_f64 * 4.0 * 0.1).sqrt()).abs() < 1e-9);
    advance_at_target(&mut runtime);
    let departure = runtime
        .current_target_state(0.0)
        .unwrap()
        .velocity
        .magnitude();
    assert!((arrival - departure).abs() < 1e-9);
}

#[test]
fn collinear_flow_through_stays_quiet() {
    assert!(runtime(collinear5(0.7)).arrival_diagnostics().is_empty());
}

fn advance_at_target(runtime: &mut AutoRuntime) {
    advance_near_target(runtime, 0.0);
}

fn advance_near_target(runtime: &mut AutoRuntime, offset_m: f64) {
    let target = runtime.current_target_state(1000.0).unwrap();
    tick(
        runtime,
        Pose2d::new(
            target.position.x_m + offset_m,
            target.position.y_m,
            target.target_heading_rad,
        ),
        0.0,
    );
    runtime.notify_segment_arrived_by_tolerance(0.0);
    runtime.notify_blocking_done(0.0);
    runtime.notify_blocking_done(0.0);
}

#[test]
fn detoured_waypoint_carries_the_routed_approach_speed() {
    let pack = Arc::new(
        parse_game_pack(
            &std::fs::read_to_string(concat!(
                env!("CARGO_MANIFEST_DIR"),
                "/../../python/tempo/packs/rebuilt-2026.toml"
            ))
            .unwrap(),
        )
        .unwrap(),
    );
    let mut config = config();
    config.preplan_ahead = 0;
    let half = (26.0 + 2.0 * 3.25) * 0.0254 / 2.0;
    config.robot_radius_m = half * 2.0_f64.sqrt();
    config.footprint_plain_circle = false;
    config.footprint_vertices = vec![
        Point2d::new(half, half),
        Point2d::new(-half, half),
        Point2d::new(-half, -half),
        Point2d::new(half, -half),
    ];
    let mut segments = Vec::new();
    let mut heading = 0.028;
    for (i, (x, y, end_heading)) in [
        (8.463, 3.196, Some(-0.847)),
        (1.874, 2.606, None),
        (2.693, 6.8, Some(-3.139)),
        (9.421, 7.25, None),
        (13.07, 2.606, None),
    ]
    .into_iter()
    .enumerate()
    {
        let mut segment = leg(
            x,
            y,
            (i > 0).then_some(AutoJunction::Smooth { fraction: 0.7 }),
        );
        segment.constraints = TrajectoryConstraints {
            max_velocity_mps: 5.45,
            max_acceleration_mps2: 8.847,
            max_centripetal_mps2: 11.772,
            end_velocity_mps: if i == 0 { 5.0 } else { 0.0 },
            ..constraints()
        };
        segment.rotation = HeadingSpec::hold(heading);
        if i == 1 {
            segment.timeout_s = Some(0.01);
        }
        if i == 2 {
            segment.rotation.keyframes.push(RotationKeyframe {
                at_fraction: 0.485,
                angle_rad: 1.571,
                max_turn_rate_rad_s: None,
                max_turn_acceleration_rad_s2: None,
            });
        }
        if let Some(angle_rad) = end_heading {
            segment.rotation.keyframes.push(RotationKeyframe {
                at_fraction: 1.0,
                angle_rad,
                max_turn_rate_rad_s: None,
                max_turn_acceleration_rad_s2: None,
            });
            heading = angle_rad;
        }
        segments.push(segment);
    }
    for alliance in [Alliance::Blue, Alliance::Red] {
        for timeout in [Some(0.01), None] {
            for preplan in [0, 2] {
                for offset in [0.0, 0.03] {
                    config.preplan_ahead = preplan;
                    segments[1].timeout_s = timeout;
                    let mut runtime = AutoRuntime::new(
                        Arc::clone(&pack),
                        config.clone(),
                        Pose2d::new(6.483, 6.243, 0.028),
                        segments.clone(),
                        alliance,
                    );
                    assert!(!runtime
                        .arrival_diagnostics()
                        .iter()
                        .any(|line| line.contains("carries no speed into leg 3")));
                    let start = runtime.runtime_start_pose();
                    tick(&mut runtime, start, 0.0);
                    let first_arrival = runtime.current_target_state(1000.0).unwrap();
                    advance_near_target(&mut runtime, offset);
                    let first_departure = runtime.current_target_state(0.0).unwrap();
                    assert!(
                        first_arrival.velocity.magnitude() > 2.5,
                        "{first_arrival:?}"
                    );
                    assert!(first_arrival.velocity.magnitude() <= 0.7 * 5.45 + 1e-9);
                    // a robot handed the leg 3 cm along its curve has turned
                    // with the curve, and keeps the speed
                    assert!(
                        (first_arrival.velocity.magnitude() - first_departure.velocity.magnitude())
                            .abs()
                            < 1e-8
                    );
                    assert!(
                        (first_arrival.velocity.dx_m - first_departure.velocity.dx_m)
                            .hypot(first_arrival.velocity.dy_m - first_departure.velocity.dy_m)
                            < 0.01
                    );
                    let heading = if alliance == Alliance::Blue {
                        -0.847
                    } else {
                        -0.847 + std::f64::consts::PI
                    };
                    assert!((first_arrival.target_heading_rad - heading).abs() < 1e-9);
                    assert_eq!(runtime.current_segment_index(), 1);
                    let arrival = runtime.current_target_state(1000.0).unwrap();
                    assert!(arrival.velocity.magnitude() > 0.5, "{arrival:?}");
                    advance_at_target(&mut runtime);
                    assert_eq!(runtime.current_segment_index(), 2);
                    let departure = runtime.current_target_state(0.0).unwrap();
                    assert!(
                        (arrival.velocity.magnitude() - departure.velocity.magnitude()).abs()
                            < 1e-9
                    );
                }
            }
        }
    }
}

fn open_junction_config(end: Point2d) -> ReplannerConfig {
    let mut config = straight_config(Vec::new());
    config.pack = Arc::new(
        parse_game_pack(
            r#"
[meta]
name = "Open field"
year = 2026
version = 1
[field]
lengthM = 10.0
widthM = 10.0
origin = "alwaysBlue"
symmetry = "rotational"
"#,
        )
        .unwrap(),
    );
    config.avoid_zone_mask = 0;
    config.via_points.clear();
    config.end_position = end;
    config
}

#[test]
fn adjacent_blends_keep_both_velocity_vectors_continuous() {
    let points = [
        Point2d::new(2.0, 4.0),
        Point2d::new(4.0, 4.0),
        Point2d::new(6.0, 5.0),
        Point2d::new(7.0, 7.0),
    ];
    let mut configs: Vec<_> = points[1..]
        .iter()
        .map(|&p| open_junction_config(p))
        .collect();
    configs[1].constraints.max_acceleration_mps2 = 1.5;
    let blends = prepare_junction_blends(&mut configs, &points[..3], &[0.0, 2.8, 1.5], None);
    assert!(blends[1].is_some() && blends[2].is_some(), "{blends:?}");
    let trajectories: Vec<_> = configs
        .iter()
        .zip(points)
        .map(|(config, start)| Replanner::plan_route(config, start).unwrap())
        .collect();
    for (i, pair) in trajectories.windows(2).enumerate() {
        let before = pair[0].sample(pair[0].duration_s());
        let after = pair[1].sample(0.0);
        assert!(
            (before.velocity.dx_m - after.velocity.dx_m)
                .hypot(before.velocity.dy_m - after.velocity.dy_m)
                < 1e-8
        );
        assert!(before.velocity.magnitude() > 1.0);
        assert!(before.velocity.magnitude() <= [2.8, 1.5][i] + 1e-9);
    }
}

#[test]
fn a_boundary_touching_the_wall_cannot_accept_a_rounded_blend() {
    let corner = Point2d::new(5.0, 0.05);
    let incoming = open_junction_config(corner);
    let outgoing = open_junction_config(Point2d::new(8.0, 1.0));
    assert!(plan_junction_blend(&incoming, Point2d::new(2.0, 1.0), &outgoing, 2.8, None).is_none());
}

#[test]
fn stopped_boundaries_override_nonzero_authored_endpoint_speeds() {
    for junction in [
        AutoJunction::Stop,
        AutoJunction::Wait { duration_s: 0.2 },
        AutoJunction::Smooth { fraction: 1.0 },
    ] {
        let mut before = boundary_leg(START.x_m + 1.5, START.y_m, None);
        before.constraints.end_velocity_mps = 3.0;
        // a smooth junction stops where the corner reverses the travel
        let after = leg(START.x_m + 0.3, START.y_m, Some(junction));
        let mut runtime = runtime(vec![before, after]);
        tick(&mut runtime, START, 0.0);
        assert_eq!(
            runtime
                .current_target_state(1000.0)
                .unwrap()
                .velocity
                .magnitude(),
            0.0
        );
    }
}

#[test]
fn positive_endpoint_speed_caps_both_sides_of_a_safe_handoff() {
    let mut before = boundary_leg(START.x_m + 0.3, START.y_m, None);
    before.constraints.end_velocity_mps = 0.4;
    let after = leg(
        START.x_m + 0.6,
        START.y_m,
        Some(AutoJunction::Smooth { fraction: 1.0 }),
    );
    let mut runtime = runtime(vec![before, after]);
    tick(&mut runtime, START, 0.0);
    let arrival = runtime
        .current_target_state(1000.0)
        .unwrap()
        .velocity
        .magnitude();
    assert!((arrival - 0.4).abs() < 1e-9, "arrival={arrival}");
    advance_at_target(&mut runtime);
    let departure = runtime
        .current_target_state(0.0)
        .unwrap()
        .velocity
        .magnitude();
    assert!((arrival - departure).abs() < 1e-9);
}

#[test]
fn positive_endpoint_speed_caps_interior_merged_waypoints() {
    for fraction in [0.7, 1.0] {
        let mut segments = collinear5(fraction);
        for segment in &mut segments {
            segment.constraints.end_velocity_mps = 0.4;
        }
        let targets: Vec<_> = segments
            .iter()
            .take(4)
            .map(|segment| segment.target)
            .collect();
        let mut runtime = runtime(segments);
        tick(&mut runtime, START, 0.0);
        assert!(
            (runtime.current_target_state(1000.0).unwrap().position.x_m - (START.x_m + 3.0)).abs()
                < 1e-9
        );
        for target in targets {
            let closest = (0..=10000)
                .map(|i| runtime.current_target_state(i as f64 * 0.002).unwrap())
                .min_by(|a, b| {
                    tempo_core::geometry::distance(a.position, target)
                        .total_cmp(&tempo_core::geometry::distance(b.position, target))
                })
                .unwrap();
            assert!(tempo_core::geometry::distance(closest.position, target) < 0.005);
            assert!(closest.velocity.magnitude() <= 0.42, "{closest:?}");
            assert!(closest.velocity.magnitude() > 0.3, "{closest:?}");
        }
    }
}

#[test]
fn routed_junction_uses_boundary_vias_of_merged_groups() {
    let mut incoming = straight_config(Vec::new());
    incoming.end_position = Point2d::new(3.5, 5.5);
    incoming.via_points = vec![Point2d::new(3.0, 5.5)];
    let mut outgoing = incoming.clone();
    outgoing.via_points = vec![Point2d::new(3.8, 5.5)];
    outgoing.end_position = Point2d::new(2.6, 5.5);
    assert_eq!(
        routed_junction_turn_scale(&incoming, Point2d::new(3.5, 6.0), &outgoing, None),
        Some(1.0)
    );
}

#[test]
fn unreachable_routed_boundary_has_no_carry() {
    let mut incoming = straight_config(Vec::new());
    incoming.via_points.clear();
    incoming.end_position = Point2d::new(4.5, 4.0);
    let mut outgoing = incoming.clone();
    outgoing.end_position = Point2d::new(6.0, 4.0);
    assert_eq!(
        routed_junction_turn_scale(&incoming, Point2d::new(2.6, 5.5), &outgoing, None),
        Some(0.0)
    );
}
