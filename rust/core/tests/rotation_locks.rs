//! Rotation Locks and Keys: lock resolution across legs, held stretches in
//! the planner, warnings, plan identity, and the turn-collision safety that
//! legs without any hold rely on.

use std::sync::Arc;
use tempo_core::field::{
    parse_game_pack, wrap_pi, Alliance, Point2d, RobotExtension, RobotFootprint,
};
use tempo_core::follower::{FollowerGains, FollowerKind};
use tempo_core::portable_math::PortableMath;
use tempo_core::replanner::{ReplanSettings, Replanner, ReplannerConfig};
use tempo_core::rotation::{HeadingSpec, RotationKeyframe};
use tempo_core::spline::SegmentMode;
use tempo_core::trajectory::{Trajectory, TrajectoryConstraints};

fn shipped_pack() -> Arc<tempo_core::field::GamePack> {
    let pack = std::fs::read_to_string(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../assets/fields/rebuilt-2026.toml"
    ))
    .unwrap();
    Arc::new(parse_game_pack(&pack).unwrap())
}

fn square(half_x: f64, half_y: f64) -> Option<RobotFootprint> {
    RobotFootprint::new(
        vec![
            Point2d::new(-half_x, -half_y),
            Point2d::new(half_x, -half_y),
            Point2d::new(half_x, half_y),
            Point2d::new(-half_x, half_y),
        ],
        RobotExtension::none(),
    )
}

fn config(
    pack: Arc<tempo_core::field::GamePack>,
    end: Point2d,
    end_heading: f64,
) -> ReplannerConfig {
    let mut heading = HeadingSpec::hold(0.0)
        .with_max_angular_velocity(2.0)
        .with_max_angular_acceleration(4.0);
    heading.keyframes.push(RotationKeyframe {
        at_fraction: 1.0,
        angle_rad: end_heading,
        max_turn_rate_rad_s: None,
        max_turn_acceleration_rad_s2: None,
    });
    let footprint = square(0.44, 0.44);
    ReplannerConfig {
        obstacle_margin_m: 0.0,
        pack,
        alliance: Alliance::Blue,
        robot_radius_m: footprint.as_ref().unwrap().circumradius_m(),
        robot_footprint: footprint,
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

/// The least gap between the placed footprint and every hard obstacle or the
/// field edge over `count` evenly spaced samples of `plan`. Terrain holding
/// either end is crossable for that plan, as the planner treats it.
fn least_clearance(cfg: &ReplannerConfig, plan: &Trajectory, count: usize) -> f64 {
    let outline = cfg.robot_footprint.as_ref().unwrap().effective_vertices();
    let first = plan.sample(0.0).position;
    let last = plan.sample(plan.duration_s()).position;
    let (mut hard, _) = cfg.pack.planning_sets(cfg.alliance, cfg.avoid_zone_mask, 0);
    for terrain in &cfg.pack.terrain {
        if [first, last]
            .iter()
            .any(|&p| tempo_core::geometry::point_in_shape(p, &terrain.obstacle.shape))
        {
            hard.retain(|o| !std::ptr::eq(*o, &terrain.obstacle));
        }
    }
    let (min, max) = cfg.pack.coordinate_bounds();
    let mut least = f64::INFINITY;
    for i in 0..=count {
        let state = plan.sample(plan.duration_s() * i as f64 / count as f64);
        let (sin, cos) = state.target_heading_rad.sin_cos_p();
        let placed: Vec<_> = outline
            .iter()
            .map(|v| {
                Point2d::new(
                    state.position.x_m + v.x_m * cos - v.y_m * sin,
                    state.position.y_m + v.x_m * sin + v.y_m * cos,
                )
            })
            .collect();
        for obstacle in &hard {
            least = least.min(tempo_core::geometry::outline_shape_clearance(
                &placed,
                &obstacle.shape,
            ));
        }
        for p in &placed {
            least = least
                .min(p.x_m - min.x_m)
                .min(max.x_m - p.x_m)
                .min(p.y_m - min.y_m)
                .min(max.y_m - p.y_m);
        }
    }
    least
}

/// Whether a robot centered at `p` clears every hard obstacle and the field
/// edge by more than its circumradius, at any heading.
fn stands_clear(cfg: &ReplannerConfig, p: Point2d) -> bool {
    let radius = cfg.robot_footprint.as_ref().unwrap().circumradius_m() + 2e-3;
    let (hard, _) = cfg.pack.planning_sets(cfg.alliance, cfg.avoid_zone_mask, 0);
    let (min, max) = cfg.pack.coordinate_bounds();
    let disk: Vec<_> = (0..64)
        .map(|i| {
            let (sin, cos) = (i as f64 * std::f64::consts::TAU / 64.0).sin_cos_p();
            Point2d::new(p.x_m + radius * cos, p.y_m + radius * sin)
        })
        .collect();
    hard.iter()
        .all(|o| tempo_core::geometry::outline_shape_clearance(&disk, &o.shape) > 0.0)
        && p.x_m - min.x_m > radius
        && max.x_m - p.x_m > radius
        && p.y_m - min.y_m > radius
        && max.y_m - p.y_m > radius
}

/// Legs without any hold sweep the hull of the outline over every heading
/// the leg turns through, so a turn anywhere along the path stays clear.
/// Locks and Keys therefore replace the narrow-spot switch without making
/// any turning leg less safe.
#[test]
fn turning_legs_without_holds_keep_the_whole_footprint_clear() {
    let pack = shipped_pack();
    let mut seed = 0x6c6f636b5f6b6579_u64;
    let mut random = || {
        seed ^= seed << 13;
        seed ^= seed >> 7;
        seed ^= seed << 17;
        (seed >> 11) as f64 / (1_u64 << 53) as f64
    };
    let mut planned = 0;
    let mut turned = 0;
    for _ in 0..1500 {
        let start = Point2d::new(1.5 + 6.0 * random(), 0.8 + 6.4 * random());
        let end = Point2d::new(1.5 + 6.0 * random(), 0.8 + 6.4 * random());
        let pi = std::f64::consts::PI;
        let mut cfg = config(pack.clone(), end, (2.0 * random() - 1.0) * pi);
        cfg.heading.start_heading_rad = (2.0 * random() - 1.0) * pi;
        let half_x = 0.3 + 0.2 * random();
        let half_y = 0.3 + 0.2 * random();
        cfg.robot_footprint = square(half_x, half_y);
        cfg.robot_radius_m = cfg.robot_footprint.as_ref().unwrap().circumradius_m();
        let Some(plan) = Replanner::plan_route(&cfg, start) else {
            continue;
        };
        // A start or goal within its circumradius of an obstacle is parked
        // against it, and its contact run is bounded by the turning hull's
        // depth there, not the held outline's. Those ends are left out.
        if !stands_clear(&cfg, start) || !stands_clear(&cfg, end) {
            continue;
        }
        planned += 1;
        if wrap_pi(cfg.heading.keyframes[0].angle_rad - cfg.heading.start_heading_rad).abs() > 0.2 {
            turned += 1;
        }
        let least = least_clearance(&cfg, &plan, 4000);
        assert!(
            least > -1e-6,
            "footprint overlaps by {least} m from {start:?} to {end:?}"
        );
    }
    eprintln!("{planned} clear-ended routes planned, {turned} turning");
    assert!(planned >= 150, "only {planned} routes planned");
    assert!(turned >= 120, "only {turned} routes turned");
}

/// Whether `plan` keeps its heading still everywhere a Lock of `spans`
/// holds, by the plan's own distance along its path, and how many samples
/// fell inside a hold.
fn holds_inside(plan: &Trajectory, spans: &[tempo_core::rotation_locks::LockSpan]) -> usize {
    let total = plan.arc_length_m();
    let mut inside = 0;
    for i in 0..=4000 {
        let t = plan.duration_s() * i as f64 / 4000.0;
        let f = plan.arc_at(t) / total;
        let held = spans.iter().any(|span| {
            f < span.to - 1e-6 && (span.entered_locked || span.from <= 0.0 || f > span.from + 1e-6)
        });
        if held {
            inside += 1;
            assert!(
                plan.angular_velocity_at(t).abs() < 1e-9,
                "turn inside a lock at fraction {f}"
            );
        }
    }
    inside
}

/// The same seeded routes with one Lock and Key each. Every plan holds its
/// Lock exactly, and on routes whose ends stand clear its footprint stays
/// clear; a leg no plan can hold its Lock on has no route.
#[test]
fn locked_legs_hold_every_lock_and_keep_the_footprint_clear() {
    let pack = shipped_pack();
    let mut seed = 0x6c6f636b5f6b6579_u64;
    let mut random = || {
        seed ^= seed << 13;
        seed ^= seed >> 7;
        seed ^= seed << 17;
        (seed >> 11) as f64 / (1_u64 << 53) as f64
    };
    let (mut planned, mut refused, mut parked_overlaps) = (0, 0, 0);
    for _ in 0..1500 {
        let start = Point2d::new(1.5 + 6.0 * random(), 0.8 + 6.4 * random());
        let end = Point2d::new(1.5 + 6.0 * random(), 0.8 + 6.4 * random());
        let pi = std::f64::consts::PI;
        let mut cfg = config(pack.clone(), end, (2.0 * random() - 1.0) * pi);
        cfg.heading.start_heading_rad = (2.0 * random() - 1.0) * pi;
        cfg.robot_footprint = square(0.3 + 0.2 * random(), 0.3 + 0.2 * random());
        cfg.robot_radius_m = cfg.robot_footprint.as_ref().unwrap().circumradius_m();
        let from = 0.8 * random();
        cfg.heading.rotation_locks = vec![tempo_core::rotation_locks::LockSpan {
            from,
            to: from + 0.2 * random(),
            entered_locked: false,
        }];
        let Some(plan) = Replanner::plan_route(&cfg, start) else {
            refused += 1;
            continue;
        };
        planned += 1;
        holds_inside(&plan, &cfg.heading.rotation_locks);
        let least = least_clearance(&cfg, &plan, 4000);
        if stands_clear(&cfg, start) && stands_clear(&cfg, end) {
            assert!(
                least > -1e-6,
                "locked plan overlaps by {least} m from {start:?} to {end:?}"
            );
        } else if least <= -1e-6 {
            parked_overlaps += 1;
        }
    }
    eprintln!(
        "{planned} locked legs planned, {refused} without a route, \
         {parked_overlaps} parked-end overlaps"
    );
    assert!(planned >= 400, "only {planned} legs planned");
}

/// A 1 m leg locked from its start to 99.9% of the way, ending at 1.57 rad:
/// the heading stays at 0 all the way to the Key, which sits between the
/// plan's last two samples, and the turn after it finishes at rest at the
/// leg's end.
#[test]
fn a_lock_holds_exactly_to_its_key_and_the_turn_finishes_at_rest() {
    let mut cfg = config(open_pack(), Point2d::new(3.0, 4.0), 1.57);
    cfg.robot_footprint = square(0.3, 0.3);
    cfg.robot_radius_m = cfg.robot_footprint.as_ref().unwrap().circumradius_m();
    let unlocked = Replanner::plan_route(&cfg, Point2d::new(2.0, 4.0)).expect("unlocked");
    cfg.heading.rotation_locks = vec![tempo_core::rotation_locks::LockSpan {
        from: 0.0,
        to: 0.999,
        entered_locked: false,
    }];
    let plan = Replanner::plan_route(&cfg, Point2d::new(2.0, 4.0)).expect("locked");
    assert_eq!(plan.narrow_turn_warning(), None);
    assert!(holds_inside(&plan, &cfg.heading.rotation_locks) > 1000);
    let total = plan.arc_length_m();
    for i in 0..=4000 {
        let t = plan.duration_s() * i as f64 / 4000.0;
        if plan.arc_at(t) < 0.999 * total - 1e-9 {
            assert!(
                plan.sample(t).target_heading_rad.abs() < 1e-9,
                "turned before the Key at {t}"
            );
        }
    }
    let end = plan.sample(plan.duration_s());
    assert!((end.target_heading_rad - 1.57).abs() < 1e-9);
    assert!(plan.duration_s() > unlocked.duration_s());
    // the leg reaches its end before the turn does, and turns there at rest
    let arrived = (0..=4000)
        .map(|i| plan.duration_s() * i as f64 / 4000.0)
        .find(|&t| plan.arc_at(t) >= total - 1e-9)
        .unwrap();
    assert!(plan.duration_s() - arrived > 0.1);
}

const TICK_S: f64 = 0.02;

fn open_pack() -> Arc<tempo_core::field::GamePack> {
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

/// One leg of a route along y = 4: its end x, its keyframes as
/// `[fraction, heading]`, its aims, and its markers.
struct Leg {
    x: f64,
    keyframes: Vec<(f64, f64)>,
    aims: serde_json::Value,
    markers: serde_json::Value,
}

fn leg(x: f64, keyframes: &[(f64, f64)], markers: serde_json::Value) -> Leg {
    Leg {
        x,
        keyframes: keyframes.to_vec(),
        aims: serde_json::json!([]),
        markers,
    }
}

/// A route from (2, 4) facing 0 through `legs`, each leg's start heading
/// chained from the leg before as the bindings chain it.
fn route_json(legs: &[Leg]) -> String {
    let mut heading = 0.0;
    let segments: Vec<_> = legs
        .iter()
        .map(|leg| {
            let start = heading;
            if let Some(&(_, last)) = leg.keyframes.last() {
                heading = last;
            }
            let keyframes: Vec<_> = leg
                .keyframes
                .iter()
                .map(|&(at, angle)| serde_json::json!([at, angle, null]))
                .collect();
            serde_json::json!({
                "target": [leg.x, 4.0],
                "constraints": [3.0, 3.0, 6.0, 0.0, 0.0, 0.0, 3.0, 6.0],
                "rotation": {"startHeadingRad": start, "faceTravel": false, "keyframes": keyframes},
                "runBefore": [], "runDuring": [], "runAfter": [], "triggers": [],
                "followBase": "TRAJECTORY", "followScalar": 0.0,
                "junction": {"type": "stop"},
                "aims": leg.aims,
                "rotationLocks": leg.markers,
            })
        })
        .collect();
    serde_json::json!({
        "schema": "tempo.sequencing-route/v1",
        "originAlliance": "BLUE",
        "startPose": [2.0, 4.0, 0.0],
        "config": {
            "robotRadiusM": 0.45,
            "obstacleMarginM": 0.0,
            "gains": [3.0, 0.0, 0.0, 4.0, 0.0, 0.0],
            "replan": {"enabled": false, "trackingErrorThresholdM": 0.25,
                       "minIntervalS": 0.1, "blendDurationS": 0.25},
            "translationTolM": 0.05,
            "rotationTolRad": 0.05,
            "preplanAhead": 0,
            "footprint": [[-0.3, -0.3], [0.3, -0.3], [0.3, 0.3], [-0.3, 0.3]],
            "footprintPlainCircle": false,
            "planningMode": "replay"
        },
        "segments": segments,
    })
    .to_string()
}

fn runtime(json: &str) -> tempo_core::auto_runtime::AutoRuntime {
    let (config, start, segments) =
        tempo_core::auto_runtime::route_from_json(json).expect("route parses");
    tempo_core::auto_runtime::AutoRuntime::new(open_pack(), config, start, segments, Alliance::Blue)
}

/// Drive `rt` on a lag-free sim until it completes, arriving by its 5 cm
/// tolerance, handing the runtime and every tick's pose to `watch`. Returns the
/// final pose.
fn drive(
    rt: &mut tempo_core::auto_runtime::AutoRuntime,
    mut watch: impl FnMut(&tempo_core::auto_runtime::AutoRuntime, tempo_core::field::Pose2d),
) -> tempo_core::field::Pose2d {
    use tempo_core::auto_runtime::{AutoPhase, AutoTick, AutoTickInputs};
    use tempo_core::sim_physics::{SimPhysics, SimPhysicsConfig};
    let mut pose = rt.runtime_start_pose();
    let mut sim = SimPhysics::new(
        pose,
        SimPhysicsConfig {
            tick_s: TICK_S,
            motor_lag_tau_s: 0.0,
            accel_limit_mps2: 0.0,
            odom_sigma_xy_m: 0.0,
            odom_sigma_theta_rad: 0.0,
            loop_jitter_sigma_s: 0.0,
            seed: 7,
        },
    );
    let mut t = 0.0;
    while t < 30.0 && !rt.is_complete() {
        let cmd = loop {
            match rt.tick(pose, t, AutoTickInputs::default()) {
                AutoTick::Command(cmd) => break cmd,
                AutoTick::NeedsFreshInputs => continue,
            }
        };
        if rt.phase() == AutoPhase::Driving {
            if let Some(target) = rt.current_segment_target() {
                if (pose.x_m - target.x_m).hypot_p(pose.y_m - target.y_m) <= 0.05 {
                    rt.notify_segment_arrived_by_tolerance(t);
                }
            }
        } else if matches!(rt.phase(), AutoPhase::PreBlocking | AutoPhase::PostBlocking) {
            rt.notify_blocking_done(t);
        }
        watch(rt, pose);
        pose = sim.step(cmd).reported_pose;
        t += TICK_S;
    }
    assert!(rt.is_complete(), "route did not finish");
    pose
}

fn lock(at: f64) -> serde_json::Value {
    serde_json::json!({"at": at, "kind": "lock"})
}

fn key(at: f64) -> serde_json::Value {
    serde_json::json!({"at": at, "kind": "key"})
}

/// The heading swing of every pose `drive` saw with x inside `range`.
fn swing_inside(poses: &[tempo_core::field::Pose2d], range: (f64, f64)) -> f64 {
    let inside: Vec<_> = poses
        .iter()
        .filter(|p| p.x_m > range.0 && p.x_m < range.1)
        .map(|p| p.theta_rad)
        .collect();
    assert!(inside.len() > 10, "too few poses inside {range:?}");
    inside
        .iter()
        .map(|h| wrap_pi(h - inside[0]).abs())
        .fold(0.0, f64::max)
}

/// A Lock on the first leg holds the heading the robot has there through the
/// next waypoint; the target and the waypoint heading inside it are ignored
/// with warnings, and the Key on the third leg lets the robot turn to that
/// leg's heading.
#[test]
fn a_lock_spanning_two_waypoints_holds_heading_until_its_key() {
    let legs = [
        leg(
            5.0,
            &[(0.2, 0.8), (1.0, 1.4)],
            serde_json::json!([lock(0.5)]),
        ),
        leg(8.0, &[(0.5, -0.6)], serde_json::json!([])),
        leg(11.0, &[(1.0, 1.5)], serde_json::json!([key(0.4)])),
    ];
    let mut rt = runtime(&route_json(&legs));
    assert_eq!(
        rt.lock_warnings(),
        [
            "Leg 1: a rotation target or waypoint heading is inside a Rotation Lock; the Lock wins and the heading is ignored.",
            "Leg 2: a rotation target or waypoint heading is inside a Rotation Lock; the Lock wins and the heading is ignored.",
        ]
    );
    let mut poses = Vec::new();
    let end = drive(&mut rt, |_, pose| poses.push(pose));
    // Leg 1 locks at x = 3.5 and leg 3 releases at x = 9.2; the robot stays
    // at the 0.8 rad it reached by 20 % of leg 1.
    assert!(swing_inside(&poses, (3.6, 9.1)) < 0.02);
    let held = poses.iter().find(|p| p.x_m > 6.0).unwrap().theta_rad;
    assert!((held - 0.8).abs() < 0.05, "held {held}");
    assert!(
        (end.theta_rad - 1.5).abs() < 0.08,
        "end heading {}",
        end.theta_rad
    );
}

#[test]
fn a_key_releases_the_lock_on_the_same_leg() {
    let legs = [leg(
        9.0,
        &[(1.0, 1.2)],
        serde_json::json!([lock(0.0), key(0.6)]),
    )];
    let mut rt = runtime(&route_json(&legs));
    assert!(rt.lock_warnings().is_empty());
    let mut poses = Vec::new();
    let end = drive(&mut rt, |_, pose| poses.push(pose));
    assert!(swing_inside(&poses, (2.05, 6.1)) < 0.02);
    assert!(poses
        .iter()
        .all(|p| p.x_m > 6.3 || p.theta_rad.abs() < 0.03));
    assert!(
        (end.theta_rad - 1.2).abs() < 0.06,
        "end heading {}",
        end.theta_rad
    );
}

#[test]
fn an_unreleased_lock_is_reported_on_its_leg() {
    let legs = [
        leg(5.0, &[], serde_json::json!([])),
        leg(8.0, &[(1.0, 0.7)], serde_json::json!([lock(0.5)])),
        leg(11.0, &[], serde_json::json!([])),
    ];
    let mut rt = runtime(&route_json(&legs));
    assert_eq!(
        rt.lock_warnings(),
        [
            "Leg 2: a rotation target or waypoint heading is inside a Rotation Lock; the Lock wins and the heading is ignored.",
            "Leg 2: a Rotation Lock is never released by a Rotation Key; the robot holds its heading to the end of the route.",
        ]
    );
    let mut poses = Vec::new();
    let end = drive(&mut rt, |_, pose| poses.push(pose));
    assert!(end.theta_rad.abs() < 0.03);
    assert!(swing_inside(&poses, (6.6, 10.9)) < 0.02);
}

/// An aim that would keep turning the robot is held at the heading it had
/// reached when the robot enters the Lock, and aims again after the Key.
#[test]
fn a_lock_beats_an_aim_until_its_key() {
    let mut aimed = leg(10.0, &[], serde_json::json!([lock(0.25), key(0.65)]));
    aimed.aims =
        serde_json::json!([{"kind": "TOWARD_POINT", "x": 6.0, "y": 7.0, "atFraction": 0.0}]);
    let mut rt = runtime(&route_json(&[aimed]));
    assert_eq!(
        rt.lock_warnings(),
        ["Leg 1: an aim is inside a Rotation Lock; the Lock wins and the aim does not turn the robot until a Rotation Key."]
    );
    let mut poses = Vec::new();
    drive(&mut rt, |_, pose| poses.push(pose));
    // Locked from x = 4 to x = 7.2 (of 2..10); the turn under way at the
    // Lock stops within the 6 rad/s^2 limit by x = 4.3.
    assert!(swing_inside(&poses, (4.3, 7.1)) < 0.02);
    let bearing = |p: &tempo_core::field::Pose2d| (7.0 - p.y_m).atan2_p(6.0 - p.x_m);
    let at = |x: f64| poses.iter().find(|p| p.x_m > x).unwrap();
    assert!(wrap_pi(at(3.5).theta_rad - bearing(at(3.5))).abs() < 0.05);
    // The aim takes over again at the Key and the robot turns back onto it,
    // its turn rate rising and falling within the 6 rad/s^2 limit.
    assert!(wrap_pi(at(9.6).theta_rad - bearing(at(9.6))).abs() < 0.05);
    assert!(wrap_pi(at(6.5).theta_rad - bearing(at(6.5))).abs() > 0.3);
}

/// A Lock that an aim leg carries into the next leg holds the heading the
/// aim left, even though an earlier rotation target pins a heading on the
/// aim leg; the next leg starts from that held heading, not the target's.
#[test]
fn an_aim_held_by_a_lock_carries_across_the_waypoint() {
    let mut aimed = leg(6.0, &[(0.1, 0.0)], serde_json::json!([lock(0.4)]));
    aimed.aims =
        serde_json::json!([{"kind": "TOWARD_POINT", "x": 6.0, "y": 7.0, "atFraction": 0.15}]);
    let after = leg(10.0, &[], serde_json::json!([key(0.8)]));
    let mut rt = runtime(&route_json(&[aimed, after]));
    let mut poses = Vec::new();
    let mut leg_two_targets = Vec::new();
    drive(&mut rt, |rt, pose| {
        poses.push(pose);
        if rt.current_segment_index() == 1 {
            leg_two_targets.push(rt.current_target_heading_rad());
        }
    });
    // the arrival check reads the carried heading, not the target's 0
    assert!(!leg_two_targets.is_empty());
    assert!(
        leg_two_targets.iter().all(|t| t.is_some_and(|t| t > 0.8)),
        "{:?}",
        leg_two_targets.first()
    );
    // Locked from x = 3.6 on leg 1 to x = 9.2 on leg 2. The aim is turning
    // at 2.3 rad/s there, which the 6 rad/s^2 limit stops by x = 4.5.
    let held = poses.iter().find(|p| p.x_m > 3.8).unwrap().theta_rad;
    assert!(held > 0.3, "the aim had turned the robot: {held}");
    // the follower settles onto the frozen command within leg 1, and leg 2
    // keeps it rather than turning back to the rotation target's 0
    assert!(swing_inside(&poses, (5.6, 9.0)) < 0.05);
    let on_leg_two = poses.iter().find(|p| p.x_m > 6.2).unwrap().theta_rad;
    assert!(on_leg_two > 0.8, "leg 2 turned back: {on_leg_two}");
    assert!(swing_inside(&poses, (6.2, 9.0)) < 0.005);
}

/// A push sideways and a 0.3 rad twist inside a Lock force a replan; the
/// replacement holds the Lock's heading, 0, not the twisted one, so the robot
/// turns back well before the Key.
#[test]
fn a_replan_inside_a_lock_keeps_the_locked_heading() {
    use tempo_core::auto_runtime::{AutoPhase, AutoTick, AutoTickInputs};
    use tempo_core::sim_physics::{SimPhysics, SimPhysicsConfig};
    let legs = [leg(10.0, &[], serde_json::json!([lock(0.1), key(0.9)]))];
    let mut route: serde_json::Value = serde_json::from_str(&route_json(&legs)).unwrap();
    route["config"]["replan"]["enabled"] = serde_json::json!(true);
    let mut rt = runtime(&route.to_string());
    let sim_at = |pose| {
        SimPhysics::new(
            pose,
            SimPhysicsConfig {
                tick_s: TICK_S,
                motor_lag_tau_s: 0.0,
                accel_limit_mps2: 0.0,
                odom_sigma_xy_m: 0.0,
                odom_sigma_theta_rad: 0.0,
                loop_jitter_sigma_s: 0.0,
                seed: 7,
            },
        )
    };
    let mut pose = rt.runtime_start_pose();
    let mut sim = sim_at(pose);
    let (mut t, mut shoved) = (0.0, false);
    let mut after = Vec::new();
    while t < 30.0 && !rt.is_complete() {
        if !shoved && pose.x_m > 4.0 {
            shoved = true;
            pose.y_m += 0.4;
            pose.theta_rad += 0.3;
            sim = sim_at(pose);
        }
        let cmd = loop {
            match rt.tick(pose, t, AutoTickInputs::default()) {
                AutoTick::Command(cmd) => break cmd,
                AutoTick::NeedsFreshInputs => continue,
            }
        };
        if rt.phase() == AutoPhase::Driving {
            if let Some(target) = rt.current_segment_target() {
                if (pose.x_m - target.x_m).hypot_p(pose.y_m - target.y_m) <= 0.05 {
                    rt.notify_segment_arrived_by_tolerance(t);
                }
            }
        } else if matches!(rt.phase(), AutoPhase::PreBlocking | AutoPhase::PostBlocking) {
            rt.notify_blocking_done(t);
        }
        if shoved {
            after.push(pose);
        }
        pose = sim.step(cmd).reported_pose;
        t += TICK_S;
    }
    assert!(rt.is_complete());
    let before_key = after
        .iter()
        .filter(|p| p.x_m > 7.0 && p.x_m < 9.0)
        .map(|p| p.theta_rad.abs())
        .fold(0.0, f64::max);
    assert!(
        before_key < 0.03,
        "the robot still holds the twist: {before_key}"
    );
}

/// An aim that retires before a Lock hands back to the plan at its turn-rate
/// cap; a Lock reached mid-slew freezes the heading the robot has there, not
/// the plan's heading and not the aim's.
#[test]
fn a_lock_reached_mid_slew_freezes_the_heading_the_robot_has() {
    let mut aimed = leg(10.0, &[], serde_json::json!([lock(0.3), key(0.7)]));
    aimed.aims = serde_json::json!([{
        "kind": "TOWARD_POINT", "x": 6.0, "y": 7.0,
        "atFraction": 0.0, "untilFraction": 0.2, "turnRateRadS": 0.5
    }]);
    let mut rt = runtime(&route_json(&[aimed]));
    let mut poses = Vec::new();
    drive(&mut rt, |_, pose| poses.push(pose));
    // Locked from x = 4.4 to x = 7.6 (of 2..10); the slew back from the aim
    // has not reached the planned 0 rad by then.
    let held = poses.iter().find(|p| p.x_m > 4.6).unwrap().theta_rad;
    assert!(held.abs() > 0.05, "the slew had already finished: {held}");
    assert!(swing_inside(&poses, (4.6, 7.4)) < 0.02);
    let end = poses.last().unwrap().theta_rad;
    assert!(
        end.abs() < 0.06,
        "the plan's heading returns after the Key: {end}"
    );
}

/// A field with a 1.1 m slot through a wall at y = 4 and a 2 m gap above
/// the wall.
fn slot_pack() -> Arc<tempo_core::field::GamePack> {
    Arc::new(
        parse_game_pack(
            r#"
[meta]
name = "Slot"
year = 2026
version = 1
[field]
lengthM = 12
widthM = 8
origin = "alwaysBlue"
symmetry = "none"
[[obstacles]]
id = "lower"
shape = "rectangle"
minM = [5, 0]
maxM = [7, 3.45]
[[obstacles]]
id = "upper"
shape = "rectangle"
minM = [5, 4.55]
maxM = [7, 6]
"#,
        )
        .unwrap(),
    )
}

/// A 1.1 x 0.9 m body fits the slot facing along it but cannot turn there.
/// Under a Lock it passes the slot holding its heading; the same leg without
/// one turns as it drives and takes the longer way round above the wall.
#[test]
fn a_locked_slot_route_passes_where_the_unlocked_one_routes_around() {
    let mut cfg = config(
        slot_pack(),
        Point2d::new(10.0, 4.0),
        std::f64::consts::FRAC_PI_2,
    );
    cfg.robot_footprint = square(0.55, 0.45);
    cfg.robot_radius_m = cfg.robot_footprint.as_ref().unwrap().circumradius_m();
    let start = Point2d::new(2.0, 4.0);
    let through_slot = |plan: &Trajectory| {
        (0..=2000).any(|i| {
            let p = plan.sample(plan.duration_s() * i as f64 / 2000.0).position;
            p.x_m > 5.5 && p.x_m < 6.5 && p.y_m < 4.55
        })
    };
    let unlocked = Replanner::plan_route(&cfg, start).expect("the unlocked leg routes around");
    assert!(!through_slot(&unlocked));
    assert!(least_clearance(&cfg, &unlocked, 4000) > -1e-6);
    let mut locked = cfg.clone();
    locked.heading.rotation_locks = vec![tempo_core::rotation_locks::LockSpan {
        from: 0.0,
        to: 0.75,
        entered_locked: false,
    }];
    let plan = Replanner::plan_route(&locked, start).expect("the locked leg passes the slot");
    assert!(through_slot(&plan));
    assert!(plan.duration_s() < unlocked.duration_s());
    assert!(least_clearance(&locked, &plan, 4000) > -1e-6);
    let total = plan.arc_length_m();
    for i in 0..=2000 {
        let t = plan.duration_s() * i as f64 / 2000.0;
        if plan.arc_at(t) < 0.75 * total {
            assert!(
                plan.angular_velocity_at(t).abs() < 1e-9,
                "turn inside the lock at {t}"
            );
        }
    }
    let end = plan.sample(plan.duration_s()).target_heading_rad;
    assert!(wrap_pi(end - std::f64::consts::FRAC_PI_2).abs() < 1e-9);
    assert_eq!(plan.narrow_turn_warning(), None);
}

/// The warning texts are the ones the bindings and the editor read.
#[test]
fn warning_texts_match_the_shared_fixture() {
    use tempo_core::rotation_locks::LockWarning;
    let fixture: serde_json::Value = serde_json::from_str(
        &std::fs::read_to_string(concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/../../tests/fixtures/api/rotationLocks.json"
        ))
        .unwrap(),
    )
    .unwrap();
    let warnings = &fixture["warnings"];
    for warning in [
        LockWarning::HeadingIgnored,
        LockWarning::AimIgnored,
        LockWarning::NeverReleased,
    ] {
        let template = warnings[warning.key()].as_str().unwrap();
        assert_eq!(warning.message(3), template.replace("{leg}", "3"));
    }
    use tempo_core::trajectory::NarrowTurnWarning;
    let template = warnings["lockSlowed"].as_str().unwrap();
    assert_eq!(
        NarrowTurnWarning::LockSlowed.message(2),
        template.replace("{leg}", "2")
    );
}

/// A leg entered locked at full speed, whose turn after the Key cannot fit
/// at the speed it carries out, slows to a stop at its end rather than turn
/// inside the Lock, and says so.
#[test]
fn a_locked_leg_slows_its_exit_before_turning_inside_the_lock() {
    let mut cfg = config(open_pack(), Point2d::new(11.0, 4.0), 1.5);
    cfg.robot_footprint = square(0.3, 0.3);
    cfg.robot_radius_m = 0.45;
    cfg.heading.start_heading_rad = 0.8;
    cfg.heading.max_angular_velocity_rad_s = 3.0;
    cfg.heading.max_angular_acceleration_rad_s2 = 6.0;
    cfg.constraints.max_velocity_mps = 3.0;
    cfg.constraints.max_acceleration_mps2 = 3.0;
    cfg.constraints.start_velocity_mps = 3.0;
    cfg.constraints.end_velocity_mps = 3.0;
    cfg.boundary_tangents = [
        Some(tempo_core::spline::Vector2d::new(3.0, 0.0)),
        Some(tempo_core::spline::Vector2d::new(2.0, 0.0)),
    ];
    cfg.heading.rotation_locks = vec![tempo_core::rotation_locks::LockSpan {
        from: 0.0,
        to: 0.4,
        entered_locked: true,
    }];
    let plan = Replanner::plan_route(&cfg, Point2d::new(8.0, 4.0)).expect("plan");
    assert_eq!(
        plan.narrow_turn_warning(),
        Some(tempo_core::trajectory::NarrowTurnWarning::LockSlowed)
    );
    assert!(plan.sample(plan.duration_s()).velocity.magnitude() < 3.0 - 1e-6);
    assert!(plan.sample(0.0).velocity.magnitude() > 2.9);
    let total = plan.arc_length_m();
    for i in 0..=2000 {
        let t = plan.duration_s() * i as f64 / 2000.0;
        if plan.arc_at(t) < 0.4 * total {
            assert!(
                plan.angular_velocity_at(t).abs() < 1e-9,
                "turn inside the lock at {t}"
            );
        }
    }
    let end = plan.sample(plan.duration_s()).target_heading_rad;
    assert!((end - 1.5).abs() < 1e-9);
}

/// A corridor 1.1 m wide through a wall at x = 4..6 on a 12 x 4 m field.
fn corridor_pack() -> Arc<tempo_core::field::GamePack> {
    Arc::new(
        parse_game_pack(
            r#"
[meta]
name = "Corridor"
year = 2026
version = 1
[field]
lengthM = 12
widthM = 4
origin = "alwaysBlue"
symmetry = "none"
[[obstacles]]
id = "lower"
shape = "rectangle"
minM = [4, 0]
maxM = [6, 1.45]
[[obstacles]]
id = "upper"
shape = "rectangle"
minM = [4, 2.55]
maxM = [6, 4]
"#,
        )
        .unwrap(),
    )
}

/// A 0.9 m square fits the corridor facing along it or across it but cannot
/// turn inside it, and must face across it by the middle. A Lock carried in
/// from the leg before holds the start heading until 30% of the way, which
/// leaves no room to turn before the corridor: that Lock cannot be held, and
/// the leg has no route rather than a plan that turns inside the Lock.
#[test]
fn a_lock_that_cannot_be_held_leaves_the_leg_without_a_route() {
    let start = Point2d::new(2.0, 2.0);
    let mut cfg = config(
        corridor_pack(),
        Point2d::new(8.0, 2.0),
        std::f64::consts::FRAC_PI_2,
    );
    cfg.robot_footprint = square(0.45, 0.45);
    cfg.robot_radius_m = cfg.robot_footprint.as_ref().unwrap().circumradius_m();
    cfg.heading.keyframes[0].at_fraction = 0.5;
    cfg.heading.no_narrow_turns = true;
    let held = Replanner::plan_route(&cfg, start).expect("the leg turns before the corridor");
    assert_eq!(held.narrow_turn_warning(), None);
    let mut locked = cfg.clone();
    locked.heading.rotation_locks = vec![
        tempo_core::rotation_locks::LockSpan {
            from: 0.0,
            to: 0.3,
            entered_locked: true,
        },
        tempo_core::rotation_locks::LockSpan {
            from: 0.85,
            to: 1.0,
            entered_locked: false,
        },
    ];
    assert!(
        Replanner::plan_route(&locked, start).is_none(),
        "a Lock that cannot be held is never released"
    );
}

/// A Lock late on a leg leaves the rest of the leg as the unlocked leg plans
/// it: the same path, and turning inside the trench where the unlocked leg
/// turns, with no hold the Lock did not ask for.
#[test]
fn a_late_lock_leaves_the_rest_of_the_leg_unchanged() {
    let start = Point2d::new(2.5, 7.35);
    let mut cfg = config(
        shipped_pack(),
        Point2d::new(6.3, 7.35),
        std::f64::consts::FRAC_PI_2,
    );
    cfg.heading.keyframes[0].at_fraction = 0.8;
    let unlocked = Replanner::plan_route(&cfg, start).expect("unlocked");
    let mut locked = cfg.clone();
    locked.heading.rotation_locks = vec![tempo_core::rotation_locks::LockSpan {
        from: 0.9,
        to: 1.0,
        entered_locked: false,
    }];
    let plan = Replanner::plan_route(&locked, start).expect("locked");
    assert_eq!(plan.narrow_turn_warning(), None);
    assert!((plan.arc_length_m() - unlocked.arc_length_m()).abs() < 1e-9);
    let at_fraction = |plan: &Trajectory, fraction: f64| {
        let target = fraction * plan.arc_length_m();
        let (mut lo, mut hi) = (0.0, plan.duration_s());
        for _ in 0..60 {
            let mid = 0.5 * (lo + hi);
            if plan.arc_at(mid) < target {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        plan.sample(hi).position
    };
    for i in 0..=40 {
        let f = 0.85 * i as f64 / 40.0;
        let (a, b) = (at_fraction(&plan, f), at_fraction(&unlocked, f));
        assert!(
            (a.x_m - b.x_m).hypot_p(a.y_m - b.y_m) < 1e-6,
            "paths part at {f}"
        );
    }
    let turns_in_trench = |plan: &Trajectory| {
        (0..=2000).any(|i| {
            let t = plan.duration_s() * i as f64 / 2000.0;
            let x = plan.sample(t).position.x_m;
            (4.1..5.1).contains(&x) && plan.angular_velocity_at(t).abs() > 0.1
        })
    };
    assert!(turns_in_trench(&unlocked));
    assert!(turns_in_trench(&plan));
}

/// A 10 m leg along y = 4 of the open field for a robot limited to 5.061 m/s,
/// 8.819 m/s^2, 12.83 rad/s and 30.6 rad/s^2, entered at `entry` m/s facing
/// 0 rad: rotation targets `first` and `second` as `(fraction, heading)`, a
/// Lock from `lock` to `key`, and 0.7127 rad at its end.
fn targeted_locked_leg(
    entry: f64,
    first: (f64, f64),
    second: (f64, f64),
    lock: f64,
    key: f64,
) -> ReplannerConfig {
    let mut cfg = config(open_pack(), Point2d::new(12.0, 4.0), 0.7127);
    cfg.robot_footprint = square(0.413, 0.413);
    cfg.robot_radius_m = cfg.robot_footprint.as_ref().unwrap().circumradius_m();
    cfg.heading.max_angular_velocity_rad_s = 12.8279;
    cfg.heading.max_angular_acceleration_rad_s2 = 30.6012;
    cfg.constraints.max_velocity_mps = 5.061;
    cfg.constraints.max_acceleration_mps2 = 8.819;
    cfg.constraints.max_centripetal_mps2 = 8.819;
    cfg.constraints.start_velocity_mps = entry;
    cfg.constraints.end_velocity_mps = 0.0;
    let end = cfg.heading.keyframes.pop().unwrap();
    for (at_fraction, angle_rad) in [first, second] {
        cfg.heading.keyframes.push(RotationKeyframe {
            at_fraction,
            angle_rad,
            ..end
        });
    }
    cfg.heading.keyframes.push(end);
    cfg.heading.rotation_locks = vec![tempo_core::rotation_locks::LockSpan {
        from: lock,
        to: key,
        entered_locked: false,
    }];
    cfg
}

/// `plan` enters at the speed `cfg` names, holds its Lock, and has each
/// heading outside the Lock by the fraction of the path it is due at.
fn assert_turns_on_time(cfg: &ReplannerConfig, plan: &Trajectory, case: &str) {
    let entry = plan.sample(0.0).velocity.magnitude();
    assert!(
        (entry - cfg.constraints.start_velocity_mps).abs() < 1e-6,
        "{case}: enters at {entry} m/s"
    );
    holds_inside(plan, &cfg.heading.rotation_locks);
    for frame in &cfg.heading.keyframes {
        if cfg
            .heading
            .rotation_locks
            .iter()
            .any(|span| span.holds(frame.at_fraction))
        {
            continue;
        }
        let due = plan.time_at_distance_fraction(frame.at_fraction);
        let heading = plan.sample(due).target_heading_rad;
        assert!(
            wrap_pi(heading - frame.angle_rad).abs() < 1e-6,
            "{case}: faces {heading} rad at {} of the path, due {} rad",
            frame.at_fraction,
            frame.angle_rad
        );
    }
}

/// A leg entered at 4.229 m/s reaches a rotation target 1.7 m along it in
/// 0.34 s, and the turn of 2.36 rad to it takes 0.56 s. With a Lock later
/// on the leg, the robot brakes from its entry speed for the turn and still
/// enters at that speed; stopping where it could still regain its top speed
/// by the target, 0.3 m in, would need an entry at 2.2 m/s.
#[test]
fn a_locked_leg_entered_at_speed_brakes_for_a_turn_before_its_first_target() {
    let cfg = targeted_locked_leg(4.229, (0.1695, -2.3603), (0.4669, 0.0), 0.5037, 0.8304);
    let plan = Replanner::plan_route(&cfg, Point2d::new(2.0, 4.0)).expect("plan");
    assert_turns_on_time(&cfg, &plan, "entered at speed");
    let turned = plan.time_at_distance_fraction(0.1695);
    assert!(turned > 0.55, "reaches the first target after {turned} s");
    let mut unlocked = cfg.clone();
    unlocked.heading.rotation_locks.clear();
    let unlocked = Replanner::plan_route(&unlocked, Point2d::new(2.0, 4.0)).expect("unlocked");
    assert!(plan.duration_s() < unlocked.duration_s() + 1.0);
}

/// Two rotation targets and a Lock placed along the same leg, from 1 cm of
/// path apart, less than the 20 cm between the plan's samples, to 4.5 m,
/// on the plan's samples (every 2% of the path) and between them:
/// every placement has a plan from rest, and every placement whose first
/// target lies past the robot's braking distance has one entered at
/// 4.229 m/s. Each plan turns to every heading by where it is due, slowing
/// or stopping where the turn takes longer than the drive there.
#[test]
fn rotation_targets_and_a_lock_plan_wherever_they_sit_on_a_leg() {
    let mut planned = 0;
    for entry in [0.0, 4.229] {
        for first in [0.05, 0.1, 0.1695, 0.2, 0.3] {
            if entry > 0.0 && first < 0.15 {
                continue;
            }
            for gap in [0.001, 0.003, 0.02, 0.04, 0.12, 0.2974, 0.45] {
                for angle in [0.0, 1.5, 3.0, -2.3603] {
                    for lock_gap in [-0.1, 0.001, 0.02, 0.0368, 0.06, 0.2] {
                        let second: f64 = first + gap;
                        let lock: f64 = second + lock_gap;
                        if second > 0.9 || !(0.02..0.9).contains(&lock) {
                            continue;
                        }
                        for key in [lock + 0.002, lock + 0.02, lock + 0.04, 0.8304, 1.0] {
                            if key <= lock {
                                continue;
                            }
                            let case = format!(
                                "entry {entry}, targets {first} and ({second}, {angle}), \
                                 lock {lock} to {key}"
                            );
                            let cfg = targeted_locked_leg(
                                entry,
                                (first, -2.3603),
                                (second, angle),
                                lock,
                                key,
                            );
                            let plan = Replanner::plan_route(&cfg, Point2d::new(2.0, 4.0))
                                .unwrap_or_else(|| panic!("{case}: no plan"));
                            assert_turns_on_time(&cfg, &plan, &case);
                            planned += 1;
                        }
                    }
                }
            }
        }
    }
    assert!(planned > 1500, "{planned} placements planned");
}

/// A leg along y = 4 of the open field from x = 2 to `end_x`, facing 0 rad,
/// for a robot limited to `speed` m/s, 2 m/s^2, 1 rad/s and 10 rad/s^2,
/// entered at `speed` and left at `exit` m/s, with the rotation `targets`
/// as `(fraction, heading)` and a Lock from `lock` to `key`.
fn slow_turning_leg(
    end_x: f64,
    speed: f64,
    exit: f64,
    targets: &[(f64, f64)],
    (lock, key): (f64, f64),
) -> ReplannerConfig {
    let mut cfg = config(open_pack(), Point2d::new(end_x, 4.0), 0.0);
    cfg.robot_footprint = square(0.3, 0.3);
    cfg.robot_radius_m = cfg.robot_footprint.as_ref().unwrap().circumradius_m();
    cfg.heading.max_angular_velocity_rad_s = 1.0;
    cfg.heading.max_angular_acceleration_rad_s2 = 10.0;
    cfg.constraints.max_velocity_mps = speed;
    cfg.constraints.max_acceleration_mps2 = 2.0;
    cfg.constraints.start_velocity_mps = speed;
    cfg.constraints.end_velocity_mps = exit;
    let end = cfg.heading.keyframes.pop().unwrap();
    cfg.heading.keyframes = targets
        .iter()
        .map(|&(at_fraction, angle_rad)| RotationKeyframe {
            at_fraction,
            angle_rad,
            ..end
        })
        .collect();
    cfg.heading.rotation_locks = vec![tempo_core::rotation_locks::LockSpan {
        from: lock,
        to: key,
        entered_locked: false,
    }];
    cfg
}

/// A 4.6 m leg entered and left at 3 m/s turns half a turn by 94% of the
/// way, which takes 3.2 s at 1 rad/s. The robot can stop for it only at the
/// leg's middle: it brakes from 3 m/s in 2.25 m and regains 3 m/s in the
/// 2.25 m after. The plan stops there and keeps both speeds, with no
/// warning that the leg slowed to rest at its end.
#[test]
fn a_locked_leg_stops_at_the_one_sample_that_keeps_both_its_end_speeds() {
    let cfg = slow_turning_leg(6.6, 3.0, 3.0, &[(0.94, std::f64::consts::PI)], (0.96, 1.0));
    let plan = Replanner::plan_route(&cfg, Point2d::new(2.0, 4.0)).expect("plan");
    assert_eq!(plan.narrow_turn_warning(), None);
    assert!((plan.sample(plan.duration_s()).velocity.magnitude() - 3.0).abs() < 1e-6);
    assert_turns_on_time(&cfg, &plan, "one stop");
}

/// A 6 m leg entered at 2 m/s turns half a turn by 20% of the way and back
/// by 22%, one sample of the plan later, each turn 3.2 s long: the robot
/// stops for each, and the two stops stand a sample apart on a grid with a
/// sample between the plan's.
#[test]
fn a_locked_leg_stops_twice_for_headings_due_on_neighbouring_samples() {
    let cfg = slow_turning_leg(
        8.0,
        2.0,
        0.0,
        &[(0.20, std::f64::consts::PI), (0.22, 0.0)],
        (0.30, 0.80),
    );
    let plan = Replanner::plan_route(&cfg, Point2d::new(2.0, 4.0)).expect("plan");
    assert_turns_on_time(&cfg, &plan, "two stops");
}

/// Planning time of locked legs beside the same legs unlocked: 101 uncached
/// plans each, p50 and p95 in microseconds. Run with
/// `cargo test --release -p tempo-core --test rotation_locks locked_leg_planning_time -- --ignored --nocapture`.
#[test]
#[ignore]
fn locked_leg_planning_time() {
    let span = |from: f64, to: f64| tempo_core::rotation_locks::LockSpan {
        from,
        to,
        entered_locked: false,
    };
    let trench = config(
        shipped_pack(),
        Point2d::new(6.3, 7.35),
        std::f64::consts::FRAC_PI_2,
    );
    let mut slot = config(
        slot_pack(),
        Point2d::new(10.0, 4.0),
        std::f64::consts::FRAC_PI_2,
    );
    slot.robot_footprint = square(0.55, 0.45);
    slot.robot_radius_m = slot.robot_footprint.as_ref().unwrap().circumradius_m();
    let cases: [(&str, ReplannerConfig, Point2d, Vec<_>); 4] = [
        (
            "trench",
            trench.clone(),
            Point2d::new(2.5, 7.35),
            vec![span(0.1, 0.8)],
        ),
        (
            "trench late",
            trench,
            Point2d::new(2.5, 7.35),
            vec![span(0.9, 1.0)],
        ),
        ("slot", slot, Point2d::new(2.0, 4.0), vec![span(0.0, 0.75)]),
        (
            "open, two locks",
            config(open_pack(), Point2d::new(12.0, 4.0), 1.2),
            Point2d::new(2.0, 4.0),
            vec![span(0.1, 0.3), span(0.6, 0.8)],
        ),
    ];
    for (name, unlocked, start, spans) in cases {
        let mut locked = unlocked.clone();
        locked.heading.rotation_locks = spans;
        for (label, cfg) in [("unlocked", &unlocked), ("locked", &locked)] {
            let mut times: Vec<f64> = (0..101)
                .map(|_| {
                    let begin = std::time::Instant::now();
                    std::hint::black_box(Replanner::plan_route(cfg, start));
                    begin.elapsed().as_secs_f64() * 1e6
                })
                .collect();
            times.sort_by(f64::total_cmp);
            eprintln!(
                "{name:16} {label:8} p50 {:9.1} us  p95 {:9.1} us",
                times[50], times[95]
            );
        }
    }
}
