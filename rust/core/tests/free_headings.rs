//! Legs whose waypoint names no heading (`freeHeading`): with nothing later
//! requiring a heading they drive exactly as holding legs do; before a
//! waypoint heading they start the turn at the first free leg; a held leg
//! ends the free stretch; a differential drive is unchanged; a mecanum drive
//! turns to face its travel.

#![allow(clippy::disallowed_methods)]

use std::sync::Arc;

use serde_json::{json, Value};
use tempo_core::auto_runtime::{route_from_json, AutoPhase, AutoRuntime, AutoTick, AutoTickInputs};
use tempo_core::field::{parse_game_pack, wrap_pi, Alliance, GamePack, Pose2d};
use tempo_core::sim_physics::{SimPhysics, SimPhysicsConfig};

const TICK_S: f64 = 0.02;

fn pack() -> Arc<GamePack> {
    let toml = std::fs::read_to_string(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../tests/fixtures/planning/fields/rebuilt2026Legacy.toml"
    ))
    .expect("read rebuilt2026Legacy.toml");
    Arc::new(parse_game_pack(&toml).expect("pack parses"))
}

/// The recorded three-leg route: start (1.5, 6.5) facing 0, then (2.5, 5.0),
/// (2.5, 2.5) and (1.8, 1.5), flowing through both waypoints, with every leg
/// holding its heading.
fn three_legs() -> Value {
    let path = concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../tests/fixtures/sequencing/mergedThree.route.json"
    );
    let mut route: Value =
        serde_json::from_str(&std::fs::read_to_string(path).expect("route")).unwrap();
    for segment in route["segments"].as_array_mut().unwrap() {
        segment["rotation"]
            .as_object_mut()
            .unwrap()
            .remove("freeHeading");
    }
    route
}

fn set_free(route: &mut Value, legs: &[usize]) {
    for &leg in legs {
        route["segments"][leg]["rotation"]["freeHeading"] = json!(true);
    }
}

fn runtime(route: &Value) -> AutoRuntime {
    let (mut config, start, segments) = route_from_json(&route.to_string()).expect("parses");
    config.planning_mode = tempo_core::auto_runtime::PlanningMode::Replay;
    AutoRuntime::new(pack(), config, start, segments, Alliance::Blue)
}

/// What one drive commanded, tick by tick, and the heading the robot had
/// when the runtime moved on to each leg.
struct Run {
    commands: Vec<[f64; 3]>,
    /// `(time, commanded heading)` on every driving tick
    references: Vec<(f64, f64)>,
    leg_start_headings: Vec<f64>,
    final_pose: Pose2d,
    seconds: f64,
}

fn drive(rt: &mut AutoRuntime) -> Run {
    let start = rt.runtime_start_pose();
    drive_from(rt, start)
}

/// [`drive`] with the robot placed at `start` rather than the route's own
/// start. The commanded heading of every driving tick goes to `references`.
fn drive_from(rt: &mut AutoRuntime, start: Pose2d) -> Run {
    let mut sim = SimPhysics::new(
        start,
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
    let mut pose = start;
    let mut t = 0.0;
    let mut commands = Vec::new();
    let mut references = Vec::new();
    let mut leg_start_headings = vec![pose.theta_rad];
    let mut leg = 0;
    // A robot runtime's leg start holds until a worker lands its plan, each
    // tick waiting on it for its share of the loop, and the robot slows to
    // rest meanwhile. Only the ticks that drive count toward the drive's
    // length, so the drive ends where its plans take it however long the
    // workers take to land them.
    let mut driven_s = 0.0;
    while driven_s < 20.0 && !rt.is_complete() {
        let cmd = loop {
            match rt.tick(pose, t, AutoTickInputs::default()) {
                AutoTick::Command(cmd) => break cmd,
                AutoTick::NeedsFreshInputs => continue,
            }
        };
        if rt.phase() == AutoPhase::Driving {
            if let Some(target) = rt.current_segment_target() {
                if (pose.x_m - target.x_m).hypot(pose.y_m - target.y_m) <= 0.05 {
                    rt.notify_segment_arrived_by_tolerance(t);
                }
            }
        } else if matches!(rt.phase(), AutoPhase::PreBlocking | AutoPhase::PostBlocking) {
            rt.notify_blocking_done(t);
        }
        if rt.current_segment_index() != leg {
            leg = rt.current_segment_index();
            leg_start_headings.push(pose.theta_rad);
        }
        commands.push([cmd.vx_mps, cmd.vy_mps, cmd.omega_rad_ps]);
        if rt.phase() == AutoPhase::Driving {
            if let Some(reference) = rt.expected_pose(t) {
                references.push((t, reference.theta_rad));
            }
        }
        if !rt.holding_for_plan() {
            driven_s += TICK_S;
        }
        pose = sim.step(cmd).reported_pose;
        t += TICK_S;
    }
    Run {
        commands,
        references,
        leg_start_headings,
        final_pose: pose,
        seconds: t,
    }
}

fn bits(run: &Run) -> Vec<[u64; 3]> {
    run.commands
        .iter()
        .map(|c| [c[0].to_bits(), c[1].to_bits(), c[2].to_bits()])
        .collect()
}

#[test]
fn free_legs_that_nothing_later_requires_drive_exactly_as_holding_legs() {
    let held = three_legs();
    let mut free = held.clone();
    set_free(&mut free, &[0, 1, 2]);
    let held_run = drive(&mut runtime(&held));
    let free_run = drive(&mut runtime(&free));
    assert_eq!(bits(&held_run), bits(&free_run));
}

#[test]
fn free_legs_start_the_turn_toward_the_next_waypoint_heading() {
    let mut held = three_legs();
    held["segments"][2]["rotation"]["keyframes"] = json!([[1.0, 1.5, null]]);
    let mut free = held.clone();
    set_free(&mut free, &[0, 1]);
    let held_run = drive(&mut runtime(&held));
    let free_run = drive(&mut runtime(&free));
    // the drive ends on its position tolerance; the free route, having
    // turned for longer, ends no farther from the waypoint heading
    let short = |run: &Run| wrap_pi(run.final_pose.theta_rad - 1.5).abs();
    assert!(short(&free_run) <= short(&held_run) + 1e-3);
    assert!(short(&free_run) < 0.1, "{}", free_run.final_pose.theta_rad);
    // the held route holds 0 to its last leg; the free one is already
    // turning when it passes the first waypoint
    assert!(held_run.leg_start_headings.iter().all(|h| h.abs() < 0.05));
    let at_first = free_run.leg_start_headings[1];
    assert!(
        at_first > 0.2,
        "turning by the first waypoint, got {at_first}"
    );
    assert!(
        free_run.seconds <= held_run.seconds + 1e-9,
        "{} s free against {} s held",
        free_run.seconds,
        held_run.seconds
    );
}

#[test]
fn free_legs_planned_apart_split_the_turn_and_each_arrives_on_its_share() {
    let mut route = three_legs();
    route["segments"][1]["junction"] = json!({"type": "stop"});
    route["segments"][2]["junction"] = json!({"type": "stop"});
    route["segments"][2]["rotation"]["keyframes"] = json!([[1.0, 1.5, null]]);
    set_free(&mut route, &[0, 1]);
    let run = drive(&mut runtime(&route));
    let headings = &run.leg_start_headings;
    assert_eq!(headings.len(), 3);
    // straight-line shares of the distance: 1.80, 2.50 and 1.22 m
    let first = (1.0f64.hypot(1.5)) / (1.0f64.hypot(1.5) + 2.5 + 0.7f64.hypot(1.0));
    let second = (1.0f64.hypot(1.5) + 2.5) / (1.0f64.hypot(1.5) + 2.5 + 0.7f64.hypot(1.0));
    assert!((headings[1] - 1.5 * first).abs() < 0.06, "{headings:?}");
    assert!((headings[2] - 1.5 * second).abs() < 0.06, "{headings:?}");
    assert!(wrap_pi(run.final_pose.theta_rad - 1.5).abs() < 0.06);
}

#[test]
fn a_locked_leg_ends_the_free_stretch_and_the_free_legs_before_it_hold() {
    let mut route = three_legs();
    route["segments"][1]["rotationLocks"] =
        json!([{"at": 0.2, "kind": "lock"}, {"at": 0.8, "kind": "key"}]);
    route["segments"][2]["rotation"]["keyframes"] = json!([[1.0, 1.0, null]]);
    set_free(&mut route, &[0, 1]);
    let run = drive(&mut runtime(&route));
    assert!(
        run.leg_start_headings[1].abs() < 0.05,
        "{:?}",
        run.leg_start_headings
    );
}

#[test]
fn a_differential_drive_drives_free_legs_unchanged() {
    let mut held = three_legs();
    for leg in 0..3 {
        held["segments"][leg]["followBase"] = json!("DIFFERENTIAL");
        held["segments"][leg]["followTrackM"] = json!(0.6);
        held["segments"][leg]["rotation"]["faceTravel"] = json!(true);
    }
    let mut free = held.clone();
    set_free(&mut free, &[0, 1, 2]);
    assert_eq!(
        bits(&drive(&mut runtime(&held))),
        bits(&drive(&mut runtime(&free)))
    );
}

#[test]
fn a_mecanum_free_leg_turns_to_face_its_travel() {
    let mut route = three_legs();
    route["config"]["mecanum"] = json!({"strafeEfficiency": 0.8, "turnRadiusM": 0.6});
    route["segments"] = json!([route["segments"][1].clone()]);
    route["segments"][0]
        .as_object_mut()
        .unwrap()
        .remove("junction");
    route["startPose"] = json!([2.5, 6.5, 0.3]);
    route["segments"][0]["rotation"]["startHeadingRad"] = json!(0.3);
    set_free(&mut route, &[0]);
    let run = drive(&mut runtime(&route));
    // driving -y: backing along it, facing +pi/2, is nearer to 0.3 than -pi/2
    assert!(
        wrap_pi(run.final_pose.theta_rad - std::f64::consts::FRAC_PI_2).abs() < 0.06,
        "faces its travel, got {}",
        run.final_pose.theta_rad
    );
}

/// A 1.1 m corridor through a wall that spans the whole 12 x 4 m field.
fn corridor_pack() -> Arc<GamePack> {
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

/// A 0.9 m square passes the corridor holding its heading but cannot turn
/// inside it, and there is no way round. A required turn across the leg is
/// made outside the corridor, which the robot passes at one heading; the
/// same turn chosen for a waypoint that names no heading holds its start
/// heading instead.
#[test]
fn a_chosen_turn_that_fits_no_corridor_holds_instead() {
    use tempo_core::field::{Point2d, RobotExtension, RobotFootprint};
    use tempo_core::follower::{FollowerGains, FollowerKind};
    use tempo_core::replanner::{ReplanSettings, Replanner, ReplannerConfig};
    use tempo_core::rotation::{HeadingSpec, RotationKeyframe};
    use tempo_core::spline::SegmentMode;
    use tempo_core::trajectory::TrajectoryConstraints;
    let footprint = RobotFootprint::new(
        vec![
            Point2d::new(-0.45, -0.45),
            Point2d::new(0.45, -0.45),
            Point2d::new(0.45, 0.45),
            Point2d::new(-0.45, 0.45),
        ],
        RobotExtension::none(),
    );
    let mut heading = HeadingSpec::hold(0.0).with_max_angular_velocity(2.0);
    heading.keyframes.push(RotationKeyframe {
        at_fraction: 1.0,
        angle_rad: std::f64::consts::FRAC_PI_4,
        max_turn_rate_rad_s: None,
        max_turn_acceleration_rad_s2: None,
    });
    let required = ReplannerConfig {
        obstacle_margin_m: 0.0,
        pack: corridor_pack(),
        alliance: Alliance::Blue,
        robot_radius_m: footprint.as_ref().unwrap().circumradius_m(),
        robot_footprint: footprint,
        constraints: TrajectoryConstraints::defaults(),
        gains: FollowerGains::defaults(),
        heading,
        end_position: Point2d::new(8.0, 2.0),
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
    };
    let start = Point2d::new(2.0, 2.0);
    let turned = Replanner::plan_route(&required, start).expect("the turn is made in the open");
    let mut inside = Vec::new();
    for i in 0..=1000 {
        let sample = turned.sample(turned.duration_s() * f64::from(i) / 1000.0);
        // the outline reaches 0.64 m from its center at its widest
        if (3.36..=6.64).contains(&sample.position.x_m) {
            inside.push(sample.target_heading_rad);
        }
    }
    assert!(inside.len() > 100);
    assert!(inside.windows(2).all(|pair| pair[0] == pair[1]));
    let end = turned.sample(turned.duration_s());
    assert!((end.target_heading_rad - std::f64::consts::FRAC_PI_4).abs() < 1e-9);
    let mut chosen = required.clone();
    chosen.heading.free_heading = true;
    let plan = Replanner::plan_route(&chosen, start).expect("holding passes the corridor");
    for i in 0..=100 {
        let t = plan.duration_s() * i as f64 / 100.0;
        assert_eq!(plan.sample(t).target_heading_rad, 0.0);
    }
}

/// The largest change of the commanded heading between two driving ticks.
fn largest_reference_step(run: &Run) -> f64 {
    run.references
        .windows(2)
        .map(|pair| wrap_pi(pair[1].1 - pair[0].1).abs())
        .fold(0.0, f64::max)
}

/// The corridor route on the corridor field with a 0.9 m square robot and
/// the default configuration (no angular acceleration limit): a free leg
/// through the corridor, then a leg whose waypoint faces +y. The free leg's
/// share of the turn cannot be made inside the corridor, so it holds.
fn corridor_route() -> Value {
    let mut route = three_legs();
    route["config"]["footprint"] =
        json!([[-0.45, -0.45], [0.45, -0.45], [0.45, 0.45], [-0.45, 0.45]]);
    route["config"]["footprintPlainCircle"] = json!(false);
    route["config"]["robotRadiusM"] = json!(0.45f64.hypot(0.45));
    route["startPose"] = json!([2.0, 2.0, 0.0]);
    let free = route["segments"][0].clone();
    let mut fixed = route["segments"][1].clone();
    let mut free = free;
    free["target"] = json!([8.0, 2.0]);
    free["rotation"]["freeHeading"] = json!(true);
    fixed["target"] = json!([8.0, 3.0]);
    fixed["junction"] = json!({"type": "stop"});
    fixed["rotation"]["keyframes"] = json!([[1.0, std::f64::consts::FRAC_PI_2, null]]);
    route["segments"] = json!([free, fixed]);
    route
}

fn corridor_runtime(route: &Value, mode: tempo_core::auto_runtime::PlanningMode) -> AutoRuntime {
    let (mut config, start, segments) = route_from_json(&route.to_string()).expect("parses");
    config.planning_mode = mode;
    AutoRuntime::new(corridor_pack(), config, start, segments, Alliance::Blue)
}

#[test]
fn a_leg_after_a_chosen_turn_that_held_starts_from_the_heading_the_robot_has() {
    use tempo_core::auto_runtime::PlanningMode;
    for mode in [PlanningMode::Replay, PlanningMode::Robot] {
        let mut rt = corridor_runtime(&corridor_route(), mode);
        let run = drive(&mut rt);
        assert!(
            run.leg_start_headings[1].abs() < 0.05,
            "{mode:?}: the free leg held through the corridor, {:?}",
            run.leg_start_headings
        );
        let step = largest_reference_step(&run);
        assert!(
            step < 0.2,
            "{mode:?}: the commanded heading jumps {step} rad between ticks"
        );
        // the drive ends on its position tolerance, mid-turn
        assert!(
            run.final_pose.theta_rad > 1.0,
            "{mode:?}: turns toward the waypoint heading, {}",
            run.final_pose.theta_rad
        );
    }
}

#[test]
fn a_route_whose_first_waypoint_names_no_heading_starts_from_the_robots_heading() {
    let mut route = three_legs();
    for leg in 0..3 {
        route["segments"][leg]["rotation"]["freeHeading"] = json!(true);
    }
    route["segments"][1]["junction"] = json!({"type": "stop"});
    let mut rt = runtime(&route);
    // the robot stands at the start facing 0.7 rad, not the 0 authored
    let start = Pose2d::new(1.5, 6.5, 0.7);
    let run = drive_from(&mut rt, start);
    assert!(!run.references.is_empty());
    for (t, heading) in &run.references {
        assert!(
            (heading - 0.7).abs() < 1e-9,
            "commanded {heading} at {t} s, not the robot's 0.7"
        );
    }
}

/// A 12 x 8 m field with a wall at x = 5 from the floor to y = 6, so a leg
/// across it detours over the top.
fn wall_pack() -> Arc<GamePack> {
    Arc::new(
        parse_game_pack(
            r#"
[meta]
name = "Wall"
year = 2026
version = 1
[field]
lengthM = 12
widthM = 8
origin = "alwaysBlue"
symmetry = "none"
[[obstacles]]
id = "wall"
shape = "rectangle"
minM = [5, 0]
maxM = [5.3, 6]
"#,
        )
        .unwrap(),
    )
}

/// A short free leg before a leg that detours around a wall to a heading
/// 3 rad away, under a 1 rad/s turn rate. By straight-line distance the free
/// leg would take a third of the turn, more than it can turn in its own
/// time; capped at what 1 rad/s turns over 1 m at 5 m/s, it never slows,
/// and the free route is no slower than the held one.
/// The shape search is off, so the two routes differ only in the turn.
#[test]
fn a_free_leg_takes_no_more_of_the_turn_than_it_can_make_at_speed() {
    let route = |free: bool| {
        let mut route = three_legs();
        route["startPose"] = json!([3.0, 3.0, 0.0]);
        let mut first = route["segments"][0].clone();
        let mut second = route["segments"][1].clone();
        for (leg, target) in [(&mut first, [4.0, 3.0]), (&mut second, [6.5, 3.0])] {
            leg["target"] = json!(target);
            leg["constraints"] = json!([5.0, 6.0, 8.1, 0.0, 0.0, 0.0, 1.0, 0.0]);
        }
        second["junction"] = json!({"type": "stop"});
        second["rotation"]["keyframes"] = json!([[1.0, 3.0, null]]);
        if free {
            first["rotation"]["freeHeading"] = json!(true);
        }
        route["segments"] = json!([first, second]);
        let (mut config, start, segments) = route_from_json(&route.to_string()).expect("parses");
        config.planning_mode = tempo_core::auto_runtime::PlanningMode::Replay;
        config.fastest_curves = false;
        AutoRuntime::new(wall_pack(), config, start, segments, Alliance::Blue)
    };
    let held = drive(&mut route(false));
    let free = drive(&mut route(true));
    let share = free.leg_start_headings[1];
    assert!(
        share > 0.1 && share < 0.25,
        "the free leg turned {share} rad"
    );
    assert!(
        free.seconds <= held.seconds + 1e-9,
        "{} s free against {} s held",
        free.seconds,
        held.seconds
    );
}
