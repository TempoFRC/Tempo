//! `.cross()` is a promise about ONE leg.
//!
//! consecutive legs with a smooth junction and matching settings merge into a
//! single planning group, and a merged group is planned from the group-START
//! spec alone. Under that rule a crossing authored on the second leg would be
//! read off a spec that never carried it and vanish (`crossOnLastLegOfTwo`:
//! 0 ticks inside bumpLeft, routed around the north corridor), and a crossing
//! on the first leg would anchor against the GROUP's end rather than its own
//! leg's target (`perLegScope`: never within 3.0 m of leg 1's target, minY
//! 0.532 in the south corridor).
//!
//! a leg that declares a crossing plans on its own. These pin both halves, plus
//! the merge itself for every route that declares no crossing.

use std::sync::Arc;

use tempo_core::auto_runtime::{
    AutoCrossing, AutoJunction, AutoRuntime, AutoRuntimeConfig, AutoSegment, AutoTick,
    AutoTickInputs,
};
use tempo_core::field::{parse_game_pack, Alliance, GamePack, Point2d, Pose2d};
use tempo_core::follower::{FollowerGains, FollowerKind};
use tempo_core::geometry::point_in_shape;
use tempo_core::replanner::ReplanSettings;
use tempo_core::rotation::HeadingSpec;
use tempo_core::spline::SegmentMode;
use tempo_core::trajectory::TrajectoryConstraints;

const TICK_S: f64 = 0.02;
const START: Pose2d = Pose2d {
    x_m: 2.60,
    y_m: 5.50,
    theta_rad: 0.0,
};

fn pack() -> Arc<GamePack> {
    // the v2 pack is the test-tree pack that declares [[terrain]].
    let toml = std::fs::read_to_string(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../tests/fixtures/planning/fields/rebuilt2026Derived.toml"
    ))
    .expect("read rebuilt2026Derived.toml");
    Arc::new(parse_game_pack(&toml).expect("pack parses"))
}

fn constraints() -> TrajectoryConstraints {
    TrajectoryConstraints {
        max_velocity_mps: 4.0,
        max_acceleration_mps2: 4.0,
        max_centripetal_mps2: 8.0,
        start_velocity_mps: 0.0,
        end_velocity_mps: 0.0,
        max_steer_rate_radps: 0.0,
        mecanum: None,
        drive: None,
    }
}

/// a plain flow-through leg: exactly the shape that merges with its neighbour.
fn leg(x: f64, y: f64, first: bool) -> AutoSegment {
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
        junction_from_previous: if first {
            None
        } else {
            Some(AutoJunction::Smooth { fraction: 1.0 })
        },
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

fn crossing(id: &str) -> AutoCrossing {
    AutoCrossing {
        id: id.to_string(),
        allowance_m: 0.0,
        cap_mps: f64::INFINITY,
        target: None,
    }
}

fn config() -> AutoRuntimeConfig {
    AutoRuntimeConfig {
        origin_alliance: Alliance::Blue,
        robot_radius_m: 0.46,
        obstacle_margin_m: 0.0,
        gains: FollowerGains::defaults(),
        settings: ReplanSettings::default(),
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

fn runtime(segments: Vec<AutoSegment>) -> AutoRuntime {
    AutoRuntime::new(pack(), config(), START, segments, Alliance::Blue)
}

/// One tick, resolving the sequencer's fresh-input handshake.
fn tick(rt: &mut AutoRuntime, pose: Pose2d, t: f64) {
    loop {
        match rt.tick(pose, t, AutoTickInputs::default()) {
            AutoTick::Command(_) => break,
            AutoTick::NeedsFreshInputs => continue,
        }
    }
    rt.notify_blocking_done(t);
}

/// the first plan the route installs, sampled. `plan_route` is called on the
/// first driving tick, so this is the group-0 trajectory.
fn first_plan(rt: &mut AutoRuntime) -> Vec<Pose2d> {
    tick(rt, START, 0.0);
    let poses = rt.planned_poses(64);
    assert!(!poses.is_empty(), "the route planned nothing at all");
    poses
}

/// Drive the route with a perfect follower and collect every planned pose the
/// sequencer publishes along the way (each group's trajectory in turn).
fn drive(rt: &mut AutoRuntime) -> Vec<Pose2d> {
    let mut seen = Vec::new();
    let mut pose = START;
    let mut t = 0.0;
    while t <= 30.0 && !rt.is_complete() {
        tick(rt, pose, t);
        seen.extend(rt.planned_poses(64));
        if let Some(p) = rt.expected_pose(t) {
            pose = p;
        }
        t += TICK_S;
    }
    seen
}

fn inside(pack: &GamePack, id: &str, poses: &[Pose2d]) -> usize {
    let terrain = pack
        .terrain
        .iter()
        .find(|t| t.obstacle.id == id)
        .expect("terrain in pack");
    poses
        .iter()
        .filter(|p| point_in_shape(Point2d::new(p.x_m, p.y_m), &terrain.obstacle.shape))
        .count()
}

fn distance(a: &Pose2d, x: f64, y: f64) -> f64 {
    ((a.x_m - x).powi(2) + (a.y_m - y).powi(2)).sqrt()
}

/// `crossOnLastLegOfTwo`: the crossing is on leg 1, whose spec a merged group
/// would not read. Merged, bumpLeft stays a hard obstacle and the route goes
/// around it.
#[test]
fn a_crossing_on_the_second_leg_is_still_crossed() {
    let mut rt = runtime(vec![leg(2.60, 7.00, true), {
        let mut s = leg(7.00, 5.50, false);
        s.crossings.push(crossing("bumpLeft"));
        s
    }]);

    let poses = drive(&mut rt);

    assert!(
        inside(&pack(), "bumpLeft", &poses) > 0,
        "leg 1 opted into bumpLeft; no planned pose ever entered it"
    );
}

/// `perLegScope`: a crossing on the group start must anchor against that leg's
/// target. Merging through leg 1 would use a different anchor line and reduce
/// leg 0's target to an interior via.
#[test]
fn a_crossing_leg_plans_to_its_own_target() {
    let mut rt = runtime(vec![
        {
            let mut s = leg(6.60, 5.50, true);
            s.crossings.push(crossing("bumpLeft"));
            s
        },
        leg(6.60, 3.50, false),
    ]);

    let poses = first_plan(&mut rt);
    let end = poses.last().expect("sampled plan");

    assert!(
        distance(end, 6.60, 5.50) < 0.10,
        "the crossing leg's plan must end at ITS target (6.60, 5.50), not the \
         merged group's; ended at ({:.3}, {:.3})",
        end.x_m,
        end.y_m
    );
    assert!(
        inside(&pack(), "bumpLeft", &poses) > 0,
        "and it must still cross the terrain it named"
    );
}

/// the merge is a latency optimization, and every route that declares no
/// crossing keeps it: two flow-through legs plan as one trajectory that runs
/// all the way to the LAST target.
#[test]
fn legs_without_a_crossing_still_merge() {
    let mut rt = runtime(vec![leg(6.60, 5.50, true), leg(6.60, 3.50, false)]);

    let poses = first_plan(&mut rt);
    let end = poses.last().expect("sampled plan");

    assert!(
        distance(end, 6.60, 3.50) < 0.10,
        "two hookless smooth legs must still merge into one plan ending at the \
         group's last target; ended at ({:.3}, {:.3})",
        end.x_m,
        end.y_m
    );
}
