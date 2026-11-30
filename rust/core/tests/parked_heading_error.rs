//! A robot held between the 2026 hub and a custom avoid circle, the gap
//! between them narrower than its bumpers, with a small heading error in its
//! pose estimate.
//!
//! The 0.88 m square stands against the hub's west face at x = 4.0005 and
//! beside a 0.20 m circle at (2.95, 4.03), 0.85 m of gap. Turned by a fraction
//! of a degree it presses deeper into one of the two on one side of its way
//! out, so a route the graph found for the hull of the turn may be refused by
//! the turning certificate at every heading error that takes that side.

use std::sync::Arc;

use serde_json::{json, Value};
use tempo_core::auto_runtime::{
    route_from_json, AutoPhase, AutoRuntime, AutoTick, AutoTickInputs, PlanningMode,
};
use tempo_core::field::{parse_game_pack, Alliance, GamePack, Pose2d, Shape};
use tempo_core::portable_math::PortableMath;

const TICK_S: f64 = 0.02;
const TAIL_S: f64 = 2.0;
const TAIL_STEP_S: f64 = 0.005;
const HALF_SIDE_M: f64 = 0.44;
const CONE: (f64, f64, f64) = (2.95, 4.03, 0.20);
const START: (f64, f64) = (3.58, 4.03);
const FIRST_TARGET: (f64, f64) = (2.35, 4.03);
const SECOND_TARGET: (f64, f64) = (3.45, 4.03);

/// Poses the leg had no plan from while the graph's route was its only one,
/// each (x, y, heading in degrees). The last three stand within 3 um of the
/// outline touching the circle, where the correction has to be made at the
/// leg's end.
const HELD_POSES: [(f64, f64, f64); 8] = [
    (3.58, 4.03, 0.2),
    (3.58, 4.031, 0.3),
    (3.585, 4.03, 0.66),
    (3.59, 4.03, 0.002),
    (3.59, 4.03, 0.3),
    (3.59, 4.028, -0.15),
    (3.59, 4.028, -0.10),
    (3.59, 4.0285, -0.12),
];

fn pack() -> Arc<GamePack> {
    let toml = std::fs::read_to_string(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../assets/fields/rebuilt-2026.toml"
    ))
    .expect("read rebuilt-2026.toml");
    Arc::new(parse_game_pack(&toml).expect("pack parses"))
}

fn leg(target: (f64, f64)) -> Value {
    json!({
        "constraints": [2.40792, 7.2517, 9.81, 0.0, 0.0, 0.0, 1.25, 0.0],
        "curveStyle": "SMOOTH",
        "followBase": "TRAJECTORY",
        "followScalar": 0.0,
        "hasUntil": false,
        "rotation": {"faceTravel": false, "keyframes": [[1.0, 0.0, null]], "startHeadingRad": 0.0},
        "runAfter": [],
        "runBefore": [],
        "runDuring": [],
        "target": [target.0, target.1],
        "triggers": [],
    })
}

fn route() -> String {
    json!({
        "avoidZoneMask": "0",
        "config": {
            "commandCeilings": [5.1169, 15.194, 19.62, 13.4068, 44.9298],
            "driveAcceleration": {
                "currentSlope": 0.8125,
                "restMps2": 14.5035,
                "topMps": 4.81584,
                "voltageSlope": 15.0953,
            },
            "followerLatencyS": 0.1,
            "footprint": [
                [HALF_SIDE_M, -HALF_SIDE_M],
                [HALF_SIDE_M, HALF_SIDE_M],
                [-HALF_SIDE_M, HALF_SIDE_M],
                [-HALF_SIDE_M, -HALF_SIDE_M],
            ],
            "footprintPlainCircle": false,
            "gains": [8.0, 0.0, 0.0, 6.0, 0.0, 0.0],
            "maxAngularVelocityRadS": 2.5,
            "moduleSpeed": [4.81584, 0.38166],
            "obstacleMarginM": 0.1,
            "outputAngularAccelerationRadS2": 42.888,
            "preplanAhead": 2,
            "replan": {
                "asyncReplan": false,
                "blendDurationS": 0.25,
                "enabled": true,
                "minIntervalS": 0.1,
                "trackingErrorThresholdM": 0.2489,
            },
            "robotRadiusM": 0.62225,
            "rotationTolRad": 0.05236,
            "translationTolM": 0.05,
        },
        "customAvoidCircles": [{"centerX": CONE.0, "centerY": CONE.1, "radiusM": CONE.2}],
        "originAlliance": "BLUE",
        "route": "runtime",
        "schema": "tempo.sequencing-route/v1",
        "segments": [leg(FIRST_TARGET), leg(SECOND_TARGET)],
        "startPose": [START.0, START.1, 0.0],
    })
    .to_string()
}

/// How deep the square at `pose` stands in the rectangle from `min` to
/// `max`: the least overlap over the separating axes, zero when apart.
fn rect_depth(pose: Pose2d, min: (f64, f64), max: (f64, f64)) -> f64 {
    let (sin, cos) = pose.theta_rad.sin_cos_p();
    let corners = [(1.0, 1.0), (1.0, -1.0), (-1.0, -1.0), (-1.0, 1.0)].map(|(x, y)| {
        let (x, y) = (x * HALF_SIDE_M, y * HALF_SIDE_M);
        (pose.x_m + x * cos - y * sin, pose.y_m + x * sin + y * cos)
    });
    let rectangle = [min, (max.0, min.1), max, (min.0, max.1)];
    let span = |points: &[(f64, f64); 4], axis: (f64, f64)| {
        points
            .iter()
            .map(|p| p.0 * axis.0 + p.1 * axis.1)
            .fold((f64::INFINITY, f64::NEG_INFINITY), |(low, high), at| {
                (low.min(at), high.max(at))
            })
    };
    [(1.0, 0.0), (0.0, 1.0), (cos, sin), (-sin, cos)]
        .into_iter()
        .map(|axis| {
            let (a, b) = (span(&corners, axis), span(&rectangle, axis));
            (a.1.min(b.1) - a.0.max(b.0)).max(0.0)
        })
        .fold(f64::INFINITY, f64::min)
}

/// How deep the square at `pose` stands in the avoid circle.
fn cone_depth(pose: Pose2d) -> f64 {
    let (sin, cos) = pose.theta_rad.sin_cos_p();
    let (dx, dy) = (CONE.0 - pose.x_m, CONE.1 - pose.y_m);
    let (bx, by) = (dx * cos + dy * sin, -dx * sin + dy * cos);
    let (gx, gy) = (bx.abs() - HALF_SIDE_M, by.abs() - HALF_SIDE_M);
    (CONE.2 - gx.max(0.0).hypot_p(gy.max(0.0))).max(0.0)
}

fn hub(pack: &GamePack) -> ((f64, f64), (f64, f64)) {
    pack.obstacles
        .iter()
        .find_map(|obstacle| match (&*obstacle.id, &obstacle.shape) {
            ("hub", Shape::Rectangle { min, max })
                if min.x_m < 8.0 && min.y_m < CONE.1 && max.y_m > CONE.1 =>
            {
                Some(((min.x_m, min.y_m), (max.x_m, max.y_m)))
            }
            _ => None,
        })
        .expect("the blue hub is a rectangle")
}

struct Drive {
    skipped: Vec<u32>,
    complete: bool,
    travelled_m: f64,
    deepest_hub_m: f64,
    deepest_cone_m: f64,
    first_leg_end_heading_rad: Option<f64>,
    last: Pose2d,
}

/// Run the route from `pose` on a robot that follows its reference exactly.
fn drive(pose: Pose2d) -> Drive {
    let pack = pack();
    let (hub_min, hub_max) = hub(&pack);
    let (mut config, start, segments) = route_from_json(&route()).expect("route lowers");
    config.planning_mode = PlanningMode::Replay;
    let mut runtime = AutoRuntime::new(pack, config, start, segments, Alliance::Blue);
    let mut at = pose;
    let mut run = Drive {
        skipped: Vec::new(),
        complete: false,
        travelled_m: 0.0,
        deepest_hub_m: rect_depth(pose, hub_min, hub_max),
        deepest_cone_m: cone_depth(pose),
        first_leg_end_heading_rad: None,
        last: pose,
    };
    let mut now = 0.0;
    while now <= 30.0 && !runtime.is_complete() {
        while matches!(
            runtime.tick(at, now, AutoTickInputs::default()),
            AutoTick::NeedsFreshInputs
        ) {}
        match runtime.phase() {
            AutoPhase::PreBlocking | AutoPhase::PostBlocking => runtime.notify_blocking_done(now),
            AutoPhase::Driving => {
                if let Some(state) = runtime.current_target_state(now + TICK_S) {
                    let next = Pose2d::new(
                        state.position.x_m,
                        state.position.y_m,
                        state.target_heading_rad,
                    );
                    run.travelled_m += (next.x_m - at.x_m).hypot_p(next.y_m - at.y_m);
                    run.deepest_hub_m = run.deepest_hub_m.max(rect_depth(next, hub_min, hub_max));
                    if runtime.current_segment_index() == 0 {
                        run.deepest_cone_m = run.deepest_cone_m.max(cone_depth(next));
                    }
                    at = next;
                }
                let arrived = runtime.current_segment_target().is_some_and(|target| {
                    (at.x_m - target.x_m).hypot_p(at.y_m - target.y_m) <= 0.05
                        && runtime
                            .current_target_heading_rad()
                            .map_or(true, |heading| (at.theta_rad - heading).abs() <= 0.05236)
                });
                if arrived {
                    // Arrival by tolerance can come before a closing turn at
                    // rest has played, so the rest of the first leg's
                    // reference is sampled here.
                    if runtime.current_segment_index() == 0 {
                        for step in 1..=(TAIL_S / TAIL_STEP_S) as u32 {
                            let sample = now + TICK_S + f64::from(step) * TAIL_STEP_S;
                            if let Some(state) = runtime.current_target_state(sample) {
                                let pose = Pose2d::new(
                                    state.position.x_m,
                                    state.position.y_m,
                                    state.target_heading_rad,
                                );
                                run.deepest_hub_m =
                                    run.deepest_hub_m.max(rect_depth(pose, hub_min, hub_max));
                                run.deepest_cone_m = run.deepest_cone_m.max(cone_depth(pose));
                                run.first_leg_end_heading_rad = Some(pose.theta_rad);
                            }
                        }
                    }
                    runtime.notify_segment_arrived_by_tolerance(now);
                }
            }
            _ => {}
        }
        runtime.drain_fired();
        now += TICK_S;
    }
    run.skipped = runtime.skipped_segments().to_vec();
    run.complete = runtime.is_complete();
    run.last = at;
    run
}

#[test]
fn a_small_heading_error_between_the_hub_and_a_circle_keeps_the_route() {
    for (x, y, degrees) in HELD_POSES {
        let pose = Pose2d::new(x, y, degrees.to_radians());
        let run = drive(pose);
        assert!(
            run.skipped.is_empty(),
            "({x}, {y}, {degrees} deg) skipped legs {:?}",
            run.skipped
        );
        assert!(run.complete, "({x}, {y}, {degrees} deg) did not finish");
        assert!(
            run.travelled_m > 2.0,
            "({x}, {y}, {degrees} deg) drove {:.2} m",
            run.travelled_m
        );
        let to_end = (run.last.x_m - SECOND_TARGET.0).hypot_p(run.last.y_m - SECOND_TARGET.1);
        assert!(
            to_end <= 0.05,
            "({x}, {y}, {degrees} deg) ended {to_end:.3} m from its target"
        );
    }
}

#[test]
fn the_correction_presses_no_deeper_than_the_ends_stand() {
    let pack = pack();
    let (hub_min, hub_max) = hub(&pack);
    let goal = Pose2d::new(FIRST_TARGET.0, FIRST_TARGET.1, 0.0);
    for (x, y, degrees) in HELD_POSES {
        let pose = Pose2d::new(x, y, degrees.to_radians());
        let run = drive(pose);
        let end_heading = run
            .first_leg_end_heading_rad
            .expect("the first leg's reference was sampled to its end");
        assert!(
            end_heading.abs() <= 1e-6,
            "({x}, {y}, {degrees} deg) sampled the first leg only to {end_heading} rad"
        );
        let hub_floor = rect_depth(pose, hub_min, hub_max);
        assert!(
            run.deepest_hub_m <= hub_floor + 1e-3,
            "({x}, {y}, {degrees} deg) went {:.2} mm into the hub from {:.2} mm",
            run.deepest_hub_m * 1e3,
            hub_floor * 1e3
        );
        let cone_floor = cone_depth(pose).max(cone_depth(goal));
        assert!(
            run.deepest_cone_m <= cone_floor + 1e-3,
            "({x}, {y}, {degrees} deg) went {:.2} mm into the circle past {:.2} mm",
            run.deepest_cone_m * 1e3,
            cone_floor * 1e3
        );
    }
}
