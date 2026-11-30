//! Legs that must pass a gap narrower than their outline swept over the
//! leg's turn, on the bundled 2026 field.
//!
//! The robot is a 0.862 m square with a 0.254 m forward extension out, so
//! its outline is 1.116 m long, 0.862 m wide, and its hull over a quarter
//! turn is 1.42 m across. The trench openings are 1.279 m wide: the outline
//! passes within about 15 degrees of 0, 90, 180 and 270 degrees and at no
//! heading between.

use std::sync::Arc;

use serde_json::{json, Value};
use tempo_core::auto_log::{GiveUpCause, LogEvent, ReplanReason, EVENT_BITS};
use tempo_core::auto_runtime::{
    route_from_json, AutoPhase, AutoRuntime, AutoTick, AutoTickInputs, PlanningMode,
};
use tempo_core::field::{parse_game_pack, wrap_pi, Alliance, GamePack, Pose2d, Shape};
use tempo_core::follower::ChassisSpeeds;
use tempo_core::portable_math::PortableMath;

const TICK_S: f64 = 0.02;
const HALF_SIDE_M: f64 = 0.431;
const EXTENSION_M: f64 = 0.254;

fn pack() -> Arc<GamePack> {
    let toml = std::fs::read_to_string(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../assets/fields/rebuilt-2026.toml"
    ))
    .expect("read rebuilt-2026.toml");
    Arc::new(parse_game_pack(&toml).expect("pack parses"))
}

/// A leg to `target` from `start_heading`: `end_heading` turns to it by the
/// end, `None` holds the start heading.
fn leg(target: (f64, f64), start_heading: f64, end_heading: Option<f64>) -> Value {
    let keyframes = match end_heading {
        Some(angle) => json!([[1.0, angle, null]]),
        None => json!([]),
    };
    json!({
        "constraints": [2.638, 5.396, 5.396, 0.0, 0.0, 0.0, 7.3432, 24.7106],
        "curveStyle": "SMOOTH",
        "extension": [EXTENSION_M, 0.0, 0.0, 0.0],
        "followBase": "TRAJECTORY",
        "followScalar": 0.0,
        "hasUntil": false,
        "rotation": {
            "faceTravel": false,
            "keyframes": keyframes,
            "startHeadingRad": start_heading,
        },
        "runAfter": [],
        "runBefore": [],
        "runDuring": [],
        "target": [target.0, target.1],
        "triggers": [],
    })
}

fn route(start: (f64, f64, f64), legs: Vec<Value>) -> Value {
    json!({
        "avoidZoneMask": "0",
        "config": {
            "commandCeilings": [5.275, 10.791, 10.791, 14.685, 31.3],
            "driveAcceleration": {
                "currentSlope": 0.0,
                "restMps2": 13.896,
                "topMps": 5.275,
                "voltageSlope": 15.905,
            },
            "followerLatencyEstimated": true,
            "followerLatencyS": 0.025,
            "footprint": [
                [HALF_SIDE_M, -HALF_SIDE_M],
                [HALF_SIDE_M, HALF_SIDE_M],
                [-HALF_SIDE_M, HALF_SIDE_M],
                [-HALF_SIDE_M, -HALF_SIDE_M],
            ],
            "footprintPlainCircle": false,
            "gains": [8.0, 0.0, 0.0, 6.0, 0.0, 0.0],
            "maxAngularAccelerationRadS2": 12.0,
            "maxAngularVelocityRadS": 14.685,
            "moduleSpeed": [5.275, 0.3592],
            "obstacleMarginM": 0.1,
            "outputAngularAccelerationRadS2": 12.0,
            "preplanAhead": 2,
            "replan": {
                "asyncReplan": false,
                "blendDurationS": 0.25,
                "enabled": true,
                "minIntervalS": 0.1,
                "trackingErrorThresholdM": 0.2438,
            },
            "robotRadiusM": 0.6095,
            "rotationTolRad": 0.05236,
            "translationTolM": 0.05,
        },
        "originAlliance": "BLUE",
        "route": "runtime",
        "schema": "tempo.sequencing-route/v1",
        "segments": legs,
        "startPose": [start.0, start.1, start.2],
    })
}

/// Whether the outline at `pose`, drawn in by `inset_m` a side, overlaps the
/// rectangle from `min` to `max`: the separating-axis test on the
/// rectangle's axes and the outline's.
fn overlaps(pose: Pose2d, inset_m: f64, min: (f64, f64), max: (f64, f64)) -> bool {
    let (sin, cos) = pose.theta_rad.sin_cos_p();
    let corners = [
        (HALF_SIDE_M + EXTENSION_M - inset_m, -HALF_SIDE_M + inset_m),
        (HALF_SIDE_M + EXTENSION_M - inset_m, HALF_SIDE_M - inset_m),
        (-HALF_SIDE_M + inset_m, HALF_SIDE_M - inset_m),
        (-HALF_SIDE_M + inset_m, -HALF_SIDE_M + inset_m),
    ]
    .map(|(x, y)| (pose.x_m + x * cos - y * sin, pose.y_m + x * sin + y * cos));
    let rectangle = [min, (max.0, min.1), max, (min.0, max.1)];
    [(1.0, 0.0), (0.0, 1.0), (cos, sin), (-sin, cos)]
        .iter()
        .all(|axis| {
            let span = |points: &[(f64, f64); 4]| {
                points
                    .iter()
                    .map(|p| p.0 * axis.0 + p.1 * axis.1)
                    .fold((f64::INFINITY, f64::NEG_INFINITY), |(low, high), at| {
                        (low.min(at), high.max(at))
                    })
            };
            let (a, b) = (span(&corners), span(&rectangle));
            a.0 < b.1 && b.0 < a.1
        })
}

/// The first driven pose whose outline, drawn in by 2 cm a side for the
/// plant's tracking error, enters an obstacle or terrain of the field.
fn first_contact(run: &Run) -> Option<(f64, Pose2d)> {
    let pack = pack();
    let blocks: Vec<((f64, f64), (f64, f64))> = pack
        .obstacles
        .iter()
        .chain(pack.terrain.iter().map(|terrain| &terrain.obstacle))
        .map(|obstacle| match &obstacle.shape {
            Shape::Rectangle { min, max } => ((min.x_m, min.y_m), (max.x_m, max.y_m)),
            other => panic!("the 2026 field has rectangles only, found {other:?}"),
        })
        .collect();
    run.trace
        .iter()
        .find(|(_, pose, ..)| {
            blocks
                .iter()
                .any(|(min, max)| overlaps(*pose, 0.02, *min, *max))
        })
        .map(|(t, pose, ..)| (*t, *pose))
}

/// First-order drivetrain: 60 ms lag, 9 m/s^2, 30 rad/s^2.
struct Plant {
    pose: Pose2d,
    vx: f64,
    vy: f64,
    omega: f64,
    /// A wedged robot: it turns and does not translate.
    wedged: bool,
}

impl Plant {
    fn step(&mut self, cmd: ChassisSpeeds) {
        let (sin, cos) = self.pose.theta_rad.sin_cos_p();
        let (tx, ty) = if self.wedged {
            (0.0, 0.0)
        } else {
            (
                cmd.vx_mps * cos - cmd.vy_mps * sin,
                cmd.vx_mps * sin + cmd.vy_mps * cos,
            )
        };
        let gain = 1.0 - (-TICK_S / 0.06_f64).exp();
        let (mut dx, mut dy) = ((tx - self.vx) * gain, (ty - self.vy) * gain);
        let dv = dx.hypot_p(dy);
        if dv > 9.0 * TICK_S {
            dx *= 9.0 * TICK_S / dv;
            dy *= 9.0 * TICK_S / dv;
        }
        self.vx += dx;
        self.vy += dy;
        self.omega += ((cmd.omega_rad_ps - self.omega) * gain).clamp(-30.0 * TICK_S, 30.0 * TICK_S);
        self.pose = Pose2d::new(
            self.pose.x_m + self.vx * TICK_S,
            self.pose.y_m + self.vy * TICK_S,
            self.pose.theta_rad + self.omega * TICK_S,
        );
    }
}

#[derive(Default)]
struct Run {
    complete: bool,
    give_ups: Vec<(u32, GiveUpCause, f64)>,
    /// each replan: when, why, whether it installed
    replans: Vec<(f64, ReplanReason, bool)>,
    /// each leg's arrival: leg, reached
    arrivals: Vec<(u32, bool)>,
    warnings: Vec<String>,
    /// time, pose, speed, commanded speed
    trace: Vec<(f64, Pose2d, f64, f64)>,
}

/// The pose estimate moves by (dx, dy) at `at_s`.
#[derive(Clone, Copy)]
struct Jump {
    at_s: f64,
    dx: f64,
    dy: f64,
}

/// Drive `route` as a binding does: arrival by tolerance, the stall watchdog
/// read each loop, blocking phases acknowledged at once.
fn drive(route: &Value, live_start: Option<Pose2d>, jump: Option<Jump>, wedged: bool) -> Run {
    let (mut config, start_pose, segments) =
        route_from_json(&route.to_string()).expect("route lowers");
    config.planning_mode = PlanningMode::Replay;
    let tolerances: Vec<(f64, f64)> = segments
        .iter()
        .map(|leg| {
            (
                leg.translation_tolerance_m
                    .unwrap_or(config.default_translation_tolerance_m),
                leg.rotation_tolerance_rad
                    .unwrap_or(config.default_rotation_tolerance_rad),
            )
        })
        .collect();
    let mut rt = AutoRuntime::new(pack(), config, start_pose, segments, Alliance::Blue);
    rt.set_log_mask(EVENT_BITS);
    let mut plant = Plant {
        pose: live_start.unwrap_or(start_pose),
        vx: 0.0,
        vy: 0.0,
        omega: 0.0,
        wedged,
    };
    let mut run = Run::default();
    let mut t = 0.0;
    let mut jumped = false;
    let mut failed_leg = None;
    while t <= 30.0 && !rt.is_complete() {
        let cmd = loop {
            match rt.tick(plant.pose, t, AutoTickInputs::default()) {
                AutoTick::Command(cmd) => break cmd,
                AutoTick::NeedsFreshInputs => continue,
            }
        };
        let index = rt.current_segment_index();
        match rt.phase() {
            AutoPhase::PreBlocking | AutoPhase::PostBlocking => rt.notify_blocking_done(t),
            AutoPhase::Driving => {
                let arrived = rt.current_segment_target().is_some_and(|target| {
                    let (translation, rotation) = tolerances[index.min(tolerances.len() - 1)];
                    (plant.pose.x_m - target.x_m).hypot_p(plant.pose.y_m - target.y_m)
                        <= translation
                        && rt.current_target_heading_rad().map_or(true, |heading| {
                            wrap_pi(plant.pose.theta_rad - heading).abs() <= rotation
                        })
                });
                if arrived {
                    rt.notify_segment_arrived_by_tolerance(t);
                } else if rt.wedged() && failed_leg != Some(index) {
                    failed_leg = Some(index);
                    rt.notify_segment_failed(t);
                }
            }
            _ => {}
        }
        rt.drain_fired();
        while let Some(event) = rt.log_events().pop() {
            match event {
                LogEvent::GiveUp { leg, cause, .. } => run.give_ups.push((leg, cause, t)),
                LogEvent::Replan { outcome, .. } => {
                    run.replans.push((t, outcome.reason, outcome.installed))
                }
                LogEvent::Arrival { leg, reached, .. } => run.arrivals.push((leg, reached)),
                LogEvent::Warning { text, .. } => run.warnings.push(text),
                _ => {}
            }
        }
        run.trace.push((
            t,
            plant.pose,
            plant.vx.hypot_p(plant.vy),
            cmd.vx_mps.hypot_p(cmd.vy_mps),
        ));
        plant.step(cmd);
        if let Some(jump) = jump {
            if !jumped && t >= jump.at_s {
                plant.pose = Pose2d::new(
                    plant.pose.x_m + jump.dx,
                    plant.pose.y_m + jump.dy,
                    plant.pose.theta_rad,
                );
                jumped = true;
            }
        }
        t += TICK_S;
    }
    run.complete = rt.is_complete();
    run
}

const MIDLINE: Pose2d = Pose2d {
    x_m: 8.27,
    y_m: 4.03,
    theta_rad: std::f64::consts::PI,
};

/// The first leg of the side auto: from the neutral zone through the right
/// trench to the alliance wall, turning from 180 to 90 degrees.
fn through_the_trench() -> Value {
    route(
        (MIDLINE.x_m, MIDLINE.y_m, MIDLINE.theta_rad),
        vec![leg(
            (0.461, 0.65),
            -std::f64::consts::PI,
            Some(std::f64::consts::FRAC_PI_2),
        )],
    )
}

#[test]
fn a_turning_leg_whose_swept_hull_does_not_fit_the_gap_still_plans() {
    let run = drive(&through_the_trench(), None, None, false);
    assert!(
        !run.give_ups
            .iter()
            .any(|(_, cause, _)| *cause == GiveUpCause::NoRoute),
        "the leg has a route at 90 degrees: {:?}",
        run.give_ups
    );
}

#[test]
fn a_turn_made_at_rest_is_not_time_without_progress() {
    let run = drive(&through_the_trench(), None, None, false);
    assert!(
        run.give_ups.is_empty(),
        "the robot turns for longer than the stall timeout before it is asked to move: {:?}",
        run.give_ups
    );
    assert!(run.complete);
    assert_eq!(run.arrivals, vec![(0, true)]);
}

#[test]
fn a_wedged_robot_stalls_out_once_it_is_told_to_move() {
    let run = drive(&through_the_trench(), None, None, true);
    let asked = run
        .trace
        .iter()
        .find(|(_, _, _, commanded)| *commanded > 0.15)
        .map(|(t, ..)| *t)
        .expect("the leg commands translation after its turn");
    let (_, cause, stalled) = *run.give_ups.first().expect("a wedged robot gives up");
    assert_eq!(cause, GiveUpCause::Stalled);
    assert!(
        // the timeout runs from the last loop that asked for no motion
        (stalled - asked - 0.75).abs() <= 2.0 * TICK_S,
        "asked to move at {asked:.2} s, stalled at {stalled:.2} s"
    );
}

/// A leg that completes with nothing given up and no contact on the way.
fn drives_clear(route: &Value) -> Run {
    let run = drive(route, None, None, false);
    assert!(run.give_ups.is_empty(), "{:?}", run.give_ups);
    assert!(run.complete);
    assert_eq!(run.arrivals, vec![(0, true)]);
    assert_eq!(first_contact(&run), None);
    run
}

#[test]
fn the_owners_leg_reaches_the_wall_without_contact() {
    drives_clear(&through_the_trench());
}

#[test]
fn a_turn_whose_ends_do_not_fit_the_gap_passes_it_at_a_quarter_heading_between() {
    // -53 to 62 degrees: neither fits the trench, 0 degrees between them does
    let (start, end) = (-0.9253237339662386, 1.0757045147475952);
    let run = drives_clear(&route(
        (2.0709994593471532, 2.3979523308387356, start),
        vec![leg((8.92305565297135, 1.130138702457944), start, Some(end))],
    ));
    // inside the trench the outline stands at 0 degrees
    let inside: Vec<f64> = run
        .trace
        .iter()
        .filter(|(_, pose, ..)| (4.2..5.05).contains(&pose.x_m))
        .map(|(_, pose, ..)| wrap_pi(pose.theta_rad).abs())
        .collect();
    assert!(!inside.is_empty());
    assert!(
        inside.iter().all(|off| *off < 0.1),
        "{:?}",
        inside.iter().cloned().fold(0.0, f64::max)
    );
}

#[test]
fn a_turn_that_fits_the_gap_at_its_start_heading_is_made_past_the_gap() {
    // -160 to -125 degrees through the far trench: -160 fits it, -125 does
    // not, and the end stands too near the tower to turn at rest there
    let (start, end) = (-2.7973299082694867, -2.179664236342184);
    drives_clear(&route(
        (9.367208088552879, 1.2592742530316263, start),
        vec![leg((14.846840607718821, 5.5558178001069), start, Some(end))],
    ));
}

/// The side auto's first three legs from its authored start, each stopping
/// at its waypoint.
fn side_auto() -> Value {
    use std::f64::consts::{FRAC_PI_2, PI};
    route(
        (3.568, 3.97, -PI),
        vec![
            leg((0.461, 0.65), -PI, Some(FRAC_PI_2)),
            leg((3.568, 0.65), FRAC_PI_2, Some(PI)),
            leg((1.654, 3.786), PI, Some(0.0)),
        ],
    )
}

/// How far the robot drove from the pose jump until a replan installed, and
/// how many replans failed before it.
fn stranded_drive(run: &Run, jump_s: f64) -> (f64, usize) {
    let installed = run
        .replans
        .iter()
        .find(|(t, _, installed)| *t > jump_s && *installed)
        .map_or(f64::INFINITY, |(t, ..)| *t);
    let failed = run
        .replans
        .iter()
        .filter(|(t, _, landed)| *t > jump_s && *t < installed && !landed)
        .count();
    let driven = run
        .trace
        .windows(2)
        .filter(|pair| pair[0].0 > jump_s + TICK_S && pair[1].0 <= installed)
        .map(|pair| (pair[1].1.x_m - pair[0].1.x_m).hypot_p(pair[1].1.y_m - pair[0].1.y_m))
        .sum();
    (driven, failed)
}

#[test]
fn a_relocalized_robot_with_no_route_brakes_and_replans_from_rest() {
    // 0.3 s in, vision moves the estimate 4.7 m to the neutral-zone midline;
    // the robot is moving and turning, and no route starts that way
    let jump = Jump {
        at_s: 0.3,
        dx: 4.70,
        dy: 0.06,
    };
    let run = drive(&side_auto(), None, Some(jump), false);
    assert_eq!(
        run.replans.first().map(|r| r.1),
        Some(ReplanReason::Relocalized)
    );
    let (driven, failed) = stranded_drive(&run, jump.at_s);
    assert!(
        driven < 0.5,
        "drove {driven:.2} m on the old reference through {failed} failed replans"
    );
    // the replan the jump asked for, and none while the robot slowed
    assert_eq!(failed, 1);
    // the brake never speeds the robot up and slows it no harder than the
    // leg's 5.396 m/s^2
    let stranded_at = run.replans[0].0;
    let resumed = run.replans.iter().find(|r| r.2).map(|r| r.0).unwrap();
    let braking: Vec<f64> = run
        .trace
        .iter()
        .filter(|(t, ..)| *t >= stranded_at - 1e-9 && *t < resumed - 1e-9)
        .map(|(_, _, _, commanded)| *commanded)
        .collect();
    assert!(braking.len() > 3);
    for pair in braking.windows(2) {
        assert!(
            pair[1] <= pair[0] + 1e-9 && pair[0] - pair[1] <= 5.396 * TICK_S + 1e-6,
            "{braking:?}"
        );
    }
    assert_eq!(first_contact(&run), None);
    assert!(run.give_ups.is_empty(), "{:?}", run.give_ups);
    assert!(run.complete);
    assert_eq!(run.arrivals, vec![(0, true), (1, true), (2, true)]);
}

/// The bump beside the right trench: x 4.061 to 5.19, y 1.584 to 3.436.
/// How far toward its far edge the robot's center stood on it between
/// `from_s` and `to_s`.
fn deepest_on_the_bump(run: &Run, from_s: f64, to_s: f64) -> f64 {
    run.trace
        .iter()
        .filter(|(t, pose, ..)| {
            *t > from_s
                && *t <= to_s
                && (1.584..3.436).contains(&pose.y_m)
                && (4.061..5.19).contains(&pose.x_m)
        })
        .map(|(_, pose, ..)| pose.x_m)
        .fold(f64::INFINITY, f64::min)
}

#[test]
fn a_replan_from_inside_uncrossed_terrain_leaves_it_the_way_it_came() {
    // a leg around the bump through the trench, holding 180 degrees; 0.3 s
    // in, the estimate lands on the bump 14 cm inside its neutral-zone edge,
    // with the target past its far edge
    use std::f64::consts::PI;
    let around = route((8.0, 2.6, PI), vec![leg((2.5, 2.5), PI, None)]);
    let before = drive(&around, None, None, false);
    let at = before
        .trace
        .iter()
        .find(|(t, ..)| *t >= 0.3)
        .map(|(_, pose, ..)| *pose)
        .expect("the leg outlasts 0.3 s");
    let jump = Jump {
        at_s: 0.3,
        dx: 5.05 - at.x_m,
        dy: 2.55 - at.y_m,
    };
    let run = drive(&around, None, Some(jump), false);
    let deepest = deepest_on_the_bump(&run, jump.at_s, f64::INFINITY);
    assert!(
        deepest > 4.85,
        "landed at x = 5.05 and drove on to x = {deepest:.2} on the bump"
    );
    assert!(run.give_ups.is_empty(), "{:?}", run.give_ups);
    assert_eq!(run.arrivals, vec![(0, true)]);
}

#[test]
fn a_replan_that_could_only_cross_uncrossed_terrain_stops_the_leg() {
    // the side auto's first leg turns, so its way round the bump is planned
    // without a waypoint off the bump's near edge: the replans find no
    // route, the robot brakes, and the leg stalls out where it stands
    let jump = Jump {
        at_s: 0.3,
        dx: 1.65,
        dy: -1.26,
    };
    let run = drive(&side_auto(), None, Some(jump), false);
    let (leg, cause, ended) = *run.give_ups.first().expect("the leg gives up");
    assert_eq!((leg, cause), (0, GiveUpCause::Stalled));
    let deepest = deepest_on_the_bump(&run, jump.at_s, ended);
    assert!(
        deepest > 4.75,
        "landed at x = 5.05 and drove on to x = {deepest:.2} on the bump"
    );
    assert!(ended - jump.at_s < 1.5, "stalled {ended:.2} s in");
}

#[test]
fn a_held_heading_that_fits_no_gap_is_named_with_one_that_does() {
    // held at 60 degrees the outline is 1.40 m across the trench; at 90
    // degrees it is 1.116 m
    let held = 60.0_f64.to_radians();
    let run = drive(
        &route((8.0, 4.0, held), vec![leg((2.5, 6.0), held, None)]),
        None,
        None,
        false,
    );
    assert_eq!(
        run.give_ups.iter().map(|g| (g.0, g.1)).collect::<Vec<_>>(),
        vec![(0, GiveUpCause::NoRoute)]
    );
    assert_eq!(
        run.warnings,
        vec![
            "[Tempo] leg 1 holds its heading at 60 deg, where the robot's outline fits no way \
             to the target; it fits at 90 deg. A heading on the leg's waypoint, or a turn \
             before the leg, lets it through."
        ]
    );
    // a leg with no route at any heading says nothing more: its target is
    // inside the hub
    let blocked = drive(
        &route((8.0, 4.0, held), vec![leg((4.6, 4.0), held, None)]),
        None,
        None,
        false,
    );
    assert_eq!(blocked.give_ups.len(), 1);
    assert_eq!(blocked.warnings, Vec::<String>::new());
}

/// The lines of `tests/fixtures/api/headingsBlockRoute.json`.
fn headings_fixture() -> Value {
    serde_json::from_str(
        &std::fs::read_to_string(concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/../../tests/fixtures/api/headingsBlockRoute.json"
        ))
        .expect("read headingsBlockRoute.json"),
    )
    .expect("fixture parses")
}

#[test]
fn the_line_for_headings_with_no_plan_matches_the_shared_fixture() {
    use tempo_core::rotation::{HeadingSpec, RotationKeyframe};
    use tempo_core::rotation_locks::LockSpan;
    let fixture = headings_fixture();
    for case in fixture["cases"].as_array().unwrap() {
        let mut heading = HeadingSpec::hold(0.0);
        let count = |key: &str| case[key].as_u64().unwrap();
        let frame = |at_fraction: f64| RotationKeyframe {
            at_fraction,
            angle_rad: 1.0,
            max_turn_rate_rad_s: None,
            max_turn_acceleration_rad_s2: None,
        };
        for target in 0..count("rotationTargets") {
            heading.keyframes.push(frame(0.2 + 0.1 * target as f64));
        }
        if case["waypointHeading"].as_bool().unwrap() {
            heading.keyframes.push(frame(1.0));
        }
        for lock in 0..count("rotationLocks") {
            heading.rotation_locks.push(LockSpan {
                from: 0.1 * lock as f64,
                to: 0.1 * lock as f64 + 0.05,
                entered_locked: false,
            });
        }
        let legs = (
            case["legs"][0].as_u64().unwrap(),
            case["legs"][1].as_u64().unwrap(),
        );
        assert_eq!(
            heading
                .blocked_line(legs.0 as usize, legs.1 as usize)
                .as_deref(),
            case["line"].as_str(),
        );
    }
    assert_eq!(HeadingSpec::hold(0.0).blocked_line(1, 1), None);
}

/// A leg through the trench that starts at 90 degrees, where its outline
/// fits, turns to 60 degrees a twentieth of the way along and holds that
/// under a Rotation Lock to 95%: at 60 degrees the outline is 1.40 m across
/// the trench and has no way through, and the leg holding 90 degrees has
/// one. The leg is skipped and says that its headings are what has no plan.
#[test]
fn headings_that_fit_no_gap_are_named_where_the_path_is_clear() {
    let through = 90.0_f64.to_radians();
    let mut locked = leg((2.5, 6.0), through, None);
    locked["rotation"]["keyframes"] = json!([[0.05, 60.0_f64.to_radians(), null]]);
    locked["rotationLocks"] = json!([{"at": 0.1, "kind": "lock"}, {"at": 0.95, "kind": "key"}]);
    let run = drive(&route((8.0, 4.0, through), vec![locked]), None, None, false);
    assert_eq!(
        run.give_ups.iter().map(|g| (g.0, g.1)).collect::<Vec<_>>(),
        vec![(0, GiveUpCause::NoRoute)]
    );
    let fixture = headings_fixture();
    let line = "leg 1 has a clear path but not with its rotation target and Rotation Lock. \
                Move or remove one of them.";
    assert!(fixture["cases"]
        .as_array()
        .unwrap()
        .iter()
        .any(|case| case["line"] == line));
    assert_eq!(
        run.warnings,
        vec![fixture["lines"]["runtime"]
            .as_str()
            .unwrap()
            .replace("{line}", line)]
    );
}
