//! `run` windows and whole-drive fractions.
//!
//! A window trigger starts its command at its start fraction of the leg's
//! path distance and ends it, as a `WindowEnd` firing, at its end fraction.
//! A window also ends when its leg ends any other way: arrival, give-up or
//! `endWhen`. An arrival within tolerance reaches every position the robot
//! has not reached, so a window start still pending fires there, followed by
//! its end; a leg that ends without arriving starts nothing it has not
//! reached. A `DRIVE_PROGRESS` trigger, on the first segment, measures the
//! fraction of the whole route's path distance across all its legs.
//!
//! The field is 16 x 8 m. Legs run along y = 2 from (2, 2).

#![allow(clippy::disallowed_methods)]

use std::sync::Arc;

use serde_json::{json, Value};
use tempo_core::auto_runtime::{
    route_from_json, AutoFiredKind, AutoPhase, AutoRuntime, AutoTick, AutoTickInputs,
};
use tempo_core::field::{parse_game_pack, Alliance, GamePack, Pose2d};

const TICK_S: f64 = 0.02;
const TOLERANCE_M: f64 = 0.05;
const HORIZON_S: f64 = 20.0;
const PACK: &str = r#"
[meta]
name = "Run windows"
year = 2026
version = 1

[field]
lengthM = 16.0
widthM = 8.0
origin = "alwaysBlue"
symmetry = "rotational"
"#;
/// The same field with one square obstacle around (13, 6).
const BLOCKED: &str = r#"
[meta]
name = "Run windows, blocked"
year = 2026
version = 1

[field]
lengthM = 16.0
widthM = 8.0
origin = "alwaysBlue"
symmetry = "rotational"

[[obstacles]]
id = "block"
shape = "rectangle"
minM = [12.0, 5.0]
maxM = [14.0, 7.0]
"#;

fn pack(text: &str) -> Arc<GamePack> {
    Arc::new(parse_game_pack(text).expect("pack parses"))
}

fn point(label: &str, mode: &str, value: f64) -> Value {
    json!({"label": label, "value": value, "mode": mode, "declarationId": 1})
}

fn window(label: &str, mode: &str, from: f64, to: f64) -> Value {
    json!({
        "label": label, "value": from, "mode": mode, "declarationId": 1, "endFraction": to
    })
}

fn leg(target: [f64; 2], triggers: Vec<Value>) -> Value {
    json!({
        "target": target,
        "constraints": [2.0, 2.0, 6.0, 0.0, 0.0, 0.0],
        "rotation": {"startHeadingRad": 0.0, "faceTravel": false, "keyframes": []},
        "runBefore": [],
        "runDuring": [],
        "runAfter": [],
        "triggers": triggers,
        "followBase": "TRAJECTORY",
        "followScalar": 0.0,
        "curveStyle": "SMOOTH"
    })
}

fn route(legs: Vec<Value>) -> Value {
    json!({
        "schema": "tempo.sequencing-route/v1",
        "originAlliance": "BLUE",
        "startPose": [2.0, 2.0, 0.0],
        "config": {
            "robotRadiusM": 0.3,
            "gains": [3.0, 0.0, 0.1, 4.0, 0.0, 0.1],
            "replan": {
                "enabled": false,
                "trackingErrorThresholdM": 0.25,
                "minIntervalS": 0.1,
                "blendDurationS": 0.25,
                "asyncReplan": false
            },
            "translationTolM": TOLERANCE_M,
            "rotationTolRad": 0.05,
            "preplanAhead": 2
        },
        "segments": legs
    })
}

fn runtime(route: &Value, field: &str) -> AutoRuntime {
    let (mut config, start, segments) = route_from_json(&route.to_string()).expect("route lowers");
    config.planning_mode = tempo_core::auto_runtime::PlanningMode::Replay;
    AutoRuntime::new(pack(field), config, start, segments, Alliance::Blue)
}

/// One firing: the trigger's label, "start" or "end", where the robot stood
/// along x and the leg it was on.
#[derive(Debug, Clone)]
struct Firing {
    label: String,
    end: bool,
    x_m: f64,
    leg: usize,
}

/// How the robot moves.
#[derive(Clone, Copy)]
enum Robot {
    /// tracks the reference, scaled toward the route start by the factor:
    /// 1.0 lands on each target, just under it stops short inside tolerance.
    Tracking(f64),
    /// never leaves the start.
    Held,
    /// holds still until the time, then rides the reference.
    HeldUntil(f64),
    /// rides the reference and never reports an arrival, so each leg ends
    /// on its trajectory clock.
    Silent,
}

fn drive(route: &Value, robot: Robot, until_from_s: Option<f64>) -> Vec<Firing> {
    drive_on(PACK, route, robot, until_from_s)
}

fn drive_on(field: &str, route: &Value, robot: Robot, until_from_s: Option<f64>) -> Vec<Firing> {
    let (_, _, segments) = route_from_json(&route.to_string()).expect("route lowers");
    let mut rt = runtime(route, field);
    let start = rt.runtime_start_pose();
    let mut pose = start;
    let mut fired = Vec::new();
    let mut t = 0.0;
    // an arriveWith command, when one starts, ends five ticks later
    let mut handoff_from: Option<f64> = None;
    while t <= HORIZON_S && !rt.is_complete() {
        if rt.phase() == AutoPhase::HandedOff
            && handoff_from.is_some_and(|from| t >= from + 5.0 * TICK_S - 1e-9)
        {
            rt.notify_handoff_done(t);
        }
        let inputs = AutoTickInputs {
            until: until_from_s.is_some_and(|from| t >= from - 1e-9),
            ..Default::default()
        };
        loop {
            match rt.tick(pose, t, inputs.clone()) {
                AutoTick::Command(_) => break,
                AutoTick::NeedsFreshInputs => continue,
            }
        }
        rt.notify_blocking_done(t);
        if rt.phase() == AutoPhase::Driving && !matches!(robot, Robot::Silent) {
            if let Some(target) = rt.current_segment_target() {
                if (pose.x_m - target.x_m).hypot(pose.y_m - target.y_m) <= TOLERANCE_M {
                    rt.notify_segment_arrived_by_tolerance(t);
                }
            }
        }
        let leg = rt.current_segment_index();
        for f in rt.drain_fired() {
            let end = match f.kind {
                AutoFiredKind::Trigger => false,
                AutoFiredKind::WindowEnd => true,
                AutoFiredKind::ArriveWith => {
                    handoff_from = Some(t);
                    fired.push(Firing {
                        label: "handoff".into(),
                        end: false,
                        x_m: pose.x_m,
                        leg,
                    });
                    continue;
                }
                _ => continue,
            };
            fired.push(Firing {
                label: segments[f.segment as usize].triggers[f.index as usize]
                    .label
                    .clone(),
                end,
                x_m: pose.x_m,
                leg,
            });
        }
        let reach = match robot {
            Robot::Tracking(reach) => Some(reach),
            Robot::HeldUntil(from) if t >= from => Some(1.0),
            Robot::Silent => Some(1.0),
            _ => None,
        };
        if let (Some(reach), Some(reference)) = (reach, rt.expected_pose(t)) {
            pose = Pose2d {
                x_m: start.x_m + (reference.x_m - start.x_m) * reach,
                y_m: start.y_m + (reference.y_m - start.y_m) * reach,
                theta_rad: pose.theta_rad,
            };
        }
        t += TICK_S;
    }
    assert!(rt.is_complete(), "the route finishes within {HORIZON_S} s");
    fired
}

fn order(fired: &[Firing]) -> Vec<String> {
    fired
        .iter()
        .map(|f| format!("{} {}", f.label, if f.end { "end" } else { "start" }))
        .collect()
}

fn find<'a>(fired: &'a [Firing], label: &str, end: bool) -> &'a Firing {
    let found: Vec<&Firing> = fired
        .iter()
        .filter(|f| f.label == label && f.end == end)
        .collect();
    assert_eq!(
        found.len(),
        1,
        "{label} end={end} fires once: {:?}",
        order(fired)
    );
    found[0]
}

/// A 4 m leg: the window starts near 0.8 m and ends near 2.4 m along it,
/// before the point at 3.6 m.
#[test]
fn a_window_ends_at_its_fraction_of_the_path() {
    let one = route(vec![leg(
        [6.0, 2.0],
        vec![
            window("w", "PATH_PROGRESS", 0.2, 0.6),
            point("p", "PATH_PROGRESS", 0.9),
        ],
    )]);
    let fired = drive(&one, Robot::Tracking(1.0), None);
    assert_eq!(order(&fired), ["w start", "w end", "p start"]);
    let start = find(&fired, "w", false).x_m - 2.0;
    let end = find(&fired, "w", true).x_m - 2.0;
    assert!((0.8..0.95).contains(&start), "started {start} m along");
    assert!((2.4..2.55).contains(&end), "ended {end} m along");
}

/// A robot that stops 2 cm short arrives before the window's start at the
/// end of the leg: the arrival starts it and then ends it.
#[test]
fn an_arrival_starts_a_pending_window_and_ends_it() {
    let one = route(vec![leg(
        [6.0, 2.0],
        vec![window("w", "PATH_PROGRESS", 1.0, 1.0)],
    )]);
    let fired = drive(&one, Robot::Tracking(0.995), None);
    assert_eq!(order(&fired), ["w start", "w end"]);
}

/// A window that started ends with its leg's arrival though its end
/// fraction lies past where the robot stops.
#[test]
fn an_arrival_ends_a_window_that_started() {
    let one = route(vec![leg(
        [6.0, 2.0],
        vec![window("w", "PATH_PROGRESS", 0.0, 1.0)],
    )]);
    let fired = drive(&one, Robot::Tracking(0.995), None);
    assert_eq!(order(&fired), ["w start", "w end"]);
    assert!(find(&fired, "w", true).x_m > 5.9);
}

/// A give-up ends the window that started and starts neither the pending
/// window nor the pending point.
#[test]
fn a_give_up_ends_an_active_window_and_starts_nothing_pending() {
    let mut held = leg(
        [6.0, 2.0],
        vec![
            window("active", "PATH_PROGRESS", 0.0, 1.0),
            window("pending", "PATH_PROGRESS", 0.9, 1.0),
            point("point", "PATH_PROGRESS", 0.9),
        ],
    );
    held["timeoutS"] = json!(0.3);
    let fired = drive(&route(vec![held]), Robot::Held, None);
    assert_eq!(order(&fired), ["active start", "active end"]);
}

/// `endWhen` ends the window that started and starts nothing pending.
#[test]
fn end_when_ends_an_active_window_and_starts_nothing_pending() {
    let mut held = leg(
        [6.0, 2.0],
        vec![
            window("active", "PATH_PROGRESS", 0.0, 1.0),
            point("point", "PATH_PROGRESS", 0.9),
        ],
    );
    held["hasUntil"] = json!(true);
    let fired = drive(&route(vec![held]), Robot::Held, Some(0.2));
    assert_eq!(order(&fired), ["active start", "active end"]);
}

/// Two 2 m legs make a 4 m drive: a whole-drive window from 0.25 to 0.75
/// starts 1 m into the first leg and ends 1 m into the second, and a point
/// at 0.5 fires at the waypoint between them.
#[test]
fn a_whole_drive_fraction_spans_the_route_s_legs() {
    let two = route(vec![
        leg(
            [4.0, 2.0],
            vec![
                window("w", "DRIVE_PROGRESS", 0.25, 0.75),
                point("half", "DRIVE_PROGRESS", 0.5),
            ],
        ),
        leg([4.0, 4.0], Vec::new()),
    ]);
    let fired = drive(&two, Robot::Tracking(1.0), None);
    assert_eq!(order(&fired), ["w start", "half start", "w end"]);
    let start = find(&fired, "w", false);
    assert_eq!(start.leg, 0);
    assert!((start.x_m - 3.0).abs() < 0.15, "started at x {}", start.x_m);
    let end = find(&fired, "w", true);
    assert_eq!(end.leg, 1, "ended on the second leg");
}

/// A route of one zero-length leg has no distance to measure: its arrival
/// reaches the whole drive, so a whole-drive window starts and ends there.
#[test]
fn a_whole_drive_window_on_a_standing_route_starts_and_ends() {
    let standing = route(vec![leg(
        [2.0, 2.0],
        vec![window("w", "DRIVE_PROGRESS", 0.0, 1.0)],
    )]);
    let fired = drive(&standing, Robot::Tracking(1.0), None);
    assert_eq!(order(&fired), ["w start", "w end"]);
}

#[test]
fn the_parser_rejects_a_terminal_trigger_and_a_reversed_window() {
    let mut terminal = point("p", "PATH_PROGRESS", 0.5);
    terminal["terminal"] = json!(false);
    let error = route_from_json(&route(vec![leg([6.0, 2.0], vec![terminal])]).to_string())
        .expect_err("terminal is refused");
    assert!(error.contains("terminal"), "{error}");
    let reversed = window("w", "PATH_PROGRESS", 0.6, 0.2);
    let error = route_from_json(&route(vec![leg([6.0, 2.0], vec![reversed])]).to_string())
        .expect_err("a reversed window is refused");
    assert!(error.contains("0 <= from <= to <= 1"), "{error}");
}

/// A window and a point that the same tick reaches fire in the order an
/// arrival gives them: the starts and points first, then the window ends.
#[test]
fn a_tick_queues_window_ends_after_the_points_it_reaches() {
    let one = route(vec![leg(
        [6.0, 2.0],
        vec![
            window("w", "PATH_PROGRESS", 0.2, 0.5),
            point("p", "PATH_PROGRESS", 0.5),
        ],
    )]);
    let fired = drive(&one, Robot::Tracking(1.0), None);
    assert_eq!(order(&fired), ["w start", "p start", "w end"]);
}

/// The first leg gives up with the robot still at the start. A whole-drive
/// point exactly where that leg ends was never reached, and it does not fire
/// once the second leg drives.
#[test]
fn a_whole_drive_point_at_a_waypoint_that_gave_up_does_not_fire() {
    let mut first = leg([4.0, 2.0], vec![point("edge", "DRIVE_PROGRESS", 0.5)]);
    first["timeoutS"] = json!(0.3);
    let fired = drive(
        &route(vec![first, leg([6.0, 2.0], Vec::new())]),
        Robot::HeldUntil(0.5),
        None,
    );
    assert_eq!(order(&fired), Vec::<String>::new());
}

/// The second waypoint lies inside an obstacle, so its leg cannot be
/// planned. It still counts its authored length toward the whole drive: a
/// point at 0.6 of the drive lies on that leg, and the first leg does not
/// reach it.
#[test]
fn a_leg_that_cannot_be_planned_still_counts_its_authored_length() {
    let two = route(vec![
        leg([6.0, 2.0], vec![point("far", "DRIVE_PROGRESS", 0.6)]),
        leg([13.0, 6.0], Vec::new()),
    ]);
    let fired = drive_on(BLOCKED, &two, Robot::Tracking(1.0), None);
    assert_eq!(order(&fired), Vec::<String>::new());
}

/// A leg whose arrival an arriveWith command performs arrives when that
/// command ends: its window stays open through the command and ends then,
/// before the leg's runAfter, whether the host reports the arrival or the
/// trajectory clock reaches it.
#[test]
fn an_arrive_with_command_ends_the_window_when_it_ends() {
    let mut handed = leg(
        [6.0, 2.0],
        vec![
            window("w", "PATH_PROGRESS", 0.0, 1.0),
            point("p", "PATH_PROGRESS", 1.0),
        ],
    );
    handed["arriveWith"] = json!({});
    for robot in [Robot::Tracking(1.0), Robot::Silent] {
        let fired = drive(&route(vec![handed.clone()]), robot, None);
        assert_eq!(
            order(&fired),
            ["w start", "p start", "handoff start", "w end"]
        );
    }
}
