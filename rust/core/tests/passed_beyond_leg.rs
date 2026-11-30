//! `passed(element)` measures the element along its leg: the element's center
//! projected onto the straight line from where the leg started to its target,
//! 0 at the start and 1 at the target. An element fires where the robot's own
//! projection reaches it, or when the leg arrives, whichever comes first. An
//! arrival within tolerance stops short of the target, so an element in the
//! last stretch of the leg, or at or past its end, fires on the arrival: by
//! tolerance, on the trajectory clock, or settled inside the slack band,
//! exactly once. A timeout, an
//! `endWhen` or a miss is not an arrival and fires nothing the robot has not
//! reached. An element behind the start fires on the leg's first tick. An aim
//! armed on `passed` arms on the same tick as a trigger on the same element.
//!
//! The field is 16 x 8 m and rotationally symmetric. The leg runs 4 m from
//! (2, 2) to (6, 2) on the blue alliance, and its mirror image from (14, 6)
//! to (10, 6) on the red one. The region centers project to -0.25
//! (`behind`), 0.50 (`middle`), 0.9925 (`nearEnd`, 3 cm before the target),
//! 1.00 (`atEnd`) and 1.50 (`beyond`).

#![allow(clippy::disallowed_methods)]

use std::sync::Arc;

use serde_json::{json, Value};
use tempo_core::auto_runtime::{
    route_from_json, AutoFiredKind, AutoPhase, AutoRuntime, AutoTick, AutoTickInputs,
};
use tempo_core::field::{parse_game_pack, wrap_pi, Alliance, GamePack, Pose2d};

const TICK_S: f64 = 0.02;
const TOLERANCE_M: f64 = 0.05;
/// Long enough for every leg here several times over; a leg still driving
/// at the end is held.
const HORIZON_S: f64 = 20.0;
const PACK: &str = r#"
[meta]
name = "Passed beyond the leg"
year = 2026
version = 1

[field]
lengthM = 16.0
widthM = 8.0
origin = "alwaysBlue"
symmetry = "rotational"

[[regions]]
id = "behind"
shape = "rectangle"
minM = [0.5, 1.0]
maxM = [1.5, 3.0]

[[regions]]
id = "middle"
shape = "rectangle"
minM = [3.5, 1.0]
maxM = [4.5, 3.0]

[[regions]]
id = "nearEnd"
shape = "rectangle"
minM = [5.87, 1.0]
maxM = [6.07, 3.0]

[[regions]]
id = "atEnd"
shape = "rectangle"
minM = [5.5, 1.0]
maxM = [6.5, 3.0]

[[regions]]
id = "beyond"
shape = "rectangle"
minM = [7.5, 1.0]
maxM = [8.5, 3.0]
"#;

fn pack() -> Arc<GamePack> {
    Arc::new(parse_game_pack(PACK).expect("pack parses"))
}

fn passed(element: &str) -> Value {
    json!({
        "label": format!("passed({element})"),
        "value": 0.0,
        "mode": "CONDITION",
        "declarationId": 0,
        "conditionKind": "PASSED",
        "conditionName": element
    })
}

fn when() -> Value {
    json!({
        "label": "when",
        "value": 0.0,
        "mode": "CONDITION",
        "declarationId": 0,
        "conditionKind": "PREDICATE"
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

fn one_leg(triggers: Vec<Value>) -> Value {
    route(vec![leg([6.0, 2.0], triggers)])
}

fn runtime(route: &Value, alliance: Alliance) -> AutoRuntime {
    let (mut config, start, segments) = route_from_json(&route.to_string()).expect("route lowers");
    config.planning_mode = tempo_core::auto_runtime::PlanningMode::Replay;
    AutoRuntime::new(pack(), config, start, segments, alliance)
}

/// How the host ends a leg.
#[derive(Clone, Copy, Debug)]
enum Arrival {
    /// Reports the robot within tolerance every tick, as each binding's route
    /// command does.
    Tolerance,
    /// Reports nothing, so the leg ends on its trajectory clock.
    Clock,
}

/// The robot tracks the leg's reference, scaled toward the leg's start by
/// `reach`: 1.0 lands on the target, 0.995 stops 2 cm short of it, inside the
/// 5 cm tolerance. Its heading integrates the commanded turn rate, so an aim
/// that arms turns it.
struct Robot {
    reach: f64,
    arrival: Arrival,
    /// The tick from which the `when` predicate answers true.
    when_from_s: Option<f64>,
    /// The tick from which the leg's `endWhen` answers true.
    end_when_from_s: Option<f64>,
    /// How far the robot runs ahead of its reference along the leg as the
    /// reference covers the last half meter, peaking as the reference reaches
    /// the target and falling back to it over the next half second: a robot
    /// that overshoots the target line and settles back onto the target.
    overshoot_m: f64,
}

impl Robot {
    fn reaching(reach: f64, arrival: Arrival) -> Self {
        Robot {
            reach,
            arrival,
            when_from_s: None,
            end_when_from_s: None,
            overshoot_m: 0.0,
        }
    }
}

/// One trigger firing.
struct Firing {
    t: f64,
    label: String,
    /// Straight-line distance from the start, meters.
    along_m: f64,
    /// True when the tick fired it, false when the host's arrival report did.
    in_tick: bool,
}

struct Run {
    fired: Vec<Firing>,
    /// When the first leg stopped driving.
    left_driving_s: Option<f64>,
    /// Each tick's time and commanded turn rate while the first leg drove.
    omega: Vec<(f64, f64)>,
    final_heading_rad: f64,
    /// The first tick the robot stood farther from the start than the
    /// target, and the farthest it got, meters.
    past_target_s: Option<f64>,
    farthest_m: f64,
    missed: Vec<u32>,
    complete: bool,
}

impl Run {
    fn times(&self, label: &str) -> Vec<f64> {
        self.fired
            .iter()
            .filter(|f| f.label == label)
            .map(|f| f.t)
            .collect()
    }

    fn once(&self, label: &str) -> &Firing {
        let firings: Vec<&Firing> = self.fired.iter().filter(|f| f.label == label).collect();
        assert_eq!(
            firings.len(),
            1,
            "{label} fires exactly once: {:?}",
            self.labels()
        );
        firings[0]
    }

    fn never(&self, label: &str) {
        assert!(
            self.times(label).is_empty(),
            "{label} never fires: {:?}",
            self.labels()
        );
    }

    fn labels(&self) -> Vec<(f64, &str)> {
        self.fired.iter().map(|f| (f.t, f.label.as_str())).collect()
    }

    /// The first tick the leg commanded a turn: when an aim armed, on a leg
    /// that otherwise holds its heading.
    fn first_turn_s(&self) -> Option<f64> {
        self.omega
            .iter()
            .find(|(_, omega)| omega.abs() > 1e-9)
            .map(|(t, _)| *t)
    }
}

fn drive(route: &Value, alliance: Alliance, robot: Robot) -> Run {
    let (_, _, segments) = route_from_json(&route.to_string()).expect("route lowers");
    let mut rt = runtime(route, alliance);
    let start = rt.runtime_start_pose();
    let mut pose = start;
    let mut run = Run {
        fired: Vec::new(),
        left_driving_s: None,
        omega: Vec::new(),
        final_heading_rad: start.theta_rad,
        past_target_s: None,
        farthest_m: 0.0,
        missed: Vec::new(),
        complete: false,
    };
    let from = |at: Option<f64>, t: f64| at.is_some_and(|from| t >= from - 1e-9);
    let target = rt
        .current_segment_target()
        .expect("the route has a first leg");
    let leg_m = (target.x_m - start.x_m).hypot(target.y_m - start.y_m);
    let (ux, uy) = (
        (target.x_m - start.x_m) / leg_m,
        (target.y_m - start.y_m) / leg_m,
    );
    let mut reference_arrived_s: Option<f64> = None;
    let mut drove = false;
    let mut t = 0.0;
    while t <= HORIZON_S && !rt.is_complete() {
        let along_m = (pose.x_m - start.x_m).hypot(pose.y_m - start.y_m);
        if rt.current_segment_index() == 0 && run.left_driving_s.is_none() {
            run.farthest_m = run.farthest_m.max(along_m);
            if along_m > leg_m + 1e-9 && run.past_target_s.is_none() {
                run.past_target_s = Some(t);
            }
        }
        let inputs = AutoTickInputs {
            until: from(robot.end_when_from_s, t),
            when_bits: if from(robot.when_from_s, t) {
                u64::MAX
            } else {
                0
            },
            ..Default::default()
        };
        let command = loop {
            match rt.tick(pose, t, inputs.clone()) {
                AutoTick::Command(command) => break command,
                AutoTick::NeedsFreshInputs => continue,
            }
        };
        rt.notify_blocking_done(t);
        for in_tick in [true, false] {
            if !in_tick
                && matches!(robot.arrival, Arrival::Tolerance)
                && rt.phase() == AutoPhase::Driving
            {
                let target = rt
                    .current_segment_target()
                    .expect("a driving leg has a target");
                if (pose.x_m - target.x_m).hypot(pose.y_m - target.y_m) <= TOLERANCE_M {
                    rt.notify_segment_arrived_by_tolerance(t);
                }
            }
            for f in rt.drain_fired() {
                if f.kind == AutoFiredKind::Trigger {
                    run.fired.push(Firing {
                        t,
                        label: segments[f.segment as usize].triggers[f.index as usize]
                            .label
                            .clone(),
                        along_m: (pose.x_m - start.x_m).hypot(pose.y_m - start.y_m),
                        in_tick,
                    });
                }
            }
        }
        let driving = rt.phase() == AutoPhase::Driving && rt.current_segment_index() == 0;
        if drove && !driving && run.left_driving_s.is_none() {
            run.left_driving_s = Some(t);
        }
        if run.left_driving_s.is_none() {
            run.omega.push((t, command.omega_rad_ps));
        }
        drove |= driving;
        if let Some(reference) = rt.expected_pose(t) {
            let reference_m = (reference.x_m - start.x_m) * ux + (reference.y_m - start.y_m) * uy;
            let lead = if reference_m < leg_m - 1e-9 {
                ((reference_m - (leg_m - 0.5)) / 0.5).clamp(0.0, 1.0)
            } else {
                let since_s = t - *reference_arrived_s.get_or_insert(t);
                (1.0 - since_s / 0.5).max(0.0)
            };
            let ahead_m = robot.overshoot_m * lead;
            pose = Pose2d {
                x_m: start.x_m + (reference.x_m - start.x_m) * robot.reach + ux * ahead_m,
                y_m: start.y_m + (reference.y_m - start.y_m) * robot.reach + uy * ahead_m,
                theta_rad: pose.theta_rad + command.omega_rad_ps * TICK_S,
            };
        }
        t += TICK_S;
    }
    run.final_heading_rad = pose.theta_rad;
    run.missed = rt.missed_segments().to_vec();
    run.complete = rt.is_complete();
    run
}

const BOTH: [Alliance; 2] = [Alliance::Blue, Alliance::Red];

fn every_element() -> Value {
    one_leg(vec![
        passed("behind"),
        passed("middle"),
        passed("nearEnd"),
        passed("atEnd"),
        passed("beyond"),
    ])
}

/// The labels that fired at `t`, in firing order.
fn fired_at(run: &Run, t: f64) -> Vec<&str> {
    run.fired
        .iter()
        .filter(|f| f.t == t)
        .map(|f| f.label.as_str())
        .collect()
}

/// How far short of the target a robot scaled by `reach` stops on the 4 m
/// leg, meters.
fn reach_short_by(meters: f64) -> f64 {
    1.0 - meters / 4.0
}

/// A robot on its reference comes within the 5 cm tolerance about 4 cm
/// short of the target, but the leg ends at rest, so it arrives only once
/// its command has slowed to one loop of the leg's acceleration, at the
/// target: `nearEnd`, 3 cm short, fires where the robot passes it, and the
/// elements at and beyond the target fire on the arrival.
#[test]
fn every_element_the_robot_has_not_reached_fires_when_the_leg_arrives_within_tolerance() {
    for alliance in BOTH {
        let run = drive(
            &every_element(),
            alliance,
            Robot::reaching(1.0, Arrival::Tolerance),
        );
        let case = format!("{alliance:?}: {:?}", run.labels());
        assert!(run.complete, "the route finishes; {case}");
        let arrived = run.left_driving_s.expect("the leg ends");
        assert!(
            run.once("passed(nearEnd)").t < arrived,
            "the robot passed nearEnd before arriving; {case}"
        );
        assert_eq!(
            fired_at(&run, arrived),
            ["passed(atEnd)", "passed(beyond)"],
            "{case}"
        );
        assert!(
            run.once("passed(middle)").t < arrived,
            "middle fired where the robot reached it; {case}"
        );
    }
}

/// A robot 4 cm short of the target arrives inside the 5 cm tolerance with
/// its projection at 0.99, short of `nearEnd` at 0.9925.
#[test]
fn an_element_in_the_last_stretch_fires_on_arrival_when_the_robot_stops_short_of_it() {
    for alliance in BOTH {
        for arrival in [Arrival::Tolerance, Arrival::Clock] {
            let run = drive(
                &every_element(),
                alliance,
                Robot::reaching(reach_short_by(0.04), arrival),
            );
            let case = format!("{alliance:?}, {arrival:?}: {:?}", run.labels());
            assert!(run.complete, "the route finishes; {case}");
            let arrived = run.left_driving_s.expect("the leg ends");
            assert_eq!(
                fired_at(&run, arrived),
                ["passed(nearEnd)", "passed(atEnd)", "passed(beyond)"],
                "{case}"
            );
            assert!(run.missed.is_empty(), "{case}");
        }
    }
}

/// A robot that stops 2 cm short on the trajectory clock passes `nearEnd`,
/// 3 cm short, on the way: it fires there, before the arrival, as it always
/// did. A host tolerance report comes 5 cm out, before the robot gets there.
#[test]
fn an_element_in_the_last_stretch_the_robot_passes_fires_where_it_passes() {
    for alliance in BOTH {
        let run = drive(
            &every_element(),
            alliance,
            Robot::reaching(0.995, Arrival::Clock),
        );
        let case = format!("{alliance:?}: {:?}", run.labels());
        let near_end = run.once("passed(nearEnd)");
        assert!(
            (near_end.along_m - 3.97).abs() < 0.05,
            "fired {} m along the leg; {case}",
            near_end.along_m
        );
        assert!(
            near_end.t < run.left_driving_s.expect("the leg ends"),
            "before the arrival; {case}"
        );
    }
}

#[test]
fn an_element_at_or_past_the_end_fires_when_the_trajectory_clock_ends_the_leg() {
    for alliance in BOTH {
        let run = drive(
            &every_element(),
            alliance,
            Robot::reaching(0.995, Arrival::Clock),
        );
        let case = format!("{alliance:?}: {:?}", run.labels());
        assert!(run.complete, "the route finishes; {case}");
        let arrived = run.left_driving_s.expect("the leg ends");
        assert!(run.once("passed(nearEnd)").t < arrived, "{case}");
        assert_eq!(run.once("passed(atEnd)").t, arrived, "{case}");
        assert_eq!(run.once("passed(beyond)").t, arrived, "{case}");
    }
}

/// A robot that runs 10 cm past the target line while the trajectory clock
/// still runs, then settles back onto the target, crosses the line before the
/// leg arrives. The robot's projection passes 1 there, and an element at or
/// past the end still waits for the arrival.
#[test]
fn an_element_at_or_past_the_end_waits_for_the_arrival_when_the_robot_overshoots() {
    for alliance in BOTH {
        let run = drive(
            &every_element(),
            alliance,
            Robot {
                overshoot_m: 0.10,
                ..Robot::reaching(1.0, Arrival::Clock)
            },
        );
        let case = format!("{alliance:?}: {:?}", run.labels());
        assert!(run.complete, "the route finishes; {case}");
        let arrived = run.left_driving_s.expect("the leg ends");
        let crossed = run
            .past_target_s
            .expect("the robot crosses the target line");
        assert!(
            crossed < arrived && run.farthest_m > 4.0 + TOLERANCE_M,
            "{case}: crossed at {crossed}, {} m out, arrived at {arrived}",
            run.farthest_m
        );
        assert_eq!(run.once("passed(atEnd)").t, arrived, "{case}");
        assert_eq!(run.once("passed(beyond)").t, arrived, "{case}");
        assert!(run.once("passed(nearEnd)").t < crossed, "{case}");
        assert!(run.missed.is_empty(), "an arrival, not a miss; {case}");
    }
}

/// 8 cm short of the target is outside the 5 cm tolerance and inside twice
/// it, so the settle bound ends the leg as an arrival.
#[test]
fn a_settle_inside_the_slack_band_fires_when_the_leg_ends() {
    for alliance in BOTH {
        let run = drive(
            &every_element(),
            alliance,
            Robot::reaching(reach_short_by(0.08), Arrival::Clock),
        );
        let case = format!("{alliance:?}: {:?}", run.labels());
        assert!(run.complete, "the route finishes; {case}");
        let ended = run.left_driving_s.expect("the settle bound ends the leg");
        assert_eq!(run.once("passed(nearEnd)").t, ended, "{case}");
        assert_eq!(run.once("passed(atEnd)").t, ended, "{case}");
        assert_eq!(run.once("passed(beyond)").t, ended, "{case}");
        assert!(run.missed.is_empty(), "an arrival, not a miss; {case}");
    }
}

/// 15 cm short of the target is outside twice the 5 cm tolerance, so the
/// settle bound ends the leg as a miss.
#[test]
fn a_miss_outside_the_slack_band_fires_nothing_the_robot_has_not_reached() {
    for alliance in BOTH {
        let run = drive(
            &every_element(),
            alliance,
            Robot::reaching(reach_short_by(0.15), Arrival::Clock),
        );
        let case = format!("{alliance:?}: {:?}", run.labels());
        assert!(run.complete, "the settle bound ends the leg; {case}");
        run.never("passed(nearEnd)");
        run.never("passed(atEnd)");
        run.never("passed(beyond)");
        assert_eq!(run.missed, [0], "{case}");
    }
}

/// The 4 m leg takes 3 s; a 1 s deadline ends it a meter from its start.
#[test]
fn a_timeout_mid_leg_fires_nothing_the_robot_has_not_reached_and_records_a_miss() {
    let mut timed = every_element();
    timed["segments"][0]["timeoutS"] = json!(1.0);
    for alliance in BOTH {
        for arrival in [Arrival::Tolerance, Arrival::Clock] {
            let run = drive(&timed, alliance, Robot::reaching(1.0, arrival));
            let case = format!("{alliance:?}, {arrival:?}: {:?}", run.labels());
            assert!(run.complete, "the deadline ends the leg; {case}");
            let ended = run.left_driving_s.expect("the leg ends");
            assert!((ended - 1.0).abs() < 1e-9, "{case}, ended at {ended}");
            run.never("passed(middle)");
            run.never("passed(nearEnd)");
            run.never("passed(atEnd)");
            run.never("passed(beyond)");
            assert_eq!(run.missed, [0], "{case}");
        }
    }
}

/// `endWhen` ends the 4 m leg at 1 s, a meter from its start.
#[test]
fn an_end_when_mid_leg_fires_nothing_the_robot_has_not_reached() {
    let mut ended_early = every_element();
    ended_early["segments"][0]["hasUntil"] = json!(true);
    for alliance in BOTH {
        for arrival in [Arrival::Tolerance, Arrival::Clock] {
            let run = drive(
                &ended_early,
                alliance,
                Robot {
                    end_when_from_s: Some(1.0),
                    ..Robot::reaching(1.0, arrival)
                },
            );
            let case = format!("{alliance:?}, {arrival:?}: {:?}", run.labels());
            assert!(run.complete, "endWhen ends the leg; {case}");
            let ended = run.left_driving_s.expect("the leg ends");
            assert!((ended - 1.0).abs() < 1e-9, "{case}, ended at {ended}");
            run.never("passed(middle)");
            run.never("passed(nearEnd)");
            run.never("passed(atEnd)");
            run.never("passed(beyond)");
        }
    }
}

#[test]
fn an_element_behind_the_start_fires_on_the_legs_first_tick() {
    for alliance in BOTH {
        for arrival in [Arrival::Tolerance, Arrival::Clock] {
            let run = drive(&every_element(), alliance, Robot::reaching(1.0, arrival));
            assert_eq!(
                run.once("passed(behind)").t,
                0.0,
                "{alliance:?}, {arrival:?}: {:?}",
                run.labels()
            );
        }
    }
}

#[test]
fn an_element_along_the_leg_fires_where_the_robot_reaches_it() {
    for alliance in BOTH {
        let run = drive(
            &every_element(),
            alliance,
            Robot::reaching(1.0, Arrival::Tolerance),
        );
        let middle = run.once("passed(middle)");
        // the middle element's center is 2 m along the leg; one tick at the
        // leg's 2 m/s peak covers 0.04 m.
        assert!(
            (middle.along_m - 2.0).abs() < 0.05,
            "{alliance:?}: fired {} m along the leg",
            middle.along_m
        );
        assert!(
            middle.t < run.left_driving_s.expect("the leg ends"),
            "{alliance:?}: before the leg ends"
        );
    }
}

#[test]
fn the_arrival_tick_fires_them_in_declaration_order_with_the_other_triggers() {
    let triggered = one_leg(vec![passed("atEnd"), when(), passed("beyond")]);
    for alliance in BOTH {
        let arrived = drive(&triggered, alliance, Robot::reaching(0.995, Arrival::Clock))
            .left_driving_s
            .expect("the leg ends");
        let run = drive(
            &triggered,
            alliance,
            Robot {
                when_from_s: Some(arrived),
                ..Robot::reaching(0.995, Arrival::Clock)
            },
        );
        let on_arrival: Vec<&str> = run
            .fired
            .iter()
            .filter(|f| f.t == arrived)
            .map(|f| f.label.as_str())
            .collect();
        assert_eq!(
            on_arrival,
            ["passed(atEnd)", "when", "passed(beyond)"],
            "{alliance:?}"
        );
    }
}

/// An aim at 1.5 rad armed on `passed(middle)` next to a trigger on the same
/// element, on a robot 4 cm short of the target. The aim arms with the first
/// command computed after the trigger fires, the same tick, and turns the
/// robot to the aim's heading before the leg arrives.
#[test]
fn an_aim_on_passed_arms_when_a_trigger_on_the_same_element_fires() {
    let mut aimed = one_leg(vec![passed("middle")]);
    aimed["segments"][0]["aims"] = json!([{
        "kind": "HEADING",
        "angleRad": 1.5,
        "conditionKind": "PASSED",
        "conditionName": "middle"
    }]);
    for alliance in BOTH {
        // the authored heading, turned with the field on the red alliance.
        let heading = match alliance {
            Alliance::Red => wrap_pi(1.5 + std::f64::consts::PI),
            _ => 1.5,
        };
        for arrival in [Arrival::Tolerance, Arrival::Clock] {
            let run = drive(
                &aimed,
                alliance,
                Robot::reaching(reach_short_by(0.04), arrival),
            );
            let case = format!("{alliance:?}, {arrival:?}: {:?}", run.labels());
            let trigger = run.once("passed(middle)");
            assert!(trigger.in_tick, "{case}: the robot reaches the element");
            let armed = run.first_turn_s().expect("the aim arms");
            assert!(
                (armed - trigger.t).abs() < 1e-9,
                "{case}: the trigger fired at {}, the aim armed at {armed}",
                trigger.t
            );
            assert!(
                wrap_pi(run.final_heading_rad - heading).abs() < 0.01,
                "{case}: turned to {} for an aim at {heading}",
                run.final_heading_rad
            );
        }
    }
}

#[test]
fn the_console_line_names_the_leg_the_element_and_its_projection() {
    let two_legs = route(vec![
        leg(
            [6.0, 2.0],
            vec![
                passed("behind"),
                passed("middle"),
                passed("nearEnd"),
                passed("atEnd"),
                passed("beyond"),
            ],
        ),
        // measured from the first leg's target: behind's center (1, 2) sits
        // 5 m along this 2 m leg back to (4, 2), middle's (4, 2) at its end,
        // and beyond's (8, 2) behind its start. The leg's own 1 m tolerance
        // lets an arrival stop 2 m from the target, which reaches nearEnd's
        // (5.97, 2), 1.97 m from it.
        {
            let mut back = leg(
                [4.0, 2.0],
                vec![
                    passed("behind"),
                    passed("beyond"),
                    passed("middle"),
                    passed("nearEnd"),
                ],
            );
            back["translationToleranceM"] = json!(1.0);
            back
        },
    ]);
    let expected = [
        "[Tempo] passed(nearEnd) on the way to waypoint 1 fires on arrival if the robot has \
         not reached it: nearEnd projects to 0.99 of the way there, 0.03 m before the waypoint, \
         and the robot can arrive 0.10 m from it",
        "[Tempo] passed(atEnd) on the way to waypoint 1 fires on arrival: atEnd projects to \
         1.00 of the way there, which ends at 1.00",
        "[Tempo] passed(beyond) on the way to waypoint 1 fires on arrival: beyond projects to \
         1.50 of the way there, which ends at 1.00",
        "[Tempo] passed(behind) on the way to waypoint 2 fires on arrival: behind projects to \
         2.50 of the way there, which ends at 1.00",
        "[Tempo] passed(middle) on the way to waypoint 2 fires on arrival: middle projects to \
         1.00 of the way there, which ends at 1.00",
        "[Tempo] passed(nearEnd) on the way to waypoint 2 fires on arrival if the robot has \
         not reached it: nearEnd projects to 0.01 of the way there, 1.97 m before the waypoint, \
         and the robot can arrive 2.00 m from it",
    ];
    for alliance in BOTH {
        assert_eq!(
            runtime(&two_legs, alliance).passed_on_arrival_lines(),
            expected,
            "{alliance:?}"
        );
    }
    assert!(runtime(
        &one_leg(vec![passed("middle"), passed("behind")]),
        Alliance::Blue
    )
    .passed_on_arrival_lines()
    .is_empty());
}

#[test]
fn the_c_abi_returns_the_lines_every_binding_prints() {
    use tempo_core::ffi::{
        tempo_auto_free, tempo_auto_new, tempo_auto_passed_on_arrival_lines, tempo_free_pack,
        tempo_load_pack,
    };

    let expected = "[Tempo] passed(nearEnd) on the way to waypoint 1 fires on arrival if the \
                    robot has not reached it: nearEnd projects to 0.99 of the way there, 0.03 m \
                    before the waypoint, and the robot can arrive 0.10 m from it\n[Tempo] \
                    passed(atEnd) on the way to waypoint 1 fires on arrival: atEnd projects to \
                    1.00 of the way there, which ends at 1.00\n[Tempo] passed(beyond) on the way \
                    to waypoint 1 fires on arrival: beyond projects to 1.50 of the way there, \
                    which ends at 1.00";
    unsafe {
        assert_eq!(
            tempo_auto_passed_on_arrival_lines(std::ptr::null_mut(), std::ptr::null_mut(), 0),
            -1,
            "a null handle"
        );
        let pack = tempo_load_pack(PACK.as_ptr(), PACK.len() as u32);
        assert!(!pack.is_null());
        for (json, text) in [
            (every_element().to_string(), expected),
            (one_leg(vec![passed("middle")]).to_string(), ""),
        ] {
            let handle = tempo_auto_new(pack, json.as_ptr(), json.len() as u32, 1);
            assert!(!handle.is_null());
            let length = tempo_auto_passed_on_arrival_lines(handle, std::ptr::null_mut(), 0);
            assert_eq!(length, text.len() as i32, "the full length with no buffer");
            let mut short = [0u8; 12];
            let written =
                tempo_auto_passed_on_arrival_lines(handle, short.as_mut_ptr(), short.len() as u32);
            assert_eq!(
                written,
                text.len() as i32,
                "the full length past a short buffer"
            );
            let prefix = text.len().min(short.len());
            assert_eq!(&short[..prefix], &text.as_bytes()[..prefix]);
            let mut buffer = vec![0u8; 1024];
            let length = tempo_auto_passed_on_arrival_lines(
                handle,
                buffer.as_mut_ptr(),
                buffer.len() as u32,
            );
            assert_eq!(
                std::str::from_utf8(&buffer[..length as usize]).unwrap(),
                text
            );
            tempo_auto_free(handle);
        }
        tempo_free_pack(pack);
    }
}
