//! Aim windows and live aims through the route JSON: a window arms at its
//! start and retires at its end, handing the heading back to the planned
//! profile, and a live supplier's value steers as a heading or a point.

use serde_json::{json, Value};
use std::sync::Arc;
use tempo_core::auto_runtime::{route_from_json, AutoRuntime, AutoTick, AutoTickInputs};
use tempo_core::field::{parse_game_pack, wrap_pi, Alliance, GamePack, Pose2d};
use tempo_core::portable_math::PortableMath;

const TICK_S: f64 = 0.02;
const START_X: f64 = 2.0;
const END_X: f64 = 10.0;

fn pack() -> Arc<GamePack> {
    Arc::new(
        parse_game_pack(
            r#"
[meta]
name = "Open floor"
year = 2026
version = 1
[field]
lengthM = 16.0
widthM = 8.0
origin = "alwaysBlue"
symmetry = "none"
"#,
        )
        .unwrap(),
    )
}

fn route(aims: Value) -> Value {
    json!({
        "schema": "tempo.sequencing-route/v1",
        "originAlliance": "BLUE",
        "startPose": [START_X, 4.0, 0.0],
        "config": {
            "robotRadiusM": 0.4,
            "gains": [3.0, 0.0, 0.0, 6.0, 0.0, 0.0],
            "replan": {
                "enabled": false,
                "trackingErrorThresholdM": 0.25,
                "minIntervalS": 0.1,
                "blendDurationS": 0.25,
                "asyncReplan": false
            },
            "translationTolM": 0.05,
            "rotationTolRad": 0.05,
            "preplanAhead": 0,
            "planningMode": "replay"
        },
        "segments": [{
            "target": [END_X, 4.0],
            "constraints": [2.0, 3.0, 6.0, 0.0, 0.0, 0.0],
            "rotation": {"startHeadingRad": 0.0, "faceTravel": false, "keyframes": []},
            "runBefore": [],
            "runDuring": [],
            "runAfter": [],
            "triggers": [],
            "followBase": "TRAJECTORY",
            "followScalar": 0.0,
            "curveStyle": "SMOOTH",
            "aims": aims
        }]
    })
}

/// Drives the route with an ideal holonomic chassis that applies each
/// command for one tick, and returns `(fraction of the leg's length, heading)`
/// per tick. `supplied` answers the live aims' slots.
fn drive(route: &Value, supplied: &[f64]) -> Vec<(f64, f64)> {
    drive_with(route, pack(), Alliance::Blue, |_, _| (0, supplied.to_vec()))
        .iter()
        .map(|tick| {
            (
                (tick.pose.x_m - START_X) / (END_X - START_X),
                tick.pose.theta_rad,
            )
        })
        .collect()
}

struct Tick {
    pose: Pose2d,
    omega: f64,
}

/// Drives the route on `alliance` with an ideal holonomic chassis that
/// applies each command for one tick. `inputs` answers the aims' predicate
/// bits and supplier slots from the time and pose.
fn drive_with(
    route: &Value,
    pack: Arc<GamePack>,
    alliance: Alliance,
    mut inputs: impl FnMut(f64, Pose2d) -> (u64, Vec<f64>),
) -> Vec<Tick> {
    let (config, start, segments) = route_from_json(&route.to_string()).unwrap();
    let mut runtime = AutoRuntime::new(pack, config, start, segments, alliance);
    let mut pose = runtime.runtime_start_pose();
    let mut ticks = Vec::new();
    for frame in 0..2000 {
        let now = frame as f64 * TICK_S;
        let (bits, supplied) = inputs(now, pose);
        let inputs = AutoTickInputs {
            aim_when_bits: bits,
            aim_supplied: supplied,
            ..AutoTickInputs::default()
        };
        let command = loop {
            match runtime.tick(pose, now, inputs.clone()) {
                AutoTick::Command(command) => break command,
                AutoTick::NeedsFreshInputs => continue,
            }
        };
        runtime.notify_blocking_done(now);
        ticks.push(Tick {
            pose,
            omega: command.omega_rad_ps,
        });
        if runtime.is_complete() {
            return ticks;
        }
        let (sin, cos) = pose.theta_rad.sin_cos_p();
        pose = Pose2d {
            x_m: pose.x_m + (command.vx_mps * cos - command.vy_mps * sin) * TICK_S,
            y_m: pose.y_m + (command.vx_mps * sin + command.vy_mps * cos) * TICK_S,
            theta_rad: wrap_pi(pose.theta_rad + command.omega_rad_ps * TICK_S),
        };
    }
    panic!("the route never finished");
}

fn heading_near(samples: &[(f64, f64)], fraction: f64) -> f64 {
    samples
        .iter()
        .min_by(|a, b| (a.0 - fraction).abs().total_cmp(&(b.0 - fraction).abs()))
        .unwrap()
        .1
}

#[test]
fn a_window_aims_inside_its_span_and_hands_back_the_planned_heading_at_its_end() {
    let windowed = drive(
        &route(
            json!([{"kind": "HEADING", "angleRad": 1.0, "atFraction": 0.2, "untilFraction": 0.5}]),
        ),
        &[],
    );
    assert!(heading_near(&windowed, 0.1).abs() < 0.05, "{windowed:?}");
    assert!(
        (heading_near(&windowed, 0.45) - 1.0).abs() < 0.1,
        "{windowed:?}"
    );
    let end = windowed.last().unwrap().1;
    assert!(end.abs() < 0.05, "a retired window left the robot at {end}");

    let open = drive(
        &route(json!([{"kind": "HEADING", "angleRad": 1.0, "atFraction": 0.2}])),
        &[],
    );
    assert!((open.last().unwrap().1 - 1.0).abs() < 0.05, "{open:?}");
}

#[test]
fn a_retired_window_hands_the_heading_to_the_aim_armed_before_it() {
    let samples = drive(
        &route(json!([
            {"kind": "HEADING", "angleRad": -0.8, "atFraction": 0.0},
            {"kind": "HEADING", "angleRad": 0.8, "atFraction": 0.3, "untilFraction": 0.6}
        ])),
        &[],
    );
    assert!(
        (heading_near(&samples, 0.2) + 0.8).abs() < 0.1,
        "{samples:?}"
    );
    assert!(
        (heading_near(&samples, 0.55) - 0.8).abs() < 0.1,
        "{samples:?}"
    );
    assert!(
        (samples.last().unwrap().1 + 0.8).abs() < 0.05,
        "{samples:?}"
    );
}

#[test]
fn a_window_passed_in_one_step_never_steers() {
    // arms and retires on the tick progress jumps past both ends.
    let samples = drive(
        &route(
            json!([{"kind": "HEADING", "angleRad": 1.0, "atFraction": 0.3, "untilFraction": 0.3000001}]),
        ),
        &[],
    );
    assert!(samples.iter().all(|(_, h)| h.abs() < 0.05), "{samples:?}");
}

#[test]
fn a_live_supplier_steers_as_a_heading_or_as_a_point() {
    let aims = json!([{"kind": "SUPPLIED", "atFraction": 0.0}]);
    let heading = drive(&route(aims.clone()), &[0.7, f64::NAN]);
    assert!(
        (heading.last().unwrap().1 - 0.7).abs() < 0.05,
        "{heading:?}"
    );

    // a point straight above the leg's end: the robot faces +y as it arrives.
    let point = drive(&route(aims.clone()), &[END_X, 7.0]);
    let end = point.last().unwrap().1;
    assert!((end - std::f64::consts::FRAC_PI_2).abs() < 0.05, "{end}");

    // no value: the planned hold.
    let none = drive(&route(aims), &[f64::NAN, f64::NAN]);
    assert!(none.iter().all(|(_, h)| h.abs() < 0.05), "{none:?}");
}

#[test]
fn a_window_end_must_follow_its_start() {
    let messages: Value = serde_json::from_str(
        &std::fs::read_to_string(concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/../../tests/fixtures/api/rotationMessages.json"
        ))
        .unwrap(),
    )
    .unwrap();
    let expect = |key: &str| {
        messages["route"][key]
            .as_str()
            .unwrap()
            .replace("{segment}", "0")
    };
    for (aim, key) in [
        (
            json!({"kind": "HEADING", "angleRad": 1.0, "untilFraction": 0.5}),
            "untilWithoutStart",
        ),
        (
            json!({"kind": "HEADING", "angleRad": 1.0, "atFraction": 0.5, "untilFraction": 0.5}),
            "untilOrder",
        ),
        (
            json!({"kind": "HEADING", "angleRad": 1.0, "atFraction": 0.5, "untilFraction": 1.5}),
            "untilOrder",
        ),
    ] {
        let err = route_from_json(&route(json!([aim])).to_string()).unwrap_err();
        assert_eq!(err, expect(key), "{aim}");
    }
}

fn rotational_pack() -> Arc<GamePack> {
    Arc::new(
        parse_game_pack(
            r#"
[meta]
name = "Open floor, rotational"
year = 2026
version = 1
[field]
lengthM = 16.0
widthM = 8.0
origin = "alwaysBlue"
symmetry = "rotational"
"#,
        )
        .unwrap(),
    )
}

#[test]
fn a_window_closing_on_a_capped_aim_slews_back_at_its_cap() {
    // aimTarget(0.2, 0.6, HUB, 90 deg/s) with HUB straight above the leg's middle.
    let cap = std::f64::consts::FRAC_PI_2;
    let mut route = route(json!([{
        "kind": "TOWARD_POINT", "x": 6.0, "y": 7.0,
        "atFraction": 0.2, "untilFraction": 0.6, "turnRateRadS": cap
    }]));
    route["config"]["maxAngularVelocityRadS"] = json!(6.0);
    let ticks = drive_with(&route, pack(), Alliance::Blue, |_, _| (0, Vec::new()));
    let fraction = |tick: &Tick| (tick.pose.x_m - START_X) / (END_X - START_X);
    let after: Vec<_> = ticks.iter().filter(|tick| fraction(tick) > 0.6).collect();
    assert!(!after.is_empty());
    // a step back to the planned heading would ask the heading loop for a
    // turn far beyond the cap on the first tick after the window.
    let worst = after
        .iter()
        .map(|tick| tick.omega.abs())
        .fold(0.0, f64::max);
    assert!(
        worst < 2.0 * cap,
        "worst turn rate after the window {worst}"
    );
    assert!(ticks.last().unwrap().pose.theta_rad.abs() < 0.05);
}

#[test]
fn a_handoff_between_aims_slews_instead_of_stepping() {
    let mut route = route(json!([
        {"kind": "HEADING", "angleRad": -1.2, "atFraction": 0.0},
        {"kind": "HEADING", "angleRad": 1.2, "atFraction": 0.4, "untilFraction": 0.7}
    ]));
    route["config"]["maxAngularVelocityRadS"] = json!(1.0);
    let ticks = drive_with(&route, pack(), Alliance::Blue, |_, _| (0, Vec::new()));
    // the first aim takes its heading as the leg starts; after that, 2.4 rad
    // at 1 rad/s keeps every turn near the robot's limit.
    let worst = ticks
        .iter()
        .filter(|tick| tick.pose.x_m > 3.0)
        .map(|tick| tick.omega.abs())
        .fold(0.0, f64::max);
    assert!(worst < 3.0, "worst turn rate {worst}");
}

#[test]
fn a_state_condition_steers_only_while_it_holds_and_arms_again() {
    let route = route(json!([{"kind": "HEADING", "angleRad": 1.0, "conditionKind": "PREDICATE"}]));
    // the predicate holds over two spans of the drive.
    let holds = |x: f64| (3.5..5.0).contains(&x) || (7.0..8.5).contains(&x);
    let ticks = drive_with(&route, pack(), Alliance::Blue, |_, pose| {
        (u64::from(holds(pose.x_m)), Vec::new())
    });
    let near = |x: f64| {
        ticks
            .iter()
            .min_by(|a, b| (a.pose.x_m - x).abs().total_cmp(&(b.pose.x_m - x).abs()))
            .unwrap()
            .pose
            .theta_rad
    };
    assert!(near(3.0).abs() < 0.05);
    assert!((near(4.9) - 1.0).abs() < 0.15, "{}", near(4.9));
    assert!(near(6.8).abs() < 0.15, "{}", near(6.8));
    assert!((near(8.4) - 1.0).abs() < 0.15, "{}", near(8.4));
    assert!(ticks.last().unwrap().pose.theta_rad.abs() < 0.05);
}

#[test]
fn an_edge_condition_keeps_its_aim_to_the_end_of_the_leg() {
    // passed(...) fires once; the aim then holds to the leg's end even though
    // nothing fires again.
    let pack = Arc::new(
        parse_game_pack(
            r#"
[meta]
name = "Open floor with a marker"
year = 2026
version = 1
[field]
lengthM = 16.0
widthM = 8.0
origin = "alwaysBlue"
symmetry = "none"
[[regions]]
id = "marker"
shape = "rectangle"
minM = [4.0, 0.5]
maxM = [4.5, 1.0]
"#,
        )
        .unwrap(),
    );
    let route = route(json!([{
        "kind": "HEADING", "angleRad": 1.0, "conditionKind": "PASSED", "conditionName": "marker"
    }]));
    let ticks = drive_with(&route, pack, Alliance::Blue, |_, _| (0, Vec::new()));
    assert!((ticks.last().unwrap().pose.theta_rad - 1.0).abs() < 0.05);
}

#[test]
fn a_windowed_point_aim_mirrors_with_the_red_alliance() {
    let route = route(json!([{
        "kind": "TOWARD_POINT", "x": 6.0, "y": 7.0, "atFraction": 0.2, "untilFraction": 0.6
    }]));
    let blue = drive_with(&route, rotational_pack(), Alliance::Blue, |_, _| {
        (0, Vec::new())
    });
    let red = drive_with(&route, rotational_pack(), Alliance::Red, |_, _| {
        (0, Vec::new())
    });
    assert_eq!(blue.len(), red.len());
    for (b, r) in blue.iter().zip(&red) {
        assert!((r.pose.x_m - (16.0 - b.pose.x_m)).abs() < 1e-6);
        assert!((r.pose.y_m - (8.0 - b.pose.y_m)).abs() < 1e-6);
        assert!(
            wrap_pi(r.pose.theta_rad - b.pose.theta_rad - std::f64::consts::PI).abs() < 1e-6,
            "blue {} red {}",
            b.pose.theta_rad,
            r.pose.theta_rad
        );
    }
}

#[test]
fn a_live_value_is_never_mirrored() {
    let route = route(json!([{"kind": "SUPPLIED", "atFraction": 0.0, "untilFraction": 0.8}]));
    // a heading is field-frame as given.
    let red = drive_with(&route, rotational_pack(), Alliance::Red, |_, _| {
        (0, vec![0.7, f64::NAN])
    });
    let at = |ticks: &[Tick], x: f64| {
        ticks
            .iter()
            .min_by(|a, b| (a.pose.x_m - x).abs().total_cmp(&(b.pose.x_m - x).abs()))
            .unwrap()
            .pose
            .theta_rad
    };
    // red drives from x = 14 toward x = 6; the window covers x in [7.6, 14].
    assert!((at(&red, 8.5) - 0.7).abs() < 0.05, "{}", at(&red, 8.5));
    // a point is runtime-frame as given: straight below the robot near x = 8.
    let red = drive_with(&route, rotational_pack(), Alliance::Red, |_, pose| {
        (0, vec![pose.x_m, 0.0])
    });
    assert!(
        (at(&red, 8.5) + std::f64::consts::FRAC_PI_2).abs() < 0.05,
        "{}",
        at(&red, 8.5)
    );
}

/// The most a heading loop asks for while its reference turns at `rate`: the
/// rate itself plus the heading gain (6 in `route`) on up to three ticks of
/// lag. A heading reference that steps asks for several times more.
fn tracking(rate: f64) -> f64 {
    rate * (1.0 + 6.0 * 3.0 * TICK_S)
}

/// The largest turn rate the runtime commands over the leg's stretch
/// `from..to` (fractions of the leg's length).
fn worst_turn_rate(ticks: &[Tick], from: f64, to: f64) -> f64 {
    ticks
        .iter()
        .filter(|tick| (from..to).contains(&((tick.pose.x_m - START_X) / (END_X - START_X))))
        .map(|tick| tick.omega.abs())
        .fold(0.0, f64::max)
}

#[test]
fn a_capped_aim_starting_mid_leg_turns_no_faster_than_its_cap() {
    // aimTarget(0.2, 0.6, HUB, 90 deg/s): the entry used to step to the bearing.
    let cap = std::f64::consts::FRAC_PI_2;
    let route = route(json!([{
        "kind": "TOWARD_POINT", "x": 6.0, "y": 7.0,
        "atFraction": 0.2, "untilFraction": 0.6, "turnRateRadS": cap
    }]));
    let ticks = drive_with(&route, pack(), Alliance::Blue, |_, _| (0, Vec::new()));
    let entry = worst_turn_rate(&ticks, 0.1, 0.4);
    assert!(
        entry <= tracking(cap),
        "entry turn rate {entry} against a cap of {cap}"
    );
}

#[test]
fn an_uncapped_aim_starting_mid_leg_turns_no_faster_than_the_robot_limit() {
    let mut route = route(json!([{"kind": "HEADING", "angleRad": 1.0, "atFraction": 0.3}]));
    route["config"]["maxAngularVelocityRadS"] = json!(1.0);
    let ticks = drive_with(&route, pack(), Alliance::Blue, |_, _| (0, Vec::new()));
    let entry = worst_turn_rate(&ticks, 0.2, 0.6);
    assert!(
        entry <= tracking(1.0),
        "entry turn rate {entry} against a limit of 1 rad/s"
    );
}

#[test]
fn the_leg_angular_limit_lowers_the_robot_limit_for_an_aim() {
    let mut route = route(json!([{"kind": "HEADING", "angleRad": 1.0, "atFraction": 0.3}]));
    route["config"]["maxAngularVelocityRadS"] = json!(4.0);
    route["segments"][0]["constraints"] = json!([2.0, 3.0, 6.0, 0.0, 0.0, 0.0, 1.0, 0.0]);
    let ticks = drive_with(&route, pack(), Alliance::Blue, |_, _| (0, Vec::new()));
    let entry = worst_turn_rate(&ticks, 0.2, 0.6);
    assert!(
        entry <= tracking(1.0),
        "entry turn rate {entry} against a leg limit of 1 rad/s"
    );
}

#[test]
fn a_state_condition_aim_arming_again_turns_no_faster_than_its_cap() {
    let cap = 1.0;
    let route = route(json!([{
        "kind": "HEADING", "angleRad": 1.0, "conditionKind": "PREDICATE", "turnRateRadS": cap
    }]));
    let holds = |x: f64| (3.5..5.0).contains(&x) || (7.0..8.5).contains(&x);
    let ticks = drive_with(&route, pack(), Alliance::Blue, |_, pose| {
        (u64::from(holds(pose.x_m)), Vec::new())
    });
    let worst = ticks
        .iter()
        .map(|tick| tick.omega.abs())
        .fold(0.0, f64::max);
    assert!(
        worst <= tracking(cap),
        "turn rate {worst} against a cap of {cap}"
    );
}

#[test]
fn a_live_aim_losing_its_value_slews_back_to_the_plan() {
    let mut route = route(json!([{"kind": "SUPPLIED", "atFraction": 0.0, "turnRateRadS": 1.0}]));
    route["config"]["maxAngularVelocityRadS"] = json!(4.0);
    let ticks = drive_with(&route, pack(), Alliance::Blue, |_, pose| {
        let value = if (4.0..6.0).contains(&pose.x_m) {
            1.0
        } else {
            f64::NAN
        };
        (0, vec![value, f64::NAN])
    });
    let worst = ticks
        .iter()
        .map(|tick| tick.omega.abs())
        .fold(0.0, f64::max);
    assert!(
        worst <= tracking(1.0),
        "turn rate {worst} against a cap of 1 rad/s"
    );
}
