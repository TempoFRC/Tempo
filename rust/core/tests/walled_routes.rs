//! Routes on a 16 x 8 m field with a wall from (3.0, 2.0) to (3.5, 8.0) and
//! its rotational twin from (12.5, 0.0) to (13.0, 6.0), driven to completion
//! with instant hooks and a robot that moves exactly as commanded.

#![allow(clippy::disallowed_methods)]

use std::sync::Arc;

use serde_json::{json, Value};
use tempo_core::auto_runtime::{route_from_json, AutoFired, AutoRuntime, AutoTick, AutoTickInputs};
use tempo_core::field::{parse_game_pack, Alliance, GamePack, Pose2d};
use tempo_core::follower::ChassisSpeeds;

const TICK_S: f64 = 0.02;
const WALLED_PACK: &str = r#"
[meta]
name = "Walled"
year = 2026
version = 1

[field]
lengthM = 16.0
widthM = 8.0
origin = "alwaysBlue"
symmetry = "rotational"

[[obstacles]]
id = "wall"
shape = "rectangle"
minM = [3.0, 2.0]
maxM = [3.5, 8.0]

[[obstacles]]
id = "wallTwin"
shape = "rectangle"
minM = [12.5, 0.0]
maxM = [13.0, 6.0]
"#;

/// Inside the wall: no route reaches it.
const IN_WALL: [f64; 2] = [3.25, 5.0];

fn pack() -> Arc<GamePack> {
    Arc::new(parse_game_pack(WALLED_PACK).expect("pack parses"))
}

fn plain_leg(x: f64, y: f64, start_heading_rad: f64) -> Value {
    json!({
        "target": [x, y],
        "constraints": [3.0, 3.0, 6.0, 0.0, 0.0, 0.0],
        "rotation": {
            "startHeadingRad": start_heading_rad,
            "faceTravel": false,
            "keyframes": []
        },
        "runBefore": [],
        "runDuring": ["after"],
        "runAfter": [],
        "triggers": [],
        "junction": {"type": "smooth", "fraction": 0.7},
        "followBase": "TRAJECTORY",
        "followScalar": 0.0,
        "curveStyle": "SMOOTH"
    })
}

fn route(start: [f64; 3], segments: Vec<Value>) -> Value {
    json!({
        "schema": "tempo.sequencing-route/v1",
        "originAlliance": "BLUE",
        "startPose": start,
        "config": {
            "robotRadiusM": 0.3,
            "gains": [3.0, 0.0, 0.1, 4.0, 0.0, 0.1],
            "replan": {
                "enabled": true,
                "trackingErrorThresholdM": 0.25,
                "minIntervalS": 0.1,
                "blendDurationS": 0.25,
                "asyncReplan": false
            },
            "translationTolM": 0.05,
            "rotationTolRad": 0.05,
            "preplanAhead": 2
        },
        "segments": segments
    })
}

fn runtime(route: &Value, alliance: Alliance) -> AutoRuntime {
    let (mut config, start, segments) = route_from_json(&route.to_string()).expect("route lowers");
    config.planning_mode = tempo_core::auto_runtime::PlanningMode::Replay;
    AutoRuntime::new(pack(), config, start, segments, alliance)
}

struct Run {
    runtime: AutoRuntime,
    fired: Vec<AutoFired>,
    commands: Vec<ChassisSpeeds>,
    end: Pose2d,
}

fn drive(route: &Value, alliance: Alliance) -> Run {
    let mut runtime = runtime(route, alliance);
    let mut pose = runtime.runtime_start_pose();
    let mut fired = Vec::new();
    let mut commands = Vec::new();
    let mut t = 0.0;
    while t <= 40.0 && !runtime.is_complete() {
        let command = loop {
            match runtime.tick(pose, t, AutoTickInputs::default()) {
                AutoTick::Command(command) => break command,
                AutoTick::NeedsFreshInputs => continue,
            }
        };
        runtime.notify_blocking_done(t);
        fired.extend(runtime.drain_fired());
        commands.push(command);
        let (sin, cos) = pose.theta_rad.sin_cos();
        pose = Pose2d {
            x_m: pose.x_m + (command.vx_mps * cos - command.vy_mps * sin) * TICK_S,
            y_m: pose.y_m + (command.vx_mps * sin + command.vy_mps * cos) * TICK_S,
            theta_rad: pose.theta_rad + command.omega_rad_ps * TICK_S,
        };
        t += TICK_S;
    }
    assert!(runtime.is_complete(), "the route must finish");
    Run {
        runtime,
        fired,
        commands,
        end: pose,
    }
}

fn distance(pose: Pose2d, x: f64, y: f64) -> f64 {
    (pose.x_m - x).hypot(pose.y_m - y)
}

#[test]
fn an_ordinary_leg_after_a_skipped_first_leg_probes_from_the_live_pose() {
    // leg 1 must stay inside a box around the start. On the red alliance the
    // box mirrors to the red side, where the robot is; a probe from the
    // authored start would begin outside the box and find no route.
    let mut doomed = plain_leg(IN_WALL[0], IN_WALL[1], 0.0);
    doomed.as_object_mut().unwrap().remove("junction");
    let mut boxed = plain_leg(2.5, 4.3, 0.0);
    boxed.as_object_mut().unwrap().remove("junction");
    boxed["keepIn"] = json!([{"type": "rect", "minX": 1.0, "minY": 4.0, "maxX": 2.9, "maxY": 6.0}]);
    let authored = route([2.0, 5.0, 0.0], vec![doomed, boxed]);
    for alliance in [Alliance::Blue, Alliance::Red] {
        let run = drive(&authored, alliance);
        assert_eq!(run.runtime.skipped_segments(), &[0], "{alliance:?}");
        let target = match alliance {
            Alliance::Red => (16.0 - 2.5, 8.0 - 4.3),
            _ => (2.5, 4.3),
        };
        assert!(
            distance(run.end, target.0, target.1) < 0.1,
            "{alliance:?}: {:?}",
            run.end
        );
    }
}

/// Java and Python wrap a pose's heading into [-pi, pi] when it is built; C++
/// keeps it as written. The same authored route therefore reaches the core
/// with a keyframe, or a start heading chained from one, a whole turn apart.
fn wrapped_like_java(heading_rad: f64) -> f64 {
    use std::f64::consts::{PI, TAU};
    let mut a = heading_rad;
    while a > PI {
        a -= TAU;
    }
    while a < -PI {
        a += TAU;
    }
    a
}

/// A route whose first leg's end keyframe, the start headings chained from
/// it and the last leg's keyframe lie a whole turn outside [-pi, pi], or the
/// same route with every heading wrapped the way Java and Python build it.
fn headings_a_turn_apart(footprint: bool, accel_limited: bool, wrap: &dyn Fn(f64) -> f64) -> Value {
    use std::f64::consts::{FRAC_PI_2, TAU};
    let end = wrap(FRAC_PI_2 + TAU);
    let mut first = plain_leg(2.0, 1.0, 0.0);
    first.as_object_mut().unwrap().remove("junction");
    first["rotation"]["keyframes"] = json!([[1.0, end, null]]);
    let mut route = route(
        [2.0, 5.0, 0.0],
        vec![first, plain_leg(4.0, 1.0, end), {
            let mut last = plain_leg(4.0, 2.5, end);
            last["rotation"]["keyframes"] = json!([[1.0, wrap(-3.0 * FRAC_PI_2 - TAU), null]]);
            last
        }],
    );
    if footprint {
        let h = 0.3;
        route["config"]["footprint"] = json!([[-h, -h], [h, -h], [h, h], [-h, h]]);
        route["config"]["footprintPlainCircle"] = json!(false);
    }
    if accel_limited {
        route["config"]["maxAngularAccelerationRadS2"] = json!(6.0);
    }
    route
}

/// The core wraps every heading it compares, so the two routes drive alike:
/// the same hooks at the same ticks, and commands that agree to rounding.
/// With an angular acceleration limit on the blue alliance they differ by at
/// most 3e-15 rad/s; otherwise they are equal.
#[test]
fn a_heading_a_whole_turn_away_drives_the_same_route() {
    let raw = |h: f64| h;
    for alliance in [Alliance::Blue, Alliance::Red] {
        for footprint in [false, true] {
            for accel_limited in [false, true] {
                let as_written = drive(
                    &headings_a_turn_apart(footprint, accel_limited, &raw),
                    alliance,
                );
                let wrapped = drive(
                    &headings_a_turn_apart(footprint, accel_limited, &wrapped_like_java),
                    alliance,
                );
                let case = format!("{alliance:?} footprint={footprint} accel={accel_limited}");
                assert_eq!(as_written.fired, wrapped.fired, "{case}");
                assert_eq!(as_written.commands.len(), wrapped.commands.len(), "{case}");
                let worst = as_written
                    .commands
                    .iter()
                    .zip(&wrapped.commands)
                    .map(|(a, b)| {
                        (a.vx_mps - b.vx_mps)
                            .abs()
                            .max((a.vy_mps - b.vy_mps).abs())
                            .max((a.omega_rad_ps - b.omega_rad_ps).abs())
                    })
                    .fold(0.0, f64::max);
                assert!(worst < 1e-12, "{case}: commands differ by {worst:e}");
            }
        }
    }
}
