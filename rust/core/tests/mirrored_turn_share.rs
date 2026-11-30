//! A route driven on the red alliance plans its turns as on the blue.
//!
//! A swerve module's wheel speed is shared between translation and turning:
//! a leg that turns while it drives slows so that `v + |w| r` stays within
//! the module speed. The share is the drivetrain's, whichever alliance the
//! route is mirrored to. A red route planned without it turned 90 degrees
//! over 2 m at 4.5 m/s and 3.6 rad/s, 6.0 m/s at the wheels of a 4.57 m/s
//! drive, where the blue route slowed to 3.3 m/s and turned at 3.0 rad/s.

#![allow(clippy::disallowed_methods)]

use std::sync::Arc;

use serde_json::{json, Value};
use tempo_core::auto_runtime::{route_from_json, AutoRuntime, AutoTick, AutoTickInputs};
use tempo_core::field::{parse_game_pack, wrap_pi, Alliance, GamePack};

const MODULE_SPEED_MPS: f64 = 4.57;
const MODULE_RADIUS_M: f64 = 0.4243;

fn pack() -> Arc<GamePack> {
    let toml = std::fs::read_to_string(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../tests/fixtures/planning/fields/rebuilt2026Legacy.toml"
    ))
    .expect("read rebuilt2026Legacy.toml");
    Arc::new(parse_game_pack(&toml).expect("pack parses"))
}

/// 4 m across the neutral zone, turning to 90 degrees by halfway and back.
fn route(module_speed: bool) -> Value {
    let path = concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../tests/fixtures/sequencing/heading.route.json"
    );
    let mut route: Value =
        serde_json::from_str(&std::fs::read_to_string(path).expect("heading route")).unwrap();
    route["startPose"] = json!([6.0, 2.0, 0.0]);
    if module_speed {
        route["config"]["moduleSpeed"] = json!([MODULE_SPEED_MPS, MODULE_RADIUS_M]);
    }
    let mut leg = route["segments"][0].clone();
    leg["target"] = json!([10.0, 2.0]);
    leg["constraints"] = json!([MODULE_SPEED_MPS, 9.0, 9.0, 0.0, 0.0, 0.0]);
    leg["rotation"] = json!({
        "startHeadingRad": 0.0,
        "faceTravel": false,
        "keyframes": [[0.5, std::f64::consts::FRAC_PI_2, null], [1.0, 0.0, null]]
    });
    route["segments"] = json!([leg]);
    route
}

/// The planned `(heading, speed)` every 50 ms of the leg on `alliance`, the
/// heading in the frame the route was written in.
fn plan(route: &Value, alliance: Alliance) -> Vec<(f64, f64)> {
    let (mut config, start, segments) = route_from_json(&route.to_string()).expect("route parses");
    config.planning_mode = tempo_core::auto_runtime::PlanningMode::Replay;
    let mut rt = AutoRuntime::new(pack(), config, start, segments, alliance);
    let pose = rt.runtime_start_pose();
    while !matches!(
        rt.tick(pose, 0.0, AutoTickInputs::default()),
        AutoTick::Command(_)
    ) {}
    let turned = if alliance == Alliance::Red {
        std::f64::consts::PI
    } else {
        0.0
    };
    (0..40)
        .map(|i| {
            let state = rt
                .current_target_state(0.05 * i as f64)
                .expect("the leg has a plan");
            (
                wrap_pi(state.target_heading_rad - turned),
                state.velocity.magnitude(),
            )
        })
        .collect()
}

#[test]
fn a_red_route_shares_the_module_speed_as_the_blue_one_does() {
    let shared = route(true);
    let blue = plan(&shared, Alliance::Blue);
    let red = plan(&shared, Alliance::Red);
    for (i, (blue, red)) in blue.iter().zip(&red).enumerate() {
        assert!(
            wrap_pi(blue.0 - red.0).abs() < 1e-9 && (blue.1 - red.1).abs() < 1e-9,
            "{} s: blue {blue:?}, red {red:?}",
            0.05 * i as f64
        );
    }
    // the share binds: wheels stay within the module speed on both, and the
    // same leg without it asks for more
    let wheel = |plan: &[(f64, f64)]| {
        plan.windows(2)
            .map(|w| w[0].1 + wrap_pi(w[1].0 - w[0].0).abs() / 0.05 * MODULE_RADIUS_M)
            .fold(0.0_f64, f64::max)
    };
    for (name, plan) in [("blue", &blue), ("red", &red)] {
        assert!(
            wheel(plan) < MODULE_SPEED_MPS * 1.03,
            "{name}: {} m/s at the wheels",
            wheel(plan)
        );
    }
    let unshared = plan(&route(false), Alliance::Red);
    assert!(
        wheel(&unshared) > MODULE_SPEED_MPS * 1.15,
        "without a module speed the leg asks for {} m/s",
        wheel(&unshared)
    );
}
