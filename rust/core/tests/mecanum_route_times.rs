//! Reproducible mecanum route durations and aim acquisition on a 20 ms ideal plant.

use std::sync::Arc;
use tempo_core::auto_runtime::{
    route_from_json, AutoPhase, AutoRuntime, AutoTick, AutoTickInputs, PlanningMode,
};
use tempo_core::field::{parse_game_pack, Alliance};
use tempo_core::portable_math::PortableMath;
use tempo_core::sim_physics::{SimPhysics, SimPhysicsConfig};

#[test]
fn planned_point_aim_at_cruise_acquires_ninety_degrees_in_under_a_second() {
    route_drive_times(&["point90_at_cruise"], true);
}

#[test]
fn a_planned_point_aim_drives_no_slower_than_the_same_live_aim() {
    route_drive_times(&["point90", "live_point"], false);
}

#[test]
#[ignore]
fn mecanum_route_drive_times() {
    route_drive_times(
        &[
            "forward",
            "strafe",
            "point90",
            "point90_at_cruise",
            "cruise_progress_aim",
            "progress_point",
            "live_point",
            "gated_point",
        ],
        false,
    );
}

fn route_drive_times(names: &[&str], require_fast: bool) {
    let pack = Arc::new(
        parse_game_pack(
            r#"
[meta]
name = "Mecanum timing"
year = 2026
schemaVersion = 1
tempoVersion = "^1.0"
[field]
lengthM = 20.0
widthM = 20.0
origin = "alwaysBlue"
[mirroring.alliance]
strategy = "centerRotate"
fieldCenterM = [10.0, 10.0]
[mirroring.naming]
allianceSwaps = []
symmetrySwaps = []
"#,
        )
        .unwrap(),
    );
    let source = std::fs::read_to_string(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../tests/fixtures/sequencing/aim.route.json"
    ))
    .unwrap();
    let mut planned_time = None;
    let mut live_time = None;
    for &name in names {
        let mut route: serde_json::Value = serde_json::from_str(&source).unwrap();
        route["startPose"] = serde_json::json!([4.0, 4.0, 0.0]);
        let fast_window = name == "cruise_progress_aim";
        let headline = name == "point90_at_cruise";
        route["config"]["mecanum"] = serde_json::json!({
            "strafeEfficiency": 0.8, "turnRadiusM": 0.5
        });
        route["config"]["maxAngularVelocityRadS"] =
            serde_json::json!(if fast_window || headline { 8.0 } else { 12.0 });
        route["config"]["maxAngularAccelerationRadS2"] = serde_json::json!(if headline {
            24.0
        } else if fast_window {
            40.0
        } else {
            80.0
        });
        route["config"]["replan"]["enabled"] = serde_json::json!(false);
        let leg = &mut route["segments"][0];
        leg["constraints"] = serde_json::json!([
            4.0,
            if headline {
                12.0
            } else if fast_window {
                20.0
            } else {
                40.0
            },
            8.1,
            2.0,
            0.0,
            0.0
        ]);
        leg["target"] = if name == "strafe" || name == "cruise_progress_aim" || headline {
            serde_json::json!([4.0, 16.0])
        } else {
            serde_json::json!([16.0, 4.0])
        };
        leg["aims"] = match name {
            "forward" | "strafe" => serde_json::json!([]),
            "progress_point" | "cruise_progress_aim" => {
                serde_json::json!([{"kind":"TOWARD_POINT","x":4.0,"y":1004.0,"atFraction":0.2}])
            }
            "live_point" => serde_json::json!([{"kind":"TOWARD_SUPPLIER","atFraction":0.0}]),
            "gated_point" => {
                serde_json::json!([{"kind":"TOWARD_POINT","x":4.0,"y":1004.0,"conditionKind":"PREDICATE"}])
            }
            _ => serde_json::json!([{"kind":"TOWARD_POINT","x":4.0,"y":1004.0,"atFraction":0.0}]),
        };
        let (mut config, start, segments) = route_from_json(&route.to_string()).unwrap();
        config.planning_mode = PlanningMode::Replay;
        let mut runtime = AutoRuntime::new(pack.clone(), config, start, segments, Alliance::Blue);
        let planning_started = std::time::Instant::now();
        assert!(runtime.warm());
        let planning_us = planning_started.elapsed().as_micros();
        let mut pose = runtime.runtime_start_pose();
        let mut plant = SimPhysics::new(
            pose,
            SimPhysicsConfig {
                tick_s: 0.02,
                motor_lag_tau_s: 0.0,
                accel_limit_mps2: 0.0,
                odom_sigma_xy_m: 0.0,
                odom_sigma_theta_rad: 0.0,
                loop_jitter_sigma_s: 0.0,
                seed: 7,
            },
        );
        let mut reached = None;
        let mut aim_start = None;
        let mut time = 0.0;
        let mut maximum_tick_us = 0_u128;
        while time < 120.0 && !runtime.is_complete() {
            let inputs = AutoTickInputs {
                aim_supplied: vec![4.0, 1004.0],
                aim_when_bits: 1,
                ..AutoTickInputs::default()
            };
            let tick_started = std::time::Instant::now();
            let command = loop {
                match runtime.tick(pose, time, inputs.clone()) {
                    AutoTick::Command(command) => break command,
                    AutoTick::NeedsFreshInputs => continue,
                }
            };
            maximum_tick_us = maximum_tick_us.max(tick_started.elapsed().as_micros());
            if runtime.phase() == AutoPhase::Driving {
                if let Some(target) = runtime.current_segment_target() {
                    if (pose.x_m - target.x_m).hypot_p(pose.y_m - target.y_m) <= 0.05 {
                        runtime.notify_segment_arrived_by_tolerance(time);
                    }
                }
            }
            if aim_start.is_none()
                && runtime.current_target_state(time).is_some_and(|state| {
                    (state.position.x_m - 4.0).hypot_p(state.position.y_m - 4.0) >= 2.4
                })
            {
                aim_start = Some(time);
            }
            pose = plant.step(command).reported_pose;
            time += 0.02;
            if reached.is_none() && (pose.theta_rad - std::f64::consts::FRAC_PI_2).abs() < 0.03 {
                reached = Some(time);
            }
        }
        assert!(runtime.is_complete(), "{name} did not finish: {pose:?}");
        if name == "point90" {
            planned_time = Some(time);
        }
        if name == "live_point" {
            live_time = Some(time);
        }
        let baseline = match name {
            "forward" => 3.08,
            "strafe" => 3.84,
            "cruise_progress_aim" => 6.98,
            "point90_at_cruise" => 6.52,
            _ => 6.50,
        };
        assert!(
            time <= baseline + 1e-9,
            "{name}: {time} s exceeds {baseline} s"
        );
        if require_fast {
            let duration = reached.expect("the aim reaches ninety degrees")
                - if headline {
                    0.0
                } else {
                    aim_start.expect("the aim starts at its progress window")
                };
            // At 50 Hz, the one-second threshold is four ticks above the measured
            // 0.92 s response.
            assert!(duration < 1.0, "ninety-degree point aim took {duration} s");
            assert!(time < 5.0, "the cruise aim route took {time} s");
        }
        println!(
            "mecanum {name}: planning_us={planning_us}, maximum_tick_us={maximum_tick_us}, drive_s={time:.6}, aim90_s={reached:?}, window_turn_s={:?}",
            reached.zip(aim_start).map(|(a, b)| a - b)
        );
    }
    if let (Some(planned), Some(live)) = (planned_time, live_time) {
        assert!(planned <= live, "planned {planned} s, live {live} s");
    }
}
