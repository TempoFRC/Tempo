//! Run with `cargo run --release -p tempo-core --example loop_cost`.
//! Reports median wall time over seven samples; native timing covers each tick
//! and its host notifications, with construction and warm-up outside the timer.

use std::hint::black_box;
use std::sync::Arc;
use std::time::Instant;

use serde_json::json;
use tempo_core::auto_runtime::{route_from_json, AutoPhase, AutoRuntime, AutoTick, AutoTickInputs};
use tempo_core::field::{parse_game_pack, wrap_pi, Alliance};
use tempo_core::output_limit::{bounded, FieldCommand, OutputLimits};
use tempo_core::portable_math::{self, PortableMath};
use tempo_core::sim_physics::{SimPhysics, SimPhysicsConfig};

#[path = "../tests/support/output_limit_oracle.rs"]
mod oracle;

fn cmd(x: f64, y: f64, w: f64) -> FieldCommand {
    FieldCommand {
        vx_mps: x,
        vy_mps: y,
        omega_rad_s: w,
    }
}

fn median(values: &mut [f64]) -> f64 {
    values.sort_by(f64::total_cmp);
    values[values.len() / 2]
}

fn limiter() {
    let limits = OutputLimits {
        max_speed_mps: 4.0,
        max_acceleration_mps2: 6.0,
        max_centripetal_mps2: 4.0,
        max_angular_velocity_rad_s: 6.0,
        max_angular_acceleration_rad_s2: 12.0,
    };
    for name in ["inside", "accel", "turn", "brake-turn", "mix"] {
        let pairs: Vec<_> = (0..1000)
            .map(|i| {
                let kind = if name == "mix" {
                    match i % 100 {
                        0..=37 => "inside",
                        38..=57 => "accel",
                        58..=77 => "turn",
                        _ => "brake-turn",
                    }
                } else {
                    name
                };
                let a = i as f64 * 0.006;
                match kind {
                    "inside" => {
                        let v = 1.0 + i as f64 * 0.001;
                        (cmd(v, 0.2, 0.1), cmd(v + 0.05, 0.21, 0.12))
                    }
                    "accel" => {
                        let v = i as f64 * 0.003;
                        (cmd(v, 0.0, 0.0), cmd(v + 1.0, 0.0, 0.0))
                    }
                    "turn" => (
                        cmd(3.0 * a.cos_p(), 3.0 * a.sin_p(), 1.0),
                        cmd(3.0 * (a + 0.4).cos_p(), 3.0 * (a + 0.4).sin_p(), 1.0),
                    ),
                    _ => (
                        cmd(3.5 * a.cos_p(), 3.5 * a.sin_p(), 0.0),
                        cmd(0.5 * (a + 1.2).cos_p(), 0.5 * (a + 1.2).sin_p(), 3.0),
                    ),
                }
            })
            .collect();
        let mut before = Vec::new();
        let mut after = Vec::new();
        for sample in 0..8 {
            for version in 0..2 {
                let original = (sample + version) % 2 == 0;
                let call = if original { oracle::bounded } else { bounded };
                let start = Instant::now();
                for _ in 0..20 {
                    for &(from, desired) in &pairs {
                        black_box(call(black_box(from), black_box(desired), 0.02, limits));
                    }
                }
                if sample != 0 {
                    let samples = if original { &mut before } else { &mut after };
                    samples.push(start.elapsed().as_nanos() as f64 / 20_000.0);
                }
            }
        }
        println!(
            "bounded {name:10}: oracle {:8.1} ns, current {:8.1} ns",
            median(&mut before),
            median(&mut after)
        );
    }
}

fn native_ticks() {
    let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    let pack = Arc::new(
        parse_game_pack(
            &std::fs::read_to_string(root.join("assets/fields/rebuilt-2026.toml")).unwrap(),
        )
        .unwrap(),
    );
    // Workshop: Box Drill, from the shipped Java swerve example's TempoRoutines.
    let targets = [
        (2.70, 4.03, 0.0),
        (2.70, 4.60, std::f64::consts::FRAC_PI_2),
        (3.25, 4.60, std::f64::consts::PI),
        (3.25, 4.03, 0.0),
    ];
    let segments: Vec<_> = targets
        .iter()
        .enumerate()
        .map(|(leg, &(x, y, heading))| {
            let start_heading = if leg == 0 { 0.0 } else { targets[leg - 1].2 };
            json!({
                "target": [x, y], "constraints": [2.4, 5.3, 9.81, 0.0, 0.0, 0.0],
                "rotation": {"startHeadingRad": start_heading, "faceTravel": false,
                    "keyframes": [[1.0, heading]]},
                "runBefore": [], "runDuring": [], "runAfter": [], "triggers": [],
                "hasUntil": false, "followBase": "TRAJECTORY", "followScalar": 0.0,
                "curveStyle": "SMOOTH"
            })
        })
        .collect();
    let route = json!({
        "schema": "tempo.sequencing-route/v1", "route": "Workshop: Box Drill",
        "startPose": [3.58, 4.03, 0.0], "originAlliance": "BLUE", "avoidZoneMask": "0",
        "config": {
            "robotRadiusM": 0.6151639314036543, "obstacleMarginM": 0.1,
            "gains": [8.0, 0.0, 0.0, 6.0, 0.0, 0.0],
            "replan": {"enabled": true, "trackingErrorThresholdM": 0.24606557256146175,
                "minIntervalS": 0.1, "blendDurationS": 0.25, "asyncReplan": false},
            "translationTolM": 0.05, "rotationTolRad": 0.05235987755982989,
            "preplanAhead": 2, "maxAngularVelocityRadS": 12.618112537691239,
            "outputAngularAccelerationRadS2": 32.50098555530304, "followerLatencyS": 0.02,
            "footprint": [[0.4318, -0.43815], [0.4318, 0.43815], [-0.4191, 0.43815], [-0.4191, -0.43815]],
            "footprintPlainCircle": false, "planningMode": "replay"
        }, "segments": segments
    }).to_string();
    let mut samples = Vec::new();
    let mut expected = None;
    for repetition in 0..8 {
        let (config, start, segments) = route_from_json(&route).unwrap();
        let mut runtime = AutoRuntime::new(pack.clone(), config, start, segments, Alliance::Blue);
        assert!(runtime.warm());
        let mut sim = SimPhysics::new(
            start,
            SimPhysicsConfig {
                tick_s: 0.02,
                motor_lag_tau_s: 0.0,
                accel_limit_mps2: 0.0,
                odom_sigma_xy_m: 0.0,
                odom_sigma_theta_rad: 0.0,
                loop_jitter_sigma_s: 0.0,
                seed: 42,
            },
        );
        let mut pose = start;
        let mut times = Vec::new();
        let mut commands = Vec::new();
        for tick in 0..3000 {
            let now = tick as f64 * 0.02;
            let start = Instant::now();
            let command = loop {
                match runtime.tick(pose, now, AutoTickInputs::default()) {
                    AutoTick::Command(command) => break command,
                    AutoTick::NeedsFreshInputs => continue,
                }
            };
            match runtime.phase() {
                AutoPhase::PreBlocking | AutoPhase::PostBlocking => {
                    runtime.notify_blocking_done(now)
                }
                AutoPhase::Driving => {
                    if let Some(target) = runtime.current_segment_target() {
                        let heading_reached =
                            runtime.current_target_heading_rad().map_or(true, |h| {
                                wrap_pi(pose.theta_rad - h).abs() <= 0.05235987755982989
                            });
                        if heading_reached
                            && (pose.x_m - target.x_m).hypot_p(pose.y_m - target.y_m) <= 0.05
                        {
                            runtime.notify_segment_arrived_by_tolerance(now);
                        }
                    }
                }
                _ => {}
            }
            runtime.drain_fired();
            times.push(start.elapsed().as_nanos() as f64);
            commands.push([command.vx_mps, command.vy_mps, command.omega_rad_ps].map(f64::to_bits));
            pose = sim.step(command).reported_pose;
            if runtime.is_complete() {
                break;
            }
        }
        assert!(runtime.is_complete());
        assert!(runtime.skipped_segments().is_empty());
        if let Some(expected) = &expected {
            assert_eq!(&commands, expected);
        } else {
            expected = Some(commands);
        }
        if repetition != 0 {
            samples.push(times.iter().sum::<f64>() / times.len() as f64);
        }
    }
    let commands = expected.unwrap();
    let digest = commands
        .iter()
        .flatten()
        .fold(0xcbf29ce484222325_u64, |hash, word| {
            (hash ^ word).wrapping_mul(0x100000001b3)
        });
    println!(
        "native tick (Box Drill): {:8.1} ns mean, {} ticks, digest {digest:016x}",
        median(&mut samples),
        commands.len()
    );
}

fn main() {
    limiter();
    native_ticks();
}
