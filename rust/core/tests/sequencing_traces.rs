//! replays the recorded sequencing traces through the core sequencer
//! (`auto_runtime`) and compares every tick against what the Java wrapper
//! recorded: the acceptance gate of the TempoAuto core migration. Discrete
//! facts compare exactly; floats to 1e-9. A run reports every diverging
//! route with its first differing field, not only the first route.
//!
//! Fixtures live in `tests/fixtures/sequencing/`: `<route>.trace.json` is the recorded
//! trace, `<route>.route.json` the lowered segments the Java Composer
//! produced. Both were recorded from the host sequencer, which has been
//! deleted, so they cannot be regenerated: `TEMPO_REGEN_TRACES` is refused by
//! the Java suite, and a fixture change is a hand edit in a commit that names
//! the behavior that moved.

#![allow(clippy::disallowed_methods)]

use std::sync::Arc;

#[path = "support/sequencing.rs"]
mod sequencing;

use serde_json::Value;
use tempo_core::auto_runtime::{
    route_from_json, AutoFired, AutoFiredKind, AutoPhase, AutoRuntime, AutoSegment, AutoTick,
    AutoTickInputs,
};
use tempo_core::field::{parse_game_pack, Alliance, GamePack, Pose2d};
use tempo_core::follower::ChassisSpeeds;
use tempo_core::sim_physics::{SimPhysics, SimPhysicsConfig};

const TICK_S: f64 = 0.02;
const MAX_DURATION_S: f64 = 60.0;
const EPS: f64 = 1e-9;

const ROUTES: &[&str] = &[
    "single-leg",
    "merged-three",
    "merged-during",
    "junctions",
    "speeds",
    "hooks-blocking",
    "triggers",
    "giveup-failcase",
    "endwhen",
    "tolerance",
    "heading",
    "skip-doomed",
    "flipped",
    "keepin",
    "overrides",
    "flipped-keepin",
    "extension",
    "custom-avoid",
    "aim",
    "hooked",
];

/// the `hooked` route's Java-side hook: `Control.custom` scaling the
/// suggested command by this factor. The core returns the suggestion; the
/// wrapper shell applies the hook while the leg drives, as its control
/// session does, and passes the core's own stop after the route through;
/// this harness plays the shell's role.
const HOOK_SCALE: f64 = 0.85;

fn shell_hook(name: &str, driving: bool, cmd: ChassisSpeeds) -> ChassisSpeeds {
    if name == "hooked" && driving {
        ChassisSpeeds {
            vx_mps: cmd.vx_mps * HOOK_SCALE,
            vy_mps: cmd.vy_mps * HOOK_SCALE,
            omega_rad_ps: cmd.omega_rad_ps * HOOK_SCALE,
        }
    } else {
        cmd
    }
}

fn trace_alliance(route: &Value) -> Alliance {
    match route["runtimeAllianceForTrace"].as_str().unwrap_or("BLUE") {
        "RED" => Alliance::Red,
        "NEUTRAL" => Alliance::Neutral,
        _ => Alliance::Blue,
    }
}

fn fixture(name: &str, kind: &str) -> Value {
    let path = sequencing::path(name, kind);
    serde_json::from_str(&std::fs::read_to_string(&path).unwrap_or_else(|e| {
        panic!(
            "read {}: {e}; tests/fixtures/sequencing/ was recorded from the host sequencer, which \\
             has been deleted, so it cannot be regenerated: restore the file from version \\
             control, or hand-edit it in a commit that names the behavior that moved",
            path.display()
        )
    }))
    .expect("fixture parses")
}

fn pack() -> Arc<GamePack> {
    let toml = std::fs::read_to_string(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../tests/fixtures/planning/fields/rebuilt2026Legacy.toml"
    ))
    .expect("read rebuilt2026Legacy.toml");
    Arc::new(parse_game_pack(&toml).expect("pack parses"))
}

fn f(v: &Value) -> f64 {
    v.as_f64().expect("number")
}

/// resolve a fired hook reference back to its label for trace comparison.
fn label_of(segments: &[AutoSegment], fired: AutoFired) -> String {
    let seg = &segments[fired.segment as usize];
    match fired.kind {
        AutoFiredKind::RunDuring => seg.run_during[fired.index as usize].clone(),
        AutoFiredKind::Trigger | AutoFiredKind::WindowEnd => {
            seg.triggers[fired.index as usize].label.clone()
        }
        AutoFiredKind::FailCase => seg
            .fail_case_label
            .clone()
            .unwrap_or_else(|| "?unlabeled".into()),
        AutoFiredKind::ArriveWith => "arriveWith".into(),
    }
}

// the replay

struct Replay {
    ticks_t: Vec<f64>,
    vx: Vec<f64>,
    vy: Vec<f64>,
    omega: Vec<f64>,
    phase_changes: Vec<(f64, String)>,
    leg_changes: Vec<(f64, usize)>,
    firings: Vec<(f64, String)>,
    duration_s: f64,
    final_pose: Pose2d,
}

/// the Java recorder's loop, tick for tick: tick, snapshot the phase, drive
/// the wrapper seam (instant blocking, tolerance arrival), drain firings,
/// record, step the shared physics.
fn replay(name: &str) -> Replay {
    let path = sequencing::path(name, "route");
    let json = std::fs::read_to_string(path).expect("route fixture");
    let route: Value = serde_json::from_str(&json).expect("route parses");
    let (mut config, start_pose, segments) = route_from_json(&json).expect("route parses");
    config.planning_mode = tempo_core::auto_runtime::PlanningMode::Replay;
    // the traces were recorded on the stock curves
    config.fastest_curves = false;
    let translation_tol = config.default_translation_tolerance_m;
    let mut rt = AutoRuntime::new(
        pack(),
        config,
        start_pose,
        segments.clone(),
        trace_alliance(&route),
    );
    // the runtime-frame start (mirrored when flipped), which the wrapper
    // seeds odometry with.
    let sim_start = rt.runtime_start_pose();

    let mut sim = SimPhysics::new(
        sim_start,
        SimPhysicsConfig {
            tick_s: TICK_S,
            motor_lag_tau_s: 0.0,
            accel_limit_mps2: 0.0,
            odom_sigma_xy_m: 0.0,
            odom_sigma_theta_rad: 0.0,
            loop_jitter_sigma_s: 0.0,
            seed: 42,
        },
    );

    let mut out = Replay {
        ticks_t: vec![],
        vx: vec![],
        vy: vec![],
        omega: vec![],
        phase_changes: vec![],
        leg_changes: vec![],
        firings: vec![],
        duration_s: 0.0,
        final_pose: sim_start,
    };

    let mut reported = sim_start;
    let mut t = 0.0;
    let mut tick_count: i64 = 0;
    let mut last_phase = String::new();
    let mut last_leg: i64 = -1;

    while t <= MAX_DURATION_S && !rt.is_complete() {
        // host predicates, exactly as the Java battery wires them: the only
        // Condition.when trigger in the battery is triggers/w1 (count > 25).
        // the shell's re-entry loop: recompute the (rule-based) inputs when
        // the tick lands in a fresh segment that consumes host answers.
        let cmd = loop {
            let inputs = AutoTickInputs {
                until: name == "endwhen" && tick_count >= 30,
                when_bits: if tick_count > 25 { u64::MAX } else { 0 },
                ..Default::default()
            };
            match rt.tick(reported, t, inputs) {
                AutoTick::Command(cmd) => break cmd,
                AutoTick::NeedsFreshInputs => continue,
            }
        };
        let cmd = shell_hook(name, rt.phase() == AutoPhase::Driving, cmd);
        if name == "hooked" && rt.phase() == AutoPhase::Driving {
            assert!(rt.record_sent_command(t, cmd));
        }
        tick_count += 1;

        let phase = rt.phase();
        match phase {
            AutoPhase::PreBlocking | AutoPhase::PostBlocking => {
                // a simulation runs no commands: blocking completes instantly.
                rt.notify_blocking_done(t);
            }
            AutoPhase::Driving => {
                if let Some(target) = rt.current_segment_target() {
                    let d = (reported.x_m - target.x_m).hypot(reported.y_m - target.y_m);
                    if d <= translation_tol {
                        rt.notify_segment_arrived_by_tolerance(t);
                    }
                }
            }
            _ => {}
        }
        for fired in rt.drain_fired() {
            out.firings.push((t, label_of(&segments, fired)));
        }

        let phase_name = phase.wrapper_name();
        if phase_name != last_phase {
            last_phase = phase_name.to_string();
            out.phase_changes.push((t, last_phase.clone()));
        }
        let leg = rt.current_segment_index() as i64;
        if leg != last_leg {
            last_leg = leg;
            out.leg_changes.push((t, leg as usize));
        }

        out.ticks_t.push(t);
        out.vx.push(cmd.vx_mps);
        out.vy.push(cmd.vy_mps);
        out.omega.push(cmd.omega_rad_ps);

        let step = sim.step(cmd);
        reported = step.reported_pose;
        t = step.t_s;
    }
    out.duration_s = t;
    out.final_pose = reported;
    out
}

// comparison

/// the first point where a replay departs from its recorded trace. `field`
/// carries the route name and the index, e.g. `merged-three.ticks.vx[412]`.
struct Mismatch {
    field: String,
    expected: String,
    actual: String,
}

fn close(field: String, expected: f64, actual: f64) -> Result<(), Mismatch> {
    if (expected - actual).abs() <= EPS {
        Ok(())
    } else {
        Err(Mismatch {
            field,
            expected: format!("{expected:.12}"),
            actual: format!("{actual:.12}"),
        })
    }
}

fn same<T: PartialEq + std::fmt::Debug>(
    field: String,
    expected: T,
    actual: T,
) -> Result<(), Mismatch> {
    if expected == actual {
        Ok(())
    } else {
        Err(Mismatch {
            field,
            expected: format!("{expected:?}"),
            actual: format!("{actual:?}"),
        })
    }
}

fn check_route(name: &str) -> Result<(), Mismatch> {
    let trace = fixture(name, "trace");
    let got = replay(name);
    compare_replay(name, &trace, &got)
}

/// stops at the route's first differing field, in trace order: the tick
/// series, then phase changes, leg changes, firings, duration and final pose.
fn compare_replay(name: &str, trace: &Value, got: &Replay) -> Result<(), Mismatch> {
    let ticks = &trace["ticks"];
    for (series, actual) in [
        ("t", &got.ticks_t),
        ("vx", &got.vx),
        ("vy", &got.vy),
        ("omega", &got.omega),
    ] {
        let expected = ticks[series].as_array().expect("series");
        same(
            format!("{name}.ticks.{series}.len"),
            expected.len(),
            actual.len(),
        )?;
        for (i, (e, a)) in expected.iter().zip(actual.iter()).enumerate() {
            close(format!("{name}.ticks.{series}[{i}]"), f(e), *a)?;
        }
    }

    let phases = trace["phaseChanges"].as_array().expect("phaseChanges");
    same(
        format!("{name}.phaseChanges.len"),
        phases.len(),
        got.phase_changes.len(),
    )?;
    for (i, (e, (at, aname))) in phases.iter().zip(got.phase_changes.iter()).enumerate() {
        let e = e.as_array().unwrap();
        close(format!("{name}.phaseChanges[{i}].t"), f(&e[0]), *at)?;
        same(
            format!("{name}.phaseChanges[{i}]"),
            e[1].as_str().unwrap(),
            aname.as_str(),
        )?;
    }

    let legs = trace["legChanges"].as_array().expect("legChanges");
    same(
        format!("{name}.legChanges.len"),
        legs.len(),
        got.leg_changes.len(),
    )?;
    for (i, (e, (at, aleg))) in legs.iter().zip(got.leg_changes.iter()).enumerate() {
        let e = e.as_array().unwrap();
        close(format!("{name}.legChanges[{i}].t"), f(&e[0]), *at)?;
        same(
            format!("{name}.legChanges[{i}]"),
            e[1].as_u64().unwrap() as usize,
            *aleg,
        )?;
    }

    let firings = trace["firings"].as_array().expect("firings");
    same(
        format!("{name}.firings.len"),
        firings.len(),
        got.firings.len(),
    )?;
    for (i, (e, (at, alabel))) in firings.iter().zip(got.firings.iter()).enumerate() {
        let e = e.as_array().unwrap();
        close(format!("{name}.firings[{i}].t"), f(&e[0]), *at)?;
        same(
            format!("{name}.firings[{i}]"),
            e[1].as_str().unwrap(),
            alabel.as_str(),
        )?;
    }

    close(
        format!("{name}.durationS"),
        f(&trace["durationS"]),
        got.duration_s,
    )?;
    let fp = trace["finalPose"].as_array().expect("finalPose");
    close(format!("{name}.finalPose.x"), f(&fp[0]), got.final_pose.x_m)?;
    close(format!("{name}.finalPose.y"), f(&fp[1]), got.final_pose.y_m)?;
    close(
        format!("{name}.finalPose.h"),
        f(&fp[2]),
        got.final_pose.theta_rad,
    )
}

/// one panic naming every diverging route, so a run reports all of them
/// instead of stopping at the first.
fn assert_all_replayed(failures: Vec<Mismatch>) {
    if failures.is_empty() {
        return;
    }
    let lines: Vec<String> = failures
        .iter()
        .map(|m| format!("  {}: expected {}, got {}", m.field, m.expected, m.actual))
        .collect();
    panic!(
        "{} of {} routes diverge from their recorded trace:\n{}",
        failures.len(),
        ROUTES.len(),
        lines.join("\n")
    );
}

#[test]
fn every_wrapper_trace_replays_identically_through_the_core_sequencer() {
    let failures = ROUTES
        .iter()
        .filter_map(|name| check_route(name).err())
        .collect();
    assert_all_replayed(failures);
}

// the same replay, through the C ABI

/// replays every route through the raw `tempo_auto_*` boundary instead of the
/// Rust API: serialized route in, bitset inputs per tick, fired-hook
/// references out. Proves the ABI carries the whole sequencing contract.
fn ffi_replay(name: &str) -> Replay {
    use tempo_core::ffi::{
        tempo_auto_current_segment, tempo_auto_drain_fired, tempo_auto_free,
        tempo_auto_is_complete, tempo_auto_new, tempo_auto_notify_arrived,
        tempo_auto_notify_blocking_done, tempo_auto_phase, tempo_auto_record_output_v1,
        tempo_auto_runtime_start_pose, tempo_auto_tick, tempo_free_pack, tempo_load_pack,
    };

    let fixture = std::fs::read_to_string(sequencing::path(name, "route")).expect("route fixture");
    let mut route: Value = serde_json::from_str(&fixture).expect("route parses");
    // the replay runs the route as a host replaying a trace does: each plan
    // lands on the tick that asks for it
    route["config"]["planningMode"] = "replay".into();
    route["config"]["fastestCurves"] = false.into();
    let json = route.to_string();
    let (config, _start_pose, segments) = route_from_json(&json).expect("route parses");
    let translation_tol = config.default_translation_tolerance_m;
    let alliance_code = match trace_alliance(&route) {
        Alliance::Blue => 0u8,
        Alliance::Red => 1u8,
        Alliance::Neutral => 2u8,
    };

    let toml = std::fs::read_to_string(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../tests/fixtures/planning/fields/rebuilt2026Legacy.toml"
    ))
    .expect("read pack");

    const PHASE_NAMES: [&str; 7] = [
        "NOT_STARTED",
        "PRE_BLOCKING",
        "DRIVING",
        "POST_BLOCKING",
        "WAITING",
        "DONE",
        "CANCELLED",
    ];

    let pk = parse_game_pack(&toml).expect("pack parses");
    unsafe {
        let pack = tempo_load_pack(toml.as_ptr(), toml.len() as u32);
        assert!(!pack.is_null(), "pack loads");
        let auto = tempo_auto_new(pack, json.as_ptr(), json.len() as u32, alliance_code);
        assert!(!auto.is_null(), "tempo_auto_new");
        let mut start3 = [0.0f64; 3];
        assert_eq!(tempo_auto_runtime_start_pose(auto, start3.as_mut_ptr()), 1);
        let sim_start = Pose2d {
            x_m: start3[0],
            y_m: start3[1],
            theta_rad: start3[2],
        };

        let mut sim = SimPhysics::new(
            sim_start,
            SimPhysicsConfig {
                tick_s: TICK_S,
                motor_lag_tau_s: 0.0,
                accel_limit_mps2: 0.0,
                odom_sigma_xy_m: 0.0,
                odom_sigma_theta_rad: 0.0,
                loop_jitter_sigma_s: 0.0,
                seed: 42,
            },
        );
        let mut out = Replay {
            ticks_t: vec![],
            vx: vec![],
            vy: vec![],
            omega: vec![],
            phase_changes: vec![],
            leg_changes: vec![],
            firings: vec![],
            duration_s: 0.0,
            final_pose: sim_start,
        };
        let mut reported = sim_start;
        let mut t = 0.0;
        let mut tick_count: i64 = 0;
        let mut last_phase = String::new();
        let mut last_leg: i64 = -1;
        let mut speeds = [0.0f64; 3];
        let mut fired = [0u32; 3 * 32];

        while t <= MAX_DURATION_S && tempo_auto_is_complete(auto) == 0 {
            let n = loop {
                let until = u8::from(name == "endwhen" && tick_count >= 30);
                let when_bits = if tick_count > 25 { u64::MAX } else { 0 };
                let n = tempo_auto_tick(
                    auto,
                    reported.x_m,
                    reported.y_m,
                    reported.theta_rad,
                    t,
                    until,
                    when_bits,
                    0,
                    std::ptr::null(),
                    0,
                    speeds.as_mut_ptr(),
                    fired.as_mut_ptr(),
                    32,
                );
                if n != -2 {
                    break n;
                }
            };
            assert!(n >= 0, "tick errored");
            assert!(n <= 32, "fired overflow");
            tick_count += 1;

            let phase_code = tempo_auto_phase(auto) as usize;
            let cmd = shell_hook(
                name,
                phase_code == 2,
                ChassisSpeeds {
                    vx_mps: speeds[0],
                    vy_mps: speeds[1],
                    omega_rad_ps: speeds[2],
                },
            );
            if name == "hooked" && phase_code == 2 {
                assert_eq!(
                    tempo_auto_record_output_v1(auto, t, cmd.vx_mps, cmd.vy_mps, cmd.omega_rad_ps,),
                    0
                );
            }
            match phase_code {
                1 | 3 => tempo_auto_notify_blocking_done(auto, t),
                2 => {
                    // Mirror the authored target to the runtime frame the way
                    // the wrapper's currentSegmentTarget does.
                    let seg = tempo_auto_current_segment(auto) as usize;
                    let target = if alliance_code == 1 {
                        pk.mirror_pose(Pose2d {
                            x_m: segments[seg].target.x_m,
                            y_m: segments[seg].target.y_m,
                            theta_rad: 0.0,
                        })
                    } else {
                        Pose2d {
                            x_m: segments[seg].target.x_m,
                            y_m: segments[seg].target.y_m,
                            theta_rad: 0.0,
                        }
                    };
                    let d = (reported.x_m - target.x_m).hypot(reported.y_m - target.y_m);
                    if d <= translation_tol {
                        tempo_auto_notify_arrived(auto, t);
                    }
                }
                _ => {}
            }
            // a notify can fire outside the tick (an arrival reaches a passed
            // element at or past the leg's end); the recorder's loop drains
            // those in the same loop, after the tick's own references.
            let drained =
                tempo_auto_drain_fired(auto, fired.as_mut_ptr().add(3 * n as usize), 32 - n as u32);
            assert!(drained >= 0, "drain errored");
            let n = n + drained;
            for i in 0..n as usize {
                let fired_ref = AutoFired {
                    segment: fired[3 * i],
                    kind: match fired[3 * i + 1] {
                        0 => AutoFiredKind::RunDuring,
                        1 => AutoFiredKind::Trigger,
                        _ => AutoFiredKind::FailCase,
                    },
                    index: fired[3 * i + 2],
                };
                out.firings.push((t, label_of(&segments, fired_ref)));
            }

            let phase_name = PHASE_NAMES[phase_code];
            if phase_name != last_phase {
                last_phase = phase_name.to_string();
                out.phase_changes.push((t, last_phase.clone()));
            }
            let leg = tempo_auto_current_segment(auto) as i64;
            if leg != last_leg {
                last_leg = leg;
                out.leg_changes.push((t, leg as usize));
            }

            out.ticks_t.push(t);
            out.vx.push(cmd.vx_mps);
            out.vy.push(cmd.vy_mps);
            out.omega.push(cmd.omega_rad_ps);

            let step = sim.step(cmd);
            reported = step.reported_pose;
            t = step.t_s;
        }
        out.duration_s = t;
        out.final_pose = reported;
        tempo_auto_free(auto);
        tempo_free_pack(pack);
        out
    }
}

fn check_route_via(name: &str, got: Replay) -> Result<(), Mismatch> {
    let trace = fixture(name, "trace");
    compare_replay(name, &trace, &got)
}

#[test]
fn every_wrapper_trace_replays_identically_through_the_c_abi() {
    let failures = ROUTES
        .iter()
        .filter_map(|name| check_route_via(name, ffi_replay(name)).err())
        .collect();
    assert_all_replayed(failures);
}

#[test]
fn frozen_routes_with_removed_control_modes_are_rejected() {
    for name in ["geometric", "pathtight"] {
        let route = fixture(name, "route");
        let error = route_from_json(&route.to_string()).expect_err("removed mode");
        assert!(
            error.contains("unsupported controller") && error.contains("followBase"),
            "{name}: {error}"
        );
    }
}

#[test]
fn attenuated_control_preserves_the_one_leg_driving_time() {
    for got in [replay("hooked"), ffi_replay("hooked")] {
        let done = got
            .phase_changes
            .iter()
            .find(|(_, phase)| phase == "DONE")
            .unwrap()
            .0;
        assert!(done <= 1.62 + EPS, "driving took {done} s");
        assert!(
            got.duration_s <= 1.66 + EPS,
            "route took {} s",
            got.duration_s
        );
        let peak = got
            .vx
            .iter()
            .zip(&got.vy)
            .map(|(x, y)| x.hypot(*y))
            .fold(0.0_f64, f64::max);
        assert!(peak > 3.5, "peak speed {peak} m/s");
    }
    assert!(replay("single-leg").duration_s <= 1.36 + EPS);
}
