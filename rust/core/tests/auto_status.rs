//! the auto status across the C ABI: one call returns what the single
//! queries return at the same moment, `tempo_auto_tick_status` ticks exactly
//! as `tempo_auto_tick` does, and the path and look-ahead keys stand only
//! while the polylines they name stand, in both planning modes, through
//! replans, look-ahead landings and leg handoffs.

use std::ffi::c_void;
use tempo_core::portable_math::PortableMath;

#[path = "support/sequencing.rs"]
mod sequencing;

use tempo_core::ffi::{
    tempo_auto_current_segment, tempo_auto_current_target, tempo_auto_current_target_heading,
    tempo_auto_expected_pose, tempo_auto_free, tempo_auto_missed_segments, tempo_auto_new,
    tempo_auto_notify_arrived, tempo_auto_phase, tempo_auto_planned_poses,
    tempo_auto_planned_poses_ahead, tempo_auto_progress, tempo_auto_replan_stats,
    tempo_auto_segment_elapsed, tempo_auto_skipped_segments, tempo_auto_status, tempo_auto_tick,
    tempo_auto_tick_status, tempo_auto_wedged, tempo_free_pack, tempo_last_error, tempo_load_pack,
    TEMPO_AUTO_STATUS_LEN,
};

const LEN: usize = TEMPO_AUTO_STATUS_LEN as usize;
const TICK_S: f64 = 0.02;
const PATH_SAMPLES: u32 = 250;
const AHEAD_SAMPLES: u32 = 80;

fn pack() -> *mut c_void {
    let path = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../../tests/fixtures/planning/fields/rebuilt2026Legacy.toml");
    let toml = std::fs::read_to_string(&path).unwrap_or_else(|e| panic!("{path:?}: {e}"));
    let pack = unsafe { tempo_load_pack(toml.as_ptr(), toml.len() as u32) };
    assert!(!pack.is_null());
    pack
}

/// a recorded route with its planning mode named.
fn route(id: &str, mode: &str) -> String {
    let path = sequencing::path(id, "route");
    let text = std::fs::read_to_string(&path).unwrap_or_else(|e| panic!("{path:?}: {e}"));
    let mut json: serde_json::Value = serde_json::from_str(&text).unwrap();
    json["config"]["planningMode"] = serde_json::Value::from(mode);
    json.to_string()
}

fn same(a: f64, b: f64) -> bool {
    a.to_bits() == b.to_bits() || (a.is_nan() && b.is_nan())
}

/// the status slots, read one query at a time.
unsafe fn single_queries(auto: *mut c_void, now_s: f64) -> [f64; 18] {
    let mut out = [f64::NAN; 18];
    out[0] = f64::from(tempo_auto_phase(auto));
    out[1] = f64::from(tempo_auto_current_segment(auto));
    let (mut completed, mut last, mut failed) = (0u32, 0.0f64, false);
    tempo_auto_replan_stats(auto, &mut completed, &mut last, &mut failed);
    out[2] = f64::from(completed);
    out[3] = last;
    out[4] = if failed { 1.0 } else { 0.0 };
    out[5] = f64::from(tempo_auto_skipped_segments(auto, std::ptr::null_mut(), 0));
    out[6] = f64::from(tempo_auto_missed_segments(auto, std::ptr::null_mut(), 0));
    out[7] = f64::from(tempo_auto_wedged(auto));
    out[8] = tempo_auto_segment_elapsed(auto, now_s);
    let mut pose = [0.0; 3];
    out[9] = f64::from(tempo_auto_expected_pose(auto, now_s, pose.as_mut_ptr()));
    if out[9] == 1.0 {
        out[10..13].copy_from_slice(&pose);
    }
    let mut target = [0.0; 2];
    out[13] = f64::from(tempo_auto_current_target(auto, target.as_mut_ptr()));
    if out[13] == 1.0 {
        out[14..16].copy_from_slice(&target);
    }
    let mut heading = 0.0;
    out[16] = f64::from(tempo_auto_current_target_heading(auto, &mut heading));
    if out[16] == 1.0 {
        out[17] = heading;
    }
    out
}

unsafe fn assert_status_matches_queries(
    auto: *mut c_void,
    status: &[f64; LEN],
    now_s: f64,
    at: &str,
) {
    let single = single_queries(auto, now_s);
    for (slot, expected) in single.iter().enumerate() {
        assert!(
            same(status[slot], *expected),
            "{at}: status slot {slot} is {} where the single query gives {expected}",
            status[slot]
        );
    }
    let distance = if status[13] != 0.0 {
        (status[25] - status[14]).hypot_p(status[26] - status[15])
    } else {
        f64::NAN
    };
    assert!(same(status[24], distance), "{at}: target distance");
    let mut progress = [0.0; 3];
    assert_eq!(tempo_auto_progress(auto, now_s, progress.as_mut_ptr()), 1);
    assert!(
        same(status[23], progress[2]),
        "{at}: auto clock {} vs {}",
        status[23],
        progress[2]
    );
}

unsafe fn sample(auto: *mut c_void, ahead: bool) -> Vec<f64> {
    if ahead {
        let max_total = AHEAD_SAMPLES * 8;
        let mut out = vec![0.0; 3 * max_total as usize];
        let n = tempo_auto_planned_poses_ahead(auto, AHEAD_SAMPLES, out.as_mut_ptr(), max_total);
        out.truncate(3 * n as usize);
        out
    } else {
        let mut out = vec![0.0; 3 * PATH_SAMPLES as usize];
        let n = tempo_auto_planned_poses(auto, PATH_SAMPLES, out.as_mut_ptr());
        out.truncate(3 * n as usize);
        out
    }
}

/// a robot that follows its command and is shoved sideways at `shove_s`, so
/// replanning routes install new plans.
struct Robot {
    pose: [f64; 3],
    shoved: bool,
}

impl Robot {
    fn step(&mut self, speeds: &[f64; 3], now_s: f64, shove_s: f64) {
        let (sin, cos) = self.pose[2].sin_cos_p();
        self.pose[0] += (speeds[0] * cos - speeds[1] * sin) * TICK_S;
        self.pose[1] += (speeds[0] * sin + speeds[1] * cos) * TICK_S;
        self.pose[2] += speeds[2] * TICK_S;
        if !self.shoved && now_s >= shove_s {
            self.shoved = true;
            self.pose[1] += 0.4;
        }
    }
}

/// drive `id` to its end with `tempo_auto_tick_status` beside a twin driven
/// with `tempo_auto_tick`, checking every tick that the two command alike,
/// that the status is what the single queries say, and that a key that
/// stands names an unchanged polyline. Returns how many times each key moved
/// and how many replans installed.
fn drive(id: &str, mode: &str) -> (usize, usize, f64) {
    let pack = pack();
    let json = route(id, mode);
    let alliance = 0u8;
    let (statused, plain) = unsafe {
        (
            tempo_auto_new(pack, json.as_ptr(), json.len() as u32, alliance),
            tempo_auto_new(pack, json.as_ptr(), json.len() as u32, alliance),
        )
    };
    assert!(!statused.is_null() && !plain.is_null());
    let start: serde_json::Value =
        serde_json::from_str::<serde_json::Value>(&json).unwrap()["startPose"].clone();
    let mut robot = Robot {
        pose: [
            start[0].as_f64().unwrap(),
            start[1].as_f64().unwrap(),
            start[2].as_f64().unwrap(),
        ],
        shoved: false,
    };
    let mut twin = Robot {
        pose: robot.pose,
        shoved: false,
    };
    let (mut path_moves, mut ahead_moves, mut replans) = (0, 0, 0.0f64);
    let mut last: Option<([f64; LEN], Vec<f64>, Vec<f64>)> = None;
    let mut now_s = 0.0;
    for tick in 0..3000 {
        let mut speeds = [0.0; 3];
        let mut twin_speeds = [0.0; 3];
        let mut fired = [0u32; 3 * 16];
        let mut twin_fired = [0u32; 3 * 16];
        let mut status = [f64::NAN; LEN];
        let (rc, twin_rc) = unsafe {
            (
                tempo_auto_tick_status(
                    statused,
                    robot.pose[0],
                    robot.pose[1],
                    robot.pose[2],
                    now_s,
                    0,
                    0,
                    0,
                    std::ptr::null(),
                    0,
                    speeds.as_mut_ptr(),
                    fired.as_mut_ptr(),
                    16,
                    status.as_mut_ptr(),
                    TEMPO_AUTO_STATUS_LEN,
                ),
                tempo_auto_tick(
                    plain,
                    twin.pose[0],
                    twin.pose[1],
                    twin.pose[2],
                    now_s,
                    0,
                    0,
                    0,
                    std::ptr::null(),
                    0,
                    twin_speeds.as_mut_ptr(),
                    twin_fired.as_mut_ptr(),
                    16,
                ),
            )
        };
        let at = format!("{id} ({mode}) tick {tick}");
        if mode == "replay" {
            // replay plans in the tick that needs each plan, so the twins
            // repeat each other bit for bit
            assert_eq!(rc, twin_rc, "{at}");
            assert_eq!(
                speeds.map(f64::to_bits),
                twin_speeds.map(f64::to_bits),
                "{at}"
            );
            assert_eq!(fired, twin_fired, "{at}");
        }
        assert!(rc >= 0, "{at}: tick returned {rc}");
        assert_eq!(
            status[25].to_bits(),
            robot.pose[0].to_bits(),
            "{at}: tick X"
        );
        assert_eq!(
            status[26].to_bits(),
            robot.pose[1].to_bits(),
            "{at}: tick Y"
        );
        unsafe {
            assert_status_matches_queries(statused, &status, now_s, &at);
            let mut again = [f64::NAN; LEN];
            assert_eq!(
                tempo_auto_status(statused, now_s, again.as_mut_ptr(), TEMPO_AUTO_STATUS_LEN),
                LEN as i32
            );
            for slot in 0..LEN {
                assert!(
                    same(again[slot], status[slot]),
                    "{at}: slot {slot} read again"
                );
            }
            let path = sample(statused, false);
            let ahead = sample(statused, true);
            if let Some((before, before_path, before_ahead)) = &last {
                if before[18..20] == status[18..20] {
                    assert_eq!(
                        &path, before_path,
                        "{at}: the path key stood but the path moved"
                    );
                } else {
                    path_moves += 1;
                }
                if before[20..22] == status[20..22] {
                    assert_eq!(
                        &ahead, before_ahead,
                        "{at}: the look-ahead key stood but it moved"
                    );
                } else {
                    ahead_moves += 1;
                }
            }
            // the host's arrival report, as a route command makes it
            if status[0] == 2.0 && status[13] == 1.0 {
                let dx = robot.pose[0] - status[14];
                let dy = robot.pose[1] - status[15];
                if dx.hypot_p(dy) <= 0.05 {
                    tempo_auto_notify_arrived(statused, now_s);
                    tempo_auto_notify_arrived(plain, now_s);
                    let mut after = [f64::NAN; LEN];
                    tempo_auto_status(statused, now_s, after.as_mut_ptr(), TEMPO_AUTO_STATUS_LEN);
                    assert_status_matches_queries(
                        statused,
                        &after,
                        now_s,
                        &format!("{at} after arrival"),
                    );
                    status = after;
                }
            }
            last = Some((status, sample(statused, false), sample(statused, true)));
        }
        replans = replans.max(status[2]);
        if status[0] == 5.0 || status[0] == 6.0 {
            break;
        }
        robot.step(&speeds, now_s, 1.0);
        twin.step(&twin_speeds, now_s, 1.0);
        now_s += TICK_S;
        if mode == "robot" {
            // a robot loop leaves the workers the rest of its period
            std::thread::sleep(std::time::Duration::from_millis(2));
        }
    }
    unsafe {
        tempo_auto_free(statused);
        tempo_auto_free(plain);
        tempo_free_pack(pack);
    }
    (path_moves, ahead_moves, replans)
}

#[test]
fn the_status_is_what_the_queries_say_and_its_keys_name_the_polylines_in_replay() {
    let mut replanned = false;
    for id in [
        "junctions",
        "merged-three",
        "heading",
        "flipped",
        "triggers",
    ] {
        let (path_moves, ahead_moves, replans) = drive(id, "replay");
        assert!(path_moves > 0, "{id}: the path key never moved");
        if id == "junctions" {
            assert!(ahead_moves > 0, "{id}: the look-ahead key never moved");
        }
        replanned |= replans > 0.0;
    }
    assert!(replanned, "no route replanned after the shove");
}

#[test]
fn the_keys_name_the_polylines_while_workers_land_plans() {
    let (path_moves, ahead_moves, _) = drive("junctions", "robot");
    assert!(
        path_moves > 0 && ahead_moves > 0,
        "{path_moves} path, {ahead_moves} ahead moves"
    );
}

#[test]
fn a_status_needs_a_handle_and_writes_only_what_fits() {
    let pack = pack();
    let json = route("single-leg", "replay");
    let auto = unsafe { tempo_auto_new(pack, json.as_ptr(), json.len() as u32, 0) };
    let mut out = [7.0; 4];
    unsafe {
        assert_eq!(
            tempo_auto_status(std::ptr::null_mut(), 0.0, out.as_mut_ptr(), 4),
            -1
        );
        assert_eq!(tempo_auto_status(auto, 0.0, std::ptr::null_mut(), 4), -1);
        assert_eq!(
            tempo_auto_status(auto, 0.0, std::ptr::null_mut(), 0),
            LEN as i32
        );
        assert_eq!(
            tempo_auto_status(auto, 0.0, out.as_mut_ptr(), 2),
            LEN as i32
        );
        // not started, leg 0, and nothing past the two slots asked for
        assert_eq!(out, [0.0, 0.0, 7.0, 7.0]);
        tempo_auto_free(auto);
        tempo_free_pack(pack);
    }
}

/// a binding's helper thread asks the core to put it below the loop, as the
/// planning workers run, whatever the thread that started it ran at.
#[cfg(target_os = "linux")]
#[test]
fn a_helper_thread_runs_below_the_loop_once_it_asks() {
    use std::os::raw::{c_int, c_uint};
    extern "C" {
        fn sched_getscheduler(pid: c_int) -> c_int;
        fn getpriority(which: c_int, who: c_uint) -> c_int;
    }
    let (asked, policy, nice) = std::thread::spawn(|| {
        let asked = tempo_core::ffi::tempo_run_below_the_loop();
        // SAFETY: libc queries of the calling thread
        unsafe { (asked, sched_getscheduler(0), getpriority(0, 0)) }
    })
    .join()
    .expect("the helper thread ran");
    assert_eq!(asked, 1);
    assert_eq!(
        policy, 3,
        "the helper runs under policy {policy}, not SCHED_BATCH"
    );
    assert_eq!(nice, 19);
}

/// the error slot as text.
fn last_error() -> String {
    let text = tempo_last_error();
    if text.is_null() {
        return String::new();
    }
    unsafe { std::ffi::CStr::from_ptr(text) }
        .to_string_lossy()
        .into_owned()
}

/// a refused status read says why in the error slot, as every other entry
/// point does.
#[test]
fn a_refused_status_read_names_its_cause() {
    let mut out = [0.0; 4];
    unsafe {
        assert_eq!(
            tempo_auto_status(std::ptr::null_mut(), 0.0, out.as_mut_ptr(), 4),
            -1
        );
    }
    assert_eq!(last_error(), "auto handle is null");
}

/// a panic inside a status read returns -1 with the panic in the error slot.
/// A read moves no sequencer state, so the handle ticks on afterwards.
#[cfg(debug_assertions)]
#[test]
fn a_panicking_status_read_names_the_panic_and_leaves_the_handle_usable() {
    let pack = pack();
    let json = route("single-leg", "replay");
    let auto = unsafe { tempo_auto_new(pack, json.as_ptr(), json.len() as u32, 0) };
    assert!(!auto.is_null());
    let mut status = [0.0; LEN];
    let mut speeds = [0.0; 3];
    unsafe {
        tempo_core::ffi::auto_status_test_inject_panic_once(auto);
        assert_eq!(
            tempo_auto_status(auto, 0.0, status.as_mut_ptr(), TEMPO_AUTO_STATUS_LEN),
            -1
        );
        let error = last_error();
        assert!(
            error.starts_with("panic in tempo_auto_status: injected"),
            "{error}"
        );
        let rc = tempo_auto_tick(
            auto,
            0.0,
            0.0,
            0.0,
            0.0,
            0,
            0,
            0,
            std::ptr::null(),
            0,
            speeds.as_mut_ptr(),
            std::ptr::null_mut(),
            0,
        );
        assert!(rc >= 0, "the tick after a failed read returned {rc}");
        tempo_auto_free(auto);
        tempo_free_pack(pack);
    }
}

/// a panic writing the status after a tick that commanded the robot keeps the
/// tick's -1 contract: zeroed speeds, the panic in the error slot, and a
/// poisoned handle that refuses the next tick the same way.
#[cfg(debug_assertions)]
#[test]
fn a_panic_reading_the_status_after_a_tick_stops_the_robot_and_poisons_the_handle() {
    let pack = pack();
    let json = route("single-leg", "replay");
    let auto = unsafe { tempo_auto_new(pack, json.as_ptr(), json.len() as u32, 0) };
    assert!(!auto.is_null());
    let mut status = [0.0; LEN];
    let mut speeds = [0.0; 3];
    let mut pose = [0.0; 3];
    unsafe fn tick(
        auto: *mut c_void,
        pose: [f64; 3],
        now_s: f64,
        speeds: &mut [f64; 3],
        status: &mut [f64; LEN],
    ) -> i32 {
        let mut fired = [0u32; 3 * 16];
        tempo_auto_tick_status(
            auto,
            pose[0],
            pose[1],
            pose[2],
            now_s,
            0,
            0,
            0,
            std::ptr::null(),
            0,
            speeds.as_mut_ptr(),
            fired.as_mut_ptr(),
            16,
            status.as_mut_ptr(),
            TEMPO_AUTO_STATUS_LEN,
        )
    }
    unsafe {
        // tick until the route commands motion, so a zeroed command is a change
        let mut now_s = 0.0;
        let mut moving = false;
        for _ in 0..200 {
            let rc = tick(auto, pose, now_s, &mut speeds, &mut status);
            assert!(rc >= 0, "tick at {now_s} returned {rc}");
            if speeds.iter().any(|v| v.abs() > 1e-6) {
                moving = true;
                break;
            }
            if status[9] == 1.0 {
                pose = [status[10], status[11], status[12]];
            }
            now_s += TICK_S;
        }
        assert!(moving, "the route never commanded motion");
        now_s += TICK_S;
        tempo_core::ffi::auto_status_test_inject_panic_once(auto);
        speeds = [9.0; 3];
        assert_eq!(tick(auto, pose, now_s, &mut speeds, &mut status), -1);
        assert_eq!(speeds, [0.0; 3], "the failed call left a command standing");
        let error = last_error();
        assert!(
            error.starts_with("panic in tempo_auto_tick_status reading the status: injected"),
            "{error}"
        );
        speeds = [9.0; 3];
        assert_eq!(
            tick(auto, pose, now_s + TICK_S, &mut speeds, &mut status),
            -1
        );
        assert_eq!(speeds, [0.0; 3]);
        assert!(last_error().contains("poisoned"), "{}", last_error());
        tempo_auto_free(auto);
        tempo_free_pack(pack);
    }
}

/// a binding's helper whose work a loop waits for asks the core to run it
/// beside the loop, as the urgent planning worker runs: `SCHED_BATCH` at nice
/// 0, from the normal policy the thread that started it ran under. A nice
/// value above 0 that thread had is kept, since lowering it needs a privilege.
#[cfg(target_os = "linux")]
#[test]
fn a_helper_thread_a_loop_waits_on_runs_beside_the_loop_once_it_asks() {
    use std::os::raw::c_int;
    extern "C" {
        fn sched_getscheduler(pid: c_int) -> c_int;
        fn getpriority(which: c_int, who: u32) -> c_int;
    }
    // SAFETY: a libc query of the calling thread
    let own = unsafe { getpriority(0, 0) };
    let (asked, policy, nice) = std::thread::spawn(|| {
        let asked = tempo_core::ffi::tempo_run_beside_the_loop();
        // SAFETY: libc queries of the calling thread
        unsafe { (asked, sched_getscheduler(0), getpriority(0, 0)) }
    })
    .join()
    .expect("the helper thread ran");
    // 1 only where the thread now runs at nice 0
    assert_eq!(
        asked,
        u8::from(own <= 0),
        "started from a thread at nice {own}"
    );
    assert_eq!(
        policy, 3,
        "the helper runs under policy {policy}, not SCHED_BATCH"
    );
    assert_eq!(nice, own.max(0), "started from a thread at nice {own}");
}
