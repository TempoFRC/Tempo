//! C ABI telemetry must preserve the public Vec sampler's grid and tangent
//! headings while writing only the requested prefix, without temporary heaps.

use std::alloc::{GlobalAlloc, Layout, System};
use std::cell::Cell;
use std::ffi::c_void;
use std::ptr::{null, null_mut};
use std::sync::Arc;

use serde_json::json;
use tempo_core::auto_runtime::{route_from_json, AutoPhase, AutoRuntime, AutoTick, AutoTickInputs};
use tempo_core::ffi::{
    tempo_auto_cancel, tempo_auto_current_segment, tempo_auto_free, tempo_auto_new,
    tempo_auto_notify_arrived, tempo_auto_phase, tempo_auto_planned_poses,
    tempo_auto_planned_poses_ahead, tempo_auto_tick, tempo_auto_warm, tempo_free_pack,
    tempo_load_pack, tempo_replanner_free, tempo_replanner_new, tempo_replanner_planned_poses,
    CPoint2d, CPose2d, CReplannerConfig, CRotationKeyframe,
};
use tempo_core::field::{parse_game_pack, Alliance, Pose2d};
use tempo_core::portable_math::PortableMath;
use tempo_core::replanner::Replanner;

thread_local! {
    static COUNTING: Cell<bool> = const { Cell::new(false) };
    static ALLOCATIONS: Cell<usize> = const { Cell::new(0) };
}

fn allocated() {
    COUNTING.with(|enabled| {
        if enabled.get() {
            ALLOCATIONS.with(|n| n.set(n.get() + 1));
        }
    });
}

struct CountingAllocator;

unsafe impl GlobalAlloc for CountingAllocator {
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        allocated();
        unsafe { System.alloc(layout) }
    }
    unsafe fn alloc_zeroed(&self, layout: Layout) -> *mut u8 {
        allocated();
        unsafe { System.alloc_zeroed(layout) }
    }
    unsafe fn realloc(&self, ptr: *mut u8, layout: Layout, size: usize) -> *mut u8 {
        allocated();
        unsafe { System.realloc(ptr, layout, size) }
    }
    unsafe fn dealloc(&self, ptr: *mut u8, layout: Layout) {
        unsafe { System.dealloc(ptr, layout) }
    }
}

#[global_allocator]
static ALLOCATOR: CountingAllocator = CountingAllocator;

fn count_allocations(f: impl FnOnce() -> u32) -> (u32, usize) {
    struct Disable;
    impl Drop for Disable {
        fn drop(&mut self) {
            COUNTING.with(|enabled| enabled.set(false));
        }
    }
    ALLOCATIONS.with(|n| n.set(0));
    COUNTING.with(|enabled| enabled.set(true));
    let guard = Disable;
    let result = f();
    drop(guard);
    (result, ALLOCATIONS.with(Cell::get))
}

const PACK: &str = r#"
[meta]
name = "Bounded native sampling"
year = 2026
version = 1
[field]
lengthM = 20.0
widthM = 20.0
origin = "alwaysBlue"
symmetry = "none"
"#;
const START: Pose2d = Pose2d {
    x_m: 1.0,
    y_m: 1.0,
    theta_rad: 0.0,
};
// pin the ABI maximum independently of the implementation's constant.
const CAP: usize = 65_536;
const CANARY: u64 = 0x7ff8_1234_5678_9abc;

struct Pack(*mut c_void);
impl Pack {
    fn new() -> Self {
        let handle = unsafe { tempo_load_pack(PACK.as_ptr(), PACK.len() as u32) };
        assert!(!handle.is_null());
        Self(handle)
    }
}
impl Drop for Pack {
    fn drop(&mut self) {
        unsafe { tempo_free_pack(self.0) };
    }
}

struct NativeReplanner(*mut c_void);
impl NativeReplanner {
    fn new(pack: &Pack, pure_turn: bool) -> Self {
        // every member is a numeric C scalar, raw pointer, or aggregate thereof.
        let mut config: CReplannerConfig = unsafe { std::mem::zeroed() };
        config.pack = pack.0;
        config.robot_radius_m = 0.3;
        config.constraints.max_velocity_mps = 3.0;
        config.constraints.max_acceleration_mps2 = 2.0;
        config.constraints.max_centripetal_mps2 = 2.0;
        config.gains.kp_xy = 1.0;
        config.gains.kp_theta = 1.0;
        config.start_pose = CPose2d {
            x_m: 1.0,
            y_m: 1.0,
            heading_rad: 0.0,
        };
        config.end_position = CPoint2d {
            x_m: if pure_turn { 1.0 } else { 5.0 },
            y_m: if pure_turn { 1.0 } else { 3.0 },
        };
        let frame = CRotationKeyframe {
            at_fraction: 1.0,
            angle_rad: 1.2,
            max_turn_rate_rad_s: 1.0,
        };
        if pure_turn {
            config.rotation_keyframes_ptr = &frame;
            config.rotation_keyframe_count = 1;
        }
        let handle = unsafe { tempo_replanner_new(&config) };
        assert!(!handle.is_null());
        Self(handle)
    }

    fn oracle(&self, count: usize) -> Vec<Pose2d> {
        // this ABI handle is a boxed Replanner. The public Vec method provides
        // an independent sampling oracle for the bounded writer.
        unsafe { (&*(self.0 as *const Replanner)).sampled_poses(count) }
    }
}
impl Drop for NativeReplanner {
    fn drop(&mut self) {
        unsafe { tempo_replanner_free(self.0) };
    }
}

struct AutoPair {
    native: *mut c_void,
    oracle: AutoRuntime,
}
impl AutoPair {
    fn new(pack: &Pack, pure_turn: bool) -> Self {
        let targets = if pure_turn {
            vec![[1.0, 1.0]]
        } else {
            vec![[3.0, 1.0], [4.0, 3.0], [6.0, 2.0], [8.0, 4.0]]
        };
        let segments: Vec<_> = targets
            .into_iter()
            .map(|target| {
                json!({
                    "target": target, "constraints": [3.0, 2.0, 2.0, 0.0, 0.0, 0.0],
                    "rotation": {"startHeadingRad": 0.0, "faceTravel": false,
                        "keyframes": if pure_turn { json!([[1.0, 1.2, 1.0]]) } else { json!([]) }},
                    "followScalar": 0.0, "followBase": "TRAJECTORY", "curveStyle": "SMOOTH",
                    "hasUntil": false, "runBefore": [], "runDuring": [], "runAfter": [],
                    "triggers": [], "junction": {"type": "stop"}
                })
            })
            .collect();
        let route = json!({
            "startPose": [1.0, 1.0, 0.0], "originAlliance": "BLUE",
            "config": {"robotRadiusM": 0.3, "gains": [1.0, 0.0, 0.0, 1.0, 0.0, 0.0],
                "replan": {"enabled": false, "trackingErrorThresholdM": 0.5,
                    "minIntervalS": 0.5, "blendDurationS": 0.25},
                "translationTolM": 0.05, "rotationTolRad": 0.05, "preplanAhead": 3,
                "planningMode": "replay"},
            "segments": segments
        })
        .to_string();
        // both runtimes replay, so the warmed first plan is made on the
        // warming thread and both hold it when warm returns
        let (config, start, segments) = route_from_json(&route).unwrap();
        let oracle = AutoRuntime::new(
            Arc::new(parse_game_pack(PACK).unwrap()),
            config,
            start,
            segments,
            Alliance::Blue,
        );
        let native = unsafe { tempo_auto_new(pack.0, route.as_ptr(), route.len() as u32, 0) };
        assert!(!native.is_null());
        Self { native, oracle }
    }

    fn warm(&mut self) {
        assert_eq!(
            unsafe { tempo_auto_warm(self.native) },
            i32::from(self.oracle.warm())
        );
    }

    fn tick(&mut self, pose: Pose2d, time: f64) {
        for _ in 0..8 {
            let mut speeds = [0.0; 3];
            let native = unsafe {
                tempo_auto_tick(
                    self.native,
                    pose.x_m,
                    pose.y_m,
                    pose.theta_rad,
                    time,
                    0,
                    0,
                    0,
                    null(),
                    0,
                    speeds.as_mut_ptr(),
                    null_mut(),
                    0,
                )
            };
            let oracle = self.oracle.tick(pose, time, AutoTickInputs::default());
            assert!(native >= 0 || native == -2, "native tick failed: {native}");
            assert_eq!(native == -2, matches!(oracle, AutoTick::NeedsFreshInputs));
            if native != -2 {
                return;
            }
        }
        panic!("fresh input handoff did not converge");
    }

    /// tick at `pose`, one loop period apart from tick `from` on, until both
    /// runtimes hold a look-ahead plan for each of the `units` planning
    /// units after the current one: worker threads make them, so they land
    /// some loops after the tick that asks for them. Returns the next tick.
    fn tick_until_lookahead(&mut self, pose: Pose2d, from: usize, units: usize) -> usize {
        let deadline = std::time::Instant::now() + std::time::Duration::from_secs(60);
        let mut tick = from;
        loop {
            let mut buffer = vec![0.0; 3 * 2 * units + 3];
            let native = unsafe {
                tempo_auto_planned_poses_ahead(
                    self.native,
                    2,
                    buffer.as_mut_ptr(),
                    (2 * units + 1) as u32,
                )
            } as usize;
            if native == 2 * units && self.oracle.planned_poses_ahead(2).len() == 2 * units {
                return tick;
            }
            assert!(
                std::time::Instant::now() < deadline,
                "the look-ahead plans never landed"
            );
            std::thread::sleep(std::time::Duration::from_millis(1));
            self.tick(pose, tick as f64 * 0.02);
            tick += 1;
        }
    }

    fn arrive(&mut self, time: f64) {
        unsafe { tempo_auto_notify_arrived(self.native, time) };
        self.oracle.notify_segment_arrived_by_tolerance(time);
    }

    fn cancel(&mut self) {
        unsafe { tempo_auto_cancel(self.native) };
        self.oracle.cancel();
    }

    fn check(&self) {
        for count in [0, 1, 2, 3, 17, u32::MAX] {
            let max = (count as usize).min(CAP);
            let expected = if count == 0 {
                Vec::new()
            } else {
                self.oracle.planned_poses(max)
            };
            check_buffer(max, &expected, |out| unsafe {
                tempo_auto_planned_poses(self.native, count, out)
            });
        }
        for per_unit in [0, 1, 2, 3, 17, u32::MAX] {
            let expected = self
                .oracle
                .planned_poses_ahead((per_unit as usize).min(CAP));
            for capacity in [0, 1, 2, 3, 4, 5, 16, 17, 18, 34, 51, 52] {
                check_buffer(capacity, &expected, |out| unsafe {
                    tempo_auto_planned_poses_ahead(self.native, per_unit, out, capacity as u32)
                });
            }
        }
    }
}
impl Drop for AutoPair {
    fn drop(&mut self) {
        unsafe { tempo_auto_free(self.native) };
    }
}

fn check_buffer(capacity: usize, expected: &[Pose2d], call: impl FnOnce(*mut f64) -> u32) {
    let mut buffer = vec![f64::from_bits(CANARY); capacity * 3 + 2];
    let count = call(unsafe { buffer.as_mut_ptr().add(1) }) as usize;
    assert_eq!(count, expected.len().min(capacity));
    assert_eq!(buffer[0].to_bits(), CANARY);
    for (i, pose) in expected.iter().take(count).enumerate() {
        for (j, value) in [pose.x_m, pose.y_m, pose.theta_rad].into_iter().enumerate() {
            assert_eq!(
                buffer[1 + 3 * i + j].to_bits(),
                value.to_bits(),
                "pose {i}, axis {j}"
            );
        }
    }
    assert!(buffer[1 + count * 3..]
        .iter()
        .all(|v| v.to_bits() == CANARY));
}

#[test]
fn replanner_native_prefix_preserves_legacy_grid_clamps_and_pure_turn_tangents() {
    let pack = Pack::new();
    for pure_turn in [false, true] {
        let planner = NativeReplanner::new(&pack, pure_turn);
        let samples = planner.oracle(17);
        if pure_turn {
            assert!(samples
                .iter()
                .all(|p| p.x_m == 1.0 && p.y_m == 1.0 && p.theta_rad.to_bits() == 0));
        } else {
            assert!(samples.last().unwrap().x_m > samples[0].x_m + 3.0);
            assert!(samples.iter().any(|p| p.theta_rad.abs() > 0.1));
        }
        for count in [0, 1, 2, 3, 17, u32::MAX] {
            let max = (count as usize).min(CAP);
            let expected = if count == 0 {
                Vec::new()
            } else {
                planner.oracle(max)
            };
            check_buffer(max, &expected, |out| unsafe {
                tempo_replanner_planned_poses(planner.0, count, out)
            });
        }
    }
}

#[test]
fn auto_native_prefix_matches_vec_oracle_across_cache_and_lifecycle_boundaries() {
    let pack = Pack::new();
    let mut pair = AutoPair::new(&pack, false);
    assert_eq!(pair.oracle.phase(), AutoPhase::NotStarted);
    assert!(pair.oracle.planned_poses(3).is_empty());
    pair.check();
    pair.warm();
    assert_eq!(pair.oracle.planned_poses(3).len(), 3);
    pair.check();
    for i in 0..5 {
        pair.tick(START, i as f64 * 0.02);
    }
    pair.tick_until_lookahead(START, 5, 3);
    assert_eq!(unsafe { tempo_auto_phase(pair.native) }, 2);
    assert_eq!(
        pair.oracle.planned_poses_ahead(3).len(),
        9,
        "all three future units cached"
    );
    // A count of 0 or 1 still samples both ends of each unit, starting on its departure tangent.
    let minimum = pair.oracle.planned_poses_ahead(0);
    assert_eq!(minimum.len(), 6);
    for pair in minimum.chunks_exact(2) {
        let departure = (pair[1].y_m - pair[0].y_m).atan2_p(pair[1].x_m - pair[0].x_m);
        assert!((pair[0].theta_rad - departure).abs() < 1e-9);
    }
    pair.check();
    let mut time = 0.2;
    for (index, target) in [[3.0, 1.0], [4.0, 3.0], [6.0, 2.0], [8.0, 4.0]]
        .into_iter()
        .enumerate()
    {
        let at_target = Pose2d {
            x_m: target[0],
            y_m: target[1],
            theta_rad: 0.0,
        };
        // the robot reaches the target, then reports arriving each loop: a
        // robot still behind its reference waits for it, and on a leg that
        // ends at rest, so does a robot whose reference still moves faster
        // than one loop of the leg's acceleration takes away
        for _ in 0..500 {
            pair.tick(at_target, time);
            pair.arrive(time);
            pair.tick(at_target, time);
            time += 0.02;
            if pair.oracle.current_segment_index() != index
                || pair.oracle.phase() == AutoPhase::Done
            {
                break;
            }
        }
        pair.check();
        if index < 3 {
            assert_eq!(
                unsafe { tempo_auto_current_segment(pair.native) },
                index as u32 + 1
            );
        }
    }
    assert_eq!(pair.oracle.phase(), AutoPhase::Done);
    assert_eq!(unsafe { tempo_auto_phase(pair.native) }, 5);
    pair.check();
}

#[test]
fn cancellation_prestart_and_active_and_stationary_turn_preserve_query_contract() {
    let pack = Pack::new();
    for started in [false, true] {
        let mut pair = AutoPair::new(&pack, false);
        pair.warm();
        if started {
            pair.tick(START, 0.0);
        }
        pair.cancel();
        assert_eq!(pair.oracle.phase(), AutoPhase::Cancelled);
        assert_eq!(unsafe { tempo_auto_phase(pair.native) }, 6);
        pair.check();
    }
    let mut pair = AutoPair::new(&pack, true);
    pair.warm();
    let samples = pair.oracle.planned_poses(17);
    assert_eq!(samples.len(), 17);
    assert!(samples
        .iter()
        .all(|p| p.x_m == 1.0 && p.y_m == 1.0 && p.theta_rad.to_bits() == 0));
    pair.check();
    pair.tick(START, 0.0);
    pair.check();
}

#[test]
fn null_and_zero_capacity_queries_never_touch_output() {
    let pack = Pack::new();
    let planner = NativeReplanner::new(&pack, false);
    let mut pair = AutoPair::new(&pack, false);
    pair.warm();
    unsafe {
        check_buffer(3, &[], |out| {
            tempo_replanner_planned_poses(null(), u32::MAX, out)
        });
        check_buffer(3, &[], |out| {
            tempo_auto_planned_poses(null_mut(), u32::MAX, out)
        });
        check_buffer(3, &[], |out| {
            tempo_auto_planned_poses_ahead(null_mut(), u32::MAX, out, 3)
        });
        assert_eq!(
            tempo_replanner_planned_poses(planner.0, u32::MAX, null_mut()),
            0
        );
        assert_eq!(
            tempo_auto_planned_poses(pair.native, u32::MAX, null_mut()),
            0
        );
        assert_eq!(
            tempo_auto_planned_poses_ahead(pair.native, u32::MAX, null_mut(), u32::MAX),
            0
        );
    }
}

#[test]
fn replanner_pose_query_has_no_temporary_allocation() {
    let pack = Pack::new();
    let planner = NativeReplanner::new(&pack, false);
    let mut output = [0.0; 51];
    let (count, allocations) = count_allocations(|| unsafe {
        tempo_replanner_planned_poses(planner.0, 17, output.as_mut_ptr())
    });
    assert_eq!(count, 17);
    assert_eq!(allocations, 0, "standalone pose query allocated");
}

#[test]
fn auto_current_pose_query_has_no_temporary_allocation() {
    let pack = Pack::new();
    let mut pair = AutoPair::new(&pack, false);
    pair.warm();
    let mut output = [0.0; 51];
    let (count, allocations) = count_allocations(|| unsafe {
        tempo_auto_planned_poses(pair.native, 17, output.as_mut_ptr())
    });
    assert_eq!(count, 17);
    assert_eq!(allocations, 0, "current pose query allocated");
}

#[test]
fn auto_future_prefix_query_has_no_temporary_allocation() {
    let pack = Pack::new();
    let mut pair = AutoPair::new(&pack, false);
    for i in 0..5 {
        pair.tick(START, i as f64 * 0.02);
    }
    pair.tick_until_lookahead(START, 5, 3);
    assert_eq!(pair.oracle.planned_poses_ahead(17).len(), 51);
    let mut output = [0.0; 54];
    let (count, allocations) = count_allocations(|| unsafe {
        tempo_auto_planned_poses_ahead(pair.native, 17, output.as_mut_ptr(), 18)
    });
    assert_eq!(count, 18, "prefix crosses one complete unit into the next");
    assert_eq!(allocations, 0, "future prefix query allocated");
}
