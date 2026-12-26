// ffi: C ABI for Tempo.
//
// Safety contract for every `unsafe extern "C" fn` in this module.
//
// every entry point requires:
//
//   * Handles are either null or a value returned by the matching
//     `tempo_*_new`/`tempo_*_compile` and not yet passed to its `_free`.
//     Handles are raw pointers to Rust-owned allocations. Null is checked
//     and rejected; a freed, foreign or wrong-kind handle causes undefined
//     behaviour. Callers must pass a live handle of the matching kind.
//   * Pointer arguments are either null or valid, correctly aligned, and
//     point to a fully initialised value of the documented `#[repr(C)]` type.
//     null and misalignment are checked and rejected; a lying pointer is not
//     detectable and is the caller's responsibility.
//   * Out-pointers do not alias any input pointer. Overlap is checked where
//     the pair is known and rejected with an ABI-mismatch status.
//   * Array pointer/length pairs describe a single allocation of at least
//     that length.
//
// every entry point catches unwinds, so a panic inside Rust becomes an error
// status rather than undefined behaviour across the boundary.
#![allow(clippy::missing_safety_doc)]
// the C ABI fixes these shapes: a C signature cannot be restructured into
// fewer parameters or a named type without breaking every existing caller.
#![allow(clippy::too_many_arguments, clippy::type_complexity)]
//
// Java's JNA mappings, Python's ctypes binding, and the C++ wrapper call this
// shared C ABI. Rust tests also exercise its memory and marshalling contracts
// directly. Frozen signatures and layouts are checked by conformance tests;
// extensions use additive boundaries.
//
// FFI contracts:
// * Handles are opaque `*mut c_void` tokens. Only Rust dereferences them.
//   callers release each owned handle with its matching tempo_*_free function.
// * GamePack uses Arc ownership. Freeing its handle leaves the pack alive while
//   a replanner retains a reference.
// * Pointer/bool failures return null/false. tempo_last_error() returns the
//   calling thread's latest error as a nul-terminated UTF-8 string.
// * catch_unwind prevents Rust panics from crossing the FFI boundary, which
//   would be undefined behavior in C and Java.
// * Boundary structs use #[repr(C)]. Per-field conversions keep internal types
//   independent of their ABI twins, including CPose2d and CChassisSpeeds.
#![allow(clippy::field_reassign_with_default)]

use std::ffi::{c_char, c_void, CString};
use std::panic::{catch_unwind, AssertUnwindSafe};
use std::sync::Arc;

// BEGIN TEMPO AUTHORING-QUERY ADDITIVE BOUNDARY
/// Evaluate a cold authoring query. A null pack permits pack-independent queries.
/// Returns an owned UTF-8 JSON string, or null with `tempo_last_error` set.
/// Release a successful result with `tempo_authoring_free_v1`.
///
/// # Safety
/// `pack` is null or a live pack handle. `data` points to `len` initialized bytes.
#[no_mangle]
pub unsafe extern "C" fn tempo_authoring_query_v1(
    pack: *const c_void,
    data: *const u8,
    len: u32,
) -> *mut c_char {
    clear_last_error();
    let result = catch_unwind(AssertUnwindSafe(|| -> Result<CString, String> {
        if data.is_null() || len as u64 > isize::MAX as u64 {
            return Err("invalid authoring query buffer".into());
        }
        let request = serde_json::from_slice(std::slice::from_raw_parts(data, len as usize))
            .map_err(|error| format!("invalid authoring query: {error}"))?;
        let pack = (pack as *const crate::field::GamePack).as_ref();
        let answer = crate::authoring::query(&request, pack)?;
        CString::new(answer.to_string()).map_err(|error| error.to_string())
    }));
    match result {
        Ok(Ok(answer)) => answer.into_raw(),
        Ok(Err(error)) => {
            set_last_error(error);
            std::ptr::null_mut()
        }
        Err(_) => {
            set_last_error("panic in tempo_authoring_query_v1");
            std::ptr::null_mut()
        }
    }
}

/// Release one authoring-query result; null is harmless.
///
/// # Safety
/// `answer` is null or an unfreed pointer returned by `tempo_authoring_query_v1`.
#[no_mangle]
pub unsafe extern "C" fn tempo_authoring_free_v1(answer: *mut c_char) {
    let _ = catch_unwind(AssertUnwindSafe(|| {
        if !answer.is_null() {
            drop(CString::from_raw(answer));
        }
    }));
}
// END TEMPO AUTHORING-QUERY ADDITIVE BOUNDARY

use crate::field::{
    parse_game_pack, Alliance, FieldOrigin, GamePack, Obstacle, Point2d, RobotExtension,
    RobotFootprint, Shape,
};
use crate::follower::{make_follower, ChassisSpeeds, FollowerGains, FollowerKind, Pose2d};
use crate::portable_math::PortableMath;
use crate::replanner::{ReplanMode, ReplanSettings, Replanner, ReplannerConfig};
use crate::spline::SegmentMode;
use crate::trajectory::TrajectoryConstraints;

// Thread-local error slot

thread_local! {
    static LAST_ERROR: std::cell::RefCell<Option<CString>> = const { std::cell::RefCell::new(None) };
}

fn set_last_error(msg: impl Into<String>) {
    let s = msg.into();
    // Strip interior nul bytes so CString::new can preserve the error message.
    let cstring =
        CString::new(s.clone()).unwrap_or_else(|_| CString::new(s.replace('\0', "?")).unwrap());
    LAST_ERROR.with(|slot| {
        *slot.borrow_mut() = Some(cstring);
    });
}

fn clear_last_error() {
    LAST_ERROR.with(|slot| *slot.borrow_mut() = None);
}

/// return a pointer to a UTF-8 null-terminated string describing the last
/// error that occurred on this thread, or null if no error.
///
/// the returned pointer is valid until the next FFI call on this thread.
/// callers should copy the string contents if they need it longer.
#[no_mangle]
pub extern "C" fn tempo_last_error() -> *const c_char {
    LAST_ERROR.with(|slot| match &*slot.borrow() {
        Some(s) => s.as_ptr(),
        None => std::ptr::null(),
    })
}

// C-compatible types
//
// ABI twins use #[repr(C)] primitive fields, without Vec, String, or Arc.
// Conversions copy individual fields.

#[repr(C)]
#[derive(Debug, Clone, Copy)]
pub struct CPose2d {
    pub x_m: f64,
    pub y_m: f64,
    pub heading_rad: f64,
}

impl From<CPose2d> for Pose2d {
    fn from(c: CPose2d) -> Self {
        Pose2d::new(c.x_m, c.y_m, c.heading_rad)
    }
}

#[repr(C)]
#[derive(Debug, Clone, Copy)]
pub struct CPoint2d {
    pub x_m: f64,
    pub y_m: f64,
}

impl From<CPoint2d> for Point2d {
    fn from(c: CPoint2d) -> Self {
        Point2d::new(c.x_m, c.y_m)
    }
}

#[repr(C)]
#[derive(Debug, Clone, Copy)]
pub struct CChassisSpeeds {
    pub vx_mps: f64,
    pub vy_mps: f64,
    pub omega_rad_ps: f64,
}

impl From<ChassisSpeeds> for CChassisSpeeds {
    fn from(s: ChassisSpeeds) -> Self {
        Self {
            vx_mps: s.vx_mps,
            vy_mps: s.vy_mps,
            omega_rad_ps: s.omega_rad_ps,
        }
    }
}

#[repr(C)]
#[derive(Debug, Clone, Copy)]
pub struct CTrajectoryConstraints {
    pub max_velocity_mps: f64,
    pub max_acceleration_mps2: f64,
    pub max_centripetal_mps2: f64,
    pub start_velocity_mps: f64,
    pub end_velocity_mps: f64,
    /// opt-in module steer-rate cap (rad/s); 0 / non-finite = disabled. Appended
    /// last so the existing field offsets stay ABI-stable; every wrapper sets it
    /// (to 0.0 when unused) in lockstep.
    pub max_steer_rate_radps: f64,
}

impl From<CTrajectoryConstraints> for TrajectoryConstraints {
    fn from(c: CTrajectoryConstraints) -> Self {
        Self {
            max_velocity_mps: c.max_velocity_mps,
            max_acceleration_mps2: c.max_acceleration_mps2,
            max_centripetal_mps2: c.max_centripetal_mps2,
            start_velocity_mps: c.start_velocity_mps,
            end_velocity_mps: c.end_velocity_mps,
            max_steer_rate_radps: c.max_steer_rate_radps,
            mecanum: None,
            drive: None,
        }
    }
}

#[repr(C)]
#[derive(Debug, Clone, Copy)]
pub struct CFollowerGains {
    pub kp_xy: f64,
    pub ki_xy: f64,
    pub kd_xy: f64,
    pub kp_theta: f64,
    pub ki_theta: f64,
    pub kd_theta: f64,
}

impl From<CFollowerGains> for FollowerGains {
    fn from(c: CFollowerGains) -> Self {
        FollowerGains {
            kp_xy: c.kp_xy,
            ki_xy: c.ki_xy,
            kd_xy: c.kd_xy,
            kp_theta: c.kp_theta,
            ki_theta: c.ki_theta,
            kd_theta: c.kd_theta,
        }
    }
}

#[repr(C)]
#[derive(Debug, Clone, Copy)]
pub struct CReplanSettings {
    /// nonzero = replanning enabled. A `u8` (not a Rust `bool`) so any byte a
    /// wrapper writes is well-defined: reading a `bool` whose byte isn't exactly
    /// 0/1 is undefined behavior. Matches the `face_travel` treatment.
    pub enabled: u8,
    pub tracking_error_threshold_m: f64,
    pub min_interval_s: f64,
    pub blend_duration_s: f64,
    /// nonzero = replans run on a background thread (see
    /// `ReplanSettings::async_replan`). Same `u8` treatment as `enabled`.
    pub async_replan: u8,
    /// `ReplanSettings::mode` as its code: 0 = rejoin the planned path,
    /// 1 = a new path to the leg's end. `tempo_replanner_new` refuses any
    /// other byte. Sits in what was tail padding, so the size stays 40.
    pub mode: u8,
}

impl From<CReplanSettings> for ReplanSettings {
    fn from(c: CReplanSettings) -> Self {
        Self {
            enabled: c.enabled != 0,
            tracking_error_threshold_m: c.tracking_error_threshold_m,
            min_interval_s: c.min_interval_s,
            blend_duration_s: c.blend_duration_s,
            async_replan: c.async_replan != 0,
            mode: ReplanMode::from_code(c.mode).unwrap_or_default(),
        }
    }
}

/// Alliance as a tagged byte. 0=Blue, 1=Red, 2=Neutral. Matches the order
/// of Alliance's variant declaration in field.rs.
fn alliance_from_u8(value: u8) -> Result<Alliance, String> {
    match value {
        0 => Ok(Alliance::Blue),
        1 => Ok(Alliance::Red),
        2 => Ok(Alliance::Neutral),
        other => Err(format!("invalid alliance value {}; expected 0-2", other)),
    }
}

/// a single rotation keyframe, passed as part of a `CReplannerConfig` to
/// specify target headings at fractional progress points along the route.
///
/// `max_turn_rate_rad_s` may be NaN to indicate no cap.
#[repr(C)]
#[derive(Debug, Clone, Copy)]
pub struct CRotationKeyframe {
    pub at_fraction: f64,
    pub angle_rad: f64,
    /// turnRate cap (rad/s); NaN means "no cap".
    pub max_turn_rate_rad_s: f64,
}

/// a user-defined rectangular avoid zone, passed as an extra obstacle to the
/// pathfinder alongside the pack's own obstacles.
///
/// layout matches `#[repr(C)]`: four f64s giving a total size of 32 bytes.
/// avoid zones apply to robots on every alliance.
#[repr(C)]
#[derive(Debug, Clone, Copy)]
pub struct CExtraRect {
    pub min_x: f64,
    pub min_y: f64,
    pub max_x: f64,
    pub max_y: f64,
}

/// One ordered terrain crossing across the FFI (mirror of
/// `crate::traversal::Crossing`). `terrain_index` is the pack terrain index
/// (resolve ids via `tempo_pack_terrain_index_by_id`); `allowance_m` is the
/// detour budget in meters (0 = minimal clip).
#[repr(C)]
#[derive(Debug, Clone, Copy)]
pub struct CCrossing {
    pub terrain_index: u32,
    pub allowance_m: f64,
}

/// a user-defined circular avoid zone, passed as an extra obstacle.
///
/// layout matches `#[repr(C)]`: three f64s giving a total size of 24 bytes.
#[repr(C)]
#[derive(Debug, Clone, Copy)]
pub struct CExtraCircle {
    pub center_x: f64,
    pub center_y: f64,
    pub radius_m: f64,
}

/// directional robot extension: four f64s, robot frame (+X front, +Y left).
#[repr(C)]
#[derive(Debug, Clone, Copy)]
pub struct CRobotExtension {
    pub front_m: f64,
    pub back_m: f64,
    pub left_m: f64,
    pub right_m: f64,
}

/// everything needed to construct a Replanner, laid out for C access.
/// callers build one of these (in Java: a class with the matching fields),
/// pass a pointer to `tempo_replanner_new`, and get back a handle.
#[repr(C)]
#[derive(Debug, Clone, Copy)]
pub struct CReplannerConfig {
    /// opaque handle to a GamePack, returned from `tempo_load_pack`.
    pub pack: *mut c_void,
    /// Alliance code: 0=Blue, 1=Red, 2=Neutral.
    pub alliance: u8,
    pub robot_radius_m: f64,
    /// pointer to robot-frame footprint vertices, or null when using radius fallback.
    pub footprint_vertices_ptr: *const CPoint2d,
    /// number of vertices at `footprint_vertices_ptr`; 0 when pointer is null.
    pub footprint_vertex_count: u32,
    /// directional mechanism extension applied to this plan.
    pub extension: CRobotExtension,
    pub constraints: CTrajectoryConstraints,
    pub gains: CFollowerGains,
    /// initial heading of the robot (radians). Used as the `start_heading_rad`
    /// for the `HeadingSpec` when `face_travel` is false.
    pub start_heading_rad: f64,
    /// nonzero (differential drives) -> the robot faces its direction of travel
    /// along the whole route and rotation keyframes are ignored. A `u8` (not a
    /// Rust `bool`) so any byte a wrapper writes is well-defined: reading a
    /// `bool` whose byte isn't exactly 0/1 is undefined behavior.
    pub face_travel: u8,
    /// pointer to an array of `CRotationKeyframe`, or null when there are none.
    pub rotation_keyframes_ptr: *const CRotationKeyframe,
    /// number of elements at `rotation_keyframes_ptr`. 0 when the pointer is null.
    pub rotation_keyframe_count: u32,
    pub end_position: CPoint2d,
    pub settings: CReplanSettings,
    /// where the robot is right now. The replanner's initial trajectory
    /// is planned from here to `end_position`.
    pub start_pose: CPose2d,
    /// wall-clock time at which this plan is starting (seconds).
    pub start_time_s: f64,
    /// Bitmask: bit i = 1 -> include pack avoid zone i in pathfinding.
    /// Get the pack's default via `tempo_pack_default_avoid_mask`.
    pub avoid_zone_mask: u64,
    /// pointer to an array of extra rectangle avoid zones, or null.
    /// each element is a `CExtraRect` (32 bytes). Null when count is 0.
    pub extra_rects_ptr: *const CExtraRect,
    /// number of elements at `extra_rects_ptr`. 0 if pointer is null.
    pub extra_rect_count: u32,
    /// pointer to an array of extra circular avoid zones, or null.
    /// each element is a `CExtraCircle` (24 bytes). Null when count is 0.
    pub extra_circles_ptr: *const CExtraCircle,
    /// number of elements at `extra_circles_ptr`. 0 if pointer is null.
    pub extra_circle_count: u32,
    /// pointer to an array of keep-in rectangles, or null. Each element is a
    /// `CExtraRect` (32 bytes, same layout). The planned route must stay inside
    /// all keep-in regions. Null when count is 0.
    pub keep_in_rects_ptr: *const CExtraRect,
    /// number of elements at `keep_in_rects_ptr`. 0 if pointer is null.
    pub keep_in_rect_count: u32,
    /// pointer to an array of keep-in circles, or null. Each element is a
    /// `CExtraCircle` (24 bytes, same layout). Null when count is 0.
    pub keep_in_circles_ptr: *const CExtraCircle,
    /// number of elements at `keep_in_circles_ptr`. 0 if pointer is null.
    pub keep_in_circle_count: u32,
    /// ordered terrain crossings this segment threads through, with a per-crossing
    /// detour allowance. Empty / null => cross nothing (route around all terrain).
    pub cross_order_ptr: *const CCrossing,
    /// number of elements at `cross_order_ptr`. 0 when the pointer is null.
    pub cross_order_count: u32,
    /// pointer to an array of per-terrain speed caps (m/s), indexed like the
    /// pack's `terrain[]`, or null. Each entry caps the robot's speed while
    /// inside that terrain zone *when it is crossed*; a non-finite value
    /// (e.g. `INFINITY`) or `<= 0` means no terrain speed cap. Sourced
    /// from the robot-side `TempoTerrainConfig`. Null / a shorter array => no cap
    /// for the missing tail. Read only for terrain present in `cross_order_ptr`.
    pub terrain_cross_speed_ptr: *const f64,
    /// number of elements at `terrain_cross_speed_ptr`. 0 when the pointer is null.
    pub terrain_cross_speed_count: u32,
    /// standard control: 0 = holonomic feedforward + PID, 2 = tank RAMSETE.
    /// other codes are rejected. Host-side custom followers use code 0 for
    /// the native planned reference and supply their own drive output.
    pub follower_kind: u8,
    /// reserved scalar retained for C layout compatibility; ignored by standard control.
    pub lookahead_m: f64,
    /// Robot track width (m), used only for `follower_kind == 2` (Differential)
    /// to build a tank-feasible trajectory. Ignored otherwise.
    pub track_m: f64,
    /// per-segment curve style: 0 = Smooth (Catmull-Rom, default), 1 = Straight
    /// (chord polyline through the route nodes). From the Composer's `.curve(...)`.
    pub curve_mode: u8,
    /// Chassis max angular velocity (rad/s), the robot's rotation-rate ceiling.
    /// holonomic drives slew-limit the reference heading to it so a face-travel
    /// reversal at a sharp node (or an uncapped keyframe) ramps instead of stepping.
    /// `0` / non-finite = unset (no cap). Ignored for
    /// non-holonomic drives (heading stays exactly coupled to travel).
    pub max_angular_velocity_rad_s: f64,
    /// sensor + actuation latency (s) the time-controlled follower leads its
    /// feedforward by, to cancel the residual along-track lag (~v·latency). `0` =
    /// none (midpoint correction only). Ignored by tank control.
    pub follower_latency_s: f64,
}

/// every follower gain must be finite. A NaN or infinite gain never
/// surfaces as an error on its own: the PID output is NaN, the chassis
/// command is NaN, and the follower never reports completion.
fn check_c_gains_finite(gains: &CFollowerGains) -> Result<(), String> {
    let values = [
        ("kp_xy", gains.kp_xy),
        ("ki_xy", gains.ki_xy),
        ("kd_xy", gains.kd_xy),
        ("kp_theta", gains.kp_theta),
        ("ki_theta", gains.ki_theta),
        ("kd_theta", gains.kd_theta),
    ];
    match values.iter().find(|(_, v)| !v.is_finite()) {
        Some((name, v)) => Err(format!("follower gain {name} must be finite (got {v})")),
        None => Ok(()),
    }
}

/// the profile limits and endpoint speeds must be finite. The steer-rate
/// cap is excluded: 0 or non-finite is its documented "disabled" value.
fn check_c_constraints_finite(constraints: &CTrajectoryConstraints) -> Result<(), String> {
    let values = [
        ("max_velocity_mps", constraints.max_velocity_mps),
        ("max_acceleration_mps2", constraints.max_acceleration_mps2),
        ("max_centripetal_mps2", constraints.max_centripetal_mps2),
        ("start_velocity_mps", constraints.start_velocity_mps),
        ("end_velocity_mps", constraints.end_velocity_mps),
    ];
    match values.iter().find(|(_, v)| !v.is_finite()) {
        Some((name, v)) => Err(format!(
            "trajectory constraint {name} must be finite (got {v})"
        )),
        None => Ok(()),
    }
}

/// decode the drivetrain-specific standard controller without renumbering the C wire codes.
fn follower_kind_from_c(kind: u8, _reserved_scalar: f64) -> Result<FollowerKind, String> {
    match kind {
        0 => Ok(FollowerKind::Trajectory),
        2 => Ok(FollowerKind::Differential),
        other => Err(format!(
            "unsupported follower_kind {other}; expected 0 (standard holonomic) or 2 (standard differential)"
        )),
    }
}

/// the reference state a follower is tracking, flattened for C. Returned by
/// `tempo_replanner_target_state` so a wrapper-side custom follower can read
/// the planned pose + velocity it should drive toward this tick.
#[repr(C)]
#[derive(Debug, Clone, Copy)]
pub struct CTargetState {
    pub x_m: f64,
    pub y_m: f64,
    pub heading_rad: f64,
    pub vx_mps: f64,
    pub vy_mps: f64,
    pub arc_length_m: f64,
}

// GamePack handles

/// parse a GamePack from a TOML byte buffer.
///
/// returns an opaque handle on success, or null on failure (check
/// `tempo_last_error` for the reason). The returned handle must eventually
/// be passed to `tempo_free_pack`.
///
/// `toml_ptr` is a pointer to UTF-8 bytes (not necessarily null-terminated).
/// `toml_len` is the number of bytes to read from that pointer.
///
/// # Safety
///
/// `toml_ptr` must be valid for reads of `toml_len` bytes. The bytes must
/// be valid UTF-8.
#[no_mangle]
pub unsafe extern "C" fn tempo_load_pack(
    toml_ptr: *const u8,
    // u32, not usize, because Java's `long` marshals to native `long` which
    // is 32 bits on the roboRIO (32-bit ARM Linux) and 64 bits on a typical
    // dev box. Pinning to a fixed-width 32-bit type on both sides removes
    // the ambiguity that was passing a corrupted multi-gigabyte length to
    // the slice constructor on the RIO. 4 GB is way more than any
    // conceivable game pack.
    toml_len: u32,
) -> *mut c_void {
    clear_last_error();
    let result = catch_unwind(AssertUnwindSafe(|| {
        if toml_ptr.is_null() {
            return Err("toml_ptr is null".to_string());
        }
        let bytes = std::slice::from_raw_parts(toml_ptr, toml_len as usize);
        let text =
            std::str::from_utf8(bytes).map_err(|e| format!("invalid UTF-8 in TOML: {}", e))?;
        let pack = parse_game_pack(text).map_err(|e| format!("parse error: {}", e))?;

        // wrap in Arc and leak the pointer to C.
        let arc = Arc::new(pack);
        Ok(Arc::into_raw(arc) as *mut c_void)
    }));
    match result {
        Ok(Ok(ptr)) => ptr,
        Ok(Err(msg)) => {
            set_last_error(msg);
            std::ptr::null_mut()
        }
        Err(_) => {
            set_last_error("panic in tempo_load_pack");
            std::ptr::null_mut()
        }
    }
}

/// release a GamePack handle previously returned by `tempo_load_pack`.
///
/// safe to call with null; does nothing. Not safe to call twice on the
/// same non-null pointer.
///
/// if a Replanner still holds a reference to this pack (via Arc), the
/// pack stays alive until the Replanner is also freed.
///
/// # Safety
///
/// the pointer must be either null or a value returned from
/// `tempo_load_pack` that has not been freed yet.
#[no_mangle]
pub unsafe extern "C" fn tempo_free_pack(ptr: *mut c_void) {
    if ptr.is_null() {
        return;
    }
    let _ = catch_unwind(AssertUnwindSafe(|| {
        // from_raw takes ownership; dropping the Arc decrements the count.
        drop(Arc::from_raw(ptr as *const GamePack));
    }));
}

/// read the field center coordinates from a loaded GamePack.
///
/// writes the pivot point for the centerRotate alliance-mirror transform into
/// a caller-supplied `double[2]` buffer: `out_xy[0]` = cx, `out_xy[1]` = cy.
/// the transform is: x' = 2·cx − x, y' = 2·cy − y, θ' = θ + π.
///
/// returns 1 on success, 0 if any pointer is null or a panic occurs.
///
/// # Safety
///
/// `ptr` must be a valid GamePack handle from `tempo_load_pack`. `out_xy`
/// must point to a writable `f64[2]` array (at least 16 bytes).
#[no_mangle]
pub unsafe extern "C" fn tempo_pack_field_center(
    ptr: *const c_void,
    out_xy: *mut f64, // caller supplies double[2]; writes [cx, cy]
) -> u8 {
    clear_last_error();
    let result = catch_unwind(AssertUnwindSafe(|| {
        if ptr.is_null() || out_xy.is_null() {
            return 0u8;
        }
        let pack = &*(ptr as *const GamePack);
        let center = pack.field_center();
        *out_xy = center.x_m;
        *out_xy.add(1) = center.y_m;
        1u8
    }));
    result.unwrap_or(0)
}

// BEGIN TEMPO PACK-SYMMETRY ADDITIVE BOUNDARY
/// the pack's declared field symmetry, for the binding-side alliance flip
/// (C5): 0 = rotational (centerRotate, the v1 default), 1 = mirror (reflect
/// across the vertical center line; y is preserved and headings map
/// θ -> π − θ), 2 = none. Returns 0 on a null handle or panic.
///
/// # Safety
/// `ptr` must be a valid GamePack handle from `tempo_load_pack` or null.
#[no_mangle]
pub unsafe extern "C" fn tempo_pack_symmetry(ptr: *const c_void) -> u8 {
    let result = catch_unwind(AssertUnwindSafe(|| {
        if ptr.is_null() {
            return 0u8;
        }
        let pack = &*(ptr as *const GamePack);
        match pack.symmetry() {
            crate::field::SymmetryKind::Rotational => 0,
            crate::field::SymmetryKind::Mirror => 1,
            crate::field::SymmetryKind::None => 2,
        }
    }));
    result.unwrap_or(0)
}
// END TEMPO PACK-SYMMETRY ADDITIVE BOUNDARY

// BEGIN TEMPO PACK-BUCKET ADDITIVE BOUNDARY
/// which bucket of the pack owns `id`: 1 = `[[obstacles]]`, 2 = `[[terrain]]`,
/// 3 = `[[regions]]`, 4 = `[[avoidZones]]`, 0 = nothing has that id (also the
/// answer on a null handle or a bad UTF-8 id).
///
/// Region triggers such as entered(...) require a [[regions]] id; existence
/// alone does not establish its bucket. Resolution order matches
/// tempo_pack_element_bounds, so both queries resolve duplicate ids consistently.
///
/// # Safety
/// `ptr` must be a valid GamePack handle from `tempo_load_pack` or null.
/// `id_ptr` must be valid for `id_len` bytes.
#[no_mangle]
pub unsafe extern "C" fn tempo_pack_element_kind(
    ptr: *const c_void,
    id_ptr: *const u8,
    id_len: u32,
) -> u8 {
    let result = catch_unwind(AssertUnwindSafe(|| -> u8 {
        if ptr.is_null() || id_ptr.is_null() {
            return 0;
        }
        let pack = &*(ptr as *const GamePack);
        let bytes = std::slice::from_raw_parts(id_ptr, id_len as usize);
        let id = match std::str::from_utf8(bytes) {
            Ok(s) => s,
            Err(_) => return 0,
        };
        match pack.element_kind(id) {
            Some(crate::field::ElementKind::Obstacle) => 1,
            Some(crate::field::ElementKind::Terrain) => 2,
            Some(crate::field::ElementKind::Region) => 3,
            Some(crate::field::ElementKind::AvoidZone) => 4,
            None => 0,
        }
    }));
    result.unwrap_or(0)
}
// END TEMPO PACK-BUCKET ADDITIVE BOUNDARY

/// returns 1 if this pack uses the `fieldCenter` origin (WPILib 2027+
/// default), 0 if it uses the `alwaysBlue` origin (WPILib 2026 default).
/// returns 0 if `ptr` is null.
///
/// use this to decide whether to apply the simplified flip (`x′=−x, y′=−y`)
/// or the full centerRotate transform. Java callers should use
/// `GamePack.isFieldCenter()` which caches the result.
///
/// # Safety
/// `ptr` must be a valid GamePack handle from `tempo_load_pack`.
#[no_mangle]
pub unsafe extern "C" fn tempo_pack_is_field_center(ptr: *const c_void) -> u8 {
    let result = catch_unwind(AssertUnwindSafe(|| {
        if ptr.is_null() {
            return 0u8;
        }
        let pack = &*(ptr as *const GamePack);
        if pack.origin == FieldOrigin::FieldCenter {
            1u8
        } else {
            0u8
        }
    }));
    result.unwrap_or(0)
}

// avoid zone queries

/// number of avoid zones defined in this pack.
/// returns 0 if `ptr` is null.
///
/// # Safety
/// `ptr` must be a valid GamePack handle from `tempo_load_pack`.
#[no_mangle]
pub unsafe extern "C" fn tempo_pack_avoid_zone_count(ptr: *const c_void) -> u32 {
    let result = catch_unwind(AssertUnwindSafe(|| {
        if ptr.is_null() {
            return 0u32;
        }
        let pack = &*(ptr as *const GamePack);
        pack.avoid_zones.len().min(64) as u32
    }));
    result.unwrap_or(0)
}

/// number of terrain features in this pack (incl. derived mirror copies).
/// returns 0 if `ptr` is null.
///
/// # Safety
/// `ptr` must be a valid GamePack handle from `tempo_load_pack`.
#[no_mangle]
pub unsafe extern "C" fn tempo_pack_terrain_count(ptr: *const c_void) -> u32 {
    let result = catch_unwind(AssertUnwindSafe(|| {
        if ptr.is_null() {
            return 0u32;
        }
        let pack = &*(ptr as *const GamePack);
        pack.terrain.len().min(64) as u32
    }));
    result.unwrap_or(0)
}

/// index of the terrain with the given id, or -1 if not found. The index is
/// the `terrain_index` used in a `CCrossing` (`CReplannerConfig.cross_order_ptr`)
/// and the array index into `terrain_cross_speed_ptr`. Returns the FIRST terrain
/// with the id; alliance mirror copies share the id but sit at distinct indices.
///
/// `plan_route_with` resolves every same-id mirror copy itself via
/// `GamePack::terrain_indices_by_id`: it ORs every copy's bit into the
/// cross_mask, freeing all copies for `.cross(id)`, and expands the crossing's
/// speed cap, read from this first/named index, to every copy.
/// a wrapper must pass this single first-match index only, one `CCrossing`
/// per authored `.cross(id)` call. Enumerating and crossing every matching
/// index would double-thread vias through each copy in sequence (a
/// cross-field detour) and double-apply the crossing's allowance.
///
/// # Safety
/// `ptr` must be a valid GamePack handle. `id_ptr` must be valid for reads of
/// `id_len` bytes of valid UTF-8.
#[no_mangle]
pub unsafe extern "C" fn tempo_pack_terrain_index_by_id(
    ptr: *const c_void,
    id_ptr: *const u8,
    id_len: u32,
) -> i32 {
    let result = catch_unwind(AssertUnwindSafe(|| -> i32 {
        if ptr.is_null() || id_ptr.is_null() {
            return -1;
        }
        let pack = &*(ptr as *const GamePack);
        let bytes = std::slice::from_raw_parts(id_ptr, id_len as usize);
        let id = match std::str::from_utf8(bytes) {
            Ok(s) => s,
            Err(_) => return -1,
        };
        match pack.terrain_index_by_id(id) {
            Some(i) if i < 64 => i as i32,
            _ => -1,
        }
    }));
    result.unwrap_or(-1)
}

/// index of the avoid zone with the given ID, or -1 if not found / error.
///
/// `id_ptr` points to UTF-8 bytes; `id_len` is the byte count (not including
/// any null terminator).
///
/// # Safety
/// `ptr` must be a valid GamePack handle. `id_ptr` must be valid for reads
/// of `id_len` bytes of valid UTF-8.
#[no_mangle]
pub unsafe extern "C" fn tempo_pack_avoid_zone_index(
    ptr: *const c_void,
    id_ptr: *const u8,
    id_len: u32,
) -> i32 {
    let result = catch_unwind(AssertUnwindSafe(|| -> i32 {
        if ptr.is_null() || id_ptr.is_null() {
            return -1;
        }
        let pack = &*(ptr as *const GamePack);
        let bytes = std::slice::from_raw_parts(id_ptr, id_len as usize);
        let id = match std::str::from_utf8(bytes) {
            Ok(s) => s,
            Err(_) => return -1,
        };
        match pack.avoid_zone_index_by_id(id) {
            Some(i) if i < 64 => i as i32,
            _ => -1,
        }
    }));
    result.unwrap_or(-1)
}

// BEGIN TEMPO PACK-ZONE-ID ADDITIVE BOUNDARY
/// UTF-8 id of the avoid zone at `index` (the bit position used in the avoid
/// mask). Copies up to `out_cap` bytes into `out_ptr` and returns the id's
/// full byte length, so a caller with a short buffer can size up and retry.
/// returns 0 when `index` is out of range or on a null handle - a zone id is
/// never empty, so 0 is unambiguous.
///
/// Bindings use these ids to list the pack's declared zones when reporting
/// an unknown zone id.
///
/// # Safety
/// `ptr` must be a valid GamePack handle from `tempo_load_pack` or null.
/// `out_ptr` must be valid for `out_cap` bytes (or null with `out_cap` 0 to
/// query the length alone).
#[no_mangle]
pub unsafe extern "C" fn tempo_pack_avoid_zone_id(
    ptr: *const c_void,
    index: u32,
    out_ptr: *mut u8,
    out_cap: u32,
) -> u32 {
    let result = catch_unwind(AssertUnwindSafe(|| -> u32 {
        if ptr.is_null() {
            return 0;
        }
        let pack = &*(ptr as *const GamePack);
        let Some(zone) = pack.avoid_zones.get(index as usize) else {
            return 0;
        };
        let id = zone.obstacle.id.as_bytes();
        if !out_ptr.is_null() && out_cap > 0 {
            let n = id.len().min(out_cap as usize);
            std::ptr::copy_nonoverlapping(id.as_ptr(), out_ptr, n);
        }
        id.len() as u32
    }));
    result.unwrap_or(0)
}

/// avoid-mask bits of every avoid zone with the given id, or 0 if no avoid
/// zone has it (or on a null handle or invalid UTF-8). A symmetric pack holds
/// the authored zone and its derived copy on the other alliance half under
/// one id at two bit positions; the mask names both, so a binding's
/// `ignore(id)` clears and `allow(id)` sets the whole zone.
///
/// `id_ptr` points to UTF-8 bytes; `id_len` is the byte count (not including
/// any null terminator).
///
/// # Safety
/// `ptr` must be a valid GamePack handle from `tempo_load_pack` or null.
/// `id_ptr` must be valid for reads of `id_len` bytes.
#[no_mangle]
pub unsafe extern "C" fn tempo_pack_avoid_zone_mask(
    ptr: *const c_void,
    id_ptr: *const u8,
    id_len: u32,
) -> u64 {
    let result = catch_unwind(AssertUnwindSafe(|| -> u64 {
        if ptr.is_null() || id_ptr.is_null() {
            return 0;
        }
        let pack = &*(ptr as *const GamePack);
        let bytes = std::slice::from_raw_parts(id_ptr, id_len as usize);
        match std::str::from_utf8(bytes) {
            Ok(id) => pack.avoid_zone_mask_by_id(id),
            Err(_) => 0,
        }
    }));
    result.unwrap_or(0)
}
// END TEMPO PACK-ZONE-ID ADDITIVE BOUNDARY

/// default avoid mask for this pack: bit i is set when `avoid_zones[i]` has
/// `enabled_by_default = true`. Pass this to `CReplannerConfig.avoid_zone_mask`
/// as the starting value before clearing bits to disable specific zones.
///
/// returns 0 if `ptr` is null.
///
/// # Safety
/// `ptr` must be a valid GamePack handle from `tempo_load_pack`.
#[no_mangle]
pub unsafe extern "C" fn tempo_pack_default_avoid_mask(ptr: *const c_void) -> u64 {
    let result = catch_unwind(AssertUnwindSafe(|| {
        if ptr.is_null() {
            return 0u64;
        }
        let pack = &*(ptr as *const GamePack);
        pack.default_avoid_mask()
    }));
    result.unwrap_or(0)
}

/// look up the axis-aligned bounding box of a named element (obstacle, zone, or
/// avoid zone). On success writes `[min_x, min_y, max_x, max_y]` to `out` (4
/// f64s) and returns 1. Returns 0 if no element has that id (or on null args).
///
/// # Safety
/// `ptr` must be a valid GamePack handle. `id_ptr` must be valid for `id_len`
/// bytes of UTF-8. `out` must be valid for 4 `f64` writes.
#[no_mangle]
pub unsafe extern "C" fn tempo_pack_element_bounds(
    ptr: *const c_void,
    id_ptr: *const u8,
    id_len: u32,
    out: *mut f64,
) -> u8 {
    let result = catch_unwind(AssertUnwindSafe(|| -> u8 {
        if ptr.is_null() || id_ptr.is_null() || out.is_null() {
            return 0;
        }
        let pack = &*(ptr as *const GamePack);
        let bytes = std::slice::from_raw_parts(id_ptr, id_len as usize);
        let id = match std::str::from_utf8(bytes) {
            Ok(s) => s,
            Err(_) => return 0,
        };
        match pack.element_bounds(id) {
            Some((min, max)) => {
                *out.add(0) = min.x_m;
                *out.add(1) = min.y_m;
                *out.add(2) = max.x_m;
                *out.add(3) = max.y_m;
                1
            }
            None => 0,
        }
    }));
    result.unwrap_or(0)
}

/// write the field dimensions into `out[0]` (length, +X) and `out[1]` (width,
/// +Y), in meters. Returns 1 on success, 0 on null inputs.
///
/// # Safety
/// `ptr` must be a valid pack handle; `out` must be writable for 2 `f64`s.
#[no_mangle]
pub unsafe extern "C" fn tempo_pack_field_dimensions(ptr: *const c_void, out: *mut f64) -> u8 {
    let result = catch_unwind(AssertUnwindSafe(|| -> u8 {
        if ptr.is_null() || out.is_null() {
            return 0;
        }
        let pack = &*(ptr as *const GamePack);
        *out.add(0) = pack.length_m;
        *out.add(1) = pack.width_m;
        1
    }));
    result.unwrap_or(0)
}

/// True (1) if `point` is inside any obstacle active for `alliance` (0=Blue,
/// 1=Red, 2=Neutral). Returns 0 on null/invalid inputs.
///
/// # Safety
/// `ptr` must be a valid pack handle.
#[no_mangle]
pub unsafe extern "C" fn tempo_pack_point_in_obstacle(
    ptr: *const c_void,
    point: CPoint2d,
    alliance: u8,
) -> u8 {
    let result = catch_unwind(AssertUnwindSafe(|| -> u8 {
        if ptr.is_null() {
            return 0;
        }
        let pack = &*(ptr as *const GamePack);
        let alliance = match alliance_from_u8(alliance) {
            Ok(a) => a,
            Err(_) => return 0,
        };
        pack.point_in_obstacle(point.into(), alliance) as u8
    }));
    result.unwrap_or(0)
}

/// True (1) if `point` is inside the zone with the given UTF-8 id. Returns 0 if
/// the id is unknown or on null/invalid inputs.
///
/// # Safety
/// `ptr` must be a valid pack handle; `id_ptr` valid for `id_len` UTF-8 bytes.
#[no_mangle]
pub unsafe extern "C" fn tempo_pack_point_in_zone(
    ptr: *const c_void,
    point: CPoint2d,
    id_ptr: *const u8,
    id_len: u32,
) -> u8 {
    let result = catch_unwind(AssertUnwindSafe(|| -> u8 {
        if ptr.is_null() || id_ptr.is_null() {
            return 0;
        }
        let pack = &*(ptr as *const GamePack);
        let bytes = std::slice::from_raw_parts(id_ptr, id_len as usize);
        let id = match std::str::from_utf8(bytes) {
            Ok(s) => s,
            Err(_) => return 0,
        };
        pack.point_in_zone(point.into(), id) as u8
    }));
    result.unwrap_or(0)
}

// Replanner handles

/// create a new Replanner from a config.
///
/// this call performs initial path planning: it finds an obstacle-avoiding
/// route from `start_pose` to `end_position`, builds a smooth trajectory,
/// and wraps it in a Replanner with the given configuration.
///
/// returns an opaque handle on success, or null on failure (e.g., no path
/// exists between start and end). Check `tempo_last_error` for details.
///
/// # Safety
///
/// `config_ptr` must point to a valid, properly-initialized
/// `CReplannerConfig` struct. The `pack` field inside must be a valid
/// GamePack handle from `tempo_load_pack`.
#[no_mangle]
pub unsafe extern "C" fn tempo_replanner_new(config_ptr: *const CReplannerConfig) -> *mut c_void {
    replanner_new_impl(config_ptr, std::ptr::null(), 0)
}

/// like `tempo_replanner_new`, but the route passes through `via_count`
/// interior waypoints (in order) before `config.end_position`, planned as ONE
/// spline + ONE velocity profile (flow-through; the robot does not rest at
/// vias). Additive: existing callers/ABI untouched.
///
/// # Safety
/// `config_ptr` as in `tempo_replanner_new`; `vias_ptr` must be valid for
/// `via_count` `CPoint2d`s (may be null when `via_count` is 0).
#[no_mangle]
pub unsafe extern "C" fn tempo_replanner_new_via(
    config_ptr: *const CReplannerConfig,
    vias_ptr: *const CPoint2d,
    via_count: u32,
) -> *mut c_void {
    // read the via slice inside replanner_new_impl's catch_unwind boundary.
    replanner_new_impl(config_ptr, vias_ptr, via_count)
}

/// number of via points reached so far (position based; monotonic across
/// replans). 0 for replanners built without vias or on null input.
///
/// # Safety
/// `ptr` must be a valid replanner handle from `tempo_replanner_new[_via]`.
#[no_mangle]
pub unsafe extern "C" fn tempo_replanner_vias_passed(ptr: *mut c_void, now_s: f64) -> u32 {
    let result = catch_unwind(AssertUnwindSafe(|| -> u32 {
        if ptr.is_null() {
            return 0;
        }
        let replanner = &mut *(ptr as *mut Replanner);
        replanner.vias_passed(now_s) as u32
    }));
    result.unwrap_or(0)
}

/// shared body of `tempo_replanner_new` and `tempo_replanner_new_via`.
/// parses `*config_ptr`, injects the supplied `vias` into the
/// `ReplannerConfig`, plans the initial trajectory, and boxes the Replanner.
///
/// # Safety
/// `config_ptr` must satisfy the same contract as `tempo_replanner_new`.
unsafe fn replanner_new_impl(
    config_ptr: *const CReplannerConfig,
    vias_ptr: *const CPoint2d,
    via_count: u32,
) -> *mut c_void {
    replanner_new_with_caps_impl(config_ptr, vias_ptr, std::ptr::null(), via_count)
}

/// decode the complete route before constructing its trajectory and follower.
///
/// # Safety
/// the config and via pointers follow `tempo_replanner_new_via`; non-null
/// `caps_ptr` points to `via_count` readable speed caps.
unsafe fn replanner_new_with_caps_impl(
    config_ptr: *const CReplannerConfig,
    vias_ptr: *const CPoint2d,
    caps_ptr: *const f64,
    via_count: u32,
) -> *mut c_void {
    replanner_new_targeted_impl(
        config_ptr,
        vias_ptr,
        caps_ptr,
        via_count,
        std::ptr::null(),
        0,
    )
}

unsafe fn replanner_new_targeted_impl(
    config_ptr: *const CReplannerConfig,
    vias_ptr: *const CPoint2d,
    caps_ptr: *const f64,
    via_count: u32,
    targets_ptr: *const CCrossingTarget,
    target_count: u32,
) -> *mut c_void {
    replanner_new_angular_impl(
        config_ptr,
        vias_ptr,
        caps_ptr,
        via_count,
        targets_ptr,
        target_count,
        0.0,
    )
}

unsafe fn replanner_new_angular_impl(
    config_ptr: *const CReplannerConfig,
    vias_ptr: *const CPoint2d,
    caps_ptr: *const f64,
    via_count: u32,
    targets_ptr: *const CCrossingTarget,
    target_count: u32,
    max_angular_acceleration_rad_s2: f64,
) -> *mut c_void {
    replanner_new_margin_impl(
        config_ptr,
        vias_ptr,
        caps_ptr,
        via_count,
        targets_ptr,
        target_count,
        max_angular_acceleration_rad_s2,
        crate::clearance_margin::DEFAULT_MARGIN_M,
        None,
    )
}

#[allow(clippy::too_many_arguments)]
unsafe fn replanner_new_margin_impl(
    config_ptr: *const CReplannerConfig,
    vias_ptr: *const CPoint2d,
    caps_ptr: *const f64,
    via_count: u32,
    targets_ptr: *const CCrossingTarget,
    target_count: u32,
    max_angular_acceleration_rad_s2: f64,
    obstacle_margin_m: f64,
    mecanum: Option<(f64, f64, bool, f64, *const f64, u32)>,
) -> *mut c_void {
    clear_last_error();
    let mut capped_install_started = false;
    let result = catch_unwind(AssertUnwindSafe(|| -> Result<*mut c_void, String> {
        if !obstacle_margin_m.is_finite() || obstacle_margin_m < 0.0 {
            return Err("obstacle_margin_m must be finite and non-negative".into());
        }
        if config_ptr.is_null() {
            return Err("config_ptr is null".to_string());
        }
        if max_angular_acceleration_rad_s2.is_nan() || max_angular_acceleration_rad_s2 < 0.0 {
            return Err("max_angular_acceleration_rad_s2 must not be negative or NaN".into());
        }
        if target_count > 0 && via_count > 0 && vias_ptr.is_null() {
            return Err("vias_ptr is null with a nonzero via_count".to_string());
        }
        let vias: Vec<Point2d> = if vias_ptr.is_null() || via_count == 0 {
            vec![]
        } else {
            std::slice::from_raw_parts(vias_ptr, via_count as usize)
                .iter()
                .map(|p| (*p).into())
                .collect()
        };
        let c = *config_ptr;

        if c.pack.is_null() {
            return Err("config.pack is null".to_string());
        }

        // Increment the Arc's strong count rather than consuming C's raw
        // pointer. The pack stays owned by C (until C calls tempo_free_pack),
        // and we take an extra reference for the Replanner to hold.
        Arc::<GamePack>::increment_strong_count(c.pack as *const GamePack);
        let pack_arc = Arc::<GamePack>::from_raw(c.pack as *const GamePack);

        let alliance = alliance_from_u8(c.alliance)?;
        check_c_gains_finite(&c.gains)?;
        check_c_constraints_finite(&c.constraints)?;
        // a non-finite start time never advances the trajectory clock: the
        // follower holds its first sample and never completes.
        if !c.start_time_s.is_finite() {
            return Err(format!(
                "start_time_s must be finite (got {})",
                c.start_time_s
            ));
        }
        // the remaining scalars feed the planner and the follower directly.
        // A NaN pose or target plans nothing useful, a NaN radius inflates
        // nothing and reports only "no path found" once an obstacle is in
        // the way, a NaN latency shifts the reference by NaN, and a NaN
        // angular ceiling is neither a limit nor the documented "no limit".
        for (name, value) in [
            ("start_pose.x_m", c.start_pose.x_m),
            ("start_pose.y_m", c.start_pose.y_m),
            ("start_pose.heading_rad", c.start_pose.heading_rad),
            ("end_position.x_m", c.end_position.x_m),
            ("end_position.y_m", c.end_position.y_m),
            ("robot_radius_m", c.robot_radius_m),
            ("follower_latency_s", c.follower_latency_s),
        ] {
            if !value.is_finite() {
                return Err(format!("{name} must be finite (got {value})"));
            }
        }
        if c.robot_radius_m < 0.0 || c.follower_latency_s < 0.0 {
            return Err(format!(
                "robot_radius_m and follower_latency_s must be non-negative (got {}, {})",
                c.robot_radius_m, c.follower_latency_s
            ));
        }
        if c.max_angular_velocity_rad_s.is_nan() {
            return Err(
                "max_angular_velocity_rad_s must be a number (a non-positive or infinite value \
                 means no limit)"
                    .to_string(),
            );
        }
        let end_position: Point2d = c.end_position.into();
        let start_pose: Pose2d = c.start_pose.into();
        let mut constraints: TrajectoryConstraints = c.constraints.into();
        let gains: FollowerGains = c.gains.into();
        if ReplanMode::from_code(c.settings.mode).is_none() {
            return Err(format!(
                "settings.mode must be 0 (rejoin the planned path) or 1 (a new path); got {}",
                c.settings.mode
            ));
        }
        let settings: ReplanSettings = c.settings.into();

        // custom avoid rectangles apply to every alliance.
        let mut custom_obstacles: Vec<Obstacle> = Vec::new();
        if !c.extra_rects_ptr.is_null() && c.extra_rect_count > 0 {
            let rects = std::slice::from_raw_parts(c.extra_rects_ptr, c.extra_rect_count as usize);
            for (i, r) in rects.iter().enumerate() {
                if r.min_x >= r.max_x || r.min_y >= r.max_y {
                    continue; // skip degenerate rectangles.
                }
                custom_obstacles.push(Obstacle {
                    id: format!("customRect{}", i),
                    shape: Shape::Rectangle {
                        min: Point2d::new(r.min_x, r.min_y),
                        max: Point2d::new(r.max_x, r.max_y),
                    },
                    alliance: Alliance::Neutral,
                    note: None,
                });
            }
        }
        // parse custom avoid circles.
        if !c.extra_circles_ptr.is_null() && c.extra_circle_count > 0 {
            let circles =
                std::slice::from_raw_parts(c.extra_circles_ptr, c.extra_circle_count as usize);
            for (i, circle) in circles.iter().enumerate() {
                if circle.radius_m <= 0.0 {
                    continue; // skip degenerate circles.
                }
                custom_obstacles.push(Obstacle {
                    id: format!("customCircle{}", i),
                    shape: Shape::Circle {
                        center: Point2d::new(circle.center_x, circle.center_y),
                        radius_m: circle.radius_m,
                    },
                    alliance: Alliance::Neutral,
                    note: None,
                });
            }
        }

        // Parse keep-in regions: the route must stay inside all of them.
        let mut keep_in: Vec<crate::field::KeepIn> = Vec::new();
        if !c.keep_in_rects_ptr.is_null() && c.keep_in_rect_count > 0 {
            let rects =
                std::slice::from_raw_parts(c.keep_in_rects_ptr, c.keep_in_rect_count as usize);
            for r in rects {
                if r.min_x >= r.max_x || r.min_y >= r.max_y {
                    continue; // skip degenerate or inverted rectangles, as for avoid zones.
                }
                keep_in.push(crate::field::KeepIn::Rect {
                    min: Point2d::new(r.min_x, r.min_y),
                    max: Point2d::new(r.max_x, r.max_y),
                });
            }
        }
        if !c.keep_in_circles_ptr.is_null() && c.keep_in_circle_count > 0 {
            let circles =
                std::slice::from_raw_parts(c.keep_in_circles_ptr, c.keep_in_circle_count as usize);
            for circle in circles {
                if circle.radius_m <= 0.0 {
                    continue; // skip degenerate circles.
                }
                keep_in.push(crate::field::KeepIn::Circle {
                    center: Point2d::new(circle.center_x, circle.center_y),
                    radius_m: circle.radius_m,
                });
            }
        }

        // ordered crossings (from the Composer's .cross(id, allowance)).
        let mut cross_order: Vec<crate::traversal::Crossing> =
            if c.cross_order_ptr.is_null() || c.cross_order_count == 0 {
                Vec::new()
            } else {
                std::slice::from_raw_parts(c.cross_order_ptr, c.cross_order_count as usize)
                    .iter()
                    .map(|x| crate::traversal::Crossing {
                        terrain_index: x.terrain_index,
                        allowance_m: x.allowance_m,
                        anchor: true,
                        target: None,
                    })
                    .collect()
            };

        if target_count > 0 {
            if targets_ptr.is_null() || target_count as usize > cross_order.len() {
                return Err(
                    "crossing targets require a valid pointer and one entry per crossing"
                        .to_string(),
                );
            }
            let mut seen = vec![false; cross_order.len()];
            for target in std::slice::from_raw_parts(targets_ptr, target_count as usize) {
                let i = target.crossing_index as usize;
                let crossing = cross_order
                    .get_mut(i)
                    .ok_or("crossing target index is out of range")?;
                if seen[i] {
                    return Err("duplicate crossing target index".to_string());
                }
                seen[i] = true;
                let target = crate::traversal::CrossingTarget::new(
                    Point2d::new(target.target_x_m, target.target_y_m),
                    (!target.heading_rad.is_nan()).then_some(target.heading_rad),
                );
                if !target.is_valid() {
                    return Err(
                        "crossing target coordinates and heading must be finite".to_string()
                    );
                }
                let named = pack_arc
                    .terrain
                    .get(crossing.terrain_index as usize)
                    .ok_or("crossing target terrain index is out of range")?;
                if !pack_arc
                    .terrain_indices_by_id(&named.obstacle.id)
                    .into_iter()
                    .any(|j| {
                        crate::geometry::point_in_shape(
                            target.position,
                            &pack_arc.terrain[j].obstacle.shape,
                        )
                    })
                {
                    return Err(format!(
                        "crossing target must lie on terrain '{}'",
                        named.obstacle.id
                    ));
                }
                crossing.target = Some(target);
            }
        }

        // per-terrain cross-speed caps (from TempoTerrainConfig). Copied into an
        // owned Vec indexed like pack.terrain[]; empty when the pointer is null.
        let terrain_cross_speed_mps: Vec<f64> =
            if c.terrain_cross_speed_ptr.is_null() || c.terrain_cross_speed_count == 0 {
                Vec::new()
            } else {
                std::slice::from_raw_parts(
                    c.terrain_cross_speed_ptr,
                    c.terrain_cross_speed_count as usize,
                )
                .to_vec()
            };

        let curve_mode = if c.curve_mode == 1 {
            SegmentMode::Straight
        } else {
            SegmentMode::Smooth
        };
        let follower_kind = follower_kind_from_c(c.follower_kind, c.lookahead_m)?;
        if c.follower_kind == 2 && (!c.track_m.is_finite() || c.track_m <= 0.0) {
            return Err(format!(
                "differential follower requires a finite positive track_m (got {})",
                c.track_m
            ));
        }

        // decode rotation keyframes from the C array (mirrors the via_points pattern above).
        let rotation_keyframes: Vec<crate::rotation::RotationKeyframe> = if c
            .rotation_keyframes_ptr
            .is_null()
            || c.rotation_keyframe_count == 0
        {
            Vec::new()
        } else {
            std::slice::from_raw_parts(c.rotation_keyframes_ptr, c.rotation_keyframe_count as usize)
                .iter()
                .map(|k| crate::rotation::RotationKeyframe {
                    at_fraction: k.at_fraction,
                    angle_rad: k.angle_rad,
                    max_turn_rate_rad_s: if k.max_turn_rate_rad_s.is_nan() {
                        None
                    } else {
                        Some(k.max_turn_rate_rad_s)
                    },
                    max_turn_acceleration_rad_s2: None,
                })
                .collect()
        };
        // holonomic drives slew-limit the reference heading to the chassis
        // angular-velocity cap (keeps a face-travel reversal at a sharp node, and any
        // uncapped keyframe, trackable). Tank control (code 2) couples heading
        // to travel. Zero or non-finite caps leave the heading profile unbounded.
        let heading_omega_cap = if c.follower_kind == 2
            || !(c.max_angular_velocity_rad_s.is_finite() && c.max_angular_velocity_rad_s > 0.0)
        {
            f64::INFINITY
        } else {
            c.max_angular_velocity_rad_s
        };
        let mut heading = crate::rotation::HeadingSpec {
            start_heading_rad: c.start_heading_rad,
            keyframes: rotation_keyframes,
            face_travel: c.face_travel != 0,
            max_angular_velocity_rad_s: heading_omega_cap,
            max_angular_acceleration_rad_s2: if c.follower_kind != 2
                && max_angular_acceleration_rad_s2 > 0.0
            {
                max_angular_acceleration_rad_s2
            } else {
                f64::INFINITY
            },
            initial_angular_velocity_rad_s: 0.0,
            no_narrow_turns: false,
            planned_aims: Vec::new(),
            rotation_locks: Vec::new(),
            free_heading: false,
            module_speed: None,
        }
        .normalized();

        let extension = RobotExtension {
            front_m: c.extension.front_m,
            back_m: c.extension.back_m,
            left_m: c.extension.left_m,
            right_m: c.extension.right_m,
        };
        if !extension.is_valid() {
            return Err("robot extension values must be finite and >= 0".to_string());
        }
        let robot_footprint = if c.footprint_vertices_ptr.is_null() || c.footprint_vertex_count < 3
        {
            None
        } else {
            let vertices = std::slice::from_raw_parts(
                c.footprint_vertices_ptr,
                c.footprint_vertex_count as usize,
            )
            .iter()
            .map(|p| Point2d::new(p.x_m, p.y_m))
            .collect();
            Some(
                RobotFootprint::new(vertices, extension)
                    .ok_or_else(|| "invalid robot footprint vertices".to_string())?,
            )
        };

        if let Some((
            strafe_efficiency,
            turn_radius_m,
            free_heading,
            margin,
            aims_ptr,
            aims_count,
        )) = mecanum
        {
            if !margin.is_finite() || !(0.0..1.0).contains(&margin) {
                return Err("[Tempo] mecanum margin must be finite, at least 0 and below 1".into());
            }
            if !(strafe_efficiency > 0.0 && strafe_efficiency <= 1.0) {
                return Err("strafe_efficiency must be above 0 and at most 1".to_string());
            }
            let turn_radius_m = if turn_radius_m.is_nan() {
                let vertices: Vec<Point2d> =
                    if c.footprint_vertices_ptr.is_null() || c.footprint_vertex_count < 3 {
                        Vec::new()
                    } else {
                        std::slice::from_raw_parts(
                            c.footprint_vertices_ptr,
                            c.footprint_vertex_count as usize,
                        )
                        .iter()
                        .map(|p| Point2d::new(p.x_m, p.y_m))
                        .collect()
                    };
                crate::trajectory::MecanumLimits::outline_turn_radius(&vertices, c.robot_radius_m)
            } else {
                turn_radius_m
            };
            if !(turn_radius_m.is_finite() && turn_radius_m >= 0.0) {
                return Err("turn_radius_m must be finite and non-negative, or NaN".to_string());
            }
            if aims_count > 64 || (aims_count > 0 && aims_ptr.is_null()) {
                return Err("planned aims require at most 64 six-double records".into());
            }
            if aims_count > 0 && !heading.face_travel {
                for values in
                    std::slice::from_raw_parts(aims_ptr, aims_count as usize * 6).chunks_exact(6)
                {
                    let [x, y, angle, from, until, cap] = <[f64; 6]>::try_from(values).unwrap();
                    let point = if x.is_nan() && y.is_nan() {
                        None
                    } else {
                        if !x.is_finite() || !y.is_finite() {
                            return Err("planned aim point must be finite".into());
                        }
                        Some(Point2d::new(x, y))
                    };
                    if !angle.is_finite()
                        || !(0.0..=1.0).contains(&from)
                        || (!until.is_nan() && !(0.0..=1.0).contains(&until))
                        || (!cap.is_nan() && !(cap.is_finite() && cap > 0.0))
                    {
                        return Err("planned aim heading, window or turn rate is invalid".into());
                    }
                    heading.planned_aims.push(crate::rotation::PlannedAim {
                        freeze_radius_m: 0.05,
                        point,
                        angle_rad: angle,
                        from_fraction: from,
                        until_fraction: (!until.is_nan()).then_some(until),
                        turn_rate_rad_s: (!cap.is_nan()).then_some(cap),
                    });
                }
            }
            constraints.mecanum = Some(crate::trajectory::MecanumLimits {
                strafe_efficiency,
                turn_radius_m,
                reactive_heading: free_heading,
                margin,
            });
        }

        let via_speed_caps = if !caps_ptr.is_null() && via_count > 0 {
            let caps = std::slice::from_raw_parts(caps_ptr, via_count as usize);
            if caps.iter().any(|cap| cap.is_finite()) {
                caps.to_vec()
            } else {
                Vec::new()
            }
        } else {
            Vec::new()
        };

        // initial planning and later replans share the complete configuration
        // and the pack's static-geometry cache.
        let config = ReplannerConfig {
            pack: pack_arc,
            alliance,
            robot_radius_m: c.robot_radius_m,
            obstacle_margin_m,
            robot_footprint,
            constraints,
            gains,
            heading,
            end_position,
            settings,
            avoid_zone_mask: c.avoid_zone_mask,
            custom_obstacles,
            keep_in,
            cross_order,
            terrain_cross_speed_mps,
            follower_kind,
            track_m: c.track_m,
            curve_mode,
            via_points: vias,
            // BEGIN TEMPO VIA-CAP ADDITIVE BOUNDARY
            via_speed_caps,
            leg_curve_modes: Vec::new(),
            boundary_tangents: [None; 2],
            biased_boundaries: [false; 2],
            curve: None,
            // END TEMPO VIA-CAP ADDITIVE BOUNDARY
            follower_latency_s: c.follower_latency_s,
        };

        let cache = crate::pathfinding::plan_cache_for_pack(&config.pack);
        let trajectory = Replanner::plan_route_cached(
            &config,
            Point2d::new(start_pose.x_m, start_pose.y_m),
            Some(&cache),
        )
        .ok_or_else(|| {
            if target_count > 0 {
                "no feasible route through the required terrain crossing target".to_string()
            } else {
                "no path found between start and end".to_string()
            }
        })?;

        let mut follower = make_follower(follower_kind, trajectory, gains, c.start_time_s);
        follower.set_latency(c.follower_latency_s);
        let mut replanner = Replanner::new(follower, config, c.start_time_s);
        replanner.set_plan_cache(cache);

        if !caps_ptr.is_null() && via_count > 0 {
            capped_install_started = true;
            #[cfg(debug_assertions)]
            if VIA_CAPPED_TEST_PANIC_ONCE.with(|armed| armed.replace(false)) {
                panic!("injected via-cap install panic");
            }
        }

        Ok(Box::into_raw(Box::new(replanner)) as *mut c_void)
    }));
    match result {
        Ok(Ok(ptr)) => ptr,
        Ok(Err(msg)) => {
            set_last_error(msg);
            std::ptr::null_mut()
        }
        Err(payload) if capped_install_started => {
            set_last_error(format!(
                "panic in tempo_replanner_new_via_capped: {}",
                panic_payload_text(payload.as_ref())
            ));
            std::ptr::null_mut()
        }
        Err(_) => {
            set_last_error("panic in tempo_replanner_new");
            std::ptr::null_mut()
        }
    }
}

/// run one tick of the control loop. Pass the robot's current pose and
/// the current wall-clock time; get back the commanded chassis speeds
/// in the robot frame. On error, returns zero speeds and sets
/// `tempo_last_error`.
///
/// `heading_override_rad` controls dynamic heading:
///   * `NaN`: use the trajectory's baked heading profile (the deterministic
///     keyframes). This is the static case.
///   * finite: use this angle as the target heading for this tick only,
///     overriding the baked profile. The Java side uses this to implement
///     `AimAtPoint(Supplier)` and `AimAtZone(String)`: it computes the
///     desired angle in Java and passes it down.
///
/// NaN is the no-override sentinel; valid angles are finite.
///
/// # Safety
///
/// `ptr` must be a valid Replanner handle from `tempo_replanner_new`.
#[no_mangle]
pub unsafe extern "C" fn tempo_replanner_tick(
    ptr: *mut c_void,
    pose: CPose2d,
    now_s: f64,
    heading_override_rad: f64,
) -> CChassisSpeeds {
    clear_last_error();
    let result = catch_unwind(AssertUnwindSafe(|| {
        if ptr.is_null() {
            return Err("ptr is null".to_string());
        }
        let replanner = &mut *(ptr as *mut Replanner);
        let override_opt = if heading_override_rad.is_nan() {
            None
        } else {
            Some(heading_override_rad)
        };
        let cmd = replanner.tick_with_override(pose.into(), now_s, override_opt);
        Ok(cmd.into())
    }));
    match result {
        Ok(Ok(speeds)) => speeds,
        Ok(Err(msg)) => {
            set_last_error(msg);
            CChassisSpeeds {
                vx_mps: 0.0,
                vy_mps: 0.0,
                omega_rad_ps: 0.0,
            }
        }
        Err(_) => {
            set_last_error("panic in tempo_replanner_tick");
            CChassisSpeeds {
                vx_mps: 0.0,
                vy_mps: 0.0,
                omega_rad_ps: 0.0,
            }
        }
    }
}

/// True once the trajectory has fully elapsed.
///
/// # Safety
///
/// `ptr` must be a valid Replanner handle from `tempo_replanner_new`.
#[no_mangle]
pub unsafe extern "C" fn tempo_replanner_is_complete(ptr: *mut c_void, now_s: f64) -> bool {
    let result = catch_unwind(AssertUnwindSafe(|| {
        if ptr.is_null() {
            return false;
        }
        let replanner = &*(ptr as *const Replanner);
        replanner.is_complete(now_s)
    }));
    result.unwrap_or(false)
}

/// rebase a replanner's wall-clock time origin to `now_s`.
///
/// for a replanner built ahead of time (pre-generated while an earlier segment
/// was still driving, then cached until its segment begins), call this at
/// activation so its time-controlled follower starts at `t_into = 0` instead of
/// jumping forward by however long it sat cached. Clears transient blend/replan/
/// stall state; leaves the planned route and via progress untouched. No-op on a
/// null handle. A non-finite `now_s` is ignored with the error slot set: a
/// NaN time base would freeze the follower clock, and the replanner keeps
/// the state it had.
///
/// # Safety
///
/// `ptr` must be a valid Replanner handle from `tempo_replanner_new`.
#[no_mangle]
pub unsafe extern "C" fn tempo_replanner_rebase_time(ptr: *mut c_void, now_s: f64) {
    clear_last_error();
    let _ = catch_unwind(AssertUnwindSafe(|| {
        if ptr.is_null() {
            return;
        }
        if !now_s.is_finite() {
            set_last_error(format!(
                "tempo_replanner_rebase_time: now_s must be finite (got {now_s})"
            ));
            return;
        }
        let replanner = &mut *(ptr as *mut Replanner);
        replanner.rebase_time(now_s);
    }));
}

/// True when commanded motion stops making forward progress. Wrappers treat
/// this as segment failure and run the fail-case without waiting for the
/// trajectory clock to expire.
///
/// # Safety
///
/// `ptr` must be a valid Replanner handle from `tempo_replanner_new`.
#[no_mangle]
pub unsafe extern "C" fn tempo_replanner_is_stalled(ptr: *mut c_void) -> bool {
    let result = catch_unwind(AssertUnwindSafe(|| {
        if ptr.is_null() {
            return false;
        }
        let replanner = &*(ptr as *const Replanner);
        replanner.is_stalled()
    }));
    result.unwrap_or(false)
}

// BEGIN TEMPO LIVE-TUNING ADDITIVE BOUNDARY
/// replace follower gains for live tuning (`Tunable`). Applies to the running follower and every
/// future replan. Null-safe no-op on a null handle or gains pointer. A
/// non-finite gain is rejected as a whole: the error slot is set and the
/// running gains are left untouched.
///
/// # Safety
/// `ptr` must be a live Replanner handle; `gains` must point to a valid
/// CFollowerGains or be null.
#[no_mangle]
pub unsafe extern "C" fn tempo_replanner_set_gains(ptr: *mut c_void, gains: *const CFollowerGains) {
    clear_last_error();
    let result = catch_unwind(AssertUnwindSafe(|| {
        if ptr.is_null() || gains.is_null() {
            return;
        }
        let gains = *gains;
        if let Err(message) = check_c_gains_finite(&gains) {
            set_last_error(format!("tempo_replanner_set_gains: {message}"));
            return;
        }
        let replanner = &mut *(ptr as *mut Replanner);
        replanner.set_gains(FollowerGains::from(gains));
    }));
    let _ = result;
}

/// Replanning observability: how many replans installed a new trajectory,
/// when the last one landed (NaN when none has), and whether any attempt
/// failed outright (latched). Null-safe; a null handle reports zeros.
///
/// # Safety
/// `ptr` must be a live Replanner handle from `tempo_replanner_new`; the out
/// pointers must be valid for writes or null (skipped individually).
#[no_mangle]
pub unsafe extern "C" fn tempo_replanner_replan_stats(
    ptr: *mut c_void,
    out_completed: *mut u32,
    out_last_replan_s: *mut f64,
    out_failed: *mut bool,
) {
    let result = catch_unwind(AssertUnwindSafe(|| {
        let (completed, last_s, failed) = if ptr.is_null() {
            (0u32, f64::NAN, false)
        } else {
            let replanner = &*(ptr as *const Replanner);
            (
                replanner.replans_completed(),
                replanner.last_replan_s().unwrap_or(f64::NAN),
                replanner.replan_failed(),
            )
        };
        if !out_completed.is_null() {
            *out_completed = completed;
        }
        if !out_last_replan_s.is_null() {
            *out_last_replan_s = last_s;
        }
        if !out_failed.is_null() {
            *out_failed = failed;
        }
    }));
    let _ = result;
}
// END TEMPO LIVE-TUNING ADDITIVE BOUNDARY

// BEGIN TEMPO SIM-PHYSICS ADDITIVE BOUNDARY
/// One deterministic point-mass simulation session for headless SimRun: the
/// integrator plus the seeded realism noise streams, shared by every binding
/// so a seeded run is identical in Java, Python, and C++. Zero disables the
/// matching effect. Returns null (with the error slot set) on a non-finite
/// or negative parameter.
///
/// # Safety
/// the returned handle is owned by the caller and must be released with
/// `tempo_sim_physics_free`.
#[no_mangle]
pub unsafe extern "C" fn tempo_sim_physics_new(
    x_m: f64,
    y_m: f64,
    heading_rad: f64,
    tick_s: f64,
    motor_lag_tau_s: f64,
    accel_limit_mps2: f64,
    odom_sigma_xy_m: f64,
    odom_sigma_theta_rad: f64,
    loop_jitter_sigma_s: f64,
    seed: u64,
) -> *mut c_void {
    clear_last_error();
    let result = catch_unwind(AssertUnwindSafe(|| {
        let pose_ok = x_m.is_finite() && y_m.is_finite() && heading_rad.is_finite();
        let knobs = [
            tick_s,
            motor_lag_tau_s,
            accel_limit_mps2,
            odom_sigma_xy_m,
            odom_sigma_theta_rad,
            loop_jitter_sigma_s,
        ];
        if !pose_ok || knobs.iter().any(|v| !v.is_finite() || *v < 0.0) || tick_s <= 0.0 {
            set_last_error(
                "tempo_sim_physics_new: parameters must be finite, knobs >= 0, tick_s > 0",
            );
            return std::ptr::null_mut();
        }
        let sim = crate::sim_physics::SimPhysics::new(
            Pose2d {
                x_m,
                y_m,
                theta_rad: heading_rad,
            },
            crate::sim_physics::SimPhysicsConfig {
                tick_s,
                motor_lag_tau_s,
                accel_limit_mps2,
                odom_sigma_xy_m,
                odom_sigma_theta_rad,
                loop_jitter_sigma_s,
                seed,
            },
        );
        Box::into_raw(Box::new(sim)) as *mut c_void
    }));
    result.unwrap_or_else(|_| {
        set_last_error("panic in tempo_sim_physics_new");
        std::ptr::null_mut()
    })
}

/// the pose the follower under test should be handed this tick (true pose
/// plus accumulated odometry drift), written as `[x_m, y_m, heading_rad]`.
///
/// # Safety
/// `ptr` must be a live handle from `tempo_sim_physics_new`; `out` must be
/// valid for three f64 writes.
#[no_mangle]
pub unsafe extern "C" fn tempo_sim_physics_reported(ptr: *mut c_void, out: *mut f64) -> u8 {
    let result = catch_unwind(AssertUnwindSafe(|| {
        if ptr.is_null() || out.is_null() {
            return 0u8;
        }
        let sim = &*(ptr as *const crate::sim_physics::SimPhysics);
        let pose = sim.reported_pose();
        let slice = std::slice::from_raw_parts_mut(out, 3);
        slice[0] = pose.x_m;
        slice[1] = pose.y_m;
        slice[2] = pose.theta_rad;
        1u8
    }));
    result.unwrap_or_else(|_| {
        set_last_error("panic in tempo_sim_physics_reported");
        0
    })
}

/// advance one loop period under a robot-frame command. Writes
/// `[true_x, true_y, true_heading, reported_x, reported_y, reported_heading,
/// t_s, dt_s]`.
///
/// # Safety
/// `ptr` must be a live handle from `tempo_sim_physics_new`; `out` must be
/// valid for eight f64 writes.
#[no_mangle]
pub unsafe extern "C" fn tempo_sim_physics_step(
    ptr: *mut c_void,
    vx_mps: f64,
    vy_mps: f64,
    omega_rad_ps: f64,
    out: *mut f64,
) -> u8 {
    let result = catch_unwind(AssertUnwindSafe(|| {
        if ptr.is_null() || out.is_null() {
            return 0u8;
        }
        let sim = &mut *(ptr as *mut crate::sim_physics::SimPhysics);
        let step = sim.step(ChassisSpeeds {
            vx_mps,
            vy_mps,
            omega_rad_ps,
        });
        let slice = std::slice::from_raw_parts_mut(out, 8);
        slice[0] = step.true_pose.x_m;
        slice[1] = step.true_pose.y_m;
        slice[2] = step.true_pose.theta_rad;
        slice[3] = step.reported_pose.x_m;
        slice[4] = step.reported_pose.y_m;
        slice[5] = step.reported_pose.theta_rad;
        slice[6] = step.t_s;
        slice[7] = step.dt_s;
        1u8
    }));
    result.unwrap_or_else(|_| {
        set_last_error("panic in tempo_sim_physics_step");
        0
    })
}

/// release a session created by `tempo_sim_physics_new`. Null-safe.
///
/// # Safety
/// `ptr` must be a handle from `tempo_sim_physics_new` or null, and must not
/// be used after this call.
#[no_mangle]
pub unsafe extern "C" fn tempo_sim_physics_free(ptr: *mut c_void) {
    let result = catch_unwind(AssertUnwindSafe(|| {
        if !ptr.is_null() {
            drop(Box::from_raw(ptr as *mut crate::sim_physics::SimPhysics));
        }
    }));
    let _ = result;
}
// END TEMPO SIM-PHYSICS ADDITIVE BOUNDARY

// BEGIN TEMPO AUTO-RUNTIME ADDITIVE BOUNDARY
/// Metadata for one ordered crossing. The original `CCrossing` layout is fixed.
#[repr(C)]
#[derive(Debug, Clone, Copy)]
pub struct CCrossingTarget {
    pub crossing_index: u32,
    pub target_x_m: f64,
    pub target_y_m: f64,
    /// NaN holds the entry heading; finite values require a fixed facing.
    pub heading_rad: f64,
}

/// construct a route with required crossing targets and optional capped vias.
/// all coordinates and headings are already in the planning frame.
///
/// # Safety
/// Config, vias and caps follow `tempo_replanner_new_via_capped`. A nonzero
/// target count requires that many readable `CCrossingTarget` values.
#[no_mangle]
pub unsafe extern "C" fn tempo_replanner_new_targeted(
    config_ptr: *const CReplannerConfig,
    vias_ptr: *const CPoint2d,
    caps_ptr: *const f64,
    via_count: u32,
    targets_ptr: *const CCrossingTarget,
    target_count: u32,
) -> *mut c_void {
    replanner_new_targeted_impl(
        config_ptr,
        vias_ptr,
        caps_ptr,
        via_count,
        targets_ptr,
        target_count,
    )
}

/// most poses one sampling call returns. A trajectory is a dense sample
/// list read by linear interpolation, so past its own density every extra
/// pose repeats the same segments; the wrappers draw 250. The cap bounds
/// the sample vector the core allocates for a caller-chosen count, which
/// would otherwise size a multi-gigabyte allocation from a stray argument.
pub const POSE_SAMPLE_CAP: u32 = 1 << 16;

/// the name of the thread a prebake bakes its crossing variants on, as a
/// thread listing or a kernel scheduler trace shows it.
pub const FIELD_BAKE_THREAD: &str = "tempo-bake";

/// prebake the pack's static corner-visibility graph for one alliance.
/// Indexes geometry only; no route, pose, or trajectory is precomputed.
/// construction computes any missing cache entries when this call is skipped.
/// The default key is baked before the call returns and the crossing
/// variants on a thread of their own ([`FIELD_BAKE_THREAD`]) under
/// `SCHED_BATCH` at nice 19, whatever the calling thread runs at, so the bake
/// never holds a core a robot loop is runnable on.
///
/// `footprint_xy` is `footprint_len` x/y pairs (the exact outline the route
/// serializer would send); `footprint_plain_circle` mirrors the wrapper rule
/// deciding whether the outline crosses to the planner at all. The key baked
/// here must match what `AutoRuntime` derives from a route, so wrappers must
/// pass the same values they serialize.
///
/// # Safety
/// `pack` must be a live pack handle from `tempo_load_pack`; `footprint_xy`
/// must be valid for `2 * footprint_len` doubles whenever the outline is
/// read (`footprint_len > 0` and `footprint_plain_circle == 0`). A null
/// `footprint_xy` with a nonzero length on that path returns -1 with the
/// error slot set instead of reading through the pointer.
#[no_mangle]
pub unsafe extern "C" fn tempo_auto_prebake_field(
    pack: *mut c_void,
    alliance: u8,
    robot_radius_m: f64,
    footprint_xy: *const f64,
    footprint_len: u32,
    footprint_plain_circle: u8,
    avoid_mask: u64,
) -> i32 {
    clear_last_error();
    let result = catch_unwind(AssertUnwindSafe(|| -> Result<(), String> {
        if pack.is_null() {
            return Err("pack is null".to_string());
        }
        let alliance = alliance_from_u8(alliance)?;
        Arc::<GamePack>::increment_strong_count(pack as *const GamePack);
        let pack_arc = Arc::<GamePack>::from_raw(pack as *const GamePack);
        // the wrapper's footprint rule, mirrored from AutoRuntime plan
        // packing: the outline crosses to the planner only when it isn't the
        // plain circle the radius already describes (boot has no extension).
        let footprint = if footprint_len > 0 && footprint_plain_circle == 0 {
            if footprint_xy.is_null() {
                return Err(format!(
                    "footprint_xy is null with footprint_len {footprint_len}"
                ));
            }
            let slice = std::slice::from_raw_parts(footprint_xy, 2 * footprint_len as usize);
            crate::field::RobotFootprint::new(
                slice
                    .chunks_exact(2)
                    .map(|p| crate::field::Point2d::new(p[0], p[1]))
                    .collect(),
                crate::field::RobotExtension::none(),
            )
        } else {
            None
        };
        let cache = crate::pathfinding::plan_cache_for_pack(&pack_arc);
        // cache the default key synchronously and crossing variants on a
        // thread below the loop. A plan computes any variant whose cache
        // entry is not ready, as it does where the thread cannot start.
        crate::pathfinding::bake_field_key(
            &pack_arc,
            alliance,
            robot_radius_m,
            avoid_mask,
            0,
            footprint.as_ref(),
            &[],
            &[],
            &cache,
        );
        crate::worker_pool::spawn_below_the_loop(FIELD_BAKE_THREAD, move || {
            crate::pathfinding::bake_field_variants(
                &pack_arc,
                alliance,
                robot_radius_m,
                avoid_mask,
                footprint.as_ref(),
                &cache,
            );
        });
        Ok(())
    }));
    match result {
        Ok(Ok(())) => 0,
        Ok(Err(message)) => {
            set_last_error(message);
            -1
        }
        Err(_) => {
            set_last_error("panic in tempo_auto_prebake_field".to_string());
            -1
        }
    }
}

/// the object behind a `tempo_auto_*` handle. The panic latch lives on the
/// runtime itself (`AutoRuntime::poison`): a tick that panicked partway
/// through leaves the sequencer torn, and from then on every tick on this
/// handle returns -1 with zeroed speeds and the error slot set, until the
/// host frees it.
struct AutoHandle {
    runtime: crate::auto_runtime::AutoRuntime,
    tick_position: [f64; 2],
    /// the host's answers for the tick, refilled each tick so their storage
    /// is reused
    inputs: crate::auto_runtime::AutoTickInputs,
    #[cfg(debug_assertions)]
    test_panic_once: bool,
    /// one injected panic in the next status write (`auto_status_test_inject_panic_once`)
    #[cfg(debug_assertions)]
    test_status_panic_once: std::cell::Cell<bool>,
}

/// the message a panic carried, for the error slot.
fn panic_payload_text(payload: &(dyn std::any::Any + Send)) -> &str {
    if let Some(text) = payload.downcast_ref::<&str>() {
        text
    } else if let Some(text) = payload.downcast_ref::<String>() {
        text.as_str()
    } else {
        "non-string panic payload"
    }
}

/// why a poisoned runtime refuses a tick: the planning worker's fault, or a
/// panicking call's latch
fn poisoned_reason(runtime: &crate::auto_runtime::AutoRuntime) -> String {
    match runtime.fault() {
        Some(fault) => format!("auto runtime poisoned: {fault}; free it and build a new one"),
        None => "auto runtime poisoned by an earlier panic; free it and build a new one".into(),
    }
}

/// the -1 contract of both tick entry points: the command is a full stop.
unsafe fn zero_auto_speeds(out_speeds: *mut f64) {
    if !out_speeds.is_null() {
        std::slice::from_raw_parts_mut(out_speeds, 3).fill(0.0);
    }
}

/// arm one injected panic inside the next `tempo_auto_tick` /
/// `tempo_auto_tick_advanced` on this handle that reaches the sequencer. Debug builds only;
/// in release the latch does not exist and the next tick runs normally.
///
/// # Safety
/// `handle` must be a live, exclusively accessed auto handle or null.
#[doc(hidden)]
pub unsafe fn auto_runtime_test_inject_panic_once(handle: *mut c_void) {
    #[cfg(debug_assertions)]
    if let Some(handle) = (handle as *mut AutoHandle).as_mut() {
        handle.test_panic_once = true;
    }
    #[cfg(not(debug_assertions))]
    let _ = handle;
}

/// arm one injected panic inside the next status write on this handle, from
/// `tempo_auto_status` or after the tick of `tempo_auto_tick_status`. Debug
/// builds only; in release the latch does not exist.
///
/// # Safety
/// `handle` must be a live auto handle or null.
#[doc(hidden)]
pub unsafe fn auto_status_test_inject_panic_once(handle: *mut c_void) {
    #[cfg(debug_assertions)]
    if let Some(handle) = (handle as *const AutoHandle).as_ref() {
        handle.test_status_panic_once.set(true);
    }
    #[cfg(not(debug_assertions))]
    let _ = handle;
}

/// construct the core auto sequencer from a serialized route
/// (`tempo.sequencing-route/v1`: a lowered Composer route with
/// resolved constraints, junctions, rotation, hook labels, trigger
/// declarations). Commands never cross: hooks fire back as
/// `(segment, kind, index)` references from `tempo_auto_tick`, and the host
/// schedules its own `Command` objects. Null (with the error slot set) on a
/// malformed route.
///
/// # Safety
/// `pack` must be a live pack handle from `tempo_load_pack`; `route_json`
/// must be valid for `route_json_len` bytes. The returned handle is owned by
/// the caller and must be released with `tempo_auto_free`.
#[no_mangle]
pub unsafe extern "C" fn tempo_auto_new(
    pack: *mut c_void,
    route_json: *const u8,
    route_json_len: u32,
    runtime_alliance: u8,
) -> *mut c_void {
    clear_last_error();
    let result = catch_unwind(AssertUnwindSafe(|| -> Result<*mut c_void, String> {
        if pack.is_null() {
            return Err("pack is null".to_string());
        }
        if route_json.is_null() {
            return Err("route_json is null".to_string());
        }
        let bytes = std::slice::from_raw_parts(route_json, route_json_len as usize);
        let json = std::str::from_utf8(bytes).map_err(|e| format!("route json utf-8: {e}"))?;
        let (config, start_pose, segments) = crate::auto_runtime::route_from_json(json)?;
        let runtime_alliance = alliance_from_u8(runtime_alliance)?;
        Arc::<GamePack>::increment_strong_count(pack as *const GamePack);
        let pack_arc = Arc::<GamePack>::from_raw(pack as *const GamePack);
        crate::auto_runtime::validate_crossing_targets(&pack_arc, &segments)?;
        let runtime = crate::auto_runtime::AutoRuntime::new(
            pack_arc,
            config,
            start_pose,
            segments,
            runtime_alliance,
        );
        let handle = AutoHandle {
            runtime,
            tick_position: [f64::NAN; 2],
            inputs: crate::auto_runtime::AutoTickInputs::default(),
            #[cfg(debug_assertions)]
            test_panic_once: false,
            #[cfg(debug_assertions)]
            test_status_panic_once: std::cell::Cell::new(false),
        };
        Ok(Box::into_raw(Box::new(handle)) as *mut c_void)
    }));
    match result {
        Ok(Ok(ptr)) => ptr,
        Ok(Err(msg)) => {
            set_last_error(msg);
            std::ptr::null_mut()
        }
        Err(_) => {
            set_last_error("panic in tempo_auto_new");
            std::ptr::null_mut()
        }
    }
}

/// cache the first trajectory without starting clocks, evaluating host
/// predicates, or firing hooks. A repeated call before start is idempotent.
/// the first driving handoff rebases the cached plan to its actual time and
/// rebuilds it if the live start is incompatible with the cached start.
/// returns 1 when cached, 0 when no first route exists or the runtime has
/// already started, and -1 (with the error slot set) on an invalid handle or
/// panic. A no-route result leaves normal first-tick failure policy unchanged.
///
/// # Safety
/// `ptr` must be a live, exclusively accessed handle from `tempo_auto_new`, or null.
#[no_mangle]
pub unsafe extern "C" fn tempo_auto_warm(ptr: *mut c_void) -> i32 {
    clear_last_error();
    if ptr.is_null() {
        set_last_error("auto handle is null");
        return -1;
    }
    let handle = &mut *(ptr as *mut AutoHandle);
    if handle.runtime.is_poisoned() {
        set_last_error("auto runtime poisoned by an earlier panic; free it and build a new one");
        return -1;
    }
    match catch_unwind(AssertUnwindSafe(|| handle.runtime.warm())) {
        Ok(cached) => i32::from(cached),
        Err(payload) => {
            handle.runtime.poison();
            set_last_error(format!(
                "panic in tempo_auto_warm: {}",
                panic_payload_text(payload.as_ref())
            ));
            -1
        }
    }
}

/// anchor the auto clock that `matchTime` triggers count from, in the time
/// base `tempo_auto_tick` takes. A route that runs as one step of a larger
/// auto passes the moment that auto started (usually negative: before this
/// route's own time zero), so `matchTime(t)` fires `t` seconds into the auto.
/// Without an anchor the clock starts at the first tick. Returns 1 when
/// applied, 0 when the runtime has already ticked or `auto_start_s` is not
/// finite, and -1 (with the error slot set) on a null or poisoned handle.
///
/// # Safety
/// `ptr` must be a live, exclusively accessed handle from `tempo_auto_new`, or null.
#[no_mangle]
pub unsafe extern "C" fn tempo_auto_set_auto_start(ptr: *mut c_void, auto_start_s: f64) -> i32 {
    clear_last_error();
    if ptr.is_null() {
        set_last_error("auto handle is null");
        return -1;
    }
    let handle = &mut *(ptr as *mut AutoHandle);
    if handle.runtime.is_poisoned() {
        set_last_error("auto runtime poisoned by an earlier panic; free it and build a new one");
        return -1;
    }
    match catch_unwind(AssertUnwindSafe(|| {
        handle.runtime.set_auto_start_time(auto_start_s)
    })) {
        Ok(applied) => i32::from(applied),
        Err(payload) => {
            handle.runtime.poison();
            set_last_error(format!(
                "panic in tempo_auto_set_auto_start: {}",
                panic_payload_text(payload.as_ref())
            ));
            -1
        }
    }
}

/// One sequencer tick. `until` is the current segment's `endWhen` predicate,
/// already evaluated host-side; bit `i` of `when_bits` answers the current
/// segment's trigger `i` when it is a `Condition.when` predicate. Reactive
/// aims evaluate in the core; the host supplies only what lives in robot
/// code: bit `i` of `aim_when_bits`
/// answers the current segment's aim `i` when it is armed by a
/// `Condition.when` predicate, and `aim_supplied` carries two f64 slots per
/// aim (`SUPPLIED_HEADING` reads `[heading_rad, _]`, `TOWARD_SUPPLIER` reads
/// `[x_m, y_m]`; NaN in the first slot = supplier yielded null; may be null
/// with `aim_supplied_len` 0 when the segment has no supplier aims). Writes
/// the robot-frame command to `out_speeds` (`[vx, vy, omega]`) and up to
/// `fired_cap` fired-hook references to `out_fired` as
/// `[segment, kind, index]` triples, where kind is 0 = runDuring,
/// 1 = trigger, 2 = fail-case fallback. Returns the TOTAL number of hooks
/// fired (which may exceed `fired_cap`; only `fired_cap` triples are
/// written, and the rest stay queued for `tempo_auto_drain_fired` or the
/// next tick), -1 on error, or -2 when the tick transitioned into a segment
/// whose predicates/suppliers must be sampled fresh: nothing is written or
/// drained. Re-read the current segment, rebuild the input answers, and
/// call again with the same pose and `now_s` (bounded: each re-entry starts
/// at a strictly later segment).
///
/// the -1 contract means the handle is unusable: a null handle, a null
/// `out_speeds`, or a panic caught inside the sequencer. On every such path
/// the error slot names the cause, `out_speeds` is written as `[0, 0, 0]`
/// when it is non-null, and nothing is drained, so a host that reuses one
/// output buffer across ticks never re-commands a stale velocity. A caught
/// panic also latches the handle: every later tick on it returns -1 the
/// same way until the host frees it, because the sequencer's state after
/// an unwind is not one any plan produced. A host treats -1 as a fault:
/// command zero, report the error once, free the handle.
///
/// a tick without a usable pose is a loop of the route, and not a fault
/// of the handle. With a finite `now_s` and a non-finite pose the
/// sequencer runs the timers that need no pose (the auto clock,
/// `matchTime` moments, a leg's clock triggers and its give-up time),
/// writes a stop to `out_speeds` and the tick's firings to `out_fired`,
/// and holds every leg until a pose returns; no leg starts before the
/// route's first tick with a pose. A non-finite `now_s` cannot be placed
/// on the route clock: it returns 0 with a stop in `out_speeds` and the
/// input named in the error slot, drains nothing, and changes nothing
/// else.
///
/// # Safety
/// `ptr` must be a live handle from `tempo_auto_new`; `out_speeds` must be
/// valid for three f64 writes; `out_fired` must be valid for
/// `3 * fired_cap` u32 writes (may be null when `fired_cap` is 0);
/// `aim_supplied` must be valid for `aim_supplied_len` f64 reads (may be
/// null when `aim_supplied_len` is 0).
#[no_mangle]
pub unsafe extern "C" fn tempo_auto_tick(
    ptr: *mut c_void,
    x_m: f64,
    y_m: f64,
    heading_rad: f64,
    now_s: f64,
    until: u8,
    when_bits: u64,
    aim_when_bits: u64,
    aim_supplied: *const f64,
    aim_supplied_len: u32,
    out_speeds: *mut f64,
    out_fired: *mut u32,
    fired_cap: u32,
) -> i32 {
    auto_tick_guarded(
        "tempo_auto_tick",
        ptr,
        x_m,
        y_m,
        heading_rad,
        now_s,
        until,
        when_bits,
        aim_when_bits,
        aim_supplied,
        aim_supplied_len,
        out_speeds,
        out_fired,
        fired_cap,
    )
}

/// the sequencer tick's unwind envelope. A panic inside the
/// sequencer becomes the -1 contract (zeroed speeds, the panic text in the
/// error slot) and latches the handle so later ticks fail the same way.
#[allow(clippy::too_many_arguments)]
unsafe fn auto_tick_guarded(
    entry: &'static str,
    ptr: *mut c_void,
    x_m: f64,
    y_m: f64,
    heading_rad: f64,
    now_s: f64,
    until: u8,
    when_bits: u64,
    aim_when_bits: u64,
    aim_supplied: *const f64,
    aim_supplied_len: u32,
    out_speeds: *mut f64,
    out_fired: *mut u32,
    fired_cap: u32,
) -> i32 {
    let result = catch_unwind(AssertUnwindSafe(|| {
        auto_tick_impl(
            ptr,
            x_m,
            y_m,
            heading_rad,
            now_s,
            until,
            when_bits,
            aim_when_bits,
            aim_supplied,
            aim_supplied_len,
            out_speeds,
            out_fired,
            fired_cap,
        )
    }));
    match result {
        Ok(rc) => rc,
        Err(payload) => {
            // the unwind released every borrow of the runtime; only the
            // latch is written here, never the sequencer state it tore.
            if !ptr.is_null() {
                (*(ptr as *mut AutoHandle)).runtime.poison();
            }
            zero_auto_speeds(out_speeds);
            set_last_error(format!(
                "panic in {entry}: {}",
                panic_payload_text(payload.as_ref())
            ));
            -1
        }
    }
}

#[allow(clippy::too_many_arguments)]
unsafe fn auto_tick_impl(
    ptr: *mut c_void,
    x_m: f64,
    y_m: f64,
    heading_rad: f64,
    now_s: f64,
    until: u8,
    when_bits: u64,
    aim_when_bits: u64,
    aim_supplied: *const f64,
    aim_supplied_len: u32,
    out_speeds: *mut f64,
    out_fired: *mut u32,
    fired_cap: u32,
) -> i32 {
    clear_last_error();
    if ptr.is_null() {
        zero_auto_speeds(out_speeds);
        set_last_error("auto handle is null");
        return -1;
    }
    if out_speeds.is_null() {
        set_last_error("out_speeds is null");
        return -1;
    }
    let handle = &mut *(ptr as *mut AutoHandle);
    handle.tick_position = [x_m, y_m];
    if handle.runtime.is_poisoned() {
        zero_auto_speeds(out_speeds);
        set_last_error(poisoned_reason(&handle.runtime));
        return -1;
    }
    let runtime = &mut handle.runtime;
    // a non-finite clock is rejected before sequencer mutations, including
    // transitions and trigger latches. A skipped clock sample is recoverable,
    // so return 0, not -1. A tick without a pose goes to the sequencer, which
    // runs the route's timers on it and holds the legs.
    if !now_s.is_finite() {
        runtime.angular_safety_stop(now_s);
        let tick = if runtime.phase() == crate::auto_runtime::AutoPhase::NotStarted {
            "first auto tick"
        } else {
            "auto tick"
        };
        set_last_error(format!(
            "{tick} needs a finite time (got pose ({x_m}, {y_m}, {heading_rad}), now_s {now_s})"
        ));
        zero_auto_speeds(out_speeds);
        return 0;
    }
    #[cfg(debug_assertions)]
    if std::mem::take(&mut handle.test_panic_once) {
        panic!("injected auto runtime tick panic");
    }
    let inputs = &mut handle.inputs;
    inputs.until = until != 0;
    inputs.when_bits = when_bits;
    inputs.aim_when_bits = aim_when_bits;
    inputs.aim_supplied.clear();
    if !aim_supplied.is_null() && aim_supplied_len != 0 {
        inputs
            .aim_supplied
            .extend_from_slice(std::slice::from_raw_parts(
                aim_supplied,
                aim_supplied_len as usize,
            ));
    }
    let runtime = &mut handle.runtime;
    let cmd = match runtime.tick_with(
        Pose2d {
            x_m,
            y_m,
            theta_rad: heading_rad,
        },
        now_s,
        &handle.inputs,
    ) {
        crate::auto_runtime::AutoTick::Command(cmd) => cmd,
        crate::auto_runtime::AutoTick::NeedsFreshInputs => return -2,
    };
    if runtime.is_poisoned() {
        // a planning worker panicked: reported as a panicking tick is
        zero_auto_speeds(out_speeds);
        set_last_error(poisoned_reason(runtime));
        return -1;
    }
    let speeds = std::slice::from_raw_parts_mut(out_speeds, 3);
    speeds[0] = cmd.vx_mps;
    speeds[1] = cmd.vy_mps;
    speeds[2] = cmd.omega_rad_ps;
    let pending = runtime.pending_fired_len();
    if out_fired.is_null() || fired_cap == 0 {
        // a caller that takes no firings drops them, so a queue nobody reads
        // cannot grow.
        runtime.drain_fired_up_to(pending);
    } else {
        write_fired(runtime, out_fired, fired_cap);
    }
    pending as i32
}

/// write up to `fired_cap` queued firings, oldest first, as
/// `[segment, kind, index]` triples and take them off the queue. The rest stay
/// queued for the next tick or drain. Returns how many were written.
unsafe fn write_fired(
    runtime: &mut crate::auto_runtime::AutoRuntime,
    out_fired: *mut u32,
    fired_cap: u32,
) -> usize {
    if out_fired.is_null() || fired_cap == 0 {
        return 0;
    }
    // the slice covers only the triples written: never more than the queue
    // holds, however large `fired_cap` is.
    let written = runtime.pending_fired_len().min(fired_cap as usize);
    let out = std::slice::from_raw_parts_mut(out_fired, 3 * written);
    for (i, f) in runtime.drain_fired_up_to(written).enumerate() {
        out[3 * i] = f.segment;
        out[3 * i + 1] = match f.kind {
            crate::auto_runtime::AutoFiredKind::RunDuring => 0,
            crate::auto_runtime::AutoFiredKind::Trigger => 1,
            crate::auto_runtime::AutoFiredKind::FailCase => 2,
            crate::auto_runtime::AutoFiredKind::ArriveWith => 3,
            crate::auto_runtime::AutoFiredKind::WindowEnd => 4,
        };
        out[3 * i + 2] = f.index;
    }
    written
}

/// the current phase: 0 NOT_STARTED, 1 PRE_BLOCKING, 2 DRIVING,
/// 3 POST_BLOCKING, 4 WAITING, 5 DONE, 6 CANCELLED, 7 HANDED_OFF. Returns 6
/// on a null handle.
///
/// # Safety
/// `ptr` must be a live handle from `tempo_auto_new` or null.
#[no_mangle]
pub unsafe extern "C" fn tempo_auto_phase(ptr: *mut c_void) -> u32 {
    let result = catch_unwind(AssertUnwindSafe(|| -> u32 {
        if ptr.is_null() {
            return 6;
        }
        let runtime = &(*(ptr as *const AutoHandle)).runtime;
        match runtime.phase() {
            crate::auto_runtime::AutoPhase::NotStarted => 0,
            crate::auto_runtime::AutoPhase::PreBlocking => 1,
            crate::auto_runtime::AutoPhase::Driving => 2,
            crate::auto_runtime::AutoPhase::PostBlocking => 3,
            crate::auto_runtime::AutoPhase::Waiting => 4,
            crate::auto_runtime::AutoPhase::Done => 5,
            crate::auto_runtime::AutoPhase::Cancelled => 6,
            crate::auto_runtime::AutoPhase::HandedOff => 7,
        }
    }));
    result.unwrap_or(6)
}

/// index of the segment currently owning the runtime (the active leg).
///
/// # Safety
/// `ptr` must be a live handle from `tempo_auto_new` or null (returns 0).
#[no_mangle]
pub unsafe extern "C" fn tempo_auto_current_segment(ptr: *mut c_void) -> u32 {
    let result = catch_unwind(AssertUnwindSafe(|| -> u32 {
        if ptr.is_null() {
            return 0;
        }
        let runtime = &(*(ptr as *const AutoHandle)).runtime;
        runtime.current_segment_index() as u32
    }));
    result.unwrap_or(0)
}

/// True (1) once the route is CANCELLED, or DONE with its last command at
/// rest.
///
/// # Safety
/// `ptr` must be a live handle from `tempo_auto_new` or null (returns 1).
#[no_mangle]
pub unsafe extern "C" fn tempo_auto_is_complete(ptr: *mut c_void) -> u8 {
    let result = catch_unwind(AssertUnwindSafe(|| -> u8 {
        if ptr.is_null() {
            return 1;
        }
        let runtime = &(*(ptr as *const AutoHandle)).runtime;
        u8::from(runtime.is_complete())
    }));
    result.unwrap_or(1)
}

// BEGIN TEMPO MEASURED-MOTION ADDITIVE BOUNDARY
/// Record the robot's measured robot-relative motion (m/s, m/s, rad/s) for
/// the next tick only: a route's first command, and the first after an
/// `arriveWith` command drove, step from it, held within the leg's limits
/// (`AutoRuntime::set_measured_motion`). Returns 0, or -1 for a null handle
/// or a caught panic. A non-finite component reports nothing.
///
/// # Safety
/// `ptr` must be a live handle from `tempo_auto_new` or null.
#[no_mangle]
pub unsafe extern "C" fn tempo_auto_set_measured_motion_v1(
    ptr: *mut c_void,
    vx_mps: f64,
    vy_mps: f64,
    omega_rad_s: f64,
) -> i32 {
    clear_last_error();
    catch_unwind(AssertUnwindSafe(|| {
        if ptr.is_null() {
            set_last_error("auto handle is null");
            return -1;
        }
        (*(ptr as *mut AutoHandle))
            .runtime
            .set_measured_motion(ChassisSpeeds {
                vx_mps,
                vy_mps,
                omega_rad_ps: omega_rad_s,
            });
        0
    }))
    .unwrap_or_else(|_| {
        set_last_error("panic recording the measured motion");
        -1
    })
}
// END TEMPO MEASURED-MOTION ADDITIVE BOUNDARY

// BEGIN TEMPO MEASURED-LAG ADDITIVE BOUNDARY
/// Forget the drivetrain lag the routes of this process measured and share
/// (`MeasuredLead::forget_the_robots`). A binding calls it as it applies a
/// configuration, so the routes built after start on that configuration's
/// estimate and read the drivetrain again.
#[no_mangle]
pub extern "C" fn tempo_measured_lag_forget_v1() {
    crate::auto_runtime::MeasuredLead::forget_the_robots();
}
// END TEMPO MEASURED-LAG ADDITIVE BOUNDARY

// BEGIN TEMPO START-RESET ADDITIVE BOUNDARY
/// Tell the runtime the host has just reset odometry to
/// `tempo_auto_runtime_start_pose`, before the route's first tick, having
/// read `[before_x_m, before_y_m, before_heading_rad]` from the pose getter
/// just before the reset (in the frame `tempo_auto_tick` takes; NaN when it
/// had no pose). Until a tick's pose shows that reset, within 0.15 m and 10
/// degrees of the start or moved farther than that from the pose before it,
/// each tick is taken as one without a pose: the robot rests and no leg
/// starts, so the first plan and the legs' progress never read the pose from
/// before the reset. After 0.5 s with no such pose the route drives from the
/// poses the host reports and prints a `poseReset` warning
/// (`AutoRuntime::await_start_reset`). Returns 1 when applied, 0 when the
/// runtime has already ticked, and -1 (with the error slot set) on a null
/// or poisoned handle or a caught panic.
///
/// # Safety
/// `ptr` must be a live, exclusively accessed handle from `tempo_auto_new`, or null.
#[no_mangle]
pub unsafe extern "C" fn tempo_auto_await_start_reset_v1(
    ptr: *mut c_void,
    before_x_m: f64,
    before_y_m: f64,
    before_heading_rad: f64,
) -> i32 {
    clear_last_error();
    if ptr.is_null() {
        set_last_error("auto handle is null");
        return -1;
    }
    let handle = &mut *(ptr as *mut AutoHandle);
    if handle.runtime.is_poisoned() {
        set_last_error("auto runtime poisoned by an earlier panic; free it and build a new one");
        return -1;
    }
    let before = Pose2d {
        x_m: before_x_m,
        y_m: before_y_m,
        theta_rad: before_heading_rad,
    };
    match catch_unwind(AssertUnwindSafe(|| {
        handle.runtime.await_start_reset(before)
    })) {
        Ok(applied) => i32::from(applied),
        Err(payload) => {
            handle.runtime.poison();
            set_last_error(format!(
                "panic in tempo_auto_await_start_reset_v1: {}",
                panic_payload_text(payload.as_ref())
            ));
            -1
        }
    }
}
// END TEMPO START-RESET ADDITIVE BOUNDARY

// BEGIN TEMPO SENT-OUTPUT ADDITIVE BOUNDARY
/// Record the final robot-relative output (m/s, m/s, rad/s) of a host
/// controller or filter at the latest tick's time. The command is not
/// limited; later ticks use it as their sent history. Returns 0 on success,
/// or -1 for an invalid handle, command or timestamp, or a caught panic.
///
/// # Safety
/// `ptr` must be a live handle from `tempo_auto_new` or null.
#[no_mangle]
pub unsafe extern "C" fn tempo_auto_record_output_v1(
    ptr: *mut c_void,
    now_s: f64,
    vx_mps: f64,
    vy_mps: f64,
    omega_rad_s: f64,
) -> i32 {
    clear_last_error();
    catch_unwind(AssertUnwindSafe(|| {
        if ptr.is_null() {
            set_last_error("auto handle is null");
            return -1;
        }
        if !(*(ptr as *mut AutoHandle)).runtime.record_sent_command(
            now_s,
            ChassisSpeeds {
                vx_mps,
                vy_mps,
                omega_rad_ps: omega_rad_s,
            },
        ) {
            set_last_error("output needs a finite command at the latest route tick");
            return -1;
        }
        0
    }))
    .unwrap_or_else(|_| {
        set_last_error("panic recording the sent output");
        -1
    })
}
// END TEMPO SENT-OUTPUT ADDITIVE BOUNDARY

// BEGIN TEMPO BUILD-BRAKE ADDITIVE BOUNDARY
/// Brake measured or previously sent robot-relative motion while a route
/// runtime is being built. `motion` and `out` hold three doubles (vx, vy,
/// omega). `limits` holds five: linear acceleration, angular acceleration,
/// mecanum strafe efficiency, mecanum turn radius, differential track width.
/// Zero wheel parameters disable that model. `history` holds ten doubles,
/// two `[time, field vx, field vy, omega, heading]` records, initialized to NaN.
/// A non-finite clock or heading commands zero and clears the history.
/// Returns 0, or -1 for a null buffer or a caught panic.
///
/// # Safety
/// Buffers must be aligned, valid for their stated sizes and nonoverlapping;
/// `history` and `out` must be writable.
#[no_mangle]
pub unsafe extern "C" fn tempo_brake_output_v1(
    now_s: f64,
    heading_rad: f64,
    motion: *const f64,
    limits: *const f64,
    history: *mut f64,
    out: *mut f64,
) -> i32 {
    clear_last_error();
    catch_unwind(AssertUnwindSafe(|| {
        if motion.is_null() || limits.is_null() || history.is_null() || out.is_null() {
            set_last_error("braking needs motion, limits, history and output buffers");
            zero_auto_speeds(out);
            return -1;
        }
        let command = crate::output_limit::brake(
            now_s,
            heading_rad,
            *(motion as *const [f64; 3]),
            *(limits as *const [f64; 5]),
            &mut *(history as *mut [f64; 10]),
        );
        std::ptr::copy_nonoverlapping(command.as_ptr(), out, command.len());
        0
    }))
    .unwrap_or_else(|_| {
        zero_auto_speeds(out);
        set_last_error("panic braking while the route builds");
        -1
    })
}
// END TEMPO BUILD-BRAKE ADDITIVE BOUNDARY

/// run a host signal that moves the sequencer (blocking done, arrival,
/// failure, cancel, live gains). These can plan and transition, as a tick
/// does, so a panic latches the runtime the way a panicking tick does: the
/// unwind may have torn the state the next tick would drive from.
unsafe fn auto_signal_guarded(
    entry: &'static str,
    ptr: *mut c_void,
    signal: impl FnOnce(&mut crate::auto_runtime::AutoRuntime),
) {
    if ptr.is_null() {
        return;
    }
    let result = catch_unwind(AssertUnwindSafe(|| {
        signal(&mut (*(ptr as *mut AutoHandle)).runtime)
    }));
    if let Err(payload) = result {
        // the unwind released every borrow of the runtime; only the latch
        // is written here.
        (*(ptr as *mut AutoHandle)).runtime.poison();
        set_last_error(format!(
            "panic in {entry}: {}",
            panic_payload_text(payload.as_ref())
        ));
    }
}

/// wrapper signal that all blocking commands for the current blocking phase
/// have finished. No-op outside a blocking phase or on a null handle.
///
/// # Safety
/// `ptr` must be a live handle from `tempo_auto_new` or null.
#[no_mangle]
pub unsafe extern "C" fn tempo_auto_notify_blocking_done(ptr: *mut c_void, now_s: f64) {
    auto_signal_guarded("tempo_auto_notify_blocking_done", ptr, |runtime| {
        runtime.notify_blocking_done(now_s)
    });
}

/// wrapper signal that the robot is within tolerance of the current segment
/// target. Ignored while an interior leg of a merged group is active.
///
/// # Safety
/// `ptr` must be a live handle from `tempo_auto_new` or null.
#[no_mangle]
pub unsafe extern "C" fn tempo_auto_notify_arrived(ptr: *mut c_void, now_s: f64) {
    auto_signal_guarded("tempo_auto_notify_arrived", ptr, |runtime| {
        runtime.notify_segment_arrived_by_tolerance(now_s)
    });
}

/// wrapper signal that the current leg's `arriveWith` command ended, which
/// counts as the leg arriving: HANDED_OFF -> POST_BLOCKING. No-op in any
/// other phase or on a null handle.
///
/// # Safety
/// `ptr` must be a live handle from `tempo_auto_new` or null.
#[no_mangle]
pub unsafe extern "C" fn tempo_auto_notify_handoff_done(ptr: *mut c_void, now_s: f64) {
    auto_signal_guarded("tempo_auto_notify_handoff_done", ptr, |runtime| {
        runtime.notify_handoff_done(now_s)
    });
}

/// wrapper signal that the current leg's `arriveWith` command could not
/// start: HANDED_OFF -> DRIVING, and Tempo drives the arrival itself. No-op
/// in any other phase or on a null handle.
///
/// # Safety
/// `ptr` must be a live handle from `tempo_auto_new` or null.
#[no_mangle]
pub unsafe extern "C" fn tempo_auto_notify_handoff_refused(ptr: *mut c_void, now_s: f64) {
    auto_signal_guarded("tempo_auto_notify_handoff_refused", ptr, |runtime| {
        runtime.notify_handoff_refused(now_s)
    });
}

/// start pose for odometry, mirrored into the runtime frame when the route is
/// flipped. Written as `[x, y, heading]`.
///
/// # Safety
/// `ptr` must be a live handle from `tempo_auto_new`; `out` must be valid
/// for three f64 writes.
#[no_mangle]
pub unsafe extern "C" fn tempo_auto_runtime_start_pose(ptr: *mut c_void, out: *mut f64) -> u8 {
    let result = catch_unwind(AssertUnwindSafe(|| -> u8 {
        if ptr.is_null() || out.is_null() {
            return 0;
        }
        let runtime = &(*(ptr as *const AutoHandle)).runtime;
        let pose = runtime.runtime_start_pose();
        let slice = std::slice::from_raw_parts_mut(out, 3);
        slice[0] = pose.x_m;
        slice[1] = pose.y_m;
        slice[2] = pose.theta_rad;
        1
    }));
    result.unwrap_or(0)
}

/// True (1) while the active segment is commanded to move but not
/// progressing (the stall watchdog).
///
/// # Safety
/// `ptr` must be a live handle from `tempo_auto_new` or null.
#[no_mangle]
pub unsafe extern "C" fn tempo_auto_wedged(ptr: *mut c_void) -> u8 {
    let result = catch_unwind(AssertUnwindSafe(|| -> u8 {
        if ptr.is_null() {
            return 0;
        }
        let runtime = &(*(ptr as *const AutoHandle)).runtime;
        u8::from(runtime.wedged())
    }));
    result.unwrap_or(0)
}

/// the time-indexed reference pose the active follower is tracking, written
/// as `[x, y, heading]`. Returns 0 (nothing written) when not driving.
///
/// # Safety
/// `ptr` must be a live handle from `tempo_auto_new`; `out` must be valid
/// for three f64 writes.
#[no_mangle]
pub unsafe extern "C" fn tempo_auto_expected_pose(
    ptr: *mut c_void,
    now_s: f64,
    out: *mut f64,
) -> u8 {
    let result = catch_unwind(AssertUnwindSafe(|| -> u8 {
        if ptr.is_null() || out.is_null() {
            return 0;
        }
        let runtime = &(*(ptr as *const AutoHandle)).runtime;
        match runtime.expected_pose(now_s) {
            Some(pose) => {
                let slice = std::slice::from_raw_parts_mut(out, 3);
                slice[0] = pose.x_m;
                slice[1] = pose.y_m;
                slice[2] = pose.theta_rad;
                1
            }
            None => 0,
        }
    }));
    result.unwrap_or(0)
}

/// up to `max_count` evenly spaced `[x, y, heading]` triples along the
/// active planned trajectory. Returns the number of poses written, at most
/// `min(max_count, POSE_SAMPLE_CAP)`.
///
/// # Safety
/// `ptr` must be a live handle from `tempo_auto_new`; `out` must be valid
/// for `3 * min(max_count, POSE_SAMPLE_CAP)` f64 writes.
#[no_mangle]
pub unsafe extern "C" fn tempo_auto_planned_poses(
    ptr: *mut c_void,
    max_count: u32,
    out: *mut f64,
) -> u32 {
    let result = catch_unwind(AssertUnwindSafe(|| -> u32 {
        if ptr.is_null() || out.is_null() || max_count == 0 {
            return 0;
        }
        let runtime = &(*(ptr as *const AutoHandle)).runtime;
        let max = max_count.min(POSE_SAMPLE_CAP) as usize;
        let mut i = 0;
        runtime.planned_poses_prefix(max, max, |pose| {
            // the sampler emits at most max poses; the caller owns that prefix.
            *out.add(3 * i) = pose.x_m;
            *out.add(3 * i + 1) = pose.y_m;
            *out.add(3 * i + 2) = pose.theta_rad;
            i += 1;
        }) as u32
    }));
    result.unwrap_or(0)
}

/// route progress: writes `[leg, of, elapsed_s]` (leg and count as f64s;
/// `elapsed_s` is NaN before the first tick).
///
/// # Safety
/// `ptr` must be a live handle from `tempo_auto_new`; `out` must be valid
/// for three f64 writes.
#[no_mangle]
pub unsafe extern "C" fn tempo_auto_progress(ptr: *mut c_void, now_s: f64, out: *mut f64) -> u8 {
    let result = catch_unwind(AssertUnwindSafe(|| -> u8 {
        if ptr.is_null() || out.is_null() {
            return 0;
        }
        let runtime = &(*(ptr as *const AutoHandle)).runtime;
        let slice = std::slice::from_raw_parts_mut(out, 3);
        slice[0] = runtime.current_segment_index() as f64;
        slice[1] = runtime.segment_count() as f64;
        slice[2] = runtime.elapsed_s(now_s);
        1
    }));
    result.unwrap_or(0)
}

/// runtime-frame target of the current segment (the arrival-check target),
/// written as `[x, y]`. Returns 0 when the route has no current segment.
///
/// # Safety
/// `ptr` must be a live handle from `tempo_auto_new`; `out` must be valid
/// for two f64 writes.
#[no_mangle]
pub unsafe extern "C" fn tempo_auto_current_target(ptr: *mut c_void, out: *mut f64) -> u8 {
    let result = catch_unwind(AssertUnwindSafe(|| -> u8 {
        if ptr.is_null() || out.is_null() {
            return 0;
        }
        let runtime = &(*(ptr as *const AutoHandle)).runtime;
        match runtime.current_segment_target() {
            Some(target) => {
                let slice = std::slice::from_raw_parts_mut(out, 2);
                slice[0] = target.x_m;
                slice[1] = target.y_m;
                1
            }
            None => 0,
        }
    }));
    result.unwrap_or(0)
}

/// Replanning observability across the whole route: how many replans
/// installed a new trajectory, when the last one landed (NaN when none has),
/// and whether any attempt failed outright (latched). Null-safe.
///
/// # Safety
/// `ptr` must be a live handle from `tempo_auto_new` or null; the out
/// pointers must be valid for writes or null (skipped individually).
#[no_mangle]
pub unsafe extern "C" fn tempo_auto_replan_stats(
    ptr: *mut c_void,
    out_completed: *mut u32,
    out_last_replan_s: *mut f64,
    out_failed: *mut bool,
) {
    let result = catch_unwind(AssertUnwindSafe(|| {
        let (completed, last_s, failed) = if ptr.is_null() {
            (0u32, f64::NAN, false)
        } else {
            let runtime = &(*(ptr as *const AutoHandle)).runtime;
            runtime.replan_stats()
        };
        if !out_completed.is_null() {
            *out_completed = completed;
        }
        if !out_last_replan_s.is_null() {
            *out_last_replan_s = last_s;
        }
        if !out_failed.is_null() {
            *out_failed = failed;
        }
    }));
    let _ = result;
}

/// legs the sequencer dropped because no route to their target existed, in
/// drive order. Writes up to `cap` indices into `out`. The return value is
/// the total number of skipped legs, including entries omitted from the
/// buffer when the total exceeds `cap`. Null-safe; `out` may be null to ask
/// for the count alone.
///
/// Skipped-leg counts complement `tempo_auto_replan_stats`, which reports
/// failures during driving. A route with no plannable legs reports DONE,
/// as a route that drove every leg does; the skipped count distinguishes them.
///
/// # Safety
/// `ptr` must be a live handle from `tempo_auto_new` or null; `out` must be
/// valid for `cap` `u32` writes or null.
#[no_mangle]
pub unsafe extern "C" fn tempo_auto_skipped_segments(
    ptr: *mut c_void,
    out: *mut u32,
    cap: i32,
) -> i32 {
    let result = catch_unwind(AssertUnwindSafe(|| -> i32 {
        if ptr.is_null() {
            return 0;
        }
        let runtime = &(*(ptr as *const AutoHandle)).runtime;
        let skipped = runtime.skipped_segments();
        if !out.is_null() && cap > 0 {
            let n = skipped.len().min(cap as usize);
            std::ptr::copy_nonoverlapping(skipped.as_ptr(), out, n);
        }
        skipped.len() as i32
    }));
    result.unwrap_or(0)
}

/// legs that drove but whose trajectory clock expired with the robot still
/// outside the leg's arrival tolerance, in drive order. Same buffer contract
/// as `tempo_auto_skipped_segments`: writes up to `cap` indices into `out` and
/// returns the total, `out` may be null to ask for the count alone.
///
/// A leg can complete when its trajectory clock expires while the robot is
/// outside the arrival tolerance; `arriveWithin(...)` can end it sooner.
/// This count distinguishes completion from arrival. Author-declared early
/// ends (`until`, `giveUpAfter`) are excluded because they have their own signal.
///
/// # Safety
/// `ptr` must be a live handle from `tempo_auto_new` or null; `out` must be
/// valid for `cap` `u32` writes or null.
#[no_mangle]
pub unsafe extern "C" fn tempo_auto_missed_segments(
    ptr: *mut c_void,
    out: *mut u32,
    cap: i32,
) -> i32 {
    let result = catch_unwind(AssertUnwindSafe(|| -> i32 {
        if ptr.is_null() {
            return 0;
        }
        let runtime = &(*(ptr as *const AutoHandle)).runtime;
        let missed = runtime.missed_segments();
        if !out.is_null() && cap > 0 {
            let n = missed.len().min(cap as usize);
            std::ptr::copy_nonoverlapping(missed.as_ptr(), out, n);
        }
        missed.len() as i32
    }));
    result.unwrap_or(0)
}

// BEGIN TEMPO FAILED-LEGS ADDITIVE BOUNDARY
/// The legs that failed, in drive order, with the same contract as
/// `tempo_auto_missed_segments`: up to `cap` indices into `out`, returning
/// the total; `out` may be null to ask for the count alone. A leg fails when
/// it gives up on its time, stalls, owes a required crossing or has no route;
/// it then skips its `runAfter` hooks. A leg that ended outside its arrival
/// tolerance is missed but has not failed.
///
/// # Safety
/// `ptr` must be a live handle from `tempo_auto_new` or null; `out` must be
/// valid for `cap` `u32` writes or null.
#[no_mangle]
pub unsafe extern "C" fn tempo_auto_failed_segments_v1(
    ptr: *mut c_void,
    out: *mut u32,
    cap: i32,
) -> i32 {
    let result = catch_unwind(AssertUnwindSafe(|| -> i32 {
        if ptr.is_null() {
            return 0;
        }
        let runtime = &(*(ptr as *const AutoHandle)).runtime;
        let failed = runtime.failed_segments();
        if !out.is_null() && cap > 0 {
            let n = failed.len().min(cap as usize);
            std::ptr::copy_nonoverlapping(failed.as_ptr(), out, n);
        }
        failed.len() as i32
    }));
    result.unwrap_or(0)
}
// END TEMPO FAILED-LEGS ADDITIVE BOUNDARY

// BEGIN TEMPO ROUTE-FLOW ADDITIVE BOUNDARY

/// Run `body` on the live runtime behind `ptr`, as `name`: -1 with the
/// error slot set on a null handle, a poisoned runtime or a panic, which
/// poisons it.
unsafe fn auto_flow_call(
    name: &str,
    ptr: *mut c_void,
    body: impl FnOnce(&mut crate::auto_runtime::AutoRuntime) -> Result<i32, String>,
) -> i32 {
    clear_last_error();
    if ptr.is_null() {
        set_last_error("auto handle is null");
        return -1;
    }
    let handle = &mut *(ptr as *mut AutoHandle);
    if handle.runtime.is_poisoned() {
        set_last_error("auto runtime poisoned by an earlier panic; free it and build a new one");
        return -1;
    }
    match catch_unwind(AssertUnwindSafe(|| body(&mut handle.runtime))) {
        Ok(Ok(value)) => value,
        Ok(Err(message)) => {
            set_last_error(message);
            -1
        }
        Err(payload) => {
            handle.runtime.poison();
            set_last_error(format!(
                "panic in {name}: {}",
                panic_payload_text(payload.as_ref())
            ));
            -1
        }
    }
}

/// Have a Setlist route end moving into the drive after it
/// (`AutoRuntime::flow_into`). `request` is `length` bytes of UTF-8 JSON:
/// `fraction`, the through fraction of the arrival in force at the route's
/// last waypoint; `next`, the next route's route JSON; and `connector`, the
/// `constraints`, `freeHeading`, `differential` and `trackM` a drive to the
/// next route's start plans under, as the `connector` authoring query takes
/// them. Optional: `compareHeading`, whether the join compares headings as
/// the binding decides it, and `tolerance`, the join's translation (m) and
/// rotation (rad) tolerance; absent, the core reads them from the two
/// routes. Only before the auto starts. Returns 1 where the route now ends
/// moving, 0 where it ends at rest, and -1 with the error slot set on a null
/// handle or request, a request that is not that JSON, a next route the core
/// cannot read, a poisoned runtime or a panic.
///
/// # Safety
/// `ptr` must be a live, exclusively accessed handle from `tempo_auto_new`,
/// or null; `request` must point to `length` readable bytes, or be null.
#[no_mangle]
pub unsafe extern "C" fn tempo_auto_flow_into_v1(
    ptr: *mut c_void,
    request: *const u8,
    length: u32,
) -> i32 {
    auto_flow_call("tempo_auto_flow_into_v1", ptr, |runtime| {
        if request.is_null() {
            return Err("flow request is null".into());
        }
        let bytes = std::slice::from_raw_parts(request, length as usize);
        let text = std::str::from_utf8(bytes).map_err(|e| format!("flow request utf-8: {e}"))?;
        let value: serde_json::Value =
            serde_json::from_str(text).map_err(|e| format!("flow request: {e}"))?;
        let fraction = value["fraction"]
            .as_f64()
            .ok_or("flow request names no fraction")?;
        if !value["next"].is_object() {
            return Err("flow request names no next route".into());
        }
        let tolerances = match value["tolerance"].as_array().map(|t| t.as_slice()) {
            Some([translation, rotation]) => match (translation.as_f64(), rotation.as_f64()) {
                (Some(t), Some(r)) => Some((t, r)),
                _ => return Err("flow request tolerance is not two numbers".into()),
            },
            Some(_) => return Err("flow request tolerance is not two numbers".into()),
            None => None,
        };
        let target = crate::auto_runtime::FlowTarget {
            fraction,
            next: value["next"].clone(),
            connector: value["connector"].clone(),
            compare_heading: value["compareHeading"].as_bool(),
            tolerances,
        };
        Ok(i32::from(runtime.flow_into(&target)?))
    })
}

/// Have a route's first leg start from the robot moving at the field-frame
/// velocity (`vx_mps`, `vy_mps`) and turning at `omega_rad_s`, the motion
/// the route before it left (`AutoRuntime::flow_in`), in the runtime frame.
/// Only before the auto starts. Returns 1 where the route flows in, 0 where
/// it starts at rest, and -1 with the error slot set on a null handle, a
/// poisoned runtime or a panic.
///
/// # Safety
/// `ptr` must be a live, exclusively accessed handle from `tempo_auto_new`, or null.
#[no_mangle]
pub unsafe extern "C" fn tempo_auto_flow_in_v1(
    ptr: *mut c_void,
    vx_mps: f64,
    vy_mps: f64,
    omega_rad_s: f64,
) -> i32 {
    auto_flow_call("tempo_auto_flow_in_v1", ptr, |runtime| {
        Ok(i32::from(runtime.flow_in(
            crate::spline::Vector2d::new(vx_mps, vy_mps),
            omega_rad_s,
        )))
    })
}

/// Plan a route's first leg ahead from where the route before it plans to
/// hand the robot over (`AutoRuntime::expect_entry`): `state` holds six
/// doubles, x, y (m), heading (rad), field-frame vx, vy (m/s) and turn rate
/// (rad/s), in the runtime frame, as `tempo_auto_planned_exit_v1` writes
/// them. Returns 1 once the plan is asked for, 0 where it is not (the auto
/// has started, a worker still negotiates the route's junctions, or a value
/// is not finite), and -1 with the error slot set on a null handle or
/// `state`, a poisoned runtime or a panic.
///
/// # Safety
/// `ptr` must be a live, exclusively accessed handle from `tempo_auto_new`,
/// or null; `state` must point to six readable doubles, or be null.
#[no_mangle]
pub unsafe extern "C" fn tempo_auto_expect_entry_v1(ptr: *mut c_void, state: *const f64) -> i32 {
    auto_flow_call("tempo_auto_expect_entry_v1", ptr, |runtime| {
        if state.is_null() {
            return Err("entry state is null".into());
        }
        let v = std::slice::from_raw_parts(state, 6);
        Ok(i32::from(runtime.expect_entry(
            Pose2d {
                x_m: v[0],
                y_m: v[1],
                theta_rad: v[2],
            },
            crate::spline::Vector2d::new(v[3], v[4]),
            v[5],
        )))
    })
}

/// Where a flowing route's last plan hands the robot over
/// (`AutoRuntime::planned_exit`): writes x, y (m), heading (rad),
/// field-frame vx, vy (m/s) and turn rate (rad/s), in the runtime frame,
/// then the last leg's moving handover distance (m) and 1 where the route
/// flows into the next route itself or 0 where into a drive to its start, to
/// `out[0..8]` and returns 1; returns 0 and writes nothing while there is no
/// such plan, and -1 with the error slot set on a null handle or `out`, a
/// poisoned runtime or a panic.
///
/// # Safety
/// `ptr` must be a live handle from `tempo_auto_new`, or null; `out` must
/// point to eight writable doubles, or be null.
#[no_mangle]
pub unsafe extern "C" fn tempo_auto_planned_exit_v1(ptr: *mut c_void, out: *mut f64) -> i32 {
    auto_flow_call("tempo_auto_planned_exit_v1", ptr, |runtime| {
        if out.is_null() {
            return Err("exit buffer is null".into());
        }
        let Some(exit) = runtime.planned_exit() else {
            return Ok(0);
        };
        let values = [
            exit.pose.x_m,
            exit.pose.y_m,
            exit.pose.theta_rad,
            exit.velocity.dx_m,
            exit.velocity.dy_m,
            exit.omega,
            exit.reach_m,
            if exit.joins { 1.0 } else { 0.0 },
        ];
        std::ptr::copy_nonoverlapping(values.as_ptr(), out, values.len());
        Ok(1)
    })
}

/// What a route that ended moving into the next drive left
/// (`AutoRuntime::flowed_out`): writes its last command's field-frame vx,
/// vy (m/s) and turn rate (rad/s), in the runtime frame, the last leg's
/// moving handover distance (m), and 1 where it flowed into the next route
/// itself or 0 where into a drive to its start, to `out[0..5]` and returns
/// 1; returns 0 and
/// writes nothing for a route that is still running or ended at rest, and
/// -1 with the error slot set on a null handle or `out`, a poisoned runtime
/// or a panic.
///
/// # Safety
/// `ptr` must be a live handle from `tempo_auto_new`, or null; `out` must
/// point to five writable doubles, or be null.
#[no_mangle]
pub unsafe extern "C" fn tempo_auto_flowed_out_v1(ptr: *mut c_void, out: *mut f64) -> i32 {
    auto_flow_call("tempo_auto_flowed_out_v1", ptr, |runtime| {
        if out.is_null() {
            return Err("flow buffer is null".into());
        }
        let Some(left) = runtime.flowed_out() else {
            return Ok(0);
        };
        let values = [
            left.velocity.dx_m,
            left.velocity.dy_m,
            left.omega,
            left.reach_m,
            if left.joins { 1.0 } else { 0.0 },
        ];
        std::ptr::copy_nonoverlapping(values.as_ptr(), out, values.len());
        Ok(1)
    })
}
// END TEMPO ROUTE-FLOW ADDITIVE BOUNDARY

/// seconds since the current DRIVING phase began; NaN when not driving or
/// on a null handle.
///
/// # Safety
/// `ptr` must be a live handle from `tempo_auto_new` or null.
#[no_mangle]
pub unsafe extern "C" fn tempo_auto_segment_elapsed(ptr: *mut c_void, now_s: f64) -> f64 {
    let result = catch_unwind(AssertUnwindSafe(|| -> f64 {
        if ptr.is_null() {
            return f64::NAN;
        }
        let runtime = &(*(ptr as *const AutoHandle)).runtime;
        runtime.segment_elapsed_s(now_s)
    }));
    result.unwrap_or(f64::NAN)
}

/// wrapper signal that the current segment hit its fail case without
/// arriving (the wrapper has already scheduled the fallback). Unconditional
/// DRIVING -> POST transition. Null-safe.
///
/// # Safety
/// `ptr` must be a live handle from `tempo_auto_new` or null.
#[no_mangle]
pub unsafe extern "C" fn tempo_auto_notify_failed(ptr: *mut c_void, now_s: f64) {
    auto_signal_guarded("tempo_auto_notify_failed", ptr, |runtime| {
        runtime.notify_segment_failed(now_s)
    });
}

/// the pre-generated look-ahead: every cached upcoming planning unit's
/// polyline (`count_per_unit` samples each), concatenated in drive order as
/// `[x, y, heading]` triples, truncated at `max_total` poses. Returns the
/// number of poses written.
///
/// # Safety
/// `ptr` must be a live handle from `tempo_auto_new`; `out` must be valid
/// for `3 * max_total` f64 writes. `count_per_unit` is capped at
/// `POSE_SAMPLE_CAP`.
#[no_mangle]
pub unsafe extern "C" fn tempo_auto_planned_poses_ahead(
    ptr: *mut c_void,
    count_per_unit: u32,
    out: *mut f64,
    max_total: u32,
) -> u32 {
    let result = catch_unwind(AssertUnwindSafe(|| -> u32 {
        if ptr.is_null() || out.is_null() || max_total == 0 {
            return 0;
        }
        let runtime = &(*(ptr as *const AutoHandle)).runtime;
        let per_unit = count_per_unit.min(POSE_SAMPLE_CAP) as usize;
        let mut i = 0;
        runtime.planned_poses_ahead_prefix(per_unit, max_total as usize, |pose| {
            // only the emitted prefix is borrowed; unused capacity is untouched.
            *out.add(3 * i) = pose.x_m;
            *out.add(3 * i + 1) = pose.y_m;
            *out.add(3 * i + 2) = pose.theta_rad;
            i += 1;
        }) as u32
    }));
    result.unwrap_or(0)
}

/// planned reference state at `now_s` for a wrapper-side custom controller or output filter.
/// Written to `out` as `[x, y, heading, vx, vy]` (field frame). Returns 1 on
/// success, 0 when no plan is active.
///
/// # Safety
/// `ptr` must be a live handle from `tempo_auto_new`; `out` must be valid
/// for five f64 writes.
#[no_mangle]
pub unsafe extern "C" fn tempo_auto_target_state(
    ptr: *mut c_void,
    now_s: f64,
    out: *mut f64,
) -> u8 {
    let result = catch_unwind(AssertUnwindSafe(|| -> u8 {
        if ptr.is_null() || out.is_null() {
            return 0;
        }
        let runtime = &(*(ptr as *const AutoHandle)).runtime;
        match runtime.current_target_state(now_s) {
            Some(s) => {
                let slice = std::slice::from_raw_parts_mut(out, 5);
                slice[0] = s.position.x_m;
                slice[1] = s.position.y_m;
                slice[2] = s.target_heading_rad;
                slice[3] = s.velocity.dx_m;
                slice[4] = s.velocity.dy_m;
                1
            }
            None => 0,
        }
    }));
    result.unwrap_or(0)
}

/// Drain fired-hook references accumulated outside a tick. Notifications
/// also fire runDuring / fail-case references (blocking-done
/// enters DRIVING, arrival/failure flush a merged group), and the wrapper
/// drains once per loop after its notifies. Writes up to `fired_cap`
/// `[segment, kind, index]` triples (same encoding as `tempo_auto_tick`);
/// returns the count written. Firings beyond `fired_cap` stay queued: a
/// return equal to `fired_cap` may mean more are waiting. A runtime a panic
/// poisoned drains nothing.
///
/// # Safety
/// `ptr` must be a live handle from `tempo_auto_new`; `out_fired` must be
/// valid for `3 * fired_cap` u32 writes.
#[no_mangle]
pub unsafe extern "C" fn tempo_auto_drain_fired(
    ptr: *mut c_void,
    out_fired: *mut u32,
    fired_cap: u32,
) -> i32 {
    let result = catch_unwind(AssertUnwindSafe(|| -> i32 {
        if ptr.is_null() {
            return 0;
        }
        let runtime = &mut (*(ptr as *mut AutoHandle)).runtime;
        // a panic poisoned this runtime partway through a tick or signal, so
        // its queue may hold firings from torn state. A poisoned tick returns
        // -1 and writes no firings, and the drain hands over none either.
        if runtime.is_poisoned() {
            return 0;
        }
        write_fired(runtime, out_fired, fired_cap) as i32
    }));
    result.unwrap_or(0)
}

/// replace the follower PID gains LIVE (the wrappers' dashboard-tunable
/// `applyGains`): the running leg immediately, every later leg as its plan
/// installs, winning over per-segment gains. Null-safe. A non-finite gain
/// is rejected as a whole: the error slot is set and the live gains are
/// left untouched.
///
/// # Safety
/// `ptr` must be a live handle from `tempo_auto_new` or null.
#[no_mangle]
pub unsafe extern "C" fn tempo_auto_apply_gains(
    ptr: *mut c_void,
    kp_xy: f64,
    ki_xy: f64,
    kd_xy: f64,
    kp_theta: f64,
    ki_theta: f64,
    kd_theta: f64,
) {
    clear_last_error();
    let gains = CFollowerGains {
        kp_xy,
        ki_xy,
        kd_xy,
        kp_theta,
        ki_theta,
        kd_theta,
    };
    if let Err(message) = check_c_gains_finite(&gains) {
        if !ptr.is_null() {
            set_last_error(format!("tempo_auto_apply_gains: {message}"));
        }
        return;
    }
    auto_signal_guarded("tempo_auto_apply_gains", ptr, |runtime| {
        runtime.apply_gains(FollowerGains::from(gains))
    });
}

/// stop the route; later ticks return zero speeds. Null-safe.
///
/// # Safety
/// `ptr` must be a live handle from `tempo_auto_new` or null.
#[no_mangle]
pub unsafe extern "C" fn tempo_auto_cancel(ptr: *mut c_void) {
    auto_signal_guarded("tempo_auto_cancel", ptr, |runtime| runtime.cancel());
}

/// release a sequencer created by `tempo_auto_new`. Null-safe.
///
/// # Safety
/// `ptr` must be a handle from `tempo_auto_new` or null, and must not be
/// used after this call.
#[no_mangle]
pub unsafe extern "C" fn tempo_auto_free(ptr: *mut c_void) {
    let result = catch_unwind(AssertUnwindSafe(|| {
        if !ptr.is_null() {
            drop(Box::from_raw(ptr as *mut AutoHandle));
        }
    }));
    let _ = result;
}

/// like `tempo_replanner_new_via`, but each via also carries a speed cap (m/s)
/// the profile must not exceed AT that waypoint - the author's flow-through
/// fraction (`Arrival.through(f)`, i.e. `f * min(maxV of the two legs)`). A
/// non-finite cap means "no cap there", which is what a fraction of 1.0 means.
/// `caps_ptr` may be null for "no caps at all", making this exactly
/// `tempo_replanner_new_via`.
///
/// caps enter the route configuration before its single planning pass, except
/// learning preserves its uncapped-then-capped follower registration order.
/// the exported signature and null-cap behavior match the uncapped constructor.
///
/// # Safety
/// `config_ptr` and `vias_ptr` as in `tempo_replanner_new_via`; `caps_ptr`, when
/// non-null, must be valid for `via_count` `f64`s.
#[no_mangle]
pub unsafe extern "C" fn tempo_replanner_new_via_capped(
    config_ptr: *const CReplannerConfig,
    vias_ptr: *const CPoint2d,
    caps_ptr: *const f64,
    via_count: u32,
) -> *mut c_void {
    replanner_new_with_caps_impl(config_ptr, vias_ptr, caps_ptr, via_count)
}

#[cfg(debug_assertions)]
thread_local! {
    static VIA_CAPPED_TEST_PANIC_ONCE: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
}

/// arm one injected panic inside the next `tempo_replanner_new_via_capped`
/// cap installation. Debug builds only.
#[doc(hidden)]
pub fn replanner_via_capped_test_inject_panic_once() {
    #[cfg(debug_assertions)]
    VIA_CAPPED_TEST_PANIC_ONCE.with(|armed| armed.set(true));
}

/// True when every crossing this leg authored has actually been driven through.
///
/// the host sequencers need it for the same reason the core one does: an
/// authored `.cross(id)` is an obligation attached to the leg, and a leg does
/// not end until its obligations are done. Returns
/// `true` for a leg that authored no crossing, and for a null handle - the
/// caller's "nothing outstanding" answer.
///
/// # Safety
///
/// `ptr` must be a valid Replanner handle from `tempo_replanner_new`.
#[no_mangle]
pub unsafe extern "C" fn tempo_replanner_crossings_traversed(ptr: *mut c_void) -> bool {
    let result = catch_unwind(AssertUnwindSafe(|| {
        if ptr.is_null() {
            return true;
        }
        let replanner = &*(ptr as *const Replanner);
        replanner.crossings_traversed()
    }));
    result.unwrap_or(true)
}

/// the current segment's end heading in the runtime frame, written to
/// `out`: the heading a tolerance arrival checks. Returns 0 for a
/// face-travel leg, when no segment is current, and on a null handle.
///
/// # Safety
/// `ptr` must be a live handle from `tempo_auto_new` or null; `out` must be
/// valid for one f64 write.
#[no_mangle]
pub unsafe extern "C" fn tempo_auto_current_target_heading(ptr: *mut c_void, out: *mut f64) -> u8 {
    let result = catch_unwind(AssertUnwindSafe(|| -> u8 {
        if ptr.is_null() || out.is_null() {
            return 0;
        }
        let runtime = &(*(ptr as *const AutoHandle)).runtime;
        match runtime.current_target_heading_rad() {
            Some(heading) => {
                *out = heading;
                1
            }
            None => 0,
        }
    }));
    result.unwrap_or(0)
}

/// the console lines for the route's `passed` triggers the leg's arrival may
/// fire rather than the robot reaching the element (see
/// `AutoRuntime::passed_on_arrival_lines`): UTF-8, one line per trigger,
/// separated by `\n`, without a terminator. Writes at most `cap` bytes into
/// `out` and returns the text's full length, so a caller whose buffer was too
/// small can call again with a larger one; 0 when there are none, -1 on a
/// null handle. The host prints each line when it builds the runtime, so
/// every binding prints the same text.
///
/// # Safety
/// `ptr` must be a live handle from `tempo_auto_new` or null; `out` must be
/// valid for `cap` byte writes, or null with `cap` 0.
#[no_mangle]
pub unsafe extern "C" fn tempo_auto_passed_on_arrival_lines(
    ptr: *mut c_void,
    out: *mut u8,
    cap: u32,
) -> i32 {
    let result = catch_unwind(AssertUnwindSafe(|| -> i32 {
        if ptr.is_null() {
            return -1;
        }
        let runtime = &(*(ptr as *const AutoHandle)).runtime;
        let text = runtime.passed_on_arrival_lines().join("\n");
        let bytes = text.as_bytes();
        if !out.is_null() && cap > 0 {
            let written = bytes.len().min(cap as usize);
            std::slice::from_raw_parts_mut(out, written).copy_from_slice(&bytes[..written]);
        }
        i32::try_from(bytes.len()).unwrap_or(i32::MAX)
    }));
    result.unwrap_or(-1)
}

/// How many f64 slots a full auto status holds (`tempo_auto_status`).
pub const TEMPO_AUTO_STATUS_LEN: u32 = 27;

/// the runtime's status at `now_s` in up to `cap` f64 slots of `out`, every
/// slot the value the matching single query returns at the same moment:
///
/// - 0: phase code (`tempo_auto_phase`)
/// - 1: current segment (`tempo_auto_current_segment`)
/// - 2, 3, 4: replans completed, when the last landed (NaN for none), and
///   whether one failed, 0 or 1 (`tempo_auto_replan_stats`)
/// - 5, 6: skipped and missed leg counts (`tempo_auto_skipped_segments`,
///   `tempo_auto_missed_segments`)
/// - 7: wedged, 0 or 1 (`tempo_auto_wedged`)
/// - 8: seconds into the DRIVING phase, NaN when not driving
///   (`tempo_auto_segment_elapsed`)
/// - 9 to 12: 1 and the expected `[x, y, heading]`, or 0 and NaN when not
///   driving (`tempo_auto_expected_pose`)
/// - 13 to 15: 1 and the current target `[x, y]`, or 0 and NaN
///   (`tempo_auto_current_target`)
/// - 16, 17: 1 and the current target heading, or 0 and NaN
///   (`tempo_auto_current_target_heading`)
/// - 18, 19: the path key, the serial and control revision of the plan
///   `tempo_auto_planned_poses` samples, `(0, 0)` for none. While it stands
///   that polyline stands.
/// - 20, 21: the high and low 32 bits of the look-ahead key: while it stands
///   the `tempo_auto_planned_poses_ahead` polyline stands.
/// - 22: holding at rest for a plan, 0 or 1
/// - 23: seconds on the auto clock, NaN before it starts
/// - 24: correctly rounded distance from the last tick's XY to the current
///   target, NaN before a tick or without a target
/// - 25, 26: the last tick's input XY, including non-finite inputs; NaN before
///   a tick. A host checking another pose must compute its distance separately.
///
/// Returns `TEMPO_AUTO_STATUS_LEN`, or -1 with the error slot set on a null
/// handle, a null `out` with a nonzero `cap`, or a panic. A read changes no
/// sequencer state, so a panic here leaves the handle usable.
///
/// # Safety
/// `ptr` must be a live handle from `tempo_auto_new` or null; `out` must be
/// valid for `cap` f64 writes, or null with `cap` 0.
#[no_mangle]
pub unsafe extern "C" fn tempo_auto_status(
    ptr: *mut c_void,
    now_s: f64,
    out: *mut f64,
    cap: u32,
) -> i32 {
    let result = catch_unwind(AssertUnwindSafe(|| -> i32 {
        if ptr.is_null() {
            set_last_error("auto handle is null");
            return -1;
        }
        if out.is_null() && cap > 0 {
            set_last_error("out is null with a nonzero cap");
            return -1;
        }
        write_handle_status(ptr, now_s, out, cap);
        TEMPO_AUTO_STATUS_LEN as i32
    }));
    result.unwrap_or_else(|payload| {
        set_last_error(format!(
            "panic in tempo_auto_status: {}",
            panic_payload_text(payload.as_ref())
        ));
        -1
    })
}

/// `tempo_auto_tick`, then the status at `now_s` in `out_status` as
/// `tempo_auto_status` writes it: one call for the tick and everything a host
/// reads after it. Returns what `tempo_auto_tick` returns. The status is
/// written on a return of 0 or more, and left untouched on -2 (call again
/// with fresh answers) and -1 (the handle is unusable). A panic while the
/// status is written after a tick keeps the tick's -1 contract: the speeds
/// are zeroed, the error slot names the panic, and the handle is poisoned,
/// since the host can no longer read what the tick left.
///
/// # Safety
/// As `tempo_auto_tick`; `out_status` must be valid for `status_cap` f64
/// writes, or null with `status_cap` 0.
#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub unsafe extern "C" fn tempo_auto_tick_status(
    ptr: *mut c_void,
    x_m: f64,
    y_m: f64,
    heading_rad: f64,
    now_s: f64,
    until: u8,
    when_bits: u64,
    aim_when_bits: u64,
    aim_supplied: *const f64,
    aim_supplied_len: u32,
    out_speeds: *mut f64,
    out_fired: *mut u32,
    fired_cap: u32,
    out_status: *mut f64,
    status_cap: u32,
) -> i32 {
    let rc = auto_tick_guarded(
        "tempo_auto_tick_status",
        ptr,
        x_m,
        y_m,
        heading_rad,
        now_s,
        until,
        when_bits,
        aim_when_bits,
        aim_supplied,
        aim_supplied_len,
        out_speeds,
        out_fired,
        fired_cap,
    );
    if rc >= 0 && !out_status.is_null() && status_cap > 0 {
        let wrote = catch_unwind(AssertUnwindSafe(|| {
            write_handle_status(ptr, now_s, out_status, status_cap);
        }));
        if let Err(payload) = wrote {
            (*(ptr as *mut AutoHandle)).runtime.poison();
            zero_auto_speeds(out_speeds);
            set_last_error(format!(
                "panic in tempo_auto_tick_status reading the status: {}",
                panic_payload_text(payload.as_ref())
            ));
            return -1;
        }
    }
    rc
}

/// the status of the runtime behind `ptr`, a live auto handle, as
/// `write_auto_status` writes it.
unsafe fn write_handle_status(ptr: *mut c_void, now_s: f64, out: *mut f64, cap: u32) {
    let handle = &*(ptr as *const AutoHandle);
    #[cfg(debug_assertions)]
    if handle.test_status_panic_once.replace(false) {
        panic!("injected auto runtime status panic");
    }
    write_auto_status(&handle.runtime, handle.tick_position, now_s, out, cap);
}

/// put the calling thread below any loop it serves, as the core's background
/// planning workers run: `SCHED_BATCH` at nice 19 on Linux, nothing elsewhere.
/// A thread starts with the scheduling of the thread that started it, which
/// may be a robot loop raised to real-time priority, so a binding calls this
/// first on every helper thread whose work nothing waits for. Returns 1 when
/// the thread now runs there, 0 when the OS refused part of it.
#[no_mangle]
pub extern "C" fn tempo_run_below_the_loop() -> u8 {
    catch_unwind(|| u8::from(crate::worker_pool::run_below_the_loop())).unwrap_or(0)
}

/// put the calling thread beside the loop, as the core's urgent planning
/// worker runs: `SCHED_BATCH` at nice 0 on Linux, nothing elsewhere. A binding
/// calls this first on a helper thread whose work a loop waits for, such as
/// the build of a route about to start: a thread started from a loop at
/// real-time priority would otherwise hold the loop's core for as long as it
/// works, and one at nice 19 gets about 1.5% of a core beside a busy thread at
/// nice 0. Nice 0's weight gives it a fair share beside threads at normal
/// priority, and a batch thread never preempts a running loop as it wakes. The
/// OS allows each change without a privilege; a nice value above 0 the thread
/// inherited is kept, since lowering the value needs a privilege robot code
/// lacks. Returns 1 when the thread now runs under `SCHED_BATCH` at nice 0, 0
/// otherwise.
#[no_mangle]
pub extern "C" fn tempo_run_beside_the_loop() -> u8 {
    catch_unwind(|| u8::from(crate::worker_pool::run_beside_the_loop())).unwrap_or(0)
}

/// the status slots `tempo_auto_status` documents, the first `cap` of them.
unsafe fn write_auto_status(
    runtime: &crate::auto_runtime::AutoRuntime,
    tick_position: [f64; 2],
    now_s: f64,
    out: *mut f64,
    cap: u32,
) {
    if out.is_null() || cap == 0 {
        return;
    }
    let status = runtime.status(now_s);
    let flag = |value: bool| if value { 1.0 } else { 0.0 };
    let phase = match status.phase {
        crate::auto_runtime::AutoPhase::NotStarted => 0.0,
        crate::auto_runtime::AutoPhase::PreBlocking => 1.0,
        crate::auto_runtime::AutoPhase::Driving => 2.0,
        crate::auto_runtime::AutoPhase::PostBlocking => 3.0,
        crate::auto_runtime::AutoPhase::Waiting => 4.0,
        crate::auto_runtime::AutoPhase::Done => 5.0,
        crate::auto_runtime::AutoPhase::Cancelled => 6.0,
        crate::auto_runtime::AutoPhase::HandedOff => 7.0,
    };
    let (expected_x, expected_y, expected_heading) = status
        .expected_pose
        .map_or((f64::NAN, f64::NAN, f64::NAN), |pose| {
            (pose.x_m, pose.y_m, pose.theta_rad)
        });
    let (target_x, target_y) = status
        .current_target
        .map_or((f64::NAN, f64::NAN), |target| (target.x_m, target.y_m));
    let slots: [f64; TEMPO_AUTO_STATUS_LEN as usize] = [
        phase,
        status.current_segment as u32 as f64,
        f64::from(status.replans),
        status.last_replan_s,
        flag(status.replan_failed),
        status.skipped_count as f64,
        status.missed_count as f64,
        flag(status.wedged),
        status.segment_elapsed_s,
        flag(status.expected_pose.is_some()),
        expected_x,
        expected_y,
        expected_heading,
        flag(status.current_target.is_some()),
        target_x,
        target_y,
        flag(status.current_target_heading_rad.is_some()),
        status.current_target_heading_rad.unwrap_or(f64::NAN),
        f64::from(status.path_key.0),
        f64::from(status.path_key.1),
        f64::from((status.ahead_key >> 32) as u32),
        f64::from(status.ahead_key as u32),
        flag(status.holding_for_plan),
        status.elapsed_s,
        if cap > 24 && status.current_target.is_some() {
            (tick_position[0] - target_x).hypot_p(tick_position[1] - target_y)
        } else {
            f64::NAN
        },
        tick_position[0],
        tick_position[1],
    ];
    let written = slots.len().min(cap as usize);
    std::slice::from_raw_parts_mut(out, written).copy_from_slice(&slots[..written]);
}

// BEGIN TEMPO ROUTE-CONFIG ADDITIVE BOUNDARY
/// The bytes `data` points to as UTF-8, named `what` in a refusal.
///
/// # Safety
/// `data` is null or valid for `len` bytes.
unsafe fn route_config_text<'a>(data: *const u8, len: u32, what: &str) -> Result<&'a str, String> {
    if data.is_null() {
        return Err(format!("{what} is null"));
    }
    std::str::from_utf8(std::slice::from_raw_parts(data, len as usize))
        .map_err(|e| format!("{what} utf-8: {e}"))
}

/// The problem code `tempo_auto_new_v2` writes: 0 for a route the core
/// rejects, else the authoring refusal code's place in
/// `tests/fixtures/api/authoringRefusals.json` `types`, from 1:
/// `missing_start`, `empty_route`, `missing_track_width`, `state`,
/// `argument`, `pack`.
fn route_problem_code(code: Option<&str>) -> u8 {
    match code {
        Some("missing_start") => 1,
        Some("empty_route") => 2,
        Some("missing_track_width") => 3,
        Some("state") => 4,
        Some("argument") => 5,
        Some("pack") => 6,
        Some("bounds" | "connector") => 7,
        _ => 0,
    }
}

/// Write `problem`'s code (`route_problem_code`) to `problem_code` when it is
/// not null, set the error slot to its text, and return what `fail` gives.
///
/// # Safety
/// `problem_code` is null or valid for one byte.
unsafe fn route_problem<T>(
    problem: crate::auto_runtime::RouteProblem,
    problem_code: *mut u8,
    fail: T,
) -> T {
    if !problem_code.is_null() {
        *problem_code = route_problem_code(problem.code);
    }
    set_last_error(problem.message);
    fail
}

/// Read a robot configuration resolved for routes
/// (`tempo.route-config/v1`, [`crate::drive_model::ResolvedConfig`]). A speed
/// level the drive model cannot give does not refuse the configuration; it
/// refuses where it is read. Returns an owned handle, or null with the error
/// slot set on a malformed blob or a panic. Release it with
/// `tempo_config_free_v1`; runtimes built from it keep what they need.
///
/// # Safety
/// `json` must be valid for `len` bytes.
#[no_mangle]
pub unsafe extern "C" fn tempo_config_new_v1(json: *const u8, len: u32) -> *mut c_void {
    clear_last_error();
    let result = catch_unwind(AssertUnwindSafe(|| -> Result<*mut c_void, String> {
        let text = route_config_text(json, len, "route config json")?;
        let config = crate::drive_model::ResolvedConfig::from_json(text)?;
        Ok(Arc::into_raw(Arc::new(config)) as *mut c_void)
    }));
    match result {
        Ok(Ok(ptr)) => ptr,
        Ok(Err(msg)) => {
            set_last_error(msg);
            std::ptr::null_mut()
        }
        Err(_) => {
            set_last_error("panic in tempo_config_new_v1");
            std::ptr::null_mut()
        }
    }
}

/// Release a configuration handle; null is harmless.
///
/// # Safety
/// `config` is null or an unfreed handle from `tempo_config_new_v1`.
#[no_mangle]
pub unsafe extern "C" fn tempo_config_free_v1(config: *mut c_void) {
    if config.is_null() {
        return;
    }
    let _ = catch_unwind(AssertUnwindSafe(|| {
        drop(Arc::from_raw(
            config as *const crate::drive_model::ResolvedConfig,
        ));
    }));
}

/// Write speed level `level`'s eight limits (`0` FULL, `1` CAREFUL, `2` HALF,
/// `3` CRAWL; the `speed` authoring query's `limits`) into `out`. Returns 0;
/// 1 with the refusal in the error slot where the level cannot be given, the
/// `argument` authoring refusal; -1 with the error slot set on a null
/// pointer or a panic.
///
/// # Safety
/// `config` is null or a live handle; `out` is null or valid for 8 doubles.
#[no_mangle]
pub unsafe extern "C" fn tempo_config_speed_v1(
    config: *const c_void,
    level: u8,
    out: *mut f64,
) -> i32 {
    clear_last_error();
    if config.is_null() || out.is_null() {
        set_last_error("config handle or output buffer is null");
        return -1;
    }
    let config = &*(config as *const crate::drive_model::ResolvedConfig);
    match catch_unwind(AssertUnwindSafe(|| config.speed(level))) {
        Ok(Ok(limits)) => {
            std::ptr::copy_nonoverlapping(limits.as_ptr(), out, 8);
            0
        }
        Ok(Err(message)) => {
            set_last_error(message);
            1
        }
        Err(_) => {
            set_last_error("panic in tempo_config_speed_v1");
            -1
        }
    }
}

/// Write the `[velocity, acceleration]` angular caps routes run under (0 for
/// none) into `out`. Returns 0; 1 with the refusal in the error slot where
/// the default caps need a Speed.FULL the drive model cannot give, the
/// `argument` authoring refusal; -1 with the error slot set on a null pointer
/// or a panic.
///
/// # Safety
/// `config` is null or a live handle; `out` is null or valid for 2 doubles.
#[no_mangle]
pub unsafe extern "C" fn tempo_config_angular_v1(config: *const c_void, out: *mut f64) -> i32 {
    clear_last_error();
    if config.is_null() || out.is_null() {
        set_last_error("config handle or output buffer is null");
        return -1;
    }
    let config = &*(config as *const crate::drive_model::ResolvedConfig);
    match catch_unwind(AssertUnwindSafe(|| config.angular())) {
        Ok(Ok(caps)) => {
            std::ptr::copy_nonoverlapping(caps.as_ptr(), out, 2);
            0
        }
        Ok(Err(message)) => {
            set_last_error(message);
            1
        }
        Err(_) => {
            set_last_error("panic in tempo_config_angular_v1");
            -1
        }
    }
}

/// 1 when every route resolves the same under `a` and `b`, 0 when one may
/// not, -1 with the error slot set on a null handle or a panic.
///
/// # Safety
/// `a` and `b` are null or live handles from `tempo_config_new_v1`.
#[no_mangle]
pub unsafe extern "C" fn tempo_config_same_route_v1(a: *const c_void, b: *const c_void) -> i32 {
    clear_last_error();
    if a.is_null() || b.is_null() {
        set_last_error("config handle is null");
        return -1;
    }
    let a = &*(a as *const crate::drive_model::ResolvedConfig);
    let b = &*(b as *const crate::drive_model::ResolvedConfig);
    match catch_unwind(AssertUnwindSafe(|| a.same_route(b))) {
        Ok(same) => i32::from(same),
        Err(_) => {
            set_last_error("panic in tempo_config_same_route_v1");
            -1
        }
    }
}

/// Read an authored route (`tempo.authored-route/v1`,
/// [`crate::auto_runtime::RouteTemplate`]). Returns an owned handle, or null
/// with the error slot set on a malformed route or a panic. Release it with
/// `tempo_route_free_v1`; runtimes built from it keep what they need.
///
/// # Safety
/// `json` must be valid for `len` bytes.
#[no_mangle]
pub unsafe extern "C" fn tempo_route_new_v1(json: *const u8, len: u32) -> *mut c_void {
    clear_last_error();
    let result = catch_unwind(AssertUnwindSafe(|| -> Result<*mut c_void, String> {
        let text = route_config_text(json, len, "authored route json")?;
        let route = crate::auto_runtime::RouteTemplate::from_json(text)?;
        Ok(Arc::into_raw(Arc::new(route)) as *mut c_void)
    }));
    match result {
        Ok(Ok(ptr)) => ptr,
        Ok(Err(msg)) => {
            set_last_error(msg);
            std::ptr::null_mut()
        }
        Err(_) => {
            set_last_error("panic in tempo_route_new_v1");
            std::ptr::null_mut()
        }
    }
}

/// Release a route handle; null is harmless.
///
/// # Safety
/// `route` is null or an unfreed handle from `tempo_route_new_v1`.
#[no_mangle]
pub unsafe extern "C" fn tempo_route_free_v1(route: *mut c_void) {
    if route.is_null() {
        return;
    }
    let _ = catch_unwind(AssertUnwindSafe(|| {
        drop(Arc::from_raw(
            route as *const crate::auto_runtime::RouteTemplate,
        ));
    }));
}

/// Build the core auto sequencer from a configuration and an authored route,
/// as `tempo_auto_new` builds it from the serialized route the pair
/// resolves to (`tempo_route_json_v1`), with no JSON read.
/// `planning_mode` is 0 for the route default (`TEMPO_PLANNING_MODE`, else
/// robot), 1 replay, 2 robot; a NaN `plan_wait_s` takes the default wait.
/// Returns an owned handle for `tempo_auto_free`, or null with the error slot
/// set and `problem_code` (when not null) written: 0 for a route the core
/// rejects, else an authoring refusal code (`route_problem_code`), which
/// selects the binding's exception type.
///
/// # Safety
/// `pack` must be a live pack handle; `config` and `route` live handles from
/// `tempo_config_new_v1` and `tempo_route_new_v1`; `problem_code` null or
/// valid for one byte.
#[no_mangle]
pub unsafe extern "C" fn tempo_auto_new_v2(
    pack: *mut c_void,
    config: *const c_void,
    route: *const c_void,
    runtime_alliance: u8,
    planning_mode: u8,
    plan_wait_s: f64,
    problem_code: *mut u8,
) -> *mut c_void {
    use crate::auto_runtime::RouteProblem;
    clear_last_error();
    if !problem_code.is_null() {
        *problem_code = 0;
    }
    let core = |message: String| RouteProblem {
        code: None,
        message,
    };
    let result = catch_unwind(AssertUnwindSafe(|| -> Result<*mut c_void, RouteProblem> {
        if pack.is_null() {
            return Err(core("pack is null".into()));
        }
        if config.is_null() || route.is_null() {
            return Err(core("config or route handle is null".into()));
        }
        let config = &*(config as *const crate::drive_model::ResolvedConfig);
        let route = &*(route as *const crate::auto_runtime::RouteTemplate);
        let planning_mode = match planning_mode {
            0 => None,
            1 => Some(crate::auto_runtime::PlanningMode::Replay),
            2 => Some(crate::auto_runtime::PlanningMode::Robot),
            other => return Err(core(format!("invalid planning mode {other}; expected 0-2"))),
        };
        let plan_wait_s = (!plan_wait_s.is_nan()).then_some(plan_wait_s);
        let (config, start_pose, segments) =
            crate::auto_runtime::resolve(route, config, planning_mode, plan_wait_s)?;
        let runtime_alliance = alliance_from_u8(runtime_alliance).map_err(core)?;
        Arc::<GamePack>::increment_strong_count(pack as *const GamePack);
        let pack_arc = Arc::<GamePack>::from_raw(pack as *const GamePack);
        crate::auto_runtime::validate_crossing_targets(&pack_arc, &segments).map_err(core)?;
        let runtime = crate::auto_runtime::AutoRuntime::new(
            pack_arc,
            config,
            start_pose,
            segments,
            runtime_alliance,
        );
        let handle = AutoHandle {
            runtime,
            tick_position: [f64::NAN; 2],
            inputs: crate::auto_runtime::AutoTickInputs::default(),
            #[cfg(debug_assertions)]
            test_panic_once: false,
            #[cfg(debug_assertions)]
            test_status_panic_once: std::cell::Cell::new(false),
        };
        Ok(Box::into_raw(Box::new(handle)) as *mut c_void)
    }));
    let problem = match result {
        Ok(Ok(ptr)) => return ptr,
        Ok(Err(problem)) => problem,
        Err(_) => core("panic in tempo_auto_new_v2".into()),
    };
    if !problem_code.is_null() {
        *problem_code = route_problem_code(problem.code);
    }
    set_last_error(problem.message);
    std::ptr::null_mut()
}

/// Make the drive a Setlist runs from the robot's pose `start` (x, y in m,
/// heading in rad, in `next`'s frame) to the start of route `next`, as a
/// route handle for `tempo_auto_new_v2` under `config`: one leg at
/// `config`'s Speed.FULL limits, arriving on `next`'s start heading unless
/// `free_heading` is 1 (`next` names none) and the drivetrain is
/// differential, in `next`'s origin alliance, zones and look-ahead
/// (`crate::auto_runtime::RouteTemplate::connector`). With `pack` not null,
/// a start more than `radius_m` off the field refuses first, with
/// `problem_code` 7 and the text the `connector` authoring query gives for
/// the same start in the route's language; a refusal of that query itself
/// (a pose that is not finite) also has code 7, so a binding asks the query
/// for it. When `leg` is not null, the leg
/// is written to `leg[0..12]`: its target x, y (m), its eight limits, the
/// heading it starts on and the heading it arrives on, NaN for none.
/// Returns an owned handle for `tempo_route_free_v1`, or null with the error
/// slot set and `problem_code` (when not null) written: 0 for a refusal the
/// core makes, else an authoring refusal code (`route_problem_code`); 5 is
/// a Speed.FULL the drive model cannot give.
///
/// # Safety
/// `next` and `config` are null or live handles from `tempo_route_new_v1` and
/// `tempo_config_new_v1`; `pack` null or a live pack handle; `start` null or
/// valid for 3 doubles; `leg` null or valid for 12 doubles; `problem_code`
/// null or valid for one byte.
#[no_mangle]
pub unsafe extern "C" fn tempo_route_connector_v1(
    next: *const c_void,
    config: *const c_void,
    pack: *const c_void,
    start: *const f64,
    radius_m: f64,
    free_heading: u8,
    leg: *mut f64,
    problem_code: *mut u8,
) -> *mut c_void {
    use crate::auto_runtime::RouteProblem;
    clear_last_error();
    if !problem_code.is_null() {
        *problem_code = 0;
    }
    let core = |message: &str| RouteProblem {
        code: None,
        message: message.into(),
    };
    if next.is_null() || config.is_null() || start.is_null() {
        return route_problem(
            core("route, config or start is null"),
            problem_code,
            std::ptr::null_mut(),
        );
    }
    let next = &*(next as *const crate::auto_runtime::RouteTemplate);
    let config = &*(config as *const crate::drive_model::ResolvedConfig);
    let pack = (!pack.is_null()).then(|| &*(pack as *const GamePack));
    let start = std::slice::from_raw_parts(start, 3);
    let start = Pose2d {
        x_m: start[0],
        y_m: start[1],
        theta_rad: start[2],
    };
    let result = catch_unwind(AssertUnwindSafe(
        || -> Result<crate::auto_runtime::RouteTemplate, RouteProblem> {
            if let Some(pack) = pack {
                let point = serde_json::json!([start.x_m, start.y_m]);
                let problems = crate::authoring::bounds_problems(
                    pack,
                    &point,
                    radius_m,
                    "start pose",
                    next.language(),
                );
                if let Some(problem) = problems.into_iter().next() {
                    return Err(RouteProblem {
                        code: Some("bounds"),
                        message: problem.message,
                    });
                }
            }
            next.connector(config, start, free_heading != 0, false)
        },
    ));
    let template = match result {
        Ok(Ok(template)) => template,
        Ok(Err(problem)) => return route_problem(problem, problem_code, std::ptr::null_mut()),
        Err(_) => {
            return route_problem(
                core("panic in tempo_route_connector_v1"),
                problem_code,
                std::ptr::null_mut(),
            )
        }
    };
    if !leg.is_null() {
        match template.connector_leg() {
            Some(values) => std::ptr::copy_nonoverlapping(values.as_ptr(), leg, values.len()),
            None => {
                return route_problem(
                    core("the connecting drive holds no leg"),
                    problem_code,
                    std::ptr::null_mut(),
                )
            }
        }
    }
    Arc::into_raw(Arc::new(template)) as *mut c_void
}

/// Have a Setlist route end moving into the drive after it, as
/// `tempo_auto_flow_into_v1` does, with the next route as the core holds it:
/// route `next` built under `config`. `fraction` is the through fraction of
/// the arrival in force at the route's last waypoint; `free_heading` 1 where
/// `next` names no start heading; `compare_heading` 1 where the join compares
/// headings as the binding decides it; `translation_m` and `rotation_rad`
/// the join's tolerance, both NaN to read them from the two routes. `next`
/// resolves under `config`, and `config`'s Speed.FULL is read, before
/// anything else. Returns 1 where the route now ends moving, 0 where it
/// ends at rest, and -1 with the error slot set and `problem_code` (when not
/// null) written, as `tempo_auto_new_v2` writes it, on a null handle, a pair
/// that does not resolve, a Speed.FULL the drive model cannot give, a
/// poisoned runtime or a panic.
///
/// # Safety
/// `ptr` must be a live, exclusively accessed handle from `tempo_auto_new`,
/// or null; `next` and `config` null or live handles from
/// `tempo_route_new_v1` and `tempo_config_new_v1`; `problem_code` null or
/// valid for one byte.
#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub unsafe extern "C" fn tempo_auto_flow_into_v2(
    ptr: *mut c_void,
    next: *const c_void,
    config: *const c_void,
    fraction: f64,
    free_heading: u8,
    compare_heading: u8,
    translation_m: f64,
    rotation_rad: f64,
    problem_code: *mut u8,
) -> i32 {
    if !problem_code.is_null() {
        *problem_code = 0;
    }
    if next.is_null() || config.is_null() {
        clear_last_error();
        set_last_error("route or config handle is null");
        return -1;
    }
    let route = &*(next as *const crate::auto_runtime::RouteTemplate);
    let config = &*(config as *const crate::drive_model::ResolvedConfig);
    let target = crate::auto_runtime::FlowRoute {
        fraction,
        route,
        config,
        free_heading: free_heading != 0,
        compare_heading: Some(compare_heading != 0),
        tolerances: (!translation_m.is_nan() && !rotation_rad.is_nan())
            .then_some((translation_m, rotation_rad)),
    };
    let mut code = None;
    let status = auto_flow_call("tempo_auto_flow_into_v2", ptr, |runtime| {
        match runtime.flow_into_route(&target) {
            Ok(flows) => Ok(i32::from(flows)),
            Err(problem) => {
                code = problem.code;
                Err(problem.message)
            }
        }
    });
    if status < 0 && !problem_code.is_null() {
        *problem_code = route_problem_code(code);
    }
    status
}

/// Write the serialized route (`tempo.sequencing-route/v1`, UTF-8, no
/// terminator) that `route` resolves to under `config` into `buf` when its
/// length fits `capacity`, and return that length either way. Returns -1
/// with the error slot set on a null handle, a buffer null for a nonzero
/// capacity, a pair that does not resolve, or a panic.
///
/// # Safety
/// `route` and `config` are null or live handles; `buf` is null or valid for
/// `capacity` bytes.
#[no_mangle]
pub unsafe extern "C" fn tempo_route_json_v1(
    route: *const c_void,
    config: *const c_void,
    buf: *mut u8,
    capacity: u32,
) -> i32 {
    clear_last_error();
    if route.is_null() || config.is_null() {
        set_last_error("route or config handle is null");
        return -1;
    }
    if buf.is_null() && capacity > 0 {
        set_last_error("route json buffer is null");
        return -1;
    }
    let route = &*(route as *const crate::auto_runtime::RouteTemplate);
    let config = &*(config as *const crate::drive_model::ResolvedConfig);
    match catch_unwind(AssertUnwindSafe(|| {
        crate::auto_runtime::route_json(route, config)
    })) {
        Ok(Ok(text)) => {
            let Ok(length) = i32::try_from(text.len()) else {
                set_last_error("route json is longer than an i32 length");
                return -1;
            };
            if text.len() <= capacity as usize {
                std::ptr::copy_nonoverlapping(text.as_ptr(), buf, text.len());
            }
            length
        }
        Ok(Err(problem)) => {
            set_last_error(problem.message);
            -1
        }
        Err(_) => {
            set_last_error("panic in tempo_route_json_v1");
            -1
        }
    }
}
// END TEMPO ROUTE-CONFIG ADDITIVE BOUNDARY

// END TEMPO AUTO-RUNTIME ADDITIVE BOUNDARY

/// current tracking error in meters: Euclidean distance from the robot's
/// actual pose to where the trajectory expected it.
///
/// # Safety
///
/// `ptr` must be a valid Replanner handle from `tempo_replanner_new`.
#[no_mangle]
pub unsafe extern "C" fn tempo_replanner_tracking_error(
    ptr: *mut c_void,
    pose: CPose2d,
    now_s: f64,
) -> f64 {
    let result = catch_unwind(AssertUnwindSafe(|| {
        if ptr.is_null() {
            return -1.0;
        }
        let replanner = &*(ptr as *const Replanner);
        replanner.tracking_error_m(pose.into(), now_s)
    }));
    result.unwrap_or(-1.0)
}

/// read the active follower's planned pose and velocity for wrapper-side custom control.
/// writes into `*out` and returns true on success; returns false (and
/// leaves `*out` untouched) on null inputs or panic.
///
/// # Safety
///
/// `ptr` must be a valid Replanner handle from `tempo_replanner_new`.
/// `out` must point to a writable `CTargetState`.
#[no_mangle]
pub unsafe extern "C" fn tempo_replanner_target_state(
    ptr: *const c_void,
    now_s: f64,
    out: *mut CTargetState,
) -> bool {
    let result = catch_unwind(AssertUnwindSafe(|| {
        if ptr.is_null() || out.is_null() {
            return false;
        }
        let replanner = &*(ptr as *const Replanner);
        let s = replanner.target_state(now_s);
        // swerve heading follows the baked rotation profile independently of
        // travel direction. Deriving it from velocity would make atan2(0,0)
        // at rest pin a custom follower to field +X.
        *out = CTargetState {
            x_m: s.position.x_m,
            y_m: s.position.y_m,
            heading_rad: s.target_heading_rad,
            vx_mps: s.velocity.dx_m,
            vy_mps: s.velocity.dy_m,
            arc_length_m: s.arc_length_m,
        };
        true
    }));
    result.unwrap_or(false)
}

/// Compute the built-in follower command for this tick, including the drift
/// re-route check and post-replan blend. This is the command Tempo *would*
/// issue, which a wrapper-side hook follower may edit or replace.
/// `heading_override_rad` is NaN for "no override" (same convention as
/// `tempo_replanner_tick`).
///
/// # Safety
///
/// `ptr` must be a valid Replanner handle from `tempo_replanner_new`.
#[no_mangle]
pub unsafe extern "C" fn tempo_replanner_compute(
    ptr: *mut c_void,
    pose: CPose2d,
    now_s: f64,
    heading_override_rad: f64,
) -> CChassisSpeeds {
    clear_last_error();
    let result = catch_unwind(AssertUnwindSafe(|| {
        if ptr.is_null() {
            return Err("ptr is null".to_string());
        }
        let replanner = &mut *(ptr as *mut Replanner);
        let override_opt = if heading_override_rad.is_nan() {
            None
        } else {
            Some(heading_override_rad)
        };
        Ok::<CChassisSpeeds, String>(replanner.compute(pose.into(), now_s, override_opt).into())
    }));
    match result {
        Ok(Ok(speeds)) => speeds,
        Ok(Err(msg)) => {
            set_last_error(msg);
            CChassisSpeeds {
                vx_mps: 0.0,
                vy_mps: 0.0,
                omega_rad_ps: 0.0,
            }
        }
        Err(_) => {
            set_last_error("panic in tempo_replanner_compute");
            CChassisSpeeds {
                vx_mps: 0.0,
                vy_mps: 0.0,
                omega_rad_ps: 0.0,
            }
        }
    }
}

// BEGIN TEMPO REPLANNER-INTO ADDITIVE BOUNDARY
/// zero the three-double out slot when the caller supplied one.
unsafe fn zero_speeds_out(out_speeds: *mut f64) {
    if !out_speeds.is_null() {
        std::ptr::write_bytes(out_speeds, 0, 3);
    }
}

/// run one replanner tick or compute step through an out-pointer. Rejects a
/// null handle or a null out slot before the replanner advances, so a call
/// whose result has nowhere to go leaves the replanner exactly as it was.
unsafe fn replanner_speeds_into(
    ptr: *mut c_void,
    pose: CPose2d,
    now_s: f64,
    heading_override_rad: f64,
    out_speeds: *mut f64,
    entry: &'static str,
    step: impl FnOnce(&mut Replanner, Pose2d, f64, Option<f64>) -> ChassisSpeeds,
) -> i32 {
    clear_last_error();
    let result = catch_unwind(AssertUnwindSafe(|| {
        if out_speeds.is_null() {
            return Err("out_speeds is null".to_string());
        }
        if ptr.is_null() {
            return Err("ptr is null".to_string());
        }
        let replanner = &mut *(ptr as *mut Replanner);
        let override_opt = if heading_override_rad.is_nan() {
            None
        } else {
            Some(heading_override_rad)
        };
        let cmd: CChassisSpeeds = step(replanner, pose.into(), now_s, override_opt).into();
        let out = std::slice::from_raw_parts_mut(out_speeds, 3);
        out[0] = cmd.vx_mps;
        out[1] = cmd.vy_mps;
        out[2] = cmd.omega_rad_ps;
        Ok(())
    }));
    match result {
        Ok(Ok(())) => 0,
        Ok(Err(msg)) => {
            set_last_error(msg);
            zero_speeds_out(out_speeds);
            -1
        }
        Err(_) => {
            set_last_error(format!("panic in {entry}"));
            zero_speeds_out(out_speeds);
            -1
        }
    }
}

/// `tempo_replanner_tick` with its result written through `out_speeds` as
/// `[vx_mps, vy_mps, omega_rad_ps]` instead of returned by value, so a
/// direct-mapped caller can pass a primitive array and allocate nothing per
/// tick. Same inputs as the by-value call, including NaN on
/// `heading_override_rad` for "no override", and the same command for the
/// same replanner state.
///
/// returns 0 on success. Returns -1 with `tempo_last_error` set on a null
/// handle, a null `out_speeds`, or a panic; `out_speeds` is zeroed on every
/// failure when it is non-null, and the replanner does not advance.
///
/// # Safety
///
/// `ptr` must be a valid Replanner handle from `tempo_replanner_new`.
/// `out_speeds` must point to writable memory of at least three `f64`s.
#[no_mangle]
pub unsafe extern "C" fn tempo_replanner_tick_into(
    ptr: *mut c_void,
    pose: CPose2d,
    now_s: f64,
    heading_override_rad: f64,
    out_speeds: *mut f64,
) -> i32 {
    replanner_speeds_into(
        ptr,
        pose,
        now_s,
        heading_override_rad,
        out_speeds,
        "tempo_replanner_tick_into",
        |replanner, pose, now_s, override_opt| {
            replanner.tick_with_override(pose, now_s, override_opt)
        },
    )
}

/// `tempo_replanner_compute` with its result written through `out_speeds`
/// as `[vx_mps, vy_mps, omega_rad_ps]`; the out-pointer twin of the by-value
/// call with the contract of `tempo_replanner_tick_into`.
///
/// # Safety
///
/// `ptr` must be a valid Replanner handle from `tempo_replanner_new`.
/// `out_speeds` must point to writable memory of at least three `f64`s.
#[no_mangle]
pub unsafe extern "C" fn tempo_replanner_compute_into(
    ptr: *mut c_void,
    pose: CPose2d,
    now_s: f64,
    heading_override_rad: f64,
    out_speeds: *mut f64,
) -> i32 {
    replanner_speeds_into(
        ptr,
        pose,
        now_s,
        heading_override_rad,
        out_speeds,
        "tempo_replanner_compute_into",
        |replanner, pose, now_s, override_opt| replanner.compute(pose, now_s, override_opt),
    )
}
// END TEMPO REPLANNER-INTO ADDITIVE BOUNDARY

/// sample the Replanner's current planned trajectory at evenly-spaced
/// points, writing `(x_m, y_m, heading_rad)` triples into `out_xyh`.
///
/// `out_xyh` must point to a caller-allocated buffer of at least
/// `3 * min(max_count, POSE_SAMPLE_CAP)` doubles. Returns the number of
/// poses actually written (≤ that bound). Returns 0 on null inputs or panic.
///
/// # Safety
///
/// `ptr` must be a valid Replanner handle from `tempo_replanner_new`.
/// `out_xyh` must point to writable memory of at least
/// `3 * min(max_count, POSE_SAMPLE_CAP)` `f64`s.
#[no_mangle]
pub unsafe extern "C" fn tempo_replanner_planned_poses(
    ptr: *const c_void,
    // u32, not usize: same roboRIO/dev-box size-mismatch that bit tempo_load_pack.
    // Java long is 8B everywhere; usize is 4B on the 32-bit RIO -> ARM AAPCS
    // skips one register for alignment, leaving garbage in the usize slot.
    max_count: u32,
    out_xyh: *mut f64,
) -> u32 {
    let result = catch_unwind(AssertUnwindSafe(|| {
        if ptr.is_null() || out_xyh.is_null() || max_count == 0 {
            return 0u32;
        }
        let replanner = &*(ptr as *const Replanner);
        let max = max_count.min(POSE_SAMPLE_CAP) as usize;
        let mut i = 0;
        replanner.sampled_poses_prefix(max, max, |pose| {
            // the sampler emits at most max poses; the caller owns that prefix.
            *out_xyh.add(3 * i) = pose.x_m;
            *out_xyh.add(3 * i + 1) = pose.y_m;
            *out_xyh.add(3 * i + 2) = pose.theta_rad;
            i += 1;
        }) as u32
    }));
    result.unwrap_or(0)
}

/// sample the baked rotation heading profile (target_heading_rad) at `count`
/// evenly-spaced time points across the trajectory duration, writing the
/// result into `out_headings` (must be at least `count` f64s). Returns the
/// number of headings written (== count on success, 0 on null/error).
///
/// this differs from `tempo_replanner_planned_poses` (path tangent) and from
/// `tempo_replanner_target_state` (also tangent): it writes the commanded
/// rotation heading baked into the trajectory by the HeadingSpec keyframes,
/// for use by wrapper conformance tests.
///
/// # Safety
///
/// `ptr` must be a valid Replanner handle from `tempo_replanner_new`.
/// `out_headings` must point to writable memory of at least `count` f64s.
#[no_mangle]
pub unsafe extern "C" fn tempo_replanner_sample_headings(
    ptr: *const c_void,
    count: u32,
    out_headings: *mut f64,
) -> u32 {
    let result = catch_unwind(AssertUnwindSafe(|| {
        if ptr.is_null() || out_headings.is_null() || count == 0 {
            return 0u32;
        }
        let replanner = &*(ptr as *const Replanner);
        // Access the trajectory directly to read target_heading_rad samples.
        let traj = replanner.follower_trajectory();
        let n = count as usize;
        let duration = traj.duration_s();
        let slice = std::slice::from_raw_parts_mut(out_headings, n);
        for (i, h) in slice.iter_mut().enumerate() {
            // Guard count == 1: (n - 1) would be 0 -> t = NaN -> sample(NaN)
            // panics on an out-of-range index. A single requested sample is
            // the start of the trajectory.
            let t = if n == 1 {
                0.0
            } else {
                duration * (i as f64) / ((n - 1) as f64)
            };
            *h = traj.sample(t).target_heading_rad;
        }
        n as u32
    }));
    result.unwrap_or(0)
}

/// release a Replanner handle. Pair this with every `tempo_replanner_new`.
///
/// safe to call with null; does nothing.
///
/// # Safety
///
/// `ptr` must be either null or a Replanner handle from
/// `tempo_replanner_new` that has not been freed yet.
#[no_mangle]
pub unsafe extern "C" fn tempo_replanner_free(ptr: *mut c_void) {
    if ptr.is_null() {
        return;
    }
    let _ = catch_unwind(AssertUnwindSafe(|| {
        let _ = Box::from_raw(ptr as *mut Replanner);
    }));
}

// BEGIN TEMPO CUSTOM-CONTROL ADDITIVE BOUNDARY
/// read the last accepted custom-control reference as field-frame
/// [x, y, heading, vx, vy, omega, revision]. Revision is an exactly represented
/// u32 counter. Status: -1 invalid handle/output or panic, 0 hold all output,
/// 1 drive, 2 rotate only, 3 no reference: send the command the tick returned.
/// A read before compute or at a different time holds.
///
/// # Safety
/// `ptr` must be null or a live replanner handle. `out` must be null or writable
/// for seven f64 values. The handle must not be mutated concurrently.
#[no_mangle]
pub unsafe extern "C" fn tempo_replanner_control_reference(
    ptr: *const c_void,
    now_s: f64,
    out: *mut f64,
) -> i32 {
    clear_last_error();
    catch_unwind(AssertUnwindSafe(|| {
        if ptr.is_null() || out.is_null() {
            set_last_error("null custom-control reference input");
            return -1;
        }
        let (status, values) = (&*(ptr as *const Replanner)).control_reference(now_s);
        std::ptr::copy_nonoverlapping(values.as_ptr(), out, 7);
        i32::from(status)
    }))
    .unwrap_or_else(|_| {
        set_last_error("panic reading custom-control reference");
        -1
    })
}

/// auto-runtime equivalent of `tempo_replanner_control_reference`, with the
/// same buffer layout and statuses. Only the driving phase exposes a reference.
///
/// # Safety
/// `ptr` must be null or a live auto handle. `out` must be null or writable for
/// seven f64 values. The handle must not be mutated concurrently.
#[no_mangle]
pub unsafe extern "C" fn tempo_auto_control_reference(
    ptr: *const c_void,
    now_s: f64,
    out: *mut f64,
) -> i32 {
    clear_last_error();
    catch_unwind(AssertUnwindSafe(|| {
        if ptr.is_null() || out.is_null() {
            set_last_error("null custom-control reference input");
            return -1;
        }
        let (status, values) = (&*(ptr as *const AutoHandle))
            .runtime
            .control_reference(now_s);
        std::ptr::copy_nonoverlapping(values.as_ptr(), out, 7);
        i32::from(status)
    }))
    .unwrap_or_else(|_| {
        set_last_error("panic reading custom-control reference");
        -1
    })
}
// END TEMPO CUSTOM-CONTROL ADDITIVE BOUNDARY

// BEGIN TEMPO ANGULAR-ACCELERATION ADDITIVE BOUNDARY
/// Construct a replanner with a chassis angular-acceleration limit in rad/s².
/// Zero or positive infinity disables the limit. Negative values and NaN fail.
/// The cap applies during the initial plan and every subsequent replan.
///
/// # Safety
/// Pointers and counts follow `tempo_replanner_new_targeted`.
#[no_mangle]
pub unsafe extern "C" fn tempo_replanner_new_with_angular_acceleration(
    config_ptr: *const CReplannerConfig,
    vias_ptr: *const CPoint2d,
    caps_ptr: *const f64,
    via_count: u32,
    targets_ptr: *const CCrossingTarget,
    target_count: u32,
    max_angular_acceleration_rad_s2: f64,
) -> *mut c_void {
    replanner_new_angular_impl(
        config_ptr,
        vias_ptr,
        caps_ptr,
        via_count,
        targets_ptr,
        target_count,
        max_angular_acceleration_rad_s2,
    )
}
// END TEMPO ANGULAR-ACCELERATION ADDITIVE BOUNDARY

// BEGIN TEMPO OBSTACLE-MARGIN ADDITIVE BOUNDARY
/// Construct a replanner with a preferred gap beyond its physical body.
/// The margin is finite and non-negative, in meters; zero disables it.
/// Pointers are copied during construction, and the margin persists on replans.
///
/// # Safety
/// Pointers and counts follow `tempo_replanner_new_targeted`.
#[no_mangle]
pub unsafe extern "C" fn tempo_replanner_new_with_margin_v1(
    config_ptr: *const CReplannerConfig,
    vias_ptr: *const CPoint2d,
    caps_ptr: *const f64,
    via_count: u32,
    targets_ptr: *const CCrossingTarget,
    target_count: u32,
    max_angular_acceleration_rad_s2: f64,
    obstacle_margin_m: f64,
) -> *mut c_void {
    replanner_new_margin_impl(
        config_ptr,
        vias_ptr,
        caps_ptr,
        via_count,
        targets_ptr,
        target_count,
        max_angular_acceleration_rad_s2,
        obstacle_margin_m,
        None,
    )
}
// END TEMPO OBSTACLE-MARGIN ADDITIVE BOUNDARY

// BEGIN TEMPO MECANUM ADDITIVE BOUNDARY
/// The active plan's angular rate at `now_s`, or NaN on an invalid handle.
///
/// # Safety
/// `ptr` must be null or a live Replanner handle.
#[no_mangle]
pub unsafe extern "C" fn tempo_replanner_target_angular_velocity_v1(
    ptr: *const c_void,
    now_s: f64,
) -> f64 {
    catch_unwind(AssertUnwindSafe(|| {
        ptr.cast::<Replanner>()
            .as_ref()
            .map_or(f64::NAN, |replanner| {
                replanner.target_angular_velocity(now_s)
            })
    }))
    .unwrap_or(f64::NAN)
}

/// [`tempo_replanner_new_with_margin_v1`] for a mecanum robot: its plans and
/// replans keep every wheel within the speed and acceleration limits
/// (`TrajectoryConstraints.mecanum`). `strafe_efficiency` is in (0, 1];
/// `turn_radius_m`, the largest `|x| + |y|` wheel offset, is finite and at
/// least zero, or NaN to take it from the footprint (the largest `|x| + |y|`
/// over its vertices, or `sqrt(2)` times the robot radius without them).
/// A nonzero `free_heading` permits host-evaluated aims. Wheel limits use
/// the planned heading, with joint chassis desaturation for live commands.
///
/// # Safety
/// Pointers and counts follow `tempo_replanner_new_targeted`.
#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub unsafe extern "C" fn tempo_replanner_new_mecanum_v1(
    config_ptr: *const CReplannerConfig,
    vias_ptr: *const CPoint2d,
    caps_ptr: *const f64,
    via_count: u32,
    targets_ptr: *const CCrossingTarget,
    target_count: u32,
    max_angular_acceleration_rad_s2: f64,
    obstacle_margin_m: f64,
    strafe_efficiency: f64,
    turn_radius_m: f64,
    free_heading: u8,
) -> *mut c_void {
    replanner_new_margin_impl(
        config_ptr,
        vias_ptr,
        caps_ptr,
        via_count,
        targets_ptr,
        target_count,
        max_angular_acceleration_rad_s2,
        obstacle_margin_m,
        Some((
            strafe_efficiency,
            turn_radius_m,
            free_heading != 0,
            0.0,
            std::ptr::null(),
            0,
        )),
    )
}

/// Construct a mecanum replanner with a wheel speed and acceleration margin.
///
/// # Safety
/// Pointers and counts follow `tempo_replanner_new_targeted`. `aims_ptr` holds
/// `aims_count` records of six doubles: point x/y (both NaN for a heading),
/// angle, start fraction, end fraction (NaN for none), and turn-rate cap (NaN
/// for none). Point coordinates are in the runtime frame.
#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub unsafe extern "C" fn tempo_replanner_new_mecanum_v2(
    config_ptr: *const CReplannerConfig,
    vias_ptr: *const CPoint2d,
    caps_ptr: *const f64,
    via_count: u32,
    targets_ptr: *const CCrossingTarget,
    target_count: u32,
    max_angular_acceleration_rad_s2: f64,
    obstacle_margin_m: f64,
    strafe_efficiency: f64,
    turn_radius_m: f64,
    free_heading: u8,
    margin: f64,
    aims_ptr: *const f64,
    aims_count: u32,
) -> *mut c_void {
    replanner_new_margin_impl(
        config_ptr,
        vias_ptr,
        caps_ptr,
        via_count,
        targets_ptr,
        target_count,
        max_angular_acceleration_rad_s2,
        obstacle_margin_m,
        Some((
            strafe_efficiency,
            turn_radius_m,
            free_heading != 0,
            margin,
            aims_ptr,
            aims_count,
        )),
    )
}

/// A mecanum replanner's bound on a host-evaluated aim's turn over the
/// control loop that starts at `now_s`: writes the turn rate (rad/s) and its
/// largest change (rad/s^2) to `out[0]` and `out[1]` and returns 1, or
/// returns 0 and writes nothing for a replanner without mecanum limits.
/// Java, Python and C++ evaluators steer every aim through
/// [`tempo_aim_limited_step_v1`] under it.
///
/// # Safety
/// `ptr` is a replanner handle or null; `out` points to two writable f64s
/// or is null.
#[no_mangle]
pub unsafe extern "C" fn tempo_replanner_aim_turn_limit_v1(
    ptr: *const c_void,
    now_s: f64,
    out: *mut f64,
) -> u8 {
    let result = catch_unwind(AssertUnwindSafe(|| {
        if ptr.is_null() || out.is_null() || !now_s.is_finite() {
            return 0u8;
        }
        let replanner = &*(ptr as *const Replanner);
        let Some(limit) = replanner.aim_turn_limit(now_s) else {
            return 0;
        };
        let out = std::slice::from_raw_parts_mut(out, 2);
        out[0] = limit.rate_rad_s;
        out[1] = limit.acceleration_rad_s2;
        1
    }));
    result.unwrap_or(0)
}

/// Proportional mecanum saturation with a wheel acceleration bound.
///
/// # Safety
/// `command` and `previous` point to three doubles (robot-relative vx, vy,
/// omega); `out` points to three writable doubles. Null pointers return 0.
#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub unsafe extern "C" fn tempo_mecanum_limit_command_v1(
    efficiency: f64,
    radius: f64,
    margin: f64,
    max_speed: f64,
    max_acceleration: f64,
    dt: f64,
    command: *const f64,
    previous: *const f64,
    out: *mut f64,
) -> u8 {
    catch_unwind(AssertUnwindSafe(|| {
        if command.is_null()
            || previous.is_null()
            || out.is_null()
            || ![efficiency, radius, margin, max_speed, max_acceleration, dt]
                .iter()
                .all(|v| v.is_finite())
            || efficiency <= 0.0
            || efficiency > 1.0
            || radius < 0.0
            || !(0.0..1.0).contains(&margin)
            || max_speed <= 0.0
            || max_acceleration < 0.0
            || dt < 0.0
        {
            return 0;
        }
        let read = |ptr: *const f64| crate::follower::ChassisSpeeds {
            vx_mps: *ptr,
            vy_mps: *ptr.add(1),
            omega_rad_ps: *ptr.add(2),
        };
        if std::slice::from_raw_parts(command, 3)
            .iter()
            .chain(std::slice::from_raw_parts(previous, 3))
            .any(|v| !v.is_finite())
        {
            return 0;
        }
        let limits = crate::trajectory::MecanumLimits {
            strafe_efficiency: efficiency,
            turn_radius_m: radius,
            margin,
            reactive_heading: true,
        };
        let result = limits.limit_command(
            read(command),
            read(previous),
            dt,
            max_speed,
            max_acceleration,
        );
        std::ptr::copy_nonoverlapping(
            [result.vx_mps, result.vy_mps, result.omega_rad_ps].as_ptr(),
            out,
            3,
        );
        1
    }))
    .unwrap_or(0)
}

/// One aim step under a turn limit ([`crate::aim::limited_step`]): from
/// heading `from_rad` toward `target_rad` over `dt_s`, the last step's rate
/// `last_rate_rad_s`. Writes the heading to `out[0]` and the step's rate to
/// `out[1]` and returns 1, or returns 0 for a null `out`.
///
/// # Safety
/// `out` points to two writable f64s or is null.
#[no_mangle]
pub unsafe extern "C" fn tempo_aim_limited_step_v1(
    from_rad: f64,
    target_rad: f64,
    last_rate_rad_s: f64,
    dt_s: f64,
    rate_rad_s: f64,
    acceleration_rad_s2: f64,
    out: *mut f64,
) -> u8 {
    let result = catch_unwind(AssertUnwindSafe(|| {
        if out.is_null() {
            return 0u8;
        }
        let (heading, rate) = crate::aim::limited_step(
            from_rad,
            target_rad,
            last_rate_rad_s,
            dt_s,
            crate::aim::TurnLimit {
                rate_rad_s,
                acceleration_rad_s2,
            },
        );
        let out = std::slice::from_raw_parts_mut(out, 2);
        out[0] = heading;
        out[1] = rate;
        1
    }));
    result.unwrap_or(0)
}
// END TEMPO MECANUM ADDITIVE BOUNDARY

// BEGIN TEMPO PORTABLE-MATH ADDITIVE BOUNDARY
/// `hypot(x, y)`, correctly rounded as the planner computes it. The bindings
/// derive robot radii through it, so Java, Python and C++ hand the planner the
/// same radius on every target. A panic returns NaN.
#[no_mangle]
pub extern "C" fn tempo_math_hypot_v1(x: f64, y: f64) -> f64 {
    portable_math_guarded("tempo_math_hypot_v1", || crate::portable_math::hypot(x, y))
}

/// `atan2(y, x)`, correctly rounded. The bindings evaluate aim headings and
/// `Pose.facing` through it. A panic returns NaN.
#[no_mangle]
pub extern "C" fn tempo_math_atan2_v1(y: f64, x: f64) -> f64 {
    portable_math_guarded("tempo_math_atan2_v1", || crate::portable_math::atan2(y, x))
}

/// `sin(x)`, correctly rounded. The bindings build footprint outlines
/// through it and `tempo_math_cos_v1`. A panic returns NaN.
#[no_mangle]
pub extern "C" fn tempo_math_sin_v1(x: f64) -> f64 {
    portable_math_guarded("tempo_math_sin_v1", || crate::portable_math::sin(x))
}

/// `cos(x)`, correctly rounded. A panic returns NaN.
#[no_mangle]
pub extern "C" fn tempo_math_cos_v1(x: f64) -> f64 {
    portable_math_guarded("tempo_math_cos_v1", || crate::portable_math::cos(x))
}

fn portable_math_guarded(name: &str, f: impl FnOnce() -> f64) -> f64 {
    catch_unwind(AssertUnwindSafe(f)).unwrap_or_else(|_| {
        set_last_error(format!("panic in {name}"));
        f64::NAN
    })
}
// END TEMPO PORTABLE-MATH ADDITIVE BOUNDARY

// BEGIN TEMPO PLAN-GATE ADDITIVE BOUNDARY
/// Test-only: hold, count or release the planning jobs the calling thread
/// submits to the worker pool, for a test suite that must land a plan at a
/// tick of its choosing. No binding's public API reaches it and packaged
/// runtime code never calls it; nothing in the library closes a gate.
///
/// A gate is the calling thread's own: it holds only the jobs that thread
/// submits, and another thread's gate never opens or replaces it. A held
/// job waits in the gate, not on a worker, so it never takes a worker from
/// another thread's jobs. `op` 0 closes the thread's gate. 1 returns how
/// many jobs it has held whose results have not landed. 2 opens it, hands
/// its jobs to the pool and returns once every one has landed on its ticket
/// (0), or after ten seconds with the number that have not. 3 removes it,
/// handing its jobs to the pool; a thread that ends hands them over too.
/// Any other `op`, or a panic, returns `u32::MAX` with the reason in
/// `tempo_last_error`.
#[doc(hidden)]
#[no_mangle]
pub extern "C" fn tempo_test_plan_gate_v1(op: u32) -> u32 {
    catch_unwind(AssertUnwindSafe(|| match op {
        0 => {
            crate::worker_pool::hold_plans();
            0
        }
        1 => crate::worker_pool::plans_held() as u32,
        2 => crate::worker_pool::release_plans(std::time::Duration::from_secs(10)) as u32,
        3 => {
            crate::worker_pool::drop_plan_gate();
            0
        }
        _ => {
            set_last_error(format!("tempo_test_plan_gate_v1: unknown op {op}"));
            u32::MAX
        }
    }))
    .unwrap_or_else(|_| {
        set_last_error("panic in tempo_test_plan_gate_v1");
        u32::MAX
    })
}
// END TEMPO PLAN-GATE ADDITIVE BOUNDARY

// BEGIN TEMPO POOL-START ADDITIVE BOUNDARY
/// Start the planning workers from the calling thread, unless they run
/// already, and return how many run. A new thread takes its creator's
/// scheduling, and a worker can lower its priority but never raise it
/// without a privilege robot code lacks, so a pool first started from a
/// thread at a raised nice value, such as a binding's build or warm-up
/// helper, keeps its urgent worker there, and the plans a leg waits for
/// get less of a core. Each binding calls this on the robot program's main
/// thread as Tempo initializes. A pool not started yet starts on the first
/// plan a runtime asks for, from the thread that asks, and an urgent worker
/// that starts above nice 0 says so once on the console. Later calls start
/// nothing while the workers run. 0 where no worker could be started; a
/// panic returns `u32::MAX` with the reason in `tempo_last_error`.
#[no_mangle]
pub extern "C" fn tempo_pool_start_v1() -> u32 {
    catch_unwind(AssertUnwindSafe(|| crate::worker_pool::start() as u32)).unwrap_or_else(|_| {
        set_last_error("panic in tempo_pool_start_v1");
        u32::MAX
    })
}

/// The highest nice value among the live urgent planning workers, as each
/// read it once it had taken its own priority: 0 for a pool started from a
/// thread at nice 0 or below, and above 0 for one started from a lowered
/// thread ([`tempo_pool_start_v1`]). `i32::MIN` while no urgent worker
/// runs, where the platform reads no nice value, or on a panic, which also
/// sets `tempo_last_error`.
#[no_mangle]
pub extern "C" fn tempo_pool_urgent_nice_v1() -> i32 {
    catch_unwind(AssertUnwindSafe(|| {
        crate::worker_pool::urgent_nice().unwrap_or(i32::MIN)
    }))
    .unwrap_or_else(|_| {
        set_last_error("panic in tempo_pool_urgent_nice_v1");
        i32::MIN
    })
}
// END TEMPO POOL-START ADDITIVE BOUNDARY

// BEGIN TEMPO LATER-LEG-WARMUP ADDITIVE BOUNDARY
/// How the plans `tempo_auto_warm` asked for stand: writes the count that
/// have landed and the count asked for to `out[0]` and `out[1]`. The warm-up
/// asks for the first leg's plan and, as it does, the look-ahead plan of
/// every later planning group whose start the route fixes, which the auto
/// then takes in place of planning them as it drives; pre-planning has
/// finished when the two counts are equal. A plan that found no route has
/// landed. Once the auto has started, both are the count asked for by then.
/// Returns 0, or -1 with the error slot set on a null handle or `out`, a
/// poisoned runtime or a panic.
///
/// # Safety
/// `ptr` must be a live, exclusively accessed handle from `tempo_auto_new`,
/// or null; `out` must point to two writable `u32`s, or be null.
#[no_mangle]
pub unsafe extern "C" fn tempo_auto_warm_progress_v1(ptr: *mut c_void, out: *mut u32) -> i32 {
    clear_last_error();
    if ptr.is_null() {
        set_last_error("auto handle is null");
        return -1;
    }
    if out.is_null() {
        set_last_error("warm progress buffer is null");
        return -1;
    }
    let handle = &mut *(ptr as *mut AutoHandle);
    if handle.runtime.is_poisoned() {
        set_last_error("auto runtime poisoned by an earlier panic; free it and build a new one");
        return -1;
    }
    match catch_unwind(AssertUnwindSafe(|| handle.runtime.warm_progress())) {
        Ok((landed, asked)) => {
            *out = landed;
            *out.add(1) = asked;
            0
        }
        Err(payload) => {
            handle.runtime.poison();
            set_last_error(format!(
                "panic in tempo_auto_warm_progress_v1: {}",
                panic_payload_text(payload.as_ref())
            ));
            -1
        }
    }
}

/// `tempo_auto_warm` for a route whose first leg will not start at its
/// authored start, such as one a Setlist reaches after another route: asks
/// for the look-ahead plans of the later legs whose start the route fixes,
/// which the auto takes in place of planning them as it drives, and none of
/// the first leg, which plans from the live pose as it starts.
/// `tempo_auto_warm_progress_v1` counts them. Returns 1 once they are asked
/// for, 0 while a worker still negotiates the route's junctions (a later
/// call asks) or once the auto has started, and -1 with the error slot set
/// on a null handle, a poisoned runtime or a panic.
///
/// # Safety
/// `ptr` must be a live, exclusively accessed handle from `tempo_auto_new`, or null.
#[no_mangle]
pub unsafe extern "C" fn tempo_auto_warm_later_legs_v1(ptr: *mut c_void) -> i32 {
    clear_last_error();
    if ptr.is_null() {
        set_last_error("auto handle is null");
        return -1;
    }
    let handle = &mut *(ptr as *mut AutoHandle);
    if handle.runtime.is_poisoned() {
        set_last_error("auto runtime poisoned by an earlier panic; free it and build a new one");
        return -1;
    }
    match catch_unwind(AssertUnwindSafe(|| handle.runtime.warm_later_legs())) {
        Ok(asked) => i32::from(asked),
        Err(payload) => {
            handle.runtime.poison();
            set_last_error(format!(
                "panic in tempo_auto_warm_later_legs_v1: {}",
                panic_payload_text(payload.as_ref())
            ));
            -1
        }
    }
}

/// The planning groups whose warm-up plan has landed and found no route, in
/// drive order: for each, the index of its first leg and of its last, two
/// `u32`s per group, up to `cap` groups into `out`; returns how many groups
/// there are, and `out` may be null to ask for the count alone.
/// `tempo_auto_warm_progress_v1` counts such a plan as landed, so a host
/// reads this once the counts are equal to warn before the auto runs: the
/// auto skips a leg it finds no route for. The first group is reported where
/// it was planned from the route's authored start. A later group is reported
/// where its plan has no retry left to make as the robot drives. Nothing is
/// reported once the auto has started. The plans workers have landed are
/// taken in first, as `tempo_auto_warm_progress_v1` takes them in. Returns -1
/// with the error slot set on a null handle, a poisoned runtime or a panic.
///
/// # Safety
/// `ptr` must be a live, exclusively accessed handle from `tempo_auto_new`,
/// or null; `out` must be valid for `2 * cap` `u32` writes, or null.
#[no_mangle]
pub unsafe extern "C" fn tempo_auto_warm_no_route_v1(
    ptr: *mut c_void,
    out: *mut u32,
    cap: i32,
) -> i32 {
    clear_last_error();
    if ptr.is_null() {
        set_last_error("auto handle is null");
        return -1;
    }
    let handle = &mut *(ptr as *mut AutoHandle);
    if handle.runtime.is_poisoned() {
        set_last_error("auto runtime poisoned by an earlier panic; free it and build a new one");
        return -1;
    }
    match catch_unwind(AssertUnwindSafe(|| handle.runtime.warm_no_route())) {
        Ok(groups) => {
            if !out.is_null() && cap > 0 {
                for (i, group) in groups.iter().take(cap as usize).enumerate() {
                    *out.add(2 * i) = group[0];
                    *out.add(2 * i + 1) = group[1];
                }
            }
            groups.len() as i32
        }
        Err(payload) => {
            handle.runtime.poison();
            set_last_error(format!(
                "panic in tempo_auto_warm_no_route_v1: {}",
                panic_payload_text(payload.as_ref())
            ));
            -1
        }
    }
}

/// `tempo_auto_warm` for a disabled robot that reports the pose `x_m`,
/// `y_m`, `theta_rad`, in the frame `tempo_auto_tick` takes poses in, at
/// `now_s`, in seconds on any clock that runs on from one call to the next
/// (`AutoRuntime::warm_from`). The warm-up also
/// plans the first leg from where the robot rests when that is away from the
/// authored start, and again when the robot comes to rest somewhere else,
/// and the first leg starts on the plan made from nearer the robot. A
/// binding calls it on every disabled loop for a route that starts its run
/// and does not reset odometry to its start, and `tempo_auto_warm` for any
/// other. `tempo_auto_warm_progress_v1` counts the plan. A pose or a clock
/// that is not finite warms as `tempo_auto_warm` does.
///
/// Returns three bits: 1 where `tempo_auto_warm` would return 1, 2 where
/// this call asked a worker for a plan from the robot's pose, and 4 where
/// nothing is left to plan for as long as the robot reports poses within
/// 1 mm and 0.001 rad of this one (`AutoRuntime::live_pose_settled`), so a
/// binding may leave the call out until a pose stands farther away, calling
/// about every second meanwhile; or -1 with the error slot set on a null
/// handle, a poisoned runtime or a panic.
///
/// # Safety
/// `ptr` must be a live, exclusively accessed handle from `tempo_auto_new`, or null.
#[no_mangle]
pub unsafe extern "C" fn tempo_auto_warm_from_v1(
    ptr: *mut c_void,
    x_m: f64,
    y_m: f64,
    theta_rad: f64,
    now_s: f64,
) -> i32 {
    clear_last_error();
    if ptr.is_null() {
        set_last_error("auto handle is null");
        return -1;
    }
    let handle = &mut *(ptr as *mut AutoHandle);
    if handle.runtime.is_poisoned() {
        set_last_error("auto runtime poisoned by an earlier panic; free it and build a new one");
        return -1;
    }
    let pose = Pose2d {
        x_m,
        y_m,
        theta_rad,
    };
    match catch_unwind(AssertUnwindSafe(|| {
        let before = handle.runtime.live_plans_asked();
        let cached = handle.runtime.warm_from(pose, now_s);
        i32::from(cached)
            | (i32::from(handle.runtime.live_plans_asked() != before) << 1)
            | (i32::from(handle.runtime.live_pose_settled()) << 2)
    })) {
        Ok(code) => code,
        Err(payload) => {
            handle.runtime.poison();
            set_last_error(format!(
                "panic in tempo_auto_warm_from_v1: {}",
                panic_payload_text(payload.as_ref())
            ));
            -1
        }
    }
}
// END TEMPO LATER-LEG-WARMUP ADDITIVE BOUNDARY

// BEGIN TEMPO FIRST-PLAN-SOURCE ADDITIVE BOUNDARY
/// What the route's first leg drove (`AutoRuntime::first_plan_source`):
/// 0 not yet decided, 1 the warm-up's plan, or a plan made as the auto
/// started because 2 no warmed plan was there, 3 the robot stood farther
/// from the plan's start than the tolerance, 4 the offset and heading error
/// did not fit the clearance the plan keeps, 5 the heading was farther off
/// than the tolerance, or 6 the plan did not fit the robot's motion. The
/// labels each binding reports are in `tests/fixtures/api/firstPlanSource.json`.
/// Returns -1 with the error slot set on a null handle.
///
/// # Safety
/// `ptr` must be a live handle from `tempo_auto_new`, or null.
#[no_mangle]
pub unsafe extern "C" fn tempo_auto_first_plan_source_v1(ptr: *const c_void) -> i32 {
    clear_last_error();
    if ptr.is_null() {
        set_last_error("auto handle is null");
        return -1;
    }
    let handle = &*(ptr as *const AutoHandle);
    handle.runtime.first_plan_source() as i32
}
// END TEMPO FIRST-PLAN-SOURCE ADDITIVE BOUNDARY

// BEGIN TEMPO SAMPLED-FOLLOWER ADDITIVE BOUNDARY
/// Test-only: Tempo's trajectory follower along a recorded reference, with no
/// planner, replanner or auto runtime around it, for the follower benchmark
/// in `tests/robot/java_sim`. No binding's public API reaches it and packaged
/// runtime code never calls it.
///
/// Reads `count` recorded states from `states` (row-major, six doubles each:
/// `[t_s, x_m, y_m, heading_rad, vx_mps, vy_mps]`, times rising from 0) and
/// six gains from `gains` (kp, ki, kd on translation, then on heading). The
/// follower leads by `latency_s`, keeps its translation command within
/// `max_velocity_mps`, and reads its reference's turn rate within
/// `max_angular_velocity_rad_s`. Returns a handle for
/// [`tempo_test_sampled_follower_free_v1`], or null with the reason in
/// `tempo_last_error` for a null or misaligned pointer, a count of zero or
/// one whose byte size overflows, an invalid input, or a panic.
///
/// # Safety
/// `states` must point to `count * 6` readable doubles and `gains` to six,
/// or be null.
#[doc(hidden)]
#[no_mangle]
pub unsafe extern "C" fn tempo_test_sampled_follower_new_v1(
    states: *const f64,
    count: u32,
    gains: *const f64,
    latency_s: f64,
    max_velocity_mps: f64,
    max_angular_velocity_rad_s: f64,
) -> *mut c_void {
    clear_last_error();
    let align = std::mem::align_of::<f64>();
    if states.is_null() || gains.is_null() {
        set_last_error("tempo_test_sampled_follower_new_v1: null states or gains");
        return std::ptr::null_mut();
    }
    if (states as usize) % align != 0 || (gains as usize) % align != 0 {
        set_last_error("tempo_test_sampled_follower_new_v1: misaligned states or gains");
        return std::ptr::null_mut();
    }
    let values = (count as usize).checked_mul(crate::sampled_follower::STATE_VALUES);
    let fits = values
        .and_then(|values| values.checked_mul(std::mem::size_of::<f64>()))
        .is_some_and(|bytes| bytes <= isize::MAX as usize);
    let Some(values) = values.filter(|values| *values > 0 && fits) else {
        set_last_error(format!(
            "tempo_test_sampled_follower_new_v1: {count} recorded states is not a readable count"
        ));
        return std::ptr::null_mut();
    };
    match catch_unwind(AssertUnwindSafe(|| {
        let states = std::slice::from_raw_parts(states, values);
        let gains = &*(gains as *const [f64; 6]);
        crate::sampled_follower::sampled_follower(
            states,
            gains,
            latency_s,
            max_velocity_mps,
            max_angular_velocity_rad_s,
        )
    })) {
        Ok(Ok(follower)) => Box::into_raw(Box::new(follower)) as *mut c_void,
        Ok(Err(reason)) => {
            set_last_error(format!("tempo_test_sampled_follower_new_v1: {reason}"));
            std::ptr::null_mut()
        }
        Err(payload) => {
            set_last_error(format!(
                "panic in tempo_test_sampled_follower_new_v1: {}",
                panic_payload_text(payload.as_ref())
            ));
            std::ptr::null_mut()
        }
    }
}

/// Test-only: one tick of a [`tempo_test_sampled_follower_new_v1`] handle
/// at `now_s` on the reference's clock for a robot at `(x_m, y_m,
/// heading_rad)`. Writes the robot-frame command `[vx, vy, omega]` to `out`
/// and returns 1, or returns 0 with the reason in `tempo_last_error` and
/// writes nothing for a null handle or `out`, or a panic.
///
/// # Safety
/// `handle` must be null or a live, exclusively accessed handle from
/// [`tempo_test_sampled_follower_new_v1`], and `out` must be null or point
/// to three writable doubles.
#[doc(hidden)]
#[no_mangle]
pub unsafe extern "C" fn tempo_test_sampled_follower_tick_v1(
    handle: *mut c_void,
    x_m: f64,
    y_m: f64,
    heading_rad: f64,
    now_s: f64,
    out: *mut f64,
) -> u8 {
    clear_last_error();
    if handle.is_null() || out.is_null() {
        set_last_error("tempo_test_sampled_follower_tick_v1: null handle or out");
        return 0;
    }
    let follower = &mut *(handle as *mut crate::follower::TrajectoryFollower);
    match catch_unwind(AssertUnwindSafe(|| {
        follower.tick(Pose2d::new(x_m, y_m, heading_rad), now_s)
    })) {
        Ok(speeds) => {
            *out = speeds.vx_mps;
            *out.add(1) = speeds.vy_mps;
            *out.add(2) = speeds.omega_rad_ps;
            1
        }
        Err(payload) => {
            set_last_error(format!(
                "panic in tempo_test_sampled_follower_tick_v1: {}",
                panic_payload_text(payload.as_ref())
            ));
            0
        }
    }
}

/// Test-only: free a [`tempo_test_sampled_follower_new_v1`] handle. A panic
/// while dropping it sets `tempo_last_error`.
///
/// # Safety
/// `handle` must be null or a live handle that is not used afterwards.
#[doc(hidden)]
#[no_mangle]
pub unsafe extern "C" fn tempo_test_sampled_follower_free_v1(handle: *mut c_void) {
    if handle.is_null() {
        return;
    }
    if let Err(payload) = catch_unwind(AssertUnwindSafe(|| {
        drop(Box::from_raw(
            handle as *mut crate::follower::TrajectoryFollower,
        ));
    })) {
        set_last_error(format!(
            "panic in tempo_test_sampled_follower_free_v1: {}",
            panic_payload_text(payload.as_ref())
        ));
    }
}
// END TEMPO SAMPLED-FOLLOWER ADDITIVE BOUNDARY

// BEGIN TEMPO DISTANCE-FRACTION ADDITIVE BOUNDARY
/// The fraction of the replanner's drive the robot at (`x_m`, `y_m`) has
/// covered, measured along the planned path from the robot's foot point: 0
/// leaving the previous waypoint, 1 arriving. After a replan it reads
/// against the new plan and keeps the distance already covered
/// ([`Replanner::leg_distance_fraction`]). A host evaluating reactive aims
/// beside a replanner reads `from(fraction)` on this basis, as the auto
/// runtime does. Returns NaN and sets `tempo_last_error` on a null handle, a
/// non-finite input or a panic.
///
/// # Safety
///
/// `ptr` must be null or a valid Replanner handle from `tempo_replanner_new`
/// (or a sibling constructor), not used by another thread during the call.
#[no_mangle]
pub unsafe extern "C" fn tempo_replanner_leg_distance_fraction_v1(
    ptr: *mut c_void,
    x_m: f64,
    y_m: f64,
    now_s: f64,
) -> f64 {
    clear_last_error();
    let result = catch_unwind(AssertUnwindSafe(|| {
        if ptr.is_null() {
            return Err("ptr is null".to_string());
        }
        if !x_m.is_finite() || !y_m.is_finite() || !now_s.is_finite() {
            return Err(format!(
                "pose and clock must be finite; got ({x_m}, {y_m}) at {now_s} s"
            ));
        }
        let replanner = &mut *(ptr as *mut Replanner);
        Ok(replanner.leg_distance_fraction(Pose2d::new(x_m, y_m, 0.0), now_s))
    }));
    match result {
        Ok(Ok(fraction)) => fraction,
        Ok(Err(msg)) => {
            set_last_error(msg);
            f64::NAN
        }
        Err(payload) => {
            set_last_error(format!(
                "panic in tempo_replanner_leg_distance_fraction_v1: {}",
                panic_payload_text(payload.as_ref())
            ));
            f64::NAN
        }
    }
}
// END TEMPO DISTANCE-FRACTION ADDITIVE BOUNDARY

// BEGIN TEMPO LOGGING ADDITIVE BOUNDARY
/// How many f64 slots the per-tick frame of `tempo_auto_log_v1` holds.
pub const TEMPO_AUTO_LOG_FRAME_LEN: u32 = crate::auto_log::FRAME_SLOTS as u32;

/// How many f64 slots one event of `tempo_auto_log_v1` takes.
pub const TEMPO_AUTO_LOG_EVENT_LEN: u32 = crate::auto_log::EVENT_SLOTS as u32;

/// Turn on exactly the logging items in `mask`, one bit per item in the order
/// of `tests/fixtures/api/logging.json`. The runtime computes and queues only
/// the items whose bit is set; with a mask of 0, the default, it computes
/// none. Turning an event item off drops its queued events. Returns 0, or -1
/// with the error slot set on a null handle or a panic.
///
/// # Safety
/// `ptr` must be a live, exclusively accessed handle from `tempo_auto_new`,
/// or null.
#[no_mangle]
pub unsafe extern "C" fn tempo_auto_set_log_mask(ptr: *mut c_void, mask: u32) -> i32 {
    clear_last_error();
    if ptr.is_null() {
        set_last_error("auto handle is null");
        return -1;
    }
    let handle = &mut *(ptr as *mut AutoHandle);
    match catch_unwind(AssertUnwindSafe(|| handle.runtime.set_log_mask(mask))) {
        Ok(()) => 0,
        Err(payload) => {
            set_last_error(format!(
                "panic in tempo_auto_set_log_mask: {}",
                panic_payload_text(payload.as_ref())
            ));
            -1
        }
    }
}

/// The logging items of the runtime behind `ptr`: the per-tick frame at
/// `now_s` in up to `frame_cap` slots of `out_frame`, then the queued events,
/// oldest first, taken off the queue as they are written.
///
/// Frame slots, NaN where the item is off:
///
/// - 0: events still queued after this call
/// - 1 to 4: planned pose: 1 and `[x, y, heading]`, or 0 while not driving
/// - 5 to 8: target: 1 and the current leg's `[x, y, heading]`, or 0 with
///   no current leg. The heading is the leg's end heading, else the planned
///   heading, else NaN.
/// - 9 to 12: error: 1 and the planned pose seen from the robot,
///   `[x, y, rotation]` in the robot frame (WPILib's
///   `plannedPose.minus(robotPose)`), or 0 while not driving
/// - 13 to 16: planned speeds: 1 and `[vx, vy, omega]`, robot-relative,
///   rotated by the robot's measured heading; 1 and zeros while the runtime
///   holds the chassis at rest (no plan yet, blocking commands, a wait, the
///   route ended); 0 while a leg's `arriveWith` command drives
/// - 17: the wall time of the last tick, seconds
/// - 18: planning jobs not yet finished
/// - 19: seconds the current leg has held at rest for its plan
/// - 20: events this runtime dropped because its queue was full
///
/// Each event takes `TEMPO_AUTO_LOG_EVENT_LEN` slots of `out_events`:
/// `[kind, leg, a, b, c, d, e, text bytes]`, by kind:
///
/// - 1 replan: a reason code, b 1 when its plan installed, c the tracking
///   error that asked for it (m; NaN for a forced replan)
/// - 2 give-up: a cause code, b to d the pose `[x, y, heading]`, NaN where
///   none was known
/// - 3 arrival: a 1 when the robot ended inside the leg's tolerance, b the
///   distance from the target (m), c the heading error (rad; NaN for a leg
///   with no end heading)
/// - 4 rotation: a the aim that took over the heading, b that heading (rad)
/// - 5 warning: leg NaN, a the warning code; its text bytes follow the
///   previous events' in `out_text`, UTF-8 with no terminator. A warning
///   longer than all of `text_cap` is cut, at a character boundary, to fit.
///
/// The codes are those of `tests/fixtures/api/logging.json`. Events are
/// written while one fits both `event_cap` and what is left of `text_cap`;
/// the rest stay queued for the next call, which slot 0 counts. Returns the
/// events written, or -1 with the error slot set on a null handle, a null
/// buffer with a nonzero capacity, or a panic.
///
/// # Safety
/// `ptr` must be a live, exclusively accessed handle from `tempo_auto_new`,
/// or null; each buffer must be valid for its capacity in writes (f64 for
/// `out_frame`, `TEMPO_AUTO_LOG_EVENT_LEN * event_cap` f64 for `out_events`,
/// bytes for `out_text`), or null with that capacity 0.
#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub unsafe extern "C" fn tempo_auto_log_v1(
    ptr: *mut c_void,
    now_s: f64,
    out_frame: *mut f64,
    frame_cap: u32,
    out_events: *mut f64,
    event_cap: u32,
    out_text: *mut u8,
    text_cap: u32,
) -> i32 {
    clear_last_error();
    if ptr.is_null() {
        set_last_error("auto handle is null");
        return -1;
    }
    if (out_frame.is_null() && frame_cap > 0)
        || (out_events.is_null() && event_cap > 0)
        || (out_text.is_null() && text_cap > 0)
    {
        set_last_error("a log buffer is null with a nonzero capacity");
        return -1;
    }
    let handle = &mut *(ptr as *mut AutoHandle);
    let result = catch_unwind(AssertUnwindSafe(|| {
        let runtime = &mut handle.runtime;
        let events: &mut [f64] = if event_cap == 0 {
            &mut []
        } else {
            std::slice::from_raw_parts_mut(
                out_events,
                event_cap as usize * crate::auto_log::EVENT_SLOTS,
            )
        };
        let text: &mut [u8] = if text_cap == 0 {
            &mut []
        } else {
            std::slice::from_raw_parts_mut(out_text, text_cap as usize)
        };
        let written = runtime.log_events().drain_into(events, text);
        if frame_cap > 0 {
            let frame = runtime.log_frame(now_s);
            let n = frame.len().min(frame_cap as usize);
            std::slice::from_raw_parts_mut(out_frame, n).copy_from_slice(&frame[..n]);
        }
        written as i32
    }));
    result.unwrap_or_else(|payload| {
        set_last_error(format!(
            "panic in tempo_auto_log_v1: {}",
            panic_payload_text(payload.as_ref())
        ));
        -1
    })
}

/// The zones the current leg's plan was made around, in the runtime frame:
/// the pack's obstacles, the avoid zones the route's mask keeps the plan
/// out of, the obstacles the route added, the leg's keep-in regions and the
/// pack's terrain. Writes `out_sizes[0]`, the f64 slots the zones take, and
/// `out_sizes[1]`, the bytes their names take. When both fit `points_cap`
/// and `names_cap`, it writes each zone to `out_points` as `[kind code,
/// corners, x0, y0, x1, y1, ...]`, and the names to `out_names` in the same
/// order, UTF-8, each followed by a newline. Returns the zone count, or -1
/// with the error slot set on a null handle or `out_sizes`, or a panic. A
/// caller whose buffers were short calls again with the sizes written.
///
/// # Safety
/// `ptr` must be a live handle from `tempo_auto_new`, or null; `out_sizes`
/// must point to two writable `u32`s; `out_points` must be valid for
/// `points_cap` f64 writes and `out_names` for `names_cap` bytes, or null
/// with that capacity 0.
#[no_mangle]
pub unsafe extern "C" fn tempo_auto_log_zones_v1(
    ptr: *mut c_void,
    out_points: *mut f64,
    points_cap: u32,
    out_names: *mut u8,
    names_cap: u32,
    out_sizes: *mut u32,
) -> i32 {
    clear_last_error();
    if ptr.is_null() {
        set_last_error("auto handle is null");
        return -1;
    }
    if out_sizes.is_null()
        || (out_points.is_null() && points_cap > 0)
        || (out_names.is_null() && names_cap > 0)
    {
        set_last_error("a zone buffer is null");
        return -1;
    }
    let handle = &*(ptr as *const AutoHandle);
    let result = catch_unwind(AssertUnwindSafe(|| {
        let zones = handle.runtime.zones_in_use();
        let slots: usize = zones.iter().map(|zone| 2 + 2 * zone.points.len()).sum();
        let bytes: usize = zones.iter().map(|zone| zone.name.len() + 1).sum();
        *out_sizes = u32::try_from(slots).unwrap_or(u32::MAX);
        *out_sizes.add(1) = u32::try_from(bytes).unwrap_or(u32::MAX);
        // with no zones nothing is written, so a probe with null buffers is never read
        if !zones.is_empty() && slots <= points_cap as usize && bytes <= names_cap as usize {
            let points = std::slice::from_raw_parts_mut(out_points, slots);
            let names = std::slice::from_raw_parts_mut(out_names, bytes);
            let (mut p, mut n) = (0usize, 0usize);
            for zone in &zones {
                points[p] = f64::from(zone.kind.code());
                points[p + 1] = zone.points.len() as f64;
                p += 2;
                for corner in &zone.points {
                    points[p] = corner.x_m;
                    points[p + 1] = corner.y_m;
                    p += 2;
                }
                names[n..n + zone.name.len()].copy_from_slice(zone.name.as_bytes());
                n += zone.name.len();
                names[n] = b'\n';
                n += 1;
            }
        }
        i32::try_from(zones.len()).unwrap_or(i32::MAX)
    }));
    result.unwrap_or_else(|payload| {
        set_last_error(format!(
            "panic in tempo_auto_log_zones_v1: {}",
            panic_payload_text(payload.as_ref())
        ));
        -1
    })
}
// END TEMPO LOGGING ADDITIVE BOUNDARY

// BEGIN TEMPO CALIBRATION ADDITIVE BOUNDARY
// Calibration routines ([`crate::calibration`]): a binding makes one from
// `tempo.calibration-settings/v1`, ticks it every control loop with the pose,
// the measured robot-relative speeds and the wheel positions it has, sends the
// command it returns, and reads the result and report as text.

/// Copy `text` into `buf` when it fits in `capacity` bytes; returns its
/// length, or -1 with the error slot set where it exceeds an i32.
unsafe fn calibration_text_out(text: &str, buf: *mut u8, capacity: u32) -> i32 {
    let Ok(length) = i32::try_from(text.len()) else {
        set_last_error("calibration text is longer than an i32 length");
        return -1;
    };
    if !buf.is_null() && text.len() <= capacity as usize {
        std::ptr::copy_nonoverlapping(text.as_ptr(), buf, text.len());
    }
    length
}

/// Make a calibration from `tempo.calibration-settings/v1` UTF-8 JSON of
/// `len` bytes. Null with the reason in the error slot on bad settings or a
/// panic. Free it with `tempo_calibration_free_v1`.
///
/// # Safety
/// `json` points at `len` readable bytes.
#[no_mangle]
pub unsafe extern "C" fn tempo_calibration_new_v1(json: *const u8, len: u32) -> *mut c_void {
    clear_last_error();
    if json.is_null() {
        set_last_error("calibration settings json is null");
        return std::ptr::null_mut();
    }
    let result = catch_unwind(AssertUnwindSafe(|| -> Result<*mut c_void, String> {
        let bytes = std::slice::from_raw_parts(json, len as usize);
        let text = std::str::from_utf8(bytes)
            .map_err(|e| format!("calibration settings json is not UTF-8: {e}"))?;
        let settings = crate::calibration::CalibrationSettings::from_json(text)?;
        let calibration = crate::calibration::Calibration::new(settings);
        Ok(Box::into_raw(Box::new(calibration)) as *mut c_void)
    }));
    match result {
        Ok(Ok(ptr)) => ptr,
        Ok(Err(message)) => {
            set_last_error(message);
            std::ptr::null_mut()
        }
        Err(_) => {
            set_last_error("panic in tempo_calibration_new_v1");
            std::ptr::null_mut()
        }
    }
}

/// Release a calibration; null is harmless.
///
/// # Safety
/// `calibration` is null or an unfreed handle from `tempo_calibration_new_v1`.
#[no_mangle]
pub unsafe extern "C" fn tempo_calibration_free_v1(calibration: *mut c_void) {
    if calibration.is_null() {
        return;
    }
    let _ = catch_unwind(AssertUnwindSafe(|| {
        drop(Box::from_raw(
            calibration as *mut crate::calibration::Calibration,
        ));
    }));
}

/// One control loop at `t_s` (s) with the robot at `pose` `[x, y, heading]`
/// (m, rad). `measured` is null or the drivetrain's measured robot-relative
/// `[vx, vy, omega]`, a NaN component reporting none; `wheels` is null or
/// `wheel_count` drive wheel positions (rad). Writes the robot-relative
/// command `[vx, vy, omega]` to `out` (zero once the calibration is not
/// running) and returns 0 while it runs, 1 once it finished, 2 once it
/// stopped early, -1 with the error slot set on a null handle or output, or
/// a panic (which writes zero).
///
/// # Safety
/// `calibration` is a live handle; `pose` and `out` point at 3 doubles,
/// `measured` at 3 or null, `wheels` at `wheel_count` or null.
#[no_mangle]
pub unsafe extern "C" fn tempo_calibration_tick_v1(
    calibration: *mut c_void,
    t_s: f64,
    pose: *const f64,
    measured: *const f64,
    wheels: *const f64,
    wheel_count: u32,
    out: *mut f64,
) -> i32 {
    clear_last_error();
    if calibration.is_null() || pose.is_null() || out.is_null() {
        set_last_error("calibration handle, pose or output buffer is null");
        return -1;
    }
    std::ptr::write_bytes(out, 0, 3);
    let calibration = &mut *(calibration as *mut crate::calibration::Calibration);
    let pose = std::slice::from_raw_parts(pose, 3);
    let measured = (!measured.is_null()).then(|| {
        let m = std::slice::from_raw_parts(measured, 3);
        crate::follower::ChassisSpeeds {
            vx_mps: m[0],
            vy_mps: m[1],
            omega_rad_ps: m[2],
        }
    });
    let wheels = (!wheels.is_null() && wheel_count > 0)
        .then(|| std::slice::from_raw_parts(wheels, wheel_count as usize));
    let result = catch_unwind(AssertUnwindSafe(|| {
        let command = calibration.tick(
            t_s,
            crate::field::Pose2d {
                x_m: pose[0],
                y_m: pose[1],
                theta_rad: pose[2],
            },
            measured,
            wheels,
        );
        let status = match calibration.status() {
            crate::calibration::Status::Running => 0,
            crate::calibration::Status::Finished => 1,
            crate::calibration::Status::Stopped(_) => 2,
        };
        (command, status)
    }));
    match result {
        Ok((command, status)) => {
            *out = command.vx_mps;
            *out.add(1) = command.vy_mps;
            *out.add(2) = command.omega_rad_ps;
            status
        }
        Err(_) => {
            set_last_error("panic in tempo_calibration_tick_v1");
            -1
        }
    }
}

/// Stop a running calibration, as on disable, with `reason` (UTF-8, `len`
/// bytes; null for a plain stop). Returns 0, or -1 with the error slot set on
/// a null handle or a panic.
///
/// # Safety
/// `calibration` is a live handle; `reason` points at `len` bytes or is null.
#[no_mangle]
pub unsafe extern "C" fn tempo_calibration_stop_v1(
    calibration: *mut c_void,
    reason: *const u8,
    len: u32,
) -> i32 {
    clear_last_error();
    if calibration.is_null() {
        set_last_error("calibration handle is null");
        return -1;
    }
    let calibration = &mut *(calibration as *mut crate::calibration::Calibration);
    let reason = if reason.is_null() {
        "it was stopped".to_string()
    } else {
        String::from_utf8_lossy(std::slice::from_raw_parts(reason, len as usize)).into_owned()
    };
    match catch_unwind(AssertUnwindSafe(|| calibration.stop(&reason))) {
        Ok(()) => 0,
        Err(_) => {
            set_last_error("panic in tempo_calibration_stop_v1");
            -1
        }
    }
}

/// Record whether the binding wrote the merged result to the saved file:
/// `saved` nonzero where it did, zero where it could not, with `why` (UTF-8,
/// `len` bytes, or null) the reason. The report then says which. Returns 0,
/// or -1 with the error slot set on a null handle or a panic.
///
/// # Safety
/// `calibration` is a live handle; `why` points at `len` bytes or is null.
#[no_mangle]
pub unsafe extern "C" fn tempo_calibration_saved_v1(
    calibration: *mut c_void,
    saved: u8,
    why: *const u8,
    len: u32,
) -> i32 {
    clear_last_error();
    if calibration.is_null() {
        set_last_error("calibration handle is null");
        return -1;
    }
    let calibration = &mut *(calibration as *mut crate::calibration::Calibration);
    let outcome = if saved != 0 {
        Ok(())
    } else if why.is_null() {
        Err("the write failed".to_string())
    } else {
        Err(String::from_utf8_lossy(std::slice::from_raw_parts(why, len as usize)).into_owned())
    };
    match catch_unwind(AssertUnwindSafe(|| calibration.saved(outcome))) {
        Ok(()) => 0,
        Err(_) => {
            set_last_error("panic in tempo_calibration_saved_v1");
            -1
        }
    }
}

/// Write a calibration's text to `buf` when it fits in `capacity` bytes and
/// return its length (call again with a larger buffer when it did not fit):
/// `what` 0 is the result (`tempo.calibration/v1` JSON), 1 the printed report
/// with its config line in `language` (0 Java, 1 Python, 2 C++), 2 the name
/// of the routine running (empty before the first and after the last). -1
/// with the error slot set on a null handle, an unknown `what` or a panic.
///
/// # Safety
/// `calibration` is a live handle; `buf` points at `capacity` writable bytes
/// or is null.
#[no_mangle]
pub unsafe extern "C" fn tempo_calibration_text_v1(
    calibration: *const c_void,
    what: u8,
    language: u8,
    buf: *mut u8,
    capacity: u32,
) -> i32 {
    clear_last_error();
    if calibration.is_null() {
        set_last_error("calibration handle is null");
        return -1;
    }
    let calibration = &*(calibration as *const crate::calibration::Calibration);
    let language = match language {
        1 => "python",
        2 => "cpp",
        _ => "java",
    };
    let text = catch_unwind(AssertUnwindSafe(|| match what {
        0 => serde_json::to_string(calibration.result()).map_err(|e| e.to_string()),
        1 => Ok(calibration.report(language)),
        2 => Ok(calibration
            .routine()
            .map_or(String::new(), |routine| routine.name().to_string())),
        _ => Err(format!("unknown calibration text {what}")),
    }));
    match text {
        Ok(Ok(text)) => calibration_text_out(&text, buf, capacity),
        Ok(Err(message)) => {
            set_last_error(message);
            -1
        }
        Err(_) => {
            set_last_error("panic in tempo_calibration_text_v1");
            -1
        }
    }
}

/// The result to save: a calibration's result (`tempo.calibration/v1`
/// JSON) with the readings of `previous` (the saved result, UTF-8 of `len`
/// bytes, or null) kept where this run measured nothing, written to `buf`
/// when it fits in `capacity` bytes; returns its length, -1 with the error
/// slot set on a null handle or a panic.
///
/// # Safety
/// `calibration` is a live handle; `previous` points at `len` bytes or is
/// null; `buf` points at `capacity` writable bytes or is null.
#[no_mangle]
pub unsafe extern "C" fn tempo_calibration_merged_v1(
    calibration: *const c_void,
    previous: *const u8,
    len: u32,
    buf: *mut u8,
    capacity: u32,
) -> i32 {
    clear_last_error();
    if calibration.is_null() {
        set_last_error("calibration handle is null");
        return -1;
    }
    let calibration = &*(calibration as *const crate::calibration::Calibration);
    let previous = if previous.is_null() {
        String::new()
    } else {
        String::from_utf8_lossy(std::slice::from_raw_parts(previous, len as usize)).into_owned()
    };
    match catch_unwind(AssertUnwindSafe(|| {
        serde_json::to_string(&calibration.merged(&previous)).map_err(|e| e.to_string())
    })) {
        Ok(Ok(text)) => calibration_text_out(&text, buf, capacity),
        Ok(Err(message)) => {
            set_last_error(message);
            -1
        }
        Err(_) => {
            set_last_error("panic in tempo_calibration_merged_v1");
            -1
        }
    }
}

/// The warning where a configuration's measured limits differ from its drive
/// model, written to `buf` when it fits in `capacity` bytes; returns its
/// length, 0 with no warning, -1 with the error slot set on a null handle or
/// a panic.
///
/// # Safety
/// `config` is a live handle from `tempo_config_new_v1`; `buf` points at
/// `capacity` writable bytes or is null.
#[no_mangle]
pub unsafe extern "C" fn tempo_config_measured_warning_v1(
    config: *const c_void,
    buf: *mut u8,
    capacity: u32,
) -> i32 {
    clear_last_error();
    if config.is_null() {
        set_last_error("config handle is null");
        return -1;
    }
    let config = &*(config as *const crate::drive_model::ResolvedConfig);
    match catch_unwind(AssertUnwindSafe(|| {
        config.measured_warning().unwrap_or("").to_string()
    })) {
        Ok(text) => calibration_text_out(&text, buf, capacity),
        Err(_) => {
            set_last_error("panic in tempo_config_measured_warning_v1");
            -1
        }
    }
}
// END TEMPO CALIBRATION ADDITIVE BOUNDARY

// Tests
//
// these exercise the C ABI exactly as Java would: load a pack, construct
// a replanner, tick it, free everything. If these pass, the ABI is wired
// correctly end-to-end.

#[cfg(test)]
mod tests {
    use super::*;
    use std::ffi::CStr;

    fn minimal_pack_toml() -> &'static str {
        r#"
[meta]
name = "Test"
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
"#
    }

    fn default_config(pack: *mut c_void) -> CReplannerConfig {
        CReplannerConfig {
            pack,
            alliance: 2, // Neutral
            robot_radius_m: 0.4,
            footprint_vertices_ptr: std::ptr::null(),
            footprint_vertex_count: 0,
            extension: CRobotExtension {
                front_m: 0.0,
                back_m: 0.0,
                left_m: 0.0,
                right_m: 0.0,
            },
            constraints: CTrajectoryConstraints {
                max_velocity_mps: 5.0,
                max_acceleration_mps2: 2.0,
                max_centripetal_mps2: 8.1,
                start_velocity_mps: 0.0,
                end_velocity_mps: 0.0,
                max_steer_rate_radps: 0.0,
            },
            gains: CFollowerGains {
                kp_xy: 3.0,
                ki_xy: 0.0,
                kd_xy: 0.1,
                kp_theta: 4.0,
                ki_theta: 0.0,
                kd_theta: 0.1,
            },
            start_heading_rad: 0.0,
            face_travel: 0,
            rotation_keyframes_ptr: std::ptr::null(),
            rotation_keyframe_count: 0,
            end_position: CPoint2d {
                x_m: 10.0,
                y_m: 5.0,
            },
            settings: CReplanSettings {
                enabled: 1,
                tracking_error_threshold_m: 0.25,
                min_interval_s: 0.1,
                blend_duration_s: 0.25,
                async_replan: 0,
                mode: 0,
            },
            start_pose: CPose2d {
                x_m: 2.0,
                y_m: 5.0,
                heading_rad: 0.0,
            },
            start_time_s: 0.0,
            avoid_zone_mask: 0,
            extra_rects_ptr: std::ptr::null(),
            extra_rect_count: 0,
            extra_circles_ptr: std::ptr::null(),
            extra_circle_count: 0,
            keep_in_rects_ptr: std::ptr::null(),
            keep_in_rect_count: 0,
            keep_in_circles_ptr: std::ptr::null(),
            keep_in_circle_count: 0,
            cross_order_ptr: std::ptr::null(),
            cross_order_count: 0,
            terrain_cross_speed_ptr: std::ptr::null(),
            terrain_cross_speed_count: 0,
            follower_kind: 0,
            lookahead_m: 0.0,
            track_m: 0.6,
            curve_mode: 0,
            max_angular_velocity_rad_s: 0.0,
            follower_latency_s: 0.0,
        }
    }

    #[test]
    fn obstacle_margin_constructor_validates_and_changes_clearance() {
        let toml = r#"
[meta]
name = "Margin"
year = 2026
version = 1
[field]
lengthM = 20.0
widthM = 20.0
origin = "alwaysBlue"
symmetry = "none"
[[obstacles]]
id = "block"
shape = "rectangle"
minM = [5.0, 4.0]
maxM = [6.0, 6.0]
alliance = "neutral"
"#;
        unsafe {
            let pack = tempo_load_pack(toml.as_ptr(), toml.len() as u32);
            assert!(!pack.is_null());
            let config = default_config(pack);
            let make = |margin| {
                tempo_replanner_new_with_margin_v1(
                    &config,
                    std::ptr::null(),
                    std::ptr::null(),
                    0,
                    std::ptr::null(),
                    0,
                    0.0,
                    margin,
                )
            };
            for invalid in [-0.1, f64::NAN, f64::INFINITY] {
                assert!(make(invalid).is_null());
                assert!(CStr::from_ptr(tempo_last_error())
                    .to_str()
                    .unwrap()
                    .contains("obstacle_margin_m"));
            }
            let legacy = tempo_replanner_new(&config);
            let default = make(crate::clearance_margin::DEFAULT_MARGIN_M);
            let zero = make(0.0);
            assert!(!legacy.is_null() && !default.is_null() && !zero.is_null());
            let duration = |p| {
                (&*(p as *const Replanner))
                    .follower_trajectory()
                    .duration_s()
            };
            assert_eq!(duration(legacy).to_bits(), duration(default).to_bits());
            assert_ne!(duration(zero).to_bits(), duration(default).to_bits());
            for handle in [legacy, default, zero] {
                tempo_replanner_free(handle);
            }
            tempo_free_pack(pack);
        }
    }

    /// `tests/fixtures/api/replanMode.json`: each mode's `CReplanSettings`
    /// code maps to it, a zeroed struct is the default mode, and
    /// `tempo_replanner_new` refuses a code no mode has.
    #[test]
    fn replan_mode_codes_match_the_shared_fixture() {
        let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
        let fixture: serde_json::Value = serde_json::from_str(
            &std::fs::read_to_string(root.join("tests/fixtures/api/replanMode.json")).unwrap(),
        )
        .unwrap();
        let toml = minimal_pack_toml();
        unsafe {
            let pack = tempo_load_pack(toml.as_ptr(), toml.len() as u32);
            let mut config = default_config(pack);
            for entry in fixture["modes"].as_array().unwrap() {
                let code = entry["code"].as_u64().unwrap() as u8;
                let mode = ReplanMode::from_code(code).unwrap();
                assert_eq!(mode.code(), code);
                let json = entry["json"].as_str().unwrap_or(mode.json_name());
                assert_eq!(ReplanMode::from_json_name(json), Some(mode));
                config.settings.mode = code;
                assert_eq!(ReplanSettings::from(config.settings).mode, mode);
                let handle = tempo_replanner_new(&config);
                assert!(!handle.is_null());
                tempo_replanner_free(handle);
            }
            let default = fixture["default"].as_str().unwrap();
            assert_eq!(
                ReplanSettings::default().mode,
                ReplanMode::from_json_name(default).unwrap()
            );
            config.settings.mode = 0;
            assert_eq!(
                ReplanSettings::from(config.settings).mode,
                ReplanSettings::default().mode
            );
            config.settings.mode = 2;
            assert!(tempo_replanner_new(&config).is_null());
            let said = CStr::from_ptr(tempo_last_error()).to_str().unwrap();
            assert!(
                said.contains(fixture["invalidCode"].as_str().unwrap()),
                "{said}"
            );
            tempo_free_pack(pack);
        }
    }

    #[test]
    fn angular_acceleration_constructor_profiles_the_initial_plan() {
        let toml = minimal_pack_toml();
        unsafe {
            let pack = tempo_load_pack(toml.as_ptr(), toml.len() as u32);
            let mut config = default_config(pack);
            config.end_position = CPoint2d { x_m: 2.0, y_m: 5.0 };
            config.max_angular_velocity_rad_s = 1.0;
            config.settings.enabled = 0;
            let frame = CRotationKeyframe {
                at_fraction: 1.0,
                angle_rad: std::f64::consts::FRAC_PI_2,
                max_turn_rate_rad_s: f64::NAN,
            };
            config.rotation_keyframes_ptr = &frame;
            config.rotation_keyframe_count = 1;
            let make = |alpha| {
                tempo_replanner_new_with_angular_acceleration(
                    &config,
                    std::ptr::null(),
                    std::ptr::null(),
                    0,
                    std::ptr::null(),
                    0,
                    alpha,
                )
            };
            for invalid in [-1.0, f64::NAN, f64::NEG_INFINITY] {
                assert!(make(invalid).is_null());
            }
            let handle = make(2.0);
            assert!(!handle.is_null());
            let replanner = &*(handle as *const Replanner);
            let duration = replanner.follower_trajectory().duration_s();
            // the quarter turn reaches 1 rad/s at 2 rad/s^2 and cruises there
            assert!(duration >= std::f64::consts::FRAC_PI_2 + 0.5 - 1e-9);
            let dt = duration / 2000.0;
            let headings: Vec<_> = (0..=2000)
                .map(|i| replanner.target_state(i as f64 * dt).target_heading_rad)
                .collect();
            for angles in headings.windows(3) {
                let first = crate::field::wrap_pi(angles[1] - angles[0]) / dt;
                let second = crate::field::wrap_pi(angles[2] - angles[1]) / dt;
                assert!(first.abs() <= 1.0 + 1e-7);
                assert!((second - first).abs() / dt <= 2.0 + 1e-6);
            }
            assert!((headings[2000] - frame.angle_rad).abs() < 1e-9);
            tempo_replanner_free(handle);
            tempo_free_pack(pack);
        }
    }

    // BEGIN TEMPO CUSTOM-CONTROL ADDITIVE BOUNDARY
    #[test]
    fn custom_reference_tracks_replans_rebases_overrides_and_refused_ticks() {
        let toml = minimal_pack_toml();
        unsafe {
            let pack = tempo_load_pack(toml.as_ptr(), toml.len() as u32);
            let config = default_config(pack);
            let handle = tempo_replanner_new(&config);
            assert!(!handle.is_null());
            let mut out = [9.0; 7];
            assert_eq!(
                tempo_replanner_control_reference(handle, 0.0, out.as_mut_ptr()),
                0
            );
            assert_eq!(out, [0.0; 7]);
            tempo_replanner_compute(handle, config.start_pose, 0.0, 1.2);
            assert_eq!(
                tempo_replanner_control_reference(handle, 0.0, out.as_mut_ptr()),
                1
            );
            assert_eq!(out[2], 1.2);
            assert_eq!(out[5], 0.0);
            let revision = out[6];
            let jump = CPose2d {
                y_m: 7.0,
                ..config.start_pose
            };
            tempo_replanner_compute(handle, jump, 0.02, f64::NAN);
            assert_eq!(
                tempo_replanner_control_reference(handle, 0.02, out.as_mut_ptr()),
                1
            );
            assert_ne!(revision, out[6]);
            let revision = out[6];
            tempo_replanner_rebase_time(handle, 10.0);
            assert_eq!(
                tempo_replanner_control_reference(handle, 10.0, out.as_mut_ptr()),
                0
            );
            tempo_replanner_compute(handle, jump, 10.0, f64::NAN);
            assert_eq!(
                tempo_replanner_control_reference(handle, 10.0, out.as_mut_ptr()),
                1
            );
            assert_ne!(revision, out[6]);
            assert_eq!(
                tempo_replanner_control_reference(handle, 10.02, out.as_mut_ptr()),
                0
            );
            tempo_replanner_compute(handle, jump, f64::NAN, f64::NAN);
            assert_eq!(
                tempo_replanner_control_reference(handle, 10.0, out.as_mut_ptr()),
                0
            );
            assert_eq!(
                tempo_replanner_control_reference(std::ptr::null(), 0.0, out.as_mut_ptr()),
                -1
            );
            assert_eq!(
                tempo_replanner_control_reference(handle, 0.0, std::ptr::null_mut()),
                -1
            );
            assert_eq!(
                tempo_auto_control_reference(std::ptr::null(), 0.0, out.as_mut_ptr()),
                -1
            );
            tempo_replanner_free(handle);
            tempo_free_pack(pack);
        }
    }

    // END TEMPO CUSTOM-CONTROL ADDITIVE BOUNDARY

    #[test]
    fn targeted_constructor_validates_metadata_before_planning() {
        let toml = b"[meta]\nname=\"T\"\nyear=2026\nversion=1\n[field]\nlengthM=20.0\nwidthM=20.0\norigin=\"alwaysBlue\"\nsymmetry=\"none\"\n[[terrain]]\nid=\"bump\"\nshape=\"rectangle\"\nminM=[5.0,4.0]\nmaxM=[7.0,6.0]\nalliance=\"neutral\"\n";
        let pack = unsafe { tempo_load_pack(toml.as_ptr(), toml.len() as u32) };
        assert!(!pack.is_null());
        let crossings = [CCrossing {
            terrain_index: 0,
            allowance_m: 0.0,
        }; 2];
        let mut config = default_config(pack);
        config.cross_order_ptr = crossings.as_ptr();
        config.cross_order_count = 1;
        let target = CCrossingTarget {
            crossing_index: 0,
            target_x_m: 6.0,
            target_y_m: 5.0,
            heading_rad: f64::NAN,
        };
        crate::replanner::reset_plan_route_count();
        let handle = unsafe {
            tempo_replanner_new_targeted(&config, std::ptr::null(), std::ptr::null(), 0, &target, 1)
        };
        assert!(!handle.is_null());
        assert_eq!(crate::replanner::plan_route_count(), 1);
        unsafe {
            tempo_replanner_free(handle);
        }
        for bad in [
            CCrossingTarget {
                crossing_index: 1,
                ..target
            },
            CCrossingTarget {
                target_x_m: f64::NAN,
                ..target
            },
            CCrossingTarget {
                target_x_m: 8.0,
                ..target
            },
            CCrossingTarget {
                heading_rad: f64::INFINITY,
                ..target
            },
        ] {
            let handle = unsafe {
                tempo_replanner_new_targeted(
                    &config,
                    std::ptr::null(),
                    std::ptr::null(),
                    0,
                    &bad,
                    1,
                )
            };
            assert!(handle.is_null());
            assert!(!tempo_last_error().is_null());
        }
        assert!(unsafe {
            tempo_replanner_new_targeted(
                &config,
                std::ptr::null(),
                std::ptr::null(),
                0,
                std::ptr::null(),
                1,
            )
        }
        .is_null());
        assert!(unsafe {
            tempo_replanner_new_targeted(&config, std::ptr::null(), std::ptr::null(), 1, &target, 1)
        }
        .is_null());
        config.cross_order_count = 2;
        let duplicates = [target, target];
        assert!(unsafe {
            tempo_replanner_new_targeted(
                &config,
                std::ptr::null(),
                std::ptr::null(),
                0,
                duplicates.as_ptr(),
                2,
            )
        }
        .is_null());
        unsafe {
            tempo_free_pack(pack);
        }
    }

    #[test]
    fn ffi_capped_constructor_plans_once() {
        let toml = minimal_pack_toml();
        let pack = unsafe { tempo_load_pack(toml.as_ptr(), toml.len() as u32) };
        let config = default_config(pack);
        let vias = [CPoint2d { x_m: 6.0, y_m: 6.0 }];
        let caps = [1.0];
        crate::replanner::reset_plan_route_count();
        let handle =
            unsafe { tempo_replanner_new_via_capped(&config, vias.as_ptr(), caps.as_ptr(), 1) };
        let calls = crate::replanner::plan_route_count();
        let succeeded = !handle.is_null();
        unsafe {
            tempo_replanner_free(handle);
            tempo_free_pack(pack);
        }
        assert!(succeeded);
        assert_eq!(
            calls, 1,
            "a capped constructor must build only its final plan"
        );
    }

    #[test]
    fn ffi_replanner_constructor_populates_and_retains_pack_cache() {
        let toml = minimal_pack_toml();
        let pack = unsafe { tempo_load_pack(toml.as_ptr(), toml.len() as u32) };
        assert!(!pack.is_null());
        unsafe { Arc::<GamePack>::increment_strong_count(pack as *const GamePack) };
        let pack_arc = unsafe { Arc::<GamePack>::from_raw(pack as *const GamePack) };
        let cache = crate::pathfinding::plan_cache_for_pack(&pack_arc);
        let references = Arc::strong_count(&cache);
        let mut config = default_config(pack);
        let obstacle = CExtraRect {
            min_x: 4.0,
            min_y: 4.0,
            max_x: 5.0,
            max_y: 6.0,
        };
        config.extra_rects_ptr = &obstacle;
        config.extra_rect_count = 1;
        let handle = unsafe { tempo_replanner_new(&config) };
        let entries = cache.entry_count();
        let retained = Arc::strong_count(&cache);
        let succeeded = !handle.is_null();
        unsafe {
            tempo_replanner_free(handle);
            tempo_free_pack(pack);
        }
        assert!(succeeded);
        assert!(entries > 0, "the initial detour must use the shared cache");
        assert_eq!(
            retained,
            references + 1,
            "future replans must retain the same cache"
        );
        assert_eq!(Arc::strong_count(&cache), references);
    }

    unsafe fn replanner_output_bits(handle: *mut c_void, pose: CPose2d) -> Vec<u64> {
        let mut samples = [0.0; 450];
        let count = tempo_replanner_planned_poses(handle, 150, samples.as_mut_ptr());
        let mut bits = samples[..3 * count as usize]
            .iter()
            .map(|value| value.to_bits())
            .collect::<Vec<_>>();
        for time in [0.0, 0.1, 0.3, 0.8, 1.2, 2.0, 3.0, 5.0] {
            let mut target = CTargetState {
                x_m: 0.0,
                y_m: 0.0,
                heading_rad: 0.0,
                vx_mps: 0.0,
                vy_mps: 0.0,
                arc_length_m: 0.0,
            };
            assert!(tempo_replanner_target_state(handle, time, &mut target));
            let speeds = tempo_replanner_tick(handle, pose, time, f64::NAN);
            bits.extend(
                [
                    target.x_m,
                    target.y_m,
                    target.heading_rad,
                    target.vx_mps,
                    target.vy_mps,
                    target.arc_length_m,
                    speeds.vx_mps,
                    speeds.vy_mps,
                    speeds.omega_rad_ps,
                ]
                .map(f64::to_bits),
            );
            bits.push(tempo_replanner_is_complete(handle, time) as u64);
        }
        bits
    }

    #[test]
    fn ffi_capped_constructor_matches_two_stage_semantics() {
        let toml = minimal_pack_toml();
        let pack = unsafe { tempo_load_pack(toml.as_ptr(), toml.len() as u32) };
        let mut config = default_config(pack);
        config.settings.enabled = 0;
        let vias = [
            CPoint2d { x_m: 5.0, y_m: 6.0 },
            CPoint2d { x_m: 7.0, y_m: 6.0 },
        ];
        let variants = [
            None,
            Some([f64::NAN, f64::INFINITY]),
            Some([f64::NEG_INFINITY, f64::NAN]),
            Some([100.0, 100.0]),
            Some([f64::INFINITY, 1.0]),
            Some([0.0, 1.0]),
            Some([-1.0, 1.0]),
        ];
        for caps in variants {
            let reference = unsafe { tempo_replanner_new_via(&config, vias.as_ptr(), 2) };
            assert!(!reference.is_null());
            if let Some(values) = caps {
                assert!(
                    unsafe { &mut *(reference as *mut Replanner) }.install_via_speed_caps(
                        values.to_vec(),
                        Point2d::new(config.start_pose.x_m, config.start_pose.y_m),
                        config.start_time_s,
                    )
                );
            }
            let candidate = unsafe {
                tempo_replanner_new_via_capped(
                    &config,
                    vias.as_ptr(),
                    caps.as_ref()
                        .map_or(std::ptr::null(), |values| values.as_ptr()),
                    2,
                )
            };
            assert!(!candidate.is_null(), "{}", last_error_text());
            let expected = unsafe { replanner_output_bits(reference, config.start_pose) };
            let actual = unsafe { replanner_output_bits(candidate, config.start_pose) };
            unsafe {
                tempo_replanner_free(reference);
                tempo_replanner_free(candidate);
            }
            assert_eq!(actual, expected, "caps={caps:?}");
        }
        unsafe { tempo_free_pack(pack) };
    }

    #[test]
    fn ffi_capped_constructor_preserves_empty_vias_and_errors() {
        let toml = minimal_pack_toml();
        let pack = unsafe { tempo_load_pack(toml.as_ptr(), toml.len() as u32) };
        let mut config = default_config(pack);
        config.settings.enabled = 0;
        let caps = [0.0];
        let ordinary = unsafe { tempo_replanner_new(&config) };
        let empty =
            unsafe { tempo_replanner_new_via_capped(&config, std::ptr::null(), caps.as_ptr(), 0) };
        assert!(!ordinary.is_null() && !empty.is_null());
        assert_eq!(
            unsafe { replanner_output_bits(ordinary, config.start_pose) },
            unsafe { replanner_output_bits(empty, config.start_pose) }
        );
        unsafe {
            tempo_replanner_free(ordinary);
            tempo_replanner_free(empty);
        }
        for invalid in [std::ptr::null(), &config as *const CReplannerConfig] {
            config.start_time_s = f64::NAN;
            assert!(unsafe { tempo_replanner_new(invalid) }.is_null());
            let expected = last_error_text();
            assert!(unsafe {
                tempo_replanner_new_via_capped(invalid, std::ptr::null(), caps.as_ptr(), 0)
            }
            .is_null());
            assert_eq!(last_error_text(), expected);
        }
        config.start_time_s = 0.0;
        let keep_in = CExtraRect {
            min_x: 0.0,
            min_y: 0.0,
            max_x: 1.0,
            max_y: 1.0,
        };
        config.keep_in_rects_ptr = &keep_in;
        config.keep_in_rect_count = 1;
        let vias = [CPoint2d { x_m: 6.0, y_m: 6.0 }];
        assert!(unsafe { tempo_replanner_new_via(&config, vias.as_ptr(), 1) }.is_null());
        let expected = last_error_text();
        assert!(unsafe {
            tempo_replanner_new_via_capped(&config, vias.as_ptr(), caps.as_ptr(), 1)
        }
        .is_null());
        assert_eq!(last_error_text(), expected);
        unsafe { tempo_free_pack(pack) };
    }

    #[test]
    fn load_and_free_pack_works() {
        let toml = minimal_pack_toml();
        let pack_ptr = unsafe { tempo_load_pack(toml.as_ptr(), toml.len() as u32) };
        assert!(!pack_ptr.is_null(), "pack should load successfully");
        unsafe { tempo_free_pack(pack_ptr) };
    }

    #[test]
    fn load_pack_with_invalid_toml_returns_null_and_sets_error() {
        let bad = b"this is not valid TOML \x00\x01";
        let pack_ptr = unsafe { tempo_load_pack(bad.as_ptr(), bad.len() as u32) };
        assert!(pack_ptr.is_null());

        let err_ptr = tempo_last_error();
        assert!(!err_ptr.is_null(), "error message should be set");
        let err = unsafe { CStr::from_ptr(err_ptr) }.to_str().unwrap();
        assert!(err.contains("parse") || err.contains("UTF"));
    }

    #[test]
    fn load_pack_with_null_pointer_returns_null() {
        let pack_ptr = unsafe { tempo_load_pack(std::ptr::null(), 0) };
        assert!(pack_ptr.is_null());
    }

    #[test]
    fn pack_spatial_query_getters_work() {
        let toml = minimal_pack_toml(); // 20x20 open field, no obstacles/zones
        let pack_ptr = unsafe { tempo_load_pack(toml.as_ptr(), toml.len() as u32) };
        assert!(!pack_ptr.is_null());

        // Field dimensions.
        let mut lw = [0.0_f64; 2];
        assert_eq!(
            unsafe { tempo_pack_field_dimensions(pack_ptr, lw.as_mut_ptr()) },
            1
        );
        assert_eq!(lw, [20.0, 20.0]);

        // no obstacles => never inside one; unknown zone => false.
        let p = CPoint2d {
            x_m: 10.0,
            y_m: 10.0,
        };
        assert_eq!(unsafe { tempo_pack_point_in_obstacle(pack_ptr, p, 2) }, 0);
        let zid = b"nope";
        assert_eq!(
            unsafe { tempo_pack_point_in_zone(pack_ptr, p, zid.as_ptr(), zid.len() as u32) },
            0
        );

        // null safety.
        assert_eq!(
            unsafe { tempo_pack_field_dimensions(std::ptr::null(), lw.as_mut_ptr()) },
            0
        );

        unsafe { tempo_free_pack(pack_ptr) };
    }

    #[test]
    fn free_pack_accepts_null() {
        unsafe { tempo_free_pack(std::ptr::null_mut()) };
        // no crash = pass.
    }

    #[test]
    fn replanner_cross_order_routes_through_terrain() {
        // Pack: a terrain block off to the side of a straight y=5 segment
        // (mirrors replanner::tests::cross_order_routes_through_offline_terrain).
        let toml = r#"
[meta]
name="T"
year=2026
version=1
[field]
lengthM=12.0
widthM=8.0
origin="alwaysBlue"
symmetry="none"
[[terrain]]
id="block"
shape="rectangle"
minM=[5.0,1.0]
maxM=[7.0,3.0]
alliance="neutral"
"#;
        let pack_ptr = unsafe { tempo_load_pack(toml.as_ptr(), toml.len() as u32) };
        assert!(!pack_ptr.is_null());

        let id = b"block";
        let idx = unsafe { tempo_pack_terrain_index_by_id(pack_ptr, id.as_ptr(), id.len() as u32) };
        assert!(idx >= 0, "terrain id should resolve to an index");

        let crossings = [CCrossing {
            terrain_index: idx as u32,
            allowance_m: 0.0,
        }];
        let mut config = default_config(pack_ptr);
        config.start_pose = CPose2d {
            x_m: 1.0,
            y_m: 5.0,
            heading_rad: 0.0,
        };
        config.end_position = CPoint2d {
            x_m: 11.0,
            y_m: 5.0,
        };
        config.cross_order_ptr = crossings.as_ptr();
        config.cross_order_count = 1;

        let replanner_ptr = unsafe { tempo_replanner_new(&config) };
        assert!(!replanner_ptr.is_null(), "replanner should build");

        let mut buf = [0.0f64; 3 * 200];
        let n = unsafe { tempo_replanner_planned_poses(replanner_ptr, 200, buf.as_mut_ptr()) };
        assert!(n > 0, "should sample at least one pose");
        // allowance_m == 0.0 is a minimal clip: the route threads through the via
        // the traversal module places on the block's boundary (closest point to the
        // direct leg), so poses graze the zone rather than plunge deep inside it.
        // a small epsilon absorbs discrete-sample / spline-interpolation slack.
        const EPS: f64 = 0.05;
        let hit = (0..n as usize).any(|i| {
            let x = buf[i * 3];
            let y = buf[i * 3 + 1];
            (5.0 - EPS..=7.0 + EPS).contains(&x) && (1.0 - EPS..=3.0 + EPS).contains(&y)
        });
        assert!(
            hit,
            "cross_order should route the planned path through the off-line terrain block"
        );

        unsafe { tempo_replanner_free(replanner_ptr) };
        unsafe { tempo_free_pack(pack_ptr) };
    }

    #[test]
    fn replanner_new_tick_and_free_works() {
        let toml = minimal_pack_toml();
        let pack_ptr = unsafe { tempo_load_pack(toml.as_ptr(), toml.len() as u32) };
        assert!(!pack_ptr.is_null());

        let config = default_config(pack_ptr);
        let replanner_ptr = unsafe { tempo_replanner_new(&config) };
        assert!(!replanner_ptr.is_null(), "replanner should build");

        // tick a few times with reasonable pose
        for i in 0..5 {
            let t = 0.02 * i as f64;
            let pose = CPose2d {
                x_m: 2.0 + 0.1 * i as f64,
                y_m: 5.0,
                heading_rad: 0.0,
            };
            let speeds = unsafe { tempo_replanner_tick(replanner_ptr, pose, t, f64::NAN) };
            assert!(speeds.vx_mps.is_finite());
            assert!(speeds.vy_mps.is_finite());
            assert!(speeds.omega_rad_ps.is_finite());
        }

        unsafe { tempo_replanner_free(replanner_ptr) };
        unsafe { tempo_free_pack(pack_ptr) };
    }

    #[test]
    fn replanner_differential_kind_builds_and_ticks() {
        let toml = minimal_pack_toml();
        let pack_ptr = unsafe { tempo_load_pack(toml.as_ptr(), toml.len() as u32) };
        assert!(!pack_ptr.is_null());

        let mut config = default_config(pack_ptr);
        config.follower_kind = 2; // differential (RAMSETE)
        config.track_m = 0.6;
        let replanner_ptr = unsafe { tempo_replanner_new(&config) };
        assert!(
            !replanner_ptr.is_null(),
            "differential replanner should build"
        );

        // tank command: lateral velocity is always zero.
        for i in 0..5 {
            let t = 0.1 * i as f64;
            let pose = CPose2d {
                x_m: 2.0 + 0.1 * i as f64,
                y_m: 5.0,
                heading_rad: 0.0,
            };
            let speeds = unsafe { tempo_replanner_tick(replanner_ptr, pose, t, f64::NAN) };
            assert_eq!(speeds.vy_mps, 0.0, "differential never strafes");
            assert!(speeds.vx_mps.is_finite() && speeds.omega_rad_ps.is_finite());
        }
        // Arrival contract (2026-08-14): elapsed time cannot complete a robot
        // whose last pose remains ~7.6 m from the target.
        assert!(!unsafe { tempo_replanner_is_complete(replanner_ptr, 1e9) });
        // at the target, the elapsed clock completes the segment.
        let at_end = CPose2d {
            x_m: 10.0,
            y_m: 5.0,
            heading_rad: 0.0,
        };
        // A 1e9 tick would trigger clock-discontinuity rebasing and restart the trajectory.
        let _ = unsafe { tempo_replanner_tick(replanner_ptr, at_end, 0.5, f64::NAN) };
        assert!(unsafe { tempo_replanner_is_complete(replanner_ptr, 1e9) });

        unsafe { tempo_replanner_free(replanner_ptr) };
        unsafe { tempo_free_pack(pack_ptr) };
    }

    #[test]
    fn replanner_compute_and_target_state_work() {
        let toml = minimal_pack_toml();
        let pack_ptr = unsafe { tempo_load_pack(toml.as_ptr(), toml.len() as u32) };
        assert!(!pack_ptr.is_null());

        let config = default_config(pack_ptr);
        let replanner_ptr = unsafe { tempo_replanner_new(&config) };
        assert!(!replanner_ptr.is_null());

        let pose = CPose2d {
            x_m: 2.5,
            y_m: 5.0,
            heading_rad: 0.0,
        };

        // compute returns the built-in command for wrapper-side hook followers.
        let builtin = unsafe { tempo_replanner_compute(replanner_ptr, pose, 0.1, f64::NAN) };
        assert!(builtin.vx_mps.is_finite() && builtin.vy_mps.is_finite());

        // the reference state is readable and finite.
        let mut out = CTargetState {
            x_m: 0.0,
            y_m: 0.0,
            heading_rad: 0.0,
            vx_mps: 0.0,
            vy_mps: 0.0,
            arc_length_m: 0.0,
        };
        let ok = unsafe { tempo_replanner_target_state(replanner_ptr, 0.1, &mut out) };
        assert!(ok, "target_state should succeed");
        assert!(out.x_m.is_finite() && out.y_m.is_finite());

        // Reading the command and target does not complete the segment.
        assert!(!unsafe { tempo_replanner_is_complete(replanner_ptr, 0.12) });

        unsafe { tempo_replanner_free(replanner_ptr) };
        unsafe { tempo_free_pack(pack_ptr) };
    }

    #[test]
    fn replanner_new_with_null_pack_returns_null_with_error() {
        let mut config = default_config(std::ptr::null_mut());
        config.pack = std::ptr::null_mut();

        let replanner_ptr = unsafe { tempo_replanner_new(&config) };
        assert!(replanner_ptr.is_null());

        let err_ptr = tempo_last_error();
        assert!(!err_ptr.is_null());
        let err = unsafe { CStr::from_ptr(err_ptr) }.to_str().unwrap();
        assert!(err.contains("null"));
    }

    #[test]
    fn replanner_tick_on_null_returns_zero_and_sets_error() {
        let speeds = unsafe {
            tempo_replanner_tick(
                std::ptr::null_mut(),
                CPose2d {
                    x_m: 0.0,
                    y_m: 0.0,
                    heading_rad: 0.0,
                },
                0.0,
                f64::NAN,
            )
        };
        assert_eq!(speeds.vx_mps, 0.0);
        assert_eq!(speeds.vy_mps, 0.0);
        assert_eq!(speeds.omega_rad_ps, 0.0);

        let err_ptr = tempo_last_error();
        assert!(!err_ptr.is_null());
    }

    #[test]
    fn replanner_compute_on_null_returns_zero_and_sets_error() {
        let speeds = unsafe {
            tempo_replanner_compute(
                std::ptr::null_mut(),
                CPose2d {
                    x_m: 0.0,
                    y_m: 0.0,
                    heading_rad: 0.0,
                },
                0.0,
                f64::NAN,
            )
        };
        assert_eq!(speeds.vx_mps, 0.0);
        assert_eq!(speeds.vy_mps, 0.0);
        assert_eq!(speeds.omega_rad_ps, 0.0);

        let err_ptr = tempo_last_error();
        assert!(!err_ptr.is_null());
    }

    // BEGIN TEMPO LATER-LEG-WARMUP ADDITIVE BOUNDARY
    #[test]
    fn the_later_legs_warm_alone_and_progress_counts_the_plans_asked_for() {
        let toml = minimal_pack_toml().as_bytes();
        let pack = unsafe { tempo_load_pack(toml.as_ptr(), toml.len() as u32) };
        let mut route: serde_json::Value = serde_json::from_str(minimal_route_json()).unwrap();
        route["config"]["preplanAhead"] = serde_json::json!(2);
        let first = route["segments"][0].clone();
        let mut second = first.clone();
        second["target"] = serde_json::json!([6.0, 2.5]);
        let mut third = first.clone();
        third["target"] = serde_json::json!([2.5, 2.5]);
        route["segments"] = serde_json::json!([first, second, third]);
        let route = route.to_string();
        let handle = unsafe { tempo_auto_new(pack, route.as_ptr(), route.len() as u32, 0) };
        assert!(!handle.is_null(), "{}", last_error_text());
        let mut out = [u32::MAX; 2];
        unsafe {
            assert_eq!(tempo_auto_warm_progress_v1(handle, out.as_mut_ptr()), 0);
            assert_eq!(out, [0, 0], "nothing asked before the warm-up");
            assert_eq!(tempo_auto_warm_later_legs_v1(handle), 1);
            assert_eq!(tempo_auto_warm_progress_v1(handle, out.as_mut_ptr()), 0);
            assert_eq!(out, [2, 2], "the later legs alone, planned in place");
            assert_eq!(tempo_auto_warm(handle), 1);
            assert_eq!(tempo_auto_warm_progress_v1(handle, out.as_mut_ptr()), 0);
            assert_eq!(out, [3, 3], "a replay warm-up plans each leg in place");
            assert_eq!(tempo_auto_warm_later_legs_v1(std::ptr::null_mut()), -1);
            assert_eq!(
                tempo_auto_warm_progress_v1(handle, std::ptr::null_mut()),
                -1
            );
            assert!(last_error_text().contains("null"));
            assert_eq!(
                tempo_auto_warm_progress_v1(std::ptr::null_mut(), out.as_mut_ptr()),
                -1
            );
            assert!(last_error_text().contains("null"));
            tempo_auto_free(handle);
            tempo_free_pack(pack);
        }
    }

    #[test]
    fn warming_from_a_pose_says_when_it_plans_from_that_pose() {
        let toml = minimal_pack_toml().as_bytes();
        let pack = unsafe { tempo_load_pack(toml.as_ptr(), toml.len() as u32) };
        let replay = minimal_route_json();
        let mut robot: serde_json::Value = serde_json::from_str(replay).unwrap();
        robot["config"]["planningMode"] = serde_json::json!("robot");
        let robot = robot.to_string();
        unsafe {
            assert_eq!(
                tempo_auto_warm_from_v1(std::ptr::null_mut(), 2.3, 5.0, 0.0, 0.0),
                -1
            );
            assert!(last_error_text().contains("null"));
            // a replay runtime plans from the authored start alone
            let handle = tempo_auto_new(pack, replay.as_ptr(), replay.len() as u32, 0);
            assert!(!handle.is_null(), "{}", last_error_text());
            for loops in 0..150 {
                let now = 0.02 * f64::from(loops);
                // settled: it plans nothing from any pose
                assert_eq!(tempo_auto_warm_from_v1(handle, 2.3, 5.0, 0.0, now), 5);
            }
            tempo_auto_free(handle);
            // a robot runtime plans once from a pose the robot rests at,
            // 30 cm from the start, and says so on the call that asks
            let handle = tempo_auto_new(pack, robot.as_ptr(), robot.len() as u32, 0);
            assert!(!handle.is_null(), "{}", last_error_text());
            let mut asked = 0;
            for loops in 0..150 {
                let now = 0.02 * f64::from(loops);
                let code = loop {
                    // the route's junctions are negotiated by a worker
                    let code = tempo_auto_warm_from_v1(handle, 2.3, 5.0, 0.0, now);
                    assert!((0..=7).contains(&code), "{}", last_error_text());
                    if code & 1 == 1 {
                        break code;
                    }
                    std::thread::sleep(std::time::Duration::from_millis(1));
                };
                asked += (code >> 1) & 1;
            }
            assert_eq!(asked, 1);
            let mut out = [0_u32; 2];
            let deadline = std::time::Instant::now() + std::time::Duration::from_secs(60);
            loop {
                assert_eq!(tempo_auto_warm_progress_v1(handle, out.as_mut_ptr()), 0);
                if out == [2, 2] {
                    break;
                }
                assert!(std::time::Instant::now() < deadline, "both plans land");
                std::thread::sleep(std::time::Duration::from_millis(1));
            }
            // with the plan from the pose landed nothing is left to plan
            // there, and a pose that is not finite is never settled
            assert_eq!(tempo_auto_warm_from_v1(handle, 2.3, 5.0, 0.0, 3.0), 5);
            assert_eq!(tempo_auto_warm_from_v1(handle, f64::NAN, 5.0, 0.0, 3.02), 1);
            tempo_auto_free(handle);
            tempo_free_pack(pack);
        }
    }

    #[test]
    fn a_warmed_group_with_no_route_is_reported_by_its_first_and_last_leg() {
        let toml = format!(
            "{}\n[[field.obstacles]]\nid = \"block\"\ntype = \"rectangle\"\n\
             minM = [5.5, 2.0]\nmaxM = [6.5, 3.0]\nalliance = \"neutral\"\n",
            minimal_pack_toml()
        );
        let pack = unsafe { tempo_load_pack(toml.as_ptr(), toml.len() as u32) };
        assert!(!pack.is_null(), "{}", last_error_text());
        let mut route: serde_json::Value = serde_json::from_str(minimal_route_json()).unwrap();
        route["config"]["preplanAhead"] = serde_json::json!(2);
        let first = route["segments"][0].clone();
        let mut inside = first.clone();
        inside["target"] = serde_json::json!([6.0, 2.5]);
        route["segments"] = serde_json::json!([first, inside]);
        let route = route.to_string();
        let handle = unsafe { tempo_auto_new(pack, route.as_ptr(), route.len() as u32, 0) };
        assert!(!handle.is_null(), "{}", last_error_text());
        let mut out = [u32::MAX; 4];
        unsafe {
            assert_eq!(tempo_auto_warm_no_route_v1(handle, out.as_mut_ptr(), 2), 0);
            assert_eq!(out, [u32::MAX; 4], "nothing before the warm-up");
            assert_eq!(tempo_auto_warm(handle), 1);
            let mut progress = [0u32; 2];
            assert_eq!(
                tempo_auto_warm_progress_v1(handle, progress.as_mut_ptr()),
                0
            );
            assert_eq!(progress[0], progress[1], "a replay warm-up plans in place");
            assert_eq!(
                tempo_auto_warm_no_route_v1(handle, std::ptr::null_mut(), 0),
                1,
                "the count alone"
            );
            assert_eq!(tempo_auto_warm_no_route_v1(handle, out.as_mut_ptr(), 2), 1);
            assert_eq!(out, [1, 1, u32::MAX, u32::MAX], "the leg into the block");
            let mut none = [u32::MAX; 2];
            assert_eq!(
                tempo_auto_warm_no_route_v1(handle, none.as_mut_ptr(), 0),
                1,
                "the count is the total, whatever the capacity"
            );
            assert_eq!(none, [u32::MAX; 2], "nothing written past the capacity");
            assert_eq!(
                tempo_auto_warm_no_route_v1(std::ptr::null_mut(), out.as_mut_ptr(), 2),
                -1
            );
            assert!(last_error_text().contains("null"));
            tempo_auto_free(handle);
            tempo_free_pack(pack);
        }
    }
    // END TEMPO LATER-LEG-WARMUP ADDITIVE BOUNDARY

    // BEGIN TEMPO SAMPLED-FOLLOWER ADDITIVE BOUNDARY
    #[test]
    fn a_sampled_follower_commands_the_recording_and_reports_bad_input() {
        // a straight 1 m/s recording, 5 ms apart, heading held at 0.3
        let states: Vec<f64> = (0..=400)
            .flat_map(|i| {
                let t = i as f64 * 0.005;
                [t, t, 0.0, 0.3, 1.0, 0.0]
            })
            .collect();
        let gains = [8.0, 0.0, 0.0, 6.0, 0.0, 0.0];
        let new = |states: &[f64], count: u32, gains: *const f64| unsafe {
            tempo_test_sampled_follower_new_v1(states.as_ptr(), count, gains, 0.0, 4.0, 2.5)
        };
        unsafe {
            let handle = new(&states, 401, gains.as_ptr());
            assert!(!handle.is_null());
            let mut out = [0.0; 3];
            let tick =
                tempo_test_sampled_follower_tick_v1(handle, 0.5, 0.0, 0.3, 0.5, out.as_mut_ptr());
            assert_eq!(tick, 1);
            // field (1, 0) in a frame turned 0.3 rad
            assert!((out[0] - 0.3_f64.cos()).abs() < 1e-9, "{out:?}");
            assert!((out[1] + 0.3_f64.sin()).abs() < 1e-9, "{out:?}");
            assert!(out[2].abs() < 1e-9, "{out:?}");
            let mut kept = [7.0; 3];
            let tick = tempo_test_sampled_follower_tick_v1(
                std::ptr::null_mut(),
                0.5,
                0.0,
                0.3,
                0.5,
                kept.as_mut_ptr(),
            );
            assert_eq!(tick, 0);
            assert_eq!(kept, [7.0; 3], "a failed tick writes nothing");
            assert!(last_error_text().contains("null handle"));
            tempo_test_sampled_follower_free_v1(handle);
        }

        assert!(new(&states, 0, gains.as_ptr()).is_null());
        assert!(last_error_text().contains("0 recorded states"));
        let mut backward = states.clone();
        backward[6] = -1.0;
        assert!(new(&backward, 401, gains.as_ptr()).is_null());
        assert!(last_error_text().contains("times rising"));
        let infinite = [f64::INFINITY; 6];
        assert!(new(&states, 401, infinite.as_ptr()).is_null());
        assert!(last_error_text().contains("gains must be finite"));
        assert!(new(&states, 401, std::ptr::null()).is_null());
        assert!(last_error_text().contains("null states or gains"));
        let bytes = [0u8; 64];
        let skip = if (bytes.as_ptr() as usize + 1) % 8 == 0 {
            2
        } else {
            1
        };
        let misaligned = bytes.as_ptr().wrapping_add(skip) as *const f64;
        assert!(new(&states, 401, misaligned).is_null());
        assert!(last_error_text().contains("misaligned"));
    }
    // END TEMPO SAMPLED-FOLLOWER ADDITIVE BOUNDARY

    // BEGIN TEMPO PLAN-GATE ADDITIVE BOUNDARY
    #[test]
    fn the_plan_gate_holds_a_thread_s_jobs_until_released() {
        assert_eq!(tempo_test_plan_gate_v1(9), u32::MAX);
        let error = tempo_last_error();
        assert!(!error.is_null(), "an unknown op says why");
        let error = unsafe { CStr::from_ptr(error) }.to_str().unwrap();
        assert!(error.contains("unknown op 9"), "{error}");
        assert_eq!(tempo_test_plan_gate_v1(0), 0);
        let ticket = crate::worker_pool::submit(crate::worker_pool::Lane::Now, |_| 5u8)
            .expect("the pool takes the job");
        assert_eq!(tempo_test_plan_gate_v1(1), 1);
        assert!(ticket.poll().is_none(), "a closed gate holds the job");
        assert_eq!(tempo_test_plan_gate_v1(2), 0);
        assert!(
            matches!(ticket.poll(), Some(crate::worker_pool::Landed::Done(5))),
            "the result has landed when the release returns"
        );
        assert_eq!(tempo_test_plan_gate_v1(1), 0);
        assert_eq!(tempo_test_plan_gate_v1(3), 0);
        let free = crate::worker_pool::submit(crate::worker_pool::Lane::Now, |_| 6u8)
            .expect("the pool takes the job");
        assert!(matches!(
            free.wait(std::time::Duration::from_secs(5)),
            Some(crate::worker_pool::Landed::Done(6))
        ));
    }
    // END TEMPO PLAN-GATE ADDITIVE BOUNDARY

    // BEGIN TEMPO POOL-START ADDITIVE BOUNDARY
    #[test]
    fn the_pool_starts_and_reports_its_urgent_worker_s_nice() {
        let started = tempo_pool_start_v1();
        assert!(started >= 2, "an urgent and a background worker: {started}");
        // the workers run already; the count may move only by a worker
        // another test's hold watchdog added
        assert!(tempo_pool_start_v1() >= 2);
        let deadline = std::time::Instant::now() + std::time::Duration::from_secs(10);
        let nice = loop {
            let nice = tempo_pool_urgent_nice_v1();
            if nice != i32::MIN || cfg!(not(target_os = "linux")) {
                break nice;
            }
            assert!(
                std::time::Instant::now() < deadline,
                "the urgent worker starts"
            );
            std::thread::sleep(std::time::Duration::from_millis(1));
        };
        if cfg!(target_os = "linux") {
            // started by whichever thread of this process first planned,
            // which took the process's nice value
            assert!((0..=19).contains(&nice), "{nice}");
        } else {
            assert_eq!(nice, i32::MIN, "no nice value is read here");
        }
    }
    // END TEMPO POOL-START ADDITIVE BOUNDARY

    // BEGIN TEMPO REPLANNER-INTO ADDITIVE BOUNDARY
    fn speed_bits(out: &[f64; 3]) -> [u64; 3] {
        [out[0].to_bits(), out[1].to_bits(), out[2].to_bits()]
    }

    fn by_value_bits(speeds: CChassisSpeeds) -> [u64; 3] {
        [
            speeds.vx_mps.to_bits(),
            speeds.vy_mps.to_bits(),
            speeds.omega_rad_ps.to_bits(),
        ]
    }

    #[test]
    fn replanner_into_calls_match_the_by_value_calls_bit_for_bit() {
        let toml = minimal_pack_toml();
        let pack_ptr = unsafe { tempo_load_pack(toml.as_ptr(), toml.len() as u32) };
        let config = default_config(pack_ptr);
        // Twin replanners from one config: the by-value calls drive one and
        // the out-pointer calls the other over the same pose, clock and
        // override sequence, so every command must agree to the bit.
        let by_value = unsafe { tempo_replanner_new(&config) };
        let into = unsafe { tempo_replanner_new(&config) };
        assert!(!by_value.is_null() && !into.is_null());
        let mut out: [f64; 3];
        for i in 0..40 {
            let t = i as f64 * 0.02;
            let pose = CPose2d {
                x_m: config.start_pose.x_m + 0.01 * i as f64,
                y_m: config.start_pose.y_m + 0.002 * i as f64,
                heading_rad: 0.05 * i as f64,
            };
            // both arms of the NaN sentinel: no override, then a finite one.
            let override_rad = if i % 3 == 0 { f64::NAN } else { 0.4 };

            let expected = unsafe { tempo_replanner_compute(by_value, pose, t, override_rad) };
            out = [f64::NAN; 3];
            assert_eq!(
                unsafe {
                    tempo_replanner_compute_into(into, pose, t, override_rad, out.as_mut_ptr())
                },
                0
            );
            assert!(tempo_last_error().is_null());
            assert_eq!(
                speed_bits(&out),
                by_value_bits(expected),
                "compute at tick {i}"
            );

            let expected = unsafe { tempo_replanner_tick(by_value, pose, t, override_rad) };
            out = [f64::NAN; 3];
            assert_eq!(
                unsafe { tempo_replanner_tick_into(into, pose, t, override_rad, out.as_mut_ptr()) },
                0
            );
            assert!(tempo_last_error().is_null());
            assert_eq!(
                speed_bits(&out),
                by_value_bits(expected),
                "tick at tick {i}"
            );
        }
        assert_eq!(
            unsafe { tempo_replanner_is_complete(by_value, 0.8) },
            unsafe { tempo_replanner_is_complete(into, 0.8) }
        );
        unsafe {
            tempo_replanner_free(by_value);
            tempo_replanner_free(into);
            tempo_free_pack(pack_ptr);
        }
    }

    #[test]
    fn replanner_into_failures_zero_the_slot_set_the_error_and_do_not_advance() {
        let pose = CPose2d {
            x_m: 0.0,
            y_m: 0.0,
            heading_rad: 0.0,
        };
        // a null handle: -1, the slot zeroed, the error slot set.
        for into in [
            tempo_replanner_tick_into
                as unsafe extern "C" fn(*mut c_void, CPose2d, f64, f64, *mut f64) -> i32,
            tempo_replanner_compute_into,
        ] {
            let mut out = [1.0, 2.0, 3.0];
            assert_eq!(
                unsafe { into(std::ptr::null_mut(), pose, 0.0, f64::NAN, out.as_mut_ptr()) },
                -1
            );
            assert_eq!(out, [0.0; 3]);
            assert!(!tempo_last_error().is_null());
            // a null slot is not silently ignored.
            assert_eq!(
                unsafe {
                    into(
                        std::ptr::null_mut(),
                        pose,
                        0.0,
                        f64::NAN,
                        std::ptr::null_mut(),
                    )
                },
                -1
            );
            assert!(!tempo_last_error().is_null());
        }

        // a null slot on a live handle: -1 with the error set, and the
        // replanner did not tick, so it stays in step with a twin that was
        // never asked.
        let toml = minimal_pack_toml();
        let pack_ptr = unsafe { tempo_load_pack(toml.as_ptr(), toml.len() as u32) };
        let config = default_config(pack_ptr);
        let asked = unsafe { tempo_replanner_new(&config) };
        let twin = unsafe { tempo_replanner_new(&config) };
        assert!(!asked.is_null() && !twin.is_null());
        let start = config.start_pose;
        assert_eq!(
            unsafe { tempo_replanner_tick_into(asked, start, 0.0, f64::NAN, std::ptr::null_mut()) },
            -1
        );
        assert!(!tempo_last_error().is_null());
        assert_eq!(
            unsafe { tempo_replanner_compute_into(asked, start, 0.0, 0.3, std::ptr::null_mut()) },
            -1
        );
        assert!(!tempo_last_error().is_null());
        for i in 1..20 {
            let t = i as f64 * 0.02;
            let pose = CPose2d {
                x_m: start.x_m + 0.01 * i as f64,
                ..start
            };
            let a = unsafe { tempo_replanner_tick(asked, pose, t, f64::NAN) };
            let b = unsafe { tempo_replanner_tick(twin, pose, t, f64::NAN) };
            assert_eq!(by_value_bits(a), by_value_bits(b), "tick {i}");
        }
        unsafe {
            tempo_replanner_free(asked);
            tempo_replanner_free(twin);
            tempo_free_pack(pack_ptr);
        }
    }
    // END TEMPO REPLANNER-INTO ADDITIVE BOUNDARY

    // BEGIN TEMPO CALIBRATION ADDITIVE BOUNDARY
    #[test]
    fn calibration_round_trips_through_the_c_abi() {
        let settings = r#"{"schema":"tempo.calibration-settings/v1","routines":["rotation"],
            "spaceM":3,"drivetrain":"swerve","maxVelocityMps":4,"maxAccelerationMps2":8}"#;
        unsafe {
            let calibration = tempo_calibration_new_v1(settings.as_ptr(), settings.len() as u32);
            assert!(!calibration.is_null());
            let mut out = [f64::NAN; 3];
            let pose = [1.0, 2.0, 0.0];
            let status = tempo_calibration_tick_v1(
                calibration,
                0.0,
                pose.as_ptr(),
                std::ptr::null(),
                std::ptr::null(),
                0,
                out.as_mut_ptr(),
            );
            assert_eq!(status, 0);
            assert!(out.iter().all(|x| x.is_finite()));
            let mut buf = [0u8; 64];
            let length = tempo_calibration_text_v1(calibration, 2, 0, buf.as_mut_ptr(), 64);
            assert_eq!(&buf[..length as usize], b"rotation");
            let reason = "disabled";
            assert_eq!(
                tempo_calibration_stop_v1(calibration, reason.as_ptr(), reason.len() as u32),
                0
            );
            let status = tempo_calibration_tick_v1(
                calibration,
                0.02,
                pose.as_ptr(),
                std::ptr::null(),
                std::ptr::null(),
                0,
                out.as_mut_ptr(),
            );
            assert_eq!(status, 2);
            assert_eq!(out, [0.0; 3]);
            let length = tempo_calibration_text_v1(calibration, 0, 0, std::ptr::null_mut(), 0);
            let mut text = vec![0u8; length as usize];
            tempo_calibration_text_v1(calibration, 0, 0, text.as_mut_ptr(), length as u32);
            let result: serde_json::Value = serde_json::from_slice(&text).unwrap();
            assert_eq!(result["schema"], "tempo.calibration/v1");
            assert_eq!(result["routines"][0]["outcome"], "stopped");
            let previous = r#"{"schema":"tempo.calibration/v1","measured":{"lagS":0.05}}"#;
            let length = tempo_calibration_merged_v1(
                calibration,
                previous.as_ptr(),
                previous.len() as u32,
                std::ptr::null_mut(),
                0,
            );
            let mut text = vec![0u8; length as usize];
            tempo_calibration_merged_v1(
                calibration,
                previous.as_ptr(),
                previous.len() as u32,
                text.as_mut_ptr(),
                length as u32,
            );
            let merged: serde_json::Value = serde_json::from_slice(&text).unwrap();
            assert_eq!(merged["measured"]["lagS"], 0.05);
            tempo_calibration_free_v1(calibration);
            let bad = "{}";
            assert!(tempo_calibration_new_v1(bad.as_ptr(), 2).is_null());
        }
    }
    // END TEMPO CALIBRATION ADDITIVE BOUNDARY

    #[test]
    fn replanner_is_complete_becomes_true_after_duration() {
        let toml = minimal_pack_toml();
        let pack_ptr = unsafe { tempo_load_pack(toml.as_ptr(), toml.len() as u32) };
        let config = default_config(pack_ptr);
        let replanner_ptr = unsafe { tempo_replanner_new(&config) };

        assert!(!unsafe { tempo_replanner_is_complete(replanner_ptr, 0.0) });
        // Way past any reasonable trajectory duration for an 8m straight path
        assert!(unsafe { tempo_replanner_is_complete(replanner_ptr, 1000.0) });

        unsafe { tempo_replanner_free(replanner_ptr) };
        unsafe { tempo_free_pack(pack_ptr) };
    }

    #[test]
    fn tracking_error_returns_reasonable_value() {
        let toml = minimal_pack_toml();
        let pack_ptr = unsafe { tempo_load_pack(toml.as_ptr(), toml.len() as u32) };
        let config = default_config(pack_ptr);
        let replanner_ptr = unsafe { tempo_replanner_new(&config) };

        // at t=0 the robot is at the start pose -> near-zero tracking error.
        let err = unsafe { tempo_replanner_tracking_error(replanner_ptr, config.start_pose, 0.0) };
        assert!(err < 0.01, "error at start should be ~0, got {}", err);

        // offset the robot 0.3 m along the +X path and 0.4 m across it. The
        // replan trigger is the CROSS-track distance, so the along-track 0.3 m is
        // ignored and the reported error is the 0.4 m perpendicular offset.
        let offset_pose = CPose2d {
            x_m: config.start_pose.x_m + 0.3,
            y_m: config.start_pose.y_m + 0.4,
            heading_rad: 0.0,
        };
        let err = unsafe { tempo_replanner_tracking_error(replanner_ptr, offset_pose, 0.0) };
        assert!(
            (err - 0.4).abs() < 0.01,
            "expected ~0.4m cross-track error, got {}",
            err
        );

        unsafe { tempo_replanner_free(replanner_ptr) };
        unsafe { tempo_free_pack(pack_ptr) };
    }

    #[test]
    fn pack_stays_alive_after_free_if_replanner_still_uses_it() {
        // this is the critical Arc-based memory safety test: Java calls
        // free_pack right after constructing the replanner. The pack must
        // still be valid inside the replanner (so ticks work) until the
        // replanner itself is freed.
        let toml = minimal_pack_toml();
        let pack_ptr = unsafe { tempo_load_pack(toml.as_ptr(), toml.len() as u32) };
        let config = default_config(pack_ptr);
        let replanner_ptr = unsafe { tempo_replanner_new(&config) };

        // Free the pack handle immediately
        unsafe { tempo_free_pack(pack_ptr) };

        // the replanner's Arc keeps the pack alive.
        let pose = CPose2d {
            x_m: 2.0,
            y_m: 5.0,
            heading_rad: 0.0,
        };
        let speeds = unsafe { tempo_replanner_tick(replanner_ptr, pose, 0.0, f64::NAN) };
        assert!(speeds.vx_mps.is_finite());

        // Freeing the replanner drops the last Arc reference.
        unsafe { tempo_replanner_free(replanner_ptr) };
        // not calling tempo_free_pack again; that would be a double-free.
    }

    #[test]
    fn standard_control_preserves_native_drivetrain_codes() {
        for scalar in [0.0, 1.5, f64::NAN, f64::INFINITY] {
            assert_eq!(
                follower_kind_from_c(0, scalar).unwrap(),
                FollowerKind::Trajectory
            );
            assert_eq!(
                follower_kind_from_c(2, scalar).unwrap(),
                FollowerKind::Differential
            );
        }
    }

    #[test]
    fn removed_control_codes_are_rejected_at_the_native_constructor() {
        let toml = minimal_pack_toml();
        let pack = unsafe { tempo_load_pack(toml.as_ptr(), toml.len() as u32) };
        assert!(!pack.is_null());
        for kind in 0..=u8::MAX {
            if kind == 0 || kind == 2 {
                continue;
            }
            let mut config = default_config(pack);
            config.follower_kind = kind;
            config.lookahead_m = 1.5;
            let handle = unsafe { tempo_replanner_new(&config) };
            assert!(
                handle.is_null(),
                "unsupported kind {kind} constructed a follower"
            );
            let message = unsafe { CStr::from_ptr(tempo_last_error()) }
                .to_str()
                .unwrap();
            assert!(
                message.contains("unsupported follower_kind"),
                "{kind}: {message}"
            );
        }
        unsafe { tempo_free_pack(pack) };
    }

    // auto runtime and prebake entry points

    fn last_error_text() -> String {
        let ptr = tempo_last_error();
        assert!(!ptr.is_null(), "expected the error slot to be set");
        unsafe { CStr::from_ptr(ptr) }.to_str().unwrap().to_string()
    }

    /// One straight leg on the minimal pack, in the wire form the route
    /// serializers emit, planned in the tick that needs each plan so every
    /// run repeats tick for tick (`planningMode`).
    fn minimal_route_json() -> &'static str {
        r#"{
  "schema": "tempo.sequencing-route/v1",
  "originAlliance": "BLUE",
  "startPose": [2.0, 5.0, 0.0],
  "config": {
    "planningMode": "replay",
    "robotRadiusM": 0.4,
    "gains": [3.0, 0.0, 0.1, 4.0, 0.0, 0.1],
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
    "maxAngularVelocityRadS": 0.0,
    "followerLatencyS": 0.0,
    "footprintPlainCircle": true
  },
  "avoidZoneMask": "0",
  "segments": [
    {
      "target": [6.0, 5.0],
      "constraints": [2.0, 2.0, 5.0, 0.0, 0.0, 0.0],
      "rotation": { "startHeadingRad": 0.0, "faceTravel": false, "keyframes": [] },
      "runBefore": [],
      "runDuring": [],
      "runAfter": [],
      "triggers": [],
      "hasUntil": false,
      "followBase": "TRAJECTORY",
      "followScalar": 0.0,
      "curveStyle": "SMOOTH",
      "advanced": false
    }
  ]
}"#
    }

    /// a pack and a live auto runtime on `minimal_route_json`.
    fn auto_for_test() -> (*mut c_void, *mut c_void) {
        let toml = minimal_pack_toml().as_bytes();
        let pack_ptr = unsafe { tempo_load_pack(toml.as_ptr(), toml.len() as u32) };
        assert!(!pack_ptr.is_null());
        let route = minimal_route_json().as_bytes();
        let auto = unsafe { tempo_auto_new(pack_ptr, route.as_ptr(), route.len() as u32, 0) };
        assert!(!auto.is_null(), "{}", last_error_text());
        (pack_ptr, auto)
    }

    /// One `tempo_auto_tick` with no host answers; returns the status and
    /// the command written.
    unsafe fn auto_tick_at(auto: *mut c_void, pose: [f64; 3], now_s: f64) -> (i32, [f64; 3]) {
        let mut speeds = [f64::NAN; 3];
        let rc = tempo_auto_tick(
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
            std::ptr::null_mut(),
            0,
        );
        (rc, speeds)
    }

    fn guarded_runtime_for_test() -> crate::auto_runtime::AutoRuntime {
        let mut route: serde_json::Value = serde_json::from_str(minimal_route_json()).unwrap();
        route["segments"][0]["hasUntil"] = true.into();
        let mut second = route["segments"][0].clone();
        second["target"] = serde_json::json!([8.0, 5.0]);
        second["hasUntil"] = false.into();
        route["segments"].as_array_mut().unwrap().push(second);
        let (config, start, segments) =
            crate::auto_runtime::route_from_json(&route.to_string()).unwrap();
        crate::auto_runtime::AutoRuntime::new(
            Arc::new(parse_game_pack(minimal_pack_toml()).unwrap()),
            config,
            start,
            segments,
            Alliance::Blue,
        )
    }

    #[test]
    fn auto_nonfinite_transition_tick_leaves_the_sequencer_unchanged() {
        use crate::auto_runtime::{AutoPhase, AutoTick, AutoTickInputs};
        let pose = Pose2d {
            x_m: 2.0,
            y_m: 5.0,
            theta_rad: 0.0,
        };
        for (bad_pose, bad_time) in [
            (pose, f64::NAN),
            (pose, f64::INFINITY),
            (
                Pose2d {
                    x_m: f64::NAN,
                    ..pose
                },
                0.02,
            ),
            (
                Pose2d {
                    y_m: f64::INFINITY,
                    ..pose
                },
                0.02,
            ),
            (
                Pose2d {
                    theta_rad: f64::NAN,
                    ..pose
                },
                0.02,
            ),
        ] {
            let mut runtime = guarded_runtime_for_test();
            runtime.tick(pose, 0.0, AutoTickInputs::default());
            runtime.drain_fired();
            assert_eq!(runtime.phase(), AutoPhase::Driving);
            let output = runtime.tick(
                bad_pose,
                bad_time,
                AutoTickInputs {
                    until: true,
                    ..Default::default()
                },
            );
            assert_eq!(output, AutoTick::Command(ChassisSpeeds::ZERO));
            assert_eq!(
                runtime.current_segment_index(),
                0,
                "invalid input consumed endWhen"
            );
            assert_eq!(runtime.phase(), AutoPhase::Driving);
            assert!(runtime.drain_fired().is_empty());
            assert_eq!(runtime.segment_elapsed_s(0.02), 0.02);
            runtime.notify_segment_failed(f64::NAN);
            runtime.notify_segment_arrived_by_tolerance(f64::INFINITY);
            assert_eq!(runtime.phase(), AutoPhase::Driving);
            runtime.tick(pose, 0.02, AutoTickInputs::default());
            assert_eq!(runtime.current_segment_index(), 0);
        }
    }

    #[test]
    fn auto_warm_preserves_guard_and_first_tick_clock() {
        use crate::auto_runtime::{AutoPhase, AutoTickInputs};
        let mut runtime = guarded_runtime_for_test();
        let pose = runtime.runtime_start_pose();
        // the wrapper warm contract must not evaluate the disabled-period guard.
        assert!(runtime.warm());
        assert!(runtime.warm());
        assert_eq!(runtime.phase(), AutoPhase::NotStarted);
        assert_eq!(runtime.current_segment_index(), 0);
        assert!(runtime.elapsed_s(123.0).is_nan());
        assert!(runtime.drain_fired().is_empty());
        let mut cold = guarded_runtime_for_test();
        for now in [123.0, 123.02, 123.04] {
            assert_eq!(
                runtime.tick(pose, now, AutoTickInputs::default()),
                cold.tick(pose, now, AutoTickInputs::default())
            );
            assert_eq!(runtime.segment_elapsed_s(now), cold.segment_elapsed_s(now));
        }
    }

    #[test]
    fn auto_warm_defers_hooks_and_rebases_after_blocking() {
        use crate::auto_runtime::AutoPhase;
        let toml = minimal_pack_toml().as_bytes();
        let pack = unsafe { tempo_load_pack(toml.as_ptr(), toml.len() as u32) };
        // keep an explicit blocking phase between first tick and first drive.
        let mut route: serde_json::Value = serde_json::from_str(minimal_route_json()).unwrap();
        route["segments"][0]["runBefore"] = serde_json::json!(["prepare"]);
        route["segments"][0]["runDuring"] = serde_json::json!(["drive"]);
        route["segments"][0]["triggers"] = serde_json::json!([
            {"label":"route-start", "mode":"AUTO_SECONDS", "value":0.0},
            {"label":"drive-start", "mode":"SEGMENT_SECONDS", "value":0.0}
        ]);
        let route = route.to_string();
        let warmed = unsafe { tempo_auto_new(pack, route.as_ptr(), route.len() as u32, 0) };
        let cold = unsafe { tempo_auto_new(pack, route.as_ptr(), route.len() as u32, 0) };
        unsafe {
            assert_eq!(tempo_auto_warm(warmed), 1);
            assert_eq!(tempo_auto_warm(warmed), 1);
            let runtime = &mut (*(warmed as *mut AutoHandle)).runtime;
            assert_eq!(runtime.phase(), AutoPhase::NotStarted);
            assert!(runtime.drain_fired().is_empty());
            assert!(runtime.elapsed_s(100.0).is_nan());
            assert_eq!(runtime.planned_poses(8).len(), 8);
            for handle in [warmed, cold] {
                let runtime = &mut (*(handle as *mut AutoHandle)).runtime;
                runtime.tick(runtime.runtime_start_pose(), 100.0, Default::default());
                assert_eq!(runtime.phase(), AutoPhase::PreBlocking);
                assert_eq!(
                    runtime.drain_fired().len(),
                    1,
                    "route clock trigger fires on first tick"
                );
                runtime.notify_blocking_done(f64::NAN);
                assert_eq!(runtime.phase(), AutoPhase::PreBlocking);
                runtime.notify_blocking_done(110.0);
                assert_eq!(runtime.phase(), AutoPhase::Driving);
                assert_eq!(runtime.elapsed_s(110.0), 10.0);
                assert_eq!(runtime.segment_elapsed_s(110.0), 0.0);
                assert_eq!(
                    runtime.drain_fired().len(),
                    1,
                    "runDuring starts at drive handoff"
                );
                runtime.tick(runtime.runtime_start_pose(), 110.0, Default::default());
                assert_eq!(
                    runtime.drain_fired().len(),
                    1,
                    "segment time trigger starts at drive handoff"
                );
                assert_eq!(tempo_auto_warm(handle), 0, "warm is inert once started");
            }
            for now in [110.02, 110.1, 110.2] {
                assert_eq!(
                    auto_tick_at(warmed, [2.0, 5.0, 0.0], now),
                    auto_tick_at(cold, [2.0, 5.0, 0.0], now)
                );
            }
            tempo_auto_free(warmed);
            tempo_auto_free(cold);
            tempo_free_pack(pack);
        }
    }

    #[test]
    fn auto_warm_null_handle_reports_a_fault() {
        assert_eq!(unsafe { tempo_auto_warm(std::ptr::null_mut()) }, -1);
        assert!(last_error_text().contains("null"));
    }

    #[test]
    fn auto_warm_rebuilds_at_a_changed_first_pose() {
        let mut warmed = guarded_runtime_for_test();
        let mut cold = guarded_runtime_for_test();
        assert!(warmed.warm());
        let start = warmed.runtime_start_pose();
        let moved = Pose2d {
            y_m: start.y_m + 0.1,
            ..start
        };
        for now in [10.0, 10.02, 10.1] {
            assert_eq!(
                warmed.tick(moved, now, Default::default()),
                cold.tick(moved, now, Default::default())
            );
        }
        assert_eq!(warmed.planned_poses(16), cold.planned_poses(16));
    }

    #[test]
    fn auto_nonfinite_ffi_clock_does_not_drain_pending_hooks() {
        let toml = minimal_pack_toml().as_bytes();
        let pack = unsafe { tempo_load_pack(toml.as_ptr(), toml.len() as u32) };
        let mut route: serde_json::Value = serde_json::from_str(minimal_route_json()).unwrap();
        route["segments"][0]["runDuring"] = serde_json::json!(["start-drive"]);
        let route = route.to_string();
        let auto = unsafe { tempo_auto_new(pack, route.as_ptr(), route.len() as u32, 0) };
        unsafe {
            let runtime = &mut (*(auto as *mut AutoHandle)).runtime;
            runtime.tick(runtime.runtime_start_pose(), 0.0, Default::default());
            let phase = runtime.phase();
            for now in [f64::NAN, f64::INFINITY] {
                let (rc, speeds) = auto_tick_at(auto, [2.0, 5.0, 0.0], now);
                assert_eq!(rc, 0);
                assert_eq!(speeds, [0.0; 3]);
                assert!(last_error_text().contains("finite time"));
                assert_eq!((*(auto as *mut AutoHandle)).runtime.phase(), phase);
                assert_eq!(tempo_auto_segment_elapsed(auto, 0.02), 0.02);
            }
            assert_eq!((*(auto as *mut AutoHandle)).runtime.drain_fired().len(), 1);
            assert!(auto_tick_at(auto, [2.0, 5.0, 0.0], 0.02).0 >= 0);
            assert!(tempo_last_error().is_null());
            tempo_auto_free(auto);
            tempo_free_pack(pack);
        }
    }

    #[cfg(debug_assertions)]
    #[test]
    fn auto_panic_injection_cannot_be_consumed_by_another_handle() {
        let (pack, target) = auto_for_test();
        let route = minimal_route_json().as_bytes();
        let other = unsafe { tempo_auto_new(pack, route.as_ptr(), route.len() as u32, 0) };
        unsafe { auto_runtime_test_inject_panic_once(target) };
        let (other_rc, _) = unsafe { auto_tick_at(other, [2.0, 5.0, 0.0], 0.0) };
        let (target_rc, _) = unsafe { auto_tick_at(target, [2.0, 5.0, 0.0], 0.0) };
        unsafe {
            tempo_auto_free(target);
            tempo_auto_free(other);
            tempo_free_pack(pack);
        }
        assert!(other_rc >= 0, "another handle stole the injected panic");
        assert_eq!(target_rc, -1);
    }

    #[test]
    fn replanner_new_rejects_non_finite_gains_constraints_and_start_time() {
        let toml = minimal_pack_toml();
        let pack_ptr = unsafe { tempo_load_pack(toml.as_ptr(), toml.len() as u32) };
        assert!(!pack_ptr.is_null());

        let mut config = default_config(pack_ptr);
        config.gains.kp_xy = f64::NAN;
        assert!(unsafe { tempo_replanner_new(&config) }.is_null());
        assert!(last_error_text().contains("kp_xy"), "{}", last_error_text());

        let mut config = default_config(pack_ptr);
        config.constraints.max_acceleration_mps2 = f64::NAN;
        assert!(unsafe { tempo_replanner_new(&config) }.is_null());
        assert!(
            last_error_text().contains("max_acceleration_mps2"),
            "{}",
            last_error_text()
        );

        for bad in [f64::NAN, f64::INFINITY] {
            let mut config = default_config(pack_ptr);
            config.start_time_s = bad;
            assert!(unsafe { tempo_replanner_new(&config) }.is_null());
            assert!(
                last_error_text().contains("start_time_s"),
                "{}",
                last_error_text()
            );
        }

        // the steer-rate cap keeps its documented disabled value.
        let mut config = default_config(pack_ptr);
        config.constraints.max_steer_rate_radps = f64::INFINITY;
        let replanner_ptr = unsafe { tempo_replanner_new(&config) };
        assert!(!replanner_ptr.is_null(), "{}", last_error_text());
        unsafe { tempo_replanner_free(replanner_ptr) };
        unsafe { tempo_free_pack(pack_ptr) };
    }

    #[test]
    fn set_gains_rejects_non_finite_and_keeps_the_running_gains() {
        let toml = minimal_pack_toml();
        let pack_ptr = unsafe { tempo_load_pack(toml.as_ptr(), toml.len() as u32) };
        let config = default_config(pack_ptr);
        let replanner_ptr = unsafe { tempo_replanner_new(&config) };
        assert!(!replanner_ptr.is_null());
        let pose = CPose2d {
            x_m: 2.1,
            y_m: 5.05,
            heading_rad: 0.0,
        };
        let before = unsafe { tempo_replanner_tick(replanner_ptr, pose, 0.2, f64::NAN) };
        assert!(before.vx_mps.is_finite() && before.vy_mps.is_finite());

        let mut gains = config.gains;
        gains.kp_theta = f64::NAN;
        unsafe { tempo_replanner_set_gains(replanner_ptr, &gains) };
        assert!(
            last_error_text().contains("kp_theta"),
            "{}",
            last_error_text()
        );

        let after = unsafe { tempo_replanner_tick(replanner_ptr, pose, 0.22, f64::NAN) };
        assert!(
            after.vx_mps.is_finite() && after.vy_mps.is_finite() && after.omega_rad_ps.is_finite(),
            "rejected gains must leave the follower driving: {after:?}"
        );
        // the running gains are the ones that were there, not zero: an
        // untouched twin ticked the same way commands the same thing.
        let twin_ptr = unsafe { tempo_replanner_new(&config) };
        assert!(!twin_ptr.is_null());
        let _ = unsafe { tempo_replanner_tick(twin_ptr, pose, 0.2, f64::NAN) };
        let twin = unsafe { tempo_replanner_tick(twin_ptr, pose, 0.22, f64::NAN) };
        assert_eq!(
            (after.vx_mps, after.vy_mps, after.omega_rad_ps),
            (twin.vx_mps, twin.vy_mps, twin.omega_rad_ps),
            "the rejected set must leave the gains exactly as they were"
        );
        unsafe { tempo_replanner_free(twin_ptr) };

        // a finite set still lands and clears the slot.
        unsafe { tempo_replanner_set_gains(replanner_ptr, &config.gains) };
        assert!(tempo_last_error().is_null());
        unsafe { tempo_replanner_free(replanner_ptr) };
        unsafe { tempo_free_pack(pack_ptr) };
    }

    #[test]
    fn rebase_time_ignores_a_non_finite_now_with_an_error() {
        let toml = minimal_pack_toml();
        let pack_ptr = unsafe { tempo_load_pack(toml.as_ptr(), toml.len() as u32) };
        let config = default_config(pack_ptr);
        let replanner_ptr = unsafe { tempo_replanner_new(&config) };
        assert!(!replanner_ptr.is_null());
        // Drive for a second so the profile is well into its cruise.
        let mut pose = CPose2d {
            x_m: 2.0,
            y_m: 5.0,
            heading_rad: 0.0,
        };
        let mut before = CChassisSpeeds {
            vx_mps: 0.0,
            vy_mps: 0.0,
            omega_rad_ps: 0.0,
        };
        for i in 0..50 {
            let t = 0.02 * i as f64;
            before = unsafe { tempo_replanner_tick(replanner_ptr, pose, t, f64::NAN) };
            pose.x_m += before.vx_mps * 0.02;
            pose.y_m += before.vy_mps * 0.02;
        }
        assert!(before.vx_mps > 0.5, "cruise speed expected, got {before:?}");

        unsafe { tempo_replanner_rebase_time(replanner_ptr, f64::NAN) };
        assert!(last_error_text().contains("now_s"), "{}", last_error_text());

        let after = unsafe { tempo_replanner_tick(replanner_ptr, pose, 1.0, f64::NAN) };
        assert!(
            after.vx_mps.is_finite() && after.vx_mps > 0.5 * before.vx_mps,
            "a rejected rebase must not collapse the command: before {before:?}, after {after:?}"
        );

        unsafe { tempo_replanner_rebase_time(replanner_ptr, 1.0) };
        assert!(tempo_last_error().is_null());
        unsafe { tempo_replanner_free(replanner_ptr) };
        unsafe { tempo_free_pack(pack_ptr) };
    }

    #[test]
    fn auto_apply_gains_rejects_non_finite_and_keeps_driving() {
        let (pack_ptr, auto) = auto_for_test();
        let (rc, _) = unsafe { auto_tick_at(auto, [2.0, 5.0, 0.0], 0.0) };
        assert!(rc >= 0);
        let (rc, before) = unsafe { auto_tick_at(auto, [2.0, 5.0, 0.0], 0.2) };
        assert!(rc >= 0);
        assert!(before.iter().all(|v| v.is_finite()));

        unsafe { tempo_auto_apply_gains(auto, 3.0, 0.0, 0.1, f64::INFINITY, 0.0, 0.1) };
        assert!(
            last_error_text().contains("kp_theta"),
            "{}",
            last_error_text()
        );

        let (rc, after) = unsafe { auto_tick_at(auto, [2.0, 5.0, 0.0], 0.22) };
        assert!(rc >= 0);
        assert!(
            after.iter().all(|v| v.is_finite()),
            "rejected gains must leave the auto driving: {after:?}"
        );
        unsafe { tempo_auto_apply_gains(auto, 3.0, 0.0, 0.1, 4.0, 0.0, 0.1) };
        assert!(tempo_last_error().is_null());
        unsafe { tempo_auto_free(auto) };
        unsafe { tempo_free_pack(pack_ptr) };
    }

    // `replanner_via_capped_test_inject_panic_once` arms a latch that only
    // exists under `debug_assertions`; in release the build succeeds and
    // the null assertion below would fail against a healthy call.
    #[cfg(debug_assertions)]
    #[test]
    fn via_capped_reports_a_panic_as_a_panic() {
        let toml = minimal_pack_toml();
        let pack_ptr = unsafe { tempo_load_pack(toml.as_ptr(), toml.len() as u32) };
        let config = default_config(pack_ptr);
        let vias = [CPoint2d { x_m: 6.0, y_m: 6.0 }];
        let caps = [1.0f64];

        replanner_via_capped_test_inject_panic_once();
        let handle =
            unsafe { tempo_replanner_new_via_capped(&config, vias.as_ptr(), caps.as_ptr(), 1) };
        assert!(handle.is_null());
        let err = last_error_text();
        assert!(
            err.contains("panic in tempo_replanner_new_via_capped")
                && err.contains("injected via-cap install panic"),
            "{err}"
        );

        // the latch is spent: the same construction now succeeds.
        let handle =
            unsafe { tempo_replanner_new_via_capped(&config, vias.as_ptr(), caps.as_ptr(), 1) };
        assert!(!handle.is_null(), "{}", last_error_text());
        unsafe { tempo_replanner_free(handle) };
        unsafe { tempo_free_pack(pack_ptr) };
    }

    #[test]
    fn sim_physics_new_clears_a_stale_error_on_entry() {
        // Leave a stale message in the slot from an unrelated failure.
        assert!(unsafe { tempo_load_pack(std::ptr::null(), 0) }.is_null());
        assert!(!tempo_last_error().is_null());
        let sim = unsafe { tempo_sim_physics_new(1.0, 2.0, 0.0, 0.02, 0.0, 0.0, 0.0, 0.0, 0.0, 7) };
        assert!(!sim.is_null());
        assert!(
            tempo_last_error().is_null(),
            "a successful construction must not leave a stale error: {}",
            last_error_text()
        );
        unsafe { tempo_sim_physics_free(sim) };
        // a rejected construction still reports its own message.
        let sim = unsafe { tempo_sim_physics_new(1.0, 2.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 7) };
        assert!(sim.is_null());
        assert!(last_error_text().contains("tick_s > 0"));
    }

    #[test]
    fn pose_samplers_clamp_a_huge_count_before_sampling() {
        let cap = POSE_SAMPLE_CAP as usize;
        let mut out = vec![f64::NAN; 3 * cap];

        let toml = minimal_pack_toml();
        let pack_ptr = unsafe { tempo_load_pack(toml.as_ptr(), toml.len() as u32) };
        let config = default_config(pack_ptr);
        let replanner_ptr = unsafe { tempo_replanner_new(&config) };
        assert!(!replanner_ptr.is_null());
        let n = unsafe { tempo_replanner_planned_poses(replanner_ptr, u32::MAX, out.as_mut_ptr()) };
        assert_eq!(n as usize, cap, "the count is clamped, not honoured");
        assert!(
            out.iter().all(|v| v.is_finite()),
            "every slot up to the cap is written"
        );
        unsafe { tempo_replanner_free(replanner_ptr) };
        unsafe { tempo_free_pack(pack_ptr) };

        let (pack_ptr, auto) = auto_for_test();
        let (rc, _) = unsafe { auto_tick_at(auto, [2.0, 5.0, 0.0], 0.0) };
        assert!(rc >= 0);
        out.fill(f64::NAN);
        let n = unsafe { tempo_auto_planned_poses(auto, u32::MAX, out.as_mut_ptr()) };
        assert_eq!(n as usize, cap);
        assert!(out.iter().all(|v| v.is_finite()));
        // below the cap the requested count is honoured as before.
        let n = unsafe { tempo_auto_planned_poses(auto, 250, out.as_mut_ptr()) };
        assert_eq!(n, 250);
        unsafe { tempo_auto_free(auto) };
        unsafe { tempo_free_pack(pack_ptr) };
    }

    #[test]
    fn auto_tick_null_paths_zero_the_command_and_set_the_error() {
        let (pack_ptr, auto) = auto_for_test();
        let mut speeds = [1.5, -2.0, 0.3];
        let rc = unsafe {
            tempo_auto_tick(
                std::ptr::null_mut(),
                2.0,
                5.0,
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
            )
        };
        assert_eq!(rc, -1);
        assert_eq!(speeds, [0.0; 3], "a null handle must still write a stop");
        assert!(last_error_text().contains("null"), "{}", last_error_text());

        let rc = unsafe {
            tempo_auto_tick(
                auto,
                2.0,
                5.0,
                0.0,
                0.0,
                0,
                0,
                0,
                std::ptr::null(),
                0,
                std::ptr::null_mut(),
                std::ptr::null_mut(),
                0,
            )
        };
        assert_eq!(rc, -1);
        assert!(
            last_error_text().contains("out_speeds"),
            "{}",
            last_error_text()
        );
        unsafe { tempo_auto_free(auto) };
        unsafe { tempo_free_pack(pack_ptr) };
    }

    // `auto_runtime_test_inject_panic_once` arms a latch that only exists
    // under `debug_assertions`; in release the tick runs normally and the
    // -1 assertions below would fail against a healthy tick.
    #[cfg(debug_assertions)]
    #[test]
    fn auto_tick_panic_zeroes_the_command_reports_it_and_poisons_the_handle() {
        let (pack_ptr, auto) = auto_for_test();
        let (rc, _) = unsafe { auto_tick_at(auto, [2.0, 5.0, 0.0], 0.0) };
        assert!(rc >= 0);
        let (rc, before) = unsafe { auto_tick_at(auto, [2.0, 5.0, 0.0], 0.2) };
        assert!(rc >= 0);
        assert!(before.iter().all(|v| v.is_finite()));

        unsafe { auto_runtime_test_inject_panic_once(auto) };
        let mut speeds = before;
        let rc = unsafe {
            tempo_auto_tick(
                auto,
                2.0,
                5.0,
                0.0,
                0.22,
                0,
                0,
                0,
                std::ptr::null(),
                0,
                speeds.as_mut_ptr(),
                std::ptr::null_mut(),
                0,
            )
        };
        assert_eq!(rc, -1, "a caught panic must report -1");
        assert_eq!(speeds, [0.0; 3], "a caught panic must write a stop");
        let err = last_error_text();
        assert!(
            err.contains("panic in tempo_auto_tick")
                && err.contains("injected auto runtime tick panic"),
            "{err}"
        );

        // the latch: the panic is not re-armed, and the next tick still fails.
        let mut speeds = before;
        let rc = unsafe {
            tempo_auto_tick(
                auto,
                2.0,
                5.0,
                0.0,
                0.24,
                0,
                0,
                0,
                std::ptr::null(),
                0,
                speeds.as_mut_ptr(),
                std::ptr::null_mut(),
                0,
            )
        };
        assert_eq!(rc, -1, "a poisoned handle must keep failing");
        assert_eq!(speeds, [0.0; 3]);
        assert!(
            last_error_text().contains("poisoned"),
            "{}",
            last_error_text()
        );
        let (rc, speeds) = unsafe { auto_tick_at(auto, [2.0, 5.0, 0.0], 0.26) };
        assert_eq!(rc, -1);
        assert_eq!(speeds, [0.0; 3]);

        // a fresh handle on the same pack is unaffected.
        let route = minimal_route_json().as_bytes();
        let fresh = unsafe { tempo_auto_new(pack_ptr, route.as_ptr(), route.len() as u32, 0) };
        assert!(!fresh.is_null());
        let (rc, speeds) = unsafe { auto_tick_at(fresh, [2.0, 5.0, 0.0], 0.0) };
        assert!(rc >= 0);
        assert!(speeds.iter().all(|v| v.is_finite()));
        unsafe { tempo_auto_free(fresh) };
        unsafe { tempo_auto_free(auto) };
        unsafe { tempo_free_pack(pack_ptr) };
    }

    #[test]
    fn first_auto_tick_rejects_a_non_finite_time_and_holds_without_a_pose() {
        let (pack_ptr, auto) = auto_for_test();
        let (rc, speeds) = unsafe { auto_tick_at(auto, [2.0, 5.0, 0.0], f64::NAN) };
        assert_eq!(
            rc, 0,
            "a NaN clock on the first tick is skipped, not a fault"
        );
        assert_eq!(speeds, [0.0; 3]);
        assert!(
            last_error_text().contains("first auto tick"),
            "{}",
            last_error_text()
        );
        assert_eq!(
            unsafe { tempo_auto_phase(auto) },
            0,
            "the route must not have started"
        );

        let (rc, speeds) = unsafe { auto_tick_at(auto, [f64::NAN, 5.0, 0.0], 0.0) };
        assert_eq!(
            rc, 0,
            "a first tick without a pose runs as a loop of the route and returns 0"
        );
        assert_eq!(speeds, [0.0; 3]);
        assert!(tempo_last_error().is_null(), "{}", last_error_text());
        assert_eq!(
            unsafe { tempo_auto_phase(auto) },
            0,
            "no leg starts before a pose"
        );

        // a finite first tick starts the route and the clock.
        let (rc, _) = unsafe { auto_tick_at(auto, [2.0, 5.0, 0.0], 0.0) };
        assert!(rc >= 0);
        assert!(tempo_last_error().is_null());
        assert_ne!(unsafe { tempo_auto_phase(auto) }, 0);
        for i in 1..20 {
            let (rc, speeds) = unsafe { auto_tick_at(auto, [2.0, 5.0, 0.0], 0.02 * i as f64) };
            assert!(rc >= 0);
            assert!(speeds.iter().all(|v| v.is_finite()));
        }
        // mid-route a NaN pose is skipped, not fatal.
        let (rc, _) = unsafe { auto_tick_at(auto, [f64::NAN, 5.0, 0.0], 0.42) };
        assert!(rc >= 0, "a mid-route NaN pose is tolerated");
        let (rc, speeds) = unsafe { auto_tick_at(auto, [2.2, 5.0, 0.0], 0.44) };
        assert!(rc >= 0);
        assert!(speeds.iter().all(|v| v.is_finite()));
        unsafe { tempo_auto_free(auto) };
        unsafe { tempo_free_pack(pack_ptr) };
    }

    #[test]
    fn prebake_rejects_a_null_footprint_with_a_nonzero_length() {
        let toml = minimal_pack_toml().as_bytes();
        let pack_ptr = unsafe { tempo_load_pack(toml.as_ptr(), toml.len() as u32) };
        assert!(!pack_ptr.is_null());
        // a non-circle outline of eight vertices with no vertex array behind
        // it: the only path that reads through `footprint_xy`.
        let rc = unsafe { tempo_auto_prebake_field(pack_ptr, 0, 0.4, std::ptr::null(), 8, 0, 0) };
        assert_eq!(
            rc, -1,
            "a null outline with a nonzero length must be an error"
        );
        let err = unsafe { CStr::from_ptr(tempo_last_error()) }
            .to_str()
            .unwrap();
        assert!(err.contains("footprint_xy is null"), "{err}");
        // the circle rule skips the outline, so null is fine there.
        let rc = unsafe { tempo_auto_prebake_field(pack_ptr, 0, 0.4, std::ptr::null(), 8, 1, 0) };
        assert_eq!(rc, 0);
        assert!(tempo_last_error().is_null());
        unsafe { tempo_free_pack(pack_ptr) };
    }
}

// ABI layout pins
//
// A layout mismatch between the library and a binding reads and writes the
// wrong bytes across the FFI boundary without any error. Rust repr(C) sizes
// and offsets must match cpp/include/tempo/detail/Native.h, Java
// FfiLayoutParityTest, and Python test_ffi_layout_parity. ABI changes require
// coordinated wrapper and pin updates. Offset checks also detect equal-sized
// field swaps such as ki_xy/kd_xy, which leave sizeof unchanged.

/// CReplannerConfig's pointers make its layout width-dependent, and no Rust
/// test runs on a 32-bit target, so a 32-bit build (the roboRIO's
/// arm-linux-gnueabi: 4-byte pointers, 8-byte f64 and u64 alignment) checks
/// the layout as it compiles. The size and the `settings` and
/// `follower_latency_s` offsets are the 32-bit static_asserts in Native.h;
/// the other offsets follow from the same alignment rules.
#[cfg(target_pointer_width = "32")]
const _: () = {
    // `core::mem::offset_of!` needs Rust 1.77 (MSRV is 1.75). A field's
    // offset is the distance from an uninitialized value's base to the field.
    macro_rules! offset {
        ($field:ident) => {{
            let config = core::mem::MaybeUninit::<CReplannerConfig>::uninit();
            let base = config.as_ptr();
            // SAFETY: `addr_of!` names the field without reading it or making
            // a reference, and both pointers lie within `config`.
            unsafe {
                (core::ptr::addr_of!((*base).$field) as *const u8).offset_from(base as *const u8)
                    as usize
            }
        }};
    }
    macro_rules! assert_offsets {
        ($($field:ident: $offset:literal),+ $(,)?) => {
            $(
                assert!(
                    offset!($field) == $offset,
                    concat!(
                        "CReplannerConfig.",
                        stringify!($field),
                        " moved from its 32-bit offset"
                    )
                );
            )+
        };
    }
    assert!(
        core::mem::size_of::<CReplannerConfig>() == 368,
        "CReplannerConfig is not the 368 bytes Native.h pins on a 32-bit target"
    );
    assert_offsets! {
        pack: 0,
        alliance: 4,
        robot_radius_m: 8,
        footprint_vertices_ptr: 16,
        footprint_vertex_count: 20,
        extension: 24,
        constraints: 56,
        gains: 104,
        start_heading_rad: 152,
        face_travel: 160,
        rotation_keyframes_ptr: 164,
        rotation_keyframe_count: 168,
        end_position: 176,
        settings: 192,
        start_pose: 232,
        start_time_s: 256,
        avoid_zone_mask: 264,
        extra_rects_ptr: 272,
        extra_rect_count: 276,
        extra_circles_ptr: 280,
        extra_circle_count: 284,
        keep_in_rects_ptr: 288,
        keep_in_rect_count: 292,
        keep_in_circles_ptr: 296,
        keep_in_circle_count: 300,
        cross_order_ptr: 304,
        cross_order_count: 308,
        terrain_cross_speed_ptr: 312,
        terrain_cross_speed_count: 316,
        follower_kind: 320,
        lookahead_m: 328,
        track_m: 336,
        curve_mode: 344,
        max_angular_velocity_rad_s: 352,
        follower_latency_s: 360,
    }
};

#[cfg(test)]
mod layout_tests {
    use super::*;
    use std::mem::size_of;

    /// `core::mem::offset_of!` needs Rust 1.77 (MSRV is 1.75), so compute the
    /// offset from a `MaybeUninit` base pointer. `addr_of!` on a raw-pointer
    /// place projection never materializes an intermediate reference, so this
    /// is sound for uninitialized memory.
    macro_rules! offset_of {
        ($ty:ty, $field:ident) => {{
            let uninit = core::mem::MaybeUninit::<$ty>::uninit();
            let base = uninit.as_ptr();
            let field = unsafe { core::ptr::addr_of!((*base).$field) };
            (field as usize) - (base as usize)
        }};
    }

    macro_rules! assert_layout {
        ($ty:ty, size = $size:literal, { $($field:ident: $offset:literal),+ $(,)? }) => {
            assert_eq!(
                size_of::<$ty>(), $size,
                concat!("size_of::<", stringify!($ty), ">() drifted from the \
                         cross-language pin; update Native.h and every wrapper \
                         layout test together")
            );
            $(
                assert_eq!(
                    offset_of!($ty, $field), $offset,
                    concat!(stringify!($ty), ".", stringify!($field),
                            " offset drifted from the cross-language pin")
                );
            )+
        };
    }

    // the 12 pointer-free twins: sizes identical on every supported target
    // (fields are only f64/u8/u32/u64; f64/u64 alignment is 8 on x86-64,
    // aarch64, AND 32-bit ARM EABI). Byte counts mirror Native.h:135-146.

    #[test]
    fn cpose2d_layout_matches_the_pinned_abi() {
        assert_layout!(CPose2d, size = 24, { x_m: 0, y_m: 8, heading_rad: 16 });
    }

    #[test]
    fn cpoint2d_layout_matches_the_pinned_abi() {
        assert_layout!(CPoint2d, size = 16, { x_m: 0, y_m: 8 });
    }

    #[test]
    fn cchassis_speeds_layout_matches_the_pinned_abi() {
        assert_layout!(CChassisSpeeds, size = 24, {
            vx_mps: 0, vy_mps: 8, omega_rad_ps: 16,
        });
    }

    #[test]
    fn ctrajectory_constraints_layout_matches_the_pinned_abi() {
        assert_layout!(CTrajectoryConstraints, size = 48, {
            max_velocity_mps: 0,
            max_acceleration_mps2: 8,
            max_centripetal_mps2: 16,
            start_velocity_mps: 24,
            end_velocity_mps: 32,
            max_steer_rate_radps: 40,
        });
    }

    #[test]
    fn cfollower_gains_layout_matches_the_pinned_abi() {
        assert_layout!(CFollowerGains, size = 48, {
            kp_xy: 0, ki_xy: 8, kd_xy: 16,
            kp_theta: 24, ki_theta: 32, kd_theta: 40,
        });
    }

    #[test]
    fn creplan_settings_layout_matches_the_pinned_abi() {
        // u8 + 7 padding, 3 f64s, 2 u8s + 6 tail padding = 40 bytes; the
        // layout Native.h's "do NOT pack" static_assert warns about.
        assert_layout!(CReplanSettings, size = 40, {
            enabled: 0,
            tracking_error_threshold_m: 8,
            min_interval_s: 16,
            blend_duration_s: 24,
            async_replan: 32,
            mode: 33,
        });
    }

    #[test]
    fn crotation_keyframe_layout_matches_the_pinned_abi() {
        assert_layout!(CRotationKeyframe, size = 24, {
            at_fraction: 0, angle_rad: 8, max_turn_rate_rad_s: 16,
        });
    }

    #[test]
    fn cextra_rect_layout_matches_the_pinned_abi() {
        assert_layout!(CExtraRect, size = 32, {
            min_x: 0, min_y: 8, max_x: 16, max_y: 24,
        });
    }

    #[test]
    fn cextra_circle_layout_matches_the_pinned_abi() {
        assert_layout!(CExtraCircle, size = 24, {
            center_x: 0, center_y: 8, radius_m: 16,
        });
    }

    #[test]
    fn crobot_extension_layout_matches_the_pinned_abi() {
        assert_layout!(CRobotExtension, size = 32, {
            front_m: 0, back_m: 8, left_m: 16, right_m: 24,
        });
    }

    #[test]
    fn ccrossing_layout_matches_the_pinned_abi() {
        // u32 + 4 padding + f64 = 16 bytes.
        assert_layout!(CCrossing, size = 16, { terrain_index: 0, allowance_m: 8 });
    }

    #[test]
    fn crossing_target_metadata_has_an_independent_abi_layout() {
        assert_layout!(CCrossingTarget, size = 32, {
            crossing_index: 0, target_x_m: 8, target_y_m: 16, heading_rad: 24,
        });
    }

    #[test]
    fn ctarget_state_layout_matches_the_pinned_abi() {
        assert_layout!(CTargetState, size = 48, {
            x_m: 0, y_m: 8, heading_rad: 16,
            vx_mps: 24, vy_mps: 32, arc_length_m: 40,
        });
    }

    /// CReplannerConfig's pointers make its layout width-dependent. These
    /// 64-bit desktop/Systemcore pins match the 432-byte checks in Native.h,
    /// Java Structure.size(), and Python ctypes.sizeof.
    #[test]
    #[cfg(target_pointer_width = "64")]
    fn creplanner_config_layout_matches_the_pinned_64bit_abi() {
        assert_layout!(CReplannerConfig, size = 432, {
            pack: 0,
            alliance: 8,
            robot_radius_m: 16,
            footprint_vertices_ptr: 24,
            footprint_vertex_count: 32,
            extension: 40,
            constraints: 72,
            gains: 120,
            start_heading_rad: 168,
            face_travel: 176,
            rotation_keyframes_ptr: 184,
            rotation_keyframe_count: 192,
            end_position: 200,
            settings: 216,
            start_pose: 256,
            start_time_s: 280,
            avoid_zone_mask: 288,
            extra_rects_ptr: 296,
            extra_rect_count: 304,
            extra_circles_ptr: 312,
            extra_circle_count: 320,
            keep_in_rects_ptr: 328,
            keep_in_rect_count: 336,
            keep_in_circles_ptr: 344,
            keep_in_circle_count: 352,
            cross_order_ptr: 360,
            cross_order_count: 368,
            terrain_cross_speed_ptr: 376,
            terrain_cross_speed_count: 384,
            follower_kind: 388,
            lookahead_m: 392,
            track_m: 400,
            curve_mode: 408,
            max_angular_velocity_rad_s: 416,
            follower_latency_s: 424,
        });
    }
}
