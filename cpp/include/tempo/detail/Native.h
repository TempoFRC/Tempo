// internal C-ABI binding for the Tempo Rust core. This header is installed only
// as a tempo/detail dependency for native transport;
// robot code includes <tempo/Tempo.h> rather than this file directly.
//
// the structs below mirror the Rust `#[repr(C)]` types in
// rust/core/src/ffi.rs exactly: field order, types, and (implicit)
// padding. The same platform C ABI that Rust's repr(C) follows is what the C++
// compiler applies here, so matching field order + types matches the layout on
// both desktop (64-bit) and the roboRIO (32-bit ARM). The static_assert()s
// below catch the alignment hazards.
#pragma once

#include <cstddef>
#include <cstdint>
#include <type_traits>

namespace tempo::native {

extern "C" {

struct CPose2d {
    double x_m, y_m, heading_rad;
};
struct CPoint2d {
    double x_m, y_m;
};
struct CRobotSpeeds {
    double vx_mps, vy_mps, omega_rad_ps;
};

struct CTrajectoryConstraints {
    double max_velocity_mps, max_acceleration_mps2, max_centripetal_mps2;
    double start_velocity_mps, end_velocity_mps;
    // Appended last to match the Rust struct's ABI-stable order; 0 = disabled.
    double max_steer_rate_radps;
};
struct CFollowerGains {
    double kp_xy, ki_xy, kd_xy;
    double kp_theta, ki_theta, kd_theta;
};
// a single rotation keyframe: 3 doubles = 24 bytes. max_turn_rate_rad_s is NaN
// when there is no cap.
struct CRotationKeyframe {
    double at_fraction;
    double angle_rad;
    double max_turn_rate_rad_s;  // NaN = no cap
};
// 1-byte bool + 7 bytes padding + 3 doubles + bool + uint8_t + 6 bytes tail
// padding = 40 bytes.
struct CReplanSettings {
    bool enabled;
    double tracking_error_threshold_m;
    double min_interval_s;
    double blend_duration_s;
    bool async_replan;
    uint8_t mode;  // ReplanMode: 0 = rejoin the planned path, 1 = a new path
};
// 4 doubles = 32 bytes; there is no per-zone alliance field.
struct CExtraRect {
    double min_x, min_y, max_x, max_y;
};
// 3 doubles = 24 bytes.
struct CExtraCircle {
    double center_x, center_y, radius_m;
};
struct CRobotExtension {
    double front_m, back_m, left_m, right_m;
};
// One ordered terrain crossing (Composer::cross(...)). terrain_index
// is the pack terrain index (resolve ids via GamePack::terrain_index);
// allowance_m is the detour budget in meters (0 = minimal clip).
struct CCrossing {
    uint32_t terrain_index;
    double allowance_m;
};

struct CCrossingTarget {
    uint32_t crossing_index;
    double target_x_m;
    double target_y_m;
    double heading_rad;
};

// Mirror of CReplannerConfig in ffi.rs. Avoid-zone arrays (keep-out) and
// keep-in arrays both reuse the CExtraRect / CExtraCircle layouts.
struct CReplannerConfig {
    void* pack;
    uint8_t alliance;            // 0 = Blue, 1 = Red, 2 = Neutral
    double robot_radius_m;
    const CPoint2d* footprint_vertices_ptr;  // null when count == 0
    uint32_t footprint_vertex_count;
    CRobotExtension extension;
    CTrajectoryConstraints constraints;
    CFollowerGains gains;
    // Rotation: scalars + a contiguous CRotationKeyframe array (inserted
    // between gains and end_position to match ffi.rs exactly).
    double start_heading_rad;
    bool face_travel;            // 1 byte + 7 padding
    const CRotationKeyframe* rotation_keyframes_ptr;  // null when count == 0
    uint32_t rotation_keyframe_count;
    CPoint2d end_position;
    CReplanSettings settings;
    CPose2d start_pose;
    double start_time_s;
    uint64_t avoid_zone_mask;
    const CExtraRect* extra_rects_ptr;
    uint32_t extra_rect_count;
    const CExtraCircle* extra_circles_ptr;
    uint32_t extra_circle_count;
    const CExtraRect* keep_in_rects_ptr;
    uint32_t keep_in_rect_count;
    const CExtraCircle* keep_in_circles_ptr;
    uint32_t keep_in_circle_count;
    // ordered terrain crossings this segment threads through (the Composer's
    // `.cross(id, allowance)`), or null. Crossings are ordered and stackable,
    // each with its own detour allowance. Empty / null => cross nothing (route
    // around all terrain). Resolve ids via tempo_pack_terrain_index_by_id.
    const CCrossing* cross_order_ptr;
    uint32_t cross_order_count;
    // per-terrain cross-speed caps (m/s), indexed like the pack's terrain[];
    // null when count == 0. Non-finite / <= 0 => no cap (full speed). Sourced
    // from the robot-side TerrainConfigs.
    const double* terrain_cross_speed_ptr;
    uint32_t terrain_cross_speed_count;
    uint8_t follower_kind;          // 0=holonomic standard, 2=tank standard
    double lookahead_m;             // reserved; ignored by standard control
    double track_m;                 // differential track width (m); ignored otherwise
    uint8_t curve_mode;             // 0 = Smooth (Catmull-Rom), 1 = Straight (chord polyline)
    // Chassis max angular velocity (rad/s); 0 = unset (no cap). Appended last to match
    // the Rust struct's ABI-stable order. Slew-limits the reference heading (holonomic).
    double max_angular_velocity_rad_s;
    // Follower feedforward latency lead (s); 0 = none. Cancels residual along-track lag.
    double follower_latency_s;
};

// reference state a follower is tracking, written by tempo_replanner_target_state.
// 6 doubles = 48 bytes.
struct CTargetState {
    double x_m, y_m, heading_rad;
    double vx_mps, vy_mps, arc_length_m;
};

} // extern "C"

// Alignment hazards, sizes are identical on 32- and 64-bit platforms.
static_assert(sizeof(CPose2d) == 24, "CPose2d layout mismatch");
static_assert(sizeof(CPoint2d) == 16, "CPoint2d layout mismatch");
static_assert(sizeof(CRobotSpeeds) == 24, "CRobotSpeeds layout mismatch");
static_assert(sizeof(CTrajectoryConstraints) == 48, "CTrajectoryConstraints layout mismatch");
static_assert(sizeof(CFollowerGains) == 48, "CFollowerGains layout mismatch");
static_assert(sizeof(CRotationKeyframe) == 24, "CRotationKeyframe layout mismatch");
static_assert(sizeof(CReplanSettings) == 40, "CReplanSettings layout mismatch; do NOT pack");
static_assert(offsetof(CReplanSettings, async_replan) == 32);
static_assert(offsetof(CReplanSettings, mode) == 33);
static_assert(sizeof(CExtraRect) == 32, "CExtraRect layout mismatch");
static_assert(sizeof(CExtraCircle) == 24, "CExtraCircle layout mismatch");
static_assert(sizeof(CRobotExtension) == 32, "CRobotExtension layout mismatch");
static_assert(sizeof(CCrossing) == 16, "CCrossing layout mismatch");
static_assert(sizeof(CCrossingTarget) == 32, "CCrossingTarget layout mismatch");
static_assert(offsetof(CCrossingTarget, target_x_m) == 8);
static_assert(offsetof(CCrossingTarget, target_y_m) == 16);
static_assert(offsetof(CCrossingTarget, heading_rad) == 24);
static_assert(sizeof(CTargetState) == 48, "CTargetState layout mismatch");
// CReplannerConfig holds pointers, so its size is pointer-width-dependent and
// cannot join the platform-independent block above. Pin the 64-bit layout
// (desktop + Systemcore); the 432-byte count is computed and pinned by the
// Rust-side layout test (rust/core/src/ffi.rs, layout_tests), the
// same authority the Java/Python 64-bit pins cite. The 32-bit pins are the
// roboRIO's arm-linux-gnueabi C layout, which Rust's repr(C) follows there:
// 368 bytes, measured with clang --target=arm-unknown-linux-gnueabi
// -mcpu=cortex-a9. A mid-struct offset and the last field's are pinned as well
// as the size. No Rust test runs at that width; a 32-bit core build checks the
// same numbers, and every other field's offset, as it compiles (ffi.rs, just
// above layout_tests).
static_assert(sizeof(void*) != 8 || sizeof(CReplannerConfig) == 432,
              "CReplannerConfig 64-bit layout mismatch");
static_assert(sizeof(void*) != 4 || sizeof(CReplannerConfig) == 368,
              "CReplannerConfig 32-bit layout mismatch");
static_assert(sizeof(void*) != 4 || offsetof(CReplannerConfig, settings) == 192,
              "CReplannerConfig.settings 32-bit offset mismatch");
static_assert(sizeof(void*) != 4 || offsetof(CReplannerConfig, follower_latency_s) == 360,
              "CReplannerConfig.follower_latency_s 32-bit offset mismatch");

// Function-pointer types for every symbol the wrapper calls.
using last_error_fn               = const char* (*)();
using load_pack_fn                = void* (*)(const uint8_t*, uint32_t);
using free_pack_fn                = void (*)(void*);
using pack_field_center_fn        = uint8_t (*)(const void*, double*);
using pack_symmetry_fn            = uint8_t (*)(const void*);
using pack_is_field_center_fn     = uint8_t (*)(const void*);
// Rust returns u32 here; index keeps int32_t for its -1 "not found" sentinel.
using pack_avoid_zone_count_fn    = uint32_t (*)(const void*);
using pack_terrain_count_fn       = uint32_t (*)(const void*);
using pack_terrain_index_fn       = int32_t (*)(const void*, const uint8_t*, uint32_t);
using pack_avoid_zone_mask_fn     = uint64_t (*)(const void*, const uint8_t*, uint32_t);
using pack_avoid_zone_id_fn       = uint32_t (*)(const void*, uint32_t, uint8_t*, uint32_t);
using pack_default_avoid_mask_fn  = uint64_t (*)(const void*);
using pack_element_bounds_fn      = uint8_t (*)(const void*, const uint8_t*, uint32_t, double*);
using pack_element_kind_fn        = uint8_t (*)(const void*, const uint8_t*, uint32_t);
using pack_field_dimensions_fn    = uint8_t (*)(const void*, double*);
using pack_point_in_obstacle_fn   = uint8_t (*)(const void*, CPoint2d, uint8_t);
using pack_point_in_zone_fn       = uint8_t (*)(const void*, CPoint2d, const uint8_t*, uint32_t);
using replanner_new_fn            = void* (*)(const void*);
using replanner_new_via_fn        = void* (*)(const CReplannerConfig*, const CPoint2d*, uint32_t);
using replanner_new_via_capped_fn  = void* (*)(const CReplannerConfig*, const CPoint2d*, const double*, uint32_t);
using replanner_new_targeted_fn = void* (*)(const CReplannerConfig*, const CPoint2d*,
    const double*, uint32_t, const CCrossingTarget*, uint32_t);
using replanner_new_with_angular_acceleration_fn = void* (*)(const CReplannerConfig*, const CPoint2d*,
    const double*, uint32_t, const CCrossingTarget*, uint32_t, double);
using replanner_new_with_margin_fn = void* (*)(const CReplannerConfig*, const CPoint2d*,
    const double*, uint32_t, const CCrossingTarget*, uint32_t, double, double);
// the mecanum twin: strafe efficiency, turn radius (NaN takes it from the
// footprint) and a u8 free-heading flag, nonzero when the host picks the
// heading while driving.
using mecanum_limit_command_fn = uint8_t (*)(double, double, double, double, double, double,
    const double*, const double*, double*);
using replanner_new_mecanum_fn = void* (*)(const CReplannerConfig*, const CPoint2d*,
    const double*, uint32_t, const CCrossingTarget*, uint32_t, double, double,
    double, double, uint8_t, double, const double*, uint32_t);
using replanner_vias_passed_fn    = uint32_t (*)(void*, double);
using replanner_free_fn           = void (*)(void*);
using replanner_tick_fn           = CRobotSpeeds (*)(void*, CPose2d, double, double);
// test suites only: hold, count and release the calling thread's planning jobs
using test_plan_gate_v1_fn = uint32_t (*)(uint32_t);
// start the core's planning workers from the calling thread, whose scheduling
// they take; the urgent worker's nice value, INT32_MIN while none runs or where
// none is read
using pool_start_v1_fn = uint32_t (*)();
using pool_urgent_nice_v1_fn = int32_t (*)();
using replanner_rebase_time_fn    = void (*)(void*, double);
using replanner_is_complete_fn    = uint8_t (*)(void*, double);
using replanner_is_stalled_fn     = uint8_t (*)(void*);
using replanner_crossings_traversed_fn = uint8_t (*)(void*);
using replanner_replan_stats_fn   = void (*)(void*, uint32_t*, double*, bool*);
using replanner_set_gains_fn      = void (*)(void*, const void*);
// shared SimRun physics session (integrator + seeded realism streams).
using sim_physics_new_fn      = void* (*)(double, double, double, double, double,
                                          double, double, double, double, uint64_t);
using sim_physics_reported_fn = uint8_t (*)(void*, double*);
using sim_physics_step_fn     = uint8_t (*)(void*, double, double, double, double*);
using sim_physics_free_fn     = void (*)(void*);
using replanner_tracking_error_fn = double (*)(void*, CPose2d, double);
// Rust: f64 tempo_replanner_leg_distance_fraction_v1(handle, x_m, y_m, now_s).
using replanner_leg_distance_fraction_fn = double (*)(void*, double, double, double);
// Rust: u8 tempo_replanner_aim_turn_limit_v1(handle, now_s, f64 out[2]): a mecanum
// replanner's [rate rad/s, acceleration rad/s^2] bound on an aim's turn and 1, else 0.
using replanner_aim_turn_limit_fn = uint8_t (*)(const void*, double, double*);
// Rust: u8 tempo_aim_limited_step_v1(from, target, last_rate, dt, rate, acceleration,
// f64 out[2]): one aim step under a turn limit, [heading rad, rate rad/s].
using aim_limited_step_fn = uint8_t (*)(double, double, double, double, double, double, double*);
// Rust: u32 tempo_replanner_planned_poses(handle, u32 max_count, f64* out).
using replanner_planned_poses_fn  = uint32_t (*)(void*, uint32_t, double*);
using replanner_target_angular_velocity_fn = double (*)(const void*, double);
using replanner_target_state_fn   = uint8_t (*)(const void*, double, CTargetState*);
// Fills out the planned per-sample target heading (baked rotation, not tangent).
using replanner_sample_headings_fn = uint32_t (*)(const void*, uint32_t, double*);
using replanner_compute_fn        = CRobotSpeeds (*)(void*, CPose2d, double, double);
// The core auto sequencer (tempo_auto_*): built from
// the serialized route + runtime alliance; commands stay wrapper-side and fire
// back as (segment, kind, index) triples from auto_tick.
using auto_new_fn                  = void* (*)(void*, const uint8_t*, uint32_t, uint8_t);
using auto_warm_fn                 = int32_t (*)(void*);
// the plans a warm-up asked for that have landed and the count asked for, into
// out[0] and out[1]; and a route's later legs warmed alone, for a route whose
// first leg plans from the live pose.
using auto_warm_progress_fn        = int32_t (*)(void*, uint32_t*);
using auto_warm_later_legs_fn      = int32_t (*)(void*);
// the planning groups whose warm-up plan found no route: the first and last
// leg of each, two values a group, up to `cap` groups; returns how many.
using auto_warm_no_route_fn        = int32_t (*)(void*, uint32_t*, int32_t);
// auto_warm for a disabled robot reporting the pose x, y, theta (the tick's
// frame) at now_s: bit 1 as auto_warm returns, bit 2 where the call asked for a
// plan of the first leg from that pose, bit 4 where nothing is left to plan for
// a robot that stays there.
using auto_warm_from_fn            = int32_t (*)(void*, double, double, double, double);
// what the route's first leg drove: 0 not decided, 1 the warm-up's plan, 2 to
// 6 a plan made as the auto started and why (tempo::first_plan_label).
using auto_first_plan_source_fn    = int32_t (*)(const void*);
// a Setlist join that carries speed. flow_into: the route ends moving into the
// next drive the UTF-8 JSON request names; 1 moving, 0 at rest, -1 error.
// flow_in: the first leg starts from the robot moving at the field-frame
// velocity and turn rate; 1 or 0. expect_entry: plan the first leg ahead from
// x, y, heading, vx, vy, omega; 1 asked, 0 not. planned_exit: where the last
// plan hands over, the same six values, the handover distance and 1 into the
// next route or 0 into a drive to its start; 1 written, 0 none. flowed_out: vx, vy,
// omega and the handover distance a flowing route left; 1 written, 0 none.
using auto_flow_into_v1_fn         = int32_t (*)(void*, const uint8_t*, uint32_t);
using auto_flow_in_v1_fn           = int32_t (*)(void*, double, double, double);
using auto_expect_entry_v1_fn      = int32_t (*)(void*, const double*);
using auto_planned_exit_v1_fn      = int32_t (*)(void*, double*);
using auto_flowed_out_v1_fn        = int32_t (*)(void*, double*);
using auto_set_auto_start_fn       = int32_t (*)(void*, double);
// the host has just reset odometry to the runtime start, having read the pose
// (x, y, heading) from the getter just before it: the route rests until a tick's
// pose shows the reset, for up to 0.5 s. 1 applied, 0 refused once ticked, -1 error.
using auto_await_start_reset_v1_fn = int32_t (*)(void*, double, double, double);
using auto_tick_fn                 = int32_t (*)(void*, double, double, double, double,
                                                 uint8_t, uint64_t, uint64_t,
                                                 const double*, uint32_t,
                                                 double*, uint32_t*, uint32_t);
// auto_tick, then the runtime's status at now_s in out_status (status_cap slots), as
// auto_status writes it: one call for the tick and everything a wrapper reads after it.
using auto_tick_status_fn          = int32_t (*)(void*, double, double, double, double,
                                                 uint8_t, uint64_t, uint64_t,
                                                 const double*, uint32_t,
                                                 double*, uint32_t*, uint32_t,
                                                 double*, uint32_t);
// the status at now_s in up to cap slots, each the value the matching single query
// returns at that moment (layout in TempoAuto.cpp, `status::`); returns the slot
// count, -1 on a null handle.
using auto_status_fn               = int32_t (*)(void*, double, double*, uint32_t);
// the logging items the core computes and queues, one bit per item in the order
// of tests/fixtures/api/logging.json; 0, or -1 on a null handle.
using auto_set_log_mask_fn         = int32_t (*)(void*, uint32_t);
// the logging frame at now_s (frame_cap slots) and the queued events, 8 slots
// each with their text bytes after one another, oldest first; returns the events
// written, -1 on error.
using auto_log_fn                  = int32_t (*)(void*, double, double*, uint32_t, double*,
                                                 uint32_t, uint8_t*, uint32_t);
// the zones the current leg plans around: the slots and name bytes they take
// into out_sizes, and, when both fit, each zone as [kind, corners, x, y, ...]
// with its name and a newline; returns the zone count, -1 on error.
using auto_log_zones_fn            = int32_t (*)(void*, double*, uint32_t, uint8_t*, uint32_t,
                                                 uint32_t*);
// Give the calling thread the same lower priority as the core's background
// planning workers. Helpers call this before work that no loop waits for.
// Returns 1 when the thread has the requested scheduling policy and priority.
using run_below_the_loop_fn        = uint8_t (*)();
// Forget the drivetrain lag the routes measured and share. Called as a config
// is applied, so the routes built after it start on that config's follower
// latency and read the drivetrain again.
using measured_lag_forget_fn       = void (*)();
// Give the calling thread the normal scheduling policy and nice 0, matching the
// core's urgent planning worker. Helpers call this before building a runtime
// that a loop needs to start. Returns 1 when the requested policy and priority
// are in effect.
using run_beside_the_loop_fn       = uint8_t (*)();
using auto_phase_fn                = uint32_t (*)(void*);
using auto_current_segment_fn      = uint32_t (*)(void*);
using auto_is_complete_fn          = uint8_t (*)(void*);
using auto_notify_blocking_done_fn = void (*)(void*, double);
/// the robot's measured robot-relative motion (vx m/s, vy m/s, omega rad/s): the
/// route's first command, and the first after an arrive_with hand-off, steps from
/// it within the leg's limits. 0, or -1 for a null handle.
using auto_set_measured_motion_v1_fn = int32_t (*)(void*, double, double, double);
using auto_record_output_v1_fn = int32_t (*)(void*, double, double, double, double);
using brake_output_v1_fn = int32_t (*)(double, double, const double*, const double*, double*, double*);
using auto_notify_arrived_fn       = void (*)(void*, double);
using auto_notify_failed_fn        = void (*)(void*, double);
using auto_notify_handoff_done_fn  = void (*)(void*, double);
using auto_notify_handoff_refused_fn = void (*)(void*, double);
using auto_runtime_start_pose_fn   = uint8_t (*)(void*, double*);
using auto_wedged_fn               = uint8_t (*)(void*);
using auto_expected_pose_fn        = uint8_t (*)(void*, double, double*);
using auto_planned_poses_fn        = uint32_t (*)(void*, uint32_t, double*);
using auto_planned_poses_ahead_fn  = uint32_t (*)(void*, uint32_t, double*, uint32_t);
using auto_progress_fn             = uint8_t (*)(void*, double, double*);
using auto_current_target_fn       = uint8_t (*)(void*, double*);
// the console lines for the route's passed triggers the leg's arrival may
// fire, separated by '\n': writes at most cap UTF-8 bytes and returns the full
// length, 0 when there are none.
using auto_passed_on_arrival_lines_fn = int32_t (*)(void*, uint8_t*, uint32_t);
// the current leg's end heading in the runtime frame; 0 for face-travel or none.
using auto_current_target_heading_fn = uint8_t (*)(void*, double*);
using auto_target_state_fn         = uint8_t (*)(void*, double, double*);
using control_reference_fn         = int32_t (*)(const void*, double, double*);
using auto_replan_stats_fn         = void (*)(void*, uint32_t*, double*, bool*);
// legs the sequencer dropped for want of a route / drove but ended out of
// tolerance, in drive order: writes up to cap indices into out (null to ask
// for the count alone) and returns the total, which may exceed cap.
using auto_skipped_segments_fn     = int32_t (*)(void*, uint32_t*, int32_t);
using auto_missed_segments_fn      = int32_t (*)(void*, uint32_t*, int32_t);
using auto_failed_segments_fn      = int32_t (*)(void*, uint32_t*, int32_t);
using auto_segment_elapsed_fn      = double (*)(void*, double);
using auto_drain_fired_fn          = int32_t (*)(void*, uint32_t*, uint32_t);
using auto_apply_gains_fn          = void (*)(void*, double, double, double,
                                              double, double, double);
using auto_cancel_fn               = void (*)(void*);
using auto_free_fn                 = void (*)(void*);
// the boot-time field bake for one alliance (0 blue, 1 red): the pack's static
// plan graph for the clearance radius, the footprint outline as x/y pairs and
// its plain-circle flag, and the avoid mask. Returns -1 with the error slot set.
using auto_prebake_field_fn        = int32_t (*)(void*, uint8_t, double, const double*,
                                                 uint32_t, uint8_t, uint64_t);

struct Symbols {
    char* (*authoring_query)(const void*, const uint8_t*, uint32_t);
    void (*authoring_free)(char*);
    last_error_fn               last_error;
    load_pack_fn                load_pack;
    free_pack_fn                free_pack;
    pack_field_center_fn        pack_field_center;
    pack_symmetry_fn            pack_symmetry;
    pack_is_field_center_fn     pack_is_field_center;
    pack_avoid_zone_count_fn    pack_avoid_zone_count;
    pack_terrain_count_fn       pack_terrain_count;
    pack_terrain_index_fn       pack_terrain_index;
    pack_avoid_zone_mask_fn     pack_avoid_zone_mask;
    pack_avoid_zone_id_fn       pack_avoid_zone_id;
    pack_default_avoid_mask_fn  pack_default_avoid_mask;
    pack_element_bounds_fn      pack_element_bounds;
    pack_element_kind_fn        pack_element_kind;
    pack_field_dimensions_fn    pack_field_dimensions;
    pack_point_in_obstacle_fn   pack_point_in_obstacle;
    pack_point_in_zone_fn       pack_point_in_zone;
    replanner_new_fn            replanner_new;
    replanner_new_via_fn        replanner_new_via;
    replanner_new_via_capped_fn replanner_new_via_capped;
    replanner_new_targeted_fn replanner_new_targeted;
    replanner_new_with_angular_acceleration_fn replanner_new_with_angular_acceleration;
    replanner_new_with_margin_fn replanner_new_with_margin;
    replanner_new_mecanum_fn    replanner_new_mecanum;
    mecanum_limit_command_fn   mecanum_limit_command;
    replanner_vias_passed_fn    replanner_vias_passed;
    replanner_free_fn           replanner_free;
    replanner_tick_fn           replanner_tick;
    test_plan_gate_v1_fn test_plan_gate_v1;
    pool_start_v1_fn pool_start_v1;
    pool_urgent_nice_v1_fn pool_urgent_nice_v1;
    replanner_rebase_time_fn    replanner_rebase_time;
    replanner_is_complete_fn    replanner_is_complete;
    replanner_is_stalled_fn     replanner_is_stalled;
    replanner_crossings_traversed_fn replanner_crossings_traversed;
    replanner_replan_stats_fn   replanner_replan_stats;
    replanner_set_gains_fn      replanner_set_gains;
    sim_physics_new_fn          sim_physics_new;
    sim_physics_reported_fn     sim_physics_reported;
    sim_physics_step_fn         sim_physics_step;
    sim_physics_free_fn         sim_physics_free;
    replanner_tracking_error_fn replanner_tracking_error;
    replanner_leg_distance_fraction_fn replanner_leg_distance_fraction;
    replanner_aim_turn_limit_fn replanner_aim_turn_limit;
    aim_limited_step_fn         aim_limited_step;
    replanner_planned_poses_fn  replanner_planned_poses;
    replanner_target_state_fn   replanner_target_state;
    replanner_target_angular_velocity_fn replanner_target_angular_velocity;
    replanner_sample_headings_fn replanner_sample_headings;
    replanner_compute_fn        replanner_compute;
    auto_new_fn                  auto_new;
    auto_warm_fn                 auto_warm;
    auto_warm_progress_fn        auto_warm_progress;
    auto_warm_later_legs_fn      auto_warm_later_legs;
    auto_warm_no_route_fn        auto_warm_no_route;
    auto_warm_from_fn            auto_warm_from;
    auto_first_plan_source_fn    auto_first_plan_source;
    auto_flow_into_v1_fn         auto_flow_into_v1;
    auto_flow_in_v1_fn           auto_flow_in_v1;
    auto_expect_entry_v1_fn      auto_expect_entry_v1;
    auto_planned_exit_v1_fn      auto_planned_exit_v1;
    auto_flowed_out_v1_fn        auto_flowed_out_v1;
    auto_set_auto_start_fn       auto_set_auto_start;
    auto_await_start_reset_v1_fn auto_await_start_reset_v1;
    auto_tick_fn                 auto_tick;
    auto_tick_status_fn          auto_tick_status;
    auto_status_fn               auto_status;
    auto_set_log_mask_fn         auto_set_log_mask;
    auto_log_fn                  auto_log;
    auto_log_zones_fn            auto_log_zones;
    run_below_the_loop_fn        run_below_the_loop;
    measured_lag_forget_fn       measured_lag_forget;
    run_beside_the_loop_fn       run_beside_the_loop;
    auto_phase_fn                auto_phase;
    auto_current_segment_fn      auto_current_segment;
    auto_is_complete_fn          auto_is_complete;
    auto_notify_blocking_done_fn auto_notify_blocking_done;
    auto_set_measured_motion_v1_fn auto_set_measured_motion_v1;
    auto_record_output_v1_fn auto_record_output_v1;
    brake_output_v1_fn brake_output_v1;
    auto_notify_arrived_fn       auto_notify_arrived;
    auto_notify_failed_fn        auto_notify_failed;
    auto_notify_handoff_done_fn  auto_notify_handoff_done;
    auto_notify_handoff_refused_fn auto_notify_handoff_refused;
    auto_runtime_start_pose_fn   auto_runtime_start_pose;
    auto_wedged_fn               auto_wedged;
    auto_expected_pose_fn        auto_expected_pose;
    auto_planned_poses_fn        auto_planned_poses;
    auto_planned_poses_ahead_fn  auto_planned_poses_ahead;
    auto_progress_fn             auto_progress;
    auto_current_target_fn       auto_current_target;
    auto_passed_on_arrival_lines_fn auto_passed_on_arrival_lines;
    auto_current_target_heading_fn auto_current_target_heading;
    auto_target_state_fn         auto_target_state;
    control_reference_fn        auto_control_reference;
    control_reference_fn        replanner_control_reference;
    auto_replan_stats_fn         auto_replan_stats;
    auto_skipped_segments_fn     auto_skipped_segments;
    auto_missed_segments_fn      auto_missed_segments;
    auto_failed_segments_fn      auto_failed_segments;
    auto_segment_elapsed_fn      auto_segment_elapsed;
    auto_drain_fired_fn          auto_drain_fired;
    auto_apply_gains_fn          auto_apply_gains;
    auto_cancel_fn               auto_cancel;
    auto_free_fn                 auto_free;
    auto_prebake_field_fn        auto_prebake_field;
};

/// load `tempo_core` (once) and resolve all symbols. Throws std::runtime_error
/// if the library or any symbol is missing. Idempotent and thread-safe.
const Symbols& symbols();

// the calibration routines and a configuration's measured-limit warning
// (ffi.rs CALIBRATION block). Each text function writes into `buf` only when
// the text fits `capacity` and returns its length either way, -1 with the
// error slot set.
using config_measured_warning_v1_fn = int32_t (*)(const void*, uint8_t*, uint32_t);
using calibration_new_v1_fn = void* (*)(const uint8_t*, uint32_t);
using calibration_free_v1_fn = void (*)(void*);
// one loop: time, pose [x, y, heading], measured robot-relative speeds or
// null, wheel positions (rad) or null and their count, and the robot-relative
// command written to `out`. 0 running, 1 finished, 2 stopped, -1 on error.
using calibration_tick_v1_fn = int32_t (*)(void*, double, const double*, const double*,
                                           const double*, uint32_t, double*);
using calibration_stop_v1_fn = int32_t (*)(void*, const uint8_t*, uint32_t);
// whether the merged result was written to the saved file (nonzero) or not,
// with the reason; the report then says which.
using calibration_saved_v1_fn = int32_t (*)(void*, uint8_t, const uint8_t*, uint32_t);
// `what` 0 the result JSON, 1 the report with its config line in `language`
// (0 Java, 1 Python, 2 C++), 2 the running routine's name.
using calibration_text_v1_fn = int32_t (*)(const void*, uint8_t, uint8_t, uint8_t*, uint32_t);
// the result to save, keeping the readings of the previous saved result (or
// null) that this run did not take.
using calibration_merged_v1_fn = int32_t (*)(const void*, const uint8_t*, uint32_t, uint8_t*,
                                             uint32_t);

struct CalibrationSymbols {
    config_measured_warning_v1_fn config_measured_warning;
    calibration_new_v1_fn calibration_new;
    calibration_free_v1_fn calibration_free;
    calibration_tick_v1_fn calibration_tick;
    calibration_stop_v1_fn calibration_stop;
    calibration_saved_v1_fn calibration_saved;
    calibration_text_v1_fn calibration_text;
    calibration_merged_v1_fn calibration_merged;
};

/// the calibration symbols, resolved on first use. Throws std::runtime_error
/// if the library or any of them is missing.
const CalibrationSymbols& calibration_symbols();

} // namespace tempo::native
