#include "Native.h"
#include "tempo/detail/CoreMath.h"

#include <mutex>
#include <stdexcept>
#include <string>

// the library throws its refusals from inside locked scopes and relies on the
// throw unwinding them. MSVC defines _CPPUNWIND only when /EHsc (or /EHs, /EHa)
// enables that unwinding.
#if defined(_MSC_VER) && !defined(_CPPUNWIND)
#  error "Tempo needs C++ unwind semantics; compile with /EHsc"
#endif

#ifdef _WIN32
#  define WIN32_LEAN_AND_MEAN
// windows.h defines min/max as macros, which turns
// std::numeric_limits<DWORD>::max() into ::(...) and fails to compile.
#  define NOMINMAX
#  include <windows.h>
#  define TEMPO_DLOPEN(path) reinterpret_cast<void*>(LoadLibraryA(path))
#  define TEMPO_DLSYM(h, name) reinterpret_cast<void*>(GetProcAddress(static_cast<HMODULE>(h), name))
#else
#  include <dlfcn.h>
#  include <unistd.h>
#  ifdef __APPLE__
#    include <mach-o/dyld.h>
#  endif
#  define TEMPO_DLOPEN(path) dlopen(path, RTLD_NOW | RTLD_LOCAL)
#  define TEMPO_DLSYM(h, name) dlsym(h, name)
#endif

namespace tempo::native {

namespace {

const char* library_name() {
#ifdef _WIN32
    return "tempo_core.dll";
#elif defined(__APPLE__)
    return "libtempo_core.dylib";
#else
    return "libtempo_core.so";
#endif
}

template <typename Fn>
Fn resolve(void* lib, const char* name) {
    auto sym = TEMPO_DLSYM(lib, name);
    if (sym == nullptr) {
        throw std::runtime_error(
            std::string("tempo: missing native symbol: ") + name
            + " - the loaded tempo_core is older than this wrapper; rebuild it"
              " (cargo build --release -p tempo-core) and redeploy.");
    }
    return reinterpret_cast<Fn>(sym);
}

// Directory of the running executable, or empty on failure. Used so dlopen can
// find a libtempo_core sitting next to the binary: a bare-name dlopen on
// Linux/macOS searches only the loader path (LD_LIBRARY_PATH / ld cache), not
// the executable's own directory the way Windows LoadLibrary does.
std::string executable_dir() {
#ifdef _WIN32
    char buf[MAX_PATH];
    DWORD n = GetModuleFileNameA(nullptr, buf, MAX_PATH);
    if (n == 0 || n >= MAX_PATH) return {};
    std::string p(buf, n);
    auto slash = p.find_last_of("\\/");
    return slash == std::string::npos ? std::string{} : p.substr(0, slash);
#elif defined(__APPLE__)
    char buf[4096];
    uint32_t size = sizeof(buf);
    if (_NSGetExecutablePath(buf, &size) != 0) return {};
    std::string p(buf);
    auto slash = p.find_last_of('/');
    return slash == std::string::npos ? std::string{} : p.substr(0, slash);
#else
    char buf[4096];
    ssize_t n = readlink("/proc/self/exe", buf, sizeof(buf) - 1);
    if (n <= 0) return {};
    buf[n] = '\0';
    std::string p(buf);
    auto slash = p.find_last_of('/');
    return slash == std::string::npos ? std::string{} : p.substr(0, slash);
#endif
}

// Open tempo_core, preferring the copy that sits next to the running
// executable over anything the system loader would return.
//
// the order is a security property, not a convenience. A bare-name dlopen
// resolves through LD_LIBRARY_PATH, ld.so.cache and the system directories,
// every one of which is ambient. On a roboRIO, GradleRIO deploys third-party
// natives into /usr/local/frc/third-party/lib and chmods that tree 0777, so
// searching the system path first lets any account on the robot drop in a
// libtempo_core.so that this process then prefers over the deployed one, in a
// process holding CAP_SYS_NICE. The executable's own directory is where
// build.ps1 and the robot deploy place the library, so it is both the
// intended copy and one an attacker cannot swap without already owning the
// deploy. Windows LoadLibrary already searches the executable's directory
// first; this makes Linux and macOS behave the same way.
void* open_library() {
    const std::string dir = executable_dir();
    if (!dir.empty()) {
        void* lib = TEMPO_DLOPEN((dir + "/" + library_name()).c_str());
        if (lib != nullptr) {
            return lib;
        }
    }
    // fallback for a dev box that keeps tempo_core somewhere else on the
    // loader path, and for any platform where reading the executable's own
    // path failed.
    return TEMPO_DLOPEN(library_name());
}

// Shared library loading, search order, and symbol resolution for all tables below.
void* open_library_or_throw(const char* context = nullptr) {
    void* lib = open_library();
    if (lib != nullptr) {
        return lib;
    }
    std::string message = "tempo: ";
    if (context != nullptr) {
        message += context;
        message += ": ";
    }
    message += "cannot load ";
    message += library_name();
    message +=
        ".\nSearched next to the executable first, then the system library path.\n"
        "On a robot this means the deploy shipped WITHOUT the matching "
        "roboRIO or Systemcore build of tempo_core; rebuild/redeploy "
        "with the robot native included.\n"
        "On a dev machine: cargo build --release -p tempo-core"
        " (cpp/build.ps1 copies it next to the test binaries).";
    throw std::runtime_error(message);
}

Symbols load() {
    void* lib = open_library_or_throw();
    Symbols s{};
    s.authoring_query = resolve<decltype(s.authoring_query)>(lib, "tempo_authoring_query_v1");
    s.authoring_free = resolve<decltype(s.authoring_free)>(lib, "tempo_authoring_free_v1");
    s.last_error               = resolve<last_error_fn>(lib, "tempo_last_error");
    s.load_pack                = resolve<load_pack_fn>(lib, "tempo_load_pack");
    s.free_pack                = resolve<free_pack_fn>(lib, "tempo_free_pack");
    s.pack_field_center        = resolve<pack_field_center_fn>(lib, "tempo_pack_field_center");
    s.pack_symmetry            = resolve<pack_symmetry_fn>(lib, "tempo_pack_symmetry");
    s.pack_is_field_center     = resolve<pack_is_field_center_fn>(lib, "tempo_pack_is_field_center");
    s.pack_avoid_zone_count    = resolve<pack_avoid_zone_count_fn>(lib, "tempo_pack_avoid_zone_count");
    s.pack_terrain_count       = resolve<pack_terrain_count_fn>(lib, "tempo_pack_terrain_count");
    s.pack_terrain_index       = resolve<pack_terrain_index_fn>(lib, "tempo_pack_terrain_index_by_id");
    s.pack_avoid_zone_mask     = resolve<pack_avoid_zone_mask_fn>(lib, "tempo_pack_avoid_zone_mask");
    s.pack_avoid_zone_id       = resolve<pack_avoid_zone_id_fn>(lib, "tempo_pack_avoid_zone_id");
    s.pack_default_avoid_mask  = resolve<pack_default_avoid_mask_fn>(lib, "tempo_pack_default_avoid_mask");
    s.pack_element_bounds      = resolve<pack_element_bounds_fn>(lib, "tempo_pack_element_bounds");
    s.pack_element_kind        = resolve<pack_element_kind_fn>(lib, "tempo_pack_element_kind");
    s.pack_field_dimensions    = resolve<pack_field_dimensions_fn>(lib, "tempo_pack_field_dimensions");
    s.pack_point_in_obstacle   = resolve<pack_point_in_obstacle_fn>(lib, "tempo_pack_point_in_obstacle");
    s.pack_point_in_zone       = resolve<pack_point_in_zone_fn>(lib, "tempo_pack_point_in_zone");
    s.replanner_new            = resolve<replanner_new_fn>(lib, "tempo_replanner_new");
    s.replanner_new_via        = resolve<replanner_new_via_fn>(lib, "tempo_replanner_new_via");
    s.replanner_new_via_capped = resolve<replanner_new_via_capped_fn>(lib, "tempo_replanner_new_via_capped");
    s.replanner_new_targeted = resolve<replanner_new_targeted_fn>(lib, "tempo_replanner_new_targeted");
    s.replanner_new_with_angular_acceleration = resolve<replanner_new_with_angular_acceleration_fn>(
        lib, "tempo_replanner_new_with_angular_acceleration");
    s.replanner_new_with_margin = resolve<replanner_new_with_margin_fn>(
        lib, "tempo_replanner_new_with_margin_v1");
    s.replanner_new_mecanum = resolve<replanner_new_mecanum_fn>(
        lib, "tempo_replanner_new_mecanum_v2");
    s.replanner_vias_passed    = resolve<replanner_vias_passed_fn>(lib, "tempo_replanner_vias_passed");
    s.replanner_free           = resolve<replanner_free_fn>(lib, "tempo_replanner_free");
    s.replanner_tick           = resolve<replanner_tick_fn>(lib, "tempo_replanner_tick");
    s.test_plan_gate_v1 = resolve<test_plan_gate_v1_fn>(lib, "tempo_test_plan_gate_v1");
    s.pool_start_v1 = resolve<pool_start_v1_fn>(lib, "tempo_pool_start_v1");
    s.pool_urgent_nice_v1 = resolve<pool_urgent_nice_v1_fn>(lib, "tempo_pool_urgent_nice_v1");
    s.replanner_rebase_time    = resolve<replanner_rebase_time_fn>(lib, "tempo_replanner_rebase_time");
    s.replanner_is_complete    = resolve<replanner_is_complete_fn>(lib, "tempo_replanner_is_complete");
    s.replanner_is_stalled     = resolve<replanner_is_stalled_fn>(lib, "tempo_replanner_is_stalled");
    s.replanner_crossings_traversed =
        resolve<replanner_crossings_traversed_fn>(lib, "tempo_replanner_crossings_traversed");
    s.replanner_replan_stats   = resolve<replanner_replan_stats_fn>(lib, "tempo_replanner_replan_stats");
    s.replanner_set_gains      = resolve<replanner_set_gains_fn>(lib, "tempo_replanner_set_gains");
    s.sim_physics_new          = resolve<sim_physics_new_fn>(lib, "tempo_sim_physics_new");
    s.sim_physics_reported     = resolve<sim_physics_reported_fn>(lib, "tempo_sim_physics_reported");
    s.sim_physics_step         = resolve<sim_physics_step_fn>(lib, "tempo_sim_physics_step");
    s.sim_physics_free         = resolve<sim_physics_free_fn>(lib, "tempo_sim_physics_free");
    s.replanner_tracking_error = resolve<replanner_tracking_error_fn>(lib, "tempo_replanner_tracking_error");
    s.replanner_leg_distance_fraction = resolve<replanner_leg_distance_fraction_fn>(
        lib, "tempo_replanner_leg_distance_fraction_v1");
    s.replanner_aim_turn_limit = resolve<replanner_aim_turn_limit_fn>(
        lib, "tempo_replanner_aim_turn_limit_v1");
    s.mecanum_limit_command = resolve<mecanum_limit_command_fn>(lib, "tempo_mecanum_limit_command_v1");
    s.aim_limited_step = resolve<aim_limited_step_fn>(lib, "tempo_aim_limited_step_v1");
    s.replanner_planned_poses  = resolve<replanner_planned_poses_fn>(lib, "tempo_replanner_planned_poses");
    s.replanner_target_angular_velocity = resolve<replanner_target_angular_velocity_fn>(lib, "tempo_replanner_target_angular_velocity_v1");
    s.replanner_target_state   = resolve<replanner_target_state_fn>(lib, "tempo_replanner_target_state");
    s.replanner_sample_headings = resolve<replanner_sample_headings_fn>(lib, "tempo_replanner_sample_headings");
    s.replanner_compute        = resolve<replanner_compute_fn>(lib, "tempo_replanner_compute");
    s.auto_new                  = resolve<auto_new_fn>(lib, "tempo_auto_new");
    s.auto_warm                 = resolve<auto_warm_fn>(lib, "tempo_auto_warm");
    s.auto_warm_progress        = resolve<auto_warm_progress_fn>(lib, "tempo_auto_warm_progress_v1");
    s.auto_warm_later_legs      = resolve<auto_warm_later_legs_fn>(lib, "tempo_auto_warm_later_legs_v1");
    s.auto_warm_no_route        = resolve<auto_warm_no_route_fn>(lib, "tempo_auto_warm_no_route_v1");
    s.auto_warm_from            = resolve<auto_warm_from_fn>(lib, "tempo_auto_warm_from_v1");
    s.auto_first_plan_source    = resolve<auto_first_plan_source_fn>(lib, "tempo_auto_first_plan_source_v1");
    s.auto_flow_into_v1         = resolve<auto_flow_into_v1_fn>(lib, "tempo_auto_flow_into_v1");
    s.auto_flow_in_v1           = resolve<auto_flow_in_v1_fn>(lib, "tempo_auto_flow_in_v1");
    s.auto_expect_entry_v1      = resolve<auto_expect_entry_v1_fn>(lib, "tempo_auto_expect_entry_v1");
    s.auto_planned_exit_v1      = resolve<auto_planned_exit_v1_fn>(lib, "tempo_auto_planned_exit_v1");
    s.auto_flowed_out_v1        = resolve<auto_flowed_out_v1_fn>(lib, "tempo_auto_flowed_out_v1");
    s.auto_set_auto_start       = resolve<auto_set_auto_start_fn>(lib, "tempo_auto_set_auto_start");
    s.auto_await_start_reset_v1 = resolve<auto_await_start_reset_v1_fn>(
        lib, "tempo_auto_await_start_reset_v1");
    s.auto_tick                 = resolve<auto_tick_fn>(lib, "tempo_auto_tick");
    s.auto_tick_status          = resolve<auto_tick_status_fn>(lib, "tempo_auto_tick_status");
    s.auto_status               = resolve<auto_status_fn>(lib, "tempo_auto_status");
    s.auto_set_log_mask         = resolve<auto_set_log_mask_fn>(lib, "tempo_auto_set_log_mask");
    s.auto_log                  = resolve<auto_log_fn>(lib, "tempo_auto_log_v1");
    s.auto_log_zones            = resolve<auto_log_zones_fn>(lib, "tempo_auto_log_zones_v1");
    s.run_below_the_loop        = resolve<run_below_the_loop_fn>(lib, "tempo_run_below_the_loop");
    s.measured_lag_forget       = resolve<measured_lag_forget_fn>(lib, "tempo_measured_lag_forget_v1");
    s.run_beside_the_loop       = resolve<run_beside_the_loop_fn>(lib, "tempo_run_beside_the_loop");
    s.auto_phase                = resolve<auto_phase_fn>(lib, "tempo_auto_phase");
    s.auto_current_segment      = resolve<auto_current_segment_fn>(lib, "tempo_auto_current_segment");
    s.auto_is_complete          = resolve<auto_is_complete_fn>(lib, "tempo_auto_is_complete");
    s.auto_notify_blocking_done = resolve<auto_notify_blocking_done_fn>(lib, "tempo_auto_notify_blocking_done");
    s.auto_set_measured_motion_v1 = resolve<auto_set_measured_motion_v1_fn>(
        lib, "tempo_auto_set_measured_motion_v1");
    s.auto_record_output_v1 = resolve<auto_record_output_v1_fn>(lib, "tempo_auto_record_output_v1");
    s.brake_output_v1 = resolve<brake_output_v1_fn>(lib, "tempo_brake_output_v1");
    s.auto_notify_arrived       = resolve<auto_notify_arrived_fn>(lib, "tempo_auto_notify_arrived");
    s.auto_notify_failed        = resolve<auto_notify_failed_fn>(lib, "tempo_auto_notify_failed");
    s.auto_notify_handoff_done  = resolve<auto_notify_handoff_done_fn>(lib, "tempo_auto_notify_handoff_done");
    s.auto_notify_handoff_refused =
        resolve<auto_notify_handoff_refused_fn>(lib, "tempo_auto_notify_handoff_refused");
    s.auto_runtime_start_pose   = resolve<auto_runtime_start_pose_fn>(lib, "tempo_auto_runtime_start_pose");
    s.auto_wedged               = resolve<auto_wedged_fn>(lib, "tempo_auto_wedged");
    s.auto_expected_pose        = resolve<auto_expected_pose_fn>(lib, "tempo_auto_expected_pose");
    s.auto_planned_poses        = resolve<auto_planned_poses_fn>(lib, "tempo_auto_planned_poses");
    s.auto_planned_poses_ahead  = resolve<auto_planned_poses_ahead_fn>(lib, "tempo_auto_planned_poses_ahead");
    s.auto_progress             = resolve<auto_progress_fn>(lib, "tempo_auto_progress");
    s.auto_current_target       = resolve<auto_current_target_fn>(lib, "tempo_auto_current_target");
    s.auto_passed_on_arrival_lines =
        resolve<auto_passed_on_arrival_lines_fn>(lib, "tempo_auto_passed_on_arrival_lines");
    s.auto_current_target_heading =
        resolve<auto_current_target_heading_fn>(lib, "tempo_auto_current_target_heading");
    s.auto_target_state         = resolve<auto_target_state_fn>(lib, "tempo_auto_target_state");
    s.auto_control_reference   = resolve<control_reference_fn>(lib, "tempo_auto_control_reference");
    s.replanner_control_reference = resolve<control_reference_fn>(lib, "tempo_replanner_control_reference");
    s.auto_replan_stats         = resolve<auto_replan_stats_fn>(lib, "tempo_auto_replan_stats");
    s.auto_skipped_segments     = resolve<auto_skipped_segments_fn>(lib, "tempo_auto_skipped_segments");
    s.auto_missed_segments      = resolve<auto_missed_segments_fn>(lib, "tempo_auto_missed_segments");
    s.auto_failed_segments      = resolve<auto_failed_segments_fn>(lib, "tempo_auto_failed_segments_v1");
    s.auto_segment_elapsed      = resolve<auto_segment_elapsed_fn>(lib, "tempo_auto_segment_elapsed");
    s.auto_drain_fired          = resolve<auto_drain_fired_fn>(lib, "tempo_auto_drain_fired");
    s.auto_apply_gains          = resolve<auto_apply_gains_fn>(lib, "tempo_auto_apply_gains");
    s.auto_cancel               = resolve<auto_cancel_fn>(lib, "tempo_auto_cancel");
    s.auto_free                 = resolve<auto_free_fn>(lib, "tempo_auto_free");
    s.auto_prebake_field        = resolve<auto_prebake_field_fn>(lib, "tempo_auto_prebake_field");
    return s;
}



} // namespace

const Symbols& symbols() {
    // Meyers singleton: thread-safe, lazy, loaded exactly once.
    static const Symbols syms = load();
    return syms;
}


RouteConfigSymbols load_route_config() {
    void* lib = open_library_or_throw();
    RouteConfigSymbols s{};
    s.config_new = resolve<config_new_v1_fn>(lib, "tempo_config_new_v1");
    s.config_free = resolve<config_free_v1_fn>(lib, "tempo_config_free_v1");
    s.config_speed = resolve<config_speed_v1_fn>(lib, "tempo_config_speed_v1");
    s.config_angular = resolve<config_angular_v1_fn>(lib, "tempo_config_angular_v1");
    s.config_same_route = resolve<config_same_route_v1_fn>(lib, "tempo_config_same_route_v1");
    s.route_new = resolve<route_new_v1_fn>(lib, "tempo_route_new_v1");
    s.route_free = resolve<route_free_v1_fn>(lib, "tempo_route_free_v1");
    s.auto_new = resolve<auto_new_v2_fn>(lib, "tempo_auto_new_v2");
    s.route_json = resolve<route_json_v1_fn>(lib, "tempo_route_json_v1");
    s.route_connector = resolve<route_connector_v1_fn>(lib, "tempo_route_connector_v1");
    s.auto_flow_into = resolve<auto_flow_into_v2_fn>(lib, "tempo_auto_flow_into_v2");
    return s;
}

const RouteConfigSymbols& route_config_symbols() {
    static const RouteConfigSymbols syms = load_route_config();
    return syms;
}

const CalibrationSymbols& calibration_symbols() {
    static const CalibrationSymbols syms = [] {
        void* lib = open_library_or_throw();
        CalibrationSymbols s{};
        s.config_measured_warning = resolve<config_measured_warning_v1_fn>(
            lib, "tempo_config_measured_warning_v1");
        s.calibration_new = resolve<calibration_new_v1_fn>(lib, "tempo_calibration_new_v1");
        s.calibration_free = resolve<calibration_free_v1_fn>(lib, "tempo_calibration_free_v1");
        s.calibration_tick = resolve<calibration_tick_v1_fn>(lib, "tempo_calibration_tick_v1");
        s.calibration_stop = resolve<calibration_stop_v1_fn>(lib, "tempo_calibration_stop_v1");
        s.calibration_saved = resolve<calibration_saved_v1_fn>(lib, "tempo_calibration_saved_v1");
        s.calibration_text = resolve<calibration_text_v1_fn>(lib, "tempo_calibration_text_v1");
        s.calibration_merged =
            resolve<calibration_merged_v1_fn>(lib, "tempo_calibration_merged_v1");
        return s;
    }();
    return syms;
}


} // namespace tempo::native

namespace tempo::detail {
namespace {

using math_unary_fn = double (*)(double);
using math_binary_fn = double (*)(double, double);

struct MathSymbols {
    math_binary_fn hypot;
    math_binary_fn atan2;
    math_unary_fn sin;
    math_unary_fn cos;
};

const MathSymbols& math_symbols() {
    static const MathSymbols syms = [] {
        void* lib = native::open_library_or_throw();
        return MathSymbols{
            native::resolve<math_binary_fn>(lib, "tempo_math_hypot_v1"),
            native::resolve<math_binary_fn>(lib, "tempo_math_atan2_v1"),
            native::resolve<math_unary_fn>(lib, "tempo_math_sin_v1"),
            native::resolve<math_unary_fn>(lib, "tempo_math_cos_v1"),
        };
    }();
    return syms;
}

} // namespace

double core_hypot(double x, double y) { return math_symbols().hypot(x, y); }
double core_atan2(double y, double x) { return math_symbols().atan2(y, x); }
double core_sin(double x) { return math_symbols().sin(x); }
double core_cos(double x) { return math_symbols().cos(x); }

} // namespace tempo::detail
