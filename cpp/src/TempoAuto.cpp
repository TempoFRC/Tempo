#include "tempo/TempoAuto.h"
#include "internal/AllianceFrame.h"
#include "internal/ConsoleLines.h"
#include "tempo/detail/Console.h"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <exception>
#include <functional>
#include <iostream>
#include <mutex>
#include <set>
#include <stdexcept>
#include <string_view>
#include <utility>

#include <cstdlib>
#include <nlohmann/json.hpp>
#include "tempo/detail/CoreMath.h"

#include "internal/BuildInputs.h"
#include "internal/PlanningMode.h"
#include "internal/RoutesSaid.h"
#include "internal/TreeSlots.h"
#include "internal/ResolvedFootprint.h"
#include "internal/RouteConfig.h"
#include "Native.h"
#include "internal/PoseSampling.h"
#include "tempo/Facade.h"
#include "tempo/Mirroring.h"
#include "tempo/detail/Native.h"

#if defined(TEMPO_WPILIB_YEAR)
#include "tempo/wpi/WpiCompat.h"
#elif defined(TEMPO_HAL_SIMULATION_RUNTIME) && !defined(_WIN32)
#include <cstdint>
#include <dlfcn.h>
#endif

namespace tempo {

namespace {

// the record lives for the whole process and is never destroyed: a route build
// on a helper thread can still be adding to it while the program exits, after a
// static object would have been destroyed.
std::mutex& routes_said_mutex() {
    static auto* mutex = new std::mutex;
    return *mutex;
}

std::set<std::pair<std::size_t, std::size_t>>& routes_said() {
    static auto* said = new std::set<std::pair<std::size_t, std::size_t>>;
    return *said;
}

/// whether `route_json` is the first of its content to ask for its passed-on-arrival
/// lines, remembering that it has.
bool note_route_said(const std::string& route_json, std::size_t planning = 0) {
    std::lock_guard lock(routes_said_mutex());
    return routes_said()
        .insert({std::hash<std::string>{}(route_json) ^ planning, route_json.size()})
        .second;
}

/// `text`, a serialized route, with `planning`'s mode and wait in its config
/// block, as a runtime built from it plans.
std::string with_planning(const std::string& text, std::uint8_t mode, double wait_s) {
    if (mode == 0) return text;
    nlohmann::json route = nlohmann::json::parse(text);
    route["config"]["planningMode"] = mode == 1 ? "replay" : "robot";
    if (!std::isnan(wait_s)) route["config"]["planWaitS"] = wait_s;
    return route.dump();
}

}  // namespace

namespace detail {
void forget_said_routes() {
    std::lock_guard lock(routes_said_mutex());
    routes_said().clear();
}
}  // namespace detail

namespace status {
// the slots of the core's status block (tempo_auto_status); every one is the
// value the matching single query returns at that moment.
enum Slot : int {
    kPhase = 0, kSegment, kReplans, kLastReplan, kReplanFailed, kSkipped, kMissed, kWedged,
    kElapsed, kHasExpected, kExpected /* x, y, heading */, kHasTarget = 13,
    kTarget /* x, y */, kHasTargetHeading = 16, kTargetHeading, kPathSerial, kPathRevision,
    kAheadHigh, kAheadLow, kHolding, kAutoElapsed, kTargetDistance, kTickX, kTickY
};
}  // namespace status

TempoAuto::TempoAuto(detail::Pose2d start_pose, Alliance origin_alliance,
                     std::function<Alliance()> runtime_alliance_supplier,
                     bool reset_odometry, std::vector<detail::SegmentSpec> segments,
                     uint64_t avoid_zone_mask, std::vector<AvoidRegion> custom_avoid_zones,
                     std::shared_ptr<const detail::TreeSlotLayout> tree_layout)
    : start_pose_(start_pose),
      origin_alliance_(origin_alliance),
      runtime_alliance_supplier_(std::move(runtime_alliance_supplier)),
      reset_odometry_(reset_odometry),
      segments_(std::move(segments)),
      avoid_zone_mask_(avoid_zone_mask),
      custom_avoid_zones_(std::move(custom_avoid_zones)),
      headings_from_core_(std::any_of(segments_.begin(), segments_.end(),
          [](const detail::SegmentSpec& spec) {
              return (!spec.aims.empty() && spec.rotation.keyframes.empty())
                  || !spec.rotation.rotation_locks.empty();
          })),
      tree_slots_(std::make_shared<detail::TreeSlots>(tree_layout ? std::move(tree_layout)
          : std::make_shared<const detail::TreeSlotLayout>(segments_))) {
    // a real robot plans in robot mode whatever TEMPO_PLANNING_MODE says,
    // with or without a TempoCommand or Setlist to say so
    detail::note_real_robot_from_hal();
}

TempoAuto::~TempoAuto() {
    end_control(true);
    if (native_rt_ != nullptr) {
        native::symbols().auto_free(native_rt_);
        native_rt_ = nullptr;
    }
}

namespace {

/// Read the core's list of skipped or missed leg indices. Query the count to
/// allocate the buffer, then retain only the entries written by the second
/// call, bounded by the buffer size.
std::vector<int> read_segment_indices(void* native_rt,
                                      native::auto_skipped_segments_fn read) {
    const int32_t n = read(native_rt, nullptr, 0);
    if (n <= 0) {
        return {};
    }
    std::vector<uint32_t> raw(static_cast<std::size_t>(n));
    const int32_t written = read(native_rt, raw.data(), n);
    raw.resize(static_cast<std::size_t>(std::clamp(written, 0, n)));
    return std::vector<int>(raw.begin(), raw.end());
}

} // namespace

std::vector<int> TempoAuto::skipped_segment_indices() const {
    if (native_rt_ != nullptr) {
        return read_segment_indices(native_rt_, native::symbols().auto_skipped_segments);
    }
    return {};
}

std::vector<int> TempoAuto::missed_segment_indices() const {
    if (native_rt_ != nullptr) {
        return read_segment_indices(native_rt_, native::symbols().auto_missed_segments);
    }
    return {};
}

std::vector<int> TempoAuto::failed_segment_indices() const {
    if (native_rt_ != nullptr) {
        return read_segment_indices(native_rt_, native::symbols().auto_failed_segments);
    }
    return {};
}

int TempoAuto::skipped_segments() const {
    if (native_rt_ != nullptr) {
        return static_cast<int>(status_block()[status::kSkipped]);
    }
    return 0;
}

int TempoAuto::missed_segments() const {
    if (native_rt_ != nullptr) {
        return static_cast<int>(status_block()[status::kMissed]);
    }
    return 0;
}

void TempoAuto::warm() { (void)warm_step(); }

bool TempoAuto::warm_step() {
    if (phase_ == Phase::Cancelled || !std::isnan(auto_start_time_s_)) {
        return false;  // already running: never rewind a live auto
    }
    ensure_native();
    drop_status();
    const auto& symbols = native::symbols();
    const int32_t cached = symbols.auto_warm(native_rt_);
    if (cached < 0) {
        const char* error = symbols.last_error();
        latch_tick_fault(error && *error ? error : "the core warm failed without a reason");
    }
    return cached == 1;
}

bool TempoAuto::pose_due() {
    if (!pose_settled_) return true;
    ++settled_loops_;
    return settled_loops_ % kSettledReadEveryLoops == 0;
}

bool TempoAuto::warm_from_step(const detail::Pose2d& pose, double now_s) {
    if (phase_ == Phase::Cancelled || !std::isnan(auto_start_time_s_)) {
        return false;  // already running: never rewind a live auto
    }
    // a pose that is not finite compares false, so it is always passed on
    if (pose_settled_ && settled_loops_ < kSettledEveryLoops &&
        std::abs(pose.x_m - settled_pose_.x_m) <= kSettledWithinM &&
        std::abs(pose.y_m - settled_pose_.y_m) <= kSettledWithinM &&
        std::abs(pose.heading_rad - settled_pose_.heading_rad) <= kSettledWithinRad) {
        return settled_cached_;
    }
    ensure_native();
    drop_status();
    const auto& symbols = native::symbols();
    const int32_t code =
        symbols.auto_warm_from(native_rt_, pose.x_m, pose.y_m, pose.heading_rad, now_s);
    if (code < 0) {
        const char* error = symbols.last_error();
        latch_tick_fault(error && *error ? error : "the core warm failed without a reason");
        return false;
    }
    ++live_poses_reported_;
    if ((code & 2) != 0) ++live_plans_asked_;
    pose_settled_ = (code & 4) != 0;
    settled_pose_ = pose;
    settled_cached_ = (code & 1) != 0;
    settled_loops_ = 0;
    return settled_cached_;
}

bool TempoAuto::warm_later_step() {
    if (phase_ == Phase::Cancelled || !std::isnan(auto_start_time_s_)) {
        return false;  // already running: never rewind a live auto
    }
    ensure_native();
    drop_status();
    const auto& symbols = native::symbols();
    const int32_t asked = symbols.auto_warm_later_legs(native_rt_);
    if (asked < 0) {
        const char* error = symbols.last_error();
        latch_tick_fault(error && *error ? error : "the core warm failed without a reason");
    }
    return asked == 1;
}

bool TempoAuto::flow_in(double vx_mps, double vy_mps, double omega_rad_s) {
    ensure_native();
    const int32_t result = native::symbols().auto_flow_in_v1(native_rt_, vx_mps, vy_mps, omega_rad_s);
    if (result < 0) {
        const char* why = native::symbols().last_error();
        throw std::runtime_error(std::string("tempo_auto_flow_in_v1 failed: ")
                                 + (why != nullptr ? why : ""));
    }
    return result == 1;
}

bool TempoAuto::expect_entry(const std::array<double, 6>& state) {
    ensure_native();
    const int32_t result = native::symbols().auto_expect_entry_v1(native_rt_, state.data());
    if (result < 0) {
        const char* why = native::symbols().last_error();
        throw std::runtime_error(std::string("tempo_auto_expect_entry_v1 failed: ")
                                 + (why != nullptr ? why : ""));
    }
    return result == 1;
}

std::optional<std::array<double, 8>> TempoAuto::planned_exit() const {
    if (native_rt_ == nullptr) return std::nullopt;
    std::array<double, 8> out{};
    const int32_t result = native::symbols().auto_planned_exit_v1(native_rt_, out.data());
    if (result < 0) {
        const char* why = native::symbols().last_error();
        throw std::runtime_error(std::string("tempo_auto_planned_exit_v1 failed: ")
                                 + (why != nullptr ? why : ""));
    }
    if (result != 1) return std::nullopt;
    return out;
}

std::optional<std::array<double, 5>> TempoAuto::flowed_out() const {
    if (native_rt_ == nullptr) return std::nullopt;
    std::array<double, 5> out{};
    const int32_t result = native::symbols().auto_flowed_out_v1(native_rt_, out.data());
    if (result < 0) {
        const char* why = native::symbols().last_error();
        throw std::runtime_error(std::string("tempo_auto_flowed_out_v1 failed: ")
                                 + (why != nullptr ? why : ""));
    }
    if (result != 1) return std::nullopt;
    return out;
}

int TempoAuto::first_plan_source() const {
    if (native_rt_ == nullptr) return 0;
    return std::max(0, static_cast<int>(native::symbols().auto_first_plan_source(native_rt_)));
}

const char* first_plan_label(int code) {
    static constexpr const char* kLabels[] = {
        nullptr,
        "warm-adopted plan",
        "live plan (no warmed plan)",
        "live plan (start offset beyond tolerance)",
        "live plan (clearance check failed)",
        "live plan (heading beyond tolerance)",
        "live plan (warmed plan did not fit the robot's motion)",
    };
    constexpr int count = static_cast<int>(sizeof(kLabels) / sizeof(kLabels[0]));
    return code > 0 && code < count ? kLabels[code] : nullptr;
}

bool TempoAuto::warm_progress(uint32_t out[2]) const {
    if (native_rt_ == nullptr) return false;
    return native::symbols().auto_warm_progress(native_rt_, out) == 0;
}

std::vector<std::string> TempoAuto::no_route_lines(const std::string& auto_name) {
    std::vector<std::string> lines;
    if (native_rt_ == nullptr || connector_ || !std::isnan(auto_start_time_s_)) return lines;
    // a planning group holds at least one leg, so the legs bound the groups
    const int cap = static_cast<int>(segments_.size());
    std::vector<uint32_t> groups(2 * segments_.size());
    const int found =
        std::min(native::symbols().auto_warm_no_route(native_rt_, groups.data(), cap), cap);
    for (int i = 0; i < found; ++i) {
        const uint32_t first = groups[2 * i];
        const uint32_t last = groups[2 * i + 1];
        if (first > last || last >= segments_.size()) continue;
        if (std::find(no_route_given_.begin(), no_route_given_.end(), first) !=
            no_route_given_.end()) {
            continue;
        }
        no_route_given_.push_back(first);
        char route[64];
        if (starts_at_live_pose_) {
            std::snprintf(route, sizeof route, "the route from the robot's pose");
        } else {
            std::snprintf(route, sizeof route, "the route from (%.2f, %.2f)", start_pose_.x_m,
                          start_pose_.y_m);
        }
        const detail::Point2d& a = segments_[first].target;
        const detail::Point2d& b = segments_[last].target;
        char where[160];
        if (first == last) {
            std::snprintf(where, sizeof where, "to waypoint %u (%.2f, %.2f)", first + 1, a.x_m,
                          a.y_m);
        } else {
            std::snprintf(where, sizeof where,
                          "through waypoints %u to %u ((%.2f, %.2f) to (%.2f, %.2f))", first + 1,
                          last + 1, a.x_m, a.y_m, b.x_m, b.y_m);
        }
        lines.push_back("[Tempo] auto '" + auto_name + "': no path was found " + where + " of " +
                        route +
                        "; when the auto runs, the robot skips every leg it finds no path for,"
                        " with its commands. Check " +
                        (first == last ? "that waypoint" : "those waypoints") +
                        " against the field's obstacles and the route's avoid regions.");
    }
    return lines;
}

const double* TempoAuto::status_block() const {
    if (!status_valid_) refresh_status(last_now_s_);
    return status_;
}

const double* TempoAuto::status_at(double now_s) const {
    if (!status_valid_ || std::memcmp(&now_s, &status_now_, sizeof now_s) != 0) {
        refresh_status(now_s);
    }
    return status_;
}

void TempoAuto::refresh_status(double now_s) const {
    if (native::symbols().auto_status(native_rt_, now_s, status_, kStatusLen) < 0) {
        if (native_rt_ != nullptr && !tick_fault_) {
            // a live handle the core could not read: the reason is latched for
            // the owner to end the auto on, as a refused tick's is.
            const char* why = native::symbols().last_error();
            tick_fault_ = std::string("the core could not read the auto's status: ")
                + (why != nullptr && *why != '\0' ? why : "no reason given");
        }
        // nothing stands, and a phase read of a refused handle is Cancelled, as
        // the single phase query answers a null one.
        for (double& slot : status_) slot = 0.0;
        status_[status::kPhase] = 6.0;
        status_[status::kElapsed] = std::numeric_limits<double>::quiet_NaN();
    }
    status_valid_ = true;
    status_now_ = now_s;
}

uint64_t TempoAuto::plan_key() const {
    if (native_rt_ == nullptr) return 0;
    const double* block = status_block();
    return (static_cast<uint64_t>(block[status::kPathSerial]) << 32)
        | static_cast<uint64_t>(block[status::kPathRevision]);
}

uint64_t TempoAuto::ahead_key() const {
    if (native_rt_ == nullptr) return 0;
    const double* block = status_block();
    return (static_cast<uint64_t>(block[status::kAheadHigh]) << 32)
        | static_cast<uint64_t>(block[status::kAheadLow]);
}

bool TempoAuto::warm_consistent() const {
    if (!runtime_alliance_supplier_ || !runtime_alliance_) {
        return true;
    }
    return *runtime_alliance_ == runtime_alliance_supplier_();
}

// lifecycle

detail::RobotSpeeds TempoAuto::tick(const detail::Pose2d& current_pose, double now_s) {
    if (!std::isfinite(now_s)) {
        measured_motion_.reset();
        if (native_rt_) {
            double speeds[3]{};
            native::symbols().auto_tick(
                native_rt_, current_pose.x_m, current_pose.y_m, current_pose.heading_rad,
                now_s, 0, 0, 0, nullptr, 0, speeds, nullptr, 0);
            drop_status();
        }
        return detail::RobotSpeeds{};
    }
    // a tick without a pose goes to the core like any other: the auto clock
    // starts on the first tick either way, match_time moments and a leg's
    // clock triggers and give-up time run on it, and the core holds every leg
    // at rest until a tick brings a pose.
    const bool first_tick = std::isnan(auto_start_time_s_);
    if (first_tick) {
        auto_start_time_s_ = std::isnan(auto_clock_anchor_s_) ? now_s : auto_clock_anchor_s_;
    }
    if (phase_ == Phase::Cancelled) {
        return detail::RobotSpeeds{};
    }
    ensure_native();
    if (first_tick && !std::isnan(auto_clock_anchor_s_)) {
        native::symbols().auto_set_auto_start(native_rt_, auto_clock_anchor_s_);
    }
    if (first_tick && pose_before_reset_) {
        native::symbols().auto_await_start_reset_v1(native_rt_, pose_before_reset_->x_m,
                                                    pose_before_reset_->y_m,
                                                    pose_before_reset_->heading_rad);
    }
    if (measured_motion_) {
        native::symbols().auto_set_measured_motion_v1(
            native_rt_, measured_motion_->vx_mps, measured_motion_->vy_mps,
            measured_motion_->omega_rad_ps);
        measured_motion_.reset();
    }
    // a predicate, aim supplier or other robot-code callback that throws
    // reaches the caller, which ends its command at rest, as Java's
    // TempoCommand rethrows it; only the core refusing the tick and the
    // custom controller are tick faults (native_tick). The core run is
    // cancelled first, as Java's and Python's runtimes cancel theirs, so a
    // caller that ticks the auto directly is left with no run that drives on.
    try {
        return native_tick(current_pose, now_s);
    } catch (...) {
        native::symbols().auto_cancel(native_rt_);
        drop_status();
        end_control(true);
        throw;
    }
}

void TempoAuto::set_measured_motion(const detail::RobotSpeeds& motion) {
    if (std::isfinite(motion.vx_mps) && std::isfinite(motion.vy_mps) &&
        std::isfinite(motion.omega_rad_ps)) {
        measured_motion_ = motion;
    }
}

void TempoAuto::await_start_reset(const detail::Pose2d& before) {
    if (std::isnan(auto_start_time_s_)) pose_before_reset_ = before;
}

void TempoAuto::anchor_auto_clock(double auto_start_s) {
    if (std::isnan(auto_start_time_s_) && std::isfinite(auto_start_s)) {
        auto_clock_anchor_s_ = auto_start_s;
    }
}

bool TempoAuto::is_complete(double /*now_s*/) const {
    if (native_rt_ != nullptr) {
        // CANCELLED, or DONE with the last command at rest: a route that ends
        // while the robot moves keeps ticking after DONE, slowing within the
        // last leg's limits, until the core reports it complete
        const int code = native_phase_code();
        if (code == 6) {
            return true;
        }
        return code == 5 && native::symbols().auto_is_complete(native_rt_) != 0;
    }
    return phase_ == Phase::Done || phase_ == Phase::Cancelled;
}

bool TempoAuto::wedged() const {
    return native_rt_ != nullptr && status_block()[status::kWedged] != 0.0;
}

std::optional<detail::Pose2d> TempoAuto::expected_pose(double now_s) const {
    if (native_rt_ == nullptr) return std::nullopt;
    const double* block = status_at(now_s);
    if (block[status::kHasExpected] == 0.0) {
        return std::nullopt;
    }
    return detail::Pose2d{block[status::kExpected], block[status::kExpected + 1],
                  block[status::kExpected + 2]};
}

void TempoAuto::apply_gains(const FollowerGains& gains) {
    live_gains_ = gains;
    if (native_rt_ != nullptr) {
        native::symbols().auto_apply_gains(
            native_rt_,
            gains.translation.kp, gains.translation.ki, gains.translation.kd,
            gains.rotation.kp, gains.rotation.ki, gains.rotation.kd);
    }
}

int TempoAuto::replans() const {
    if (native_rt_ != nullptr) {
        // the count is a u32 the core writes as a double.
        return static_cast<int>(static_cast<uint32_t>(status_block()[status::kReplans]));
    }
    return 0;
}

std::optional<double> TempoAuto::last_replan_at() const {
    if (native_rt_ != nullptr) {
        const double last_at = status_block()[status::kLastReplan];
        if (std::isnan(last_at)) return std::nullopt;
        return last_at;
    }
    return std::nullopt;
}

bool TempoAuto::replan_failed() const {
    if (native_rt_ != nullptr) {
        return status_block()[status::kReplanFailed] != 0.0;
    }
    return false;
}

void TempoAuto::cancel() {
    if (native_rt_ != nullptr) {
        native::symbols().auto_cancel(native_rt_);
        drop_status();
    }
    phase_ = Phase::Cancelled;
    end_control(true);
}

std::unique_ptr<TempoAuto> TempoAuto::with_extension(RobotExtension extension) const {
    std::vector<detail::SegmentSpec> segments = segments_;
    for (detail::SegmentSpec& spec : segments) {
        spec.extension = extension;
    }
    auto out = std::unique_ptr<TempoAuto>(new TempoAuto(
        start_pose_, origin_alliance_, runtime_alliance_supplier_, reset_odometry_,
        std::move(segments), avoid_zone_mask_, custom_avoid_zones_, tree_slots_->layout()));
    out->preplan_ahead_ = preplan_ahead_;
    out->speed_levels_ = speed_levels_;
    out->start_bias_ = start_bias_;
    return out;
}

// wrapper coordination

std::vector<CommandHandle> TempoAuto::drain_pending_blocking_commands() {
    if (native_rt_ != nullptr) {
        // the core holds no command handles; synthesize the drain from the
        // phase it reports, once per (phase, segment) entry.
        const int code = native_phase_code();
        if (code != 1 && code != 3) return {};
        const long long key = static_cast<long long>(code) * 1'000'000LL
            + static_cast<long long>(status_block()[status::kSegment]);
        if (key == native_blocking_drained_key_) return {};
        native_blocking_drained_key_ = key;
        const detail::SegmentSpec& spec = native_current_spec();
        // a leg that failed never stands here: the core moves past its run_after.
        return code == 1 ? spec.run_before : spec.run_after;
    }
    return {};
}

std::vector<CommandHandle> TempoAuto::drain_pending_schedule_commands() {
    std::vector<CommandHandle> commands;
    for (const auto& event : drain_hook_events())
        if (!event.window_end) commands.push_back(event.command);
    return commands;
}

std::vector<TempoAuto::HookEvent> TempoAuto::drain_hook_events() {
    if (drive_faulted()) {
        return {};
    }
    return take_fired_events();
}

std::vector<TempoAuto::HookEvent> TempoAuto::take_fired_events() {
    if (native_rt_ != nullptr) {
        // the notify seams (blocking-done, arrival, failure) fire runDuring /
        // fail-case references outside any tick; pull those from the core
        // before flushing, so they land in the same wrapper loop.
        // a drain writes at most kFiredCap firings, and a full buffer may leave
        // more queued, so drain until one comes back short. Each pass takes a
        // full buffer off a finite queue.
        constexpr uint32_t kFiredCap = 64;
        uint32_t fired[3 * kFiredCap];
        int32_t n = 0;
        do {
            n = native::symbols().auto_drain_fired(native_rt_, fired, kFiredCap);
            resolve_native_fired(fired, n);
        } while (n >= static_cast<int32_t>(kFiredCap));
        // copied out rather than moved, so the resolved list keeps its
        // capacity: a tick that fires several hooks then costs one
        // exact-size allocation instead of a regrowth per hook.
        std::vector<HookEvent> out(native_fired_.begin(), native_fired_.end());
        native_fired_.clear();
        return out;
    }
    return {};
}

void TempoAuto::notify_blocking_done(double now_s) {
    if (native_rt_ != nullptr) {
        last_now_s_ = now_s;
        drop_status();
        native::symbols().auto_notify_blocking_done(native_rt_, now_s);
    }
}

void TempoAuto::notify_segment_arrived_by_tolerance(double now_s) {
    if (native_rt_ != nullptr) {
        last_now_s_ = now_s;
        drop_status();
        native::symbols().auto_notify_arrived(native_rt_, now_s);
        if (native_phase_code() != 2) end_control(false);
    }
}

void TempoAuto::notify_segment_failed(double now_s) {
    if (native_rt_ != nullptr) {
        last_now_s_ = now_s;
        drop_status();
        native::symbols().auto_notify_failed(native_rt_, now_s);
        end_control(true);
    }
}

void TempoAuto::notify_handoff_done(double now_s) {
    if (native_rt_ != nullptr) {
        last_now_s_ = now_s;
        drop_status();
        native::symbols().auto_notify_handoff_done(native_rt_, now_s);
    }
}

void TempoAuto::notify_handoff_refused(double now_s) {
    if (native_rt_ != nullptr) {
        last_now_s_ = now_s;
        drop_status();
        native::symbols().auto_notify_handoff_refused(native_rt_, now_s);
    }
}

CommandHandle TempoAuto::take_arrival() {
    CommandHandle arrival = native_arrival_;
    native_arrival_ = nullptr;
    return arrival;
}

// queries

const detail::SegmentSpec* TempoAuto::current_segment_spec() const {
    const int index = current_segment();
    if (index < 0 || index >= static_cast<int>(segments_.size())) {
        return nullptr;
    }
    return &segments_[static_cast<std::size_t>(index)];
}

TempoAuto::Phase TempoAuto::phase() const {
    if (native_rt_ != nullptr) {
        switch (native_phase_code()) {
            case 0: return Phase::NotStarted;
            case 1: return Phase::PreBlocking;
            case 2: return Phase::Driving;
            case 3: return Phase::PostBlocking;
            case 4: return Phase::Waiting;
            case 5: return Phase::Done;
            case 7: return Phase::HandedOff;
            default: return Phase::Cancelled;
        }
    }
    return phase_;
}

int TempoAuto::current_segment() const {
    if (native_rt_ != nullptr) {
        return static_cast<int>(static_cast<uint32_t>(status_block()[status::kSegment]));
    }
    return -1;
}

std::string TempoAuto::skipped_leg_message(int leg) const {
    char where[96] = "";
    if (leg >= 0 && leg < static_cast<int>(segments_.size())) {
        const detail::Point2d& t = segments_[static_cast<std::size_t>(leg)].target;
        std::snprintf(where, sizeof(where), " (target %.3f, %.3f)", t.x_m, t.y_m);
    }
    if (connector_) {
        return std::string("[Tempo] the drive to the next route's start") + where
               + " has no plannable route; skipped";
    }
    return "[Tempo] leg " + std::to_string(leg + 1) + where
           + " has no plannable route; skipped, including its hooks";
}

std::optional<detail::Point2d> TempoAuto::current_segment_target() const {
    if (native_rt_ != nullptr) {
        const double* block = status_block();
        if (block[status::kHasTarget] == 0.0) {
            return std::nullopt;
        }
        return detail::Point2d{block[status::kTarget], block[status::kTarget + 1]};
    }
    const detail::SegmentSpec* spec = current_segment_spec();
    if (spec == nullptr) {
        return std::nullopt;
    }
    return flipped_ ? detail::mirror(spec->target, *flip_center_, flip_symmetry_) : spec->target;
}

std::optional<double> TempoAuto::current_target_heading_rad() const {
    // heading-coupled control (RAMSETE) follows the path tangent and ignores the
    // rotation profile. As with facing_travel(), arrival has no fixed heading goal.
    const detail::SegmentSpec* segment = current_segment_spec();
    if (segment != nullptr && segment->follow_mode.is_heading_coupled()) {
        return std::nullopt;
    }
    // a reactive aim with no baked keyframe steers the heading live, so the
    // profile's end heading is only the held chain start: gating on it holds
    // the leg until the core's clock ends it. Freeze reads a route's exit
    // heading by the same rule.
    if (segment != nullptr && !segment->aims.empty() && segment->rotation.keyframes.empty()) {
        return std::nullopt;
    }
    if (headings_from_core_ && native_rt_ != nullptr) {
        // the core knows the heading the legs after a reactive aim start from.
        const double* block = status_block();
        if (block[status::kHasTargetHeading] == 0.0) {
            return std::nullopt;
        }
        return block[status::kTargetHeading];
    }
    if (segment == nullptr) {
        return std::nullopt;
    }
    // mirror the one angle the gate reads, not the whole profile: this runs
    // every tick the robot is near its target. Each angle flips on its own,
    // so this is the flipped profile's end heading exactly.
    const std::optional<double> heading = segment->rotation.target_heading_rad();
    if (!heading || !flipped_) {
        return heading;
    }
    return Mirroring::flip_heading(*heading, flip_symmetry_);
}

bool TempoAuto::arrived_by_tolerance(const detail::Pose2d& robot_pose,
                                     double translation_tolerance_m,
                                     double rotation_tolerance_rad) const {
    double distance;
    if (native_rt_ != nullptr) {
        const double* block = status_block();
        if (block[status::kHasTarget] == 0.0) return false;
        distance = robot_pose.x_m == block[status::kTickX] && robot_pose.y_m == block[status::kTickY]
            ? block[status::kTargetDistance]
            : detail::core_hypot(robot_pose.x_m - block[status::kTarget],
                                 robot_pose.y_m - block[status::kTarget + 1]);
    } else {
        std::optional<detail::Point2d> target = current_segment_target();
        if (!target) return false;
        distance = detail::core_hypot(robot_pose.x_m - target->x_m, robot_pose.y_m - target->y_m);
    }
    // written so a NaN distance fails: one NaN pose sample must not end a leg,
    // and a leg with no heading goal has no second check to catch it.
    if (!(distance <= translation_tolerance_m)) {
        return false;
    }
    std::optional<double> target_heading = current_target_heading_rad();
    if (!target_heading) {
        return true;
    }
    const double delta = robot_pose.heading_rad - *target_heading;
    // atan2(sin, cos), not a while-loop: a large angle from a misbehaving pose
    // estimator would otherwise spin the 20 ms robot loop.
    return std::abs(std::atan2(std::sin(delta), std::cos(delta))) <= rotation_tolerance_rad;
}

detail::Pose2d TempoAuto::runtime_start_pose() {
    if (native_rt_ == nullptr && !awaits_live_start() && reads_targets_at_start()) {
        // the route is built once its targets are read; its start is known before that
        if (!runtime_alliance_) resolve_flip_state();
        return detail::AllianceFrame{*runtime_alliance_, flipped_, flip_center_, flip_symmetry_}
            .pose(start_pose_);
    }
    // ensure_native resolves the flip fields used by the
    // runtime_alliance and is_flipped queries.
    ensure_native();
    double out3[3];
    native::symbols().auto_runtime_start_pose(native_rt_, out3);
    return detail::Pose2d{out3[0], out3[1], out3[2]};
}

double TempoAuto::current_segment_elapsed_s(double now_s) const {
    if (native_rt_ == nullptr) {
        return std::numeric_limits<double>::quiet_NaN();
    }
    return status_at(now_s)[status::kElapsed];
}

double TempoAuto::auto_elapsed_s(double now_s) const {
    if (std::isnan(auto_start_time_s_)) {
        return std::numeric_limits<double>::quiet_NaN();
    }
    return now_s - auto_start_time_s_;
}

std::vector<detail::Pose2d> TempoAuto::planned_poses(int count) const {
    std::vector<detail::Pose2d> out;
    std::vector<double> raw;
    planned_poses_into(count, out, raw);
    return out;
}

std::vector<detail::Pose2d> TempoAuto::planned_poses_ahead(int count_per_unit) const {
    std::vector<detail::Pose2d> out;
    std::vector<double> raw;
    planned_poses_ahead_into(count_per_unit, out, raw);
    return out;
}

namespace {

/// the core's [x, y, heading] triples as poses, replacing `out`'s contents.
void poses_from_triples(const std::vector<double>& raw, uint32_t n, std::vector<detail::Pose2d>& out) {
    out.clear();
    out.reserve(n);
    for (uint32_t i = 0; i < n; ++i) {
        out.push_back(detail::Pose2d{raw[3 * i], raw[3 * i + 1], raw[3 * i + 2]});
    }
}

} // namespace

void TempoAuto::planned_poses_into(int count, std::vector<detail::Pose2d>& out,
                                   std::vector<double>& raw) const {
    if (native_rt_ == nullptr) {
        out.clear();
        return;
    }
    const int n_req = detail::bounded_pose_count(count, 1);
    // grown, never shrunk: the telemetry alternates between two sizes.
    raw.resize(std::max(raw.size(), 3 * static_cast<std::size_t>(n_req)));
    const uint32_t n = native::symbols().auto_planned_poses(
        native_rt_, static_cast<uint32_t>(n_req), raw.data());
    poses_from_triples(raw, n, out);
}

void TempoAuto::planned_poses_ahead_into(int count_per_unit, std::vector<detail::Pose2d>& out,
                                         std::vector<double>& raw) const {
    if (native_rt_ == nullptr) {
        out.clear();
        return;
    }
    const int per = count_per_unit < 1 ? 1 : count_per_unit;
    const uint32_t max_total = static_cast<uint32_t>(per) * 8U;
    raw.resize(std::max(raw.size(), 3 * static_cast<std::size_t>(max_total)));
    const uint32_t n = native::symbols().auto_planned_poses_ahead(
        native_rt_, static_cast<uint32_t>(per), raw.data(), max_total);
    poses_from_triples(raw, n, out);
}

void TempoAuto::resolve_flip_state() {
    if (!runtime_alliance_supplier_) {
        runtime_alliance_ = origin_alliance_;
        flipped_ = false;
        flip_center_.reset();
        return;
    }
    apply_runtime_alliance(runtime_alliance_supplier_());
}

void TempoAuto::start_from(const detail::Pose2d& live) {
    if (native_rt_ != nullptr) {
        throw std::logic_error(
            "tempo: start_from(): the core runtime is already built with its start");
    }
    if (!runtime_alliance_) resolve_flip_state();
    const detail::Pose2d authored =
        flipped_ ? detail::mirror(live, *flip_center_, flip_symmetry_) : live;
    start_pose_ = authored;
    started_from_live_ = true;
    // the route now starts where this run does, so it is this runtime's own
    route_slot_.reset();
    // the leading legs a route with no start pose leaves NaN take the robot's heading
    for (detail::SegmentSpec& leg : segments_) {
        if (std::isnan(leg.rotation.start_heading_rad)) {
            leg.rotation.start_heading_rad = authored.heading_rad;
        }
    }
}

bool TempoAuto::reads_targets_at_start() const {
    return std::any_of(segments_.begin(), segments_.end(),
                       [](const detail::SegmentSpec& spec) { return spec.target_supplier != nullptr; });
}

std::optional<detail::TargetFailure> TempoAuto::read_targets() {
    if (native_rt_ != nullptr) {
        throw std::logic_error(
            "tempo: read_targets(): the core runtime is already built with its targets");
    }
    if (!runtime_alliance_) resolve_flip_state();
    std::vector<detail::SegmentSpec> read = segments_;
    for (std::size_t leg = 0; leg < read.size(); ++leg) {
        detail::SegmentSpec& spec = read[leg];
        if (!spec.target_supplier) continue;
        double value[3];
        if (std::optional<std::string> failure =
                spec.target_supplier->read(value, static_cast<int>(leg) + 1)) {
            return detail::TargetFailure{static_cast<int>(leg), std::move(*failure),
                                         spec.fail_case_fallback};
        }
        const detail::Point2d field{value[0], value[1]};
        // the value is field-frame: on a route that runs flipped it goes into
        // the authored frame mirrored, and the core mirrors it back
        spec.target = flipped_ ? detail::mirror(field, *flip_center_, flip_symmetry_) : field;
        if (!std::isnan(value[2])) {
            const double heading =
                flipped_ ? Mirroring::flip_heading(value[2], flip_symmetry_) : value[2];
            spec.rotation.keyframes.push_back({1.0, heading, std::nullopt});
            spec.rotation.free_heading = false;
        }
        spec.target_supplier.reset();
        // the legs now go where this run read them to, so the route is this runtime's own
        route_slot_.reset();
    }
    segments_ = std::move(read);
    return std::nullopt;
}

void TempoAuto::preset_runtime_alliance(Alliance alliance) {
    if (native_rt_ != nullptr) {
        throw std::logic_error(
            "tempo: preset_runtime_alliance(): the core runtime is already built");
    }
    if (!runtime_alliance_supplier_) return;
    apply_runtime_alliance(alliance);
}

void TempoAuto::apply_runtime_alliance(Alliance alliance) {
    const auto frame = detail::resolve_alliance_frame(origin_alliance_, alliance);
    runtime_alliance_ = frame.alliance;
    flipped_ = frame.flipped;
    flip_center_ = frame.center;
    flip_symmetry_ = frame.symmetry;
}

// the Rust sequencer owns route execution. Serialize on first use so autos
// constructed before Tempo::configure(...) resolve the installed config and
// game pack. An unconfigured runtime throws before creating a native handle.
void TempoAuto::ensure_native() {
    if (native_rt_ != nullptr) {
        return;
    }
    if (awaits_live_start()) {
        throw std::logic_error(
            "tempo: a route with no start pose starts where the robot is; its command reads"
            " the robot's pose as it starts (TempoAuto::start_from)");
    }
    if (!Tempo::is_ready()) {
        throw std::logic_error(
            "[Tempo] a route cannot be driven before the robot states its config and game"
            " pack; call Tempo::configure(...) first");
    }
    built_config_ = std::make_shared<const detail::RobotConfig>(Tempo::config());
    built_pack_ = detail::active_pack_owner();
    built_config_generation_ = detail::config_generation();
    if (connector_route_) {
        // a Setlist connector runs the drive the core made for it, under the
        // configuration it was made under
        const std::pair<std::uint8_t, double> planned = connector_planning();
        if (!runtime_alliance_) resolve_flip_state();
        const Alliance runtime = runtime_alliance_ ? *runtime_alliance_ : origin_alliance_;
        if (connector_config_->core_refusal) {
            detail::throw_route_problem(0, connector_config_->core_refusal->c_str());
        }
        std::uint8_t problem = 0;
        native_rt_ = native::route_config_symbols().auto_new(
            Tempo::pack().handle(), connector_config_->handle.get(), connector_route_->handle.get(),
            alliance_code(runtime), planned.first, planned.second, &problem);
        if (native_rt_ == nullptr) {
            // the core read the route and refused it. There is nowhere else to
            // run it, and the core says why on every branch (read on this
            // thread, before anything else can overwrite it).
            detail::throw_route_problem(0, native::symbols().last_error());
        }
        built_route_ = connector_route_;
        built_resolved_ = connector_config_;
        built_planning_mode_ = planned.first;
        built_plan_wait_s_ = planned.second;
    } else {
        const detail::RobotConfig& cfg = Tempo::config();
        const auto [resolved, route] = prepare_build(cfg);
        const std::pair<std::uint8_t, double> planned = planning();
        if (!runtime_alliance_) resolve_flip_state();
        if (resolved->core_refusal) {
            refuse_first_unreachable_level(cfg);
            detail::throw_route_problem(0, resolved->core_refusal->c_str());
        }
        const Alliance runtime = runtime_alliance_ ? *runtime_alliance_ : origin_alliance_;
        std::uint8_t problem = 0;
        native_rt_ = native::route_config_symbols().auto_new(
            Tempo::pack().handle(), resolved->handle.get(), route->handle.get(),
            alliance_code(runtime), planned.first, planned.second, &problem);
        if (native_rt_ == nullptr) {
            // read on this thread, before anything else can overwrite it.
            const char* why = native::symbols().last_error();
            const std::string reason = why != nullptr ? why : "";
            refuse_first_unreachable_level(cfg);
            detail::throw_route_problem(problem, reason.c_str());
        }
        // a leg authored at a Speed reads, from here on, that level under the
        // config the runtime was built from
        for (std::size_t i = 0; i < speed_levels_.size() && i < segments_.size(); ++i) {
            if (speed_levels_[i]) {
                segments_[i].constraints = detail::config_speed(*resolved, *speed_levels_[i]);
            }
        }
        built_route_ = route;
        built_resolved_ = resolved;
        built_planning_mode_ = planned.first;
        built_plan_wait_s_ = planned.second;
    }
    if (flow_request_) {
        if (const std::shared_ptr<const detail::FlowNext> next = flow_request_()) {
            detail::flow_into(native_rt_, *next);
        }
    }
    // a route is built for every run and every warm-up, and says its lines once;
    // the routes that did are kept by content.
    // the content is the route and the planning mode it was built with; a
    // Setlist connector's is its route text naming that mode, so it never
    // shares a key with an authored route
    const std::shared_ptr<const std::string> said =
        detail::resolved_text_of(built_route_, built_resolved_, Tempo::pack().handle());
    const std::string& said_text = *said;
    const bool first_said = connector_route_
        ? note_route_said(with_planning(said_text, built_planning_mode_, built_plan_wait_s_))
        : note_route_said(said_text,
                          (std::hash<double>{}(built_plan_wait_s_) << 2) + built_planning_mode_);
    if (first_said) {
        report_passed_on_arrival();
    }
    // room for one native call's worth of fired hooks (it hands over at most
    // 64), so resolving them does not grow the list on the robot loop.
    native_fired_.reserve(64);
    if (live_gains_) {
        // apply_gains called before the first tick: carry it across.
        const FollowerGains& g = *live_gains_;
        native::symbols().auto_apply_gains(
            native_rt_, g.translation.kp, g.translation.ki, g.translation.kd,
            g.rotation.kp, g.rotation.ki, g.rotation.kd);
    }
    if (log_mask_ != 0) native::symbols().auto_set_log_mask(native_rt_, log_mask_);
}

std::shared_ptr<const detail::AuthoredRoute> TempoAuto::authored_route() const {
    const auto read = [this] {
        return detail::read_authored_route(route_document(segments_));
    };
    if (route_slot_ && route_slot_preplan_ == preplan_ahead_) {
        return route_slot_->get(Tempo::is_ready() && Tempo::config().is_differential(),
                                detail::leg_replan_basis(segments_), read);
    }
    return read();
}

std::pair<std::shared_ptr<const detail::ResolvedConfig>, std::shared_ptr<const detail::AuthoredRoute>>
TempoAuto::prepare_build(const detail::RobotConfig& cfg) const {
    try {
        if (std::isnan(cfg.max_angular_acceleration_rad_s2) || cfg.max_angular_acceleration_rad_s2 < 0.0) {
            throw std::invalid_argument("max_angular_acceleration_rad_s2 must not be negative or NaN");
        }
        std::shared_ptr<const detail::ResolvedConfig> resolved = detail::resolved_config(cfg);
        if (resolved->route_refusal) throw std::invalid_argument(*resolved->route_refusal);
        std::shared_ptr<const detail::AuthoredRoute> route = authored_route();
        require_crossings_in_pack(segments_);
        return {std::move(resolved), std::move(route)};
    } catch (const std::exception&) {
        // a leg's Speed was resolved before anything else was checked
        refuse_first_unreachable_level(cfg);
        throw;
    }
}

void TempoAuto::require_crossings_in_pack(const std::vector<detail::SegmentSpec>& segments) {
    for (const detail::SegmentSpec& spec : segments) {
        for (const detail::SegmentSpec::Crossing& crossing : spec.crossings) {
            // unreachable through Composer::cross(), which resolves the id
            // against the loaded pack while the route is being authored, and
            // again at freeze for a route authored before Tempo::configure(...)
            // ran. Kept as a backstop for a SegmentSpec built by other means,
            // which would otherwise reach the core with an unresolvable id.
            if (Tempo::pack().terrain_index(crossing.id) < 0) {
                throw std::invalid_argument(
                    "crossing terrain '" + crossing.id + "' is not in the loaded"
                    " game pack; check the id against the pack's [[terrain]] ids");
            }
        }
    }
}

void TempoAuto::refuse_first_unreachable_level(const detail::RobotConfig& config) const {
    std::shared_ptr<const detail::ResolvedConfig> resolved;
    try {
        resolved = detail::resolved_config(config);
    } catch (const std::exception&) {
        return;
    }
    for (std::size_t i = 0; i < speed_levels_.size() && i < segments_.size(); ++i) {
        if (speed_levels_[i]) (void)detail::config_speed(*resolved, *speed_levels_[i]);
    }
}

void TempoAuto::set_log_mask(uint32_t mask) {
    log_mask_ = mask;
    if (native_rt_ != nullptr) native::symbols().auto_set_log_mask(native_rt_, mask);
}

int TempoAuto::read_log(double now_s, double* frame, uint32_t frame_cap, double* events,
                        uint32_t event_cap, uint8_t* text, uint32_t text_cap) {
    if (native_rt_ == nullptr) return 0;
    const int32_t written = native::symbols().auto_log(native_rt_, now_s, frame, frame_cap,
                                                       events, event_cap, text, text_cap);
    return written < 0 ? 0 : written;
}

int TempoAuto::log_zones(double* points, uint32_t points_cap, uint8_t* names,
                         uint32_t names_cap, uint32_t sizes[2]) const {
    if (native_rt_ == nullptr) return -1;
    return native::symbols().auto_log_zones(native_rt_, points, points_cap, names, names_cap,
                                            sizes);
}

int TempoAuto::native_phase_code() const {
    return static_cast<int>(status_block()[status::kPhase]);
}

void TempoAuto::resolve_native_fired(const uint32_t* fired, int32_t n) {
    constexpr uint32_t kFiredCap = 64;
    const uint32_t fired_count = n < 0 ? 0
        : std::min(static_cast<uint32_t>(n), kFiredCap);
    for (uint32_t i = 0; i < fired_count; ++i) {
        // each triple names a segment and a hook this route declared, so the
        // bounds hold for anything the core emits. at() keeps a triple that
        // does not from reading past the vectors, which is what List.get and
        // Python indexing already do in the other two bindings.
        const detail::SegmentSpec& fired_spec = segments_.at(fired[3 * i]);
        const uint32_t index = fired[3 * i + 2];
        CommandHandle cmd = nullptr;
        switch (fired[3 * i + 1]) {
            case 0: cmd = fired_spec.run_during.at(index); break;
            case 4:
            case 1: cmd = fired_spec.timed_triggers.at(index).command; break;
            case 3:
                // the arrival is taken on its own, by its kind
                native_arrival_ = fired_spec.arrive_with;
                continue;
            default: cmd = fired_spec.fail_case_fallback; break;
        }
        if (cmd != nullptr) {
            native_fired_.push_back(HookEvent{cmd, fired[3 * i + 1] == 4});
        }
    }
}

void TempoAuto::report_passed_on_arrival() const {
    // room for a few of the core's lines; more are read again at their length.
    std::vector<uint8_t> buffer(512);
    const auto& symbols = native::symbols();
    int32_t length = symbols.auto_passed_on_arrival_lines(
        native_rt_, buffer.data(), static_cast<uint32_t>(buffer.size()));
    if (length <= 0) {
        return;
    }
    if (static_cast<std::size_t>(length) > buffer.size()) {
        buffer.resize(static_cast<std::size_t>(length));
        length = symbols.auto_passed_on_arrival_lines(
            native_rt_, buffer.data(), static_cast<uint32_t>(buffer.size()));
    }
    const std::size_t size = std::min(static_cast<std::size_t>(std::max(length, 0)), buffer.size());
    // the lines arrive separated by '\n' with no terminator.
    ::tempo::detail::console_err(
        std::string(buffer.begin(), buffer.begin() + static_cast<std::ptrdiff_t>(size)));
}

const detail::SegmentSpec& TempoAuto::native_current_spec() const {
    const auto index = static_cast<std::size_t>(
        static_cast<uint32_t>(status_block()[status::kSegment]));
    return segments_[std::min(index, segments_.size() - 1)];
}

void TempoAuto::latch_tick_fault(std::string reason, std::optional<int> driving) {
    // a controller's end() that threw after the last leg keeps its own line
    if (fault_after_last_leg_) say_fault();
    fault_after_last_leg_ = false;
    fault_leg_ = driving ? *driving : driving_leg();
    tick_fault_ = std::move(reason);
    fault_said_ = false;
    cancel();
    say_fault();
}

void TempoAuto::arrive_in_core_for_test(double now_s) {
    native::symbols().auto_notify_arrived(native_rt_, now_s);
    drop_status();
}

void TempoAuto::attach_controller_for_test(const Control& control, const detail::Pose2d& pose,
                                           double now_s) {
    const double reference[7]{pose.x_m, pose.y_m, pose.heading_rad, 0.0, 0.0, 0.0, 0.0};
    control_session_.compute(control, current_segment(), pose, now_s, 0.0, detail::RobotSpeeds{},
                             reference, 1);
}

int TempoAuto::driving_leg() const {
    if (native_rt_ == nullptr) return -1;
    // read afresh, since a notification can have ended the leg the last status
    // names; a handle too broken to read leaves the status its last tick wrote
    double fresh[kStatusLen];
    const double* block =
        native::symbols().auto_status(native_rt_, last_now_s_, fresh, kStatusLen) >= 0
            ? fresh
            : status_;
    const int phase = static_cast<int>(block[status::kPhase]);
    if (phase != 2 && phase != 7) return -1;
    return static_cast<int>(static_cast<uint32_t>(block[status::kSegment]));
}

void TempoAuto::say_fault() {
    if (!tick_fault_ || std::exchange(fault_said_, true)) return;
    ::tempo::detail::console_fatal(fault_after_last_leg_
        ? "[Tempo] " + *tick_fault_ + "; the route's last leg had already ended"
        : "[Tempo] auto tick failed: " + *tick_fault_ + "; commanding zero and ending this route");
}

bool TempoAuto::last_leg_over() const {
    if (native_rt_ == nullptr || segments_.empty()) return false;
    const int phase = native_phase_code();
    const int last = static_cast<int>(segments_.size()) - 1;
    // POST_BLOCKING on the last leg, or DONE. WAITING holds its index on a next leg
    // that has not driven.
    if (phase != 5 && (phase != 3 || current_segment() < last)) return false;
    const auto failed = failed_segment_indices();
    return std::find(failed.begin(), failed.end(), last) == failed.end();
}

/// a custom controller whose end() throws here, outside a tick (the leg ended by
/// an arrival, a failure notification, a cancel or destruction), latches the
/// reason; nothing propagates, as Java's NativeAutoRuntime endControl and
/// Python's _end_control latch it. The run is cancelled, unless the last leg is
/// over without failing. A reason already latched, such as the core refusing the
/// tick whose fault ends the controller, stands, as Java's TempoAuto keeps its
/// first tickFault.
void TempoAuto::end_control(bool interrupted) {
    std::string reason = "custom controller cleanup failed";
    try {
        control_session_.end(interrupted);
        return;
    } catch (const std::exception& error) {
        reason += std::string(": ") + error.what();
    } catch (...) {
    }
    const bool over = last_leg_over();
    if (!tick_fault_) {
        fault_after_last_leg_ = over;
        tick_fault_ = std::move(reason);
    }
    // that drive is over, and what follows it still runs
    if (over) return;
    if (native_rt_) {
        native::symbols().auto_cancel(native_rt_);
        drop_status();
    }
    phase_ = Phase::Cancelled;
}

detail::RobotSpeeds TempoAuto::native_tick(const detail::Pose2d& current_pose, double now_s) {
    const auto& s = native::symbols();
    void* tick_handle = std::exchange(fault_next_tick_for_test_, false) ? nullptr : native_rt_;
    constexpr uint32_t kFiredCap = 64;
    double speeds3[3] = {0.0, 0.0, 0.0};
    uint32_t fired[3 * kFiredCap];
    int32_t n = -2;
    const std::size_t reentry_limit = 4 * segments_.size() + 16;
    for (std::size_t attempt = 0; attempt < reentry_limit; ++attempt) {
        const detail::SegmentSpec& spec = native_current_spec();
        // the core reads no host answer on a tick without a pose, so no robot-code
        // predicate or supplier runs for one.
        const bool posed = std::isfinite(current_pose.x_m) && std::isfinite(current_pose.y_m)
            && std::isfinite(current_pose.heading_rad);
        // each check that can matter on this leg answers once, shared by its trees
        // (from bit 63 down), its plain when triggers and aims (low bits) and its
        // end_when; the core tests the trees themselves.
        uint8_t until = 0;
        uint64_t when_bits = 0;
        uint64_t aim_when_bits = 0;
        if (posed) {
            tree_slots_->ask(static_cast<std::size_t>(std::max(current_segment(), 0)));
            until = tree_slots_->until() ? 1 : 0;
            when_bits = tree_slots_->when_bits();
            aim_when_bits = tree_slots_->aim_bits();
        }

        // Aims evaluate in the core; only what lives in robot code crosses,
        // Condition::when answers as bits, supplier values as two slots per aim.
        // the supplier slots live on the auto rather than on the stack so a route
        // with a moving target does not allocate on the robot loop.
        bool aim_supplied_filled = false;
        const std::size_t supplier_count = posed ? spec.aims.size() : 0;
        for (std::size_t i = 0; i < supplier_count; ++i) {
            const detail::Aim& aim = spec.aims[i];
            const bool supplier = aim.kind() == detail::Aim::Kind::SuppliedHeading
                || aim.kind() == detail::Aim::Kind::TowardSupplier;
            if (!supplier) continue;
            if (!aim_supplied_filled) {
                aim_supplied_.assign(2 * spec.aims.size(),
                                     std::numeric_limits<double>::quiet_NaN());
                aim_supplied_filled = true;
            }
            if (aim.kind() == detail::Aim::Kind::SuppliedHeading) {
                if (aim.angle_supplier_) {
                    if (std::optional<double> rad = aim.angle_supplier_()) {
                        aim_supplied_[2 * i] = *rad;
                    }
                }
            } else if (aim.point_supplier_) {
                if (std::optional<detail::Point2d> p = aim.point_supplier_()) {
                    aim_supplied_[2 * i] = p->x_m;
                    aim_supplied_[2 * i + 1] = p->y_m;
                }
            }
        }

        n = s.auto_tick_status(
            tick_handle, current_pose.x_m, current_pose.y_m, current_pose.heading_rad,
            now_s, until, when_bits, aim_when_bits,
            aim_supplied_filled ? aim_supplied_.data() : nullptr,
            aim_supplied_filled ? static_cast<uint32_t>(aim_supplied_.size()) : 0,
            speeds3, fired, kFiredCap, status_, static_cast<uint32_t>(kStatusLen));
        // a tick that returned 0 or more wrote the status block at now_s; the other
        // returns left it alone.
        status_valid_ = n >= 0;
        status_now_ = now_s;
        if (std::isfinite(now_s)) last_now_s_ = now_s;
        if (n != -2) break;
    }
    if (n == -2) {
        latch_tick_fault("native auto tick exceeded the leg-change re-entry limit");
        return {};
    }
    if (n < 0) {
        const char* error = s.last_error();
        latch_tick_fault(error && *error ? error : "native auto tick failed without a reason");
        return detail::RobotSpeeds{};
    }
    resolve_native_fired(fired, n);
    detail::RobotSpeeds cmd{speeds3[0], speeds3[1], speeds3[2]};

    // a custom controller, output filter or control session that throws here
    // is a tick fault: the run ends at rest and the error stays with the
    // auto, as Java's NativeAutoRuntime latches it.
    std::string controller_error;
    // the leg whose controller ran on an earlier tick and is still driving
    int driving = control_session_.active_leg();
    try {
        // one read each of phase and segment covers the rest of the tick; the
        // controller's end hook is the only thing here that runs robot code,
        // so only that branch re-reads what the hook could have moved.
        int segment_index = current_segment();
        int phase_code = native_phase_code();
        const detail::SegmentSpec& post = segments_[std::min(
            static_cast<std::size_t>(segment_index), segments_.size() - 1)];
        const int active_leg = control_session_.active_leg();
        if (active_leg >= 0 && (phase_code != 2 || segment_index != active_leg)) {
            const auto missed = missed_segment_indices();
            const bool ended_short = phase_code == 6
                || std::find(missed.begin(), missed.end(), active_leg) != missed.end();
            driving = -1;
            if (last_leg_over()) {
                end_control(ended_short);
            } else {
                control_session_.end(ended_short);
            }
            segment_index = current_segment();
            phase_code = native_phase_code();
        }
        if (post.follow_mode.has_hook() && phase_code == 2) {
            double reference[7]{};
            int status = s.auto_control_reference(native_rt_, now_s, reference);
            cmd = control_session_.compute(post.follow_mode, segment_index, current_pose, now_s,
                status_at(now_s)[status::kElapsed], cmd, reference, status);
            if (!native_rt_ || native_phase_code() != 2) return {};
            if (s.auto_record_output_v1(
                    native_rt_, now_s, cmd.vx_mps, cmd.vy_mps, cmd.omega_rad_ps) < 0) {
                throw std::runtime_error(s.last_error());
            }
        } else {
            control_session_.end(phase_code == 6);
        }
        return cmd;
    } catch (const std::exception& error) {
        controller_error = std::string("custom controller failed: ") + error.what();
    } catch (...) {
        controller_error = "custom controller failed";
    }
    try { control_session_.end(true); } catch (...) { }
    latch_tick_fault(std::move(controller_error), driving);
    return {};
}

namespace {

nlohmann::json replan_json(const ReplanSettings& rs) {
    nlohmann::json out = {
        {"enabled", rs.enabled},
        {"trackingErrorThresholdM", rs.tracking_error_threshold_m},
        {"minIntervalS", rs.min_interval_s},
        {"blendDurationS", rs.blend_duration_s},
        {"asyncReplan", rs.async_replan},
    };
    // the core reads a missing mode as REJOIN_PATH; leaving the default out
    // keeps the recorded routes in tests/fixtures/sequencing byte for byte
    if (rs.mode == ReplanMode::NewPath) out["mode"] = "NEW_PATH";
    return out;
}

const char* base_name(Control::Base base) {
    switch (base) {
        case Control::Base::Trajectory: return "TRAJECTORY";
        case Control::Base::Differential: return "DIFFERENTIAL";
    }
    throw std::logic_error("unsupported Control::Base");
}

// the condition kinds the core accepts for triggers and aims; anything else
// returns nullptr, which serialize_route turns into a throw.
const char* condition_kind_name(Condition::Kind kind) {
    switch (kind) {
        case Condition::Kind::Predicate: return "PREDICATE";
        case Condition::Kind::Near:
        case Condition::Kind::And:
        case Condition::Kind::Or:
        case Condition::Kind::Not:
        case Condition::Kind::While:
        case Condition::Kind::Route:
            return "TREE";
        case Condition::Kind::Entered: return "ENTERED";
        case Condition::Kind::Exited: return "EXITED";
        case Condition::Kind::Inside: return "INSIDE";
        case Condition::Kind::Passed: return "PASSED";
        case Condition::Kind::Remaining: return "REMAINING";
        case Condition::Kind::Always: return "ALWAYS";
        default: return nullptr;
    }
}

const char* trigger_mode_name(TimedTrigger::Mode mode) {
    switch (mode) {
        case TimedTrigger::Mode::Fraction: return "FRACTION";
        case TimedTrigger::Mode::SegmentSeconds: return "SEGMENT_SECONDS";
        case TimedTrigger::Mode::AutoSeconds: return "AUTO_SECONDS";
        case TimedTrigger::Mode::NominalTrajectorySeconds:
            return "NOMINAL_TRAJECTORY_SECONDS";
        case TimedTrigger::Mode::NominalTrajectoryFraction:
            return "NOMINAL_TRAJECTORY_FRACTION";
        case TimedTrigger::Mode::DriveProgress: return "DRIVE_PROGRESS";
        case TimedTrigger::Mode::PathProgress: return "PATH_PROGRESS";
        case TimedTrigger::Mode::SpatialProgress: return "SPATIAL_PROGRESS";
        case TimedTrigger::Mode::Condition: return "CONDITION";
    }
    return "FRACTION";
}

std::atomic<bool> g_on_real_robot{false};
// -1 asks the HAL; 0 and 1 stand in for its report
std::atomic<int> g_hal_report_for_test{-1};

bool hal_reports_real_robot() {
#if defined(TEMPO_WPILIB_YEAR)
    return ::tempo::wpilib::on_real_robot();
#elif defined(TEMPO_HAL_SIMULATION_RUNTIME) && !defined(_WIN32)
    // HAL_RuntimeType is an int32 enum whose simulation value is the
    // season's: 2 for 2026 (roboRIO, roboRIO 2, simulation), 1 for 2027
    // (SystemCore, simulation)
    using RuntimeType = std::int32_t (*)();
    void* symbol = dlsym(RTLD_DEFAULT, "HAL_GetRuntimeType");
    return symbol != nullptr
        && reinterpret_cast<RuntimeType>(symbol)() != TEMPO_HAL_SIMULATION_RUNTIME;
#else
    return false;
#endif
}
std::atomic<bool> g_planning_notices{true};
std::atomic<bool> g_replay_said{false};
std::atomic<bool> g_ignored_said{false};
std::atomic<bool> g_background_off_said{false};

void note_replay_planning() {
    if (g_planning_notices.load() && !g_replay_said.exchange(true)) {
        ::tempo::detail::console_err(detail::kReplayActiveLine);
    }
}

// print `line`, one of the decision's lines, once for each line.
void say_planning(const char* line) {
    if (line == nullptr) return;
    if (std::string_view(line) == detail::kReplayActiveLine) {
        note_replay_planning();
        return;
    }
    std::atomic<bool>& said = std::string_view(line) == detail::kBackgroundOffLine
        ? g_background_off_said : g_ignored_said;
    if (g_planning_notices.load() && !said.exchange(true)) {
        ::tempo::detail::console_err(line);
    }
}

// `config`'s stated background planning, or none where Tempo is not configured.
std::optional<bool> stated_background(const detail::RobotConfig* config) {
    return config != nullptr ? config->background_planning : std::nullopt;
}

} // namespace

namespace detail {

bool environment_replays() {
    // read once, as the first runtime is built: robot code never changes the
    // variable while it runs.
    static const bool replays = [] {
        const char* mode = std::getenv("TEMPO_PLANNING_MODE");
        return mode != nullptr && std::string_view(mode) == "replay";
    }();
    return replays;
}

void set_on_real_robot(bool real) { g_on_real_robot.store(real); }

bool on_real_robot() { return g_on_real_robot.load(); }

void note_real_robot_from_hal() {
    const int report = g_hal_report_for_test.load();
    if (report >= 0 ? report == 1 : hal_reports_real_robot()) {
        g_on_real_robot.store(true);
    }
}

void set_hal_report_for_test(std::optional<bool> real) {
    g_hal_report_for_test.store(real.has_value() ? (*real ? 1 : 0) : -1);
}

void set_planning_notices(bool on) { g_planning_notices.store(on); }

bool loop_waits_for_builds() {
    const std::optional<bool> stated =
        stated_background(Tempo::is_ready() ? &Tempo::config() : nullptr);
    if (stated) return !*stated;
    if (!environment_replays()) return false;
    note_real_robot_from_hal();
    return decide_planning(std::nullopt, true, on_real_robot()).loop_waits;
}

} // namespace detail

namespace detail {

nlohmann::json route_settings_block(const detail::RobotConfig& cfg) {
    using json = nlohmann::json;
    json config;
    config["robotRadiusM"] = cfg.robot_radius_m;
    config["obstacleMarginM"] = cfg.obstacle_margin_m;
    config["gains"] = {cfg.gains.translation.kp, cfg.gains.translation.ki,
                       cfg.gains.translation.kd, cfg.gains.rotation.kp,
                       cfg.gains.rotation.ki, cfg.gains.rotation.kd};
    config["replan"] = replan_json(cfg.replan);
    config["translationTolM"] = cfg.default_translation_tolerance_m;
    config["rotationTolRad"] = cfg.default_rotation_tolerance_rad;
    if (std::isfinite(cfg.max_angular_acceleration_rad_s2) && cfg.max_angular_acceleration_rad_s2 > 0.0) {
        config["maxAngularAccelerationRadS2"] = cfg.max_angular_acceleration_rad_s2;
    }
    config["followerLatencyS"] = cfg.follower_latency_s;
    if (cfg.follower_latency_estimated) {
        config["followerLatencyEstimated"] = true;
    }
    if (cfg.follower_latency_calibrated) {
        config["followerLatencyCalibrated"] = true;
    }
    const std::vector<detail::Point2d> footprint = detail::resolved_footprint_vertices(cfg);
    if (!footprint.empty()) {
        json vertices = json::array();
        for (const detail::Point2d& v : footprint) {
            vertices.push_back({v.x_m, v.y_m});
        }
        config["footprint"] = std::move(vertices);
        config["footprintPlainCircle"] =
            detail::is_plain_circular_footprint(footprint, cfg.robot_radius_m);
    }
    if (cfg.mecanum) {
        // without wheel offsets the core takes the turning radius from the footprint.
        json mecanum;
        mecanum["mecanumMargin"] = detail::require_mecanum_margin(cfg.mecanum->mecanum_margin);
        mecanum["strafeEfficiency"] =
            detail::require_strafe_efficiency(cfg.mecanum->strafe_efficiency);
        if (cfg.mecanum->wheel_offsets_m) {
            detail::require_wheel_offsets(*cfg.mecanum->wheel_offsets_m);
            mecanum["turnRadiusM"] = *cfg.mecanum->turn_radius_m();
        }
        config["mecanum"] = std::move(mecanum);
    }
    return config;
}

}  // namespace detail


std::pair<std::uint8_t, double> TempoAuto::planning() const {
    // replay where a simulation asked for it, robot where a test did, and
    // otherwise what the active config decides (detail::decide_planning), where
    // no mode leaves the core to read TEMPO_PLANNING_MODE.
    if (replay_planning_) {
        note_replay_planning();
        return {1, std::numeric_limits<double>::quiet_NaN()};
    }
    if (robot_plan_wait_s_) return {2, *robot_plan_wait_s_};
    return configured_planning();
}

std::pair<std::uint8_t, double> TempoAuto::configured_planning() {
    const detail::PlanningDecision decision = detail::decide_planning(
        Tempo::config().background_planning, detail::environment_replays(),
        detail::on_real_robot());
    say_planning(decision.message);
    if (decision.stamp == nullptr) return {0, std::numeric_limits<double>::quiet_NaN()};
    return {std::string_view(decision.stamp) == "replay" ? std::uint8_t{1} : std::uint8_t{2},
            std::numeric_limits<double>::quiet_NaN()};
}

std::pair<std::uint8_t, double> TempoAuto::connector_planning() const {
    if (replay_planning_) {
        note_replay_planning();
        return {1, std::numeric_limits<double>::quiet_NaN()};
    }
    if (robot_plan_wait_s_) return {2, *robot_plan_wait_s_};
    return {connector_planning_mode_, std::numeric_limits<double>::quiet_NaN()};
}

// Returns empty until Tempo::configure(...) supplies the pack and config.
// Configuration can be deferred until the first tick. Other invalid route
// inputs throw as building the route's runtime throws them.
std::optional<std::string> TempoAuto::serialize_route() const {
    using json = nlohmann::json;
    if (!Tempo::is_ready()) {
        return std::nullopt;
    }
    const detail::RobotConfig& cfg = Tempo::config();
    if (connector_route_) {
        const std::pair<std::uint8_t, double> planned = connector_planning();
        if (connector_config_->core_refusal) {
            detail::throw_route_problem(0, connector_config_->core_refusal->c_str());
        }
        return with_planning(detail::resolved_route_text(*connector_route_, *connector_config_,
                                                         Tempo::pack().handle()),
                             planned.first, planned.second);
    }
    if (std::isnan(cfg.max_angular_acceleration_rad_s2) || cfg.max_angular_acceleration_rad_s2 < 0.0) {
        throw std::invalid_argument("max_angular_acceleration_rad_s2 must not be negative or NaN");
    }
    const std::shared_ptr<const detail::ResolvedConfig> resolved = detail::resolved_config(cfg);
    if (resolved->route_refusal) throw std::invalid_argument(*resolved->route_refusal);
    std::string text;
    if (resolved->core_refusal) {
        // under a config the core refuses, the route as written, which the
        // core refuses for the same reason
        json route = json::parse(route_document(segments_));
        route.erase("preplanAhead");
        route.erase("language");
        route["schema"] = "tempo.sequencing-route/v1";
        json config = detail::route_settings_block(cfg);
        config["preplanAhead"] = preplan_ahead_;
        const std::array<double, 2> caps = resolved->handle
            ? detail::config_angular(*resolved) : std::array<double, 2>{0.0, 0.0};
        config["maxAngularVelocityRadS"] = caps[0];
        if (caps[1] > 0.0) config["outputAngularAccelerationRadS2"] = caps[1];
        route["config"] = std::move(config);
        text = route.dump();
    } else {
        const std::shared_ptr<const detail::AuthoredRoute> route = authored_route();
        require_crossings_in_pack(segments_);
        text = detail::resolved_route_text(*route, *resolved, Tempo::pack().handle());
    }
    const std::pair<std::uint8_t, double> planned = planning();
    return with_planning(text, planned.first, planned.second);
}

std::string TempoAuto::route_document(const std::vector<detail::SegmentSpec>& segments) const {
    using json = nlohmann::json;
    json out;
    out["schema"] = "tempo.authored-route/v1";
    out["route"] = "runtime";
    out["startPose"] = {start_pose_.x_m, start_pose_.y_m, start_pose_.heading_rad};
    if (start_bias_) out["startBias"] = {start_bias_->dx_m(), start_bias_->dy_m()};
    // a start read from the robot's pose: the core holds back the advice on
    // the first plan's corner, which reads it, until the route's first tick
    if (started_from_live_) out["startFromLive"] = true;
    out["originAlliance"] = origin_alliance_ == Alliance::Blue ? "BLUE"
        : origin_alliance_ == Alliance::Red ? "RED" : "NEUTRAL";

    // the core resolves each leg's Speed, the configured track width and the
    // terrain caps against the configuration it is built with
    out["preplanAhead"] = preplan_ahead_;
    out["language"] = "cpp";
    out["avoidZoneMask"] = std::to_string(avoid_zone_mask_);

    if (!custom_avoid_zones_.empty()) {
        // rectangles first, then circles, the wrapper's packing order,
        // so custom-obstacle ids line up.
        json rects = json::array();
        json circles = json::array();
        for (const AvoidRegion& zone : custom_avoid_zones_) {
            if (zone.kind == AvoidRegion::Kind::Rect) {
                rects.push_back({{"minX", zone.min_x}, {"minY", zone.min_y},
                                 {"maxX", zone.max_x}, {"maxY", zone.max_y}});
            } else {
                circles.push_back({{"centerX", zone.center_x},
                                   {"centerY", zone.center_y},
                                   {"radiusM", zone.radius_m}});
            }
        }
        if (!rects.empty()) out["customAvoidRects"] = std::move(rects);
        if (!circles.empty()) out["customAvoidCircles"] = std::move(circles);
    }

    json segs = json::array();
    detail::TreeChecks slots;
    for (std::size_t index = 0; index < segments.size(); ++index) {
        const detail::SegmentSpec& spec = segments[index];
        const std::optional<Speed> level = index < speed_levels_.size()
            ? speed_levels_[index] : std::nullopt;
        const Control& follow = spec.follow_mode;
        // standard control resolves against the configured drivetrain.
        // Replanner::build does. Both are already checked at freeze
        // (Composer::build), which is where a route that cannot run should say
        // so; reaching either throw here means a SegmentSpec that never passed
        // through a Composer.
        const Control::Base base = follow.resolved_base();
        const double track_m = follow.track_m();

        json seg;
        if (spec.target_supplier) {
            throw std::logic_error(
                "[Tempo] a target a supplier names is read as the route's command starts;"
                " this route was serialized before then, which is a Tempo bug");
        }
        seg["target"] = {spec.target.x_m, spec.target.y_m};
        if (level) {
            seg["constraints"] = {{"level", static_cast<int>(*level)}};
        } else {
        seg["constraints"] = {
            spec.constraints.max_velocity_mps,
            spec.constraints.max_acceleration_mps2,
            spec.constraints.max_centripetal_mps2,
            spec.constraints.start_velocity_mps,
            spec.constraints.end_velocity_mps,
            spec.constraints.max_steer_rate_radps};
        if (spec.constraints.max_angular_velocity_rad_s != 0.0 || spec.constraints.max_angular_acceleration_rad_s2 != 0.0) {
            seg["constraints"].push_back(spec.constraints.max_angular_velocity_rad_s);
            seg["constraints"].push_back(spec.constraints.max_angular_acceleration_rad_s2);
        }
        }
        json rotation;
        rotation["startHeadingRad"] = spec.rotation.start_heading_rad;
        rotation["faceTravel"] = spec.rotation.face_travel;
        if (spec.rotation.free_heading) rotation["freeHeading"] = true;
        json keyframes = json::array();
        for (const auto& k : spec.rotation.keyframes) {
            keyframes.push_back({k.at_fraction, k.angle_rad,
                k.max_turn_rate_rad_s ? json(*k.max_turn_rate_rad_s)
                                      : json(nullptr)});
        }
        rotation["keyframes"] = std::move(keyframes);
        seg["rotation"] = std::move(rotation);
        if (!spec.rotation.rotation_locks.empty()) {
            json locks = json::array();
            for (const auto& marker : spec.rotation.rotation_locks) {
                locks.push_back({{"at", marker.at_fraction},
                                 {"kind", marker.key ? "key" : "lock"}});
            }
            seg["rotationLocks"] = std::move(locks);
        }
        if (spec.bias) seg["bias"] = {spec.bias->dx_m(), spec.bias->dy_m()};
        if (spec.timeout_s) seg["timeoutS"] = *spec.timeout_s;
        if (spec.fail_case_timeout_s) {
            seg["failCaseTimeoutS"] = *spec.fail_case_timeout_s;
        }
        if (spec.fail_case_fallback != nullptr) {
            seg["failCaseLabel"] = "failCase";
        }
        if (spec.translation_tolerance_m) {
            seg["translationToleranceM"] = *spec.translation_tolerance_m;
        }
        if (spec.rotation_tolerance_rad) {
            seg["rotationToleranceRad"] = *spec.rotation_tolerance_rad;
        }
        auto placeholders = [](const char* prefix, std::size_t count) {
            json out_labels = json::array();
            for (std::size_t i = 0; i < count; ++i) {
                out_labels.push_back(std::string(prefix) + std::to_string(i));
            }
            return out_labels;
        };
        if (spec.arrive_with != nullptr) {
            json handoff = json::object();
            if (spec.arrive_with_fraction) handoff["atFraction"] = *spec.arrive_with_fraction;
            seg["arriveWith"] = std::move(handoff);
        }
        seg["runBefore"] = placeholders("b", spec.run_before.size());
        seg["runDuring"] = placeholders("d", spec.run_during.size());
        seg["runAfter"] = placeholders("a", spec.run_after.size());
        json triggers = json::array();
        for (std::size_t i = 0; i < spec.timed_triggers.size(); ++i) {
            const TimedTrigger& t = spec.timed_triggers[i];
            json tr;
            tr["label"] = "t" + std::to_string(i);
            tr["value"] = t.value;
            tr["mode"] = trigger_mode_name(t.mode);
            tr["declarationId"] = t.declaration_id;
            if (t.end_fraction) tr["endFraction"] = *t.end_fraction;
            if (t.condition) {
                // Composer::run admits only the leaves below, so a kind
                // with no name here means a SegmentSpec built by other means.
                const char* kind = condition_kind_name(t.condition->kind());
                if (kind == nullptr) {
                    throw std::invalid_argument(
                        "this Condition cannot fire a command mid-leg; use"
                        " Condition::progress/remaining/match_time/passed/entered/"
                        "exited/inside/when");
                }
                tr["conditionKind"] = kind;
                if (t.condition->is_tree()) {
                    tr["tree"] = condition_tree(*t.condition, slots);
                    tr["routeWide"] = t.condition->route_wide_tree();
                    tr["level"] = t.condition->is_while();
                    if (const Condition* held = t.condition->resume_check()) {
                        tr["resume"] = true;
                        tr["resumeSlot"] = slots.slot(*held);
                    }
                }
                if (t.condition->kind() == Condition::Kind::Entered
                        || t.condition->kind() == Condition::Kind::Exited
                        || t.condition->kind() == Condition::Kind::Inside
                        || t.condition->kind() == Condition::Kind::Passed) {
                    tr["conditionName"] = t.condition->event_name();
                }
            }
            triggers.push_back(std::move(tr));
        }
        seg["triggers"] = std::move(triggers);
        if (spec.junction_from_previous) {
            const Junction& j = *spec.junction_from_previous;
            json junction;
            if (j.kind == Junction::Kind::Smooth) {
                junction["type"] = "smooth";
                junction["fraction"] = j.velocity_fraction;
            } else if (j.kind == Junction::Kind::Wait) {
                junction["type"] = "wait";
                junction["durationS"] = j.wait_s;
            } else {
                junction["type"] = "stop";
            }
            seg["junction"] = std::move(junction);
        }
        if (!spec.keep_in.empty()) {
            json regions = json::array();
            for (const KeepIn& k : spec.keep_in) {
                if (k.kind == KeepIn::Kind::Rect) {
                    regions.push_back({{"type", "rect"},
                                       {"minX", k.min_x}, {"minY", k.min_y},
                                       {"maxX", k.max_x}, {"maxY", k.max_y}});
                } else {
                    regions.push_back({{"type", "circle"},
                                       {"centerX", k.center_x},
                                       {"centerY", k.center_y},
                                       {"radiusM", k.radius_m}});
                }
            }
            seg["keepIn"] = std::move(regions);
        }
        if (spec.follower_gains) {
            const FollowerGains& g = *spec.follower_gains;
            seg["gains"] = {g.translation.kp, g.translation.ki,
                            g.translation.kd, g.rotation.kp,
                            g.rotation.ki, g.rotation.kd};
        }
        if (spec.replan_settings) {
            // what the leg does not state follows the config this build runs under
            seg["replan"] = replan_json(spec.replan_config && Tempo::is_ready()
                ? spec.replan_config->resolve_against(Tempo::config().replan)
                : *spec.replan_settings);
        }
        if (!spec.extension.is_none()) {
            seg["extension"] = {spec.extension.front_m, spec.extension.back_m,
                                spec.extension.left_m, spec.extension.right_m};
        }
        if (!spec.crossings.empty()) {
            json crossings = json::array();
            for (const detail::SegmentSpec::Crossing& crossing : spec.crossings) {
                json cr;
                cr["id"] = crossing.id;
                cr["allowanceM"] = crossing.allowance_m;
                if (crossing.target) {
                    if (!std::isfinite(crossing.target->x_m)
                            || !std::isfinite(crossing.target->y_m)) {
                        throw std::invalid_argument("[Tempo] crossing target coordinates must be finite");
                    }
                    cr["target"] = {{"xM", crossing.target->x_m}, {"yM", crossing.target->y_m}};
                    if (crossing.heading_rad) {
                        if (!std::isfinite(*crossing.heading_rad)) {
                            throw std::invalid_argument("[Tempo] crossing heading must be finite");
                        }
                        cr["target"]["headingRad"] = *crossing.heading_rad;
                    }
                } else if (crossing.heading_rad) {
                    throw std::invalid_argument("[Tempo] crossing heading requires a target");
                }
                crossings.push_back(std::move(cr));
            }
            seg["crossings"] = std::move(crossings);
        }
        if (!spec.aims.empty()) {
            // fixed targets stay authored-frame (the core mirrors them on
            // flipped runs); supplier kinds carry only their kind, values
            // arrive per tick. Fixed poses fold to points.
            json aims = json::array();
            for (const detail::Aim& a : spec.aims) {
                json aj;
                switch (a.kind()) {
                    case detail::Aim::Kind::Heading:
                        aj["kind"] = "HEADING";
                        aj["angleRad"] = a.heading_rad();
                        break;
                    case detail::Aim::Kind::SuppliedHeading:
                        aj["kind"] = "SUPPLIED_HEADING";
                        break;
                    case detail::Aim::Kind::TowardPoint:
                        aj["kind"] = "TOWARD_POINT";
                        aj["x"] = a.point()->x_m;
                        aj["y"] = a.point()->y_m;
                        break;
                    case detail::Aim::Kind::TowardPose:
                        aj["kind"] = "TOWARD_POINT";
                        aj["x"] = a.pose()->x_m;
                        aj["y"] = a.pose()->y_m;
                        break;
                    case detail::Aim::Kind::TowardSupplier:
                        aj["kind"] = "TOWARD_SUPPLIER";
                        break;
                }
                if (a.at_fraction()) aj["atFraction"] = *a.at_fraction();
                if (a.until_fraction()) aj["untilFraction"] = *a.until_fraction();
                if (a.condition()) {
                    const char* kind = condition_kind_name(a.condition()->kind());
                    if (kind == nullptr) {
                        throw std::invalid_argument(
                            "this Condition cannot gate an aim; use"
                            " Condition::passed/entered/exited/inside/when");
                    }
                    aj["conditionKind"] = kind;
                    if (a.condition()->is_tree()) aj["tree"] = condition_tree(*a.condition(), slots);
                    if (a.condition()->kind() == Condition::Kind::Entered
                            || a.condition()->kind() == Condition::Kind::Exited
                            || a.condition()->kind() == Condition::Kind::Inside
                            || a.condition()->kind() == Condition::Kind::Passed) {
                        aj["conditionName"] = a.condition()->event_name();
                    }
                }
                if (a.turn_rate_rad_s()) aj["turnRateRadS"] = *a.turn_rate_rad_s();
                aims.push_back(std::move(aj));
            }
            seg["aims"] = std::move(aims);
        }
        if (follow.has_hook()) {
            // hook pacing may differ from the planned trajectory: the core
            // skips clock completion and never merges hook-paced legs. The
            // hook itself runs wrapper-side on the core's suggestion.
            seg["hookPaced"] = true;
        }
        seg["hasUntil"] = !spec.until.empty();
        seg["followBase"] = base_name(base);
        seg["followScalar"] = follow.scalar();
        // an authored leg with no width of its own takes the configured one
        if (base == Control::Base::Differential && track_m > 0.0) {
            seg["followTrackM"] = track_m;
        }
        seg["curveStyle"] =
            spec.curve_style == CurveStyle::Straight ? "STRAIGHT" : "SMOOTH";
        segs.push_back(std::move(seg));
    }
    out["segments"] = std::move(segs);
    return out.dump();
}

} // namespace tempo
