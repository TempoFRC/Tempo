#pragma once

#include <chrono>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "tempo/TempoAuto.h"
#include "tempo/TempoLogging.h"

namespace tempo::detail {

/// what one run of a route command hands its logging consumers. The consumers
/// are read from the installed wiring as the run starts, and the core is asked
/// for the items that have one; a run with no consumer has no `RouteLog`, so
/// its loop does no logging work.
///
/// Each loop, after the route's tick: the robot pose and commanded speeds, then
/// the core's per-tick values (planned pose, target, error, planned speeds),
/// its events in the order they happened, the path when the plan key moves,
/// the zones when the leg changes, the state when it changes, and the loop's
/// timing last. Mirrors Java `com.tempo.wpi.RouteLog`.
class RouteLog final {
public:
    /// the planned path's sample count, the polyline dashboards draw.
    static constexpr int kPathSamples = 250;
    /// the slots of the core's logging frame and of one event
    /// (`tempo_auto_log_v1`).
    static constexpr uint32_t kFrameLen = 21;
    static constexpr uint32_t kEventLen = 8;

    /// the log of a run of `route`, step `step` of the auto named `auto_name`,
    /// or null when nothing consumes: the core is asked for the items the
    /// installed wiring has a consumer for, and for none otherwise.
    static std::unique_ptr<RouteLog> begin(TempoAuto& route, std::string auto_name, int step);

    /// whether loop timing is logged, so the route measures its loop.
    bool times_loops() const { return static_cast<bool>(wiring_->consumers.timing); }
    /// whether the commands the route starts are logged.
    bool has_commands() const { return static_cast<bool>(wiring_->consumers.commands); }

    /// one loop of the route, at `now_s` on its clock: `pose` as the pose
    /// getter answered it, `commanded` as the drivetrain was given it, and
    /// `route_tick_s` the loop's own cost so far.
    void tick(TempoAuto& route, const detail::Pose2d& pose, const detail::RobotSpeeds& commanded, double now_s,
              double route_tick_s);
    /// the run was interrupted before its route finished: the state moves to
    /// `phase` on the leg the route was driving, cancelled for a cancel and
    /// done for a Setlist run's end_when or give_up_after. A route that
    /// finishes reaches the done phase on its own ticks.
    void ended(const TempoAuto& route, TempoAuto::Phase phase);
    /// the route started command `name` on leg `leg`.
    void command(const std::string& name, int leg) const;

    /// a Setlist route, step `step` of its auto, drives from `from` to its
    /// start `to` first.
    static void connect(int step, const detail::Pose2d& from, const detail::Pose2d& to);
    /// how the pre-planning of the auto named `auto_name`, warmed now, stands;
    /// a change from what was last reported goes to the pre_plan consumer.
    static void pre_plan(const std::string& auto_name, int plans_landed, int plans_asked,
                         bool ready);
    /// forget the pre-planning last reported: a test seam.
    static void reset_for_testing();
    /// a log of the installed consumers with no runtime behind it: a test seam.
    static std::unique_ptr<RouteLog> for_testing();

    /// the core has dropped `count` events this run: say so on the console
    /// each time the count grows, since a consumer never sees what was dropped.
    void note_dropped(long long count);
    /// the events the core has dropped this run, as last read.
    long long dropped() const { return dropped_; }

private:
    RouteLog(std::shared_ptr<const LogWiring> wiring, std::string auto_name, int step);
    /// one event at `at` in the events buffer; returns where the next one's
    /// text starts.
    std::size_t dispatch(std::size_t at, std::size_t text_at) const;
    /// the zones the current leg plans around, or empty with no runtime.
    static std::optional<std::vector<TempoZone>> zones_in_use(const TempoAuto& route);

    std::shared_ptr<const LogWiring> wiring_;
    bool reads_core_ = false;
    std::string auto_name_;
    int step_ = 0;
    double frame_[kFrameLen] = {};
    // events the core dropped this run, as last read from frame slot 20.
    long long dropped_ = 0;
    std::optional<std::chrono::steady_clock::time_point> dropped_said_;
    std::vector<double> events_;
    std::vector<uint8_t> text_;
    uint64_t path_key_ = ~uint64_t{0};
    int zones_leg_ = -1;
    int state_leg_ = -1;
    std::optional<TempoAuto::Phase> state_phase_;
    std::vector<detail::Pose2d> path_poses_;
    std::vector<double> path_raw_;
};

}  // namespace tempo::detail
