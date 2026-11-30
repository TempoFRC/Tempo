#include "RouteLog.h"
#include "ConsoleLines.h"
#include "tempo/detail/Console.h"

#include <cmath>
#include <cstdio>
#include <limits>
#include <mutex>
#include <utility>

#include "ComposerAccess.h"

namespace tempo::detail {
namespace {

constexpr uint32_t kFrameLen = RouteLog::kFrameLen;
constexpr uint32_t kEventLen = RouteLog::kEventLen;
// events one read takes; a loop's events beyond these are read again in the same loop.
constexpr uint32_t kEventCap = 16;
constexpr uint32_t kTextCap = 4096;

// the core reads these items; the rest are the binding's own.
constexpr uint32_t bit(TempoLogging::Item item) { return 1u << static_cast<int>(item); }
constexpr uint32_t kCoreFrameItems =
    bit(TempoLogging::Item::PlannedPose) | bit(TempoLogging::Item::Target) |
    bit(TempoLogging::Item::Error) | bit(TempoLogging::Item::PlannedSpeeds) |
    bit(TempoLogging::Item::Timing);
constexpr uint32_t kCoreEventItems =
    bit(TempoLogging::Item::Replans) | bit(TempoLogging::Item::GiveUps) |
    bit(TempoLogging::Item::RotationEvents) | bit(TempoLogging::Item::Arrivals) |
    bit(TempoLogging::Item::Warnings);

// the pre-planning last handed to the pre_plan consumer, so it hears each change once.
std::mutex g_pre_plan_lock;
std::optional<TempoPrePlan> g_pre_plan_last;

}  // namespace

RouteLog::RouteLog(std::shared_ptr<const LogWiring> wiring, std::string auto_name, int step)
    : wiring_(std::move(wiring)), auto_name_(std::move(auto_name)), step_(step) {
    const uint32_t mask = wiring_->mask;
    reads_core_ = (mask & (kCoreFrameItems | kCoreEventItems)) != 0;
    if (mask & kCoreEventItems) events_.assign(kEventCap * kEventLen, 0.0);
    if (mask & bit(TempoLogging::Item::Warnings)) text_.assign(kTextCap, 0);
    if (wiring_->consumers.path) {
        path_poses_.reserve(kPathSamples);
        path_raw_.reserve(3 * kPathSamples);
    }
}

std::unique_ptr<RouteLog> RouteLog::begin(TempoAuto& route, std::string auto_name, int step) {
    std::shared_ptr<const LogWiring> wiring = active_log_wiring();
    if (wiring->mask == 0) return nullptr;
    ComposerAccess::set_log_mask(route, wiring->mask);
    return std::unique_ptr<RouteLog>(new RouteLog(std::move(wiring), std::move(auto_name), step));
}

void RouteLog::tick(TempoAuto& route, const detail::Pose2d& pose, const detail::RobotSpeeds& commanded,
                    double now_s, double route_tick_s) {
    const LogConsumers& c = wiring_->consumers;
    if (c.pose) c.pose(pose);
    if (c.speeds) c.speeds(commanded);
    for (double& slot : frame_) slot = 0.0;
    auto read = [&] {
        return ComposerAccess::read_log(route, now_s, frame_, kFrameLen, events_.data(),
                                        static_cast<uint32_t>(events_.size() / kEventLen),
                                        text_.data(), static_cast<uint32_t>(text_.size()));
    };
    int written = reads_core_ ? read() : 0;
    if (c.planned_pose && frame_[1] == 1.0) c.planned_pose(detail::Pose2d{frame_[2], frame_[3], frame_[4]});
    if (c.target && frame_[5] == 1.0) {
        c.target(detail::Pose2d{frame_[6], frame_[7], std::isnan(frame_[8]) ? 0.0 : frame_[8]});
    }
    if (c.error && frame_[9] == 1.0) c.error(Transform2d{frame_[10], frame_[11], frame_[12]});
    if (c.planned_speeds && frame_[13] == 1.0) {
        c.planned_speeds(detail::RobotSpeeds{frame_[14], frame_[15], frame_[16]});
    }
    const double core_tick_s = frame_[17];
    const double plans_queued = frame_[18];
    const double held_s = frame_[19];
    note_dropped(static_cast<long long>(frame_[20]));
    while (written > 0) {
        std::size_t text_at = 0;
        for (int i = 0; i < written; ++i) text_at = dispatch(i * kEventLen, text_at);
        // the core keeps what one read had no room for; it is read again on this loop.
        written = frame_[0] > 0 ? read() : 0;
    }
    if (c.path) {
        const uint64_t key = ComposerAccess::plan_key(route);
        if (key != path_key_) {
            path_key_ = key;
            ComposerAccess::planned_poses_into(route, kPathSamples, path_poses_, path_raw_);
            c.path(path_poses_);
        }
    }
    const int leg = route.current_segment();
    if (c.zones && leg != zones_leg_) {
        if (auto zones = zones_in_use(route)) {
            zones_leg_ = leg;
            c.zones(*zones);
        }
    }
    const TempoAuto::Phase phase = route.phase();
    if (c.state && (leg != state_leg_ || phase != state_phase_)) {
        state_leg_ = leg;
        state_phase_ = phase;
        c.state(TempoState{auto_name_, step_, leg, phase});
    }
    if (c.timing) {
        c.timing(TempoTiming{core_tick_s, route_tick_s, static_cast<int>(plans_queued), held_s,
                             dropped_});
    }
}

void RouteLog::ended(const TempoAuto& route, TempoAuto::Phase phase) {
    const LogConsumers& c = wiring_->consumers;
    if (!c.state) return;
    const int leg = route.current_segment();
    if (leg == state_leg_ && state_phase_ == phase) return;
    state_leg_ = leg;
    state_phase_ = phase;
    c.state(TempoState{auto_name_, step_, leg, phase});
}

void RouteLog::note_dropped(long long count) {
    if (count > dropped_) {
        dropped_ = count;
        // said the first time, then at most every few seconds: the count can
        // grow every loop
        const auto now = std::chrono::steady_clock::now();
        if (dropped_said_ && now - *dropped_said_ < std::chrono::seconds(5)) return;
        dropped_said_ = now;
        ::tempo::detail::console_errf("[Tempo] logging dropped %lld events so far this run: more arrived in one "
                     "loop than the core's queue of 64 holds",
                     count);
    }
}

std::unique_ptr<RouteLog> RouteLog::for_testing() {
    return std::unique_ptr<RouteLog>(new RouteLog(active_log_wiring(), "Test", 0));
}

std::size_t RouteLog::dispatch(std::size_t at, std::size_t text_at) const {
    const LogConsumers& c = wiring_->consumers;
    const double* e = events_.data() + at;
    const int kind = static_cast<int>(e[0]);
    const int leg = std::isnan(e[1]) ? -1 : static_cast<int>(e[1]);
    switch (kind) {
        case 1:
            if (c.replans) {
                c.replans(TempoReplan{leg, static_cast<TempoReplan::Reason>(static_cast<int>(e[2])),
                                      e[3] == 1.0, e[4]});
            }
            break;
        case 2:
            if (c.give_ups) {
                std::optional<detail::Pose2d> where;
                if (!std::isnan(e[3])) where = detail::Pose2d{e[3], e[4], e[5]};
                TempoGiveUp give_up;
                give_up.leg = leg;
                give_up.cause = static_cast<TempoGiveUp::Cause>(static_cast<int>(e[2]));
                GeometryAccess::pose(give_up) = where;
                c.give_ups(give_up);
            }
            break;
        case 3:
            if (c.arrivals) c.arrivals(TempoArrival{leg, e[2] == 1.0, e[3], e[4]});
            break;
        case 4:
            if (c.rotation_events) {
                std::optional<double> heading;
                if (!std::isnan(e[3])) heading = e[3];
                c.rotation_events(TempoRotationEvent{leg, TempoRotationEvent::Kind::Aim,
                                                     static_cast<int>(e[2]), heading});
            }
            break;
        case 5: {
            const auto length = static_cast<std::size_t>(e[7]);
            if (c.warnings) {
                c.warnings(TempoWarning{
                    static_cast<TempoWarning::Code>(static_cast<int>(e[2])),
                    std::string(reinterpret_cast<const char*>(text_.data()) + text_at, length)});
            }
            return text_at + length;
        }
        default:
            break;
    }
    return text_at;
}

std::optional<std::vector<TempoZone>> RouteLog::zones_in_use(const TempoAuto& route) {
    uint32_t sizes[2] = {0, 0};
    if (ComposerAccess::log_zones(route, nullptr, 0, nullptr, 0, sizes) < 0) return std::nullopt;
    std::vector<double> points(sizes[0]);
    std::vector<uint8_t> names(sizes[1]);
    const int count = ComposerAccess::log_zones(route, points.data(), sizes[0], names.data(),
                                                sizes[1], sizes);
    if (count < 0) return std::nullopt;
    std::vector<TempoZone> zones;
    zones.reserve(static_cast<std::size_t>(count));
    std::size_t at = 0;
    std::size_t name_at = 0;
    for (int i = 0; i < count; ++i) {
        TempoZone zone;
        zone.kind = static_cast<TempoZone::Kind>(static_cast<int>(points[at]));
        const auto corners = static_cast<std::size_t>(points[at + 1]);
        at += 2;
        auto& outline = GeometryAccess::outline(zone);
        outline.reserve(corners);
        for (std::size_t k = 0; k < corners; ++k, at += 2) {
            outline.emplace_back(points[at], points[at + 1]);
        }
        std::size_t end = name_at;
        while (end < names.size() && names[end] != '\n') ++end;
        zone.name.assign(reinterpret_cast<const char*>(names.data()) + name_at, end - name_at);
        name_at = end + 1;
        zones.push_back(std::move(zone));
    }
    return zones;
}

void RouteLog::command(const std::string& name, int leg) const {
    if (wiring_->consumers.commands) wiring_->consumers.commands(TempoCommandEvent{name, leg});
}

void RouteLog::connect(int step, const detail::Pose2d& from, const detail::Pose2d& to) {
    std::shared_ptr<const LogWiring> wiring = active_log_wiring();
    if (!wiring->consumers.connects) return;
    TempoConnect event;
    event.step = step;
    GeometryAccess::from(event) = from;
    GeometryAccess::to(event) = to;
    wiring->consumers.connects(event);
}

void RouteLog::pre_plan(const std::string& auto_name, int plans_landed, int plans_asked,
                        bool ready) {
    std::shared_ptr<const LogWiring> wiring = active_log_wiring();
    if (!wiring->consumers.pre_plan) return;
    TempoPrePlan now{auto_name, ready, plans_landed, plans_asked};
    {
        std::lock_guard<std::mutex> hold(g_pre_plan_lock);
        if (g_pre_plan_last == now) return;
        g_pre_plan_last = now;
    }
    wiring->consumers.pre_plan(now);
}

void RouteLog::reset_for_testing() {
    std::lock_guard<std::mutex> hold(g_pre_plan_lock);
    g_pre_plan_last.reset();
}

}  // namespace tempo::detail
