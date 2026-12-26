#include "tempo/TempoLogging.h"

#include "internal/Authoring.h"
#include "internal/ConsoleSettings.h"
#include "tempo/detail/Console.h"

#include <limits>
#include <mutex>
#include <stdexcept>
#include <utility>

namespace tempo {
namespace {

// this lock and the wiring below are never destroyed, like the WPILib adapter's
// `g_active`. A calibration publishes its report from a worker thread that can
// still be running as the program exits, after static destruction would have
// freed them.
std::mutex& installed_lock() {
    static std::mutex& lock = *new std::mutex();
    return lock;
}

std::shared_ptr<const detail::LogWiring>& installed() {
    static std::shared_ptr<const detail::LogWiring>& wiring =
        *new std::shared_ptr<const detail::LogWiring>(
            std::make_shared<const detail::LogWiring>());
    return wiring;
}

/// `existing`, then `added`, as one consumer.
template <typename T>
void add(std::function<void(const T&)>& existing, std::function<void(const T&)> added) {
    if (!added) throw std::invalid_argument("[Tempo] a logging consumer must not be empty");
    if (!existing) {
        existing = std::move(added);
        return;
    }
    existing = [first = std::move(existing), second = std::move(added)](const T& value) {
        first(value);
        second(value);
    };
}

/// the sink's consumer ahead of `existing`, as one consumer.
template <typename T>
void put_first(std::function<void(const T&)>& existing, std::function<void(const T&)> sink) {
    if (!existing) {
        existing = std::move(sink);
        return;
    }
    existing = [first = std::move(sink), second = std::move(existing)](const T& value) {
        first(value);
        second(value);
    };
}

using Item = TempoLogging::Item;

/// the consumers `everything` writes to `sink` through, each item to its
/// documented keys under the prefix. Every key is made here, once.
void wire_sink(const std::string& prefix, const std::shared_ptr<TempoLogSink>& sink,
               const std::vector<bool>& items, detail::LogConsumers& c) {
    const std::string p = prefix + "/";
    auto on = [&items](Item item) { return items[static_cast<int>(item)]; };
    auto speeds = [&sink](const std::string& at) {
        return [sink, vx = at + "Vx", vy = at + "Vy", omega = at + "Omega"](
                   const detail::RobotSpeeds& s) {
            sink->number(vx, s.vx_mps);
            sink->number(vy, s.vy_mps);
            sink->number(omega, s.omega_rad_ps);
        };
    };
    if (on(Item::Pose)) {
        put_first<detail::Pose2d>(c.pose, [sink, key = p + "Pose"](const detail::Pose2d& v) { detail::GeometryAccess::pose(*sink, key, v); });
    }
    if (on(Item::PlannedPose)) {
        put_first<detail::Pose2d>(c.planned_pose,
                          [sink, key = p + "PlannedPose"](const detail::Pose2d& v) { detail::GeometryAccess::pose(*sink, key, v); });
    }
    if (on(Item::Path)) {
        put_first<std::vector<detail::Pose2d>>(c.path, [sink, key = p + "Path"](
                                                   const std::vector<detail::Pose2d>& v) {
            detail::GeometryAccess::poses(*sink, key, v);
        });
    }
    if (on(Item::Target)) {
        put_first<detail::Pose2d>(c.target,
                          [sink, key = p + "Target"](const detail::Pose2d& v) { detail::GeometryAccess::pose(*sink, key, v); });
    }
    if (on(Item::Error)) {
        put_first<Transform2d>(c.error, [sink, x = p + "Error/X", y = p + "Error/Y",
                                         rotation = p + "Error/Rotation"](const Transform2d& e) {
            sink->number(x, e.x_m);
            sink->number(y, e.y_m);
            sink->number(rotation, e.rotation_rad);
        });
    }
    if (on(Item::Speeds)) put_first<detail::RobotSpeeds>(c.speeds, speeds(p + "Speeds/"));
    if (on(Item::PlannedSpeeds)) {
        put_first<detail::RobotSpeeds>(c.planned_speeds, speeds(p + "PlannedSpeeds/"));
    }
    if (on(Item::Replans)) {
        put_first<TempoReplan>(c.replans, [sink, seen = 0, count = p + "Replans/Count",
                                           leg = p + "Replans/Leg", reason = p + "Replans/Reason",
                                           installed = p + "Replans/Installed",
                                           error = p + "Replans/TrackingError"](
                                              const TempoReplan& r) mutable {
            sink->number(count, ++seen);
            sink->number(leg, r.leg);
            sink->text(reason, std::string(to_string(r.reason)));
            sink->flag(installed, r.installed);
            sink->number(error, r.tracking_error_m);
        });
    }
    if (on(Item::Connects)) {
        put_first<TempoConnect>(c.connects, [sink, seen = 0, count = p + "Connects/Count",
                                             step = p + "Connects/Step",
                                             from = p + "Connects/From",
                                             to = p + "Connects/To"](
                                                const TempoConnect& v) mutable {
            sink->number(count, ++seen);
            sink->number(step, v.step);
            detail::GeometryAccess::pose(*sink, from, detail::GeometryAccess::from(v));
            detail::GeometryAccess::pose(*sink, to, detail::GeometryAccess::to(v));
        });
    }
    if (on(Item::GiveUps)) {
        put_first<TempoGiveUp>(c.give_ups, [sink, seen = 0, count = p + "GiveUps/Count",
                                            leg = p + "GiveUps/Leg", cause = p + "GiveUps/Cause",
                                            pose = p + "GiveUps/Pose"](
                                               const TempoGiveUp& g) mutable {
            sink->number(count, ++seen);
            sink->number(leg, g.leg);
            sink->text(cause, std::string(to_string(g.cause)));
            if (detail::GeometryAccess::pose(g)) detail::GeometryAccess::pose(*sink, pose, *detail::GeometryAccess::pose(g));
        });
    }
    if (on(Item::Commands)) {
        put_first<TempoCommandEvent>(c.commands, [sink, seen = 0,
                                                  count = p + "Commands/Count",
                                                  name = p + "Commands/Name",
                                                  leg = p + "Commands/Leg"](
                                                     const TempoCommandEvent& e) mutable {
            sink->number(count, ++seen);
            sink->text(name, e.name);
            sink->number(leg, e.leg);
        });
    }
    if (on(Item::RotationEvents)) {
        put_first<TempoRotationEvent>(
            c.rotation_events,
            [sink, seen = 0, count = p + "RotationEvents/Count",
             kind = p + "RotationEvents/Kind", leg = p + "RotationEvents/Leg",
             index = p + "RotationEvents/Index",
             heading = p + "RotationEvents/Heading"](const TempoRotationEvent& e) mutable {
                sink->number(count, ++seen);
                sink->text(kind, std::string(to_string(e.kind)));
                sink->number(leg, e.leg);
                sink->number(index, e.index);
                sink->number(heading, e.heading_rad.value_or(std::numeric_limits<double>::quiet_NaN()));
            });
    }
    if (on(Item::Arrivals)) {
        put_first<TempoArrival>(c.arrivals, [sink, seen = 0, count = p + "Arrivals/Count",
                                             leg = p + "Arrivals/Leg",
                                             reached = p + "Arrivals/Reached",
                                             translation = p + "Arrivals/TranslationError",
                                             rotation = p + "Arrivals/RotationError"](
                                                const TempoArrival& a) mutable {
            sink->number(count, ++seen);
            sink->number(leg, a.leg);
            sink->flag(reached, a.reached);
            sink->number(translation, a.translation_error_m);
            sink->number(rotation, a.rotation_error_rad);
        });
    }
    if (on(Item::Warnings)) {
        put_first<TempoWarning>(c.warnings, [sink, seen = 0, count = p + "Warnings/Count",
                                             code = p + "Warnings/Code",
                                             message = p + "Warnings/Message"](
                                                const TempoWarning& w) mutable {
            sink->number(count, ++seen);
            sink->text(code, std::string(to_string(w.code)));
            sink->text(message, w.message);
        });
    }
    if (on(Item::State)) {
        put_first<TempoState>(c.state, [sink, auto_name = p + "State/Auto",
                                        step = p + "State/Step",
                                        waypoint = p + "State/Waypoint",
                                        phase = p + "State/Phase"](const TempoState& s) {
            sink->text(auto_name, s.auto_name);
            sink->number(step, s.step);
            sink->number(waypoint, s.waypoint);
            sink->text(phase, std::string(to_string(s.phase)));
        });
    }
    if (on(Item::Zones)) {
        put_first<std::vector<TempoZone>>(
            c.zones, [sink, at = p + "Zones/", count = p + "Zones/Count",
                      names = p + "Zones/Names", keys = std::vector<std::string>{},
                      written = std::size_t{0}](const std::vector<TempoZone>& zones) mutable {
                std::string joined;
                for (std::size_t i = 0; i < zones.size(); ++i) {
                    if (i > 0) joined += ',';
                    joined += to_string(zones[i].kind);
                    joined += ':';
                    joined += zones[i].name;
                    while (keys.size() <= i) keys.push_back(at + std::to_string(keys.size()));
                    // closed: the first corner again at the end, so a line draws it whole
                    std::vector<detail::Pose2d> outline;
                    outline.reserve(detail::GeometryAccess::outline(zones[i]).size() + 1);
                    for (const detail::Point2d& corner : detail::GeometryAccess::outline(zones[i])) {
                        outline.emplace_back(corner.x_m, corner.y_m, 0.0);
                    }
                    if (!outline.empty()) outline.push_back(outline.front());
                    detail::GeometryAccess::poses(*sink, keys[i], outline);
                }
                // the outlines of zones the last leg had and this one does not are emptied.
                for (std::size_t i = zones.size(); i < written; ++i) detail::GeometryAccess::poses(*sink, keys[i], std::vector<detail::Pose2d>{});
                written = zones.size();
                sink->number(count, static_cast<double>(zones.size()));
                sink->text(names, joined);
            });
    }
    if (on(Item::Timing)) {
        put_first<TempoTiming>(c.timing, [sink, core = p + "Timing/CoreTick",
                                          route = p + "Timing/RouteTick",
                                          queued = p + "Timing/PlansQueued",
                                          held = p + "Timing/HeldForPlan",
                                          dropped = p + "Timing/DroppedEvents"](
                                             const TempoTiming& t) {
            sink->number(core, t.core_tick_s);
            sink->number(route, t.route_tick_s);
            sink->number(queued, t.plans_queued);
            sink->number(held, t.held_for_plan_s);
            sink->number(dropped, static_cast<double>(t.dropped_events));
        });
    }
    if (on(Item::PrePlan)) {
        put_first<TempoPrePlan>(c.pre_plan, [sink, auto_name = p + "PrePlan/Auto",
                                             ready = p + "PrePlan/Ready",
                                             plans_ready = p + "PrePlan/PlansReady",
                                             plans_total = p + "PrePlan/PlansTotal"](
                                                const TempoPrePlan& v) {
            sink->text(auto_name, v.auto_name);
            sink->flag(ready, v.ready);
            sink->number(plans_ready, v.plans_ready);
            sink->number(plans_total, v.plans_total);
        });
    }
    if (on(Item::Calibration)) {
        put_first<TempoCalibrationResult>(
            c.calibration,
            [sink, routine = p + "Calibration/Routine", velocity = p + "Calibration/MaxVelocity",
             acceleration = p + "Calibration/MaxAcceleration",
             deceleration = p + "Calibration/MaxDeceleration",
             angular_velocity = p + "Calibration/MaxAngularVelocity",
             angular_acceleration = p + "Calibration/MaxAngularAcceleration",
             lag = p + "Calibration/Lag",
             steering_lag = p + "Calibration/SteeringLag",
             wheel_radius = p + "Calibration/WheelRadius"](const TempoCalibrationResult& r) {
                sink->text(routine, r.routine);
                sink->number(velocity, r.max_velocity_mps);
                sink->number(acceleration, r.max_acceleration_mps2);
                sink->number(deceleration, r.max_deceleration_mps2);
                sink->number(angular_velocity, r.max_angular_velocity_rad_s);
                sink->number(angular_acceleration, r.max_angular_acceleration_rad_s2);
                sink->number(lag, r.lag_s);
                sink->number(steering_lag, r.steering_lag_s);
                sink->number(wheel_radius, r.wheel_radius_m);
            });
    }
}

uint32_t mask_of(const detail::LogConsumers& c) {
    const bool present[TempoLogging::kItems] = {
        bool(c.pose),     bool(c.planned_pose), bool(c.path),     bool(c.target),
        bool(c.error),    bool(c.speeds),       bool(c.planned_speeds), bool(c.replans),
        bool(c.connects), bool(c.give_ups),     bool(c.commands), bool(c.rotation_events),
        bool(c.arrivals), bool(c.warnings),     bool(c.state),    bool(c.zones),
        bool(c.timing),   bool(c.pre_plan),     bool(c.calibration),
    };
    uint32_t mask = 0;
    for (int i = 0; i < TempoLogging::kItems; ++i) {
        if (present[i]) mask |= 1u << i;
    }
    return mask;
}

void install(std::shared_ptr<const detail::LogWiring> wiring) {
    std::lock_guard<std::mutex> hold(installed_lock());
    installed() = std::move(wiring);
}

}  // namespace

std::string_view to_string(TempoReplan::Reason reason) {
    switch (reason) {
        case TempoReplan::Reason::OffPath: return "offPath";
        case TempoReplan::Reason::BehindSchedule: return "behindSchedule";
        case TempoReplan::Reason::Relocalized: return "relocalized";
        case TempoReplan::Reason::FullRoute: return "fullRoute";
        case TempoReplan::Reason::Crossing: return "crossing";
    }
    return "";
}

std::string_view to_string(TempoGiveUp::Cause cause) {
    switch (cause) {
        case TempoGiveUp::Cause::Timeout: return "timeout";
        case TempoGiveUp::Cause::NoRoute: return "noRoute";
        case TempoGiveUp::Cause::PlanStuck: return "planStuck";
        case TempoGiveUp::Cause::Stalled: return "stalled";
        case TempoGiveUp::Cause::Crossing: return "crossing";
    }
    return "";
}

std::string_view to_string(TempoRotationEvent::Kind kind) {
    switch (kind) {
        case TempoRotationEvent::Kind::Aim: return "aim";
    }
    return "";
}

std::string_view to_string(TempoWarning::Code code) {
    switch (code) {
        case TempoWarning::Code::NarrowTurn: return "narrowTurn";
        case TempoWarning::Code::PlanWait: return "planWait";
        case TempoWarning::Code::LegGaveUp: return "legGaveUp";
        case TempoWarning::Code::WorkerFault: return "workerFault";
        case TempoWarning::Code::Junctions: return "junctions";
        case TempoWarning::Code::Coast: return "coast";
        case TempoWarning::Code::Arrival: return "arrival";
        case TempoWarning::Code::SpeedDeficit: return "speedDeficit";
        case TempoWarning::Code::CrossingFailed: return "crossingFailed";
        case TempoWarning::Code::PoseReset: return "poseReset";
        case TempoWarning::Code::Bias: return "bias";
        case TempoWarning::Code::Rejoin: return "rejoin";
    }
    return "";
}

std::string_view to_string(TempoZone::Kind kind) {
    switch (kind) {
        case TempoZone::Kind::Obstacle: return "obstacle";
        case TempoZone::Kind::Avoid: return "avoid";
        case TempoZone::Kind::Custom: return "custom";
        case TempoZone::Kind::KeepIn: return "keepIn";
        case TempoZone::Kind::Terrain: return "terrain";
    }
    return "";
}

std::string_view to_string(TempoAuto::Phase phase) {
    switch (phase) {
        case TempoAuto::Phase::NotStarted: return "notStarted";
        case TempoAuto::Phase::PreBlocking: return "preBlocking";
        case TempoAuto::Phase::Driving: return "driving";
        case TempoAuto::Phase::PostBlocking: return "postBlocking";
        case TempoAuto::Phase::Waiting: return "waiting";
        case TempoAuto::Phase::Done: return "done";
        case TempoAuto::Phase::Cancelled: return "cancelled";
        case TempoAuto::Phase::HandedOff: return "handedOff";
    }
    return "";
}

using Builder = TempoLogging::Builder;

Builder& Builder::pose(std::function<void(const detail::Pose2d&)> f) { add(consumers_.pose, std::move(f)); return *this; }
Builder& Builder::planned_pose(std::function<void(const detail::Pose2d&)> f) { add(consumers_.planned_pose, std::move(f)); return *this; }
Builder& Builder::path(std::function<void(const std::vector<detail::Pose2d>&)> f) { add(consumers_.path, std::move(f)); return *this; }
Builder& Builder::target(std::function<void(const detail::Pose2d&)> f) { add(consumers_.target, std::move(f)); return *this; }
Builder& Builder::error(std::function<void(const Transform2d&)> f) { add(consumers_.error, std::move(f)); return *this; }
Builder& Builder::speeds(std::function<void(const detail::RobotSpeeds&)> f) { add(consumers_.speeds, std::move(f)); return *this; }
Builder& Builder::planned_speeds(std::function<void(const detail::RobotSpeeds&)> f) { add(consumers_.planned_speeds, std::move(f)); return *this; }
Builder& Builder::replans(std::function<void(const TempoReplan&)> f) { add(consumers_.replans, std::move(f)); return *this; }
Builder& Builder::connects(std::function<void(const TempoConnect&)> f) { add(consumers_.connects, std::move(f)); return *this; }
Builder& Builder::give_ups(std::function<void(const TempoGiveUp&)> f) { add(consumers_.give_ups, std::move(f)); return *this; }
Builder& Builder::commands(std::function<void(const TempoCommandEvent&)> f) { add(consumers_.commands, std::move(f)); return *this; }
Builder& Builder::rotation_events(std::function<void(const TempoRotationEvent&)> f) { add(consumers_.rotation_events, std::move(f)); return *this; }
Builder& Builder::arrivals(std::function<void(const TempoArrival&)> f) { add(consumers_.arrivals, std::move(f)); return *this; }
Builder& Builder::warnings(std::function<void(const TempoWarning&)> f) { add(consumers_.warnings, std::move(f)); return *this; }
Builder& Builder::state(std::function<void(const TempoState&)> f) { add(consumers_.state, std::move(f)); return *this; }
Builder& Builder::zones(std::function<void(const std::vector<TempoZone>&)> f) { add(consumers_.zones, std::move(f)); return *this; }
Builder& Builder::timing(std::function<void(const TempoTiming&)> f) { add(consumers_.timing, std::move(f)); return *this; }
Builder& Builder::pre_plan(std::function<void(const TempoPrePlan&)> f) { add(consumers_.pre_plan, std::move(f)); return *this; }
Builder& Builder::calibration(std::function<void(const TempoCalibrationResult&)> f) { add(consumers_.calibration, std::move(f)); return *this; }

Builder& Builder::except(std::initializer_list<Item> items) {
    for (Item item : items) sink_items_[static_cast<int>(item)] = false;
    return *this;
}

void Builder::apply() const {
    auto wiring = std::make_shared<detail::LogWiring>();
    wiring->consumers = consumers_;
    if (sink_) wire_sink(prefix_, sink_, sink_items_, wiring->consumers);
    wiring->mask = mask_of(wiring->consumers);
    install(std::move(wiring));
}

Builder TempoLogging::error(std::function<void(const Transform2d&)> f) { return std::move(Builder{}.error(std::move(f))); }
Builder TempoLogging::replans(std::function<void(const TempoReplan&)> f) { return std::move(Builder{}.replans(std::move(f))); }
Builder TempoLogging::connects(std::function<void(const TempoConnect&)> f) { return std::move(Builder{}.connects(std::move(f))); }
Builder TempoLogging::give_ups(std::function<void(const TempoGiveUp&)> f) { return std::move(Builder{}.give_ups(std::move(f))); }
Builder TempoLogging::commands(std::function<void(const TempoCommandEvent&)> f) { return std::move(Builder{}.commands(std::move(f))); }
Builder TempoLogging::rotation_events(std::function<void(const TempoRotationEvent&)> f) { return std::move(Builder{}.rotation_events(std::move(f))); }
Builder TempoLogging::arrivals(std::function<void(const TempoArrival&)> f) { return std::move(Builder{}.arrivals(std::move(f))); }
Builder TempoLogging::warnings(std::function<void(const TempoWarning&)> f) { return std::move(Builder{}.warnings(std::move(f))); }
Builder TempoLogging::state(std::function<void(const TempoState&)> f) { return std::move(Builder{}.state(std::move(f))); }
Builder TempoLogging::zones(std::function<void(const std::vector<TempoZone>&)> f) { return std::move(Builder{}.zones(std::move(f))); }
Builder TempoLogging::timing(std::function<void(const TempoTiming&)> f) { return std::move(Builder{}.timing(std::move(f))); }
Builder TempoLogging::pre_plan(std::function<void(const TempoPrePlan&)> f) { return std::move(Builder{}.pre_plan(std::move(f))); }
Builder TempoLogging::calibration(std::function<void(const TempoCalibrationResult&)> f) { return std::move(Builder{}.calibration(std::move(f))); }

Builder TempoLogging::everything(std::string prefix, std::shared_ptr<TempoLogSink> sink) {
    if (!sink) throw std::invalid_argument("[Tempo] everything needs a sink; got null");
    while (!prefix.empty() && prefix.back() == '/') prefix.pop_back();
    Builder builder;
    builder.prefix_ = std::move(prefix);
    builder.sink_ = std::move(sink);
    builder.sink_items_.assign(kItems, true);
    return builder;
}

void TempoLogging::off() {
    install(std::make_shared<const detail::LogWiring>());
}

namespace {

// the codes whose console lines are dropped, kept beside the core's copy
std::mutex& console_mutex() {
    static std::mutex mutex;
    return mutex;
}

std::vector<TempoWarning::Code>& silenced_codes() {
    static std::vector<TempoWarning::Code> codes{TempoWarning::Code::PlanWait};
    return codes;
}

nlohmann::json& core_answer() {
    static nlohmann::json answer;
    return answer;
}

void tell_core() {
    nlohmann::json silenced = nlohmann::json::array();
    for (TempoWarning::Code code : silenced_codes()) silenced.push_back(std::string(to_string(code)));
    core_answer() = detail::authoring_query(
        {{"op", "console"}, {"quiet", detail::console_quiet()}, {"silenced", silenced}});
}

}  // namespace

void TempoLogging::silence(TempoWarning::Code code, bool silence) {
    std::lock_guard lock(console_mutex());
    auto& codes = silenced_codes();
    std::erase(codes, code);
    if (silence) codes.push_back(code);
    tell_core();
}

nlohmann::json detail::console_core_settings() {
    std::lock_guard lock(console_mutex());
    return core_answer();
}

void TempoLogging::silence_console(bool silence) {
    std::lock_guard lock(console_mutex());
    detail::console_quiet_flag().store(silence, std::memory_order_relaxed);
    tell_core();
}

namespace detail {

std::shared_ptr<const LogWiring> active_log_wiring() {
    std::lock_guard<std::mutex> hold(installed_lock());
    return installed();
}

}  // namespace detail

}  // namespace tempo
