#include "RouteExecution.h"
#include "ConsoleLines.h"
#include "tempo/detail/Console.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <exception>
#include <limits>
#include <string>
#include <utility>

#include "ComposerAccess.h"
#include "NativeHooks.h"
#include "tempo/Facade.h"

namespace tempo::detail {
namespace {

/// whether `command` is the recovery of one of `route`'s legs.
bool is_recovery(const TempoAuto& route, CommandHandle command) {
    const auto& legs = route.segments_view();
    return command != nullptr && std::any_of(legs.begin(), legs.end(), [command](const auto& spec) {
        return spec.fail_case_fallback == command;
    });
}

bool contains(const std::vector<CommandHandle>& commands, CommandHandle command) {
    return std::find(commands.begin(), commands.end(), command) != commands.end();
}

}  // namespace

RouteExecution::RouteExecution(CommandOps ops, AutoRun& run, bool anchor_clock,
                               double route_start_s, HookPolicy hooks)
    : ops_(std::move(ops)), run_(run), anchor_clock_(anchor_clock),
      route_start_s_(route_start_s), hooks_(std::move(hooks)) {}

detail::RobotSpeeds RouteExecution::tick(TempoAuto& route, const detail::Pose2d& pose, double now_s,
                               const Output& output) {
    if (!ticked_) {
        ticked_ = true;
        if (anchor_clock_ && !std::isnan(run_.start_s())) {
            // match_time counts from the start of the auto this route is a step
            // of, in the route's time base, which starts at its own initialize.
            route.anchor_auto_clock(run_.start_s() - route_start_s_);
        }
    }
    const auto speeds = detail::GeometryAccess::tick(route, pose, now_s);
    // a leg handed to its arrive_with command is that command's to drive. A
    // command whose leg the tick took back, on its give-up time or its end_when
    // check, or moved past into the next leg's handoff, ends before anything
    // else drives this loop.
    route_wrote_ = false;
    if (arrival_ != nullptr && (route.phase() != TempoAuto::Phase::HandedOff ||
                                route.current_segment() != arrival_segment_)) {
        end_arrival_cut_short();
        if (stopped()) return speeds;
    }
    if (route.phase() == TempoAuto::Phase::Done) {
        // a route that ended moving into the next drive hands it the
        // drivetrain on this loop: that drive sends this loop's command
        flow_left_ = ComposerAccess::flowed_out(route);
    }
    if (route.phase() != TempoAuto::Phase::HandedOff && !flow_left_) {
        if (stopped()) return speeds;
        if (output) output(speeds);
        route_wrote_ = true;
    }

    // start the hooks that fired this tick (run_during and run); a recovery
    // the core fired for a skipped leg goes to the run that outlives the route.
    start_fired(route);
    if (stopped()) return speeds;
    if (CommandHandle handed_to = route.take_arrival()) {
        start_arrival(route, handed_to, now_s);
        if (stopped()) return speeds;
    }
    check_leg_failures(route);
    if (stopped()) return speeds;
    run_arrival(route, now_s);
    if (stopped()) return speeds;

    // blocking phases: start the first hook on entry and the rest in written
    // order, each once the one before it has ended; advance once all have.
    const auto phase = route.phase();
    if (phase == TempoAuto::Phase::PreBlocking || phase == TempoAuto::Phase::PostBlocking) {
        bool started_this_tick = false;
        std::vector<CommandHandle> pending;
        for (CommandHandle command : route.drain_pending_blocking_commands()) {
            if (command) pending.push_back(command);
        }
        if (!pending.empty()) {
            started_this_tick = true;
            blocking_.clear();
            queued_blocking_ = std::move(pending);
            advance_blocking();
            if (stopped()) return speeds;
        }
        // a hook started this tick has its first execute on the next one, so
        // completion is not polled until then.
        if (!started_this_tick) {
            const bool waiting = advance_blocking();
            if (stopped()) return speeds;
            if (!waiting) route.notify_blocking_done(now_s);
        }
    }

    if (phase == TempoAuto::Phase::Driving) {
        if (const auto* spec = route.current_segment_spec()) {
            // the tolerances the core runtime was built with: a live change
            // reaches the next route, and the stall watchdog below keeps
            // agreeing with the core about this one
            const std::array<double, 2> built = ComposerAccess::built_tolerances(route);
            const double translation = spec->translation_tolerance_m.value_or(built[0]);
            const double rotation = spec->rotation_tolerance_rad.value_or(built[1]);
            if (route.arrived_by_tolerance(pose, translation, rotation)) {
                route.notify_segment_arrived_by_tolerance(now_s);
                // the arrival fires run(passed(...)) on every element the robot
                // has not reached. Those hooks start on this loop, the one the
                // arrival happened on, as the recorded traces and SimRun have them,
                // and before the leg's run_after, which starts on the next. The
                // windows the arrival ends end here too.
                start_fired(route);
                if (stopped()) return speeds;
                if (CommandHandle arrived_to = route.take_arrival()) {
                    start_arrival(route, arrived_to, now_s);
                    if (stopped()) return speeds;
                }
            } else {
                const double elapsed = spec->fail_case_timeout_s
                    ? route.current_segment_elapsed_s(now_s)
                    : std::numeric_limits<double>::quiet_NaN();
                if (watchdog_.ShouldFire(route.current_segment(), route.wedged(),
                                        spec->fail_case_timeout_s, elapsed)) {
                    if (spec->fail_case_fallback) adopt_recovery(spec->fail_case_fallback);
                    if (stopped()) return speeds;
                    route.notify_segment_failed(now_s);
                    leg_failed();
                    if (stopped()) return speeds;
                }
            }
        }
    }

    // a skipped leg moves the route on to the next segment, so the check runs
    // when the segment changes; `end` reports any the last ticks skipped.
    const int segment = route.current_segment();
    if (segment != last_segment_) {
        last_segment_ = segment;
        report_skipped_legs(route);
    }

    execute_hooks();
    schedule_requested();
    return speeds;
}

bool RouteExecution::start_hook(CommandHandle hook) {
    if (!hooks_.inline_hooks) {
        // a hook already running goes on, and a blocking phase waits for it.
        if (hook_running(hook)) return true;
        if (!schedulable(hook, "hook")) return false;
        requested_hooks_.push_back(hook);
        requested_.push_back(hook);
        if (command_started_) command_started_(hook);
        return true;
    }
    if (hook_running(hook)) return true;
    if (!clear_of_held(hook, "hook")) return false;
    CommandHandle blocker = hook_blocker(hook);
    if (blocker == nullptr) blocker = run_.blocker(hook);
    if (blocker != nullptr) {
        ::tempo::detail::console_err(refused_line(ops_, hook, blocker));
        return false;
    }
    claim_hooks(hook);
    run_.claim(hook);
    // ending what it took over from can have ended the route or its auto.
    if (stopped()) return false;
    bind_native_hook_auto_start(hook, run_.start_s());
    // held before it starts, so one whose start throws still ends with the route.
    started_hooks_.push_back(hook);
    initialize_hook(ops_, hook);
    if (stopped()) {
        // its start ended the route or its auto, and a hook ends with its route;
        // one the route's end has ended already ends no second time.
        const auto held = std::find(started_hooks_.begin(), started_hooks_.end(), hook);
        if (held != started_hooks_.end()) {
            started_hooks_.erase(held);
            ops_.end(hook, true);
        }
        return false;
    }
    if (command_started_) command_started_(hook);
    return true;
}

std::string RouteExecution::outside_the_route(CommandHandle command) const {
    std::vector<std::string> others;
    for (const void* token : ops_.requirements(command)) {
        if (token == drive_requirement_token() ||
            std::find(hooks_.held.begin(), hooks_.held.end(), token) != hooks_.held.end()) {
            continue;
        }
        others.push_back(ops_.requirement_name ? ops_.requirement_name(token) : std::string());
    }
    if (others.empty()) return {};
    std::sort(others.begin(), others.end());
    std::string names;
    for (const auto& name : others) {
        if (!names.empty()) names += ", ";
        names += name;
    }
    return "[Tempo] arriveWith command '" + ops_.name(command) + "' requires " + names
        + " besides the drivetrain, which a route command built through the public"
          " TempoCommand constructor does not hold; Tempo drives the arrival";
}

void RouteExecution::start_fired(TempoAuto& route) {
    for (const auto& event : route.drain_hook_events()) {
        CommandHandle command = event.command;
        if (!command) continue;
        if (step_sink_ && std::find(step_owned_.begin(), step_owned_.end(), command)
                != step_owned_.end()) {
            step_sink_(command, event.window_end);
            if (stopped()) return;
            continue;
        }
        if (event.window_end) {
            if (hooks_.inline_hooks) {
                bool running = false;
                for (auto* hooks : {&running_hooks_, &started_hooks_}) {
                    auto found = std::find(hooks->begin(), hooks->end(), command);
                    if (found != hooks->end()) {
                        hooks->erase(found);
                        running = true;
                    }
                }
                if (running) ops_.end(command, true);
            } else {
                schedule_requested();
                auto found = std::find(scheduled_hooks_.begin(), scheduled_hooks_.end(), command);
                if (found != scheduled_hooks_.end()) {
                    scheduled_hooks_.erase(found);
                    hooks_.scheduler.cancel(command);
                }
            }
            if (stopped()) return;
            continue;
        }
        if (is_recovery(route, command)) {
            adopt_recovery(command);
            if (stopped()) return;
            leg_failed();
        } else {
            start_hook(command);
        }
        // a command started here can end the command this route runs in.
        if (stopped()) return;
    }
}

void RouteExecution::end_arrival_cut_short() {
    if (arrival_ == nullptr) return;
    CommandHandle driving = arrival_;
    const bool started = arrival_initialized_;
    arrival_ = nullptr;
    arrival_segment_ = -1;
    arrival_initialized_ = false;
    if (started) ops_.end(driving, true);
}

void RouteExecution::start_arrival(TempoAuto& route, CommandHandle command, double now_s) {
    if (arrival_ != nullptr) {
        end_arrival_cut_short();
        if (stopped()) return;
    }
    if (!hooks_.inline_hooks) {
        const std::string outside = outside_the_route(command);
        if (!outside.empty()) {
            ::tempo::detail::console_err(outside);
            route.notify_handoff_refused(now_s);
            return;
        }
    }
    CommandHandle blocker = hooks_.inline_hooks ? hook_blocker(command) : nullptr;
    if (blocker == nullptr) blocker = run_.blocker(command);
    if (blocker != nullptr) {
        ::tempo::detail::console_err(refused_line(ops_, command, blocker));
        route.notify_handoff_refused(now_s);
        return;
    }
    if (hooks_.inline_hooks) claim_hooks(command);
    run_.claim(command);
    if (stopped()) return;
    arrival_ = command;
    arrival_segment_ = route.current_segment();
    arrival_initialized_ = false;
}

void RouteExecution::run_arrival(TempoAuto& route, double now_s) {
    if (arrival_ == nullptr) return;
    if (route.phase() != TempoAuto::Phase::HandedOff ||
        route.current_segment() != arrival_segment_) {
        end_arrival_cut_short();
        return;
    }
    // the command starts on the first loop the route sends the drivetrain
    // nothing, so the two never drive on one loop
    if (route_wrote_) return;
    if (!arrival_initialized_) {
        arrival_initialized_ = true;
        initialize_hook(ops_, arrival_);
        if (stopped()) return;
    }
    execute_hook(ops_, arrival_);
    if (stopped()) return;
    if (ops_.is_finished(arrival_)) {
        CommandHandle done = arrival_;
        arrival_ = nullptr;
        arrival_segment_ = -1;
        arrival_initialized_ = false;
        ops_.end(done, false);
        if (stopped()) return;
        route.notify_handoff_done(now_s);
        // the end fires the leg's passed triggers, and its fail case when it
        // owes a required crossing or trigger, on this loop
        start_fired(route);
    }
}

void RouteExecution::fail_start(CommandHandle recovery) {
    if (recovery != nullptr) adopt_recovery(recovery);
    schedule_requested();
    leg_failed();
}

void RouteExecution::report_fault(TempoAuto& route, bool interrupted) {
    route.say_fault();
    if (interrupted || !route.drive_faulted()) return;
    for (const auto& event : route.take_fired_events()) {
        if (event.window_end || !is_recovery(route, event.command)) continue;
        adopt_recovery(event.command);
        if (stopped()) return;
    }
    const int leg = route.fault_leg_;
    const auto& legs = route.segments_view();
    if (leg >= 0 && leg < static_cast<int>(legs.size())) {
        if (CommandHandle recovery = legs[static_cast<std::size_t>(leg)].fail_case_fallback) {
            adopt_recovery(recovery);
            if (stopped()) return;
        }
    }
    schedule_requested();
    if (stopped()) return;
    leg_failed();
}

void RouteExecution::adopt_recovery(CommandHandle recovery) {
    const auto members = ComposerAccess::recovery_members(recovery);
    if (!members.empty()) {
        // the path's recovery and the run's, on one leg: each runs.
        for (CommandHandle member : members) {
            adopt_recovery(member);
            if (stopped()) return;
        }
        return;
    }
    if (!hooks_.inline_hooks) {
        if (contains(requested_, recovery) ||
            (hooks_.scheduler.is_scheduled && hooks_.scheduler.is_scheduled(recovery))) {
            return;
        }
        if (schedulable(recovery, "recovery")) {
            requested_.push_back(recovery);
            if (command_started_) command_started_(recovery);
        }
        return;
    }
    if (!clear_of_held(recovery, "recovery")) return;
    CommandHandle blocker = hook_blocker(recovery);
    if (blocker == nullptr) blocker = run_.blocker(recovery);
    if (blocker != nullptr) {
        ::tempo::detail::console_err(refused_line(ops_, recovery, blocker));
        return;
    }
    claim_hooks(recovery);
    if (stopped()) return;
    run_.adopt(recovery);
    if (command_started_) command_started_(recovery);
}

bool RouteExecution::clear_of_held(CommandHandle command, const char* what) const {
    // one subsystem is named, the first by name, so the line reads the same
    // whatever order the requirements come in.
    const void* shared = nullptr;
    std::string shared_name;
    for (const void* token : ops_.requirements(command)) {
        if (std::find(hooks_.held.begin(), hooks_.held.end(), token) == hooks_.held.end()) {
            continue;
        }
        std::string name = ops_.requirement_name ? ops_.requirement_name(token) : std::string();
        if (shared == nullptr || name < shared_name) {
            shared = token;
            shared_name = std::move(name);
        }
    }
    if (shared == nullptr) return true;
    ::tempo::detail::console_errf(
        "[Tempo] %s command '%s' requires %s, which its route command holds; skipped",
        what, ops_.name(command).c_str(), shared_name.c_str());
    return false;
}

bool RouteExecution::schedulable(CommandHandle command, const char* what) const {
    if (!clear_of_held(command, what)) return false;
    const SchedulerPort& scheduler = hooks_.scheduler;
    if (!scheduler.requiring) return true;
    // one holder is named, by the first of its subsystems by name, so the line
    // reads the same whatever order the requirements come in.
    const void* taken = nullptr;
    std::string taken_name;
    CommandHandle holder = nullptr;
    for (const void* token : ops_.requirements(command)) {
        // the drivetrain token stands beside the drivetrain's subsystems, never for one.
        if (token == drive_requirement_token()) continue;
        CommandHandle owner = scheduler.requiring(token);
        if (owner == nullptr || owner == hooks_.owner) continue;
        if (scheduler.default_command && owner == scheduler.default_command(token)) continue;
        // a hook or recovery a route command like this one scheduled gives way.
        if (scheduler.by_route && scheduler.by_route(owner)) continue;
        std::string name = ops_.requirement_name ? ops_.requirement_name(token) : std::string();
        if (taken == nullptr || name < taken_name) {
            taken = token;
            taken_name = std::move(name);
            holder = owner;
        }
    }
    if (taken == nullptr) return true;
    const std::string holder_name = scheduler.name ? scheduler.name(holder) : std::string();
    ::tempo::detail::console_errf(
        "[Tempo] %s command '%s' requires %s, which '%s' holds; skipped",
        what, ops_.name(command).c_str(), taken_name.c_str(), holder_name.c_str());
    return false;
}

void RouteExecution::schedule_requested() {
    if (requested_.empty()) return;
    std::vector<CommandHandle> requested = std::move(requested_);
    std::vector<CommandHandle> hooks = std::move(requested_hooks_);
    requested_.clear();
    requested_hooks_.clear();
    for (CommandHandle command : requested) {
        if (hooks_.scheduler.schedule_by_route) {
            hooks_.scheduler.schedule_by_route(command);
        } else {
            hooks_.scheduler.schedule(command);
        }
        if (!contains(hooks, command)) continue;
        // a hook ends with its route. A schedule can end the command this route
        // runs in, and the route with it; a hook scheduled after that starts
        // and ends at once.
        if (ended_) {
            hooks_.scheduler.cancel(command);
        } else {
            scheduled_hooks_.push_back(command);
        }
    }
}

bool RouteExecution::hook_running(CommandHandle hook) const {
    if (!hooks_.inline_hooks) {
        return contains(requested_hooks_, hook) || hooks_.scheduler.is_scheduled(hook);
    }
    // inside an auto, a whole-run command of this route's step counts as running.
    return std::find(running_hooks_.begin(), running_hooks_.end(), hook) != running_hooks_.end() ||
           std::find(started_hooks_.begin(), started_hooks_.end(), hook) != started_hooks_.end() ||
           run_.runs_step_hook(hook);
}

void RouteExecution::check_leg_failures(const TempoAuto& route) {
    if (!leg_failure_) return;
    const int failures = route.skipped_segments() + route.missed_segments();
    if (failures > leg_failures_seen_) {
        leg_failures_seen_ = failures;
        leg_failed();
    }
}

CommandHandle RouteExecution::hook_blocker(CommandHandle incoming) const {
    CommandHandle blocker = blocker_among(ops_, running_hooks_, incoming);
    return blocker != nullptr ? blocker : blocker_among(ops_, started_hooks_, incoming);
}

void RouteExecution::claim_hooks(CommandHandle incoming) {
    interrupt_conflicting(ops_, running_hooks_, incoming);
    interrupt_conflicting(ops_, started_hooks_, incoming);
}

bool RouteExecution::advance_blocking() {
    std::erase_if(blocking_, [&](CommandHandle command) { return !hook_running(command); });
    while (blocking_.empty() && !queued_blocking_.empty()) {
        CommandHandle next = queued_blocking_.front();
        queued_blocking_.erase(queued_blocking_.begin());
        if (start_hook(next)) blocking_.push_back(next);
        if (stopped()) return false;
    }
    return !blocking_.empty();
}

void RouteExecution::execute_hooks() {
    for (std::size_t i = 0; i < running_hooks_.size();) {
        CommandHandle hook = running_hooks_[i];
        execute_hook(ops_, hook);
        // a hook can end the command this route runs in, which ends its hooks.
        if (stopped()) return;
        if (ops_.is_finished(hook)) {
            running_hooks_.erase(running_hooks_.begin() + static_cast<std::ptrdiff_t>(i));
            ops_.end(hook, false);
            if (stopped()) return;
        } else {
            ++i;
        }
    }
    // the next blocking hook starts on the loop the one before it ended, as a
    // WPILib sequence starts its next member, and executes from the next loop.
    if (hooks_.inline_hooks && !blocking_.empty()) {
        advance_blocking();
        if (stopped()) return;
    }
    running_hooks_.insert(running_hooks_.end(), started_hooks_.begin(), started_hooks_.end());
    started_hooks_.clear();
}

void RouteExecution::report_skipped_legs(TempoAuto& route) {
    // the auto skips a leg it cannot route and keeps going, so without this
    // line the only evidence is a robot that did less than it was told.
    // Reported once per leg, named by index and target.
    const std::vector<int> skipped = route.skipped_segment_indices();
    for (std::size_t i = reported_skipped_legs_; i < skipped.size(); ++i) {
        ::tempo::detail::console_err(ComposerAccess::skipped_leg_message(route, skipped[i]));
    }
    reported_skipped_legs_ = std::max(reported_skipped_legs_, skipped.size());
}

void RouteExecution::end(TempoAuto& route, const Output& output) {
    ended_ = true;
    requested_.clear();
    requested_hooks_.clear();
    std::exception_ptr failure;
    auto cleanup = [&failure](const auto& action) {
        try { action(); } catch (...) { if (!failure) failure = std::current_exception(); }
    };
    // a leg skipped on the route's last ticks has not been reported yet.
    cleanup([&] { report_skipped_legs(route); });
    cleanup([&] { check_leg_failures(route); });
    cleanup([&] { route.cancel(); });
    // an arrive_with command still driving ends with its route.
    cleanup([&] { end_arrival_cut_short(); });
    // hooks belong to the route: an intake spun up by a run hook stops when the
    // route ends, however it ends.
    std::vector<CommandHandle> hooks = std::move(running_hooks_);
    hooks.insert(hooks.end(), started_hooks_.begin(), started_hooks_.end());
    running_hooks_.clear();
    started_hooks_.clear();
    blocking_.clear();
    queued_blocking_.clear();
    for (CommandHandle hook : hooks) {
        cleanup([&] { ops_.end(hook, true); });
    }
    std::vector<CommandHandle> scheduled = std::move(scheduled_hooks_);
    scheduled_hooks_.clear();
    for (CommandHandle hook : scheduled) {
        cleanup([&] { hooks_.scheduler.cancel(hook); });
    }
    watchdog_.Reset();
    // a route that ended moving into the next drive leaves it the drivetrain,
    // unless a hook failed to end, which leaves no next drive to take it
    if (failure) flow_left_.reset();
    if (!flow_left_) cleanup([&] { if (output) output(detail::RobotSpeeds{}); });
    if (failure) std::rethrow_exception(failure);
}

} // namespace tempo::detail
