#include "internal/DirectScheduler.h"

#include <mutex>
#include <stdexcept>
#include <utility>

namespace tempo::detail {
namespace {
std::mutex g_mutex;
DirectSchedulerPort g_port;
// the action to run as each scheduler loop starts, and whether the installed
// port has taken it.
std::function<void()> g_loop_action;
bool g_loop_watched = false;

/// hand the loop action to `port` when it can take it; returns what to call
/// outside the lock.
std::function<void()> take_loop_action() {
    if (!g_loop_action || g_loop_watched || !g_port.on_loop_start) return {};
    g_loop_watched = true;
    return [on_loop_start = g_port.on_loop_start, action = g_loop_action] {
        on_loop_start(action);
    };
}

DirectSchedulerPort configured_port() {
    std::scoped_lock lock(g_mutex);
    if (!g_port.schedule || !g_port.cancel || !g_port.is_scheduled) {
        throw std::logic_error(kSetlistUnconfigured);
    }
    return g_port;
}
}  // namespace

void install_direct_scheduler(DirectSchedulerPort port) {
    if (!port.schedule || !port.cancel || !port.is_scheduled) {
        throw std::invalid_argument("direct scheduler port requires schedule/cancel/query callbacks");
    }
    std::function<void()> watch;
    {
        std::scoped_lock lock(g_mutex);
        g_port = std::move(port);
        g_loop_watched = false;
        watch = take_loop_action();
    }
    if (watch) watch();
}

void reset_direct_scheduler_for_testing() {
    std::scoped_lock lock(g_mutex);
    g_port = {};
    g_loop_action = nullptr;
    g_loop_watched = false;
}

bool direct_scheduler_is_configured() {
    std::scoped_lock lock(g_mutex);
    return g_port.schedule && g_port.cancel && g_port.is_scheduled;
}

void schedule_direct(std::shared_ptr<const void> definition, RunnableKind kind,
                     OccurrenceResetPolicy reset_policy) {
    if (!definition) throw std::invalid_argument("direct schedule definition must not be null");
    configured_port().schedule(std::move(definition), kind, reset_policy);
}

void cancel_direct(const void* definition) {
    if (!definition) return;
    configured_port().cancel(definition);
}

bool is_scheduled_direct(const void* definition) {
    if (!definition) return false;
    return configured_port().is_scheduled(definition);
}

void prepare_direct(std::shared_ptr<const void> definition) {
    if (!definition) return;
    std::function<void(std::shared_ptr<const void>)> prepare;
    {
        std::scoped_lock lock(g_mutex);
        prepare = g_port.prepare;
    }
    if (prepare) prepare(std::move(definition));
}

void on_scheduler_loop_start(std::function<void()> action) {
    std::function<void()> watch;
    {
        std::scoped_lock lock(g_mutex);
        if (!g_loop_action) g_loop_action = std::move(action);
        watch = take_loop_action();
    }
    if (watch) watch();
}

}  // namespace tempo::detail
