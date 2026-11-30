#include "AutoRun.h"

#include "NativeHooks.h"

#include <algorithm>
#include <cmath>
#include <exception>
#include <mutex>
#include <utility>

namespace tempo::detail {
namespace {
std::mutex g_ops_mutex;
CommandOps g_ops;
bool g_ops_installed = false;

bool contains(const std::vector<CommandHandle>& commands, CommandHandle command) {
    return std::find(commands.begin(), commands.end(), command) != commands.end();
}
}  // namespace

namespace {
// the name of the hook that threw under the root call now on the stack.
thread_local std::string failed_hook;
}  // namespace

void note_hook_failure(const CommandOps& ops, CommandHandle command) noexcept {
    if (!failed_hook.empty()) return;
    try {
        failed_hook = ops.name ? ops.name(command) : std::string("hook");
    } catch (...) {
        failed_hook.clear();
    }
}

std::string take_hook_failure() noexcept {
    std::string name;
    name.swap(failed_hook);
    return name;
}

void install_command_ops(CommandOps ops) {
    // a native hook runs inside the binding's autos as well as without one.
    CommandOps wrapped = with_native_hooks(std::move(ops));
    std::scoped_lock lock(g_ops_mutex);
    g_ops = std::move(wrapped);
    g_ops_installed = true;
}

void reset_command_ops_for_testing() {
    std::scoped_lock lock(g_ops_mutex);
    g_ops = {};
    g_ops_installed = false;
}

std::optional<CommandOps> installed_command_ops() {
    std::scoped_lock lock(g_ops_mutex);
    if (!g_ops_installed) return std::nullopt;
    return g_ops;
}

bool shares_requirement(const std::vector<const void*>& requirements,
                        const std::vector<const void*>& other) {
    return std::any_of(requirements.begin(), requirements.end(), [&](const void* token) {
        return std::find(other.begin(), other.end(), token) != other.end();
    });
}

bool conflicts(const CommandOps& ops, CommandHandle running, CommandHandle incoming) {
    return running == incoming ||
           shares_requirement(ops.requirements(running), ops.requirements(incoming));
}

CommandHandle blocker_among(const CommandOps& ops, const std::vector<CommandHandle>& commands,
                            CommandHandle incoming) {
    for (CommandHandle command : commands) {
        if (conflicts(ops, command, incoming) && ops.cancel_incoming &&
            ops.cancel_incoming(command)) {
            return command;
        }
    }
    return nullptr;
}

void interrupt_conflicting(const CommandOps& ops, std::vector<CommandHandle>& commands,
                           CommandHandle incoming) {
    for (std::size_t i = 0; i < commands.size();) {
        CommandHandle command = commands[i];
        if (conflicts(ops, command, incoming)) {
            commands.erase(commands.begin() + static_cast<std::ptrdiff_t>(i));
            ops.end(command, true);
        } else {
            ++i;
        }
    }
}

std::string refused_line(const CommandOps& ops, CommandHandle incoming, CommandHandle blocker) {
    return "[Tempo] command '" + ops.name(incoming) + "' did not start: '" + ops.name(blocker) +
           "' is running and cannot be interrupted";
}

AutoRun::AutoRun(CommandOps ops) : ops_(std::move(ops)) {}

void AutoRun::mark_start(double now_s) {
    if (std::isnan(start_s_)) start_s_ = now_s;
}

bool AutoRun::runs_step_hook(CommandHandle command) const {
    return step_hooks_ != nullptr && step_hooks_->contains(command);
}

CommandHandle AutoRun::blocker(CommandHandle incoming) const {
    CommandHandle found = blocker_among(ops_, running_, incoming);
    if (found == nullptr) found = blocker_among(ops_, starting_, incoming);
    if (found == nullptr && step_hooks_ != nullptr) found = step_hooks_->blocker(incoming);
    return found;
}

bool AutoRun::claim(CommandHandle incoming) {
    if (blocker(incoming) != nullptr) return false;
    interrupt_conflicting(ops_, running_, incoming);
    interrupt_conflicting(ops_, starting_, incoming);
    if (step_hooks_ != nullptr) step_hooks_->interrupt(incoming);
    return true;
}

bool RunHooks::contains(CommandHandle command) const {
    return std::find(running_.begin(), running_.end(), command) != running_.end() ||
           std::find(started_.begin(), started_.end(), command) != started_.end();
}

CommandHandle RunHooks::blocker(CommandHandle incoming) const {
    CommandHandle found = blocker_among(ops_, running_, incoming);
    return found != nullptr ? found : blocker_among(ops_, started_, incoming);
}

void RunHooks::interrupt(CommandHandle incoming) {
    for (std::vector<CommandHandle>* hooks : {&running_, &started_}) {
        for (std::size_t i = 0; i < hooks->size();) {
            CommandHandle hook = (*hooks)[i];
            if (!conflicts(ops_, hook, incoming)) {
                ++i;
                continue;
            }
            hooks->erase(hooks->begin() + static_cast<std::ptrdiff_t>(i));
            ops_.end(hook, true);
        }
    }
}

void RunHooks::promote() {
    running_.insert(running_.end(), started_.begin(), started_.end());
    started_.clear();
}

void RunHooks::execute(const std::function<bool()>& stopped) {
    for (std::size_t i = 0; i < running_.size();) {
        CommandHandle hook = running_[i];
        execute_hook(ops_, hook);
        // a hook can end the auto around it, which ends its hooks.
        if (stopped()) return;
        if (ops_.is_finished(hook)) {
            running_.erase(running_.begin() + static_cast<std::ptrdiff_t>(i));
            ops_.end(hook, false);
            if (stopped()) return;
        } else {
            ++i;
        }
    }
}

void RunHooks::end(const std::vector<CommandHandle>& hooks) {
    std::exception_ptr failure;
    for (CommandHandle hook : hooks) {
        const bool running = std::erase(running_, hook) + std::erase(started_, hook) > 0;
        if (!running) continue;
        try {
            ops_.end(hook, true);
        } catch (...) {
            if (!failure) failure = std::current_exception();
        }
    }
    if (failure) std::rethrow_exception(failure);
}

void RunHooks::end_all() {
    std::vector<CommandHandle> all = running_;
    all.insert(all.end(), started_.begin(), started_.end());
    end(all);
}

bool AutoRun::adopt(CommandHandle recovery) {
    if (closed_) return false;
    if (contains(running_, recovery) || contains(starting_, recovery)) return true;
    if (!claim(recovery)) return false;
    if (closed_) return false;
    initialize_hook(ops_, recovery);
    if (closed_) {
        // its start ended the run, which ends every recovery it started.
        ops_.end(recovery, true);
        return false;
    }
    starting_.push_back(recovery);
    return true;
}

void AutoRun::execute() {
    if (closed_) return;
    for (std::size_t i = 0; i < running_.size();) {
        CommandHandle recovery = running_[i];
        execute_hook(ops_, recovery);
        // a recovery can end the command that owns this run, which ends the run.
        if (closed_) return;
        if (ops_.is_finished(recovery)) {
            running_.erase(running_.begin() + static_cast<std::ptrdiff_t>(i));
            ops_.end(recovery, false);
            if (closed_) return;
        } else {
            ++i;
        }
    }
    running_.insert(running_.end(), starting_.begin(), starting_.end());
    starting_.clear();
}

std::vector<std::unique_ptr<RecoveryTail>> AutoRun::hand_off() {
    closed_ = true;
    std::vector<std::unique_ptr<RecoveryTail>> tails;
    for (CommandHandle recovery : running_) {
        tails.push_back(std::make_unique<RecoveryTail>(ops_, recovery));
    }
    for (CommandHandle recovery : starting_) {
        tails.push_back(std::make_unique<RecoveryTail>(ops_, recovery));
    }
    running_.clear();
    starting_.clear();
    return tails;
}

void AutoRun::end() {
    closed_ = true;
    std::vector<CommandHandle> all = std::move(running_);
    all.insert(all.end(), starting_.begin(), starting_.end());
    running_.clear();
    starting_.clear();
    std::exception_ptr failure;
    for (CommandHandle recovery : all) {
        try {
            ops_.end(recovery, true);
        } catch (...) {
            if (!failure) failure = std::current_exception();
        }
    }
    if (failure) std::rethrow_exception(failure);
}

RecoveryTail::RecoveryTail(CommandOps ops, CommandHandle recovery)
    : ops_(std::move(ops)), recovery_(recovery),
      requirements_(ops_.requirements ? ops_.requirements(recovery) : std::vector<const void*>{}),
      name_(ops_.name ? ops_.name(recovery) : std::string()) {}

}  // namespace tempo::detail
