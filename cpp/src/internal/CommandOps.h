#pragma once

#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "tempo/Composer.h"  // CommandHandle

namespace tempo::detail {

/// the requirement token that stands for the bound drivetrain.
inline const void* drive_requirement_token() {
    return reinterpret_cast<const void*>(static_cast<std::uintptr_t>(1));
}

/// the command lifecycle a route and its auto drive themselves, so a route's
/// hook commands run as part of it instead of through a scheduler. The WPILib
/// adapter supplies these for `wpilib::commands::Command*`; tests supply fakes.
///
/// `requirements` answers with requirement tokens: each subsystem's address,
/// plus `drive_requirement_token()` when the command requires
/// the drivetrain.
struct CommandOps {
    std::function<void(CommandHandle)> initialize;
    std::function<void(CommandHandle)> execute;
    std::function<bool(CommandHandle)> is_finished;
    std::function<void(CommandHandle, bool)> end;
    std::function<std::vector<const void*>(CommandHandle)> requirements;
    std::function<std::string(CommandHandle)> name;
    /// the name of one requirement token, for error messages.
    std::function<std::string(const void*)> requirement_name;
    /// whether the command refuses a newcomer rather than giving way to it
    /// (WPILib's kCancelIncoming). Empty means every command gives way.
    std::function<bool(CommandHandle)> cancel_incoming;
    /// whether the command keeps running while the robot is disabled. Empty
    /// means none does.
    std::function<bool(CommandHandle)> runs_when_disabled;
    /// whether these operations run native hooks themselves (`with_native_hooks`).
    bool native_hooks = false;
};

/// remember that the hook `command` threw as it started or ran a loop, for
/// the line its auto prints as it ends. The innermost hook keeps it: a hook
/// that runs another names the one that threw.
void note_hook_failure(const CommandOps& ops, CommandHandle command) noexcept;
/// the name of the hook noted since the last take, empty when none was; the
/// note is cleared.
std::string take_hook_failure() noexcept;

/// start the hook `command`, noting it when it throws.
inline void initialize_hook(const CommandOps& ops, CommandHandle command) {
    try {
        ops.initialize(command);
    } catch (...) {
        note_hook_failure(ops, command);
        throw;
    }
}

/// run one loop of the hook `command`, noting it when it throws.
inline void execute_hook(const CommandOps& ops, CommandHandle command) {
    try {
        ops.execute(command);
    } catch (...) {
        note_hook_failure(ops, command);
        throw;
    }
}

class RecoveryTail;

/// what a route or an auto asks of the scheduler that runs it: whether it runs
/// a command, scheduling or cancelling a command on its own, which scheduled
/// command holds a subsystem and which command is that subsystem's default, a
/// scheduled command's name, whether it runs the owning command directly
/// rather than inside a larger one, and scheduling a recovery tail. The WPILib
/// adapter builds these over a `SchedulerBackend`; tests supply fakes. Every
/// member may be empty where its caller never needs it.
struct SchedulerPort {
    std::function<bool(CommandHandle)> is_scheduled;
    std::function<void(CommandHandle)> schedule;
    std::function<void(CommandHandle)> cancel;
    /// the scheduled command that requires `requirement`, or null.
    std::function<CommandHandle(const void*)> requiring;
    /// the default command registered for `requirement`, or null.
    std::function<CommandHandle(const void*)> default_command;
    /// the name of a scheduled command.
    std::function<std::string(CommandHandle)> name;
    /// schedule `command` for a route command built by hand: it counts as the
    /// route's once the scheduler starts it, until it ends. Empty, `schedule`
    /// schedules it and nothing counts as a route's.
    std::function<void(CommandHandle)> schedule_by_route;
    /// whether a route command built by hand scheduled `command`, the scheduler
    /// started it, and it has not ended.
    std::function<bool(CommandHandle)> by_route;
    std::function<bool()> runs_directly;
    std::function<void(std::unique_ptr<RecoveryTail>)> schedule_tail;
};

/// the operations the WPILib adapter installs when the drivetrain is bound, read
/// when a Setlist freezes to learn what its route hooks require.
void install_command_ops(CommandOps ops);
void reset_command_ops_for_testing();
/// the installed operations, or nullopt before any install.
std::optional<CommandOps> installed_command_ops();

/// true when `requirements` and `other` share a token.
bool shares_requirement(const std::vector<const void*>& requirements,
                        const std::vector<const void*>& other);

}  // namespace tempo::detail
