#pragma once

// the hooks `tempo::hooks` makes from plain callables, and the command
// operations that run them beside a binding's own commands.

#include <cstddef>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "tempo/Hooks.h"

#include "CommandOps.h"

namespace tempo::detail {

/// a hook Tempo runs itself whose lifecycle is its own, such as a Setlist with
/// no drive run as a route's hook: it completes itself as its route freezes,
/// before anything reads what it requires, and may read the auto clock of the
/// route that starts it.
class CustomHook {
public:
    virtual ~CustomHook() = default;
    /// complete the hook for its route's freeze; called again, it does nothing.
    virtual void prepare() {}
    /// the robot-clock time the auto that starts the hook began, or NaN.
    virtual void bind_auto_start(double) {}
    virtual void initialize() = 0;
    virtual void execute() = 0;
    virtual bool is_finished() = 0;
    virtual void end(bool interrupted) = 0;
    virtual std::vector<const void*> requirements() const = 0;
    virtual std::string name() const = 0;
};

/// `hook` as a native hook, held by the result alone.
OwnedHook make_custom(std::shared_ptr<CustomHook> hook);

/// complete the native hook at `handle` for its route's freeze; any other
/// handle is left as it is.
void prepare_native_hook(CommandHandle handle);

/// tell the native hook at `handle`, as it starts, when the auto that starts
/// it began on the robot clock (NaN when it has not); any other handle is left
/// as it is.
void bind_native_hook_auto_start(CommandHandle handle, double auto_start_s);

/// whether `handle` is a native hook `tempo::hooks` made.
bool is_native_hook(CommandHandle handle);

/// the native hook behind `handle`, held for as long as the result is, or null
/// for any other handle.
std::shared_ptr<const void> native_hook_owner(CommandHandle handle);

/// `inner` with native hooks run by Tempo itself: a native hook's lifecycle,
/// its empty requirements, its name ("runOnce", "waitUntil" or "startEnd"),
/// and false for refusing a newcomer and for running while disabled. Every
/// other handle goes to `inner`. Operations that already run native hooks are
/// returned as they are. An operation `inner` leaves empty stays empty,
/// apart from the lifecycle and the name, which a native hook always needs.
CommandOps with_native_hooks(CommandOps inner);

/// a native hook as two autos' content is compared: a hook of captureless
/// lambdas by its kind and their types, any other by its kind and its own
/// handle, so two hooks that may differ never match. Empty for any other
/// handle.
std::string native_hook_key(CommandHandle handle);

/// how many native hooks are alive; a test seam for hooks freed with their route.
std::size_t native_hooks_alive_for_testing();

/// the operations a run uses: the installed ones, or, with none installed,
/// those of native hooks alone.
CommandOps effective_command_ops();

}  // namespace tempo::detail
