#pragma once

// WPILib adapter internals: the command operations the core drives hook
// commands and recoveries through, for `wpilib::commands::Command*` handles.

#include <algorithm>
#include <string>
#include <utility>
#include <vector>

#include "tempo/wpi/WpiCompat.h"

#include "../../internal/CommandOps.h"
#include "../../internal/NativeHooks.h"

namespace tempo::wpi::internal {

/// command operations over `wpilib::commands::Command*` handles, and over the
/// native hooks `tempo::hooks` makes, which are not WPILib commands. A command
/// that requires one of `drive` also carries the drivetrain token.
inline detail::CommandOps wpilib_command_ops(std::vector<wpilib::commands::Subsystem*> drive) {
    auto command = [](CommandHandle handle) {
        return static_cast<wpilib::commands::Command*>(handle);
    };
    detail::CommandOps ops;
    ops.initialize = [command](CommandHandle handle) { command(handle)->Initialize(); };
    ops.execute = [command](CommandHandle handle) { command(handle)->Execute(); };
    ops.is_finished = [command](CommandHandle handle) { return command(handle)->IsFinished(); };
    ops.end = [command](CommandHandle handle, bool interrupted) {
        command(handle)->End(interrupted);
    };
    ops.requirements = [command, drive](CommandHandle handle) {
        std::vector<const void*> tokens;
        bool drives = false;
        for (wpilib::commands::Subsystem* requirement : command(handle)->GetRequirements()) {
            tokens.push_back(requirement);
            drives = drives || std::find(drive.begin(), drive.end(), requirement) != drive.end();
        }
        if (drives) tokens.push_back(detail::drive_requirement_token());
        return tokens;
    };
    ops.name = [command](CommandHandle handle) { return command(handle)->GetName(); };
    ops.requirement_name = [drive](const void* token) {
        if (token == detail::drive_requirement_token()) {
            return drive.empty() ? std::string("the drivetrain") : drive.front()->GetName();
        }
        return static_cast<const wpilib::commands::Subsystem*>(token)->GetName();
    };
    ops.cancel_incoming = [command](CommandHandle handle) {
        return command(handle)->GetInterruptionBehavior() ==
               wpilib::interruption_cancel_incoming<
                   wpilib::commands::Command::InterruptionBehavior>();
    };
    ops.runs_when_disabled = [command](CommandHandle handle) {
        return command(handle)->RunsWhenDisabled();
    };
    return detail::with_native_hooks(std::move(ops));
}

}  // namespace tempo::wpi::internal
