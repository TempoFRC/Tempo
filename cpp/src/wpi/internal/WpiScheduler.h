#pragma once

// WPILib adapter internals: the WPILib command scheduler as the core's
// `detail::SchedulerBackend`, the command a recovery tail runs as, and the
// requirement set of a command that hands recoveries off. The hand-off itself,
// the tail owner and the port live in the WPILib-free core
// (internal/SchedulerCore.h), which ctest drives.

#include <functional>
#include <memory>
#include <string>
#include <utility>

#include "tempo/wpi/WpiCompat.h"

#include "../../internal/AutoRun.h"
#include "../../internal/CommandOps.h"
#include "../../internal/SchedulerCore.h"

namespace tempo::wpi::internal {

/// run `action` at the top of every scheduler loop from now on, from the
/// retention reaper's `Periodic`: the scheduler runs every subsystem's
/// `Periodic` before it polls bindings or runs commands. Defined beside the
/// reaper, which this registers.
void run_loop_start(std::function<void()> action);
/// register the reaper again, which the scheduler drops with every other
/// subsystem when told to, so the actions `run_loop_start` took keep running.
void keep_loop_start();

/// the WPILib command scheduler over opaque handles. The drivetrain token
/// stands beside the drivetrain's subsystems and is never asked after.
class WpiSchedulerBackend final : public detail::SchedulerBackend {
public:
    bool is_scheduled(CommandHandle command) const override {
        return scheduler().IsScheduled(as_command(command));
    }
    void schedule(CommandHandle command) override { scheduler().Schedule(as_command(command)); }
    void cancel(CommandHandle command) override { scheduler().Cancel(as_command(command)); }
    CommandHandle requiring(const void* subsystem) const override {
        if (subsystem == detail::drive_requirement_token()) return nullptr;
        return scheduler().Requiring(static_cast<const wpilib::commands::Subsystem*>(subsystem));
    }
    CommandHandle default_command(const void* subsystem) const override {
        if (subsystem == detail::drive_requirement_token()) return nullptr;
        return scheduler().GetDefaultCommand(
            static_cast<const wpilib::commands::Subsystem*>(subsystem));
    }
    std::string name(CommandHandle command) const override {
        return as_command(command)->GetName();
    }
    void on_command_end(std::function<void(CommandHandle)> action) override {
        auto ended = [action](const wpilib::commands::Command& command) {
            action(const_cast<wpilib::commands::Command*>(&command));
        };
        scheduler().OnCommandFinish(ended);
        scheduler().OnCommandInterrupt(ended);
    }
    void on_command_initialize(std::function<void(CommandHandle)> action) override {
        scheduler().OnCommandInitialize([action](const wpilib::commands::Command& command) {
            action(const_cast<wpilib::commands::Command*>(&command));
        });
    }
    void on_loop_start(std::function<void()> action) override {
        run_loop_start(std::move(action));
    }
    void keep_loop_start() override { internal::keep_loop_start(); }
    /// frc2 starts or refuses a schedule before `Schedule` returns, inside its
    /// loop too.
    bool schedules_at_once() const override { return true; }

private:
    static wpilib::commands::Command* as_command(CommandHandle handle) {
        return static_cast<wpilib::commands::Command*>(handle);
    }
    static wpilib::commands::CommandScheduler& scheduler() {
        return wpilib::commands::CommandScheduler::GetInstance();
    }
};

inline detail::SchedulerBackend& scheduler_backend() {
    static WpiSchedulerBackend backend;
    return backend;
}

/// the tail owner every Setlist root and route run on its own hands recoveries
/// to. Defined beside the retention reaper, which frees ended tails at the top
/// of each scheduler loop.
detail::TailOwner& tail_owner();

/// a recovery still running when its auto's steps finished, as a command
/// scheduled on its own: it requires only that recovery's subsystems, never
/// the drivetrain, and forwards to the core's `RecoveryTail`.
class RecoveryTailCommand final
    : public wpilib::commands::CommandHelper<wpilib::commands::Command, RecoveryTailCommand> {
public:
    RecoveryTailCommand(detail::RecoveryTail& tail, detail::TailOwner& owner)
        : tail_(tail), owner_(owner) {
        for (const void* token : tail_.requirements()) {
            // the drivetrain token stands beside its subsystem, never for one.
            if (token == detail::drive_requirement_token()) continue;
            AddRequirements(const_cast<wpilib::commands::Subsystem*>(
                static_cast<const wpilib::commands::Subsystem*>(token)));
        }
        SetName(tail_.name());
    }
    void Initialize() override { tail_.initialize(); }
    void Execute() override { tail_.execute(); }
    bool IsFinished() override { return tail_.is_finished(); }
    void End(bool interrupted) override {
        tail_.end(interrupted);
        owner_.ended(tail_);
    }
    bool RunsWhenDisabled() const override { return tail_.runs_when_disabled(); }
    InterruptionBehavior GetInterruptionBehavior() const override {
        return tail_.cancel_incoming()
                   ? wpilib::interruption_cancel_incoming<InterruptionBehavior>()
                   : wpilib::interruption_cancel_self<InterruptionBehavior>();
    }

private:
    detail::RecoveryTail& tail_;
    detail::TailOwner& owner_;
};

/// how an owner builds the command a tail runs as.
inline detail::TailOwner::TailCommand make_tail_command(detail::RecoveryTail& tail,
                                                        detail::TailOwner& owner) {
    auto command = std::make_shared<RecoveryTailCommand>(tail, owner);
    wpilib::commands::Command* handle = command.get();
    return {handle, std::move(command)};
}

/// what `GetRequirements` answers with, in the season's spelling.
using RequirementSet =
    decltype(std::declval<const wpilib::commands::Command&>().GetRequirements());

/// `requirements` less the subsystems the owner `identity` names handed to its
/// tails as it ended, which the scheduler must leave with them.
inline RequirementSet held_requirements(RequirementSet requirements,
                                        const detail::SchedulerIdentity* identity) {
    if (identity == nullptr || !identity->handing_off) return requirements;
    RequirementSet held;
    for (wpilib::commands::Subsystem* requirement : requirements) {
        if (!identity->was_released(requirement)) held.insert(requirement);
    }
    return held;
}

}  // namespace tempo::wpi::internal
