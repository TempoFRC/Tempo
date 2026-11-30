#pragma once

// the scheduler-facing half of the WPILib adapter, kept WPILib-free so ctest
// drives it against a stand-in scheduler: the backend every port and tail
// reaches, which command the scheduler runs for an owner, the command an owner
// runs as, the hand-off from an owner to one tail per recovery, and the owner
// of those tails.

#include <cstddef>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "AutoRun.h"
#include "CommandOps.h"
#include "RouteSteps.h"

namespace tempo::detail {

/// the command scheduler as the adapter reaches it, over opaque command
/// handles and subsystem tokens. The WPILib adapter implements it over the
/// WPILib command scheduler; tests implement it over a stand-in. It keeps the
/// hooks and recoveries route commands built by hand scheduled, each from the
/// scheduler starting it until it ends, which it learns from the scheduler's
/// own initialize and end callbacks, registered once, and from the start of each
/// loop, kept registered with every such schedule.
class SchedulerBackend {
public:
    virtual ~SchedulerBackend() = default;
    virtual bool is_scheduled(CommandHandle command) const = 0;
    virtual void schedule(CommandHandle command) = 0;
    virtual void cancel(CommandHandle command) = 0;
    /// the scheduled command that requires `subsystem`, or null.
    virtual CommandHandle requiring(const void* subsystem) const = 0;
    /// the default command registered for `subsystem`, or null.
    virtual CommandHandle default_command(const void* subsystem) const = 0;
    virtual std::string name(CommandHandle command) const = 0;
    /// run `action` with every command that ends from now on, finished or interrupted.
    virtual void on_command_end(std::function<void(CommandHandle)> action) = 0;
    /// run `action` with every command the scheduler starts from now on.
    virtual void on_command_initialize(std::function<void(CommandHandle)> action) = 0;
    /// run `action` as every scheduler loop from now on starts, before it polls
    /// bindings or runs commands.
    virtual void on_loop_start(std::function<void()> action) = 0;
    /// keep the start of each loop running the `on_loop_start` actions after
    /// the scheduler has dropped its subsystems, as it does when told to.
    virtual void keep_loop_start() = 0;
    /// whether a schedule has started or refused its command by the time it
    /// returns, as frc2's does inside its loop too.
    virtual bool schedules_at_once() const = 0;

    /// schedule `command` for a route command built by hand: it counts as the
    /// route's once the scheduler starts it, until it ends.
    void schedule_by_route(CommandHandle command);
    /// whether a route command built by hand scheduled `command`, the scheduler
    /// started it, and it has not ended.
    bool by_route(CommandHandle command) const;

private:
    std::vector<CommandHandle> by_routes_;
    // requested and not started yet. A scheduler that starts or refuses a
    // schedule before it returns leaves nothing here; one that waits starts
    // what it takes by the end of the loop it was requested in, so what is left
    // when the next loop starts was refused, and a later start of the same
    // command is not a route's.
    std::vector<CommandHandle> pending_;
    bool watching_ = false;
};

/// which command the scheduler runs for an owner, and what the owner gave its
/// tails as it ended. The owner records itself as it starts, where its address
/// is final; a direct schedule that runs it through Tempo's own wrapper records
/// that wrapper. Any other command around the owner, a decorator or a group,
/// runs it inside a larger command.
struct SchedulerIdentity {
    CommandHandle self = nullptr;
    CommandHandle wrapper = nullptr;
    /// from the loop the owner finished with recoveries still running until it
    /// next starts: it yields its subsystems to its tails.
    bool handing_off = false;
    /// the subsystems the owner's tails took from it as it ended.
    std::vector<const void*> released;
    /// the owner was scheduled again before its hand-off settled and has not
    /// ended since; the hand-off stays as it is until it has.
    bool restarted = false;

    CommandHandle runner() const { return wrapper != nullptr ? wrapper : self; }
    bool was_released(const void* subsystem) const;
};

/// owns every recovery tail scheduled on its own and the command each runs as,
/// and frees both once the tail has ended, however it ended. A tail the
/// scheduler does not take, such as one whose recovery cannot run disabled
/// while the robot is, ends its recovery as interrupted.
class TailOwner final {
public:
    /// the scheduler command one tail runs as: its handle, and what keeps it alive.
    struct TailCommand {
        CommandHandle handle = nullptr;
        std::shared_ptr<void> keep;
    };
    using MakeCommand = std::function<TailCommand(RecoveryTail&, TailOwner&)>;

    TailOwner(SchedulerBackend& backend, MakeCommand make);
    TailOwner(const TailOwner&) = delete;
    TailOwner& operator=(const TailOwner&) = delete;

    /// schedule `tail` as a command of its own. Returns whether the scheduler took it.
    bool schedule(std::unique_ptr<RecoveryTail> tail);
    /// the command `tail` runs as has ended; the tail is freed at the next `reap`.
    void ended(const RecoveryTail& tail);
    /// free every tail that has ended and is no longer scheduled, and settle
    /// the owners that handed off, except one scheduled again since, which
    /// settles at the first reap after it ends. Called where no tail command is
    /// running and the scheduler has finished ending every owner, as at the top
    /// of a scheduler loop.
    void reap();
    /// how many tails are held, running or waiting to be freed.
    std::size_t alive() const { return tails_.size(); }
    /// the tail `command` runs, or nullptr when it is not a tail's command.
    const RecoveryTail* tail_of(CommandHandle command) const;
    /// an owner handed recoveries off as it ended: from the next `reap` on, it
    /// holds every subsystem it requires again.
    void settle_later(std::weak_ptr<SchedulerIdentity> identity);
    /// drop every tail without ending it; for a test that has already cleared
    /// the scheduler.
    void clear_for_testing() { tails_.clear(); }

private:
    struct Entry {
        std::unique_ptr<RecoveryTail> tail;
        TailCommand command;
        bool ended = false;
    };

    SchedulerBackend& backend_;
    MakeCommand make_;
    std::vector<Entry> tails_;
    std::vector<std::weak_ptr<SchedulerIdentity>> handing_off_;
};

/// the port a route or an auto uses over `backend`. `identity` answers whether
/// the owner runs directly: only when the scheduler runs the owner itself, or
/// Tempo's direct-schedule wrapper for it. Without an identity the owner never
/// does. Without `tails` it has nothing to hand recoveries to and runs them to
/// the end. A tail the scheduler takes records its subsystems as released.
SchedulerPort make_scheduler_port(SchedulerBackend& backend,
                                  std::shared_ptr<SchedulerIdentity> identity,
                                  TailOwner* tails);

/// the scheduler-facing half of a command that may hand recoveries to tails:
/// the root a Setlist hands out, and a route scheduled on its own. When its
/// step finishes with recoveries still running and the scheduler runs it
/// directly, it reports finished with `handing_off` set; ending, the step hands
/// each recovery to a tail, and each tail the scheduler takes its subsystems
/// from the owner, which yields them (`yields`) and does not release them
/// (`released`). The scheduler then frees the owner's other subsystems, the
/// drivetrain first among them, before it gives free subsystems to their
/// default commands. The hand-off settles at the top of the next loop; the
/// owner scheduled again before then does not start, prints a console line and
/// ends at once, since it would not hold the subsystems its tails took.
class HandOffCommand final {
public:
    /// `name` is what the console calls the owner.
    HandOffCommand(std::unique_ptr<RouteStep> step, std::shared_ptr<SchedulerIdentity> identity,
                   std::string name = {});

    /// `self` is the command the scheduler knows this one as.
    void initialize(CommandHandle self);
    void execute() {
        if (!refused_) step_->execute();
    }
    bool is_finished();
    void end(bool interrupted);

    /// whether the owner lets a tail take a subsystem it holds, the way a
    /// command that allows interruption does.
    bool yields() const { return identity_->handing_off; }
    /// whether `subsystem` went to a tail as the owner ended, so the scheduler
    /// must not release it.
    bool released(const void* subsystem) const {
        return identity_->handing_off && identity_->was_released(subsystem);
    }

    RouteStep& step() { return *step_; }
    const RouteStep& step() const { return *step_; }
    const std::shared_ptr<SchedulerIdentity>& identity() const { return identity_; }

private:
    std::unique_ptr<RouteStep> step_;
    std::shared_ptr<SchedulerIdentity> identity_;
    std::string name_;
    // this start came before the last hand-off settled, so the step never started.
    bool refused_ = false;
};

}  // namespace tempo::detail
