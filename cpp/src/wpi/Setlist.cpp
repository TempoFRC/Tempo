#include "tempo/wpi/Setlist.h"

#include <algorithm>
#include <atomic>
#include <cstdint>
#include <exception>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "tempo/wpi/WpiCompat.h"

#include "tempo/Composer.h"
#include "../internal/AllianceSource.h"
#include "../internal/AutoRegistry.h"
#include "../internal/AutoRun.h"
#include "../internal/CalibrationAccess.h"
#include "../internal/CommandOps.h"
#include "../internal/ComposerAccess.h"
#include "../internal/ConsoleLines.h"
#include "../internal/DirectRuns.h"
#include "../internal/DirectScheduler.h"
#include "../internal/NativeHooks.h"
#include "../internal/PlanningMode.h"
#include "../internal/RouteSteps.h"
#include "../internal/SchedulerCore.h"
#include "../internal/SetlistAccess.h"
#include "../internal/TreeAssembly.h"
#include "internal/AutoOptions.h"
#include "internal/DirectCommandRetention.h"
#include "internal/RouteIo.h"
#include "internal/WpiCommandOps.h"
#include "internal/LoopPriorityCheck.h"
#include "internal/WpilibVersionCheck.h"
#include "internal/WpiScheduler.h"

namespace tempo::wpi {
namespace {

// a Setlist waits on any WPILib time unit, and a bare number does not compile.
static_assert(detail::SetlistTime<wpilib::units::second_t>);
static_assert(detail::SetlistTime<wpilib::units::millisecond_t>);
static_assert(!detail::SetlistTime<double>);

using Access = detail::SetlistAccess;

class WpiCommandDefinition final {
public:
    explicit WpiCommandDefinition(wpilib::commands::CommandPtr&& command)
        : command_(std::move(command)) {}
    wpilib::commands::Command& command() const { return *command_.get(); }

private:
    mutable wpilib::commands::CommandPtr command_;
};

/// a native step, run fresh as part of the auto's tree through `CommandLeafCore`.
class DelegatingCommand final
    : public wpilib::commands::CommandHelper<wpilib::commands::Command, DelegatingCommand> {
public:
    DelegatingCommand(std::shared_ptr<const WpiCommandDefinition> definition,
                      std::shared_ptr<detail::AutoRun> run, bool drives, detail::CommandOps ops)
        : definition_(std::move(definition)),
          leaf_(std::make_unique<detail::CommandLeafCore>(&definition_->command(), drives,
                                                          std::move(run), std::move(ops))) {
        AddRequirements(definition_->command().GetRequirements());
        SetName(definition_->command().GetName());
    }
    void Initialize() override { leaf_->initialize(); }
    void Execute() override { leaf_->execute(); }
    bool IsFinished() override { return leaf_->is_finished(); }
    void End(bool interrupted) override { leaf_->end(interrupted); }
    bool RunsWhenDisabled() const override { return definition_->command().RunsWhenDisabled(); }
    InterruptionBehavior GetInterruptionBehavior() const override {
        return definition_->command().GetInterruptionBehavior();
    }

private:
    std::shared_ptr<const WpiCommandDefinition> definition_;
    std::unique_ptr<detail::CommandLeafCore> leaf_;
};

/// a native hook run as a step of the auto's tree through `CommandLeafCore`. It
/// requires nothing.
class NativeStepCommand final
    : public wpilib::commands::CommandHelper<wpilib::commands::Command, NativeStepCommand> {
public:
    NativeStepCommand(std::shared_ptr<const void> hook, CommandHandle handle, std::string name,
                      std::shared_ptr<detail::AutoRun> run, detail::CommandOps ops)
        : hook_(std::move(hook)),
          leaf_(std::make_unique<detail::CommandLeafCore>(handle, false, std::move(run),
                                                          std::move(ops))) {
        SetName(name);
    }
    void Initialize() override { leaf_->initialize(); }
    void Execute() override { leaf_->execute(); }
    bool IsFinished() override { return leaf_->is_finished(); }
    void End(bool interrupted) override { leaf_->end(interrupted); }

private:
    std::shared_ptr<const void> hook_;
    std::unique_ptr<detail::CommandLeafCore> leaf_;
};

/// a step compiled for one run of an auto over a core `RouteStep`: a route,
/// which decides as its drive starts whether it is the auto's first, or a
/// branch, which holds what both of its sides require.
class RouteStepCommand final
    : public wpilib::commands::CommandHelper<wpilib::commands::Command, RouteStepCommand> {
public:
    RouteStepCommand(std::unique_ptr<detail::RouteStep> step,
                     const std::vector<wpilib::commands::Subsystem*>& requirements)
        : step_(std::move(step)) {
        for (wpilib::commands::Subsystem* requirement : requirements) {
            AddRequirements(requirement);
        }
    }
    void Initialize() override { step_->initialize(); }
    void Execute() override { step_->execute(); }
    bool IsFinished() override { return step_->is_finished(); }
    void End(bool interrupted) override { step_->end(interrupted); }

private:
    std::unique_ptr<detail::RouteStep> step_;
};

/// a command running an auto or a calibration. With no drivetrain subsystem the
/// scheduler keeps nothing off the drivetrain, so a run records itself here from
/// its start to its end, and the next run ends it. Only starts and ends touch
/// the record; a loop reads nothing of it.
class DriveRun {
public:
    /// another run is taking over: end this one. Called under `g_mutex`.
    virtual void give_way() = 0;

protected:
    DriveRun() = default;
    DriveRun(const DriveRun&) {}
    DriveRun& operator=(const DriveRun&) { return *this; }
    ~DriveRun();

private:
    friend void take_drive(DriveRun& run, const void* work, bool drives, bool top_level);
    friend void leave_drive(DriveRun& run) noexcept;
    bool live_ = false;
};

/// `run` is starting on `work`, a frozen Setlist or a calibration's step: end
/// every other run of `work`. A run the scheduler holds itself, or an option,
/// that `drives` also ends every other run that drives, on a drivetrain bound
/// without a subsystem. One inside a larger command leaves those alone, since
/// that command may be the auto it is a step of.
void take_drive(DriveRun& run, const void* work, bool drives, bool top_level);
/// `run` has ended or given way.
void leave_drive(DriveRun& run) noexcept;

/// a step robot code runs on its own, such as a calibration routine, shared by
/// every command made for it: it requires the drivetrain and ends with it
/// when the robot is disabled. One run of the step is live at a time: a command
/// that loses it is cancelled, or inside a group finishes so the group goes on.
class SharedStepCommand final
    : public wpilib::commands::CommandHelper<wpilib::commands::Command, SharedStepCommand>,
      private DriveRun {
public:
    SharedStepCommand(std::shared_ptr<detail::RouteStep> step, const std::string& name,
                      const std::vector<wpilib::commands::Subsystem*>& requirements)
        : step_(std::move(step)) {
        for (wpilib::commands::Subsystem* requirement : requirements) {
            AddRequirements(requirement);
        }
        SetName(name);
    }
    void Initialize() override {
        take_drive(*this, step_.get(), true, IsScheduled());
        running_ = true;
        holds_step_ = true;
        step_->initialize();
    }
    void Execute() override {
        if (holds_step_) step_->execute();
    }
    bool IsFinished() override { return holds_step_ ? step_->is_finished() : running_; }
    void End(bool interrupted) override {
        leave_drive(*this);
        running_ = false;
        if (std::exchange(holds_step_, false)) step_->end(interrupted);
    }
    void give_way() override {
        if (IsScheduled()) {
            Cancel();
        } else if (std::exchange(holds_step_, false)) {
            step_->end(true);
        }
    }

private:
    std::shared_ptr<detail::RouteStep> step_;
    // from this command's start to its end, and while the step is still its own.
    bool running_ = false;
    bool holds_step_ = false;
};

/// a route run on its own, through `detail::HandOffCommand`: when the route ends
/// with recoveries still running and the scheduler runs it directly, each goes
/// on in its own tail.
class DirectRouteCommand final
    : public wpilib::commands::CommandHelper<wpilib::commands::Command, DirectRouteCommand> {
public:
    DirectRouteCommand(std::unique_ptr<detail::RouteStep> step,
                       const std::vector<wpilib::commands::Subsystem*>& requirements,
                       std::shared_ptr<detail::SchedulerIdentity> identity)
        : owner_(std::move(step), std::move(identity), "TempoCommand") {
        for (wpilib::commands::Subsystem* requirement : requirements) {
            AddRequirements(requirement);
        }
        SetName("TempoCommand");
    }
    void Initialize() override { owner_.initialize(this); }
    void Execute() override { owner_.execute(); }
    bool IsFinished() override { return owner_.is_finished(); }
    void End(bool interrupted) override { owner_.end(interrupted); }
    internal::RequirementSet GetRequirements() const override {
        return internal::held_requirements(Command::GetRequirements(), owner_.identity().get());
    }

private:
    detail::HandOffCommand owner_;
};

/// a node of a Setlist's compiled tree. Each is built in place and handed
/// along as a `unique_ptr`: WPILib records a stack trace on every `CommandPtr`
/// move and on every command a group or wrapper composes, and on a roboRIO
/// each of those costs milliseconds.
using TreeCommand = std::unique_ptr<wpilib::commands::Command>;

/// a compiled WPILib tree, driven as the root's step.
class CommandStep final : public detail::RouteStep {
public:
    explicit CommandStep(TreeCommand command) : command_(std::move(command)) {}
    void initialize() override { command_->Initialize(); }
    void execute() override { command_->Execute(); }
    bool is_finished() override { return command_->IsFinished(); }
    void end(bool interrupted) override { command_->End(interrupted); }

private:
    TreeCommand command_;
};

/// `inner`, then `actions` in order as it ends, however it ends: what
/// `CommandPtr::FinallyDo` builds, taking `inner` as a `unique_ptr`. Like
/// WPILib's wrapper it marks `inner` composed, so the scheduler refuses it
/// on its own.
class FinallyCommand final
    : public wpilib::commands::CommandHelper<wpilib::commands::Command, FinallyCommand> {
public:
    FinallyCommand(TreeCommand inner, std::vector<std::function<void()>> actions)
        : inner_(std::move(inner)), actions_(std::move(actions)) {
        inner_->SetComposed(true);
        SetName(inner_->GetName());
    }
    void Initialize() override { inner_->Initialize(); }
    void Execute() override { inner_->Execute(); }
    bool IsFinished() override { return inner_->IsFinished(); }
    void End(bool interrupted) override {
        inner_->End(interrupted);
        // every action runs, and the first error leaves once they have.
        std::exception_ptr failure;
        for (const auto& action : actions_) {
            try { action(); } catch (...) { if (!failure) failure = std::current_exception(); }
        }
        if (failure) std::rethrow_exception(failure);
    }
    bool RunsWhenDisabled() const override { return inner_->RunsWhenDisabled(); }
    InterruptionBehavior GetInterruptionBehavior() const override {
        return inner_->GetInterruptionBehavior();
    }
    internal::RequirementSet GetRequirements() const override { return inner_->GetRequirements(); }

private:
    TreeCommand inner_;
    std::vector<std::function<void()>> actions_;
};

std::recursive_mutex g_mutex;
wpilib::commands::Requirements g_requirements;
Setlist::PoseGetter g_pose_getter;
Setlist::PoseSetter g_pose_setter;
Setlist::VelocityRunner g_velocity_runner;
std::shared_ptr<std::optional<detail::RobotSpeeds>> g_output_history =
    std::make_shared<std::optional<detail::RobotSpeeds>>();
Setlist::SpeedsGetter g_robot_relative_speeds;
bool g_configured = false;

struct ActiveCommand {
    const void* definition;
    std::shared_ptr<internal::DirectCommandLifecycle> lifecycle;
    std::unique_ptr<wpilib::commands::Command> command;
    std::uint64_t sequence;
};
// this and the cached roots below own WPILib commands, and are never destroyed.
// A WPILib command removes itself from wpi::SendableRegistry as it is
// destroyed, and the registry is a function-local static built after these
// globals, so static destruction has torn down its mutex by the time a global
// holding a command would free it: the lock never returns and the process
// hangs at exit.
std::vector<std::shared_ptr<ActiveCommand>>& g_active =
    *new std::vector<std::shared_ptr<ActiveCommand>>();
std::uint64_t g_next_active_sequence = 0;
internal::DirectCommandRecoveryStats g_recovery_stats;
internal::DirectCommandCancelTrace g_cancel_trace;

/// the runs under way, each with what it runs and whether it drives. Never
/// destroyed, like `g_active`, since a command can be freed at exit. Its lock is
/// taken last and held over no call into a run.
struct LiveRuns {
    struct Run {
        DriveRun* run;
        const void* work;
        bool drives;
    };
    std::mutex mutex;
    std::vector<Run> runs;
};

LiveRuns& live_runs() {
    static LiveRuns* made = new LiveRuns();
    return *made;
}

DriveRun::~DriveRun() { leave_drive(*this); }

void leave_drive(DriveRun& run) noexcept {
    if (!std::exchange(run.live_, false)) return;
    LiveRuns& live = live_runs();
    std::scoped_lock lock(live.mutex);
    std::erase_if(live.runs, [&run](const LiveRuns::Run& each) { return each.run == &run; });
}

/// say why a run failed as it gave way, from its handler: the run taking over
/// goes on.
void say_give_way_failed() {
    std::string why = "an unknown exception";
    try {
        throw;
    } catch (const std::exception& failure) {
        why = failure.what();
    } catch (...) {
    }
    ::tempo::detail::console_fatal("[Tempo] a run that gave way failed as it ended: " + why);
}

/// end every run but `keep` that runs `work`, and with `every` each that drives.
/// A run failing as it ends does not stop the one taking over.
void end_runs_beside(const DriveRun* keep, const void* work, bool every) {
    for (;;) {
        DriveRun* other = nullptr;
        {
            LiveRuns& live = live_runs();
            std::scoped_lock lock(live.mutex);
            for (const LiveRuns::Run& each : live.runs) {
                if (each.run != keep && (each.work == work || (every && each.drives))) {
                    other = each.run;
                    break;
                }
            }
        }
        if (other == nullptr) return;
        leave_drive(*other);
        try {
            other->give_way();
        } catch (...) {
            say_give_way_failed();
        }
    }
}

void take_drive(DriveRun& run, const void* work, bool drives, bool top_level) {
    std::scoped_lock lock(g_mutex);
    const bool direct_runs = !detail::starts_scheduled();
    const bool every = direct_runs && drives && top_level;
    end_runs_beside(&run, work, every);
    if (direct_runs) {
        try {
            detail::end_direct_runs(work, every);
        } catch (...) {
            say_give_way_failed();
        }
    }
    leave_drive(run);
    run.live_ = true;
    LiveRuns& live = live_runs();
    std::scoped_lock live_lock(live.mutex);
    live.runs.push_back({&run, work, drives});
}

void reap_all(std::optional<std::uint64_t> sequence_boundary = std::nullopt);
void request_reaper_recovery();

/// what runs at the top of every scheduler loop, before the reaper frees anything.
std::vector<std::function<void()>>& loop_start_actions() {
    static std::vector<std::function<void()>> actions;
    return actions;
}

/// free the cached roots let go of, on the robot loop.
void free_parked();

class RetentionReaperSubsystem final : public wpilib::commands::Subsystem {
public:
    void Periodic() override {
        // the scheduler runs every subsystem's Periodic first in each loop,
        // before it polls bindings or runs commands.
        for (const auto& action : loop_start_actions()) action();
        reap_all();
        free_parked();
        // the top of the loop: no tail command runs and every owner that
        // handed off last loop has been ended.
        internal::tail_owner().reap();
    }
};

RetentionReaperSubsystem& retention_reaper() {
    static RetentionReaperSubsystem reaper;
    return reaper;
}

/// register the reaper whether or not the scheduler already has it. frc2 prints
/// a warning for a subsystem registered twice, so it is unregistered first; a
/// scheduler told to unregister every subsystem gets it back this way.
void register_reaper() {
    auto& scheduler = wpilib::commands::CommandScheduler::GetInstance();
    scheduler.UnregisterSubsystem(&retention_reaper());
    scheduler.RegisterSubsystem(&retention_reaper());
}

class RecoveryCommand final
    : public wpilib::commands::CommandHelper<wpilib::commands::Command, RecoveryCommand> {
public:
    void Execute() override {
        register_reaper();
        std::scoped_lock lock(g_mutex);
        ++g_recovery_stats.execute_count;
    }
    bool IsFinished() override { return true; }
    void End(bool interrupted) override {
        {
            std::scoped_lock lock(g_mutex);
            if (interrupted) {
                ++g_recovery_stats.interrupted_end_count;
                if (g_cancel_trace.size < g_cancel_trace.events.size()) {
                    g_cancel_trace.events[g_cancel_trace.size++] =
                        internal::DirectCommandCancelTraceEvent::Recovery;
                }
            } else {
                ++g_recovery_stats.natural_end_count;
            }
        }
        if (interrupted) {
            request_reaper_recovery();
        }
    }
    bool RunsWhenDisabled() const override { return true; }
};

RecoveryCommand& recovery_command() {
    static RecoveryCommand command;
    return command;
}

void request_reaper_recovery() {
    wpilib::commands::CommandScheduler::GetInstance().Schedule(&recovery_command());
}

class LifecycleCommand final
    : public wpilib::commands::CommandHelper<wpilib::commands::Command, LifecycleCommand>,
      private DriveRun {
public:
    LifecycleCommand(std::unique_ptr<wpilib::commands::Command> command,
                     std::shared_ptr<internal::DirectCommandLifecycle> lifecycle,
                     std::shared_ptr<detail::SchedulerIdentity> identity, const void* work,
                     bool drives)
        : command_(std::move(command)), lifecycle_(std::move(lifecycle)),
          identity_(std::move(identity)), work_(work), drives_(drives) {
        AddRequirements(command_->GetRequirements());
        SetName(command_->GetName());
    }
    void Initialize() override {
        request_reaper_recovery();
        take_drive(*this, work_, drives_, true);
        {
            std::scoped_lock lock(g_mutex);
            if (lifecycle_->state == internal::DirectCommandState::Pending) {
                lifecycle_->state = internal::DirectCommandState::ObservedScheduled;
            }
        }
        // the scheduler runs this wrapper for the command inside, which asks
        // after it to learn whether it runs directly.
        if (identity_) identity_->wrapper = this;
        command_->Initialize();
    }
    void Execute() override { command_->Execute(); }
    bool IsFinished() override { return command_->IsFinished(); }
    void End(bool interrupted) override {
        leave_drive(*this);
        command_->End(interrupted);
        {
            std::scoped_lock lock(g_mutex);
            lifecycle_->state = internal::DirectCommandState::Completed;
            if (interrupted && g_cancel_trace.size < g_cancel_trace.events.size()) {
                g_cancel_trace.events[g_cancel_trace.size++] =
                    internal::DirectCommandCancelTraceEvent::Lifecycle;
            }
        }
        request_reaper_recovery();
    }
    bool RunsWhenDisabled() const override {
        return command_->RunsWhenDisabled();
    }
    InterruptionBehavior GetInterruptionBehavior() const override {
        return command_->GetInterruptionBehavior();
    }
    internal::RequirementSet GetRequirements() const override {
        return internal::held_requirements(Command::GetRequirements(), identity_.get());
    }
    void give_way() override { Cancel(); }

private:
    std::unique_ptr<wpilib::commands::Command> command_;
    std::shared_ptr<internal::DirectCommandLifecycle> lifecycle_;
    std::shared_ptr<detail::SchedulerIdentity> identity_;
    // the frozen Setlist this runs, and whether it drives.
    const void* work_;
    bool drives_;
};

void reap_all(std::optional<std::uint64_t> sequence_boundary) {
    std::scoped_lock lock(g_mutex);
    auto& scheduler = wpilib::commands::CommandScheduler::GetInstance();
    // Snapshot the generation at the beginning of this scheduler boundary so a
    // raw request created later in the same Run cannot be rejected from its
    // transiently-unscheduled Pending state.
    const std::uint64_t boundary =
        sequence_boundary.value_or(g_next_active_sequence);
    for (const auto& active : g_active) {
        if (active->sequence > boundary) continue;
        const bool scheduled = scheduler.IsScheduled(active->command.get());
        if (active->lifecycle->state == internal::DirectCommandState::Pending) {
            active->lifecycle->state =
                scheduled ? internal::DirectCommandState::ObservedScheduled
                          : internal::DirectCommandState::Rejected;
        } else if (active->lifecycle->state ==
                       internal::DirectCommandState::CancelRequested &&
                   !scheduled) {
            active->lifecycle->state = internal::DirectCommandState::Completed;
        }
    }

    g_active.erase(std::remove_if(g_active.begin(), g_active.end(),
        [boundary](const auto& active) {
            return active->sequence <= boundary &&
                   (active->lifecycle->state ==
                        internal::DirectCommandState::Completed ||
                    active->lifecycle->state ==
                        internal::DirectCommandState::Rejected);
        }), g_active.end());
}

void require_configured() {
    if (!g_configured) {
        throw std::logic_error(tempo::detail::kSetlistUnconfigured);
    }
}

std::vector<wpilib::commands::Subsystem*> drive_subsystems() {
    std::vector<wpilib::commands::Subsystem*> drive;
    for (wpilib::commands::Subsystem* requirement : g_requirements) drive.push_back(requirement);
    return drive;
}

detail::RouteIo shared_route_io() {
    auto io = internal::route_io(g_pose_getter, g_pose_setter, g_velocity_runner,
                                g_robot_relative_speeds);
    io.last_output = g_output_history;
    return io;
}

/// the drivetrain plus every subsystem the route's hook commands require
/// (`hook_requirements`): the hooks run as part of the route command.
std::vector<wpilib::commands::Subsystem*> route_requirements(
        const std::vector<const void*>& hook_requirements) {
    std::vector<wpilib::commands::Subsystem*> requirements = drive_subsystems();
    for (const void* token : hook_requirements) {
        auto* requirement = const_cast<wpilib::commands::Subsystem*>(
            static_cast<const wpilib::commands::Subsystem*>(token));
        if (std::find(requirements.begin(), requirements.end(), requirement) ==
            requirements.end()) {
            requirements.push_back(requirement);
        }
    }
    return requirements;
}

/// WPILib commands for each kind of node of a Setlist's tree, each made in
/// place. The groups are WPILib's own, which mark each member composed.
detail::TreeParts<TreeCommand> wpilib_tree_parts(const detail::CommandOps& ops) {
    using Kind = Access::NodeKind;
    detail::TreeParts<TreeCommand> parts;
    parts.route = [](std::unique_ptr<detail::RouteStep> step,
                     const std::vector<const void*>& hook_requirements) -> TreeCommand {
        return std::make_unique<RouteStepCommand>(std::move(step),
                                                  route_requirements(hook_requirements));
    };
    parts.leaf = [ops](const detail::OpaqueRunnable& opaque,
                       const std::shared_ptr<detail::AutoRun>& run) -> TreeCommand {
        CommandHandle handle = const_cast<void*>(opaque.identity);
        if (detail::is_native_hook(handle)) {
            return std::make_unique<NativeStepCommand>(opaque.definition, handle, opaque.name,
                                                       run, ops);
        }
        auto definition = std::static_pointer_cast<const WpiCommandDefinition>(opaque.definition);
        if (!definition) throw std::logic_error("unsupported optional-adapter command token");
        return std::make_unique<DelegatingCommand>(std::move(definition), run,
                                                   opaque.drive_owning.value_or(false), ops);
    };
    parts.wait = [](double seconds) -> TreeCommand {
        return std::make_unique<wpilib::commands::WaitCommand>(wpilib::units::second_t{seconds});
    };
    parts.group = [](Kind kind, std::vector<TreeCommand> children) -> TreeCommand {
        if (kind == Kind::Parallel) {
            return std::make_unique<wpilib::commands::ParallelCommandGroup>(std::move(children));
        }
        if (kind == Kind::Race) {
            return std::make_unique<wpilib::commands::ParallelRaceGroup>(std::move(children));
        }
        if (kind == Kind::Deadline) {
            TreeCommand deadline = std::move(children.front());
            children.erase(children.begin());
            return std::make_unique<wpilib::commands::ParallelDeadlineGroup>(std::move(deadline),
                                                                            std::move(children));
        }
        return std::make_unique<wpilib::commands::SequentialCommandGroup>(std::move(children));
    };
    // a branch holds the requirements of both of its sides.
    parts.branch = [](std::function<bool()> check, TreeCommand yes,
                      std::optional<TreeCommand> no,
                      const std::shared_ptr<detail::AutoRun>& run) -> TreeCommand {
        std::vector<wpilib::commands::Subsystem*> requirements;
        auto require = [&requirements](const TreeCommand& side) {
            for (wpilib::commands::Subsystem* requirement : side->GetRequirements()) {
                if (std::find(requirements.begin(), requirements.end(), requirement) ==
                    requirements.end()) {
                    requirements.push_back(requirement);
                }
            }
        };
        require(yes);
        if (no) require(*no);
        std::unique_ptr<detail::RouteStep> no_step;
        if (no) no_step = std::make_unique<CommandStep>(std::move(*no));
        auto branch = std::make_unique<detail::BranchCore>(
            std::move(check), std::make_unique<CommandStep>(std::move(yes)),
            std::move(no_step), run);
        return std::make_unique<RouteStepCommand>(std::move(branch), requirements);
    };
    parts.finally_do = [](TreeCommand inner,
                          std::vector<std::function<void()>> actions) -> TreeCommand {
        return std::make_unique<FinallyCommand>(std::move(inner), std::move(actions));
    };
    return parts;
}

/// a fresh tree, a fresh run of the auto it belongs to, and its route commands.
detail::RootRunCore::Compiled compile_definition(
        const std::shared_ptr<const Access::Definition>& definition) {
    const detail::CommandOps ops = internal::wpilib_command_ops(drive_subsystems());
    auto assembled = detail::assemble_tree(*definition, ops, shared_route_io,
                                           wpilib_tree_parts(ops), true);
    return {std::make_unique<CommandStep>(std::move(assembled.tree)),
            std::move(assembled.run), std::move(assembled.routes),
            std::move(assembled.finally_actions)};
}

/// counts the Setlist root commands alive, for tests of who frees them.
std::atomic<std::size_t> g_live_roots{0};

struct LiveRoot {
    LiveRoot() { ++g_live_roots; }
    LiveRoot(const LiveRoot&) { ++g_live_roots; }
    LiveRoot(LiveRoot&&) noexcept { ++g_live_roots; }
    LiveRoot& operator=(const LiveRoot&) = default;
    LiveRoot& operator=(LiveRoot&&) noexcept = default;
    ~LiveRoot() { --g_live_roots; }
};

/// the scheduled root pre-planning warms for `target`'s auto, or nullptr while
/// there is none.
detail::RootRunCore* warmed_root(const std::shared_ptr<detail::DirectAuto>& target);

/// the command a Setlist hands out, named after the Setlist, over
/// `RootRunCore` through `detail::HandOffCommand`: each initialize compiles a
/// fresh tree and a fresh run, or runs the one a warmup compiled, and when the
/// tree finishes with recoveries still running and the scheduler runs this
/// command directly, each goes on in its own tail. Inside a larger command, a
/// decorator included, the root runs them to the end.
class FreshRootCommand final
    : public wpilib::commands::CommandHelper<wpilib::commands::Command, FreshRootCommand>,
      public Warmable {
public:
    FreshRootCommand(std::shared_ptr<const Access::Definition> definition,
                     std::shared_ptr<detail::SchedulerIdentity> identity =
                         std::make_shared<detail::SchedulerIdentity>())
        : definition_(std::move(definition)),
          owner_(std::make_unique<detail::RootRunCore>(
                     [definition = definition_] { return compile_definition(definition); },
                     [] { return wpilib::timestamp_seconds(); },
                     detail::make_scheduler_port(internal::scheduler_backend(), identity,
                                                 &internal::tail_owner())),
                 identity, Access::name(*definition_)) {
        SetName(Access::name(*definition_));
        const auto& metadata = Access::metadata(*definition_);
        if (Access::requirements(metadata)) {
            std::vector<wpilib::commands::Subsystem*> requirements;
            for (const void* requirement : *Access::requirements(metadata)) {
                if (requirement == detail::SetlistAccess::drive_requirement_token()) {
                    for (wpilib::commands::Subsystem* drive : g_requirements) {
                        requirements.push_back(drive);
                    }
                } else {
                    requirements.push_back(const_cast<wpilib::commands::Subsystem*>(
                        static_cast<const wpilib::commands::Subsystem*>(requirement)));
                }
            }
            for (wpilib::commands::Subsystem* requirement : requirements) {
                AddRequirements(requirement);
            }
        }
    }
    bool RunsWhenDisabled() const override {
        return Access::runs_when_disabled(Access::metadata(*definition_));
    }
    InterruptionBehavior GetInterruptionBehavior() const override {
        // ending with recoveries handed off, the root lets their tails take
        // their subsystems from it.
        return !owner_.yields() && Access::interruption(Access::metadata(*definition_)) ==
                                       detail::InterruptionBehavior::CancelIncoming
                   ? wpilib::interruption_cancel_incoming<InterruptionBehavior>()
                   : wpilib::interruption_cancel_self<InterruptionBehavior>();
    }
    internal::RequirementSet GetRequirements() const override {
        return internal::held_requirements(Command::GetRequirements(), owner_.identity().get());
    }
    void Initialize() override {
        // the auto this root runs: the one robot code made it for, else the
        // one its Setlist keeps
        std::shared_ptr<detail::DirectAuto> own = warm_source_.lock();
        if (!own) own = detail::direct_auto_of(definition_.get());
        if (own) {
            detail::RootRunCore* source = warmed_root(own);
            const bool adopted = source != nullptr && root().adopt_warmed(*source);
            // bound without its subsystem, pre-planning warms the root
            // Tempo::update() runs, whose routes hand theirs over
            if (!adopted) {
                if (detail::RootRunCore* direct = detail::made_direct_root(*own)) {
                    root().take_route_warmups(*direct);
                }
            }
        }
        owner_.initialize(this);
    }
    /// take over what pre-planning warmed for `target`'s auto when this root
    /// starts unwarmed: a command robot code made for an auto.
    void warm_from(std::weak_ptr<detail::DirectAuto> target) { warm_source_ = std::move(target); }
    void Execute() override { owner_.execute(); }
    bool IsFinished() override { return owner_.is_finished(); }
    void End(bool interrupted) override { owner_.end(interrupted); }
    void Warmup() override {
        if (IsScheduled()) return;
        static_cast<detail::RootRunCore&>(owner_.step()).warmup_selected();
    }
    WarmProgress warm_progress() const override {
        const detail::WarmCounts counts =
            static_cast<const detail::RootRunCore&>(owner_.step()).warm_progress();
        return {counts.plans_landed, counts.plans_asked, counts.ready};
    }
    /// the core root this command runs, which pre-planning warms and pins.
    detail::RootRunCore& root() { return static_cast<detail::RootRunCore&>(owner_.step()); }
    /// the next run goes through `wrapper`, the command the scheduler is asked
    /// after to learn whether this root runs directly.
    void run_under(wpilib::commands::Command* wrapper) { owner_.identity()->wrapper = wrapper; }
    /// whether this root's auto has a route, and so drives the drivetrain.
    bool drives() const { return Access::route_bearing(Access::metadata(*definition_)); }

private:
    std::shared_ptr<const Access::Definition> definition_;
    detail::HandOffCommand owner_;
    LiveRoot live_;
    // the auto whose warmed root this one takes over as it starts; empty for
    // the root pre-planning warms.
    std::weak_ptr<detail::DirectAuto> warm_source_;
};

/// what a direct schedule runs, and the identity its wrapper records itself in.
struct DirectRunnable {
    std::unique_ptr<wpilib::commands::Command> command;
    std::shared_ptr<detail::SchedulerIdentity> identity;
};

DirectRunnable compile_runnable(
        const std::shared_ptr<const void>& runnable, detail::RunnableKind kind,
        detail::OccurrenceResetPolicy reset_policy) {
    auto identity = std::make_shared<detail::SchedulerIdentity>();
    if (kind == detail::RunnableKind::Composer) {
        // a route run on its own keeps its own run for the recoveries it
        // starts; the scheduler runs it directly, so recoveries still running
        // when the route ends go to their tails.
        const detail::CommandOps ops = internal::wpilib_command_ops(drive_subsystems());
        detail::HookPolicy hooks;
        hooks.scheduler = detail::make_scheduler_port(internal::scheduler_backend(), identity,
                                                      &internal::tail_owner());
        auto core = std::make_unique<detail::RouteCommandCore>(
            [runnable, reset_policy] {
                return detail::ComposerAccess::new_runtime(runnable, reset_policy);
            },
            shared_route_io(), ops, std::move(hooks));
        auto requirements = route_requirements(detail::route_hook_requirements(runnable, ops));
        return {std::make_unique<DirectRouteCommand>(std::move(core), requirements, identity),
                identity};
    }
    return {std::make_unique<FreshRootCommand>(Access::definition(runnable), identity), identity};
}

/// the one scheduled root of a Setlist, by its definition: each schedule()
/// runs it again, and on a robot whose drivetrain is bound to a subsystem it is
/// also the command start() schedules and pre-planning warms. Each run compiles
/// a fresh tree.
struct CachedRoot {
    std::shared_ptr<ActiveCommand> active;
    FreshRootCommand* root;
};
// never destroyed, like g_active: a cached root's commands outlive the
// registry they would remove themselves from at exit.
std::vector<std::pair<const void*, std::shared_ptr<CachedRoot>>>& g_roots =
    *new std::vector<std::pair<const void*, std::shared_ptr<CachedRoot>>>();
// cached roots let go of, freed on the robot loop: a WPILib command cancels
// itself with the scheduler as it is destroyed, and the thread freeing the
// state a step froze may be a helper.
std::vector<std::shared_ptr<CachedRoot>>& g_parked =
    *new std::vector<std::shared_ptr<CachedRoot>>();

/// free the parked roots, on the robot loop.
void free_parked() {
    std::vector<std::shared_ptr<CachedRoot>> parked;
    {
        std::scoped_lock lock(g_mutex);
        parked.swap(g_parked);
    }
}

/// `definition`'s cached scheduled root, made on first use. Called under `g_mutex`.
std::shared_ptr<CachedRoot> cached_root(const std::shared_ptr<const void>& definition) {
    for (const auto& [known, cached] : g_roots) {
        if (known == definition.get()) return cached;
    }
    auto identity = std::make_shared<detail::SchedulerIdentity>();
    auto inner = std::make_unique<FreshRootCommand>(Access::definition(definition), identity);
    FreshRootCommand* root = inner.get();
    auto lifecycle = std::make_shared<internal::DirectCommandLifecycle>();
    lifecycle->state = internal::DirectCommandState::Completed;
    const bool drives = root->drives();
    auto command = std::make_unique<LifecycleCommand>(std::move(inner), lifecycle,
                                                      std::move(identity), definition.get(),
                                                      drives);
    auto cached = std::make_shared<CachedRoot>(CachedRoot{
        std::make_shared<ActiveCommand>(
            ActiveCommand{definition.get(), std::move(lifecycle), std::move(command), 0}),
        root});
    g_roots.emplace_back(definition.get(), cached);
    return cached;
}

detail::RootRunCore* warmed_root(const std::shared_ptr<detail::DirectAuto>& held) {
    if (!held) return nullptr;
    std::scoped_lock lock(g_mutex);
    const void* definition = detail::auto_definition(*held).get();
    for (const auto& [known, cached] : g_roots) {
        if (known == definition) return &cached->root->root();
    }
    return nullptr;
}

/// whether `active` is scheduled, or asked to be and not refused yet.
bool active_scheduled(const ActiveCommand& active) {
    return active.lifecycle->state == internal::DirectCommandState::Pending ||
           active.lifecycle->state == internal::DirectCommandState::ObservedScheduled;
}

/// ask the scheduler to run `active`, retained until it is seen to end or be
/// refused. Called under `g_mutex`.
void schedule_active(const std::shared_ptr<ActiveCommand>& active) {
    active->lifecycle->state = internal::DirectCommandState::Pending;
    active->sequence = ++g_next_active_sequence;
    if (std::find(g_active.begin(), g_active.end(), active) == g_active.end()) {
        g_active.push_back(active);
    }
    wpilib::commands::CommandScheduler::GetInstance().Schedule(active->command.get());
}

/// cancel `active` when it is scheduled. Called under `g_mutex`.
void cancel_active(ActiveCommand& active) {
    if (!active_scheduled(active)) return;
    active.lifecycle->state = internal::DirectCommandState::CancelRequested;
    active.command->Cancel();
}

/// what one run of a chooser option drives: the root `schedule()` runs for a
/// Setlist or Composer, or a calibration routine's step. Empty for a run that
/// could not start, or whose root another run took.
struct OptionRun {
    std::shared_ptr<CachedRoot> root;
    std::shared_ptr<detail::RouteStep> step;
    bool empty() const { return !root && !step; }
};

/// the command `TempoAutos::populate` lists on one chooser for the auto
/// registered under its name. Each chooser has its own, since WPILib refuses to
/// schedule a command another composition holds. Finding the auto by name each
/// time follows a move and never reaches a destroyed one. Nothing freezes until
/// the first read of its requirements, `RunsWhenDisabled` or interruption
/// behavior, which comes as it is scheduled or composed. While the scheduler
/// runs it directly the root hands recoveries to tails as under `schedule()`;
/// inside a larger command the root runs them to the end. An auto that cannot
/// start requires nothing, prints the auto-ended line once for that failure,
/// stops the drivetrain and finishes at once, and the next schedule tries again.
/// A command around this one holds what it read here when it was made, so a run
/// needing more than that is refused. A calibration routine's failure ends its
/// run the same way, inside this command. Options of one auto share its root or
/// step, so one starting ends the run of another.
class AutoOptionCommand final
    : public wpilib::commands::CommandHelper<wpilib::commands::Command, AutoOptionCommand>,
      private DriveRun {
public:
    AutoOptionCommand(const void* chooser, std::string name)
        : chooser_(chooser), name_(std::move(name)) {
        SetName(name_);
    }

    const void* chooser() const { return chooser_; }
    const std::string& auto_name() const { return name_; }

    void Initialize() override {
        released_.reset();
        running_ = false;
        ++starts_;
        direct_ = IsScheduled();
        // the scheduler read the requirements just before this; a command
        // around this one may have read them long ago, or never.
        if (!direct_ || (next_.empty() && !failure_)) read();
        run_ = std::exchange(next_, {});
        running_ = true;
        // what the scheduler recorded for this run, which it frees as the run
        // finishes even if the run cannot start.
        held_ = requirements_of(run_);
        request_reaper_recovery();
        if (run_.empty()) {
            fail(failure_);
            return;
        }
        if (!direct_ && answered_ && !contains_all(*answered_, held_)) {
            run_ = {};
            fail(std::make_exception_ptr(std::logic_error(kComposedBeforeFreeze)));
            return;
        }
        reported_.clear();
        try {
            if (run_.root) {
                take_drive(*this, run_.root->active->definition, run_.root->root->drives(), true);
                run_.root->root->run_under(this);
                run_.root->root->Initialize();
            } else {
                take_drive(*this, run_.step.get(), true, true);
                run_.step->initialize();
            }
        } catch (...) {
            const std::exception_ptr failure = std::current_exception();
            leave_drive(*this);
            run_ = {};
            fail(failure);
        }
    }
    void Execute() override {
        if (run_.root) {
            run_.root->root->Execute();
        } else if (run_.step) {
            contain_step([](detail::RouteStep& step) { step.execute(); });
        }
    }
    bool IsFinished() override {
        // the scheduler asks once more after a cancel from its execute callback,
        // and would end this command again and free what another now holds.
        if (!running_) return false;
        if (run_.root) return run_.root->root->IsFinished();
        bool finished = true;
        if (run_.step) {
            contain_step([&finished](detail::RouteStep& step) { finished = step.is_finished(); });
        }
        return finished;
    }
    void End(bool interrupted) override {
        leave_drive(*this);
        OptionRun run = std::exchange(run_, {});
        const bool direct = std::exchange(direct_, false);
        running_ = false;
        failure_ = nullptr;
        // the scheduler reads the requirements again only after a run that
        // finished, to free what the run held.
        if (direct && !interrupted) released_ = std::move(held_);
        if (run.root) {
            run.root->root->End(interrupted);
            // read after the end: subsystems a recovery tail took stay with it.
            if (released_) released_ = run.root->root->GetRequirements();
            // a hook that ended this run may still be inside the root's call.
            std::scoped_lock lock(g_mutex);
            g_parked.push_back(std::move(run.root));
        } else if (run.step) {
            try {
                run.step->end(interrupted);
            } catch (...) {
                fail(std::current_exception());
            }
        }
        request_reaper_recovery();
    }
    bool RunsWhenDisabled() const override {
        const OptionRun& run = current();
        if (run.root) return run.root->root->RunsWhenDisabled();
        // an auto that cannot start still reports why while disabled.
        return !run.step;
    }
    InterruptionBehavior GetInterruptionBehavior() const override {
        const OptionRun& run = current();
        return run.root ? run.root->root->GetInterruptionBehavior()
                        : wpilib::interruption_cancel_self<InterruptionBehavior>();
    }
    internal::RequirementSet GetRequirements() const override {
        if (released_) {
            // a command started from this one's end took what it shares with it.
            const auto& scheduler = wpilib::commands::CommandScheduler::GetInstance();
            internal::RequirementSet held;
            for (wpilib::commands::Subsystem* requirement : *released_) {
                if (scheduler.Requiring(requirement) == this) held.insert(requirement);
            }
            released_.reset();
            return held;
        }
        internal::RequirementSet answer = requirements_of(current());
        if (!running_) answered_ = answer;
        return answer;
    }

    /// the core root the option's run drives, or would drive next: a test seam.
    detail::RootRunCore* root_for_testing() const {
        const OptionRun& run = current();
        return run.root ? &run.root->root->root() : nullptr;
    }

    /// another run is taking over. Called under `g_mutex`.
    void give_way() override {
        leave_drive(*this);
        if (IsScheduled()) {
            Cancel();
            return;
        }
        // inside a larger command, which goes on with this option finished.
        if (run_.root) {
            std::shared_ptr<CachedRoot> root = std::exchange(run_.root, nullptr);
            root->root->End(true);
            g_parked.push_back(std::move(root));
        } else if (run_.step) {
            const std::shared_ptr<detail::RouteStep> step = std::exchange(run_.step, nullptr);
            try {
                step->end(true);
            } catch (...) {
                fail(std::current_exception());
            }
        }
    }

private:
    static constexpr const char* kComposedBeforeFreeze =
        "[Tempo] the command around this auto was made before the auto could freeze, so it does"
        " not hold the auto's subsystems; make it once the auto is complete";

    static bool contains_all(const internal::RequirementSet& holder,
                             const internal::RequirementSet& wanted) {
        for (wpilib::commands::Subsystem* requirement : wanted) {
            if (holder.find(requirement) == holder.end()) return false;
        }
        return true;
    }

    static internal::RequirementSet drive_requirements() {
        std::scoped_lock lock(g_mutex);
        internal::RequirementSet held;
        for (wpilib::commands::Subsystem* drive : g_requirements) held.insert(drive);
        return held;
    }

    static internal::RequirementSet requirements_of(const OptionRun& run) {
        if (run.root) return run.root->root->GetRequirements();
        return run.step ? drive_requirements() : internal::RequirementSet{};
    }

    /// the run a start would begin now. Freezes the auto, outside `g_mutex`: a
    /// freeze takes the registry's lock, and the registry never waits on
    /// `g_mutex`.
    OptionRun resolve() const {
        {
            std::scoped_lock lock(g_mutex);
            require_configured();
        }
        detail::CommandTarget target = detail::AutoRegistry::command_target(name_);
        if (target.step) return {nullptr, std::move(target.step)};
        std::scoped_lock lock(g_mutex);
        require_configured();
        return {cached_root(detail::auto_definition(*target.direct)), nullptr};
    }

    /// resolve the next run while none is going, keeping why it cannot start.
    void read() const {
        if (running_) return;
        try {
            next_ = resolve();
            failure_ = nullptr;
        } catch (...) {
            next_ = {};
            failure_ = std::current_exception();
        }
    }

    const OptionRun& current() const {
        read();
        return running_ ? run_ : next_;
    }

    /// call into this run's calibration step, which can end the run from inside
    /// through its drivetrain output. A failure ends the run if it is still this
    /// one and says why. The command stays scheduled until its next finished
    /// check, whose end frees what the scheduler recorded.
    template <typename Call>
    void contain_step(Call&& call) {
        const std::shared_ptr<detail::RouteStep> step = run_.step;
        const std::uint64_t start = starts_;
        try {
            call(*step);
        } catch (...) {
            const std::exception_ptr failure = std::current_exception();
            if (start == starts_ && run_.step == step) {
                leave_drive(*this);
                run_.step = nullptr;
                try {
                    step->end(true);
                } catch (...) {
                    // the failure that ended the run is the one the console says.
                }
            }
            fail(failure);
        }
    }

    /// stop the drivetrain and print the auto-ended line, once for a failure
    /// that repeats.
    void fail(const std::exception_ptr& failure) {
        std::string said = "an unknown exception";
        try {
            std::rethrow_exception(failure);
        } catch (const std::exception& error) {
            said = error.what();
        } catch (...) {
        }
        const bool print = said != reported_;
        reported_ = std::move(said);
        detail::end_unstarted_auto(name_, failure, print);
    }

    const void* chooser_;
    std::string name_;
    // the run under way, and whether the scheduler runs this command itself.
    OptionRun run_;
    bool running_ = false;
    bool direct_ = false;
    // how many runs have started, which tells a call into a step whether the
    // run it began under is still the current one.
    std::uint64_t starts_ = 0;
    // what the latest read found for the next run, and why it cannot start.
    mutable OptionRun next_;
    mutable std::exception_ptr failure_;
    // what the scheduler recorded for the run under way, and what the run that
    // just finished leaves it to free.
    internal::RequirementSet held_;
    mutable std::optional<internal::RequirementSet> released_;
    // the requirements last answered while no run was going, which whatever
    // runs this command holds.
    mutable std::optional<internal::RequirementSet> answered_;
    // the failure the console has printed for this option.
    std::string reported_;
};

/// every option `TempoAutos::populate` made. Never destroyed, like `g_active`.
/// Its lock is taken last: nothing under it waits on another of Tempo's locks.
struct OptionTable {
    std::mutex mutex;
    std::vector<std::unique_ptr<AutoOptionCommand>> options;
};

OptionTable& option_table() {
    static OptionTable* table = new OptionTable();
    return *table;
}

/// run `cached` again: a run already scheduled is cancelled first. Called
/// under `g_mutex`.
void reschedule(CachedRoot& cached) {
    end_runs_beside(nullptr, cached.active->definition, false);
    if (wpilib::commands::CommandScheduler::GetInstance().IsScheduled(
            cached.active->command.get())) {
        cancel_active(*cached.active);
    }
    schedule_active(cached.active);
}

/// refuse an empty pose getter, pose setter or velocity runner.
void require_drive_callbacks(const Setlist::PoseGetter& pose_getter,
                             const Setlist::PoseSetter& pose_setter,
                             const Setlist::VelocityRunner& velocity_runner) {
    if (!pose_getter || !pose_setter || !velocity_runner) {
        throw std::invalid_argument("[Tempo] tempo::wpi::configure needs a pose getter, a pose"
                                    " setter and a velocity runner; got an empty one");
    }
}

/// every refusal of `configure` that comes before the config is installed,
/// except the alliance check's.
void require_configure_arguments(const Setlist::PoseGetter& pose_getter,
                                 const Setlist::PoseSetter& pose_setter,
                                 const Setlist::SpeedsGetter& robot_relative_speeds,
                                 const Setlist::VelocityRunner& velocity_runner) {
    ::tempo::wpi::internal::require_wpilib_version();
    require_drive_callbacks(pose_getter, pose_setter, velocity_runner);
    if (!robot_relative_speeds) {
        throw std::invalid_argument("[Tempo] tempo::wpi::configure needs robot_relative_speeds, the"
                                    " drivetrain's measured robot-relative speeds; got an empty"
                                    " function");
    }
}

/// bind the drivetrain to the config just installed.
void bind_drivetrain(Setlist::PoseGetter pose_getter, Setlist::PoseSetter pose_setter,
                     Setlist::SpeedsGetter robot_relative_speeds,
                     Setlist::VelocityRunner velocity_runner,
                     wpilib::commands::Requirements requirements) {
    Setlist::configure(std::move(requirements), std::move(pose_getter), std::move(pose_setter),
                       std::move(velocity_runner), std::move(robot_relative_speeds));
    // the core is WPILib-free, so the DriverStation-backed alliance source is
    // installed here, matching Java's default. BLUE is the fallback frame when
    // no alliance signal is present. A configured `is_red_alliance` is read
    // first.
    if (!::tempo::detail::alliance_fallback()) {
        ::tempo::detail::alliance_fallback([] {
            return wpilib::alliance_is_red() ? Alliance::Red : Alliance::Blue;
        });
    }
}

}  // namespace

void configure(Setlist::PoseGetter pose_getter, Setlist::PoseSetter pose_setter,
               Setlist::SpeedsGetter robot_relative_speeds,
               Setlist::VelocityRunner velocity_runner, const TempoConfig& config,
               wpilib::commands::Requirements requirements) {
    require_configure_arguments(pose_getter, pose_setter, robot_relative_speeds, velocity_runner);
    Tempo::configure(config);
    bind_drivetrain(std::move(pose_getter), std::move(pose_setter),
                    std::move(robot_relative_speeds), std::move(velocity_runner),
                    std::move(requirements));
}

void configure(Setlist::PoseGetter pose_getter, Setlist::PoseSetter pose_setter,
               Setlist::SpeedsGetter robot_relative_speeds,
               Setlist::VelocityRunner velocity_runner, const TempoConfig& config,
               ::tempo::detail::AllianceCheck is_red_alliance,
               wpilib::commands::Requirements requirements) {
    require_configure_arguments(pose_getter, pose_setter, robot_relative_speeds, velocity_runner);
    Tempo::configure(config, std::move(is_red_alliance).require("tempo::wpi::configure"));
    bind_drivetrain(std::move(pose_getter), std::move(pose_setter),
                    std::move(robot_relative_speeds), std::move(velocity_runner),
                    std::move(requirements));
}

void Setlist::configure(wpilib::commands::Requirements requirements, PoseGetter pose_getter,
                        PoseSetter pose_setter, VelocityRunner velocity_runner) {
    configure(std::move(requirements), std::move(pose_getter), std::move(pose_setter),
              std::move(velocity_runner), {});
}

void Setlist::configure(wpilib::commands::Requirements requirements, PoseGetter pose_getter,
                        PoseSetter pose_setter, VelocityRunner velocity_runner,
                        SpeedsGetter robot_relative_speeds) {
    ::tempo::wpi::internal::require_wpilib_version();
    require_drive_callbacks(pose_getter, pose_setter, velocity_runner);
    // a real robot plans in robot mode whatever TEMPO_PLANNING_MODE says
    ::tempo::detail::set_on_real_robot(::tempo::wpilib::on_real_robot());
    ::tempo::wpi::internal::install_loop_priority_check();
    std::scoped_lock lock(g_mutex);
    g_requirements = std::move(requirements);
    g_pose_getter = std::move(pose_getter);
    g_pose_setter = std::move(pose_setter);
    g_velocity_runner = std::move(velocity_runner);
    g_output_history = std::make_shared<std::optional<detail::RobotSpeeds>>();
    g_robot_relative_speeds = std::move(robot_relative_speeds);
    g_configured = true;
    detail::install_command_ops(internal::wpilib_command_ops(drive_subsystems()));
    detail::install_root_forgetter([](const void* definition) {
        std::scoped_lock inner(g_mutex);
        const auto at = std::find_if(g_roots.begin(), g_roots.end(), [&](const auto& entry) {
            return entry.first == definition;
        });
        if (at == g_roots.end() || active_scheduled(*at->second->active)) return;
        g_parked.push_back(std::move(at->second));
        g_roots.erase(at);
    });
    // an auto started without the scheduler drives through the same callbacks.
    detail::install_drive_io(shared_route_io);
    // a run started without the scheduler ends when the robot is disabled.
    detail::set_disabled_source([] { return wpilib::robot_disabled(); });
    if (g_requirements.begin() == g_requirements.end()) {
        // with no subsystem to hold, start() runs autos without the scheduler.
        detail::clear_scheduled_starts();
    } else {
        // with the drivetrain subsystem bound, start() schedules the auto's
        // command, so the scheduler takes the drivetrain and the hooks'
        // subsystems from their default commands.
        detail::ScheduledStarts starts;
        starts.make = [](std::shared_ptr<const detail::SetlistAccess::Definition> definition)
            -> std::shared_ptr<void> {
            std::scoped_lock inner(g_mutex);
            require_configured();
            return cached_root(definition);
        };
        starts.schedule = [](void* command) {
            std::scoped_lock inner(g_mutex);
            request_reaper_recovery();
            reschedule(*static_cast<CachedRoot*>(command));
        };
        starts.cancel = [](void* command) {
            std::scoped_lock inner(g_mutex);
            request_reaper_recovery();
            cancel_active(*static_cast<CachedRoot*>(command)->active);
        };
        starts.is_scheduled = [](void* command) {
            std::scoped_lock inner(g_mutex);
            request_reaper_recovery();
            return active_scheduled(*static_cast<CachedRoot*>(command)->active);
        };
        starts.warmup = [](void* command) {
            static_cast<CachedRoot*>(command)->root->Warmup();
        };
        starts.root = [](void* command) -> detail::WarmSelection::Root* {
            return &static_cast<CachedRoot*>(command)->root->root();
        };
        starts.prebuild = [](void* command) {
            static_cast<CachedRoot*>(command)->root->root().prebuild();
        };
        detail::install_scheduled_starts(std::move(starts));
    }
    request_reaper_recovery();
    detail::install_direct_scheduler({
        [](std::shared_ptr<const void> definition, detail::RunnableKind kind,
           detail::OccurrenceResetPolicy reset_policy) {
            std::scoped_lock inner(g_mutex);
            require_configured();
            request_reaper_recovery();
            if (kind == detail::RunnableKind::Setlist) {
                // one root per Setlist, the one start() schedules on a robot
                // whose drivetrain is bound to a subsystem.
                reschedule(*cached_root(definition));
                return;
            }
            auto lifecycle = std::make_shared<internal::DirectCommandLifecycle>();
            DirectRunnable direct = compile_runnable(definition, kind, reset_policy);
            auto command = std::make_unique<LifecycleCommand>(std::move(direct.command),
                                                              lifecycle,
                                                              std::move(direct.identity),
                                                              definition.get(), true);
            schedule_active(std::make_shared<ActiveCommand>(
                ActiveCommand{definition.get(), lifecycle, std::move(command), 0}));
        },
        [](const void* definition) {
            std::scoped_lock inner(g_mutex);
            request_reaper_recovery();
            for (auto& active : g_active) {
                if (active->definition == definition) cancel_active(*active);
            }
        },
        [](const void* definition) {
            std::scoped_lock inner(g_mutex);
            request_reaper_recovery();
            return std::any_of(g_active.begin(), g_active.end(), [&](const auto& active) {
                return active->definition == definition && active_scheduled(*active);
            });
        },
        [](std::function<void()> action) {
            // the registry's loop action is one function for the whole
            // program, so it is taken once however often the port is installed.
            static bool watching = false;
            if (watching) return;
            watching = true;
            internal::run_loop_start(std::move(action));
        },
        [](std::shared_ptr<const void> definition) {
            detail::RootRunCore* root = nullptr;
            {
                std::scoped_lock inner(g_mutex);
                require_configured();
                root = &cached_root(definition)->root->root();
            }
            root->compile_ahead();
        }});
    // a calibration routine's schedule() runs it as a command that holds the drivetrain.
    detail::StepCommands step_commands;
    step_commands.make = [](std::shared_ptr<detail::RouteStep> step,
                            const std::string& name) -> std::shared_ptr<void> {
        std::scoped_lock inner(g_mutex);
        require_configured();
        return std::make_shared<SharedStepCommand>(std::move(step), name, drive_subsystems());
    };
    step_commands.schedule = [](void* command) {
        wpilib::commands::CommandScheduler::GetInstance().Schedule(
            static_cast<SharedStepCommand*>(command));
    };
    step_commands.cancel = [](void* command) {
        static_cast<SharedStepCommand*>(command)->Cancel();
    };
    step_commands.is_scheduled = [](void* command) {
        return wpilib::commands::CommandScheduler::GetInstance().IsScheduled(
            static_cast<SharedStepCommand*>(command));
    };
    detail::install_step_commands(std::move(step_commands));
    // with no subsystem, a start without the scheduler ends the scheduled runs it
    // replaces: every one that drives when it does, and its own either way.
    detail::install_direct_start_watch([](const void* work, bool drives) {
        std::scoped_lock inner(g_mutex);
        end_runs_beside(nullptr, work, drives);
    });
    detail::AutoRegistry::install_disabled_source([] { return wpilib::robot_disabled(); });
}

bool Setlist::is_configured() {
    std::scoped_lock lock(g_mutex);
    return g_configured;
}

namespace {
wpilib::commands::CommandPtr root_command(tempo::Setlist& setlist,
                                          std::weak_ptr<detail::DirectAuto> warmed_for) {
    std::scoped_lock lock(g_mutex);
    require_configured();
    auto root = std::make_unique<FreshRootCommand>(Access::freeze(setlist));
    // it starts on what pre-planning warmed for its auto
    root->warm_from(std::move(warmed_for));
    return wpilib::commands::CommandPtr(std::move(root));
}
}  // namespace

wpilib::commands::CommandPtr Setlist::command(tempo::Setlist& setlist) {
    std::shared_ptr<detail::DirectAuto> own;
    {
        std::scoped_lock lock(g_mutex);
        require_configured();
        Access::freeze(setlist);
        own = detail::SetlistAccess::direct_auto(setlist);
    }
    return root_command(setlist, own);
}

wpilib::commands::CommandPtr command(tempo::Composer& route) {
    const std::string& name = detail::ComposerAccess::auto_name(route);
    tempo::Setlist one = detail::SetlistAccess::unregistered(name.empty() ? "Route" : name);
    one.drive(route);
    return root_command(one, detail::ComposerAccess::direct_auto(route));
}

wpilib::commands::CommandPtr command(tempo::Composer&& route) { return command(route); }

wpilib::commands::CommandPtr command(tempo::TempoCalibration::Routine& routine) {
    std::vector<wpilib::commands::Subsystem*> requirements;
    {
        std::scoped_lock lock(g_mutex);
        requirements = drive_subsystems();
    }
    return wpilib::commands::CommandPtr(std::make_unique<SharedStepCommand>(
        detail::CalibrationAccess::step(routine), routine.name(), requirements));
}

void Setlist::reset_for_testing() {
    // freed once the lock is out and the starts are cleared: a root frees the
    // autos it holds, and one a step froze lets go of its root as it goes.
    std::vector<std::pair<const void*, std::shared_ptr<CachedRoot>>> roots;
    std::vector<std::shared_ptr<CachedRoot>> parked;
    std::vector<std::unique_ptr<AutoOptionCommand>> options;
    std::scoped_lock lock(g_mutex);
    request_reaper_recovery();
    {
        OptionTable& table = option_table();
        std::scoped_lock table_lock(table.mutex);
        options.swap(table.options);
    }
    for (const auto& option : options) option->give_way();
    for (auto& active : g_active) {
        if (active->lifecycle->state != internal::DirectCommandState::Pending &&
            active->lifecycle->state != internal::DirectCommandState::ObservedScheduled) {
            continue;
        }
        active->lifecycle->state = internal::DirectCommandState::CancelRequested;
        active->command->Cancel();
    }
    g_pose_getter = nullptr;
    g_pose_setter = nullptr;
    g_robot_relative_speeds = nullptr;
    g_velocity_runner = nullptr;
    g_output_history = std::make_shared<std::optional<detail::RobotSpeeds>>();
    g_requirements = {};
    g_configured = false;
    roots.swap(g_roots);
    parked.swap(g_parked);
    detail::clear_scheduled_starts();
    detail::clear_step_commands();
    detail::set_disabled_source(nullptr);
    detail::reset_direct_scheduler_for_testing();
    detail::reset_command_ops_for_testing();
    LiveRuns& live = live_runs();
    std::scoped_lock live_lock(live.mutex);
    live.runs.clear();
}

detail::OpaqueRunnable make_opaque_runnable(wpilib::commands::CommandPtr&& command) {
    ::tempo::wpi::internal::require_wpilib_version();
    if (!command) throw std::invalid_argument("Setlist command must not be null");
    auto definition = std::make_shared<WpiCommandDefinition>(std::move(command));
    std::vector<const void*> requirements;
    for (wpilib::commands::Subsystem* requirement : definition->command().GetRequirements()) {
        requirements.push_back(requirement);
    }
    const bool runs_when_disabled = definition->command().RunsWhenDisabled();
    const auto interruption =
        definition->command().GetInterruptionBehavior() ==
                wpilib::interruption_cancel_incoming<
                    wpilib::commands::Command::InterruptionBehavior>()
            ? detail::InterruptionBehavior::CancelIncoming
            : detail::InterruptionBehavior::CancelSelf;
    detail::OpaqueRunnable result{
        definition, &definition->command(), requirements, std::nullopt,
        runs_when_disabled, interruption};
    result.name = definition->command().GetName();
    result.resolve_metadata =
        [requirements = std::move(requirements), runs_when_disabled, interruption] {
            std::scoped_lock lock(g_mutex);
            require_configured();
            std::vector<const void*> resolved = requirements;
            const bool owns_drive = std::any_of(
                requirements.begin(), requirements.end(), [](const void* requirement) {
                    return std::find(
                               g_requirements.begin(), g_requirements.end(),
                               static_cast<const wpilib::commands::Subsystem*>(requirement)) !=
                           g_requirements.end();
                });
            if (owns_drive) {
                resolved.push_back(detail::SetlistAccess::drive_requirement_token());
            }
            return detail::OpaqueMetadata{
                std::move(resolved), owns_drive, runs_when_disabled, interruption};
        };
    return result;
}

}  // namespace tempo::wpi

namespace tempo::wpi::internal {

detail::TailOwner& tail_owner() {
    static detail::TailOwner owner(scheduler_backend(), [](detail::RecoveryTail& tail,
                                                           detail::TailOwner& tails) {
        // the reaper frees the tail once it has ended.
        request_reaper_recovery();
        return make_tail_command(tail, tails);
    });
    return owner;
}

void run_loop_start(std::function<void()> action) {
    loop_start_actions().push_back(std::move(action));
    // from the next loop on, whether or not a Setlist has registered the reaper yet.
    register_reaper();
}

void keep_loop_start() { register_reaper(); }

wpilib::commands::Command* auto_option(const void* chooser, const std::string& name) {
    OptionTable& table = option_table();
    std::scoped_lock lock(table.mutex);
    for (const auto& option : table.options) {
        if (option->chooser() == chooser && option->auto_name() == name) return option.get();
    }
    table.options.push_back(std::make_unique<AutoOptionCommand>(chooser, name));
    return table.options.back().get();
}

tempo::Auto* auto_of_option(const wpilib::commands::Command* command) {
    if (command == nullptr) return nullptr;
    const std::string* name = nullptr;
    {
        OptionTable& table = option_table();
        std::scoped_lock lock(table.mutex);
        for (const auto& option : table.options) {
            if (option.get() == command) {
                name = &option->auto_name();
                break;
            }
        }
    }
    return name != nullptr ? detail::AutoRegistry::holder(*name) : nullptr;
}

detail::RootRunCore* auto_option_root_for_testing(wpilib::commands::Command* command) {
    AutoOptionCommand* found = nullptr;
    {
        OptionTable& table = option_table();
        std::scoped_lock lock(table.mutex);
        for (const auto& option : table.options) {
            if (option.get() == command) found = option.get();
        }
    }
    return found != nullptr ? found->root_for_testing() : nullptr;
}

std::size_t recovery_tails_alive_for_testing() { return tail_owner().alive(); }

std::size_t setlist_roots_alive_for_testing() { return g_live_roots.load(); }

std::size_t direct_command_retained_count_for_testing() {
    std::scoped_lock lock(g_mutex);
    return g_active.size();
}

DirectCommandRecoveryStats direct_command_recovery_stats_for_testing() {
    std::scoped_lock lock(g_mutex);
    return g_recovery_stats;
}

void reset_direct_command_recovery_stats_for_testing() {
    std::scoped_lock lock(g_mutex);
    g_recovery_stats = {};
}

const void* direct_command_recovery_identity_for_testing() {
    return &recovery_command();
}

DirectCommandCancelTrace direct_command_cancel_trace_for_testing() {
    std::scoped_lock lock(g_mutex);
    return g_cancel_trace;
}

void reset_direct_command_cancel_trace_for_testing() {
    std::scoped_lock lock(g_mutex);
    g_cancel_trace = {};
}

void cancel_direct_commands_in_order_for_testing(
        DirectCommandCancelOrderForTesting order) {
    auto& scheduler = wpilib::commands::CommandScheduler::GetInstance();
    std::vector<wpilib::commands::Command*> lifecycle_commands;
    {
        std::scoped_lock lock(g_mutex);
        for (const auto& active : g_active) {
            if (scheduler.IsScheduled(active->command.get())) {
                lifecycle_commands.push_back(active->command.get());
            }
        }
    }
    auto cancel_lifecycles = [&] {
        for (wpilib::commands::Command* command : lifecycle_commands) {
            scheduler.Cancel(command);
        }
    };
    if (order == DirectCommandCancelOrderForTesting::RecoveryFirst) {
        scheduler.Cancel(&recovery_command());
        cancel_lifecycles();
    } else {
        cancel_lifecycles();
        scheduler.Cancel(&recovery_command());
    }
}

}  // namespace tempo::wpi::internal

namespace tempo::detail {

OpaqueRunnable SetlistStepAdapter<wpilib::commands::CommandPtr>::convert(
        wpilib::commands::CommandPtr&& command) {
    return wpi::make_opaque_runnable(std::move(command));
}

bool SetlistStepAdapter<wpilib::commands::CommandPtr>::missing(
        const wpilib::commands::CommandPtr& command) {
    return !command;
}

}  // namespace tempo::detail
