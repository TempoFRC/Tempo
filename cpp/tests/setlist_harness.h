#pragma once

// drives Setlist route steps and roots the way the WPILib scheduler would, one
// 20 ms loop at a time, on the core's point-mass physics, with fake commands
// for hooks and native steps. The route io reads this harness's clock and pose;
// an odometry reset places the robot at the reset pose. A root runs its leaves
// as its tree runs them, and commands scheduled on their own run in a small
// stand-in for the scheduler: started after the loop that scheduled them,
// executed after the command under test each loop, taking their subsystems from
// the commands that hold them the way WPILib does. One cancelled on the loop it
// was scheduled starts and then ends, as under either WPILib scheduler: the C++
// one starts it at once, the Java one after the loop and ahead of the cancel.

#include <gtest/gtest.h>

#include "console_capture.h"

#include <algorithm>
#include <chrono>
#include <mutex>
#include <condition_variable>
#include <cmath>
#include <functional>
#include <limits>
#include <map>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "tempo/Tempo.h"
#include "tempo/detail/Native.h"
#include "internal/NativeHooks.h"
#include "internal/AutoRun.h"
#include "internal/Background.h"
#include "internal/CommandOps.h"
#include "internal/ComposerAccess.h"
#include "internal/RouteSteps.h"
#include "internal/SetlistAccess.h"
#include "internal/TreeAssembly.h"
#include "geometry.h"

namespace setlist_test {

/// keeps the urgent helper busy from construction until `release`, so a
/// start's build cannot land before the test looks at the start.
class UrgentHelperHeld {
public:
    UrgentHelperHeld() {
        auto started = std::make_shared<Latch>();
        task_ = tempo::detail::submit_urgent([this, started, release = release_] {
            thread_ = std::this_thread::get_id();
            started->open();
            release->pass();
        });
        started->pass();
    }
    ~UrgentHelperHeld() { release(); }
    UrgentHelperHeld(const UrgentHelperHeld&) = delete;
    UrgentHelperHeld& operator=(const UrgentHelperHeld&) = delete;

    void release() { release_->open(); }
    /// the urgent helper's thread.
    std::thread::id thread() const { return thread_; }

private:
    class Latch {
    public:
        void open() {
            {
                std::lock_guard lock(mutex_);
                open_ = true;
            }
            changed_.notify_all();
        }
        void pass() {
            std::unique_lock lock(mutex_);
            changed_.wait(lock, [this] { return open_; });
        }

    private:
        std::mutex mutex_;
        std::condition_variable changed_;
        bool open_ = false;
    };
    std::shared_ptr<Latch> release_ = std::make_shared<Latch>();
    std::shared_ptr<tempo::detail::BackgroundTask> task_;
    std::thread::id thread_;
};

/// release `held` and wait for `command`'s start build to land, then run one
/// loop, which starts the run on the landed runtime.
inline void start_after_release(UrgentHelperHeld& held, tempo::detail::RouteCommandCore& command) {
    held.release();
    const tempo::detail::RouteBuild* build = command.build_for_testing();
    ASSERT_NE(build, nullptr) << "the start asked for no build";
    ASSERT_TRUE(build->wait_landed_for(std::chrono::seconds(10))) << "the build never landed";
    command.execute();
    ASSERT_FALSE(command.start_pending()) << "the run did not start on the loop after it landed";
}

/// a named subsystem stand-in: its address is its requirement token.
struct Subsystem {
    std::string name;
};

/// a command a fake scheduler would run; its address is its handle.
struct FakeCommand {
    std::string name;
    std::vector<const void*> requirements;
    /// executes before it reports finished; negative never finishes.
    int finish_after = -1;
    int executes = 0;
    std::vector<std::string> events;
    double started_at = std::numeric_limits<double>::quiet_NaN();
    double ended_at = std::numeric_limits<double>::quiet_NaN();
    const double* clock = nullptr;
    /// refuses a newcomer rather than giving way to it (kCancelIncoming).
    bool cancel_incoming = false;
    bool runs_when_disabled = false;
    /// runs as the command initializes, after its event is recorded.
    std::function<void()> on_initialize;
    /// runs as the command executes, after its count is kept.
    std::function<void()> on_execute;
    /// runs as the command ends, after its event is recorded.
    std::function<void(bool)> on_end;

    tempo::CommandHandle handle() { return this; }
};

/// the fake behind `handle`. A native hook is a different type at that address,
/// so one reaching these operations is refused here: robot code's operations
/// always run native hooks themselves (`with_native_hooks`).
inline FakeCommand* fake(tempo::CommandHandle handle) {
    if (tempo::detail::is_native_hook(handle)) {
        throw std::logic_error("a native hook reached the fake command operations");
    }
    return static_cast<FakeCommand*>(handle);
}

/// command operations over FakeCommand handles; requirement names come from
/// `subsystems`.
inline tempo::detail::CommandOps fake_ops(const std::vector<const Subsystem*>& subsystems = {}) {
    tempo::detail::CommandOps ops;
    ops.initialize = [](tempo::CommandHandle handle) {
        FakeCommand* command = fake(handle);
        command->events.push_back("initialize");
        command->executes = 0;
        if (command->clock) command->started_at = *command->clock;
        if (command->on_initialize) command->on_initialize();
    };
    ops.execute = [](tempo::CommandHandle handle) {
        FakeCommand* command = fake(handle);
        ++command->executes;
        if (command->on_execute) command->on_execute();
    };
    ops.is_finished = [](tempo::CommandHandle handle) {
        const FakeCommand* command = fake(handle);
        return command->finish_after >= 0 && command->executes >= command->finish_after;
    };
    ops.end = [](tempo::CommandHandle handle, bool interrupted) {
        FakeCommand* command = fake(handle);
        command->events.push_back(interrupted ? "interrupted" : "finished");
        if (command->clock) command->ended_at = *command->clock;
        if (command->on_end) command->on_end(interrupted);
    };
    ops.requirements = [](tempo::CommandHandle handle) { return fake(handle)->requirements; };
    ops.name = [](tempo::CommandHandle handle) { return fake(handle)->name; };
    ops.requirement_name = [subsystems](const void* token) {
        if (token == tempo::detail::drive_requirement_token()) return std::string("Drive");
        for (const Subsystem* subsystem : subsystems) {
            if (subsystem == token) return subsystem->name;
        }
        return std::string("?");
    };
    ops.cancel_incoming = [](tempo::CommandHandle handle) { return fake(handle)->cancel_incoming; };
    ops.runs_when_disabled = [](tempo::CommandHandle handle) {
        return fake(handle)->runs_when_disabled;
    };
    return ops;
}

/// the scheduler stand-in. `direct` says whether the harness is running the
/// command under test as the scheduler would run it directly; commands
/// scheduled during a loop start after it. A schedule interrupts the commands
/// holding its subsystems unless one of them refuses (kCancelIncoming), and
/// then it is dropped; `refused` lists those. A hook or recovery a route built
/// by hand is about to schedule counts as the route's once the stand-in starts
/// it, until it ends; one still waiting when the next loop begins was refused.
class FakeScheduler {
public:
    /// one command the stand-in runs, by identity.
    struct Entry {
        const void* id;
        std::string name;
        std::vector<const void*> requirements;
        bool cancel_incoming = false;
        std::function<void()> initialize;
        std::function<void()> execute;
        std::function<bool()> is_finished;
        std::function<void(bool)> end;
    };

    bool direct = false;
    /// every command scheduled, in order: hooks by handle, tails by address.
    std::vector<const void*> scheduled;
    /// every schedule a command holding a subsystem refused, in order.
    std::vector<const void*> refused;
    /// every recovery tail scheduled, in order.
    std::vector<std::shared_ptr<tempo::detail::RecoveryTail>> tails;

    explicit FakeScheduler(tempo::detail::CommandOps ops) : ops_(std::move(ops)) {}

    bool is_scheduled(const void* id) const {
        auto same = [id](const Entry& entry) { return entry.id == id; };
        return std::any_of(active_.begin(), active_.end(), same) ||
               std::any_of(pending_.begin(), pending_.end(), same);
    }

    void schedule(Entry entry) {
        if (is_scheduled(entry.id)) return;
        std::vector<const void*> holders;
        for (const void* requirement : entry.requirements) {
            const Entry* holder = holding(requirement);
            if (holder != nullptr &&
                std::find(holders.begin(), holders.end(), holder->id) == holders.end()) {
                if (holder->cancel_incoming) {
                    refused.push_back(entry.id);
                    return;
                }
                holders.push_back(holder->id);
            }
        }
        for (const void* holder : holders) cancel(holder);
        scheduled.push_back(entry.id);
        pending_.push_back(std::move(entry));
    }

    void cancel(const void* id) {
        for (auto it = active_.begin(); it != active_.end(); ++it) {
            if (it->id != id) continue;
            Entry entry = std::move(*it);
            active_.erase(it);
            entry.end(true);
            ended(id);
            return;
        }
        for (auto it = pending_.begin(); it != pending_.end(); ++it) {
            if (it->id != id) continue;
            Entry entry = std::move(*it);
            pending_.erase(it);
            entry.initialize();
            started(id);
            entry.end(true);
            ended(id);
            return;
        }
    }

    /// the command holding `requirement`, or null.
    const void* requiring(const void* requirement) const {
        const Entry* holder = holding(requirement);
        return holder != nullptr ? holder->id : nullptr;
    }

    /// start `command` as the default command of each of its subsystems.
    void start_default(FakeCommand& command) {
        for (const void* requirement : command.requirements) defaults_[requirement] = &command;
        hold(command);
    }

    /// start `command` as a command the scheduler already runs.
    void hold(FakeCommand& command) {
        Entry entry = command_entry(&command);
        active_.push_back(entry);
        entry.initialize();
        started(entry.id);
    }

    /// a loop begins, before any command runs in it.
    void begin_loop() { requested_by_routes_.clear(); }

    /// after the command under test: run what is active, then start what was scheduled.
    void loop() {
        for (std::size_t i = 0; i < active_.size();) {
            active_[i].execute();
            if (active_[i].is_finished()) {
                Entry entry = std::move(active_[i]);
                active_.erase(active_.begin() + static_cast<std::ptrdiff_t>(i));
                entry.end(false);
                ended(entry.id);
            } else {
                ++i;
            }
        }
        std::vector<Entry> starting = std::move(pending_);
        pending_.clear();
        for (Entry& entry : starting) {
            entry.initialize();
            started(entry.id);
            active_.push_back(std::move(entry));
        }
    }

    bool idle() const { return active_.empty() && pending_.empty(); }

    tempo::detail::SchedulerPort port() {
        tempo::detail::SchedulerPort port;
        port.is_scheduled = [this](tempo::CommandHandle handle) { return is_scheduled(handle); };
        port.schedule = [this](tempo::CommandHandle handle) { schedule(command_entry(handle)); };
        port.cancel = [this](tempo::CommandHandle handle) { cancel(handle); };
        port.requiring = [this](const void* requirement) {
            return const_cast<void*>(requiring(requirement));
        };
        port.default_command = [this](const void* requirement) -> tempo::CommandHandle {
            auto found = defaults_.find(requirement);
            return found != defaults_.end() ? const_cast<void*>(found->second) : nullptr;
        };
        port.name = [this](tempo::CommandHandle handle) {
            for (const Entry& entry : active_) {
                if (entry.id == handle) return entry.name;
            }
            for (const Entry& entry : pending_) {
                if (entry.id == handle) return entry.name;
            }
            return std::string("?");
        };
        port.schedule_by_route = [this](tempo::CommandHandle handle) {
            if (std::find(requested_by_routes_.begin(), requested_by_routes_.end(), handle) ==
                requested_by_routes_.end()) {
                requested_by_routes_.push_back(handle);
            }
            schedule(command_entry(handle));
        };
        port.by_route = [this](tempo::CommandHandle handle) { return by_route(handle); };
        port.runs_directly = [this] { return direct; };
        port.schedule_tail = [this](std::unique_ptr<tempo::detail::RecoveryTail> tail) {
            std::shared_ptr<tempo::detail::RecoveryTail> shared = std::move(tail);
            tails.push_back(shared);
            schedule({shared.get(), shared->name(), shared->requirements(),
                      shared->cancel_incoming(), [shared] { shared->initialize(); },
                      [shared] { shared->execute(); }, [shared] { return shared->is_finished(); },
                      [shared](bool interrupted) { shared->end(interrupted); }});
        };
        return port;
    }

    /// whether a route command built by hand scheduled `id`, the stand-in
    /// started it, and it has not ended.
    bool by_route(const void* id) const {
        return std::find(by_routes_.begin(), by_routes_.end(), id) != by_routes_.end();
    }

private:
    /// a command started.
    void started(const void* id) {
        if (std::erase(requested_by_routes_, id) > 0 && !by_route(id)) by_routes_.push_back(id);
    }

    /// a command ended, finished or interrupted.
    void ended(const void* id) { std::erase(by_routes_, id); }

    const Entry* holding(const void* requirement) const {
        auto holds = [requirement](const Entry& entry) {
            return std::find(entry.requirements.begin(), entry.requirements.end(),
                             requirement) != entry.requirements.end();
        };
        for (const Entry& entry : active_) {
            if (holds(entry)) return &entry;
        }
        for (const Entry& entry : pending_) {
            if (holds(entry)) return &entry;
        }
        return nullptr;
    }

    Entry command_entry(tempo::CommandHandle handle) {
        const tempo::detail::CommandOps& ops = ops_;
        return {handle,
                ops.name(handle),
                ops.requirements(handle),
                ops.cancel_incoming && ops.cancel_incoming(handle),
                [&ops, handle] { ops.initialize(handle); },
                [&ops, handle] { ops.execute(handle); },
                [&ops, handle] { return ops.is_finished(handle); },
                [&ops, handle](bool interrupted) { ops.end(handle, interrupted); }};
    }

    tempo::detail::CommandOps ops_;
    std::vector<Entry> active_;
    std::vector<Entry> pending_;
    std::map<const void*, const void*> defaults_;
    std::vector<const void*> by_routes_;
    std::vector<const void*> requested_by_routes_;
};

/// a step shared with the harness's record of a run, driven through a unique owner.
class SharedStep final : public tempo::detail::RouteStep {
public:
    explicit SharedStep(std::shared_ptr<tempo::detail::RouteStep> step) : step_(std::move(step)) {}
    void initialize() override { step_->initialize(); }
    void execute() override { step_->execute(); }
    bool is_finished() override { return step_->is_finished(); }
    void end(bool interrupted) override { step_->end(interrupted); }
    bool hands_off() const override { return step_->hands_off(); }
    tempo::detail::RouteStep& inner() { return *step_; }

private:
    std::shared_ptr<tempo::detail::RouteStep> step_;
};

/// leaves run one after another, as a WPILib sequence runs its members: the
/// next initializes in the loop the one before it ends.
/// `inner` with `actions` run in order as it ends, however it ends, as a
/// Setlist's `finally_do` wraps its tree; the actions run once a start.
class FinallyStep final : public tempo::detail::RouteStep {
public:
    FinallyStep(std::shared_ptr<tempo::detail::RouteStep> inner,
                std::vector<std::function<void()>> actions)
        : inner_(std::move(inner)), actions_(std::move(actions)) {}

    void initialize() override {
        due_ = true;
        inner_->initialize();
    }
    void execute() override { inner_->execute(); }
    bool is_finished() override { return inner_->is_finished(); }
    void end(bool interrupted) override {
        if (!std::exchange(due_, false)) return;
        inner_->end(interrupted);
        for (const auto& action : actions_) action();
    }

private:
    std::shared_ptr<tempo::detail::RouteStep> inner_;
    std::vector<std::function<void()>> actions_;
    bool due_ = false;
};

class SequenceStep final : public tempo::detail::RouteStep {
public:
    explicit SequenceStep(std::vector<std::shared_ptr<tempo::detail::RouteStep>> steps)
        : steps_(std::move(steps)) {}

    void initialize() override {
        index_ = 0;
        if (!steps_.empty()) steps_.front()->initialize();
    }
    void execute() override {
        if (index_ >= steps_.size()) return;
        steps_[index_]->execute();
        if (steps_[index_]->is_finished()) {
            steps_[index_]->end(false);
            if (++index_ < steps_.size()) steps_[index_]->initialize();
        }
    }
    bool is_finished() override { return index_ >= steps_.size(); }
    void end(bool interrupted) override {
        if (interrupted && index_ < steps_.size()) steps_[index_]->end(true);
    }

private:
    std::vector<std::shared_ptr<tempo::detail::RouteStep>> steps_;
    std::size_t index_ = 0;
};

/// members run together, as a WPILib parallel, race or deadline group runs
/// them: a parallel group ends when every member has, a race when any has, a
/// deadline group when its first member has. Members still running when the
/// group ends are interrupted.
class GroupStep final : public tempo::detail::RouteStep {
public:
    enum class Ends { All, Any, First };

    GroupStep(Ends ends, std::vector<std::shared_ptr<tempo::detail::RouteStep>> steps)
        : ends_(ends), steps_(std::move(steps)) {}

    void initialize() override {
        running_.assign(steps_.size(), true);
        for (auto& step : steps_) step->initialize();
    }
    void execute() override {
        for (std::size_t i = 0; i < steps_.size(); ++i) {
            if (!running_[i]) continue;
            steps_[i]->execute();
            if (steps_[i]->is_finished()) {
                running_[i] = false;
                steps_[i]->end(false);
            }
        }
    }
    bool is_finished() override {
        if (ends_ == Ends::First) return !running_.front();
        if (ends_ == Ends::Any) {
            return std::find(running_.begin(), running_.end(), false) != running_.end();
        }
        return std::find(running_.begin(), running_.end(), true) == running_.end();
    }
    void end(bool /*interrupted*/) override {
        for (std::size_t i = 0; i < steps_.size(); ++i) {
            if (running_[i]) steps_[i]->end(true);
        }
    }

private:
    Ends ends_;
    std::vector<std::shared_ptr<tempo::detail::RouteStep>> steps_;
    std::vector<bool> running_;
};

/// a wait of `seconds` on a clock.
class WaitStep final : public tempo::detail::RouteStep {
public:
    WaitStep(double seconds, const double* clock) : seconds_(seconds), clock_(clock) {}
    void initialize() override { started_ = *clock_; }
    void execute() override {}
    bool is_finished() override { return *clock_ - started_ >= seconds_ - 1e-9; }
    void end(bool) override {}

private:
    double seconds_;
    const double* clock_;
    double started_ = 0.0;
};

class Harness {
public:
    static constexpr double kDt = 0.02;

    /// one loop of a run: which step ran, whether it was connecting, the pose
    /// it read, the speeds commanded that loop, and the reference pose the
    /// connecting drive, or else the route, commanded, if any.
    struct Tick {
        double t;
        std::size_t step;
        bool connecting;
        Pose2d pose;
        tempo::detail::RobotSpeeds speeds{};
        std::optional<Pose2d> reference;
    };

    /// the leaves of one run of a Setlist, compiled in order with one AutoRun.
    struct Compiled {
        std::shared_ptr<tempo::detail::AutoRun> run;
        std::unique_ptr<tempo::detail::RouteCompiler> compiler;
        std::vector<std::shared_ptr<tempo::detail::RouteStep>> steps;
        /// indices into `steps` of the route leaves.
        std::vector<std::size_t> routes;
        /// for each route leaf, what its hook commands hold beside the drivetrain.
        std::vector<std::vector<const void*>> route_requirements;
        /// the kind of every group, in the order assembly finished them.
        std::vector<tempo::detail::SetlistAccess::NodeKind> groups;
    };

    /// the drivetrain subsystem, named so console lines read naturally.
    Subsystem drive{"Drive"};
    double t = 100.0;
    /// the clock times at which the pose getter has no pose to give.
    std::function<bool(double)> pose_lost = [](double) { return false; };
    /// whether the pose reset callback throws.
    bool reset_throws = false;
    /// the furthest x the pose reads, so a robot can settle short of a target.
    double reads_x_up_to = std::numeric_limits<double>::infinity();
    std::vector<Tick> ticks;
    std::vector<Pose2d> resets;
    FakeScheduler scheduler;
    /// the leaves the latest root run compiled, shared with its tree, and the
    /// ones compiled before it, kept alive for a test that still reads them
    /// once its root has compiled the next run ahead.
    Compiled latest_root;
    /// whether the trees the harness assembles run a nested Setlist's
    /// finally_do actions as it ends, as the adapters' trees do
    bool run_finally = false;
    std::vector<Compiled> earlier_roots;

    /// let go of every compiled run the harness keeps.
    void forget_roots() {
        latest_root = Compiled{};
        earlier_roots.clear();
    }

    /// make room for a root's next compiled run in `latest_root`.
    void next_root() {
        earlier_roots.push_back(std::move(latest_root));
        latest_root = Compiled{};
    }

    explicit Harness(std::vector<const Subsystem*> subsystems = {})
        : scheduler(tempo::detail::with_native_hooks(fake_ops())),
          ops_(tempo::detail::with_native_hooks(fake_ops(with_drive(std::move(subsystems), &drive)))) {
        tempo::detail::install_command_ops(ops_);
    }
    ~Harness() {
        free_sim();
        tempo::detail::reset_command_ops_for_testing();
    }
    Harness(const Harness&) = delete;
    Harness& operator=(const Harness&) = delete;

    const tempo::detail::CommandOps& ops() const { return ops_; }

    /// put the robot at `at`, at rest.
    void place(const Pose2d& at) {
        pose_ = at;
        free_sim();
        sim_ = tempo::native::symbols().sim_physics_new(
            at.x_m, at.y_m, at.heading_rad, kDt, 0.0, 0.0, 0.0, 0.0, 0.0, 0);
    }

    Pose2d pose() const { return pose_; }

    /// the physics for one loop under the speeds commanded last, then the clock advances.
    void advance() {
        if (sim_ == nullptr) place(pose_);
        double out[8] = {};
        EXPECT_EQ(tempo::native::symbols().sim_physics_step(
                      sim_, speeds_.vx_mps, speeds_.vy_mps, speeds_.omega_rad_ps, out),
                  1);
        pose_ = Pose2d{out[3], out[4], out[5]};
        t += kDt;
    }

    tempo::detail::RouteIo io() {
        tempo::detail::RouteIo io;
        io.pose = [this] {
            const double nan = std::numeric_limits<double>::quiet_NaN();
            if (pose_lost(t)) return Pose2d{nan, nan, nan};
            return Pose2d{std::min(pose_.x_m, reads_x_up_to), pose_.y_m, pose_.heading_rad};
        };
        io.reset_pose = [this](const Pose2d& at) {
            if (reset_throws) throw std::runtime_error("the reset failed");
            resets.push_back(at);
            place(at);
        };
        io.output = [this](const tempo::detail::RobotSpeeds& speeds) {
            speeds_ = speeds;
            writes.push_back({t, "route", speeds});
        };
        io.clock = [this] { return t; };
        return io;
    }

    /// a standalone route command over `factory`, as Composer builds one.
    std::unique_ptr<tempo::detail::RouteCommandCore> standalone(
            tempo::detail::RouteCommandCore::RuntimeFactory factory) {
        tempo::detail::HookPolicy hooks;
        hooks.scheduler = scheduler.port();
        return std::make_unique<tempo::detail::RouteCommandCore>(std::move(factory), io(), ops_,
                                                                 std::move(hooks));
    }

    /// a route command built by hand over `factory`: it holds the drivetrain
    /// alone and schedules its hooks on their own.
    std::unique_ptr<tempo::detail::RouteCommandCore> hand_built(
            tempo::detail::RouteCommandCore::RuntimeFactory factory) {
        tempo::detail::HookPolicy hooks;
        hooks.inline_hooks = false;
        hooks.held = {&drive};
        hooks.scheduler = scheduler.port();
        return std::make_unique<tempo::detail::RouteCommandCore>(std::move(factory), io(), ops_,
                                                                 std::move(hooks));
    }

    /// compile `setlist`'s leaves in order, sharing one run.
    Compiled compile(tempo::Setlist& setlist) {
        return compile(tempo::detail::SetlistAccess::freeze(setlist));
    }

    Compiled compile(
            const std::shared_ptr<const tempo::detail::SetlistAccess::Definition>& definition) {
        using Access = tempo::detail::SetlistAccess;
        Compiled compiled;
        compiled.run = std::make_shared<tempo::detail::AutoRun>(ops_);
        compiled.run->set_auto_name(Access::name(*definition));
        compiled.compiler = std::make_unique<tempo::detail::RouteCompiler>(
            compiled.run, ops_, [this] { return io(); });
        std::function<void(const std::shared_ptr<const Access::Node>&)> visit =
            [&](const std::shared_ptr<const Access::Node>& node) {
                switch (Access::kind(*node)) {
                    case Access::NodeKind::Composer:
                        compiled.routes.push_back(compiled.steps.size());
                        compiled.steps.push_back(compiled.compiler->compile(
                            Access::composer(*node), Access::run(*node).whole(),
                            Access::first_candidate(*definition, node.get())));
                        return;
                    case Access::NodeKind::Opaque: {
                        const auto& opaque = Access::opaque(*node);
                        compiled.steps.push_back(std::make_shared<tempo::detail::CommandLeafCore>(
                            const_cast<void*>(opaque.identity),
                            opaque.drive_owning.value_or(false), compiled.run, ops_));
                        return;
                    }
                    case Access::NodeKind::Wait:
                        return;
                    default:
                        for (const auto& child : Access::children(*node)) visit(child);
                }
            };
        visit(Access::root(*definition));
        return compiled;
    }

    /// compile `setlist`'s top-level steps in order, each whole, sharing one
    /// run: a branch compiles to one step holding both of its sides, over the
    /// stand-in parts. `routes` indexes the top-level route steps.
    Compiled compile_top(tempo::Setlist& setlist) {
        using Access = tempo::detail::SetlistAccess;
        auto definition = Access::freeze(setlist);
        Compiled compiled;
        compiled.run = std::make_shared<tempo::detail::AutoRun>(ops_);
        compiled.run->set_auto_name(Access::name(*definition));
        compiled.compiler = std::make_unique<tempo::detail::RouteCompiler>(
            compiled.run, ops_, [this] { return io(); });
        const auto parts = tree_parts();
        for (const auto& child : Access::children(*Access::root(*definition))) {
            if (Access::kind(*child) == Access::NodeKind::Composer) {
                compiled.routes.push_back(compiled.steps.size());
            }
            compiled.steps.push_back(tempo::detail::assemble_node(
                child, *definition, *compiled.compiler, ops_, parts));
        }
        // adjacent route steps link as the top-level sequence links them
        for (std::size_t i = 0; i + 1 < compiled.steps.size(); ++i) {
            auto* step = connecting_step(*compiled.steps[i]);
            auto* following = connecting_step(*compiled.steps[i + 1]);
            if (step != nullptr && following != nullptr) step->link_next(*following);
        }
        return compiled;
    }

    /// compile `setlist`'s top-level steps and run them in order, sharing one
    /// run whose clock starts now.
    Compiled run_top_steps(tempo::Setlist& setlist, double max_s_per_step) {
        Compiled compiled = compile_top(setlist);
        compiled.run->mark_start(t);
        for (std::size_t i = 0; i < compiled.steps.size(); ++i) {
            EXPECT_TRUE(run_step(compiled, i, max_s_per_step)) << "step " << i << " did not finish";
        }
        return compiled;
    }

    /// stand-in steps for each kind of node, recording each run's leaves in
    /// `latest_root` as the core assembles them.
    tempo::detail::TreeParts<std::shared_ptr<tempo::detail::RouteStep>> tree_parts() {
        using Kind = tempo::detail::SetlistAccess::NodeKind;
        using Step = std::shared_ptr<tempo::detail::RouteStep>;
        tempo::detail::TreeParts<Step> parts;
        parts.route = [this](std::unique_ptr<tempo::detail::RouteStep> route,
                             const std::vector<const void*>& requirements) {
            Step step = std::move(route);
            latest_root.routes.push_back(latest_root.steps.size());
            latest_root.route_requirements.push_back(requirements);
            latest_root.steps.push_back(step);
            return step;
        };
        parts.leaf = [this](const tempo::detail::OpaqueRunnable& opaque,
                            const std::shared_ptr<tempo::detail::AutoRun>& run) {
            Step step = std::make_shared<tempo::detail::CommandLeafCore>(
                const_cast<void*>(opaque.identity), opaque.drive_owning.value_or(false), run,
                ops_);
            latest_root.steps.push_back(step);
            return step;
        };
        parts.wait = [this](double seconds) -> Step {
            return std::make_shared<WaitStep>(seconds, &t);
        };
        parts.group = [this](Kind kind, std::vector<Step> children) -> Step {
            latest_root.groups.push_back(kind);
            switch (kind) {
                case Kind::Parallel:
                    return std::make_shared<GroupStep>(GroupStep::Ends::All, std::move(children));
                case Kind::Race:
                    return std::make_shared<GroupStep>(GroupStep::Ends::Any, std::move(children));
                case Kind::Deadline:
                    return std::make_shared<GroupStep>(GroupStep::Ends::First,
                                                       std::move(children));
                default:
                    return std::make_shared<SequenceStep>(std::move(children));
            }
        };
        if (run_finally) {
            parts.finally_do = [](Step inner, std::vector<std::function<void()>> actions) -> Step {
                return std::make_shared<FinallyStep>(std::move(inner), std::move(actions));
            };
        }
        parts.branch = [](std::function<bool()> check, Step yes, std::optional<Step> no,
                          const std::shared_ptr<tempo::detail::AutoRun>& run) -> Step {
            std::unique_ptr<tempo::detail::RouteStep> no_step;
            if (no) no_step = std::make_unique<SharedStep>(std::move(*no));
            return std::make_shared<tempo::detail::BranchCore>(
                std::move(check), std::make_unique<SharedStep>(std::move(yes)),
                std::move(no_step), run);
        };
        return parts;
    }

    /// the root command a Setlist hands out, over its tree as the core
    /// assembles it. Each run's leaves are kept in `latest_root`.
    std::unique_ptr<tempo::detail::RootRunCore> root(tempo::Setlist& setlist,
                                                     tempo::detail::SchedulerPort port = {}) {
        using Access = tempo::detail::SetlistAccess;
        auto definition = Access::freeze(setlist);
        if (!port.runs_directly) port = scheduler.port();
        return std::make_unique<tempo::detail::RootRunCore>(
            [this, definition] {
                next_root();
                auto assembled = tempo::detail::assemble_tree(
                    *definition, ops_, [this] { return io(); }, tree_parts());
                latest_root.run = assembled.run;
                tempo::detail::RootRunCore::Compiled compiled;
                compiled.tree = std::make_unique<SharedStep>(std::move(assembled.tree));
                compiled.run = assembled.run;
                compiled.routes = assembled.routes;
                return compiled;
            },
            [this] { return t; }, std::move(port));
    }

    /// run `step` from initialize to its end, a loop at a time, as the
    /// scheduler would run it directly, or with `direct` false as a member of
    /// a larger command: execute, then is_finished, then end, then whatever it
    /// scheduled. `every_loop` runs after each execute. Returns whether it
    /// finished within `max_s`; one that did not is interrupted.
    bool run(tempo::detail::RouteStep& step, std::size_t index, double max_s,
             const std::function<void()>& every_loop = {}, bool direct = true) {
        scheduler.direct = direct;
        step.initialize();
        const double until = t + max_s;
        while (t < until) {
            scheduler.begin_loop();
            step.execute();
            if (every_loop) every_loop();
            std::optional<Pose2d> reference;
            if (auto* route = connecting_step(step); route != nullptr && route->connecting()) {
                reference = route->last_connector()->reference_now();
            } else if (route != nullptr && route->route_started()) {
                reference = route->route().reference_now();
            }
            const bool done = step.is_finished();
            if (done) {
                step.end(false);
                scheduler.direct = false;
            }
            ticks.push_back({t, index, connecting(step), pose_, speeds_, reference});
            scheduler.loop();
            advance();
            if (done) return true;
        }
        step.end(true);
        scheduler.direct = false;
        return false;
    }

    /// loops of the scheduler stand-in alone, until nothing it runs is left or `max_s` passes.
    void run_scheduled(double max_s) {
        const double until = t + max_s;
        while (t < until && !scheduler.idle()) {
            scheduler.begin_loop();
            scheduler.loop();
            advance();
        }
    }

    /// run step `index` of `compiled` in its run, inside the auto that runs it.
    bool run_step(Compiled& compiled, std::size_t index, double max_s) {
        auto run = compiled.run;
        return this->run(*compiled.steps[index], index, max_s, [run] { run->execute(); }, false);
    }

    /// compile `setlist` and run every leaf in order, sharing one run whose
    /// clock starts now.
    Compiled run_steps(tempo::Setlist& setlist, double max_s_per_step) {
        Compiled compiled = compile(setlist);
        compiled.run->mark_start(t);
        for (std::size_t i = 0; i < compiled.steps.size(); ++i) {
            EXPECT_TRUE(run_step(compiled, i, max_s_per_step)) << "step " << i << " did not finish";
        }
        return compiled;
    }

    static tempo::detail::RunStepCore* connecting_step(tempo::detail::RouteStep& step) {
        if (auto* shared = dynamic_cast<SharedStep*>(&step)) return connecting_step(shared->inner());
        return dynamic_cast<tempo::detail::RunStepCore*>(&step);
    }

    static bool connected(tempo::detail::RouteStep& step) {
        auto* route = connecting_step(step);
        return route != nullptr && route->connected();
    }

    /// the speeds commanded last.
    const tempo::detail::RobotSpeeds& speeds() const { return speeds_; }
    /// the speeds the next loop's physics runs under, as a team's own drivetrain
    /// command sets them.
    void command(const tempo::detail::RobotSpeeds& speeds) {
        speeds_ = speeds;
        writes.push_back({t, "command", speeds});
    }

    /// one write to the drivetrain: the loop's clock, who wrote, and the speeds.
    struct Write {
        double t;
        std::string by;
        tempo::detail::RobotSpeeds speeds;
    };
    /// every write to the drivetrain, in order.
    std::vector<Write> writes;

    /// the first tick of `step`'s route after its connecting drive, or ticks.size().
    std::size_t route_start(std::size_t step) const {
        for (std::size_t i = 0; i < ticks.size(); ++i) {
            if (ticks[i].step == step && !ticks[i].connecting) return i;
        }
        return ticks.size();
    }

    /// the pose on the last tick of `step`.
    std::optional<Pose2d> last_pose(std::size_t step) const {
        std::optional<Pose2d> last;
        for (const Tick& tick : ticks) {
            if (tick.step == step) last = tick.pose;
        }
        return last;
    }

private:
    static std::vector<const Subsystem*> with_drive(std::vector<const Subsystem*> subsystems,
                                                    const Subsystem* drive) {
        subsystems.push_back(drive);
        return subsystems;
    }

    static bool connecting(tempo::detail::RouteStep& step) {
        auto* route = connecting_step(step);
        return route != nullptr && route->connecting();
    }

    void free_sim() {
        if (sim_ != nullptr) {
            tempo::native::symbols().sim_physics_free(sim_);
            sim_ = nullptr;
        }
    }

    tempo::detail::CommandOps ops_;
    Pose2d pose_{0, 0, 0};
    tempo::detail::RobotSpeeds speeds_{};
    void* sim_ = nullptr;
};

inline double distance(const Pose2d& pose, const Translation2d& point) {
    return std::hypot(pose.x_m - point.x_m, pose.y_m - point.y_m);
}

/// what a body writes to stderr.
inline std::string capture_stderr(const std::function<void()>& body) {
    ::tempo::testing::capture_stderr();
    body();
    return ::tempo::testing::captured_stderr();
}

constexpr const char* kPack = R"toml(
[meta]
name = "SetlistRoute"
year = 2026
schemaVersion = 1
tempoVersion = "^1.0"
[field]
lengthM = 20.0
widthM = 20.0
origin = "alwaysBlue"
[mirroring.alliance]
strategy = "centerRotate"
fieldCenterM = [10.0, 10.0]
[mirroring.naming]
allianceSwaps = []
symmetrySwaps = []
)toml";

}  // namespace setlist_test
