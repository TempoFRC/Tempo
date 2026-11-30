// the scheduler-facing core the WPILib adapter forwards to, under a stand-in
// for the WPILib C++ command scheduler: a schedule starts at once and takes its
// subsystems from the commands holding them, a finishing command releases what
// it declares after its End, a command the scheduler owns is freed only when it
// finishes, and free subsystems go to their default commands at the end of each
// loop. The owner commands here forward to `HandOffCommand` as the adapter's
// root, direct route and direct-schedule wrapper do; the tail commands forward
// to `RecoveryTail` and report to `TailOwner` as the adapter's tail command does.

#include "internal/AllianceSource.h"
#include <gtest/gtest.h>
#include <nlohmann/json.hpp>

#include <algorithm>
#include <fstream>
#include <functional>
#include <limits>
#include <map>
#include <stdexcept>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "internal/DirectRuns.h"
#include "internal/SchedulerCore.h"
#include "internal/TreeAssembly.h"
#include "setlist_harness.h"
#include "test_time.h"
#include "geometry.h"

namespace {

using Access = tempo::detail::SetlistAccess;
using setlist_test::capture_stderr;
using setlist_test::FakeCommand;
using setlist_test::Harness;
using setlist_test::Subsystem;

/// a command the stand-in runs; its address is its handle.
struct Command {
    std::string name;
    std::function<std::vector<const void*>()> requirements = [] {
        return std::vector<const void*>{};
    };
    std::function<bool()> cancel_incoming = [] { return false; };
    std::function<void()> initialize = [] {};
    std::function<void()> execute = [] {};
    std::function<bool()> is_finished = [] { return false; };
    std::function<void(bool)> end = [](bool) {};

    tempo::CommandHandle handle() { return this; }
};

/// the WPILib C++ command scheduler's rules, as the 2026 CommandScheduler.cpp
/// applies them, over `Command`s it knows by handle. With `defers_in_loop` set
/// it follows the Java scheduler instead in one respect: a schedule or cancel
/// made while it runs commands waits until they have run, the schedules first.
class FrcScheduler final : public tempo::detail::SchedulerBackend {
public:
    /// runs at the top of every loop, where the adapter's reaper subsystem runs.
    std::function<void()> at_top;
    bool defers_in_loop = false;

    void know(tempo::CommandHandle handle, Command* command) { known_[handle] = command; }

    bool is_scheduled(tempo::CommandHandle handle) const override {
        return std::find(scheduled_.begin(), scheduled_.end(), handle) != scheduled_.end();
    }

    /// schedules this stand-in turns away, as a scheduler that refuses them would.
    std::function<bool(tempo::CommandHandle)> refuse;

    void schedule(tempo::CommandHandle handle) override {
        if (in_loop_ && defers_in_loop) {
            to_schedule_.push_back(handle);
            return;
        }
        Command& command = *known_.at(handle);
        if (is_scheduled(handle)) return;
        if (refuse && refuse(handle)) return;
        const std::vector<const void*> requirements = command.requirements();
        std::vector<tempo::CommandHandle> intersection;
        bool interruptible = true;
        for (const auto& [subsystem, holder] : requirements_) {
            if (std::find(requirements.begin(), requirements.end(), subsystem) ==
                requirements.end()) {
                continue;
            }
            interruptible = interruptible && !known_.at(holder)->cancel_incoming();
            intersection.push_back(holder);
        }
        if (!interruptible) return;
        for (tempo::CommandHandle holder : intersection) cancel(holder);
        scheduled_.push_back(handle);
        for (const void* subsystem : requirements) requirements_[subsystem] = handle;
        command.initialize();
        for (const auto& action : init_actions_) action(handle);
    }

    void cancel(tempo::CommandHandle handle) override {
        if (in_loop_ && defers_in_loop) {
            to_cancel_.push_back(handle);
            return;
        }
        if (!is_scheduled(handle)) return;
        std::erase(scheduled_, handle);
        known_.at(handle)->end(true);
        for (const auto& action : end_actions_) action(handle);
        std::erase_if(requirements_, [handle](const auto& entry) { return entry.second == handle; });
    }

    void on_command_end(std::function<void(tempo::CommandHandle)> action) override {
        end_actions_.push_back(std::move(action));
    }

    void on_command_initialize(std::function<void(tempo::CommandHandle)> action) override {
        init_actions_.push_back(std::move(action));
    }

    void on_loop_start(std::function<void()> action) override {
        loop_start_actions_.push_back(std::move(action));
        loop_start_registered_ = true;
    }

    void keep_loop_start() override { loop_start_registered_ = true; }

    /// the frc2 stand-in starts or refuses a schedule at once; one that defers
    /// schedules inside its loop does not.
    bool schedules_at_once() const override { return !defers_in_loop; }

    /// drop every subsystem, the loop-start marker among them.
    void unregister_all_subsystems() { loop_start_registered_ = false; }

    tempo::CommandHandle requiring(const void* subsystem) const override {
        auto found = requirements_.find(subsystem);
        return found != requirements_.end() ? found->second : nullptr;
    }

    tempo::CommandHandle default_command(const void* subsystem) const override {
        auto found = defaults_.find(subsystem);
        return found != defaults_.end() ? found->second : nullptr;
    }

    std::string name(tempo::CommandHandle handle) const override {
        return known_.at(handle)->name;
    }

    /// schedule `command` for the scheduler to own, which frees it only when it finishes.
    void schedule_owned(std::shared_ptr<Command> command) {
        tempo::CommandHandle handle = command->handle();
        know(handle, command.get());
        owned_[handle] = std::move(command);
        schedule(handle);
    }

    void set_default(const void* subsystem, Command& command) {
        know(command.handle(), &command);
        defaults_[subsystem] = command.handle();
    }

    void run() {
        if (loop_start_registered_) {
            for (const auto& action : loop_start_actions_) action();
        }
        if (at_top) at_top();
        in_loop_ = true;
        const std::vector<tempo::CommandHandle> snapshot = scheduled_;
        for (tempo::CommandHandle handle : snapshot) {
            if (!is_scheduled(handle)) continue;
            Command& command = *known_.at(handle);
            command.execute();
            if (!command.is_finished()) continue;
            std::erase(scheduled_, handle);
            command.end(false);
            for (const auto& action : end_actions_) action(handle);
            for (const void* subsystem : command.requirements()) requirements_.erase(subsystem);
            owned_.erase(handle);
        }
        in_loop_ = false;
        const std::vector<tempo::CommandHandle> starting = std::move(to_schedule_);
        const std::vector<tempo::CommandHandle> ending = std::move(to_cancel_);
        to_schedule_.clear();
        to_cancel_.clear();
        for (tempo::CommandHandle handle : starting) schedule(handle);
        for (tempo::CommandHandle handle : ending) cancel(handle);
        for (const auto& [subsystem, command] : defaults_) {
            if (requirements_.find(subsystem) == requirements_.end()) schedule(command);
        }
    }

    std::size_t owned() const { return owned_.size(); }

private:
    std::map<tempo::CommandHandle, Command*> known_;
    std::vector<tempo::CommandHandle> scheduled_;
    std::map<const void*, tempo::CommandHandle> requirements_;
    std::map<const void*, tempo::CommandHandle> defaults_;
    std::map<tempo::CommandHandle, std::shared_ptr<Command>> owned_;
    std::vector<std::function<void(tempo::CommandHandle)>> end_actions_;
    std::vector<std::function<void(tempo::CommandHandle)>> init_actions_;
    std::vector<std::function<void()>> loop_start_actions_;
    bool loop_start_registered_ = false;
    bool in_loop_ = false;
    std::vector<tempo::CommandHandle> to_schedule_;
    std::vector<tempo::CommandHandle> to_cancel_;
};

/// what the adapter's root, direct route and direct-schedule wrapper do with a
/// `HandOffCommand`: its requirements less what went to its tails, and letting
/// a tail take a subsystem from it as it ends.
struct OwnerCommand : Command {
    OwnerCommand(std::unique_ptr<tempo::detail::RouteStep> step,
                 std::shared_ptr<tempo::detail::SchedulerIdentity> identity,
                 std::vector<const void*> declared, std::string owner_name)
        : owner(std::move(step), std::move(identity), owner_name) {
        name = std::move(owner_name);
        requirements = [this, declared] {
            std::vector<const void*> held;
            for (const void* subsystem : declared) {
                if (!owner.released(subsystem)) held.push_back(subsystem);
            }
            return held;
        };
        cancel_incoming = [] { return false; };
        initialize = [this] { owner.initialize(handle()); };
        execute = [this] { owner.execute(); };
        is_finished = [this] { return owner.is_finished(); };
        end = [this](bool interrupted) {
            ends.push_back(interrupted ? "interrupted" : "finished");
            owner.end(interrupted);
        };
    }

    tempo::detail::HandOffCommand owner;
    std::vector<std::string> ends;
};

/// a sequence as the WPILib C++ `SequentialCommandGroup` runs one. Ended from
/// inside a member's call, it marks its index invalid; the member's call then
/// returns into `execute`, which asks that member whether it finished, ends it
/// again, and steps the index past invalid, back to the first member, which it
/// starts again.
class Frc2Sequence final : public tempo::detail::RouteStep {
public:
    explicit Frc2Sequence(std::vector<std::shared_ptr<tempo::detail::RouteStep>> steps)
        : steps_(std::move(steps)) {}

    void initialize() override {
        index_ = 0;
        if (!steps_.empty()) steps_[0]->initialize();
    }
    void execute() override {
        if (steps_.empty()) return;
        auto& current = steps_[index_];
        current->execute();
        if (current->is_finished()) {
            current->end(false);
            ++index_;
            if (index_ < steps_.size()) steps_[index_]->initialize();
        }
    }
    void end(bool interrupted) override {
        if (interrupted && !steps_.empty() && index_ != kInvalid && index_ < steps_.size()) {
            steps_[index_]->end(interrupted);
        }
        index_ = kInvalid;
    }
    bool is_finished() override { return index_ == steps_.size(); }

private:
    static constexpr std::size_t kInvalid = std::numeric_limits<std::size_t>::max();
    std::vector<std::shared_ptr<tempo::detail::RouteStep>> steps_;
    std::size_t index_ = kInvalid;
};

using StepPtr = std::shared_ptr<tempo::detail::RouteStep>;

/// a parallel group as the WPILib C++ `ParallelCommandGroup` runs one. Ended
/// from inside a member's call, it goes on over the members it still counts as
/// running, each already ended.
class Frc2Parallel final : public tempo::detail::RouteStep {
public:
    explicit Frc2Parallel(std::vector<StepPtr> steps) {
        for (auto& step : steps) members_.emplace_back(std::move(step), false);
    }
    void initialize() override {
        for (auto& [step, running] : members_) {
            step->initialize();
            running = true;
        }
    }
    void execute() override {
        for (auto& [step, running] : members_) {
            if (!running) continue;
            step->execute();
            if (step->is_finished()) {
                step->end(false);
                running = false;
            }
        }
    }
    void end(bool interrupted) override {
        if (!interrupted) return;
        for (auto& [step, running] : members_) {
            if (running) step->end(true);
        }
    }
    bool is_finished() override {
        return std::none_of(members_.begin(), members_.end(),
                            [](const auto& member) { return member.second; });
    }

private:
    std::vector<std::pair<StepPtr, bool>> members_;
};

/// a race as the WPILib C++ `ParallelRaceGroup` runs one: every member runs
/// each loop, and ending ends every member.
class Frc2Race final : public tempo::detail::RouteStep {
public:
    explicit Frc2Race(std::vector<StepPtr> steps) : members_(std::move(steps)) {}
    void initialize() override {
        finished_ = false;
        for (auto& step : members_) step->initialize();
    }
    void execute() override {
        for (auto& step : members_) {
            step->execute();
            if (step->is_finished()) finished_ = true;
        }
    }
    void end(bool) override {
        for (auto& step : members_) step->end(!step->is_finished());
    }
    bool is_finished() override { return finished_; }

private:
    std::vector<StepPtr> members_;
    bool finished_ = false;
};

/// a deadline group as the WPILib C++ `ParallelDeadlineGroup` runs one; its
/// first member is the deadline.
class Frc2Deadline final : public tempo::detail::RouteStep {
public:
    explicit Frc2Deadline(std::vector<StepPtr> steps) {
        for (auto& step : steps) members_.emplace_back(std::move(step), false);
    }
    void initialize() override {
        for (auto& [step, running] : members_) {
            step->initialize();
            running = true;
        }
        finished_ = false;
    }
    void execute() override {
        for (auto& [step, running] : members_) {
            if (!running) continue;
            step->execute();
            if (step->is_finished()) {
                step->end(false);
                running = false;
                if (step == members_.front().first) finished_ = true;
            }
        }
    }
    void end(bool) override {
        for (auto& [step, running] : members_) {
            if (running) step->end(true);
        }
    }
    bool is_finished() override { return finished_; }

private:
    std::vector<std::pair<StepPtr, bool>> members_;
    bool finished_ = false;
};

/// a decorator: runs `inner` and declares what it declared when wrapped.
std::shared_ptr<Command> decorate(Command& inner, std::string name) {
    auto wrapper = std::make_shared<Command>();
    wrapper->name = std::move(name);
    const std::vector<const void*> declared = inner.requirements();
    wrapper->requirements = [declared] { return declared; };
    wrapper->cancel_incoming = [&inner] { return inner.cancel_incoming(); };
    wrapper->initialize = [&inner] { inner.initialize(); };
    wrapper->execute = [&inner] { inner.execute(); };
    wrapper->is_finished = [&inner] { return inner.is_finished(); };
    wrapper->end = [&inner](bool interrupted) { inner.end(interrupted); };
    return wrapper;
}

class SchedulerCoreTest : public ::testing::Test {
protected:
    void SetUp() override {
        tempo::detail::RobotConfig config;
        config.robot_radius_m = 0.2;
        tempo::Tempo::use_game_pack_for_testing(tempo::GamePack::from_toml(setlist_test::kPack));
        tempo::Tempo::configure(config);
        tempo::detail::alliance_source_for_testing([] { return tempo::Alliance::Blue; });
        harness_ = std::make_unique<Harness>(
            std::vector<const Subsystem*>{&intake_, &leds_, &wheel_});
        tails_ = std::make_unique<tempo::detail::TailOwner>(
            frc_, [this](tempo::detail::RecoveryTail& tail, tempo::detail::TailOwner& owner) {
                auto command = std::make_shared<Command>();
                command->name = tail.name();
                command->requirements = [&tail] {
                    std::vector<const void*> held;
                    for (const void* token : tail.requirements()) {
                        if (token != tempo::detail::drive_requirement_token()) {
                            held.push_back(token);
                        }
                    }
                    return held;
                };
                command->cancel_incoming = [&tail] { return tail.cancel_incoming(); };
                command->initialize = [&tail] { tail.initialize(); };
                command->execute = [&tail] { tail.execute(); };
                command->is_finished = [&tail] { return tail.is_finished(); };
                command->end = [&tail, &owner](bool interrupted) {
                    tail.end(interrupted);
                    owner.ended(tail);
                };
                frc_.know(command->handle(), command.get());
                return tempo::detail::TailOwner::TailCommand{command->handle(), command};
            });
        frc_.at_top = [this] { tails_->reap(); };
        frc_.set_default(tempo::detail::drive_requirement_token(), drive_default_);
        frc_.set_default(&intake_, intake_default_);
        drive_default_.initialize = [this] { ++drive_defaults_; };
        intake_default_.initialize = [this] { ++intake_defaults_; };
        drive_default_.requirements = [] {
            return std::vector<const void*>{tempo::detail::drive_requirement_token()};
        };
        intake_default_.requirements = [this] { return std::vector<const void*>{&intake_}; };
    }
    void TearDown() override {
        tails_->clear_for_testing();
        tails_.reset();
        harness_.reset();
        tempo::Tempo::reset_for_testing();
    }

    Harness& h() { return *harness_; }

    FakeCommand probe(std::string name, int finish_after, std::vector<const void*> requirements) {
        FakeCommand command{std::move(name), std::move(requirements), finish_after};
        command.clock = &h().t;
        return command;
    }

    /// `probe` as a command the stand-in runs by its handle.
    Command& known(FakeCommand& probe) {
        auto command = std::make_unique<Command>();
        const tempo::detail::CommandOps& ops = h().ops();
        tempo::CommandHandle handle = probe.handle();
        command->name = probe.name;
        command->requirements = [&probe] { return probe.requirements; };
        command->cancel_incoming = [&probe] { return probe.cancel_incoming; };
        command->initialize = [&ops, handle] { ops.initialize(handle); };
        command->execute = [&ops, handle] { ops.execute(handle); };
        command->is_finished = [&ops, handle] { return ops.is_finished(handle); };
        command->end = [&ops, handle](bool interrupted) { ops.end(handle, interrupted); };
        frc_.know(handle, command.get());
        adapters_.push_back(std::move(command));
        return *adapters_.back();
    }

    static tempo::Composer route() {
        return tempo::Composer::start_at(2, 2, 0).reset_odometry(true);
    }

    /// a route whose two legs both give up, starting `first` and then `second`.
    static tempo::Composer two_recoveries(FakeCommand& first, FakeCommand& second) {
        auto path = route();
        path.limits(0.15, 0.5, 1.0);
        path.to(6, 2).give_up_after(0.4).run_on_failure(first.handle());
        path.to(6, 4).give_up_after(0.4).run_on_failure(second.handle());
        return path;
    }

    /// a native step with its requirements.
    static tempo::detail::OpaqueRunnable setlist_step(FakeCommand& command) {
        auto runnable = Access::make_opaque(std::make_shared<int>(0), &command,
                                            command.requirements, false);
        runnable.name = command.name;
        return runnable;
    }

    /// the command a Setlist hands out, as the adapter builds it, with its identity.
    std::shared_ptr<OwnerCommand> root_command(tempo::Setlist& list) {
        auto identity = std::make_shared<tempo::detail::SchedulerIdentity>();
        auto definition = Access::freeze(list);
        auto root = h().root(list, tempo::detail::make_scheduler_port(frc_, identity,
                                                                       tails_.get()));
        return std::make_shared<OwnerCommand>(
            std::move(root), identity, *Access::requirements(Access::metadata(*definition)),
            Access::name(*definition));
    }

    /// `root_command`, with its groups run as the WPILib C++ groups run them.
    std::shared_ptr<OwnerCommand> frc2_root_command(tempo::Setlist& list) {
        using Kind = Access::NodeKind;
        auto identity = std::make_shared<tempo::detail::SchedulerIdentity>();
        auto definition = Access::freeze(list);
        auto parts = h().tree_parts();
        parts.group = [](Kind kind, std::vector<StepPtr> children) -> StepPtr {
            if (kind == Kind::Parallel) return std::make_shared<Frc2Parallel>(std::move(children));
            if (kind == Kind::Race) return std::make_shared<Frc2Race>(std::move(children));
            if (kind == Kind::Deadline) return std::make_shared<Frc2Deadline>(std::move(children));
            return std::make_shared<Frc2Sequence>(std::move(children));
        };
        auto root = std::make_unique<tempo::detail::RootRunCore>(
            [this, definition, parts] {
                h().next_root();
                auto assembled = tempo::detail::assemble_tree(
                    *definition, h().ops(), [this] { return h().io(); }, parts);
                tempo::detail::RootRunCore::Compiled compiled;
                compiled.tree = std::make_unique<setlist_test::SharedStep>(std::move(assembled.tree));
                compiled.run = assembled.run;
                compiled.routes = assembled.routes;
                return compiled;
            },
            [this] { return h().t; },
            tempo::detail::make_scheduler_port(frc_, identity, tails_.get()));
        return std::make_shared<OwnerCommand>(
            std::move(root), identity, *Access::requirements(Access::metadata(*definition)),
            Access::name(*definition));
    }

    /// the root's run loop, under the command the scheduler knows.
    static tempo::detail::RootRunCore& core_of(OwnerCommand& root) {
        return dynamic_cast<tempo::detail::RootRunCore&>(root.owner.step());
    }

    /// a group made by `group` of a route and a nested Setlist, whose route's
    /// hook cancels the auto as it starts. The auto ends; every member ends
    /// once, as the outermost call of the auto returns, and none runs after the
    /// cancel.
    void expect_a_cancel_inside_a_group_to_end_every_member_once(
            const std::function<void(tempo::Setlist&, tempo::Composer&, tempo::Setlist&)>& group) {
        auto cancel = probe("cancel", -1, {&intake_});
        auto hold = probe("hold", -1, {&leds_});
        known(cancel);
        auto path = route();
        path.to(4, 2).run(0, 1, cancel.handle());
        auto nested = tempo::Setlist::named("nested");
        Access::run(nested, setlist_step(hold));
        auto list = tempo::Setlist::named("cancelled inside a group");
        group(list, path, nested);
        auto root = frc2_root_command(list);
        frc_.know(root->handle(), root.get());
        std::size_t retired_while_ticking = 0;
        int hold_executes_at_cancel = -1;
        cancel.on_initialize = [&] {
            frc_.cancel(root->handle());
            retired_while_ticking = core_of(*root).retired_for_testing();
            hold_executes_at_cancel = hold.executes;
        };
        frc_.schedule(root->handle());
        for (int i = 0; i < 3; ++i) loop();

        EXPECT_FALSE(frc_.is_scheduled(root->handle()));
        EXPECT_EQ(root->ends, (std::vector<std::string>{"interrupted"}));
        EXPECT_EQ(retired_while_ticking, 1u) << "the tree ended under its own calls";
        EXPECT_EQ(core_of(*root).retired_for_testing(), 0u) << "the tree outlived the calls";
        EXPECT_EQ(cancel.events, (std::vector<std::string>{"initialize", "interrupted"}));
        EXPECT_EQ(hold.events, (std::vector<std::string>{"initialize", "interrupted"}))
            << "the nested Setlist's step did not end once";
        EXPECT_EQ(hold.executes, hold_executes_at_cancel) << "a step ran after the cancel";
    }

    /// one scheduler loop, then the physics and the clock.
    void loop() {
        frc_.run();
        h().advance();
    }

    /// loops until `command` is no longer scheduled or `max_s` passes.
    bool run_until_done(tempo::CommandHandle command, double max_s) {
        const double until = h().t + max_s;
        while (h().t < until) {
            loop();
            if (!frc_.is_scheduled(command)) return true;
        }
        return false;
    }

    /// a route command built by hand, as the adapter's `TempoCommand` runs one:
    /// it holds its drivetrain alone and schedules its hooks through the stand-in.
    struct HandBuiltRoute {
        std::unique_ptr<tempo::detail::RouteCommandCore> core;
        Command command{"TempoCommand"};
    };

    /// a route command built by hand over `path`, holding `drive`, reading and
    /// driving through `io`, known to the stand-in.
    std::unique_ptr<HandBuiltRoute> hand_built(tempo::Composer& path, const void* drive,
                                               tempo::detail::RouteIo io) {
        auto definition = tempo::detail::ComposerAccess::freeze(path);
        tempo::detail::HookPolicy hooks;
        hooks.inline_hooks = false;
        hooks.held = {drive};
        hooks.scheduler = tempo::detail::make_scheduler_port(frc_, nullptr, nullptr);
        auto route = std::make_unique<HandBuiltRoute>();
        route->core = std::make_unique<tempo::detail::RouteCommandCore>(
            [definition] {
                return tempo::detail::ComposerAccess::new_runtime(
                    definition, tempo::detail::OccurrenceResetPolicy::Authored);
            },
            std::move(io), h().ops(), hooks);
        HandBuiltRoute* self = route.get();
        route->command.requirements = [drive] { return std::vector<const void*>{drive}; };
        route->command.initialize = [self] {
            self->core->set_owner(self->command.handle());
            self->core->initialize();
        };
        route->command.execute = [self] { self->core->execute(); };
        route->command.is_finished = [self] { return self->core->is_finished(); };
        route->command.end = [self](bool interrupted) { self->core->end(interrupted); };
        frc_.know(route->command.handle(), &route->command);
        return route;
    }

    /// two hooks fired on one loop on the intake, the first refusing
    /// interruption: the stand-in starts the first and refuses the second. Only
    /// the first counts as the route's; the second, started later by an
    /// operator, is held from a later hand-built hook like any other command.
    void refused_hook_is_never_the_routes() {
        auto hold = probe("hold", -1, {&intake_});
        hold.cancel_incoming = true;
        auto spin = probe("spin", -1, {&intake_});
        auto grab = probe("grab", -1, {&intake_});
        known(hold);
        known(spin);
        known(grab);
        int loops = 0;
        auto first = route();
        first.to(4, 2)
            .run(tempo::Condition::when([&loops] { return loops >= 3; }), hold.handle())
            .run(tempo::Condition::when([&loops] { return loops >= 3; }), spin.handle());
        auto second = route();
        second.to(4, 2).run(0, 1, grab.handle());
        auto one = hand_built(first, &h().drive, h().io());
        auto two = hand_built(second, &h().drive, h().io());
        bool hold_counted = false;
        bool spin_counted = false;
        const std::string console = capture_stderr([&] {
            frc_.schedule(one->command.handle());
            for (; loops < 1000 && frc_.is_scheduled(one->command.handle()); ++loops) {
                loop();
                hold_counted = hold_counted || frc_.by_route(hold.handle());
                spin_counted = spin_counted || frc_.by_route(spin.handle());
            }
            frc_.schedule(spin.handle());
            EXPECT_FALSE(frc_.by_route(spin.handle()));
            frc_.schedule(two->command.handle());
            EXPECT_TRUE(run_until_done(two->command.handle(), 20.0));
        });
        EXPECT_TRUE(hold_counted) << "the started hook never counted as the route's";
        EXPECT_FALSE(spin_counted) << "the refused hook counted as the route's";
        EXPECT_EQ(hold.events, (std::vector<std::string>{"initialize", "interrupted"}));
        EXPECT_EQ(spin.events, (std::vector<std::string>{"initialize"}));
        EXPECT_TRUE(grab.events.empty()) << "the hook took the operator's subsystem";
        EXPECT_TRUE(frc_.is_scheduled(spin.handle()));
        EXPECT_NE(console.find("[Tempo] hook command 'grab' requires Intake, which 'spin'"
                               " holds; skipped"),
                  std::string::npos) << console;
        frc_.cancel(spin.handle());
    }

    /// a hook the frc2 stand-in refuses as its route schedules it, started by an
    /// operator on the same loop once the refusal no longer holds: the refusal
    /// took it out of the pending schedules as the schedule returned, so the
    /// operator's start is not the route's.
    void a_refused_hook_is_dropped_at_once() {
        auto spin = probe("spin", -1, {&intake_});
        known(spin);
        int loops = 0;
        bool refusing = true;
        frc_.refuse = [&](tempo::CommandHandle handle) {
            return refusing && handle == spin.handle();
        };
        auto first = route();
        first.to(4, 2).run(tempo::Condition::when([&loops] { return loops >= 3; }),
                              spin.handle());
        auto one = hand_built(first, &h().drive, h().io());
        Command operator_command{"operator"};
        operator_command.execute = [&] {
            if (loops != 3) return;
            refusing = false;
            frc_.schedule(spin.handle());
        };
        frc_.know(operator_command.handle(), &operator_command);
        capture_stderr([&] {
            frc_.schedule(one->command.handle());
            frc_.schedule(operator_command.handle());
            for (; loops < 5; ++loops) loop();
        });
        EXPECT_EQ(spin.events, (std::vector<std::string>{"initialize"}))
            << "the operator never started the hook";
        EXPECT_FALSE(frc_.by_route(spin.handle())) << "the operator's start counted as the route's";
        frc_.refuse = nullptr;
        frc_.cancel(operator_command.handle());
        frc_.cancel(one->command.handle());
        frc_.cancel(spin.handle());
    }

    /// every subsystem is unregistered, the loop-start marker among them, after
    /// a hand-built route has scheduled a hook: its next schedule registers the
    /// marker again, so a hook the scheduler refuses still leaves the pending
    /// schedules as the next loop starts.
    void a_refused_hook_after_unregistering_everything_is_never_the_routes() {
        auto tap = probe("tap", 1, {});
        auto hold = probe("hold", -1, {&intake_});
        hold.cancel_incoming = true;
        auto spin = probe("spin", -1, {&intake_});
        auto grab = probe("grab", -1, {&intake_});
        known(tap);
        known(hold);
        known(spin);
        known(grab);
        int loops = 0;
        auto first = route();
        first.to(4, 2)
            .run(tempo::Condition::when([&loops] { return loops >= 1; }), tap.handle())
            .run(tempo::Condition::when([&loops] { return loops >= 3; }), hold.handle())
            .run(tempo::Condition::when([&loops] { return loops >= 3; }), spin.handle());
        auto second = route();
        second.to(4, 2).run(0, 1, grab.handle());
        auto one = hand_built(first, &h().drive, h().io());
        auto two = hand_built(second, &h().drive, h().io());
        const std::string console = capture_stderr([&] {
            frc_.schedule(one->command.handle());
            for (; loops < 1000 && frc_.is_scheduled(one->command.handle()); ++loops) {
                if (loops == 2) frc_.unregister_all_subsystems();
                loop();
            }
            frc_.schedule(spin.handle());
            EXPECT_FALSE(frc_.by_route(spin.handle()));
            frc_.schedule(two->command.handle());
            EXPECT_TRUE(run_until_done(two->command.handle(), 20.0));
        });
        EXPECT_EQ(tap.events, (std::vector<std::string>{"initialize", "finished"}));
        EXPECT_EQ(spin.events, (std::vector<std::string>{"initialize"}));
        EXPECT_TRUE(grab.events.empty()) << "the hook took the operator's subsystem";
        EXPECT_NE(console.find("[Tempo] hook command 'grab' requires Intake, which 'spin'"
                               " holds; skipped"),
                  std::string::npos) << console;
        frc_.cancel(spin.handle());
    }

    /// two hand-built routes scheduled side by side, the second on a drivetrain
    /// of its own that never moves: the first's hook, scheduled on a loop the
    /// second also ticks on, counts as a route's, so the second's later hook
    /// takes over from it.
    void a_parallel_routes_hook_counts() {
        auto spin = probe("spin", -1, {&intake_});
        auto grab = probe("grab", -1, {&intake_});
        known(spin);
        known(grab);
        int loops = 0;
        auto first = route();
        first.to(4, 2).run(0, 1, spin.handle());
        auto second = route();
        second.to(4, 2).run(tempo::Condition::when([&loops] { return loops >= 5; }),
                               grab.handle());
        auto one = hand_built(first, &h().drive, h().io());
        tempo::detail::RouteIo still = h().io();
        still.pose = [] { return Pose2d{2, 2, 0}; };
        still.reset_pose = [](const Pose2d&) {};
        still.output = [](const tempo::detail::RobotSpeeds&) {};
        auto two = hand_built(second, &other_drive_, still);
        const std::string console = capture_stderr([&] {
            frc_.schedule(one->command.handle());
            frc_.schedule(two->command.handle());
            for (; loops < 1000 && frc_.is_scheduled(one->command.handle()); ++loops) loop();
            frc_.cancel(two->command.handle());
        });
        EXPECT_EQ(spin.events, (std::vector<std::string>{"initialize", "interrupted"}));
        EXPECT_EQ(grab.events, (std::vector<std::string>{"initialize", "interrupted"}));
        EXPECT_EQ(console.find("skipped"), std::string::npos) << console;
    }

    Subsystem intake_{"Intake"};
    Subsystem leds_{"Leds"};
    Subsystem wheel_{"Wheel"};
    Subsystem other_drive_{"Other drive"};
    FrcScheduler frc_;
    std::unique_ptr<Harness> harness_;
    std::unique_ptr<tempo::detail::TailOwner> tails_;
    Command drive_default_{"drive default"};
    Command intake_default_{"intake default"};
    int drive_defaults_ = 0;
    int intake_defaults_ = 0;
    std::vector<std::unique_ptr<Command>> adapters_;
};

// the root ends as a natural finish, so a scheduler that owns it frees it, and
// each recovery goes on in its own tail. The tails take their subsystems as the
// root ends; the drivetrain's default command starts that loop, the intake's
// waits for its tail.
TEST_F(SchedulerCoreTest, TheRootFinishesAndEachRecoveryGoesOnInItsOwnTail) {
    auto recover = probe("recover", -1, {&intake_});
    auto blink = probe("blink", -1, {&leds_});
    blink.cancel_incoming = true;
    known(recover);
    known(blink);
    auto path = two_recoveries(recover, blink);
    auto list = tempo::Setlist::named("two recoveries");
    list.drive(path);
    auto root = root_command(list);
    std::weak_ptr<Command> alive = root;
    tempo::CommandHandle handle = root->handle();
    frc_.schedule_owned(std::move(root));
    frc_.run();
    ASSERT_EQ(drive_defaults_, 0) << "the auto did not take the drivetrain";
    ASSERT_TRUE(run_until_done(handle, 20.0)) << "the auto's steps never finished";

    EXPECT_TRUE(alive.expired()) << "the scheduler kept the root it owns after the hand-off";
    const void* intake_tail = frc_.requiring(&intake_);
    const void* leds_tail = frc_.requiring(&leds_);
    ASSERT_NE(intake_tail, nullptr);
    ASSERT_NE(leds_tail, nullptr);
    EXPECT_NE(intake_tail, leds_tail);
    EXPECT_EQ(frc_.name(const_cast<void*>(intake_tail)), "recover");
    EXPECT_EQ(frc_.name(const_cast<void*>(leds_tail)), "blink");
    EXPECT_EQ(tails_->alive(), 2u);
    EXPECT_EQ(drive_defaults_, 1) << "the drivetrain's default command waited on the recoveries";
    EXPECT_EQ(intake_defaults_, 0) << "the intake's default command took it from its tail";
    EXPECT_EQ(recover.events, (std::vector<std::string>{"initialize"}));
    EXPECT_EQ(blink.events, (std::vector<std::string>{"initialize"}));
}

// the root reports a natural finish to the scheduler as it hands off.
TEST_F(SchedulerCoreTest, AHandOffEndsTheRootAsFinished) {
    auto recover = probe("recover", -1, {&intake_});
    known(recover);
    auto path = route();
    path.limits(0.15, 0.5, 1.0);
    path.to(6, 2).give_up_after(0.4).run_on_failure(recover.handle());
    auto list = tempo::Setlist::named("recovering");
    list.drive(path);
    auto root = root_command(list);
    frc_.know(root->handle(), root.get());
    frc_.schedule(root->handle());
    ASSERT_TRUE(run_until_done(root->handle(), 20.0));
    EXPECT_EQ(root->ends, (std::vector<std::string>{"finished"}));
    ASSERT_NE(frc_.requiring(&intake_), nullptr);
    EXPECT_TRUE(tails_->tail_of(frc_.requiring(&intake_)) != nullptr);
    // the next loop settles the hand-off: the root declares every subsystem again.
    loop();
    const auto declared = root->requirements();
    EXPECT_NE(std::find(declared.begin(), declared.end(), &intake_), declared.end());
    frc_.cancel(frc_.requiring(&intake_));
}

// after the auto, a driver command on the intake ends the intake's recovery and
// leaves the other running; the interrupted tail is freed at the top of the
// next loop. An operator command on the subsystem of a recovery that refuses
// interruption does not start.
TEST_F(SchedulerCoreTest, ADriverCommandEndsOnlyTheRecoveryOnItsSubsystemAndItsTailIsFreed) {
    auto recover = probe("recover", -1, {&intake_});
    auto blink = probe("blink", -1, {&leds_});
    blink.cancel_incoming = true;
    known(recover);
    known(blink);
    auto path = two_recoveries(recover, blink);
    auto list = tempo::Setlist::named("two recoveries");
    list.drive(path);
    auto root = root_command(list);
    tempo::CommandHandle handle = root->handle();
    frc_.schedule_owned(std::move(root));
    ASSERT_TRUE(run_until_done(handle, 20.0));
    tempo::CommandHandle leds_tail = frc_.requiring(&leds_);
    ASSERT_EQ(tails_->alive(), 2u);

    auto driver = probe("driver", -1, {&intake_});
    known(driver);
    frc_.schedule(driver.handle());
    EXPECT_EQ(recover.events, (std::vector<std::string>{"initialize", "interrupted"}));
    EXPECT_EQ(driver.events, (std::vector<std::string>{"initialize"}));
    EXPECT_EQ(tails_->alive(), 2u) << "the tail was freed inside the scheduler's cancel";
    loop();
    EXPECT_EQ(tails_->alive(), 1u) << "the interrupted tail was never freed";
    EXPECT_EQ(frc_.requiring(&leds_), leds_tail);
    EXPECT_EQ(blink.events, (std::vector<std::string>{"initialize"}));

    auto operator_command = probe("operator", -1, {&leds_});
    known(operator_command);
    frc_.schedule(operator_command.handle());
    EXPECT_FALSE(frc_.is_scheduled(operator_command.handle()));
    EXPECT_TRUE(operator_command.events.empty());
    EXPECT_EQ(frc_.requiring(&leds_), leds_tail);
    frc_.cancel(leds_tail);
    frc_.cancel(driver.handle());
    loop();
    EXPECT_EQ(tails_->alive(), 0u);
}

// a decorator is a command around the root, so the root runs its recoveries to
// the end and hands nothing off.
TEST_F(SchedulerCoreTest, ADecoratedRootKeepsItsRecoveriesUntilTheyFinish) {
    auto recover = probe("recover", 20, {&intake_});
    known(recover);
    auto path = route();
    path.limits(0.15, 0.5, 1.0);
    path.to(6, 2).give_up_after(0.4).run_on_failure(recover.handle());
    auto list = tempo::Setlist::named("decorated");
    list.drive(path);
    auto root = root_command(list);
    auto decorated = decorate(*root, "decorated auto");
    frc_.know(decorated->handle(), decorated.get());
    frc_.schedule(decorated->handle());
    ASSERT_TRUE(run_until_done(decorated->handle(), 20.0));
    EXPECT_EQ(recover.events, (std::vector<std::string>{"initialize", "finished"}))
        << "the recovery outlived the decorated auto";
    EXPECT_EQ(tails_->alive(), 0u) << "a decorated root handed a recovery off";
    EXPECT_EQ(root->ends, (std::vector<std::string>{"finished"}));
}

// a direct schedule runs the owner through Tempo's own wrapper, which records
// itself, so the owner hands off through it.
TEST_F(SchedulerCoreTest, ADirectScheduleHandsOffThroughItsWrapper) {
    auto recover = probe("recover", -1, {&intake_});
    known(recover);
    auto path = route();
    path.limits(0.15, 0.5, 1.0);
    path.to(6, 2).give_up_after(0.4).run_on_failure(recover.handle());
    auto list = tempo::Setlist::named("direct");
    list.drive(path);
    auto root = root_command(list);
    auto identity = root->owner.identity();
    auto wrapper = decorate(*root, "direct");
    // the wrapper declares what its command does, less what that command's tails took.
    wrapper->requirements = [inner = root.get()] { return inner->requirements(); };
    wrapper->initialize = [identity, raw = wrapper.get(), inner = root.get()] {
        identity->wrapper = raw;
        inner->initialize();
    };
    frc_.know(wrapper->handle(), wrapper.get());
    frc_.schedule(wrapper->handle());
    ASSERT_TRUE(run_until_done(wrapper->handle(), 20.0));
    ASSERT_NE(frc_.requiring(&intake_), nullptr);
    EXPECT_TRUE(tails_->tail_of(frc_.requiring(&intake_)) != nullptr);
    EXPECT_EQ(recover.events, (std::vector<std::string>{"initialize"}));
    frc_.cancel(frc_.requiring(&intake_));
}

// a hand-built route command inside a group: the hook it schedules runs user
// code that cancels the group, which ends the route while the route's own tick
// is on the stack. The route keeps its runtime until that tick unwinds, and each
// hook the rest of the tick schedules starts and ends at once.
TEST_F(SchedulerCoreTest, ARouteEndedDuringItsOwnTickKeepsItsRuntimeUntilTheTickUnwinds) {
    Command wheel_default{"wheel default"};
    wheel_default.requirements = [this] { return std::vector<const void*>{&wheel_}; };
    frc_.set_default(&wheel_, wheel_default);
    frc_.run();
    ASSERT_EQ(frc_.requiring(&wheel_), wheel_default.handle());

    auto spin = probe("spin", -1, {&wheel_});
    auto later = probe("later", -1, {&leds_});
    known(spin);
    known(later);
    auto path = route();
    path.to(6, 2)
        .run(0, 1, spin.handle())
        .run(0, 1, later.handle());
    auto definition = tempo::detail::ComposerAccess::freeze(path);
    tempo::detail::HookPolicy hooks;
    hooks.inline_hooks = false;
    hooks.held = {&h().drive};
    hooks.scheduler = tempo::detail::make_scheduler_port(frc_, nullptr, nullptr);
    auto core = std::make_unique<tempo::detail::RouteCommandCore>(
        [definition] {
            return tempo::detail::ComposerAccess::new_runtime(
                definition, tempo::detail::OccurrenceResetPolicy::Authored);
        },
        h().io(), h().ops(), hooks);
    Command group{"group"};
    group.requirements = [this] { return std::vector<const void*>{&h().drive}; };
    group.initialize = [&core] { core->initialize(); };
    group.execute = [&core] { core->execute(); };
    group.is_finished = [&core] { return core->is_finished(); };
    group.end = [&core](bool interrupted) { core->end(interrupted); };
    frc_.know(group.handle(), &group);

    std::size_t retired_while_ticking = 0;
    spin.on_initialize = [&] {
        frc_.cancel(group.handle());
        retired_while_ticking = core->retired_for_testing();
    };
    frc_.schedule(group.handle());
    loop();
    loop();

    EXPECT_FALSE(frc_.is_scheduled(group.handle()));
    EXPECT_EQ(retired_while_ticking, 1u) << "the route's runtime was freed under its own tick";
    EXPECT_EQ(core->retired_for_testing(), 0u) << "the runtime outlived the tick";
    EXPECT_EQ(core->runtime(), nullptr);
    EXPECT_EQ(later.events, (std::vector<std::string>{"initialize", "interrupted"}))
        << "a hook requested on the tick the route ended did not end with it";
    EXPECT_EQ(spin.events, (std::vector<std::string>{"initialize", "interrupted"}))
        << "the hook did not end with its route";
}

// a hook of the auto's route whose start cancels the auto, as a proxy for a
// command that needs the drivetrain does: the auto ends while its own tree's
// calls are on the stack. The tree and its run wait for those calls to return,
// and the sequence around the route, which WPILib starts over from its first
// member once it was ended from inside, starts nothing: the route does not
// reset odometry again and the later step never runs.
TEST_F(SchedulerCoreTest, AHookThatCancelsTheAutoLeavesItsTreeUntilTheCallsReturn) {
    auto cancel = probe("cancel", -1, {&intake_});
    auto later = probe("later", 1, {&leds_});
    known(cancel);
    auto path = route();
    path.to(4, 2).run(0, 1, cancel.handle());
    auto list = tempo::Setlist::named("cancelled from inside");
    list.drive(path);
    Access::run(list, setlist_step(later));
    auto root = frc2_root_command(list);
    frc_.know(root->handle(), root.get());
    std::size_t retired_while_ticking = 0;
    cancel.on_initialize = [&] {
        frc_.cancel(root->handle());
        retired_while_ticking = core_of(*root).retired_for_testing();
    };
    frc_.schedule(root->handle());
    const std::size_t resets = h().resets.size();
    for (int i = 0; i < 5; ++i) loop();

    EXPECT_FALSE(frc_.is_scheduled(root->handle()));
    EXPECT_EQ(root->ends, (std::vector<std::string>{"interrupted"}));
    EXPECT_EQ(retired_while_ticking, 1u) << "the tree was freed under its own calls";
    EXPECT_EQ(core_of(*root).retired_for_testing(), 0u) << "the tree outlived the calls";
    EXPECT_EQ(core_of(*root).run(), nullptr);
    EXPECT_EQ(cancel.events, (std::vector<std::string>{"initialize", "interrupted"}))
        << "the hook did not end with its route";
    EXPECT_EQ(h().resets.size(), resets) << "the ended auto started its first route again";
    EXPECT_TRUE(later.events.empty()) << "the ended auto started a later step";
}

// a hook that throws mid-run ends its whole auto inside the scheduler's loop:
// nothing is thrown into the loop, the root finishes and gives up the
// drivetrain, the step after never starts, the drivetrain's last command is
// zero and one line says which hook failed
// (tests/fixtures/api/runnableAcceptance.json, autoFailure).
TEST_F(SchedulerCoreTest, AHookThatThrowsEndsTheAutoInsideTheScheduler) {
    std::ifstream file(std::string(TEMPO_REPO_ROOT)
                       + "/tests/fixtures/api/runnableAcceptance.json");
    const nlohmann::json failure = nlohmann::json::parse(file).at("autoFailure");
    auto jam = probe("jam", -1, {&intake_});
    auto later = probe("later", 1, {&leds_});
    known(jam);
    jam.on_initialize = [] { throw std::runtime_error("arm jammed"); };
    auto path = route();
    path.to(4, 2).run(0.5, jam.handle());
    auto list = tempo::Setlist::named("hookThrows");
    list.drive(path);
    Access::run(list, setlist_step(later));
    auto root = frc2_root_command(list);
    frc_.know(root->handle(), root.get());
    const std::string console = capture_stderr([&] {
        frc_.schedule(root->handle());
        EXPECT_NO_THROW({
            for (int i = 0; i < 1000 && frc_.is_scheduled(root->handle()); ++i) loop();
            loop();
        });
    });

    EXPECT_FALSE(frc_.is_scheduled(root->handle()));
    EXPECT_EQ(root->ends, (std::vector<std::string>{"finished"}));
    EXPECT_NE(frc_.requiring(&h().drive), root->handle()) << "the drivetrain is released";
    EXPECT_EQ(core_of(*root).run(), nullptr);
    EXPECT_EQ(h().speeds().vx_mps, 0.0);
    EXPECT_EQ(h().speeds().vy_mps, 0.0);
    EXPECT_EQ(h().speeds().omega_rad_ps, 0.0);
    EXPECT_TRUE(later.events.empty()) << "the ended auto started a later step";
    std::string why = failure.at("hookThrew").get<std::string>();
    why.replace(why.find("{hook}"), 6, "jam");
    why.replace(why.find("{error}"), 7, "arm jammed");
    std::string line = failure.at("line").get<std::string>();
    line.replace(line.find("{auto}"), 6, "hookThrows");
    line.replace(line.find("{why}"), 5, why);
    std::size_t said = 0;
    for (std::size_t at = console.find(line); at != std::string::npos;
         at = console.find(line, at + line.size())) {
        ++said;
    }
    EXPECT_EQ(said, 1u) << console;
}

// autoFailure's drivingStepThrows on the scheduler: a Setlist with no route
// whose only step requires the drivetrain, drives it itself and then throws.
// The root sends zero through the bound drivetrain, so the speed the step
// sent does not stay.
TEST_F(SchedulerCoreTest, ADrivingStepThatThrowsLeavesTheDrivetrainAtZeroInsideTheScheduler) {
    std::ifstream file(std::string(TEMPO_REPO_ROOT)
                       + "/tests/fixtures/api/runnableAcceptance.json");
    const nlohmann::json failure = nlohmann::json::parse(file).at("autoFailure");
    tempo::detail::install_drive_io([this] { return h().io(); });
    auto shove = probe("shove", -1, {&h().drive});
    shove.on_initialize = [this] {
        h().command(tempo::detail::RobotSpeeds{2.0, 0.0, 0.0});
        throw std::runtime_error("wheel slipped");
    };
    auto list = tempo::Setlist::named("shoves");
    Access::run(list, setlist_step(shove));
    auto root = frc2_root_command(list);
    frc_.know(root->handle(), root.get());
    const std::string console = capture_stderr([&] {
        frc_.schedule(root->handle());
        EXPECT_NO_THROW({
            for (int i = 0; i < 1000 && frc_.is_scheduled(root->handle()); ++i) loop();
            loop();
        });
    });

    EXPECT_FALSE(frc_.is_scheduled(root->handle()));
    EXPECT_NE(frc_.requiring(&h().drive), root->handle()) << "the drivetrain is released";
    EXPECT_EQ(shove.events, (std::vector<std::string>{"initialize", "interrupted"}));
    EXPECT_EQ(h().speeds().vx_mps, 0.0) << "the speed the step sent stayed";
    EXPECT_EQ(h().speeds().vy_mps, 0.0);
    EXPECT_EQ(h().speeds().omega_rad_ps, 0.0);
    std::string why = failure.at("threw").get<std::string>();
    why.replace(why.find("{error}"), 7, "wheel slipped");
    std::string line = failure.at("line").get<std::string>();
    line.replace(line.find("{auto}"), 6, "shoves");
    line.replace(line.find("{why}"), 5, why);
    EXPECT_NE(console.find(line), std::string::npos) << console;
    EXPECT_EQ(console.find(line), console.rfind(line)) << console;
}

// the auto cancelled from inside a race, a deadline or a parallel group that
// also runs a nested Setlist. The group's own call is still on the stack when
// the auto ends, and it goes on over its members; so every member of the ended
// auto does nothing more, and they all end once the outermost call returns.
TEST_F(SchedulerCoreTest, ACancelInsideARaceWithANestedSetlistEndsEveryMemberOnce) {
    expect_a_cancel_inside_a_group_to_end_every_member_once(
        [](tempo::Setlist& list, tempo::Composer& path, tempo::Setlist& nested) {
            list.race(path, nested);
        });
}

TEST_F(SchedulerCoreTest, ACancelInsideADeadlineWithANestedSetlistEndsEveryMemberOnce) {
    expect_a_cancel_inside_a_group_to_end_every_member_once(
        [](tempo::Setlist& list, tempo::Composer& path, tempo::Setlist& nested) {
            list.deadline(path, nested);
        });
}

TEST_F(SchedulerCoreTest, ACancelInsideAParallelGroupWithANestedSetlistEndsEveryMemberOnce) {
    expect_a_cancel_inside_a_group_to_end_every_member_once(
        [](tempo::Setlist& list, tempo::Composer& path, tempo::Setlist& nested) {
            list.parallel(path, nested);
        });
}

// a step whose start cancels the auto: the tree and its run outlive the calls
// that ended them, and nothing after the step starts.
TEST_F(SchedulerCoreTest, AStepThatCancelsTheAutoLeavesItsTreeUntilTheCallsReturn) {
    auto cancel = probe("cancel", -1, {&intake_});
    auto later = probe("later", 1, {&leds_});
    auto path = route();
    path.to(2.5, 2);
    auto list = tempo::Setlist::named("cancelled by a step");
    list.drive(path);
    Access::run(list, setlist_step(cancel));
    Access::run(list, setlist_step(later));
    auto root = frc2_root_command(list);
    frc_.know(root->handle(), root.get());
    cancel.on_initialize = [&] { frc_.cancel(root->handle()); };
    frc_.schedule(root->handle());
    ASSERT_TRUE(run_until_done(root->handle(), 20.0));

    EXPECT_EQ(root->ends, (std::vector<std::string>{"interrupted"}));
    EXPECT_EQ(core_of(*root).retired_for_testing(), 0u);
    EXPECT_EQ(cancel.events, (std::vector<std::string>{"initialize", "interrupted"}));
    EXPECT_TRUE(later.events.empty()) << "the ended auto started a later step";
    loop();
    EXPECT_EQ(cancel.events.size(), 2u) << "the ended auto started its step again";
}

// the auto's first step cancels the auto as it runs and finishes on that call.
// WPILib's sequence, ended from inside the step, asks it whether it finished,
// ends it again and starts over from the first member; the step runs and ends
// once, and does not start again.
TEST_F(SchedulerCoreTest, AStepThatCancelsTheAutoAsItRunsRunsAndEndsOnce) {
    auto cancel = probe("cancel", 1, {&intake_});
    auto later = probe("later", 1, {&leds_});
    auto list = tempo::Setlist::named("cancelled as it runs");
    Access::run(list, setlist_step(cancel));
    Access::run(list, setlist_step(later));
    auto root = frc2_root_command(list);
    frc_.know(root->handle(), root.get());
    cancel.on_execute = [&] { frc_.cancel(root->handle()); };
    frc_.schedule(root->handle());
    for (int i = 0; i < 3; ++i) loop();

    EXPECT_FALSE(frc_.is_scheduled(root->handle()));
    EXPECT_EQ(root->ends, (std::vector<std::string>{"interrupted"}));
    EXPECT_EQ(core_of(*root).retired_for_testing(), 0u);
    EXPECT_EQ(cancel.events, (std::vector<std::string>{"initialize", "interrupted"}));
    EXPECT_EQ(cancel.executes, 1);
    EXPECT_TRUE(later.events.empty()) << "the ended auto started a later step";
}

// under the C++ scheduler a hook scheduled on the loop its hand-built route
// ends starts at once, and the route cancels it as it ends: a one-shot hook's
// action runs, and a long hook is initialized and then interrupted.
TEST_F(SchedulerCoreTest, AHookFiredOnAHandBuiltRoutesLastLoopStartsAndEndsWithIt) {
    auto spin = probe("spin", -1, {&intake_});
    auto once = probe("once", 0, {});
    bool ran = false;
    once.on_initialize = [&ran] { ran = true; };
    known(spin);
    known(once);
    int loops = 0;
    auto path = route();
    path.to(5, 2)
        .run(tempo::Condition::when([&loops] { return loops >= 3; }), spin.handle())
        .run(tempo::Condition::when([&loops] { return loops >= 3; }), once.handle())
        .end_when([&loops] { return loops >= 3; });
    auto definition = tempo::detail::ComposerAccess::freeze(path);
    tempo::detail::HookPolicy hooks;
    hooks.inline_hooks = false;
    hooks.held = {&h().drive};
    hooks.scheduler = tempo::detail::make_scheduler_port(frc_, nullptr, nullptr);
    tempo::detail::RouteCommandCore core(
        [definition] {
            return tempo::detail::ComposerAccess::new_runtime(
                definition, tempo::detail::OccurrenceResetPolicy::Authored);
        },
        h().io(), h().ops(), hooks);
    Command route_command{"TempoCommand"};
    route_command.requirements = [this] { return std::vector<const void*>{&h().drive}; };
    route_command.initialize = [&] {
        core.set_owner(route_command.handle());
        core.initialize();
    };
    route_command.execute = [&] { core.execute(); };
    route_command.is_finished = [&] { return core.is_finished(); };
    route_command.end = [&](bool interrupted) { core.end(interrupted); };
    frc_.know(route_command.handle(), &route_command);
    frc_.schedule(route_command.handle());
    while (frc_.is_scheduled(route_command.handle()) && loops < 100) {
        loop();
        ++loops;
    }
    // the leg ends on the trigger's loop; the route then slows the robot, three loops
    // into its start, to rest within its acceleration limit before it ends
    EXPECT_GE(loops, 4) << "the route did not end on the trigger's loop";
    EXPECT_LE(loops, 6) << "the route did not end on the trigger's loop";
    EXPECT_TRUE(ran) << "the one-shot hook's action never ran";
    EXPECT_EQ(spin.events, (std::vector<std::string>{"initialize", "interrupted"}));
    EXPECT_FALSE(frc_.is_scheduled(spin.handle())) << "the hook outlived its route";
    EXPECT_FALSE(frc_.is_scheduled(once.handle())) << "the hook outlived its route";
}

// a leg's give-up line comes from the core's console thread, which can print
// it after its run ends, inside a later capture. These tests check what
// scheduling the root again prints, so the earlier run's line is dropped.
std::string without_give_up(std::string console) {
    const auto at = console.find("[Tempo] leg 1 (target 6.00, 2.00) gave up after 0.40 s");
    if (at != std::string::npos) {
        const auto end = console.find('\n', at);
        console.erase(at, end == std::string::npos ? std::string::npos : end - at + 1);
    }
    return console;
}

// the root scheduled again on the loop it handed its recoveries off, before the
// hand-off settles: it would not hold the subsystems its tails took, so it does
// not start, says so, and ends at once, leaving those subsystems with the
// tails. Once the hand-off settles it starts as usual.
TEST_F(SchedulerCoreTest, ARootScheduledAgainBeforeItsHandOffSettlesEndsAtOnce) {
    auto recover = probe("recover", -1, {&intake_});
    known(recover);
    auto path = route();
    path.limits(0.15, 0.5, 1.0);
    path.to(6, 2).give_up_after(0.4).run_on_failure(recover.handle());
    auto list = tempo::Setlist::named("recovering");
    list.drive(path);
    auto root = root_command(list);
    frc_.know(root->handle(), root.get());
    frc_.schedule(root->handle());
    ASSERT_TRUE(run_until_done(root->handle(), 20.0));
    const tempo::CommandHandle tail = frc_.requiring(&intake_);
    ASSERT_NE(tail, nullptr);
    ASSERT_NE(tails_->tail_of(tail), nullptr);
    const std::size_t resets = h().resets.size();

    const std::string console = capture_stderr([&] { frc_.schedule(root->handle()); });
    EXPECT_NE(console.find("[Tempo] command 'recovering' was scheduled again on the loop it"
                           " handed off its recoveries; it ends at once"),
              std::string::npos) << console;
    EXPECT_EQ(frc_.requiring(&intake_), tail) << "the root took the subsystem its tail holds";
    loop();
    EXPECT_FALSE(frc_.is_scheduled(root->handle())) << "the root did not end at once";
    EXPECT_EQ(root->ends, (std::vector<std::string>{"finished", "finished"}));
    EXPECT_EQ(frc_.requiring(&intake_), tail) << "the root's end took the subsystem from its tail";
    EXPECT_EQ(h().resets.size(), resets) << "the auto started again";
    EXPECT_EQ(recover.events, (std::vector<std::string>{"initialize"}));

    loop();
    const std::string again =
        without_give_up(capture_stderr([&] { frc_.schedule(root->handle()); }));
    EXPECT_TRUE(again.empty()) << again;
    EXPECT_TRUE(frc_.is_scheduled(root->handle()));
    EXPECT_EQ(h().resets.size(), resets + 1) << "the settled root did not start";
    EXPECT_EQ(recover.events, (std::vector<std::string>{"initialize", "interrupted"}))
        << "the auto, started again, did not take the intake back";
    frc_.cancel(root->handle());
}

// a tail the scheduler turns away ends the recovery it carries, as an
// interrupted command does, and is freed at the next reap.
TEST_F(SchedulerCoreTest, ATailTheSchedulerRefusesEndsItsRecovery) {
    auto recover = probe("recover", -1, {&intake_});
    auto holder = probe("holder", -1, {&intake_});
    holder.cancel_incoming = true;
    known(recover);
    known(holder);
    frc_.schedule(holder.handle());
    // running, as a recovery its auto started.
    h().ops().initialize(recover.handle());
    const bool taken = tails_->schedule(
        std::make_unique<tempo::detail::RecoveryTail>(h().ops(), recover.handle()));
    EXPECT_FALSE(taken);
    EXPECT_EQ(recover.events, (std::vector<std::string>{"initialize", "interrupted"}))
        << "a refused tail left its recovery running";
    EXPECT_EQ(tails_->alive(), 1u);
    loop();
    EXPECT_EQ(tails_->alive(), 0u) << "the refused tail was never freed";
    frc_.cancel(holder.handle());
}

// a hook a hand-built route scheduled gives way to later route hooks only while
// that schedule runs. Once it has ended and an operator runs the same command, a
// later hand-built route's hook does not take its subsystem.
TEST_F(SchedulerCoreTest, AHookRunAgainByAnOperatorIsHeldLikeAnyOtherCommand) {
    auto spin = probe("spin", 5, {&intake_});
    auto grab = probe("grab", -1, {&intake_});
    known(spin);
    known(grab);
    auto run_hand_built = [this](tempo::Composer& path) {
        auto definition = tempo::detail::ComposerAccess::freeze(path);
        tempo::detail::HookPolicy hooks;
        hooks.inline_hooks = false;
        hooks.held = {&h().drive};
        hooks.scheduler = tempo::detail::make_scheduler_port(frc_, nullptr, nullptr);
        tempo::detail::RouteCommandCore core(
            [definition] {
                return tempo::detail::ComposerAccess::new_runtime(
                    definition, tempo::detail::OccurrenceResetPolicy::Authored);
            },
            h().io(), h().ops(), hooks);
        Command route_command{"TempoCommand"};
        route_command.requirements = [this] { return std::vector<const void*>{&h().drive}; };
        route_command.initialize = [&] {
            core.set_owner(route_command.handle());
            core.initialize();
        };
        route_command.execute = [&] { core.execute(); };
        route_command.is_finished = [&] { return core.is_finished(); };
        route_command.end = [&](bool interrupted) { core.end(interrupted); };
        frc_.know(route_command.handle(), &route_command);
        frc_.schedule(route_command.handle());
        EXPECT_TRUE(run_until_done(route_command.handle(), 20.0));
    };
    auto first = route();
    first.to(4, 2).run(0, 1, spin.handle());
    auto second = route();
    second.to(4, 2).run(0, 1, grab.handle());
    const std::string console = capture_stderr([&] {
        run_hand_built(first);
        ASSERT_EQ(spin.events, (std::vector<std::string>{"initialize", "finished"}));
        spin.finish_after = -1;
        frc_.schedule(spin.handle());
        run_hand_built(second);
    });
    EXPECT_TRUE(grab.events.empty()) << "the hook took the operator's subsystem";
    EXPECT_EQ(spin.events, (std::vector<std::string>{"initialize", "finished", "initialize"}));
    EXPECT_TRUE(frc_.is_scheduled(spin.handle()));
    EXPECT_NE(console.find("[Tempo] hook command 'grab' requires Intake, which 'spin' holds;"
                           " skipped"),
              std::string::npos) << console;
    frc_.cancel(spin.handle());
}

// a scheduler that turns away every tail of a hand-off still settles the
// hand-off at its next loop, so the root, scheduled again, starts as usual.
TEST_F(SchedulerCoreTest, AHandOffWhoseTailsAreAllRefusedSettles) {
    auto recover = probe("recover", -1, {&intake_});
    known(recover);
    auto path = route();
    path.limits(0.15, 0.5, 1.0);
    path.to(6, 2).give_up_after(0.4).run_on_failure(recover.handle());
    auto list = tempo::Setlist::named("refused tails");
    list.drive(path);
    auto root = root_command(list);
    frc_.know(root->handle(), root.get());
    frc_.refuse = [this](tempo::CommandHandle handle) { return tails_->tail_of(handle) != nullptr; };
    frc_.schedule(root->handle());
    ASSERT_TRUE(run_until_done(root->handle(), 20.0));
    EXPECT_EQ(root->ends, (std::vector<std::string>{"finished"}));
    EXPECT_EQ(recover.events, (std::vector<std::string>{"initialize", "interrupted"}))
        << "a refused tail left its recovery running";
    EXPECT_EQ(frc_.requiring(&intake_), intake_default_.handle())
        << "the intake did not go back to its default command";
    const std::size_t resets = h().resets.size();

    loop();
    const std::string again =
        without_give_up(capture_stderr([&] { frc_.schedule(root->handle()); }));
    EXPECT_TRUE(again.empty()) << again;
    EXPECT_TRUE(frc_.is_scheduled(root->handle())) << "the root did not start again";
    EXPECT_EQ(h().resets.size(), resets + 1) << "the settled root did not start its run";
    frc_.cancel(root->handle());
}

TEST_F(SchedulerCoreTest, AHookTheSchedulerRefusedIsNeverTheRoutes) {
    refused_hook_is_never_the_routes();
}

// the same under a scheduler that holds schedules made inside its loop until
// the loop's commands have run, as the Java scheduler does.
TEST_F(SchedulerCoreTest, AHookTheSchedulerRefusedIsNeverTheRoutesWhenSchedulesWait) {
    frc_.defers_in_loop = true;
    refused_hook_is_never_the_routes();
}

TEST_F(SchedulerCoreTest, AHookTheSchedulerRefusedLeavesThePendingSchedulesAtOnce) {
    a_refused_hook_is_dropped_at_once();
}

TEST_F(SchedulerCoreTest, AHookRefusedAfterEverySubsystemWasUnregisteredIsNeverTheRoutes) {
    frc_.defers_in_loop = true;
    a_refused_hook_after_unregistering_everything_is_never_the_routes();
}

TEST_F(SchedulerCoreTest, AParallelHandBuiltRoutesHookCountsAsARoutes) {
    a_parallel_routes_hook_counts();
}

// the same under a scheduler that holds schedules made inside its loop: the
// first route's hook is still waiting to start when the second route ticks.
TEST_F(SchedulerCoreTest, AParallelHandBuiltRoutesHookCountsAsARoutesWhenSchedulesWait) {
    frc_.defers_in_loop = true;
    a_parallel_routes_hook_counts();
}

// a hand-built route command inside an auto that holds the intake: a hook on
// the intake would cancel the auto, so it is skipped with a line naming the
// auto, and the auto runs on.
TEST_F(SchedulerCoreTest, AHandBuiltHookOnASubsystemItsAutoHoldsIsSkipped) {
    auto spin = probe("spin", -1, {&intake_});
    known(spin);
    auto path = route();
    path.to(4, 2).run(0, 1, spin.handle());
    auto definition = tempo::detail::ComposerAccess::freeze(path);
    tempo::detail::HookPolicy hooks;
    hooks.inline_hooks = false;
    hooks.held = {&h().drive};
    hooks.scheduler = tempo::detail::make_scheduler_port(frc_, nullptr, nullptr);
    tempo::detail::RouteCommandCore core(
        [definition] {
            return tempo::detail::ComposerAccess::new_runtime(
                definition, tempo::detail::OccurrenceResetPolicy::Authored);
        },
        h().io(), h().ops(), hooks);
    Command route_command{"TempoCommand"};
    Command auto_command{"Left two piece"};
    auto_command.requirements = [this] { return std::vector<const void*>{&h().drive, &intake_}; };
    auto_command.initialize = [&] {
        core.set_owner(route_command.handle());
        core.initialize();
    };
    auto_command.execute = [&] { core.execute(); };
    auto_command.is_finished = [&] { return core.is_finished(); };
    auto_command.end = [&](bool interrupted) { core.end(interrupted); };
    frc_.know(auto_command.handle(), &auto_command);
    frc_.schedule(auto_command.handle());
    bool finished = false;
    const std::string console = capture_stderr([&] {
        finished = run_until_done(auto_command.handle(), 20.0);
    });
    EXPECT_TRUE(finished) << "the auto did not run to its end";
    EXPECT_TRUE(spin.events.empty()) << "the hook ran";
    EXPECT_NE(console.find("[Tempo] hook command 'spin' requires Intake, which"
                           " 'Left two piece' holds; skipped"),
              std::string::npos) << console;
}

// the core assembles one run's tree in order: groups by kind, the first route
// with its authored start and later ones through a connecting check, native
// steps as leaves of the run, and each route's hook requirements.
TEST_F(SchedulerCoreTest, TheTreeIsAssembledInOrder) {
    auto spin = probe("spin", -1, {&intake_});
    auto stow = probe("stow", 1, {&leds_});
    auto aim = probe("aim", 1, {});
    auto halt = probe("halt", 1, {});
    auto first = route();
    first.to(4, 2);
    auto second = tempo::Composer::start_at(4, 2, 0);
    second.to(6, 2).run(0, 1, spin.handle());
    auto list = tempo::Setlist::named("assembled");
    auto step = [](FakeCommand& command) {
        auto runnable = Access::make_opaque(std::make_shared<int>(0), &command,
                                            command.requirements, false);
        runnable.name = command.name;
        return runnable;
    };
    list.drive(first);
    list.deadline(second, step(stow));
    list.race(step(aim), step(halt));
    list.wait(tempo_test::Seconds{0.5});
    auto definition = Access::freeze(list);
    auto assembled = tempo::detail::assemble_tree(*definition, h().ops(),
                                                  [this] { return h().io(); }, h().tree_parts());
    using Kind = Access::NodeKind;
    EXPECT_EQ(h().latest_root.groups,
              (std::vector<Kind>{Kind::Deadline, Kind::Race, Kind::Sequence}))
        << "groups finish inside out, the root sequence last";
    const auto& leaves = h().latest_root.steps;
    ASSERT_EQ(leaves.size(), 5u);
    auto* first_step = dynamic_cast<tempo::detail::RunStepCore*>(leaves[0].get());
    auto* second_step = dynamic_cast<tempo::detail::RunStepCore*>(leaves[1].get());
    ASSERT_NE(first_step, nullptr);
    ASSERT_NE(second_step, nullptr);
    EXPECT_EQ(first_step->route().reset(), std::nullopt)
        << "the route that may be the first to start resets by its own setting";
    EXPECT_EQ(second_step->route().reset(), std::optional<bool>(false))
        << "a later route checks the live pose as it starts";
    for (std::size_t i = 2; i < leaves.size(); ++i) {
        EXPECT_NE(dynamic_cast<tempo::detail::CommandLeafCore*>(leaves[i].get()), nullptr);
    }
    ASSERT_EQ(h().latest_root.route_requirements.size(), 2u);
    EXPECT_TRUE(h().latest_root.route_requirements[0].empty());
    EXPECT_EQ(h().latest_root.route_requirements[1], (std::vector<const void*>{&intake_}));
    EXPECT_EQ(assembled.routes.size(), 2u);
    EXPECT_NE(dynamic_cast<setlist_test::SequenceStep*>(assembled.tree.get()), nullptr);
}

}  // namespace
