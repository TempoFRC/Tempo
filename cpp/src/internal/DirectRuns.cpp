#include "DirectRuns.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <exception>
#include <optional>
#include <stdexcept>
#include <utility>

#include "DirectScheduler.h"
#include "NativeHooks.h"

namespace tempo::detail {
namespace {

using Step = std::unique_ptr<RouteStep>;

/// run every `end` in turn, then rethrow the first error any of them threw:
/// one member that throws as it ends never keeps the others from ending.
template <typename Each>
void end_each(std::size_t count, Each&& each) {
    std::exception_ptr failure;
    for (std::size_t i = 0; i < count; ++i) {
        try {
            each(i);
        } catch (...) {
            if (!failure) failure = std::current_exception();
        }
    }
    if (failure) std::rethrow_exception(failure);
}

/// members one after another, as a WPILib sequence runs them: the next
/// initializes on the loop the one before it ends, and executes from the next.
class SequenceSteps final : public RouteStep {
public:
    explicit SequenceSteps(std::vector<Step> members) : members_(std::move(members)) {}
    void initialize() override {
        index_ = 0;
        if (!members_.empty()) members_.front()->initialize();
    }
    void execute() override {
        if (index_ >= members_.size()) return;
        RouteStep& current = *members_[index_];
        current.execute();
        if (current.is_finished()) {
            current.end(false);
            if (++index_ < members_.size()) members_[index_]->initialize();
        }
    }
    bool is_finished() override { return index_ >= members_.size(); }
    void end(bool interrupted) override {
        if (interrupted && index_ < members_.size()) members_[index_]->end(true);
        index_ = members_.size();
    }

private:
    std::vector<Step> members_;
    std::size_t index_ = 0;
};

/// members together, as WPILib's groups run them. A parallel group ends when
/// every member has; a deadline group when its first member has, interrupting
/// the rest. Each member ends on the loop it finishes.
class TogetherSteps final : public RouteStep {
public:
    TogetherSteps(bool deadline, std::vector<Step> members)
        : deadline_(deadline), members_(std::move(members)) {}
    void initialize() override {
        finished_ = false;
        running_.assign(members_.size(), true);
        for (auto& member : members_) member->initialize();
    }
    void execute() override {
        for (std::size_t i = 0; i < members_.size(); ++i) {
            if (!running_[i]) continue;
            members_[i]->execute();
            if (members_[i]->is_finished()) {
                members_[i]->end(false);
                running_[i] = false;
                if (deadline_ && i == 0) finished_ = true;
            }
        }
    }
    bool is_finished() override {
        if (deadline_) return finished_;
        return std::find(running_.begin(), running_.end(), true) == running_.end();
    }
    void end(bool /*interrupted*/) override {
        end_each(members_.size(), [this](std::size_t i) {
            const bool running = running_[i];
            running_[i] = false;
            if (running) members_[i]->end(true);
        });
    }

private:
    bool deadline_;
    std::vector<Step> members_;
    std::vector<bool> running_;
    bool finished_ = false;
};

/// members together until any finishes, as a WPILib race runs them: every
/// member executes each loop, and as the race ends each one that has not
/// finished ends interrupted.
class RaceSteps final : public RouteStep {
public:
    explicit RaceSteps(std::vector<Step> members) : members_(std::move(members)) {}
    void initialize() override {
        finished_ = false;
        for (auto& member : members_) member->initialize();
    }
    void execute() override {
        for (auto& member : members_) {
            member->execute();
            if (member->is_finished()) finished_ = true;
        }
    }
    bool is_finished() override { return finished_; }
    void end(bool /*interrupted*/) override {
        end_each(members_.size(), [this](std::size_t i) {
            RouteStep& member = *members_[i];
            member.end(!member.is_finished());
        });
    }

private:
    std::vector<Step> members_;
    bool finished_ = false;
};

/// a fixed wait on the run's clock.
class WaitStep final : public RouteStep {
public:
    WaitStep(double seconds, std::function<double()> clock)
        : seconds_(seconds), clock_(std::move(clock)) {}
    void initialize() override { started_ = clock_(); }
    void execute() override {}
    bool is_finished() override { return clock_() - started_ >= seconds_; }
    void end(bool) override {}

private:
    double seconds_;
    std::function<double()> clock_;
    double started_ = 0.0;
};

/// a step that runs `actions` in order as it ends, however it ends, after the
/// step it wraps: a Setlist's `finally_do` actions.
class FinallyStep final : public RouteStep {
public:
    FinallyStep(std::unique_ptr<RouteStep> inner, std::vector<std::function<void()>> actions)
        : inner_(std::move(inner)), actions_(std::move(actions)) {}
    void initialize() override {
        due_ = true;
        inner_->initialize();
    }
    void execute() override { inner_->execute(); }
    bool is_finished() override { return inner_->is_finished(); }
    void end(bool interrupted) override {
        // its actions run once however often it ends.
        if (!std::exchange(due_, false)) return;
        std::exception_ptr failure;
        try { inner_->end(interrupted); } catch (...) { failure = std::current_exception(); }
        for (const auto& action : actions_) {
            try { action(); } catch (...) { if (!failure) failure = std::current_exception(); }
        }
        if (failure) std::rethrow_exception(failure);
    }

private:
    std::unique_ptr<RouteStep> inner_;
    std::vector<std::function<void()>> actions_;
    bool due_ = false;
};

std::function<RouteIo()>& drive_io() {
    static std::function<RouteIo()> make_io;
    return make_io;
}

/// the clock of the installed drive, read once as it is installed.
std::function<double()>& drive_io_clock() {
    static std::function<double()> clock;
    return clock;
}

double steady_seconds() {
    return std::chrono::duration<double>(
               std::chrono::steady_clock::now().time_since_epoch()).count();
}

std::function<double()>& clock_override() {
    static std::function<double()> clock;
    return clock;
}

std::optional<ScheduledStarts>& scheduled_starts() {
    static std::optional<ScheduledStarts> starts;
    return starts;
}

std::function<bool()>& disabled_source() {
    static std::function<bool()> disabled;
    return disabled;
}

}  // namespace

class DirectAuto {
public:
    explicit DirectAuto(std::shared_ptr<const SetlistAccess::Definition> definition)
        : definition_(std::move(definition)) {}
    ~DirectAuto() {
        // a command the scheduler may still hold is cancelled before it is freed.
        if (command_ && starts_ && starts_->is_scheduled(command_.get())) {
            try {
                starts_->cancel(command_.get());
            } catch (...) {
            }
        }
    }
    DirectAuto(const DirectAuto&) = delete;
    DirectAuto& operator=(const DirectAuto&) = delete;

    /// the root this auto runs without a scheduler, built on first use. Its
    /// runs read the drive installed when each compiles.
    RootRunCore& root() {
        if (!root_) {
            auto definition = definition_;
            root_ = std::make_unique<RootRunCore>(
                [definition] {
                    std::function<RouteIo()> make_io = drive_io();
                    if (!make_io) {
                        throw std::logic_error(
                            "[Tempo] Tempo::configure(...) must be called before an auto can start");
                    }
                    const CommandOps ops = effective_command_ops();
                    auto assembled = assemble_tree(*definition, ops, make_io,
                                                   scheduler_free_parts(ops, drive_clock()),
                                                   true);
                    RootRunCore::Compiled compiled;
                    compiled.tree = std::move(assembled.tree);
                    compiled.run = std::move(assembled.run);
                    compiled.routes = std::move(assembled.routes);
                    compiled.finally_actions = std::move(assembled.finally_actions);
                    return compiled;
                },
                [] { return drive_clock()(); }, SchedulerPort{});
        }
        return *root_;
    }
    /// the command a scheduled start runs, made by `starts` on first use.
    void* command(const ScheduledStarts& starts) {
        if (!command_) {
            command_ = starts.make(definition_);
            starts_ = starts;
        }
        return command_.get();
    }
    bool runs_when_disabled() const {
        return SetlistAccess::runs_when_disabled(SetlistAccess::metadata(*definition_));
    }
    /// whether this auto has a route, and so drives the drivetrain.
    bool drives() const {
        return SetlistAccess::route_bearing(SetlistAccess::metadata(*definition_));
    }

    std::shared_ptr<const SetlistAccess::Definition> definition_;
    std::unique_ptr<RootRunCore> root_;
    std::shared_ptr<void> command_;
    std::optional<ScheduledStarts> starts_;
    // the latest start: whether it scheduled the command, whether a run without
    // a scheduler is going, and whether it has ended. `schedule_run_` marks a
    // latest run that `schedule()` scheduled instead, which the direct
    // scheduler reports on.
    bool scheduled_ = false;
    bool schedule_run_ = false;
    bool running_ = false;
    bool ended_ = false;
    // the command schedule() runs was asked for ahead of a schedule.
    bool prepared_ = false;
};

namespace {

/// the autos running without a scheduler, in start order.
std::vector<std::shared_ptr<DirectAuto>>& running() {
    static std::vector<std::shared_ptr<DirectAuto>> autos;
    return autos;
}

/// the steps running without a scheduler, every step started at least once,
/// and the steps waiting to start once the update in progress is over.
struct Steps {
    std::vector<std::shared_ptr<RouteStep>> running;
    std::vector<const RouteStep*> started;
    std::vector<const RouteStep*> pending;
};

Steps& steps() {
    static Steps all;
    return all;
}

std::optional<StepCommands>& installed_step_commands() {
    static std::optional<StepCommands> commands;
    return commands;
}

bool contains(const std::vector<const RouteStep*>& list, const RouteStep* step) {
    return std::find(list.begin(), list.end(), step) != list.end();
}

/// end `step`, interrupted, if it is running.
void interrupt_step(const RouteStep* step) {
    auto& list = steps().running;
    const auto at = std::find_if(list.begin(), list.end(),
                                 [&](const auto& item) { return item.get() == step; });
    if (at == list.end()) return;
    std::shared_ptr<RouteStep> held = *at;
    list.erase(at);
    held->end(true);
}

/// a start, cancel or stop asked for while `update_autos()` runs, made once
/// its loop is over so no run ends or starts again inside its own call.
struct Deferred {
    enum class Kind { Start, Cancel, Stop, StartStep, CancelStep };
    Kind kind;
    std::shared_ptr<DirectAuto> target;
    std::shared_ptr<RouteStep> step = nullptr;
};

bool& updating() {
    static bool in_update = false;
    return in_update;
}

std::vector<Deferred>& deferred() {
    static std::vector<Deferred> queue;
    return queue;
}

std::atomic<void (*)(const void*, bool)> g_direct_start{nullptr};

/// tell the adapter a run without the scheduler is starting on `work`.
void direct_start(const void* work, bool drives) {
    if (auto starting = g_direct_start.load(std::memory_order_acquire)) starting(work, drives);
}

/// end `target`'s run, interrupted, once.
void interrupt(DirectAuto& target) {
    if (!target.running_) return;
    target.running_ = false;
    target.ended_ = true;
    auto& autos = running();
    autos.erase(std::remove_if(autos.begin(), autos.end(),
                               [&](const auto& item) { return item.get() == &target; }),
                autos.end());
    target.root_->end(true);
}

void stop_now() {
    std::exception_ptr failure;
    const std::vector<std::shared_ptr<DirectAuto>> all = running();
    for (const auto& target : all) {
        try {
            interrupt(*target);
        } catch (...) {
            if (!failure) failure = std::current_exception();
        }
    }
    while (!steps().running.empty()) {
        try {
            interrupt_step(steps().running.back().get());
        } catch (...) {
            if (!failure) failure = std::current_exception();
        }
    }
    if (failure) std::rethrow_exception(failure);
}

void start_step_now(const std::shared_ptr<RouteStep>& step) {
    // every step drives the drivetrain, so one starting ends whatever ran.
    stop_now();
    direct_start(step.get(), true);
    Steps& all = steps();
    if (!contains(all.started, step.get())) all.started.push_back(step.get());
    all.running.push_back(step);
    try {
        step->initialize();
    } catch (...) {
        std::erase(all.running, step);
        throw;
    }
}

void start_now(const std::shared_ptr<DirectAuto>& target) {
    if (const auto& starts = scheduled_starts()) {
        // a command-based robot: the scheduler takes the drivetrain and every
        // hook's subsystems from their default commands.
        stop_now();
        void* command = target->command(*starts);
        target->schedule_run_ = false;
        target->scheduled_ = true;
        target->ended_ = false;
        starts->schedule(command);
        return;
    }
    if (!drive_io()) {
        throw std::logic_error(
            "[Tempo] Tempo::configure(...) must be called before an auto can start");
    }
    // every auto drives the drivetrain, so one starting ends whichever ran.
    stop_now();
    direct_start(target->definition_.get(), target->drives());
    RootRunCore& root = target->root();
    target->schedule_run_ = false;
    target->scheduled_ = false;
    target->ended_ = false;
    target->running_ = true;
    running().push_back(target);
    try {
        root.initialize();
    } catch (...) {
        try { interrupt(*target); } catch (...) {}
        throw;
    }
}

void cancel_now(const std::shared_ptr<DirectAuto>& target) {
    if (target->running_) {
        interrupt(*target);
        return;
    }
    if (target->scheduled_ && target->command_ && target->starts_ &&
        target->starts_->is_scheduled(target->command_.get())) {
        target->starts_->cancel(target->command_.get());
    }
}

/// make every start, cancel and stop asked for during the loop just over.
void drain_deferred() {
    std::exception_ptr failure;
    while (!deferred().empty()) {
        Deferred next = std::move(deferred().front());
        deferred().erase(deferred().begin());
        try {
            switch (next.kind) {
                case Deferred::Kind::Start: start_now(next.target); break;
                case Deferred::Kind::Cancel: cancel_now(next.target); break;
                case Deferred::Kind::Stop: stop_now(); break;
                case Deferred::Kind::StartStep:
                    std::erase(steps().pending, next.step.get());
                    start_step_now(next.step);
                    break;
                case Deferred::Kind::CancelStep: interrupt_step(next.step.get()); break;
            }
        } catch (...) {
            if (!failure) failure = std::current_exception();
        }
    }
    if (failure) std::rethrow_exception(failure);
}

/// marks `update_autos()` as running and, as it returns, makes what its loop
/// deferred. A loop's own failure wins over one of the deferred calls.
class UpdateCall final {
public:
    UpdateCall() { updating() = true; }
    ~UpdateCall() {
        updating() = false;
        if (finished_) return;
        try { drain_deferred(); } catch (...) {}
    }
    void finish() {
        finished_ = true;
        updating() = false;
        drain_deferred();
    }
    UpdateCall(const UpdateCall&) = delete;
    UpdateCall& operator=(const UpdateCall&) = delete;

private:
    bool finished_ = false;
};

}  // namespace

void install_drive_io(std::function<RouteIo()> make_io) {
    if (!make_io) throw std::invalid_argument("[Tempo] the drive must be set");
    drive_io_clock() = make_io().clock;
    drive_io() = std::move(make_io);
}

bool drive_io_installed() { return static_cast<bool>(drive_io()); }

std::function<RouteIo()> installed_drive_io() { return drive_io(); }

void set_drive_clock_for_testing(std::function<double()> clock) {
    clock_override() = std::move(clock);
}

double core_drive_seconds() {
    return clock_override() ? clock_override()() : steady_seconds();
}

std::function<double()> drive_clock() {
    if (clock_override()) return clock_override();
    if (drive_io_clock()) return drive_io_clock();
    return &steady_seconds;
}

TreeParts<Step> scheduler_free_parts(const CommandOps& ops, std::function<double()> clock) {
    using Kind = SetlistAccess::NodeKind;
    TreeParts<Step> parts;
    parts.route = [](Step route, const std::vector<const void*>&) { return route; };
    parts.leaf = [ops](const OpaqueRunnable& opaque, const std::shared_ptr<AutoRun>& run) -> Step {
        return std::make_unique<CommandLeafCore>(const_cast<void*>(opaque.identity),
                                                 opaque.drive_owning.value_or(false), run, ops);
    };
    parts.wait = [clock](double seconds) -> Step {
        return std::make_unique<WaitStep>(seconds, clock);
    };
    parts.group = [](Kind kind, std::vector<Step> children) -> Step {
        switch (kind) {
            case Kind::Parallel:
                return std::make_unique<TogetherSteps>(false, std::move(children));
            case Kind::Deadline:
                return std::make_unique<TogetherSteps>(true, std::move(children));
            case Kind::Race:
                return std::make_unique<RaceSteps>(std::move(children));
            default:
                return std::make_unique<SequenceSteps>(std::move(children));
        }
    };
    parts.branch = [](std::function<bool()> check, Step yes, std::optional<Step> no,
                      const std::shared_ptr<AutoRun>& run) -> Step {
        return std::make_unique<BranchCore>(std::move(check), std::move(yes),
                                            no ? std::move(*no) : nullptr, run);
    };
    parts.finally_do = [](Step inner, std::vector<std::function<void()>> actions) -> Step {
        return std::make_unique<FinallyStep>(std::move(inner), std::move(actions));
    };
    return parts;
}

namespace {

/// every auto state alive, by the frozen Setlist it runs.
struct MadeAutos {
    std::mutex mutex;
    std::vector<std::pair<const void*, std::weak_ptr<DirectAuto>>> autos;
};

MadeAutos& made_autos() {
    static MadeAutos* made = new MadeAutos();
    return *made;
}

}  // namespace

std::shared_ptr<DirectAuto> make_direct_auto(
        std::shared_ptr<const SetlistAccess::Definition> definition) {
    if (!definition) throw std::invalid_argument("[Tempo] an auto needs a definition");
    const void* key = definition.get();
    auto made = std::make_shared<DirectAuto>(std::move(definition));
    MadeAutos& all = made_autos();
    std::scoped_lock lock(all.mutex);
    std::erase_if(all.autos, [](const auto& entry) { return entry.second.expired(); });
    all.autos.emplace_back(key, made);
    return made;
}

std::shared_ptr<DirectAuto> direct_auto_of(const void* definition) {
    MadeAutos& all = made_autos();
    std::scoped_lock lock(all.mutex);
    for (const auto& [key, made] : all.autos) {
        if (key != definition) continue;
        if (std::shared_ptr<DirectAuto> held = made.lock()) return held;
    }
    return nullptr;
}

RootRunCore* made_direct_root(DirectAuto& target) {
    return target.running_ ? nullptr : target.root_.get();
}

void prepare_scheduled_auto(const std::shared_ptr<DirectAuto>& target) {
    if (scheduled_starts() || !target->root_ || target->prepared_) return;
    target->prepared_ = true;
    prepare_direct(target->definition_);
}

void start_auto(const std::shared_ptr<DirectAuto>& target) {
    if (updating()) {
        deferred().push_back({Deferred::Kind::Start, target});
        return;
    }
    start_now(target);
}

void note_scheduled_auto(DirectAuto& target) { target.schedule_run_ = true; }

bool auto_finished(const DirectAuto& target) {
    if (target.schedule_run_) {
        return !direct_scheduler_is_configured() ||
               !is_scheduled_direct(target.definition_.get());
    }
    if (target.scheduled_) {
        return !target.command_ || !target.starts_ ||
               !target.starts_->is_scheduled(target.command_.get());
    }
    return target.ended_;
}

void cancel_auto(const std::shared_ptr<DirectAuto>& target) {
    if (updating()) {
        deferred().push_back({Deferred::Kind::Cancel, target});
        return;
    }
    cancel_now(target);
}

void warmup_auto(const std::shared_ptr<DirectAuto>& target) {
    if (const auto& starts = scheduled_starts()) {
        starts->warmup(target->command(*starts));
        return;
    }
    if (target->running_ || !drive_io()) return;
    target->root().warmup_selected();
}

void update_autos() {
    UpdateCall call;
    const std::vector<std::shared_ptr<DirectAuto>> going = running();
    const bool disabled = disabled_source() && disabled_source()();
    for (const auto& target : going) {
        if (!target->running_) continue;
        RootRunCore& root = *target->root_;
        try {
            if (disabled && !target->runs_when_disabled()) {
                interrupt(*target);
                continue;
            }
            root.execute();
            if (target->running_ && root.is_finished()) {
                target->running_ = false;
                target->ended_ = true;
                auto& autos = running();
                autos.erase(std::remove(autos.begin(), autos.end(), target), autos.end());
                root.end(false);
            }
        } catch (...) {
            try { interrupt(*target); } catch (...) {}
            throw;
        }
    }
    const std::vector<std::shared_ptr<RouteStep>> stepping = steps().running;
    for (const auto& step : stepping) {
        if (std::find(steps().running.begin(), steps().running.end(), step) ==
            steps().running.end()) {
            continue;
        }
        if (disabled) {
            interrupt_step(step.get());
            continue;
        }
        bool finished = false;
        try {
            step->execute();
            finished = step->is_finished();
        } catch (...) {
            try { interrupt_step(step.get()); } catch (...) {}
            throw;
        }
        // a run that took this step from inside its call has already ended it.
        if (finished && std::erase(steps().running, step) > 0) step->end(false);
    }
    call.finish();
}

void start_step(const std::shared_ptr<RouteStep>& step) {
    if (!step) throw std::invalid_argument("[Tempo] a run needs a step");
    if (updating()) {
        Steps& all = steps();
        if (!contains(all.started, step.get())) all.started.push_back(step.get());
        all.pending.push_back(step.get());
        deferred().push_back({Deferred::Kind::StartStep, nullptr, step});
        return;
    }
    start_step_now(step);
}

bool step_finished(const RouteStep& step) {
    const Steps& all = steps();
    if (!contains(all.started, &step) || contains(all.pending, &step)) return false;
    return std::none_of(all.running.begin(), all.running.end(),
                        [&](const auto& item) { return item.get() == &step; });
}

void cancel_step(const std::shared_ptr<RouteStep>& step) {
    if (!step) return;
    if (updating()) {
        deferred().push_back({Deferred::Kind::CancelStep, nullptr, step});
        return;
    }
    interrupt_step(step.get());
}

void end_direct_runs(const void* work, bool every) {
    const auto replaced = [work, every](const DirectAuto& target) {
        return target.definition_.get() == work || (every && target.drives());
    };
    std::erase_if(deferred(), [&](const Deferred& next) {
        if (next.kind == Deferred::Kind::Start) return replaced(*next.target);
        if (next.kind != Deferred::Kind::StartStep || !(every || next.step.get() == work)) {
            return false;
        }
        std::erase(steps().pending, next.step.get());
        return true;
    });
    std::exception_ptr failure;
    const std::vector<std::shared_ptr<RouteStep>> stepping = steps().running;
    for (const auto& step : stepping) {
        if (!every && step.get() != work) continue;
        try {
            interrupt_step(step.get());
        } catch (...) {
            if (!failure) failure = std::current_exception();
        }
    }
    const std::vector<std::shared_ptr<DirectAuto>> going = running();
    for (const auto& target : going) {
        if (!replaced(*target)) continue;
        if (updating()) {
            deferred().push_back({Deferred::Kind::Cancel, target});
            continue;
        }
        try {
            interrupt(*target);
        } catch (...) {
            if (!failure) failure = std::current_exception();
        }
    }
    if (failure) std::rethrow_exception(failure);
}

void install_direct_start_watch(void (*starting)(const void* work, bool drives)) {
    g_direct_start.store(starting, std::memory_order_release);
}

void install_step_commands(StepCommands commands) {
    if (!commands.make || !commands.schedule || !commands.cancel || !commands.is_scheduled) {
        throw std::invalid_argument("step commands need every callback");
    }
    installed_step_commands() = std::move(commands);
}

const std::optional<StepCommands>& step_commands() { return installed_step_commands(); }

void clear_step_commands() { installed_step_commands().reset(); }

void stop_autos() {
    if (updating()) {
        deferred().push_back({Deferred::Kind::Stop, nullptr});
        return;
    }
    stop_now();
}

void install_scheduled_starts(ScheduledStarts starts) {
    if (!starts.make || !starts.schedule || !starts.cancel || !starts.is_scheduled ||
        !starts.warmup) {
        throw std::invalid_argument("scheduled starts need every callback");
    }
    scheduled_starts() = std::move(starts);
}

void clear_scheduled_starts() { scheduled_starts().reset(); }

bool starts_scheduled() { return scheduled_starts().has_value(); }

const std::shared_ptr<const SetlistAccess::Definition>& auto_definition(
        const DirectAuto& target) {
    return target.definition_;
}

void pre_plan_auto(const std::shared_ptr<DirectAuto>& target) {
    if (const auto& starts = scheduled_starts()) {
        void* command = target->command(*starts);
        starts->warmup(command);
        if (starts->root) {
            if (WarmSelection::Root* root = starts->root(command)) WarmSelection::pin(root);
        }
        return;
    }
    if (target->running_ || !drive_io()) return;
    RootRunCore& root = target->root();
    root.warmup_selected();
    WarmSelection::pin(&root);
}

bool pre_planned_auto(const std::shared_ptr<DirectAuto>& target) {
    if (const auto& starts = scheduled_starts()) {
        if (!starts->root) return false;
        const auto* core = dynamic_cast<const RootRunCore*>(starts->root(target->command(*starts)));
        return core != nullptr && core->warm_progress().ready;
    }
    if (target->running_ || !drive_io()) return false;
    return target->root().warm_progress().ready;
}

void prebuild_auto(const std::shared_ptr<DirectAuto>& target) {
    if (const auto& starts = scheduled_starts()) {
        if (starts->prebuild) starts->prebuild(target->command(*starts));
        return;
    }
    if (target->running_ || !drive_io()) return;
    target->root().prebuild();
}

namespace {
std::atomic<void (*)(const void*)> g_root_forgetter{nullptr};
}  // namespace

void install_root_forgetter(void (*forget)(const void*)) {
    g_root_forgetter.store(forget, std::memory_order_release);
}

void forget_scheduled_root(const void* definition) {
    if (auto forget = g_root_forgetter.load(std::memory_order_acquire)) forget(definition);
}

void set_disabled_source(std::function<bool()> disabled) {
    disabled_source() = std::move(disabled);
}

bool robot_disabled() { return disabled_source() && disabled_source()(); }

RootRunCore* direct_root_for_testing(const DirectAuto& target) { return target.root_.get(); }

void reset_autos_for_testing() {
    try { stop_now(); } catch (...) {}
    running().clear();
    steps() = Steps{};
    deferred().clear();
    updating() = false;
    drive_io() = nullptr;
    drive_io_clock() = nullptr;
    clock_override() = nullptr;
    scheduled_starts().reset();
    disabled_source() = nullptr;
}

}  // namespace tempo::detail
